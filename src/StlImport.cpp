#include "StlImport.h"

#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Polygon_mesh_processing/orient_polygon_soup.h>
#include <CGAL/Polygon_mesh_processing/manifoldness.h>
#include <QFile>
#include <QtEndian>
#include <algorithm>
#include <cmath>
#include <cctype>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <unordered_map>

namespace meshbench {
namespace {
using Point = StlSurface::Point;
using Triangle = StlSurface::Triangle;
using PredicatePoint = CGAL::Exact_predicates_inexact_constructions_kernel::Point_3;
// Face/halfedge indices in Surface_mesh reserve the top unsigned value.
constexpr size_t maxFaces = std::numeric_limits<std::uint32_t>::max() / 6 - 1;

struct PointHash {
  size_t operator()(const Point& p) const noexcept {
    size_t h = 0;
    for (double x : p)
      h ^= std::hash<double>{}(x) + 0x9e3779b9 + (h << 6) + (h >> 2);
    return h;
  }
};

// The low bit records direction. maxFaces bounds point IDs to 31 bits.
std::uint64_t edgeKey(std::uint32_t a, std::uint32_t b) {
  return (std::uint64_t(std::min(a, b)) << 32) |
         (std::uint64_t(std::max(a, b)) << 1) | (a > b);
}

struct Decoder {
  StlSurface data;
  std::unordered_map<Point, std::uint32_t, PointHash> ids;
  struct CollinearFacet {
    size_t position;
    std::array<Point, 3> points;
  };
  std::vector<CollinearFacet> collinear;
  size_t skipped = 0;

  void facet(const std::array<Point, 3>& p) {
    for (const auto& v : p)
      for (auto x : v)
        if (!std::isfinite(x)) { ++skipped; return; }
    auto point = [](const Point& v) { return PredicatePoint(v[0], v[1], v[2]); };
    if (p[0] == p[1] || p[1] == p[2] || p[2] == p[0]) {
      ++skipped;
      return;
    }
    if (data.triangles.size() + collinear.size() >= maxFaces)
      throw std::length_error("STL exceeds the supported triangle index range.");
    if (CGAL::collinear(point(p[0]), point(p[1]), point(p[2]))) {
      collinear.push_back({data.triangles.size(), p});
      return;
    }
    Triangle t;
    for (int k = 0; k < 3; ++k) {
      auto [it, fresh] = ids.try_emplace(p[k], data.points.size());
      if (fresh) data.points.push_back(p[k]);
      t[k] = it->second;
    }
    data.triangles.push_back(t);
  }

  void retainClosedSeams() {
    if (collinear.empty()) return;
    // A CAD tessellator can bridge a T junction with a zero-area facet.
    // Retain it only if it closes three otherwise exposed halfedges.
    std::vector<std::pair<size_t, Triangle>> candidates;
    std::unordered_map<std::uint64_t, unsigned> incidence;
    for (const auto& candidate : collinear) {
      Triangle tri;
      bool present = true;
      for (int i = 0; i < 3; ++i) {
        auto it = ids.find(candidate.points[i]);
        if (it == ids.end()) { present = false; break; }
        tri[i] = it->second;
      }
      if (!present) continue;
      candidates.emplace_back(candidate.position, tri);
      for (int i = 0; i < 3; ++i) {
        auto edge = edgeKey(tri[i], tri[(i + 1) % 3]);
        incidence.try_emplace(edge, 0);
        incidence.try_emplace(edge ^ 1, 0);
      }
    }
    for (const auto& tri : data.triangles) {
      if (incidence.empty()) break;
      for (int i = 0; i < 3; ++i) {
        auto it = incidence.find(edgeKey(tri[i], tri[(i + 1) % 3]));
        if (it != incidence.end()) ++it->second;
      }
    }
    auto discard = [&](const auto& candidate) {
      const auto& t = candidate.second;
      std::array<std::uint64_t, 3> edges = {
          edgeKey(t[0], t[1]), edgeKey(t[1], t[2]), edgeKey(t[2], t[0])};
      for (auto edge : edges)
        if (incidence.at(edge) || incidence.at(edge ^ 1) != 1) return true;
      for (auto edge : edges) ++incidence.at(edge);
      return false;
    };
    candidates.erase(std::remove_if(candidates.begin(), candidates.end(), discard), candidates.end());
    skipped += collinear.size() - candidates.size();
    if (candidates.empty()) return;
    std::vector<Triangle> merged;
    merged.reserve(data.triangles.size() + candidates.size());
    size_t begin = 0;
    for (const auto& [position, tri] : candidates) {
      merged.insert(merged.end(), data.triangles.begin() + begin, data.triangles.begin() + position);
      merged.push_back(tri);
      begin = position;
    }
    merged.insert(merged.end(), data.triangles.begin() + begin, data.triangles.end());
    data.triangles = std::move(merged);
    data.warnings << QStringLiteral("Retained %1 zero-area seam facets to preserve connectivity.")
                     .arg(candidates.size());
  }

  void binary(QFile& file, quint32 count) {
    const qint64 bytes = file.size() - 84;
    const qint64 available = bytes / 50;
    const qint64 n = std::min<qint64>(count, available);
    if (n > qint64(maxFaces)) throw std::length_error("STL is too large.");
    if (bytes != qint64(count) * 50)
      data.warnings << QStringLiteral("Header declares %1 facets, payload has %2 complete records and %3 trailing bytes. Read %4 facets.")
                       .arg(count).arg(available).arg(bytes % 50).arg(n);
    data.triangles.reserve(n);
    ids.reserve(n / 2);
    if (!file.seek(84)) throw std::runtime_error("Cannot seek to STL records.");
    for (qint64 i = 0; i < n;) {
      const auto records = std::min<qint64>(4096, n-i);
      const auto block = file.read(50 * records);
      if (block.size() != 50 * records) throw std::runtime_error("Incomplete STL read.");
      for (qint64 j = 0; j < records; ++j) {
        const char* xyz = block.constData() + 50*j + 12;
        std::array<Point, 3> p;
        for (auto& v : p) for (auto& x : v) {
          const auto bits = qFromLittleEndian<quint32>(xyz);
          float value;
          std::memcpy(&value, &bits, sizeof(value));
          x = value;
          xyz += 4;
        }
        facet(p);
      }
      i += records;
    }
  }

  void ascii(QFile& file) {
    std::array<Point, 3> p;
    bool inFacet = false, bad = false, missingHeader = false;
    size_t recovered = 0;
    int vertices = 0;
    int coordinate = -1;
    auto finish = [&](bool missingEnd = false) {
      if (inFacet) {
        if (vertices == 3 && coordinate == -1 && !bad) {
          facet(p);
          if (missingHeader || missingEnd) ++recovered;
        } else {
          ++skipped;
        }
      }
      inFacet = bad = missingHeader = false;
      vertices = 0;
      coordinate = -1;
    };
    auto token = [&](const QByteArray& word) {
      const auto key = word.toLower();
      if (key == "facet") {
        finish(true);
        inFacet = true;
      } else if (key == "outer" && (!inFacet || vertices || coordinate >= 0)) {
        finish(true);
        inFacet = missingHeader = true;
      } else if (key == "endfacet" || key == "endsolid" || (key == "endloop" && missingHeader)) {
        finish(key == "endsolid");
      } else if (inFacet && key == "vertex") {
        if (coordinate != -1 || vertices == 3) bad = true;
        coordinate = 0;
      } else if (inFacet && coordinate >= 0) {
        bool ok;
        const double value = word.toDouble(&ok);
        if (!ok) bad = true;
        if (vertices < 3) p[vertices][coordinate] = value;
        if (++coordinate == 3) {
          coordinate = -1;
          vertices = std::min(3, vertices + 1);
        }
      }
    };
    QByteArray word;
    while (!file.atEnd()) {
      const auto block = file.read(65536);
      if (block.isEmpty()) throw std::runtime_error("Cannot read ASCII STL.");
      for (const char ch : block) {
        if (std::isspace(static_cast<unsigned char>(ch))) {
          if (!word.isEmpty()) {
            token(word);
            word.clear();
          }
        } else {
          if (word.size() == 65536) throw std::runtime_error("Oversized ASCII STL token.");
          word.append(ch);
        }
      }
    }
    if (!word.isEmpty()) token(word);
    finish(true);
    if (recovered)
      data.warnings << QStringLiteral("Recovered %1 facets with missing delimiters.").arg(recovered);
  }
};

void indexEdges(StlSurface& s) {
  std::vector<std::uint64_t> edges;
  edges.reserve(3*s.triangles.size());
  for (const auto& tri : s.triangles) for (int k=0; k<3; ++k) {
    const auto a = tri[k], b = tri[(k+1)%3];
    edges.push_back(edgeKey(a, b));
  }
  std::sort(edges.begin(), edges.end());
  size_t conflicts = 0;
  for (size_t i=0; i<edges.size();) {
    size_t j = i+1;
    while (j < edges.size() && (edges[j] >> 1) == (edges[i] >> 1)) ++j;
    ++s.counts.edges;
    if (j-i == 1)
      s.boundary.push_back({std::uint32_t(edges[i] >> 32), std::uint32_t(edges[i]) >> 1});
    else if (j-i != 2 || edges[i] == edges[i+1]) ++conflicts;
    i = j;
  }
  s.counts.boundaryEdges = s.boundary.size();
  s.counts.closed = s.boundary.empty() && conflicts == 0;
  if (conflicts)
    s.warnings << QStringLiteral("%1 edges have conflicting winding or more than two incident faces.").arg(conflicts);
}
} // namespace

bool readStlSurface(const QString& path, StlSurface& surface, QString& error) {
  QFile file(path);
  error.clear();
  if (!file.open(QIODevice::ReadOnly)) { error = file.errorString(); return false; }
  try {
    Decoder d;
    const auto head = file.peek(512);
    const quint32 count = head.size() >= 84 ? qFromLittleEndian<quint32>(head.constData()+80) : 0;
    const bool exact = file.size() == 84 + qint64(count)*50;
    if (head.size() >= 84 && (exact || head.contains('\0')))
      d.binary(file, count);
    else
      d.ascii(file);
    d.retainClosedSeams();
    if (d.data.triangles.empty()) {
      error = QStringLiteral("%1 contains no usable STL facets (%2 skipped).").arg(path).arg(d.skipped);
      return false;
    }
    d.ids.clear();
    d.ids.rehash(0);
    auto& s = d.data;
    if (d.skipped)
      s.warnings << QStringLiteral("Skipped %1 incomplete, non-finite or degenerate facets.").arg(d.skipped);
    indexEdges(s);
    s.counts.valid = true;
    s.counts.vertices = s.points.size();
    s.counts.faces = s.triangles.size();
    for (int k=0; k<3; ++k) s.counts.bboxMin[k] = s.counts.bboxMax[k] = s.points.front()[k];
    for (const auto& v : s.points) for (int k=0; k<3; ++k) {
      s.counts.bboxMin[k] = std::min(s.counts.bboxMin[k], v[k]);
      s.counts.bboxMax[k] = std::max(s.counts.bboxMax[k], v[k]);
    }
    surface = std::move(s);
    return true;
  } catch (const std::exception& e) {
    error = QStringLiteral("%1: %2").arg(path, QString::fromUtf8(e.what()));
    return false;
  }
}

MeshStats StlSurface::measurements() const {
  MeshStats s = counts;
  if (triangles.empty()) return s;
  long double area = 0, volume = 0;
  for (const auto& t : triangles) {
    const auto& a = points.at(t[0]);
    const auto& b = points.at(t[1]);
    const auto& c = points.at(t[2]);
    long double cross[3];
    for (int i=0; i<3; ++i) {
      const int j=(i+1)%3, k=(i+2)%3;
      cross[i] = (static_cast<long double>(b[j])-a[j])*(static_cast<long double>(c[k])-a[k])
               - (static_cast<long double>(b[k])-a[k])*(static_cast<long double>(c[j])-a[j]);
      if (s.closed) volume += (static_cast<long double>(a[i])-points.front()[i])*cross[i];
    }
    area += std::sqrt(cross[0]*cross[0]+cross[1]*cross[1]+cross[2]*cross[2]);
  }
  s.area = double(area/2);
  s.volume = double(volume/6);
  return s;
}

Mesh StlSurface::editableMesh(QStringList& repairs) const {
  if (points.empty() || triangles.empty() || triangles.size() > maxFaces)
    throw std::invalid_argument("Invalid STL triangle count.");
  auto build = [](const auto& pts, const auto& tris, bool isolate, size_t& splits) {
    Mesh m;
    m.reserve(pts.size(), tris.size()*2, tris.size());
    for (const auto& p : pts) m.add_vertex(makePoint(p[0],p[1],p[2]));
    for (const auto& t : tris) {
      if (*std::max_element(t.begin(), t.end()) >= pts.size())
        throw std::out_of_range("Invalid STL vertex index.");
      Mesh::Vertex_index a(t[0]), b(t[1]), c(t[2]);
      const auto h = m.halfedge(a, b);
      bool coincident = false;
      if (h != Mesh::null_halfedge()) {
        for (auto side : {h, m.opposite(h)})
          if (!m.is_border(side) && m.target(m.next(side)) == c)
            coincident = true;
      }
      if (!coincident) {
        if (m.add_face(a, b, c) != Mesh::null_face()) continue;
        if (!isolate) return Mesh{};
      }
      // Coincident sheets can still share an entire face. Preserve the face
      // id and coordinates using a disconnected triangle.
      a = m.add_vertex(Point3(m.point(a)));
      b = m.add_vertex(Point3(m.point(b)));
      c = m.add_vertex(Point3(m.point(c)));
      if (m.add_face(a,b,c) == Mesh::null_face())
        throw std::runtime_error("Could not retain STL triangle.");
      splits += 3;
    }
    return m;
  };
  size_t splits = 0;
  auto m = build(points, triangles, false, splits);
  if (m.is_empty()) {
    auto pts = points;
    auto tris = triangles;
    CGAL::Polygon_mesh_processing::orient_polygon_soup(pts, tris);
    size_t flipped = 0;
    for (size_t i=0; i<tris.size(); ++i) {
      // The orienter reverses the three entries and may duplicate vertices.
      if (pts[tris[i][0]] != points[triangles[i][0]]) ++flipped;
    }
    if (flipped) repairs << QStringLiteral("Reoriented %1 facets.").arg(flipped);
    splits = pts.size()-points.size();
    m = build(pts, tris, true, splits);
  }
  splits += CGAL::Polygon_mesh_processing::duplicate_non_manifold_vertices(m);
  if (splits) repairs << QStringLiteral("Split %1 vertices at conflicting seams.").arg(splits);
  if (m.num_faces() != triangles.size() || !m.is_valid())
    throw std::runtime_error("STL topology conversion failed its integrity check.");
  return m;
}
} // namespace meshbench
