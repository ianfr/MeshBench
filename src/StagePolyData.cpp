#include "StagePolyData.h"
#include <vtkCellArray.h>
#include <vtkPoints.h>
#include <stdexcept>

namespace meshbench {
vtkSmartPointer<vtkPolyData> stagePolyData(const StageGeometry& geometry,
                                           std::vector<std::size_t>& faceIds) {
  faceIds.clear();
  auto points = vtkSmartPointer<vtkPoints>::New();
  points->SetDataTypeToDouble();
  auto tris = vtkSmartPointer<vtkCellArray>::New();
  const auto& counts = geometry.counts();
  tris->AllocateEstimate(counts.faces, 3);
  points->Allocate(counts.vertices);
  faceIds.reserve(counts.faces);
  if (const auto* s = geometry.surface()) {
    for (const auto& p : s->points) points->InsertNextPoint(p.data());
    for (const auto& t : s->triangles) {
      const vtkIdType indices[] = {t[0], t[1], t[2]};
      tris->InsertNextCell(3, indices);
      faceIds.push_back(faceIds.size());
    }
  } else {
    const auto& mesh = geometry.mesh();
    std::vector<vtkIdType> ids(mesh.num_vertices());
    for (auto v : mesh.vertices()) {
      const auto& p = mesh.point(v);
      ids[v.idx()] = points->InsertNextPoint(toDouble(p.x()), toDouble(p.y()), toDouble(p.z()));
    }
    for (auto f : mesh.faces()) {
      const auto start = mesh.halfedge(f);
      auto h = mesh.next(start);
      vtkIdType tri[] = {ids[mesh.target(start).idx()], ids[mesh.target(h).idx()], 0};
      for (h = mesh.next(h); h != start; h = mesh.next(h)) {
        tri[2] = ids[mesh.target(h).idx()];
        tris->InsertNextCell(3, tri);
        faceIds.push_back(f.idx());
        tri[1] = tri[2];
      }
    }
  }
  auto poly = vtkSmartPointer<vtkPolyData>::New();
  poly->SetPoints(points);
  poly->SetPolys(tris);
  if (poly->GetNumberOfCells() != static_cast<vtkIdType>(faceIds.size()))
    throw std::logic_error("Rendered cell and pick counts differ.");
  return poly;
}
}
