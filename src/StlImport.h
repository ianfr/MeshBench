#pragma once

#include "MeshOps.h"
#include <cstdint>

namespace meshbench {

struct StlSurface {
  using Point = std::array<double, 3>;
  using Triangle = std::array<std::uint32_t, 3>;
  std::vector<Point> points;
  std::vector<Triangle> triangles;
  std::vector<std::array<std::uint32_t, 2>> boundary;
  MeshStats counts;
  QStringList warnings;

  MeshStats measurements() const;
  Mesh editableMesh(QStringList& repairs) const;
};

// Assigns the destination only after decoding and checking all usable facets.
bool readStlSurface(const QString& path, StlSurface& surface, QString& error);

} // namespace meshbench
