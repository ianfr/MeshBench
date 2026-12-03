#pragma once
#include "MeshDocument.h"
#include <vtkPolyData.h>
#include <vtkSmartPointer.h>

namespace meshbench {
// Cell i corresponds to faceIds[i] for both point picking and rectangle selection.
vtkSmartPointer<vtkPolyData> stagePolyData(const StageGeometry& geometry,
                                           std::vector<std::size_t>& faceIds);
}
