#ifndef SIM_PARSER_H
#define SIM_PARSER_H

#include <vtkSTLReader.h>

#include "SimData.hpp"

namespace sim
{

SimSTL SimGetSTLData(const char* file_name)
{
  vtkSTLReader* reader = vtkSTLReader::New();
  reader->SetFileName(file_name);
  reader->Update();

  vtkPolyData* poly_data = reader->GetOutput();

  vtkPoints* points = poly_data->GetPoints();
  vtkCellArray* cells = poly_data->GetPolys();

  vtkIdType num_points = points->GetNumberOfPoints();
  vtkIdType num_cells = cells->GetNumberOfCells();

  SimSTL stl;
  stl.num_triangles = num_cells;
  stl.num_vertices = num_points;
  
  stl.triangles = Sim2DArray<unsigned int>(num_cells, 3);
  stl.vertices = Sim2DArray<float>(num_points, 3);

  // Iterate over cells and store the vertex indices
  for (vtkIdType cell_id = 0; cell_id < num_cells; ++cell_id)
  {
    vtkCell* cell = poly_data->GetCell(cell_id);   
    stl.triangles[cell_id][0] = cell->GetPointId(0);
    stl.triangles[cell_id][1] = cell->GetPointId(1);
    stl.triangles[cell_id][2] = cell->GetPointId(2);
  }

  // Iterate over points and store the vertex positions
  for (vtkIdType point_id = 0; point_id < num_points; ++point_id)
  {
    double* point = points->GetPoint(point_id);    
    stl.vertices[point_id][0] = point[0];
    stl.vertices[point_id][1] = point[1];
    stl.vertices[point_id][2] = point[2];
  }

  // Compute the bounds
  double bounds[6];
  poly_data->GetBounds(bounds);
  stl.bounds = PxBounds3(PxVec3(bounds[0], bounds[2], bounds[4]), PxVec3(bounds[1], bounds[3], bounds[5]));

  return stl;
};

} // namespace sim

#endif // SIM_PARSER_H