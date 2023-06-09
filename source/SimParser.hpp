#ifndef SIM_PARSER_H
#define SIM_PARSER_H

#include "vtkSTLReader.h"

#include "SimData.hpp"

using namespace sim;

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

  stl.triangles = new PxU32[3 * num_cells];
  stl.vertices = new PxVec3[num_points];

  vtkIdType cell_id = 0;
  vtkIdType point_id = 0;
  vtkIdType npts = 0;
  vtkIdType* pts = 0;

  // Iterate over cells and store the vertex indices
  for (vtkIdType i = 0; i < num_cells; ++i)
  {
    cells->GetCell(cell_id, npts, pts);
    stl.triangles[3 * i + 0] = pts[0];
    stl.triangles[3 * i + 1] = pts[1];
    stl.triangles[3 * i + 2] = pts[2];
    cell_id += npts;
  }

  // Iterate over points and store the vertex positions
  for (vtkIdType i = 0; i < num_points; ++i)
  {
    double* point = points->GetPoint(point_id);
    stl.vertices[i] = PxVec3(point[0], point[1], point[2]);
    point_id += 1;
  }

  return stl;
}

#endif // SIM_PARSER_H