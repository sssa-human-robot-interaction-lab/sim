#ifndef SIM_PARSER_H
#define SIM_PARSER_H

#include "vtkSTLReader.h"
#include "vtkPolyDataWriter.h"
#include "vtkPolyDataPointSampler.h"
#include "vtkCleanPolyData.h"

#include "SimData.hpp"

namespace sim
{

SimSTL SimSampleSTLData(const char* file_name, float sampling_radius)
{
  vtkSTLReader* reader = vtkSTLReader::New();
  reader->SetFileName(file_name);
  reader->Update();

  vtkPolyDataPointSampler* sampler = vtkPolyDataPointSampler::New();
  sampler->SetInputData(reader->GetOutput());
  sampler->SetDistance(sampling_radius);
  sampler->Update();

  //clean points
  vtkSmartPointer<vtkCleanPolyData> cleaner = vtkSmartPointer<vtkCleanPolyData>::New();
  cleaner->SetInputData(sampler->GetOutput());
  cleaner->SetTolerance(sampling_radius);
  cleaner->Update();

  SimSTL stl;
  stl.num_vertices = cleaner->GetOutput()->GetNumberOfPoints();

  vtkPoints* points = cleaner->GetOutput()->GetPoints();

  stl.vertices = new PxVec3[stl.num_vertices];

  for (int i = 0; i < stl.num_vertices; ++i)
  {
    double* point = points->GetPoint(i);
    stl.vertices[i] = PxVec3(point[0], point[1], point[2]);
  }

  return stl;

};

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

  vtkIdType npts = 0;
  vtkIdType* pts = 0;

  // Iterate over cells and store the vertex indices
  for (vtkIdType cell_id = 0; cell_id < num_cells; ++cell_id)
  {
    cells->GetCell(cell_id, npts, pts);
    stl.triangles[3 * cell_id + 0] = pts[0];
    stl.triangles[3 * cell_id + 1] = pts[1];
    stl.triangles[3 * cell_id + 2] = pts[2];
  }

  // Iterate over points and store the vertex positions
  for (vtkIdType point_id = 0; point_id < num_points; ++point_id)
  {
    double* point = points->GetPoint(point_id);
    stl.vertices[point_id] = PxVec3(point[0], point[1], point[2]);
  }

  // Compute the bounds
  double bounds[6];
  poly_data->GetBounds(bounds);
  stl.bounds = PxBounds3(PxVec3(bounds[0], bounds[2], bounds[4]), PxVec3(bounds[1], bounds[3], bounds[5]));

  return stl;
};

void SimWriteParticles(const char* file_name, PxArray<PxVec3> particles)
{
  vtkSmartPointer<vtkPolyData> poly_data = vtkSmartPointer<vtkPolyData>::New();
  vtkSmartPointer<vtkPoints> points = vtkSmartPointer<vtkPoints>::New();
  vtkSmartPointer<vtkCellArray> cells = vtkSmartPointer<vtkCellArray>::New();

  for (int i = 0; i < particles.size(); ++i)
  {
      points->InsertNextPoint(particles[i].x, particles[i].y, particles[i].z);
  }

  for (int i = 0; i < particles.size(); ++i)
  {
      cells->InsertNextCell(1);
      cells->InsertCellPoint(i);
  }

  poly_data->SetPoints(points);
  poly_data->SetVerts(cells);

  vtkSmartPointer<vtkPolyDataWriter> writer = vtkSmartPointer<vtkPolyDataWriter>::New();
  writer->SetFileName(file_name);
  writer->SetInputData(poly_data);
  writer->Write();
};

} // namespace sim

#endif // SIM_PARSER_H