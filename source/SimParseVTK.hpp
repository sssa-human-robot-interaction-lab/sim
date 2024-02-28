#ifndef SIM_PARSER_H
#define SIM_PARSER_H

#include <assimp/Importer.hpp>
#include <assimp/scene.h>
#include <assimp/postprocess.h>
#include <vtkSTLReader.h>

#include "SimData.hpp"

namespace sim
{

template <typename Vector3>
SimTriangleMeshData SimGetColladaData(const char* file_name, Vector3 scale = urdf::Vector3(1, 1, 1)) {
  Assimp::Importer importer;
  const aiScene* scene = importer.ReadFile(file_name, aiProcess_Triangulate);

  SimTriangleMeshData collada;

  if (!scene || scene->mFlags & AI_SCENE_FLAGS_INCOMPLETE || !scene->mRootNode) {
    return collada;
  }

  const aiMesh* mesh = scene->mMeshes[0]; // Assuming there is only one mesh in the scene

  collada.num_triangles = mesh->mNumFaces;
  collada.num_vertices = mesh->mNumVertices;

  collada.triangles = Sim2DArray<unsigned int>(collada.num_triangles, 3);
  collada.vertices = Sim2DArray<float>(collada.num_vertices, 3);

  // Iterate over faces and store the vertex indices
  for (unsigned int faceIndex = 0; faceIndex < mesh->mNumFaces; ++faceIndex) {
    const aiFace& face = mesh->mFaces[faceIndex];
    collada.triangles[faceIndex][0] = face.mIndices[0];
    collada.triangles[faceIndex][1] = face.mIndices[1];
    collada.triangles[faceIndex][2] = face.mIndices[2];
  }

  // Iterate over vertices and store the vertex positions
  for (unsigned int vertexIndex = 0; vertexIndex < mesh->mNumVertices; ++vertexIndex) {
    const aiVector3D& vertex = mesh->mVertices[vertexIndex];
    collada.vertices[vertexIndex][0] = vertex.x*scale.x;
    collada.vertices[vertexIndex][1] = vertex.y*scale.y;
    collada.vertices[vertexIndex][2] = vertex.z*scale.z;
  }

  // Compute the bounds
  aiVector3D minBounds, maxBounds;
  for (unsigned int vertexIndex = 0; vertexIndex < mesh->mNumVertices; ++vertexIndex) {
    const aiVector3D& vertex = mesh->mVertices[vertexIndex];
    if (vertexIndex == 0) {
      minBounds = maxBounds = vertex;
    } else {
      minBounds.x = std::min(minBounds.x, vertex.x);
      minBounds.y = std::min(minBounds.y, vertex.y);
      minBounds.z = std::min(minBounds.z, vertex.z);
      maxBounds.x = std::max(maxBounds.x, vertex.x);
      maxBounds.y = std::max(maxBounds.y, vertex.y);
      maxBounds.z = std::max(maxBounds.z, vertex.z);
    }
  }

  collada.bounds = PxBounds3(PxVec3(minBounds.x, minBounds.y, minBounds.z), PxVec3(maxBounds.x, maxBounds.y, maxBounds.z));

  return collada;
}

template <typename Vector3>
SimTriangleMeshData SimGetSTLData(const char* file_name, Vector3 scale = urdf::Vector3(1, 1, 1))
{
  vtkSTLReader* reader = vtkSTLReader::New();
  reader->SetFileName(file_name);
  reader->Update();

  vtkPolyData* poly_data = reader->GetOutput();

  vtkPoints* points = poly_data->GetPoints();
  vtkCellArray* cells = poly_data->GetPolys();

  vtkIdType num_points = points->GetNumberOfPoints();
  vtkIdType num_cells = cells->GetNumberOfCells();

  SimTriangleMeshData stl;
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
    stl.vertices[point_id][0] = point[0]*scale.x;
    stl.vertices[point_id][1] = point[1]*scale.y;
    stl.vertices[point_id][2] = point[2]*scale.z;
  }

  // Compute the bounds
  double bounds[6];
  poly_data->GetBounds(bounds);
  stl.bounds = PxBounds3(PxVec3(bounds[0]*scale.x, bounds[2]*scale.y, bounds[4]*scale.z), PxVec3(bounds[1]*scale.x, bounds[3]*scale.y, bounds[5]*scale.z));

  return stl;
};

} // namespace sim

#endif // SIM_PARSER_H