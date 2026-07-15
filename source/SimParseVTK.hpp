// Copyright 2026 Mattia Penzotti

// SPDX-License-Identifier: Apache-2.0

#ifndef SIM_PARSER_H
#define SIM_PARSER_H

#include <assimp/Importer.hpp>
#include <assimp/scene.h>
#include <assimp/postprocess.h>

#include "SimData.hpp"

namespace sim
{

template <typename Vector3>
void SimGetColladaData(SimTriangleMeshData* collada, const char* file_name, Vector3 scale = urdf::Vector3(1, 1, 1)) {
  Assimp::Importer importer;
  const aiScene* scene = importer.ReadFile(file_name, aiProcess_Triangulate);

  if (!scene || scene->mFlags & AI_SCENE_FLAGS_INCOMPLETE || !scene->mRootNode) {
    return;
  }

  const aiMesh* mesh = scene->mMeshes[0]; // Assuming there is only one mesh in the scene

  collada->num_triangles = mesh->mNumFaces;
  collada->num_vertices = mesh->mNumVertices;

  collada->triangles = Sim2DArray<unsigned int>(collada->num_triangles, 3);
  collada->vertices = Sim2DArray<float>(collada->num_vertices, 3);

  // Iterate over faces and store the vertex indices
  for (unsigned int faceIndex = 0; faceIndex < mesh->mNumFaces; ++faceIndex) {
    const aiFace& face = mesh->mFaces[faceIndex];
    collada->triangles[faceIndex][0] = face.mIndices[0];
    collada->triangles[faceIndex][1] = face.mIndices[1];
    collada->triangles[faceIndex][2] = face.mIndices[2];
  }

  // Iterate over vertices and store the vertex positions
  for (unsigned int vertexIndex = 0; vertexIndex < mesh->mNumVertices; ++vertexIndex) {
    const aiVector3D& vertex = mesh->mVertices[vertexIndex];
    collada->vertices[vertexIndex][0] = vertex.x*scale.x;
    collada->vertices[vertexIndex][1] = vertex.y*scale.y;
    collada->vertices[vertexIndex][2] = vertex.z*scale.z;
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

  collada->bounds = PxBounds3(PxVec3(minBounds.x, minBounds.y, minBounds.z), PxVec3(maxBounds.x, maxBounds.y, maxBounds.z));

}

template <typename Vector3>
void SimGetSTLData(SimTriangleMeshData* stl, const char* file_name, Vector3 scale = urdf::Vector3(1, 1, 1))
{
  Assimp::Importer importer;
  const aiScene* scene = importer.ReadFile(file_name, aiProcess_Triangulate);

  if (!scene || scene->mFlags & AI_SCENE_FLAGS_INCOMPLETE || !scene->mRootNode) {
    return;
  }

  const aiMesh* mesh = scene->mMeshes[0]; // Assuming there is only one mesh in the scene

  stl->num_triangles = mesh->mNumFaces;
  stl->num_vertices = mesh->mNumVertices;

  stl->triangles = Sim2DArray<unsigned int>(stl->num_triangles, 3);
  stl->vertices = Sim2DArray<float>(stl->num_vertices, 3);

  // Iterate over faces and store the vertex indices
  for (unsigned int faceIndex = 0; faceIndex < mesh->mNumFaces; ++faceIndex) {
    const aiFace& face = mesh->mFaces[faceIndex];
    stl->triangles[faceIndex][0] = face.mIndices[0];
    stl->triangles[faceIndex][1] = face.mIndices[1];
    stl->triangles[faceIndex][2] = face.mIndices[2];
  }

  // Iterate over vertices and store the vertex positions
  for (unsigned int vertexIndex = 0; vertexIndex < mesh->mNumVertices; ++vertexIndex) {
    const aiVector3D& vertex = mesh->mVertices[vertexIndex];
    stl->vertices[vertexIndex][0] = vertex.x * scale.x;
    stl->vertices[vertexIndex][1] = vertex.y * scale.y;
    stl->vertices[vertexIndex][2] = vertex.z * scale.z;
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

  stl->bounds = PxBounds3(PxVec3(minBounds.x * scale.x, minBounds.y * scale.y, minBounds.z * scale.z), 
                          PxVec3(maxBounds.x * scale.x, maxBounds.y * scale.y, maxBounds.z * scale.z));
}

} // namespace sim

#endif // SIM_PARSER_H