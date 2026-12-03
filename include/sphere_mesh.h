#ifndef SPHERE_MESH_H
#define SPHERE_MESH_H
#include <Eigen/Core>

// Build a closed, smooth triangle mesh of a unit sphere, ready for OpenGL.
//
// It calls sphere() from A6 (a lat-long quad mesh), then:
//   1. welds duplicate vertices along the seam and at the two poles, so the
//      surface is one connected piece,
//   2. splits each quad into two triangles and drops the degenerate ones that
//      touch a pole,
//   3. computes smooth normals with per_vertex_normals() from A6.
//
// Without step 1, vertices on the seam would only average the faces on one
// side, and the shading would show a visible line down the back.
//
// Inputs:
//   num_faces_u  faces around the equator
//   num_faces_v  faces from pole to pole
// Outputs:
//   V  #V by 3 vertex positions
//   F  #F by 3 triangle indices into V (counter-clockwise from outside)
//   N  #V by 3 unit per-vertex normals
void sphere_mesh(
  const int num_faces_u,
  const int num_faces_v,
  Eigen::MatrixXd & V,
  Eigen::MatrixXi & F,
  Eigen::MatrixXd & N);

#endif
