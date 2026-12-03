#include "sphere_mesh.h"
#include "sphere.h"
#include "per_vertex_normals.h"
#include <cmath>
#include <map>
#include <tuple>
#include <vector>

void sphere_mesh(
  const int num_faces_u,
  const int num_faces_v,
  Eigen::MatrixXd & V,
  Eigen::MatrixXi & F,
  Eigen::MatrixXd & N)
{
  // A6: lat-long quad mesh with duplicated seam and pole vertices
  Eigen::MatrixXd QV, UV, NV;
  Eigen::MatrixXi QF, UF, NF;
  sphere(num_faces_u, num_faces_v, QV, QF, UV, UF, NV, NF);

  // 1. Weld vertices that sit at the same position (rounded to 1e-6)
  std::map<std::tuple<long, long, long>, int> seen;
  std::vector<int> remap(QV.rows());
  std::vector<Eigen::RowVector3d> unique;
  for(int i = 0; i < QV.rows(); i++)
  {
    const auto key = std::make_tuple(
      std::lround(QV(i,0) * 1e6),
      std::lround(QV(i,1) * 1e6),
      std::lround(QV(i,2) * 1e6));
    auto it = seen.find(key);
    if(it == seen.end())
    {
      remap[i] = unique.size();
      seen[key] = unique.size();
      unique.push_back(QV.row(i));
    }else
    {
      remap[i] = it->second;
    }
  }
  V.resize(unique.size(), 3);
  for(int i = 0; i < (int)unique.size(); i++)
  {
    V.row(i) = unique[i];
  }

  // 2. Each quad (a,b,c,d) becomes triangles (a,b,c) and (a,c,d).
  //    Near a pole two corners weld together, so one triangle collapses.
  std::vector<Eigen::RowVector3i> tris;
  for(int f = 0; f < QF.rows(); f++)
  {
    const int a = remap[QF(f,0)];
    const int b = remap[QF(f,1)];
    const int c = remap[QF(f,2)];
    const int d = remap[QF(f,3)];
    if(a != b && b != c && c != a) tris.emplace_back(a, b, c);
    if(a != c && c != d && d != a) tris.emplace_back(a, c, d);
  }
  F.resize(tris.size(), 3);
  for(int i = 0; i < (int)tris.size(); i++)
  {
    F.row(i) = tris[i];
  }

  // 3. A6: area-weighted smooth normals
  per_vertex_normals(V, F, N);
}
