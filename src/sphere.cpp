
#include "sphere.h"
#include <iostream>
#include <cmath>

void sphere(
  const int num_faces_u,
  const int num_faces_v,
  Eigen::MatrixXd & V,
  Eigen::MatrixXi & F,
  Eigen::MatrixXd & UV,
  Eigen::MatrixXi & UF,
  Eigen::MatrixXd & NV,
  Eigen::MatrixXi & NF)
{
  ////////////////////////////////////////////////////////////////////////////
  // Add your code here:
    int nu = num_faces_u;
    int nv = num_faces_v;
    int num_verts = (nu + 1) * (nv + 1);

    V.resize(num_verts, 3);
    UV.resize(num_verts, 2);
    NV.resize(num_verts, 3);

    for (int j = 0; j <= nv; j++) {
        for (int i = 0; i <= nu; i++) {
            double u = (double)i / nu;
            double v = (double)j / nv;
            double theta = 2.0 * M_PI * u;
            double phi = M_PI * v;

            double x = cos(theta) * sin(phi);
            double y = -cos(phi);
            double z = -sin(theta) * sin(phi);

            int k = j * (nu + 1) + i;
            V.row(k) << x, y, z;
            NV.row(k) << x, y, z;
            UV.row(k) << u, v;
        }
    }

    F.resize(nu * nv, 4);
    for (int j = 0; j < nv; j++) {
        for (int i = 0; i < nu; i++) {
            int a = j * (nu + 1) + i;
            int b = j * (nu + 1) + i + 1;
            int c = (j + 1) * (nu + 1) + i + 1;
            int d = (j + 1) * (nu + 1) + i;
            F.row(j * nu + i) << a, b, c, d;
        }
    }

    UF = F;
    NF = F;
  ////////////////////////////////////////////////////////////////////////////
}
