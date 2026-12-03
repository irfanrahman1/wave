#include "triangle_area_normal.h"
#include <Eigen/Geometry>

Eigen::RowVector3d triangle_area_normal(
  const Eigen::RowVector3d & a, 
  const Eigen::RowVector3d & b, 
  const Eigen::RowVector3d & c)
{
  ////////////////////////////////////////////////////////////////////////////
  // Replace with your code:
    Eigen::RowVector3d e1 = b - a;
    Eigen::RowVector3d e2 = c - a;
    Eigen::RowVector3d n = e1.cross(e2);
    return n / 2.0;
  ////////////////////////////////////////////////////////////////////////////
  return Eigen::RowVector3d(0,0,0);
}
