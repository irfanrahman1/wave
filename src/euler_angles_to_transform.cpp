#include "euler_angles_to_transform.h"

Eigen::Affine3d euler_angles_to_transform(
  const Eigen::Vector3d & xzx)
{
  /////////////////////////////////////////////////////////////////////////////
    // Replace with your code
    // angles are in degrees, change to radians
    double a1 = xzx(0) * M_PI / 180.0;
    double a2 = xzx(1) * M_PI / 180.0;
    double a3 = xzx(2) * M_PI / 180.0;

    Eigen::Matrix3d R1 = Eigen::AngleAxisd(a1, Eigen::Vector3d::UnitX()).toRotationMatrix();
    Eigen::Matrix3d R2 = Eigen::AngleAxisd(a2, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    Eigen::Matrix3d R3 = Eigen::AngleAxisd(a3, Eigen::Vector3d::UnitX()).toRotationMatrix();

    Eigen::Affine3d A = Eigen::Affine3d::Identity();
    A.linear() = R3 * R2 * R1;
    return A;
  /////////////////////////////////////////////////////////////////////////////
}
