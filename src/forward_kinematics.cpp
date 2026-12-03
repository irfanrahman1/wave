#include "forward_kinematics.h"
#include "euler_angles_to_transform.h"
#include <functional> // std::function

void forward_kinematics(
  const Skeleton & skeleton,
  std::vector<Eigen::Affine3d,Eigen::aligned_allocator<Eigen::Affine3d> > & T)
{
  /////////////////////////////////////////////////////////////////////////////
  // Replace with your code
  T.resize(skeleton.size(), Eigen::Affine3d::Identity());

  for (int i = 0; i < skeleton.size(); i++) {
      // start at bone i and walk up to the root
      Eigen::Affine3d total = Eigen::Affine3d::Identity();
      int j = i;
      while (j != -1) {
          Eigen::Affine3d rest = skeleton[j].rest_T;
          Eigen::Affine3d R = euler_angles_to_transform(skeleton[j].xzx);
          total = rest * R * rest.inverse() * total;
          j = skeleton[j].parent_index;
      }
      T[i] = total;
  }
  /////////////////////////////////////////////////////////////////////////////
}
