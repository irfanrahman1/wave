#include "creature.h"
#include "forward_kinematics.h"

namespace
{
  // Creature proportions (the body is a unit sphere at the origin)
  const Eigen::Vector3d SHOULDER_R(0.80, 0.25, 0.0);  // just inside the body surface
  const double ARM_LENGTH = 0.75;
  const double ARM_RADIUS = 0.22;

  const Eigen::Vector3f ORANGE(0.95f, 0.55f, 0.25f);

  // Unit sphere -> ellipsoid that fills a canonical bone of this length:
  // centered at (length/2, 0, 0), half-length along x, `radius` in y and z.
  Eigen::Affine3d limb_shape(double length, double radius)
  {
    return Eigen::Translation3d(length / 2.0, 0, 0) *
      Eigen::Scaling(length / 2.0, radius, radius);
  }
}

Skeleton make_creature_skeleton()
{
  Skeleton skeleton;
  // BODY: root bone at the origin (length 0, it only carries the body)
  skeleton.emplace_back(-1, -1, Eigen::Affine3d::Identity(), 0.0);
  // RIGHT_ARM: rest pose points straight out to the creature's right (+x)
  {
    Eigen::Affine3d rest = Eigen::Affine3d::Identity();
    rest.translation() = SHOULDER_R;
    skeleton.emplace_back(BODY, -1, rest, ARM_LENGTH);
  }
  return skeleton;
}

Parts creature_parts(const Skeleton & skeleton)
{
  // A7: pose transform of every bone, relative to its rest pose
  std::vector<Eigen::Affine3d, Eigen::aligned_allocator<Eigen::Affine3d> > T;
  forward_kinematics(skeleton, T);

  Parts parts;
  // Body: unit sphere, moves with the root bone
  {
    Part p;
    p.model = T[BODY].matrix().cast<float>();
    p.color = ORANGE;
    parts.push_back(p);
  }
  // Right arm: ellipsoid along the bone, placed by rest pose then joint pose
  {
    const Bone & b = skeleton[RIGHT_ARM];
    Part p;
    p.model = (T[RIGHT_ARM] * b.rest_T * limb_shape(b.length, ARM_RADIUS))
      .matrix().cast<float>();
    p.color = ORANGE;
    parts.push_back(p);
  }
  return parts;
}
