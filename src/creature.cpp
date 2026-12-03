#include "creature.h"
#include "forward_kinematics.h"
#include <cmath>

namespace
{
  // Creature proportions (the body is a unit sphere at the origin).
  // Joints sit just inside the body surface so limbs never show a gap.
  const Eigen::Vector3d SHOULDER_R( 0.80, 0.25, 0.0);
  const Eigen::Vector3d SHOULDER_L(-0.80, 0.25, 0.0);
  const Eigen::Vector3d HIP_R( 0.40, -0.75, 0.0);
  const Eigen::Vector3d HIP_L(-0.40, -0.75, 0.0);
  const double ARM_LENGTH = 0.90;  // ~half is inside the body
  const double ARM_RADIUS = 0.16;
  const double LEG_LENGTH = 0.70;
  const double LEG_RADIUS = 0.18;

  const Eigen::Vector3f ORANGE(0.95f, 0.55f, 0.25f);

  // Unit sphere -> ellipsoid that fills a canonical bone of this length:
  // centered at (length/2, 0, 0), half-length along x, `radius` in y and z.
  Eigen::Affine3d limb_shape(double length, double radius)
  {
    return Eigen::Translation3d(length / 2.0, 0, 0) *
      Eigen::Scaling(length / 2.0, radius, radius);
  }

  // Rest transform for a bone starting at `joint`, with the canonical +x axis
  // turned by `rotation` so the bone points the right way.
  Eigen::Affine3d rest_at(const Eigen::Vector3d & joint, const Eigen::Matrix3d & rotation)
  {
    Eigen::Affine3d rest = Eigen::Affine3d::Identity();
    rest.linear() = rotation;
    rest.translation() = joint;
    return rest;
  }

  // Thickness of each bone's limb (BODY is drawn separately)
  double limb_radius(int bone)
  {
    switch(bone)
    {
      case RIGHT_ARM: case LEFT_ARM: return ARM_RADIUS;
      case RIGHT_LEG: case LEFT_LEG: return LEG_RADIUS;
      default: return 0.0;
    }
  }
}

Skeleton make_creature_skeleton()
{
  // Rotations that turn the canonical +x bone into each rest direction
  const Eigen::Matrix3d point_right = Eigen::Matrix3d::Identity();
  // 180 deg about y: +x -> -x, and +y stays up, so a positive middle Euler
  // angle raises the left arm too (both arms bend the same way)
  const Eigen::Matrix3d point_left =
    Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitY()).toRotationMatrix();
  // -90 deg about z: +x -> -y (down)
  const Eigen::Matrix3d point_down =
    Eigen::AngleAxisd(-M_PI / 2.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();

  // Order must match the CreatureBone enum
  Skeleton skeleton;
  // BODY: root bone at the origin (length 0, it only carries the body)
  skeleton.emplace_back(-1, -1, Eigen::Affine3d::Identity(), 0.0);
  skeleton.emplace_back(BODY, -1, rest_at(SHOULDER_R, point_right), ARM_LENGTH); // RIGHT_ARM
  skeleton.emplace_back(BODY, -1, rest_at(SHOULDER_L, point_left),  ARM_LENGTH); // LEFT_ARM
  skeleton.emplace_back(BODY, -1, rest_at(HIP_R, point_down), LEG_LENGTH);       // RIGHT_LEG
  skeleton.emplace_back(BODY, -1, rest_at(HIP_L, point_down), LEG_LENGTH);       // LEFT_LEG
  return skeleton;
}

std::vector<Eigen::Vector3d> creature_pose(double t)
{
  // Everything starts at its rest pose
  std::vector<Eigen::Vector3d> xzx(NUM_BONES, Eigen::Vector3d::Zero());

  // Right arm waves between LOW and HIGH degrees (0 = straight out, 90 = up).
  // Past ~95 deg the arm swings back over the body and disappears inside it,
  // so the top of the wave stops just short of vertical.
  const double LOW = 15.0, HIGH = 85.0;
  const double mid = 0.5 * (LOW + HIGH);
  const double amp = 0.5 * (HIGH - LOW);
  const double phase = 2.0 * M_PI * t / WAVE_PERIOD;
  xzx[RIGHT_ARM](1) = mid - amp * std::cos(phase);

  return xzx;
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
  // Limbs: ellipsoid along each bone, placed by rest pose then joint pose
  for(int i = RIGHT_ARM; i < NUM_BONES; i++)
  {
    const Bone & b = skeleton[i];
    Part p;
    p.model = (T[i] * b.rest_T * limb_shape(b.length, limb_radius(i)))
      .matrix().cast<float>();
    p.color = ORANGE;
    parts.push_back(p);
  }
  return parts;
}
