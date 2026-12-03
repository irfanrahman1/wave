#include "creature.h"
#include "forward_kinematics.h"
#include <algorithm>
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

  // ---- Face ----
  const double EYE_X = 0.30;   // half the distance between the eyes
  const double EYE_Y = 0.22;   // height of the eyes on the body
  const Eigen::Vector3d EYE_RADII(0.11, 0.16, 0.07);  // width, height, depth
  const Eigen::Vector3f EYE_COLOR(0.12f, 0.07f, 0.06f);
  const Eigen::Vector3f GLINT_COLOR(1.0f, 1.0f, 1.0f);

  // An eye on the `side` (+1 = creature's right / screen right) of the body,
  // in body coordinates. `look` slides the eye across the surface, `blink`
  // squashes it shut. Returns the eye and its glint.
  Parts eye_parts(double side, double blink, const Eigen::Vector2d & look)
  {
    // Point on the unit sphere where the eye sits
    const double x = side * EYE_X + 0.12 * look(0);
    const double y = EYE_Y + 0.10 * look(1);
    const Eigen::Vector3d n(x, y, std::sqrt(std::max(0.0, 1.0 - x * x - y * y)));

    // Frame with z along the surface normal, so the eye lies flat on the body
    Eigen::Matrix3d R;
    R.col(2) = n;
    R.col(0) = Eigen::Vector3d::UnitY().cross(n).normalized();
    R.col(1) = n.cross(R.col(0));
    Eigen::Affine3d frame = Eigen::Affine3d::Identity();
    frame.linear() = R;
    frame.translation() = 0.97 * n;  // slightly sunk in, so no gap at the edge

    const double open = 1.0 - 0.92 * std::min(std::max(blink, 0.0), 1.0);
    Parts out;
    {
      Part p;
      p.model = (frame * Eigen::Scaling(EYE_RADII(0), EYE_RADII(1) * open, EYE_RADII(2)))
        .matrix().cast<float>();
      p.color = EYE_COLOR;
      out.push_back(p);
    }
    if(open > 0.5)  // the glint disappears while the eye is shut
    {
      Part p;
      p.model = (frame * Eigen::Translation3d(-0.035, 0.06 * open, 0.05) *
        Eigen::Scaling(0.035)).matrix().cast<float>();
      p.color = GLINT_COLOR;
      out.push_back(p);
    }
    return out;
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

CreaturePose creature_pose(double t)
{
  // Everything starts at its rest pose
  CreaturePose pose;
  pose.xzx.assign(NUM_BONES, Eigen::Vector3d::Zero());

  // Right arm waves between LOW and HIGH degrees (0 = straight out, 90 = up).
  // Past ~95 deg the arm swings back over the body and disappears inside it,
  // so the top of the wave stops just short of vertical.
  const double LOW = 15.0, HIGH = 85.0;
  const double mid = 0.5 * (LOW + HIGH);
  const double amp = 0.5 * (HIGH - LOW);
  const double phase = 2.0 * M_PI * t / WAVE_PERIOD;
  pose.xzx[RIGHT_ARM](1) = mid - amp * std::cos(phase);

  // One quick blink per cycle, centered at 1.8 s: shut for ~0.16 s in total
  const double tc = std::fmod(t, WAVE_PERIOD);
  pose.blink = std::max(0.0, 1.0 - std::abs(tc - 1.8) / 0.08);

  return pose;
}

Parts creature_parts(const Skeleton & skeleton, const CreaturePose & pose)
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
  // Eyes: dark ovals on the front of the body, each with a white glint
  for(const double side : {+1.0, -1.0})
  {
    for(const Part & p : eye_parts(side, pose.blink, pose.look))
    {
      Part q = p;
      q.model = T[BODY].matrix().cast<float>() * p.model;  // ride on the body
      parts.push_back(q);
    }
  }
  return parts;
}
