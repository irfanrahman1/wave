#ifndef CREATURE_H
#define CREATURE_H
#include "Skeleton.h"
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <vector>

// One drawable piece of the creature: the unit sphere mesh, placed in the
// world by `model`, drawn in `color`.
struct Part
{
  Eigen::Matrix4f model;
  Eigen::Vector3f color;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
using Parts = std::vector<Part, Eigen::aligned_allocator<Part> >;

// Bone indices in the creature's skeleton
enum CreatureBone
{
  BODY = 0,       // root, at the body's center
  RIGHT_ARM = 1,  // child of BODY, starts at the right shoulder (+x)
  LEFT_ARM = 2,   // child of BODY, starts at the left shoulder (-x)
  RIGHT_LEG = 3,  // child of BODY, starts at the right hip, points down
  LEFT_LEG = 4,   // child of BODY, starts at the left hip, points down
  NUM_BONES
};

// Build the creature's skeleton in its rest pose, using A7's Bone convention:
// a "canonical" bone runs from the origin to (length,0,0) along +x, and
// rest_T moves it to where it sits on the creature.
Skeleton make_creature_skeleton();

// Length of one wave cycle, in seconds. The pose at t and t + WAVE_PERIOD is
// identical, so the animation loops seamlessly.
const double WAVE_PERIOD = 2.0;

// Joint angles for every bone at time t (seconds), as A7 xzx Euler angles in
// degrees, indexed by CreatureBone. Copy them into skeleton[i].xzx.
//
// For now only the right arm moves: its middle angle follows
//   angle(t) = mid - amp * cos(2*pi*t / WAVE_PERIOD)
// which starts low at t = 0, is level at a quarter period, reaches the top at
// half a period, and comes back down, smoothly, with no jump at the loop.
std::vector<Eigen::Vector3d> creature_pose(double t);

// Turn a (posed) skeleton into drawable parts.
//
// Each limb is the unit sphere stretched along the canonical bone (from x=0
// to x=length), then placed by the bone's rest transform and its pose:
//
//   model = T[i] * rest_T[i] * shape
//
// where T comes from A7's forward_kinematics().
Parts creature_parts(const Skeleton & skeleton);

#endif
