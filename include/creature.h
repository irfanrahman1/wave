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

// Everything that changes over time: the skeleton's joint angles plus the
// face, which isn't part of the skeleton.
struct CreaturePose
{
  // A7 xzx Euler angles in degrees, indexed by CreatureBone.
  // Copy them into skeleton[i].xzx.
  std::vector<Eigen::Vector3d> xzx;
  // 0 = eyes open, 1 = eyes shut
  double blink = 0.0;
  // Where the eyes look, in [-1,1] x [-1,1]: (1,0) = to its left (screen
  // right), (0,1) = up. (0,0) = straight at the camera.
  Eigen::Vector2d look = Eigen::Vector2d::Zero();
  // Whole-body motion: offset of the creature (e.g. a hop), and squash
  // (1 = normal, <1 = squashed flat, >1 = stretched tall), about the feet
  Eigen::Vector3d body_offset = Eigen::Vector3d::Zero();
  double squash = 1.0;
  // 0 = no blush, 1 = full pink cheeks
  double blush = 0.0;
};

// The creature's pose at time t (seconds), defined by the keyframes in
// src/animation.cpp. The animation loops every ANIMATION_LENGTH seconds.
CreaturePose creature_pose(double t);
extern const double ANIMATION_LENGTH;

// Turn a posed skeleton and face into drawable parts.
//
// Each limb is the unit sphere stretched along the canonical bone (from x=0
// to x=length), then placed by the bone's rest transform and its pose:
//
//   model = T[i] * rest_T[i] * shape
//
// where T comes from A7's forward_kinematics(). The eyes sit on the front of
// the body and move with the BODY bone.
Parts creature_parts(const Skeleton & skeleton, const CreaturePose & pose);

#endif
