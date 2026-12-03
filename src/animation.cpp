// The creature's animation, as keyframes.
//
// Every animated value has a "track": a list of (time, value) keys. A7's
// catmull_rom_interpolation() turns each track into a smooth curve that
// passes through every key. To change the animation, edit the keys below.
//
// Tips for writing keys:
//   * Times must go up. Every track should end at ANIMATION_LENGTH with the
//     same value it starts with, so the loop has no jump.
//   * To hold still, repeat a value: two equal keys in a row. Put the repeat
//     shortly after a move (e.g. 0.2 s), or Catmull-Rom will drift a little
//     past the value before coming back.
//   * Catmull-Rom can overshoot a fast move slightly. For limbs that reads
//     as follow-through; values that must stay in range (blink) are clamped.

#include "creature.h"
#include "catmull_rom_interpolation.h"
#include <algorithm>
#include <utility>
#include <vector>

using Track = std::vector<std::pair<double, Eigen::Vector3d> >;

const double ANIMATION_LENGTH = 4.0;

namespace
{
  // Key helpers: an angle or number goes in x; a 2D look direction in x,y
  std::pair<double, Eigen::Vector3d> key(double t, double v)
  {
    return {t, Eigen::Vector3d(v, 0, 0)};
  }
  std::pair<double, Eigen::Vector3d> key(double t, double x, double y, double z = 0)
  {
    return {t, Eigen::Vector3d(x, y, z)};
  }

  // ---- Arms: the middle xzx angle in degrees (0 = straight out, 90 = up).
  // Stay below ~95, or the arm swings back inside the body.
  const Track RIGHT_ARM_Z = {
    key(0.0, 15), key(0.3, 15),
    key(0.8, 80), key(1.2, 35),   // wave...
    key(1.6, 80), key(2.1, 15),   // ...and wave
    key(2.4, 15),
    key(2.65, 5),                 // dip down: anticipation before the hop
    key(3.0, 70),                 // arms fly up in the air
    key(3.35, 20), key(3.6, 15),
    key(4.0, 15)};
  const Track LEFT_ARM_Z = {
    key(0.0, 15), key(2.4, 15),
    key(2.65, 5), key(3.0, 70),
    key(3.35, 20), key(3.6, 15),
    key(4.0, 15)};

  // ---- Legs: middle angle; + swings the right leg outward, - the left
  const Track RIGHT_LEG_Z = {
    key(0.0, 0), key(2.7, 0), key(3.0, 15), key(3.25, 0), key(4.0, 0)};
  const Track LEFT_LEG_Z = {
    key(0.0, 0), key(2.7, 0), key(3.0, -15), key(3.25, 0), key(4.0, 0)};

  // ---- Body: hop height (y) in body radii
  const Track BODY_OFFSET = {
    key(0.0, 0, 0), key(2.6, 0, 0),
    key(3.0, 0, 0.55),            // top of the hop
    key(3.25, 0, 0), key(3.4, 0, 0),
    key(4.0, 0, 0)};

  // ---- Body: squash (1 = normal, < 1 flat, > 1 tall)
  const Track SQUASH = {
    key(0.0, 1.0), key(2.4, 1.0),
    key(2.65, 0.82),              // crouch before jumping
    key(2.85, 1.12),              // stretch on the way up
    key(3.05, 1.0),
    key(3.25, 1.0),
    key(3.32, 0.72),              // land: big squash
    key(3.5, 1.06),               // spring back past normal...
    key(3.65, 1.0),               // ...and settle
    key(4.0, 1.0)};

  // ---- Eyes: blink (0 open, 1 shut)
  const Track BLINK = {
    key(0.0, 0), key(1.75, 0), key(1.83, 1), key(1.91, 0),   // a normal blink
    key(3.25, 0), key(3.3, 1), key(3.45, 1), key(3.55, 0),   // squeeze shut on landing
    key(4.0, 0)};

  // ---- Eyes: look direction (x = screen right, y = up), in [-1, 1]
  const Track LOOK = {
    key(0.0, 0, 0), key(2.4, 0, 0),
    key(2.6, 0, 0.7),             // glance up before the hop
    key(3.25, 0, 0.7),
    key(3.5, 0, 0), key(4.0, 0, 0)};

  Eigen::Vector3d at(const Track & track, double t)
  {
    return catmull_rom_interpolation(track, t);
  }
}

CreaturePose creature_pose(double t)
{
  CreaturePose pose;
  pose.xzx.assign(NUM_BONES, Eigen::Vector3d::Zero());

  // Joint angles: only the middle (z) Euler angle is animated so far
  pose.xzx[RIGHT_ARM](1) = at(RIGHT_ARM_Z, t).x();
  pose.xzx[LEFT_ARM](1)  = at(LEFT_ARM_Z, t).x();
  pose.xzx[RIGHT_LEG](1) = at(RIGHT_LEG_Z, t).x();
  pose.xzx[LEFT_LEG](1)  = at(LEFT_LEG_Z, t).x();

  pose.body_offset = at(BODY_OFFSET, t);
  pose.squash = at(SQUASH, t).x();
  pose.blink = std::min(std::max(at(BLINK, t).x(), 0.0), 1.0);
  pose.look = at(LOOK, t).head<2>();
  return pose;
}
