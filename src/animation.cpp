// "Shy hello": the creature's 30-second animation, as keyframes.
//
//   0 -  4 s  Idle. Breathing, looking down at the ground, a blink.
//   4 -  9 s  Notices you. Eyes snap to the camera, a small, hesitant wave.
//   9 - 16 s  Gets brave. Three happy hops, then a big two-arm wave.
//  16 - 21 s  Jumps way too high, leaves the frame, crashes down, dizzy.
//  21 - 27 s  Embarrassed. Blushes, looks away, sways, peeks back, tiny wave.
//  27 - 30 s  Settles back into the idle pose, so the video loops.
//
// Every animated value has a "track": a list of (time, value) keys. A7's
// catmull_rom_interpolation() turns each track into a smooth curve that
// passes through every key. To change the animation, edit the keys below.
//
// Tips for writing keys:
//   * Times must go up. Every track ends at ANIMATION_LENGTH with the value it
//     starts with, so the loop has no jump.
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

const double ANIMATION_LENGTH = 30.0;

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

  // Hop timing used by several tracks (takeoff, peak, landing)
  //   hop 1:  9.60  9.85 10.10
  //   hop 2: 10.50 10.80 11.05
  //   hop 3: 11.45 11.75 12.00
  //   big jump: 16.55, peak 17.30 (off screen), lands 17.80

  // ---- Arms: the middle xzx angle in degrees (0 = straight out, 90 = up,
  // negative = down). Stay below ~95, or the arm swings back inside the body.
  const Track RIGHT_ARM_Z = {
    // idle: arms relaxed, hanging down
    key(0.0, -20), key(3.8, -20),
    // notices you: a little jolt
    key(4.3, 0), key(4.8, -10), key(5.4, -10),
    // shy wave: low and hesitant
    key(5.8, 30), key(6.3, 45), key(6.7, 28), key(7.1, 45), key(7.5, 28),
    key(7.9, 42), key(8.5, -5), key(8.9, -5),
    // three hops: arms fly up at each peak
    key(9.4, -10), key(9.85, 75), key(10.1, 30), key(10.45, 20),
    key(10.8, 80), key(11.05, 30), key(11.4, 20), key(11.75, 80),
    key(12.0, 35), key(12.3, 35),
    // big wave (the left arm is out of step with this one)
    key(12.6, 85), key(13.1, 35), key(13.6, 85), key(14.1, 35),
    key(14.6, 85), key(15.1, 35), key(15.5, 20), key(15.9, 20),
    // big jump: swing back, fling up, flail, slap down, wobble
    key(16.4, -25), key(16.8, 85), key(17.5, 60), key(17.85, 0),
    key(18.1, 20), key(18.3, 5), key(18.6, 15), key(19.0, 10), key(20.5, 10),
    // embarrassed: arms in, then a tiny wave while peeking
    key(21.0, -15), key(21.8, -15),
    key(22.3, 25), key(22.7, 10), key(23.1, 25), key(23.5, 10), key(23.9, 22),
    key(24.5, -15), key(26.8, -15),
    // settle back to idle
    key(27.5, -20), key(30.0, -20)};

  const Track LEFT_ARM_Z = {
    key(0.0, -20), key(3.8, -20),
    key(4.3, 0), key(4.8, -10), key(8.9, -10),
    key(9.4, -10), key(9.85, 75), key(10.1, 30), key(10.45, 20),
    key(10.8, 80), key(11.05, 30), key(11.4, 20), key(11.75, 80),
    key(12.0, 35), key(12.3, 35),
    key(12.6, 35), key(13.1, 85), key(13.6, 35), key(14.1, 85),
    key(14.6, 35), key(15.1, 85), key(15.5, 20), key(15.9, 20),
    key(16.4, -25), key(16.8, 85), key(17.5, 60), key(17.85, 0),
    key(18.1, 20), key(18.3, 5), key(18.6, 15), key(19.0, 10), key(20.5, 10),
    key(21.0, -25), key(26.8, -25),
    key(27.5, -20), key(30.0, -20)};

  // ---- Legs: middle angle; + swings the right leg outward, - the left
  const Track RIGHT_LEG_Z = {
    key(0.0, 0), key(9.6, 0),
    key(9.85, 12), key(10.1, 0), key(10.8, 12), key(11.05, 0),
    key(11.75, 12), key(12.0, 0),
    key(16.6, 0), key(17.2, 25), key(17.75, 0),
    key(21.0, 0), key(21.5, -6), key(26.8, -6),   // shy: knees together
    key(27.5, 0), key(30.0, 0)};
  const Track LEFT_LEG_Z = {
    key(0.0, 0), key(9.6, 0),
    key(9.85, -12), key(10.1, 0), key(10.8, -12), key(11.05, 0),
    key(11.75, -12), key(12.0, 0),
    key(16.6, 0), key(17.2, -25), key(17.75, 0),
    key(21.0, 0), key(21.5, 6), key(26.8, 6),
    key(27.5, 0), key(30.0, 0)};

  // ---- Body lean: middle angle of the BODY bone, tilts the whole creature
  const Track BODY_Z = {
    key(0.0, 0), key(17.9, 0),
    key(18.2, 8), key(18.6, -8), key(19.0, 6), key(19.4, -4),   // dizzy wobble
    key(19.8, 2), key(20.2, 0), key(21.0, 0),
    key(21.5, 6), key(22.5, -6), key(23.5, 6), key(24.5, -6),   // shy sway
    key(25.5, 4), key(26.5, 0), key(30.0, 0)};

  // ---- Hop height (y) in body radii. The frame's top edge is about 2 units
  // above the body's center, so 3.6 takes the whole creature out of frame.
  const Track BODY_OFFSET = {
    key(0.0, 0, 0), key(9.6, 0, 0),
    key(9.85, 0, 0.35), key(10.1, 0, 0), key(10.5, 0, 0),
    key(10.8, 0, 0.35), key(11.05, 0, 0), key(11.45, 0, 0),
    key(11.75, 0, 0.35), key(12.0, 0, 0), key(12.15, 0, 0),
    key(16.4, 0, 0), key(16.55, 0, 0),
    key(17.3, 0, 3.6),                       // way too high: gone
    key(17.8, 0, 0), key(17.95, 0, 0),       // crash
    key(30.0, 0, 0)};

  // ---- Squash (1 = normal, < 1 flat, > 1 tall), about the feet
  const Track SQUASH = {
    // idle breathing
    key(0.0, 1.0), key(1.0, 1.03), key(2.0, 1.0), key(3.0, 1.03), key(3.8, 1.0),
    // perks up when it notices you
    key(4.2, 1.08), key(4.5, 0.97), key(4.8, 1.0), key(9.2, 1.0),
    // hops: crouch, stretch up, land squashed, recover
    key(9.45, 0.85), key(9.65, 1.1), key(9.85, 1.0), key(10.05, 1.0),
    key(10.15, 0.85), key(10.3, 0.95), key(10.45, 0.88), key(10.6, 1.08),
    key(10.8, 1.0), key(11.0, 1.0), key(11.1, 0.85), key(11.25, 0.95),
    key(11.4, 0.88), key(11.55, 1.08), key(11.75, 1.0), key(11.95, 1.0),
    key(12.05, 0.85), key(12.25, 1.03), key(12.4, 1.0), key(16.0, 1.0),
    // big jump: deep crouch, big stretch, falling stretched, huge squash
    key(16.4, 0.68), key(16.6, 1.25), key(16.9, 1.05), key(17.6, 1.1),
    key(17.85, 0.55), key(18.1, 1.15), key(18.3, 0.9), key(18.5, 1.05),
    key(18.7, 0.97), key(18.9, 1.0), key(21.0, 1.0),
    // embarrassed: shrinks a little
    key(21.4, 0.96), key(26.8, 0.96),
    key(27.5, 1.0), key(28.5, 1.03), key(29.3, 1.0), key(30.0, 1.0)};

  // ---- Eyes: blink (0 open, 1 shut; in between = squint)
  const Track BLINK = {
    key(0.0, 0), key(2.4, 0), key(2.48, 1), key(2.56, 0),
    key(4.1, 0), key(4.17, 1), key(4.24, 0),           // blink of surprise
    key(6.9, 0), key(6.97, 1), key(7.04, 0),
    key(12.6, 0), key(12.8, 0.85), key(14.8, 0.85),    // happy squint ^^
    key(15.0, 0),
    key(17.8, 0), key(17.85, 1), key(18.5, 1), key(18.7, 0),  // ouch
    key(23.0, 0), key(23.08, 1), key(23.16, 0),
    key(28.2, 0), key(28.28, 1), key(28.36, 0),
    key(30.0, 0)};

  // ---- Eyes: look direction (x = screen right, y = up), in [-1, 1]
  const Track LOOK = {
    key(0.0, -0.6, -0.3), key(3.9, -0.6, -0.3),        // idle: at the ground
    key(4.15, 0, 0), key(5.2, 0, 0),                   // notices you!
    key(5.6, 0, -0.35), key(6.4, 0, 0),                // shy glances
    key(7.2, 0, -0.3), key(8.0, 0, 0), key(8.8, 0, 0),
    key(9.0, 0, 0.2), key(12.4, 0, 0.2), key(12.6, 0, 0), key(15.9, 0, 0),
    key(16.2, 0, 0.8), key(17.0, 0, 0.8),              // eyes on the sky
    key(17.8, 0, 0),
    key(18.4, 0.6, 0), key(18.8, 0, 0.6), key(19.2, -0.6, 0),  // dizzy circle
    key(19.6, 0, -0.6), key(20.0, 0.4, 0), key(20.4, 0, 0), key(20.8, 0, 0),
    key(21.3, 0.75, -0.4), key(22.0, 0.75, -0.4),      // looks away...
    key(23.5, 0.2, -0.1), key(24.0, 0.75, -0.4),       // ...peeks back
    key(26.8, 0.75, -0.4),
    key(28.0, -0.6, -0.3), key(30.0, -0.6, -0.3)};

  // ---- Cheeks: blush (0 none, 1 full). Only when embarrassed.
  const Track BLUSH = {
    key(0.0, 0), key(20.6, 0),
    key(21.2, 1), key(26.6, 1),
    key(27.4, 0), key(30.0, 0)};

  Eigen::Vector3d at(const Track & track, double t)
  {
    return catmull_rom_interpolation(track, t);
  }
}

CreaturePose creature_pose(double t)
{
  CreaturePose pose;
  pose.xzx.assign(NUM_BONES, Eigen::Vector3d::Zero());

  // Joint angles: only the middle (z) Euler angle is animated
  pose.xzx[BODY](1)      = at(BODY_Z, t).x();
  pose.xzx[RIGHT_ARM](1) = at(RIGHT_ARM_Z, t).x();
  pose.xzx[LEFT_ARM](1)  = at(LEFT_ARM_Z, t).x();
  pose.xzx[RIGHT_LEG](1) = at(RIGHT_LEG_Z, t).x();
  pose.xzx[LEFT_LEG](1)  = at(LEFT_LEG_Z, t).x();

  pose.body_offset = at(BODY_OFFSET, t);
  pose.squash = at(SQUASH, t).x();
  pose.blink = std::min(std::max(at(BLINK, t).x(), 0.0), 1.0);
  pose.look = at(LOOK, t).head<2>();
  pose.blush = std::min(std::max(at(BLUSH, t).x(), 0.0), 1.0);
  return pose;
}
