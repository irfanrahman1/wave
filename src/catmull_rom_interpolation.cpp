#include "catmull_rom_interpolation.h"
#include <Eigen/Dense>

Eigen::Vector3d catmull_rom_interpolation(
  const std::vector<std::pair<double, Eigen::Vector3d> > & keyframes,
  double t)
{
  /////////////////////////////////////////////////////////////////////////////
  // Replace with your code
  int n = keyframes.size();
  if (n == 0) {
      return Eigen::Vector3d(0,0,0);
  }
  if (n == 1) {
      return keyframes[0].second;
  }

  // loop the animation
  double t_end = keyframes[n-1].first;
  if (t_end > 0) {
      t = fmod(t, t_end);
  }
  if (t <= keyframes[0].first) {
      return keyframes[0].second;
  }
  if (t >= t_end) {
      return keyframes[n-1].second;
  }

  // find i so that t is between key i and key i+1
  int i = 0;
  while (keyframes[i+1].first < t) {
      i++;
  }

  double t0 = keyframes[i].first;
  double t1 = keyframes[i+1].first;
  Eigen::Vector3d p0 = keyframes[i].second;
  Eigen::Vector3d p1 = keyframes[i+1].second;

  // slope at key i
  Eigen::Vector3d m0;
  if (i == 0) {
      m0 = (p1 - p0) / (t1 - t0);
  }
  else {
      m0 = (p1 - keyframes[i-1].second) / (t1 - keyframes[i-1].first);
  }

  // slope at key i+1
  Eigen::Vector3d m1;
  if (i + 2 >= n) {
      m1 = (p1 - p0) / (t1 - t0);
  }
  else {
      m1 = (keyframes[i+2].second - p0) / (keyframes[i+2].first - t0);
  }

  // cubic Hermite curve between p0 and p1
  double dt = t1 - t0;
  double s = (t - t0) / dt;
  double h00 = 2*s*s*s - 3*s*s + 1;
  double h10 = s*s*s - 2*s*s + s;
  double h01 = -2*s*s*s + 3*s*s;
  double h11 = s*s*s - s*s;

  return h00 * p0 + h10 * dt * m0 + h01 * p1 + h11 * dt * m1;
  /////////////////////////////////////////////////////////////////////////////
}
