#ifndef FAST_LIO__BOOTSTRAP_MOTION_HPP_
#define FAST_LIO__BOOTSTRAP_MOTION_HPP_

#include <algorithm>
#include <cmath>
#include <iterator>
#include <optional>
#include <vector>

#include <Eigen/Geometry>

namespace fast_lio::headless
{

struct BodyMotion
{
  double stamp;
  Eigen::Vector3d velocity;
  Eigen::Vector3d angular_velocity;
};

struct BootstrapPose
{
  double stamp;
  Eigen::Vector3d position;
  Eigen::Quaterniond rotation;
};

// Integrate a short measured body-twist trajectory backwards from the first
// already-deskewed scan. This is an export estimate, never an estimator input.
inline std::optional<std::vector<BootstrapPose>> bootstrap_trajectory(
  const std::vector<BodyMotion> & samples, double start, const BootstrapPose & anchor)
{
  constexpr double max_span = 1.0;
  // Split files can start before the first recorded vehicle twist. Bound
  // this constant-twist estimate to the initializer's 200 ms prior window.
  constexpr double max_edge_hold = 0.200;
  constexpr double max_sample_gap = 0.250;
  constexpr double max_step = 0.005;
  const double span = anchor.stamp - start;
  if (!(span > 0.0 && span <= max_span) || samples.size() < 2 ||
    !anchor.position.allFinite() || !anchor.rotation.coeffs().allFinite() ||
    std::abs(anchor.rotation.norm() - 1.0) > 1e-6)
  {
    return std::nullopt;
  }

  const auto before = std::upper_bound(
    samples.begin(), samples.end(), start,
    [](double time, const BodyMotion & sample) {return time < sample.stamp;});
  const auto first = before == samples.begin() ? before : std::prev(before);
  auto last = std::lower_bound(
    first, samples.end(), anchor.stamp,
    [](const BodyMotion & sample, double time) {return sample.stamp < time;});
  if (last == samples.end()) {
    --last;
  }
  if (last <= first || first->stamp - start > max_edge_hold ||
    anchor.stamp - last->stamp > max_edge_hold)
  {
    return std::nullopt;
  }
  for (auto it = first; it <= last; ++it) {
    if (it->velocity.norm() > 60.0 || !it->velocity.allFinite() ||
      it->angular_velocity.norm() > 3.0 || !it->angular_velocity.allFinite() ||
      (it != first && !(it->stamp > std::prev(it)->stamp &&
      it->stamp - std::prev(it)->stamp <= max_sample_gap)))
    {
      return std::nullopt;
    }
  }
  // Leave truly stationary startup output as it was.
  if (std::none_of(first, std::next(last), [](const BodyMotion & motion) {
      return motion.velocity.norm() > 0.05 || motion.angular_velocity.norm() > 0.01;
    }))
  {
    return std::vector<BootstrapPose>{};
  }

  const auto count = static_cast<int>(std::ceil(span / max_step));
  std::vector<BootstrapPose> path(count + 1);
  path.back() = anchor;
  for (int i = count - 1; i >= 0; --i) {
    const auto & next = path[i + 1];
    const double stamp = start + span * i / count;
    const double dt = stamp - next.stamp;
    const double midpoint = next.stamp + 0.5 * dt;
    const auto high = std::lower_bound(
      first, std::next(last), midpoint,
      [](const BodyMotion & sample, double time) {return sample.stamp < time;});
    Eigen::Vector3d velocity;
    Eigen::Vector3d omega;
    if (high == first || high == std::next(last)) {
      const auto & edge = high == first ? *first : *last;
      velocity = edge.velocity;
      omega = edge.angular_velocity;
    } else {
      const auto & low = *std::prev(high);
      const double weight = (midpoint - low.stamp) / (high->stamp - low.stamp);
      velocity = low.velocity + weight * (high->velocity - low.velocity);
      omega = low.angular_velocity + weight * (high->angular_velocity - low.angular_velocity);
    }
    Eigen::Quaterniond half_turn = Eigen::Quaterniond::Identity();
    const double speed = omega.norm();
    if (speed > 1e-12) {
      half_turn = Eigen::AngleAxisd(0.5 * dt * speed, omega / speed);
    }
    const Eigen::Quaterniond mid_rotation = next.rotation * half_turn;
    path[i] = {
      stamp, next.position + dt * (mid_rotation * velocity),
      (mid_rotation * half_turn).normalized()};
  }
  return path;
}

inline BootstrapPose interpolate_bootstrap_pose(
  const std::vector<BootstrapPose> & path, double stamp)
{
  const auto high = std::lower_bound(
    path.begin(), path.end(), stamp,
    [](const BootstrapPose & pose, double time) {return pose.stamp < time;});
  if (high == path.begin()) {
    return path.front();
  }
  if (high == path.end()) {
    return path.back();
  }
  const auto & low = *std::prev(high);
  const double weight = (stamp - low.stamp) / (high->stamp - low.stamp);
  return {
    stamp, low.position + weight * (high->position - low.position),
    low.rotation.slerp(weight, high->rotation)};
}

}  // namespace fast_lio::headless

#endif  // FAST_LIO__BOOTSTRAP_MOTION_HPP_
