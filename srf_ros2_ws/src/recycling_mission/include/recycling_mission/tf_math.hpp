#pragma once

#include <cmath>

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <geometry_msgs/msg/vector3.hpp>

#include "recycling_mission/types.hpp"

namespace recycling_mission::tfmath {

constexpr double kPi = 3.14159265358979323846;
inline const geometry_msgs::msg::Transform kIdentity{};

inline geometry_msgs::msg::Quaternion normalize(
    const geometry_msgs::msg::Quaternion& q) {
  const double norm =
      std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  if (norm == 0.0) {
    return recycling_mission::quat(0.0, 0.0, 0.0, 1.0);
  }
  return recycling_mission::quat(q.x / norm, q.y / norm, q.z / norm,
                                 q.w / norm);
}

inline geometry_msgs::msg::Quaternion conjugate(
    const geometry_msgs::msg::Quaternion& q) {
  return recycling_mission::quat(-q.x, -q.y, -q.z, q.w);
}

inline geometry_msgs::msg::Quaternion multiply(
    const geometry_msgs::msg::Quaternion& a,
    const geometry_msgs::msg::Quaternion& b) {
  return recycling_mission::quat(
      a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
      a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
      a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
      a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z);
}

inline geometry_msgs::msg::Vector3 rotate(
    const geometry_msgs::msg::Quaternion& q,
    const geometry_msgs::msg::Vector3& v) {
  const auto r = multiply(
      multiply(q, recycling_mission::quat(v.x, v.y, v.z, 0.0)), conjugate(q));
  return recycling_mission::vec3(r.x, r.y, r.z);
}

inline geometry_msgs::msg::Quaternion from_axis_angle(
    const geometry_msgs::msg::Vector3& axis, double angle) {
  const double norm =
      std::sqrt(axis.x * axis.x + axis.y * axis.y + axis.z * axis.z);
  if (norm == 0.0) {
    return recycling_mission::quat(0.0, 0.0, 0.0, 1.0);
  }
  const double s = std::sin(angle / 2.0) / norm;
  return recycling_mission::quat(axis.x * s, axis.y * s, axis.z * s,
                                 std::cos(angle / 2.0));
}

inline geometry_msgs::msg::Quaternion from_rpy(double roll, double pitch,
                                               double yaw) {
  const auto qx = from_axis_angle(recycling_mission::vec3(1.0, 0.0, 0.0), roll);
  const auto qy = from_axis_angle(recycling_mission::vec3(0.0, 1.0, 0.0), pitch);
  const auto qz = from_axis_angle(recycling_mission::vec3(0.0, 0.0, 1.0), yaw);
  return multiply(qz, multiply(qy, qx));
}

inline geometry_msgs::msg::Transform compose(
    const geometry_msgs::msg::Transform& outer,
    const geometry_msgs::msg::Transform& inner) {
  const auto moved = rotate(outer.rotation, inner.translation);
  return recycling_mission::transform(
      recycling_mission::vec3(outer.translation.x + moved.x,
                              outer.translation.y + moved.y,
                              outer.translation.z + moved.z),
      normalize(multiply(outer.rotation, inner.rotation)));
}

inline geometry_msgs::msg::Transform inverse(
    const geometry_msgs::msg::Transform& t) {
  const auto q = conjugate(t.rotation);
  const auto v = rotate(q, t.translation);
  return recycling_mission::transform(recycling_mission::vec3(-v.x, -v.y, -v.z),
                                      q);
}

inline geometry_msgs::msg::Vector3 apply_transform(
    const geometry_msgs::msg::Transform& t,
    const geometry_msgs::msg::Vector3& point) {
  const auto r = rotate(t.rotation, point);
  return recycling_mission::vec3(r.x + t.translation.x,
                                 r.y + t.translation.y,
                                 r.z + t.translation.z);
}

inline geometry_msgs::msg::Point apply_transform(
    const geometry_msgs::msg::Transform& t,
    const geometry_msgs::msg::Point& point) {
  const auto r = apply_transform(t, recycling_mission::vec3(point.x, point.y, point.z));
  return recycling_mission::point(r.x, r.y, r.z);
}

inline geometry_msgs::msg::Quaternion slerp(
    const geometry_msgs::msg::Quaternion& a_in,
    const geometry_msgs::msg::Quaternion& b_in, double ratio) {
  auto b = b_in;
  double dot = a_in.x * b.x + a_in.y * b.y + a_in.z * b.z + a_in.w * b.w;
  if (dot < 0.0) {
    b = recycling_mission::quat(-b.x, -b.y, -b.z, -b.w);
    dot = -dot;
  }
  if (dot > 0.9995) {
    return normalize(recycling_mission::quat(
        a_in.x + ratio * (b.x - a_in.x), a_in.y + ratio * (b.y - a_in.y),
        a_in.z + ratio * (b.z - a_in.z), a_in.w + ratio * (b.w - a_in.w)));
  }
  const double theta = std::acos(dot);
  const double sin_theta = std::sin(theta);
  const double wa = std::sin((1.0 - ratio) * theta) / sin_theta;
  const double wb = std::sin(ratio * theta) / sin_theta;
  return recycling_mission::quat(
      wa * a_in.x + wb * b.x, wa * a_in.y + wb * b.y,
      wa * a_in.z + wb * b.z, wa * a_in.w + wb * b.w);
}

inline geometry_msgs::msg::Transform interpolate(
    const geometry_msgs::msg::Transform& a,
    const geometry_msgs::msg::Transform& b, double ratio) {
  return recycling_mission::transform(
      recycling_mission::vec3(
          a.translation.x + ratio * (b.translation.x - a.translation.x),
          a.translation.y + ratio * (b.translation.y - a.translation.y),
          a.translation.z + ratio * (b.translation.z - a.translation.z)),
      slerp(a.rotation, b.rotation, ratio));
}

struct Rpy {
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
};

inline Rpy to_rpy(const geometry_msgs::msg::Quaternion& q_in) {
  const auto q = normalize(q_in);
  const double sin_pitch = 2.0 * (q.w * q.y - q.z * q.x);
  if (std::abs(sin_pitch) >= 1.0 - 1e-12) {
    return {0.0, std::copysign(kPi / 2.0, sin_pitch),
            std::atan2(-2.0 * (q.x * q.y - q.w * q.z),
                       1.0 - 2.0 * (q.x * q.x + q.z * q.z))};
  }
  return {std::atan2(2.0 * (q.w * q.x + q.y * q.z),
                     1.0 - 2.0 * (q.x * q.x + q.y * q.y)),
          std::asin(sin_pitch),
          std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                     1.0 - 2.0 * (q.y * q.y + q.z * q.z))};
}

inline geometry_msgs::msg::Quaternion from_yaw(double yaw) {
  return recycling_mission::quat(0.0, 0.0, std::sin(yaw / 2.0),
                                 std::cos(yaw / 2.0));
}

inline double yaw_of(const geometry_msgs::msg::Quaternion& q) {
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

}  // namespace recycling_mission::tfmath
