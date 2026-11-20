#ifndef ROBOT_NAVIGATION_DIRECTION_PATH_HPP_
#define ROBOT_NAVIGATION_DIRECTION_PATH_HPP_
#include <cmath>
#include <stdexcept>
#include <vector>
#include "nav_msgs/msg/path.hpp"

namespace robot_navigation
{
inline double yaw(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z));
}

// A cusp belongs to both adjoining segments. Drop coincident positions before
// testing the sign of adjacent displacements; the original global path is untouched.
inline std::vector<nav_msgs::msg::Path> directionSegments(const nav_msgs::msg::Path & path)
{
  nav_msgs::msg::Path clean;
  clean.header = path.header;
  for (const auto & p : path.poses) {
    if (!std::isfinite(p.pose.position.x) || !std::isfinite(p.pose.position.y)) {
      throw std::invalid_argument("Non-finite path position");
    }
    if (clean.poses.empty() || std::hypot(
        p.pose.position.x-clean.poses.back().pose.position.x,
        p.pose.position.y-clean.poses.back().pose.position.y) > 1e-6) {
      clean.poses.push_back(p);
    }
  }
  if (clean.poses.empty()) {throw std::invalid_argument("Empty path");}
  std::vector<nav_msgs::msg::Path> result;
  size_t start = 0;
  for (size_t i=1; i+1<clean.poses.size(); ++i) {
    const auto & a=clean.poses[i-1].pose.position;
    const auto & b=clean.poses[i].pose.position;
    const auto & c=clean.poses[i+1].pose.position;
    if ((b.x-a.x)*(c.x-b.x)+(b.y-a.y)*(c.y-b.y) < 0) {
      nav_msgs::msg::Path segment;
      segment.header=clean.header;
      segment.poses.assign(clean.poses.begin()+start, clean.poses.begin()+i+1);
      result.push_back(segment);
      start=i;
    }
  }
  nav_msgs::msg::Path last;
  last.header=clean.header;
  last.poses.assign(clean.poses.begin()+start, clean.poses.end());
  result.push_back(last);
  return result;
}

inline bool atSegmentEnd(const geometry_msgs::msg::Pose & pose,
  const geometry_msgs::msg::Pose & end, double xy, double angle)
{
  const double error=yaw(pose.orientation)-yaw(end.orientation);
  return std::hypot(pose.position.x-end.position.x, pose.position.y-end.position.y) <= xy &&
    std::abs(std::atan2(std::sin(error), std::cos(error))) <= angle;
}

inline bool endsInReverse(const nav_msgs::msg::Path & path)
{
  // Use the incoming tangent's vehicle heading; the very last pose may carry
  // a separately requested goal heading. Ignore coincident terminal poses.
  if (path.poses.size()<2) {return false;}
  const auto & end=path.poses.back().pose.position;
  for (size_t i=path.poses.size()-1; i>0; --i) {
    const auto & previous=path.poses[i-1].pose;
    const double dx=end.x-previous.position.x, dy=end.y-previous.position.y;
    if (std::hypot(dx,dy)>1e-6) {
      const double heading=yaw(previous.orientation);
      return dx*std::cos(heading)+dy*std::sin(heading)<0;
    }
  }
  return false;
}
}
#endif
