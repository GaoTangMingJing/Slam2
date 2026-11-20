#ifndef ROBOT_NAVIGATION_REVERSE_GOAL_CHECKER_HPP_
#define ROBOT_NAVIGATION_REVERSE_GOAL_CHECKER_HPP_
#include <cmath>
#include <stdexcept>
#include "nav2_controller/plugins/simple_goal_checker.hpp"
#include "robot_navigation/direction_path.hpp"

namespace robot_navigation
{
// DirectionRPP supplies the planned final direction, never the instantaneous
// velocity sign (which may change while correcting or stopping at the goal).
class ReverseGoalChecker : public nav2_controller::SimpleGoalChecker
{
public:
  void initialize(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    const std::string & name,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override
  {
    SimpleGoalChecker::initialize(parent, name, costmap);
    auto node=parent.lock();
    const auto key=name+".reverse_yaw_goal_tolerance";
    if (!node->has_parameter(key)) {node->declare_parameter(key, 0.08726646259971647);}
    reverse_yaw_=node->get_parameter(key).as_double();
    if (!std::isfinite(reverse_yaw_) || reverse_yaw_<0 || reverse_yaw_>M_PI) {
      throw std::invalid_argument("reverse_yaw_goal_tolerance must be within [0, pi]");
    }
  }
  void reset() override
  {
    SimpleGoalChecker::reset();
    reverse_final_=false;
  }
  void setReverseFinal(bool enabled) {reverse_final_=enabled;}
  bool isGoalReached(const geometry_msgs::msg::Pose & pose,
    const geometry_msgs::msg::Pose & goal,
    const geometry_msgs::msg::Twist & velocity) override
  {
    if (reverse_final_) {
      const double error=yaw(pose.orientation)-yaw(goal.orientation);
      if (std::abs(std::atan2(std::sin(error), std::cos(error)))>reverse_yaw_) {
        return false;
      }
    }
    return SimpleGoalChecker::isGoalReached(pose, goal, velocity);
  }
  bool getTolerances(geometry_msgs::msg::Pose & pose,
    geometry_msgs::msg::Twist & velocity) override
  {
    const bool valid=SimpleGoalChecker::getTolerances(pose, velocity);
    if (reverse_final_) {
      pose.orientation.x=pose.orientation.y=0;
      pose.orientation.z=std::sin(reverse_yaw_/2);
      pose.orientation.w=std::cos(reverse_yaw_/2);
    }
    return valid;
  }
private:
  bool reverse_final_{false};
  double reverse_yaw_{0.08726646259971647};
};
}
#endif
