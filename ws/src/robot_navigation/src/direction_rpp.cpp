#include <memory>
#include <mutex>
#include <string>
#include "robot_navigation/direction_path.hpp"
#include "robot_navigation/reverse_goal_checker.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_core/exceptions.hpp"
#include "pluginlib/class_loader.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace robot_navigation
{
// Only filters the path. All velocity generation and collision checking remain
// in the installed official RPP. No extra actions, stop checks, or BT changes.
class DirectionRPP : public nav2_core::Controller
{
public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override
  {
    node_=parent;
    name_=name;
    tf_=tf;
    loader_=std::make_unique<pluginlib::ClassLoader<nav2_core::Controller>>(
      "nav2_core", "nav2_core::Controller");
    rpp_=loader_->createSharedInstance(
      "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController");
    rpp_->configure(parent, name, tf, costmap);
  }
  void activate() override {rpp_->activate();}
  void deactivate() override {rpp_->deactivate();}
  void cleanup() override
  {
    std::lock_guard<std::mutex> guard(mutex_);
    rpp_->cleanup();
    rpp_.reset();
    loader_.reset();
    segments_.clear();
  }
  void setPlan(const nav_msgs::msg::Path & path) override
  {
    std::lock_guard<std::mutex> guard(mutex_);
    try {segments_=directionSegments(path);} catch (const std::exception & e) {
      throw nav2_core::PlannerException(e.what());
    }
    current_=0;
    reverse_final_=endsInReverse(path);
    rpp_->setPlan(segments_.front());
    report();
  }
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity, nav2_core::GoalChecker * checker) override
  {
    std::lock_guard<std::mutex> guard(mutex_);
    if (segments_.empty()) {throw nav2_core::PlannerException("No direction path");}
    auto reverse_checker=dynamic_cast<ReverseGoalChecker *>(checker);
    // Intermediate direction changes always use the normal tolerances.
    if (reverse_checker) {reverse_checker->setReverseFinal(false);}
    if (current_+1<segments_.size()) {
      geometry_msgs::msg::Pose tolerance;
      geometry_msgs::msg::Twist velocity_tolerance;
      if (!checker || !checker->getTolerances(tolerance, velocity_tolerance)) {
        throw nav2_core::PlannerException("Cannot read existing goal tolerances");
      }
      auto query=pose;
      try {
        if (pose.header.frame_id != segments_[current_].header.frame_id) {
          query=tf_->transform(pose, segments_[current_].header.frame_id,
            tf2::durationFromSec(0.5));
        }
      } catch (const tf2::TransformException & e) {
        throw nav2_core::PlannerException(e.what());
      }
      const double xy=tolerance.position.x;
      const double angle=std::abs(yaw(tolerance.orientation));
      if (!std::isfinite(xy) || xy<0 || !std::isfinite(angle)) {
        throw nav2_core::PlannerException("Unsupported goal tolerances");
      }
      if (atSegmentEnd(query.pose, segments_[current_].poses.back().pose, xy, angle)) {
        ++current_;
        rpp_->setPlan(segments_[current_]);
        report();
      }
    }
    if (reverse_checker) {
      reverse_checker->setReverseFinal(reverse_final_ && current_+1==segments_.size());
    }
    return rpp_->computeVelocityCommands(pose, velocity, checker);
  }
  void setSpeedLimit(const double & limit, const bool & percentage) override
  {
    std::lock_guard<std::mutex> guard(mutex_);
    rpp_->setSpeedLimit(limit, percentage);
  }
private:
  void report()
  {
    if (auto node=node_.lock()) {
      RCLCPP_INFO(node->get_logger(), "%s: tracking direction segment %zu/%zu",
        name_.c_str(), current_+1, segments_.size());
    }
  }
  std::mutex mutex_;
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::string name_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::unique_ptr<pluginlib::ClassLoader<nav2_core::Controller>> loader_;
  nav2_core::Controller::Ptr rpp_;
  std::vector<nav_msgs::msg::Path> segments_;
  size_t current_{0};
  bool reverse_final_{false};
};
}
PLUGINLIB_EXPORT_CLASS(robot_navigation::DirectionRPP, nav2_core::Controller)
PLUGINLIB_EXPORT_CLASS(robot_navigation::ReverseGoalChecker, nav2_core::GoalChecker)
