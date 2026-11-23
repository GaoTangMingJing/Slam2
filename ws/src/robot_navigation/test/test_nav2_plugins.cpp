#include "gtest/gtest.h"
#include "nav2_core/controller.hpp"
#include "nav2_core/global_planner.hpp"
#include "pluginlib/class_loader.hpp"

TEST(Nav2Plugins, LoadsOfficialRPP)
{
  pluginlib::ClassLoader<nav2_core::Controller> loader("nav2_core", "nav2_core::Controller");
  EXPECT_NE(loader.createSharedInstance(
    "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"), nullptr);
}

TEST(Nav2Plugins, LoadsOfficialHybridAStar)
{
  pluginlib::ClassLoader<nav2_core::GlobalPlanner> loader("nav2_core", "nav2_core::GlobalPlanner");
  EXPECT_NE(loader.createSharedInstance("nav2_smac_planner/SmacPlannerHybrid"), nullptr);
}

TEST(Nav2Plugins, LoadsOfficialMPPI)
{
  pluginlib::ClassLoader<nav2_core::Controller> loader("nav2_core", "nav2_core::Controller");
  EXPECT_NE(loader.createSharedInstance("nav2_mppi_controller::MPPIController"), nullptr);
}

#include "robot_navigation/direction_path.hpp"

TEST(Nav2Plugins, LoadsDirectionFilter)
{
  pluginlib::ClassLoader<nav2_core::Controller> loader("nav2_core", "nav2_core::Controller");
  EXPECT_NE(loader.createSharedInstance("robot_navigation::DirectionRPP"), nullptr);
}

nav_msgs::msg::Path makePath(std::initializer_list<double> xs)
{
  nav_msgs::msg::Path path;
  path.header.frame_id="map";
  for (double x : xs) {
    geometry_msgs::msg::PoseStamped p;
    p.pose.position.x=x;
    p.pose.orientation.w=1;
    path.poses.push_back(p);
  }
  return path;
}

TEST(DirectionPath, IsolatesOverlappingOppositeDirectionsAndSharesCusps)
{
  const auto full=makePath({0,-1,-2,-2,-1,0,1,0,-1});
  const auto segments=robot_navigation::directionSegments(full);
  ASSERT_EQ(segments.size(), 3u);
  EXPECT_EQ(full.poses.size(), 9u);
  EXPECT_EQ(segments[0].poses.size(), 3u);
  EXPECT_DOUBLE_EQ(segments[0].poses.back().pose.position.x, -2);
  EXPECT_DOUBLE_EQ(segments[1].poses.front().pose.position.x, -2);
  EXPECT_DOUBLE_EQ(segments[1].poses.back().pose.position.x, 1);
  EXPECT_DOUBLE_EQ(segments[2].poses.front().pose.position.x, 1);
  EXPECT_EQ(segments[0].header.frame_id, "map");
  // No point of the later forward branch is available to the first RPP plan.
  for (size_t i=1; i<segments[0].poses.size(); ++i) {
    EXPECT_LT(segments[0].poses[i].pose.position.x,
      segments[0].poses[i-1].pose.position.x);
  }
}

TEST(DirectionPath, RejectsEmptyAndKeepsStraightAndSinglePointPaths)
{
  EXPECT_THROW(robot_navigation::directionSegments(makePath({})), std::invalid_argument);
  EXPECT_EQ(robot_navigation::directionSegments(makePath({0,0})).size(), 1u);
  EXPECT_EQ(robot_navigation::directionSegments(makePath({0,1,2})).size(), 1u);
}

TEST(DirectionPath, PositionAndOrientationAreBothRequiredForAdvancing)
{
  auto end=makePath({0}).poses[0].pose;
  auto pose=end;
  pose.position.x=.05;
  pose.orientation.z=std::sin(.2/2);
  pose.orientation.w=std::cos(.2/2);
  EXPECT_FALSE(robot_navigation::atSegmentEnd(pose,end,.1,.15));
  pose.orientation=end.orientation;
  EXPECT_TRUE(robot_navigation::atSegmentEnd(pose,end,.1,.15));
  pose.position.x=.11;
  EXPECT_FALSE(robot_navigation::atSegmentEnd(pose,end,.1,.15));
}

TEST(Nav2Plugins, NormalToleranceIsIndependentOfTravelDirection)
{
  rclcpp::init(0, nullptr);
  {
    pluginlib::ClassLoader<nav2_core::GoalChecker> loader("nav2_core", "nav2_core::GoalChecker");
    auto checker = loader.createSharedInstance("nav2_controller::SimpleGoalChecker");
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("goal_tolerance_test");
    node->declare_parameter("goal_checker.xy_goal_tolerance", .1);
    node->declare_parameter("goal_checker.yaw_goal_tolerance", M_PI / 12);
    node->declare_parameter("goal_checker.stateful", false);
    checker->initialize(node, "goal_checker", nullptr);

    auto goal = makePath({0}).poses[0].pose;
    auto pose = goal;
    pose.position.x = .05;
    pose.orientation.z = std::sin(M_PI / 36);
    pose.orientation.w = std::cos(M_PI / 36);  // 10 degrees
    geometry_msgs::msg::Twist velocity;
    for (double speed : {-0.3, 0.3}) {
      velocity.linear.x = speed;
      EXPECT_TRUE(checker->isGoalReached(pose, goal, velocity));
    }

    pose.orientation.z = std::sin(M_PI / 18);
    pose.orientation.w = std::cos(M_PI / 18);  // 20 degrees
    EXPECT_FALSE(checker->isGoalReached(pose, goal, velocity));
  }
  rclcpp::shutdown();
}
