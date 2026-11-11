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
