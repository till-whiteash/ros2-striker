#include <gtest/gtest.h>

#include <cmath>

#include "striker_brain/geometry.hpp"

using striker::Vec2;

TEST(Geometry, FieldToRobotRotatesIntoTheRobotFrame)
{
  // Robot at (1, 1) facing +y: a point at (1, 3) is 2 m straight ahead.
  const Vec2 p = striker::fieldToRobot({1.0, 3.0}, 1.0, 1.0, M_PI / 2);
  EXPECT_NEAR(p.x, 2.0, 1e-9);
  EXPECT_NEAR(p.y, 0.0, 1e-9);
}

TEST(Geometry, TargetIsBehindTheBallOnTheGoalLine)
{
  // Ball 2 m ahead, goal 5 m ahead, robot well behind the ball.
  const auto plan = striker::planApproach({2.0, 0.0}, {5.0, 0.0}, 0.5, 0.3, 0.1);
  EXPECT_TRUE(plan.lined_up);
  EXPECT_NEAR(plan.target.x, 1.7, 1e-9);
  EXPECT_NEAR(plan.target.y, 0.0, 1e-9);
}

TEST(Geometry, RobotOffTheLineGoesToTheStandoffPoint)
{
  // Ball ahead-left, goal further left: the robot is behind the ball but off the line.
  const auto plan = striker::planApproach({1.0, 1.0}, {1.0, 5.0}, 0.5, 0.3, 0.1);
  EXPECT_FALSE(plan.lined_up);
  EXPECT_FALSE(plan.going_round);
  EXPECT_NEAR(plan.target.x, 1.0, 1e-9);
  EXPECT_NEAR(plan.target.y, 0.5, 1e-9);
}

TEST(Geometry, RobotInFrontOfTheBallCirclesRoundIt)
{
  // Goal behind the robot: the robot is between ball and goal.
  const auto plan = striker::planApproach({1.0, 0.0}, {-4.0, 0.0}, 0.5, 0.3, 0.1);
  EXPECT_TRUE(plan.going_round);
  // The waypoint is off to one side, never straight through the ball.
  EXPECT_GT(std::abs(plan.target.y), 0.4);
}

TEST(Geometry, DriveToClampsSpeedAndTurnsTowardsTheBall)
{
  const auto v = striker::driveTo({3.0, 4.0}, {0.0, 1.0}, 1.0, 0.5, 2.0, 1.0);
  EXPECT_NEAR(std::hypot(v.vx, v.vy), 0.5, 1e-9);
  EXPECT_NEAR(v.w, 1.0, 1e-9);  // ball 90 degrees left, clamped turn rate
}
