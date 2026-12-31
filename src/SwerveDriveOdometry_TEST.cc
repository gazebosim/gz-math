/*
 * Copyright (C) 2026 Jiayi Cai
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 */
#include <gtest/gtest.h>
#include <cmath>
#include <thread>

#include "gz/math/Angle.hh"
#include "gz/math/Helpers.hh"
#include "gz/math/SwerveDriveOdometry.hh"

using namespace gz;

TEST(SwerveDriveOdometryTest, BasicInit)
{
  math::SwerveDriveOdometry odom;
  EXPECT_DOUBLE_EQ(0.0, *odom.Heading());
  EXPECT_DOUBLE_EQ(0.0, odom.X());
  EXPECT_DOUBLE_EQ(0.0, odom.Y());
  EXPECT_DOUBLE_EQ(0.0, odom.LinearVelocity());
  EXPECT_DOUBLE_EQ(0.0, odom.LateralVelocity());
  EXPECT_DOUBLE_EQ(0.0, *odom.AngularVelocity());
  EXPECT_FALSE(odom.Initialized());

  double wheelSeparation = 0.5;
  double wheelBase = 0.5;
  double wheelRadius = 0.12;

  // Setup the wheel parameters, and initialize
  odom.SetWheelParams(wheelSeparation, wheelBase, wheelRadius);
  auto startTime = std::chrono::steady_clock::now();
  odom.Init(startTime);
  EXPECT_TRUE(odom.Initialized());

  auto time1 = startTime + std::chrono::milliseconds(100);
  odom.Update(1.0, 1.0, 1.0, 1.0,
              GZ_DTOR(0.0), GZ_DTOR(0.0), GZ_DTOR(0.0), GZ_DTOR(0.0),
              time1);

  // Initialize again, and odom values should be reset.
  startTime = std::chrono::steady_clock::now();
  odom.Init(startTime);
  EXPECT_DOUBLE_EQ(0.0, *odom.Heading());
  EXPECT_DOUBLE_EQ(0.0, odom.X());
  EXPECT_DOUBLE_EQ(0.0, odom.Y());
  EXPECT_DOUBLE_EQ(0.0, odom.LinearVelocity());
  EXPECT_DOUBLE_EQ(0.0, *odom.AngularVelocity());
}

TEST(SwerveDriveOdometryTest, StraightForward)
{
  math::SwerveDriveOdometry odom;

  double wheelSeparation = 0.5;
  double wheelBase = 0.5;
  double wheelRadius = 0.12;

  // Setup the wheel parameters, and initialize
  odom.SetWheelParams(wheelSeparation, wheelBase, wheelRadius);
  auto startTime = std::chrono::steady_clock::now();
  odom.Init(startTime);

  // Sleep for a little while, then update the odometry with the new wheel
  // velocity and steering position.
  auto time1 = startTime + std::chrono::milliseconds(100);
  odom.Update(1.0, 1.0, 1.0, 1.0,
              GZ_DTOR(0.0), GZ_DTOR(0.0), GZ_DTOR(0.0), GZ_DTOR(0.0),
              time1);
  double expectedDistTraveled = 1.0 * wheelRadius * 0.1;
  EXPECT_NEAR(expectedDistTraveled, odom.X(), 1e-3);
  EXPECT_NEAR(0.0, odom.Y(), 1e-3);
  EXPECT_NEAR(0.0, *odom.Heading(), 1e-3);
  // Linear velocity should be dist_traveled / time_elapsed.
  EXPECT_NEAR(expectedDistTraveled / 0.1, odom.LinearVelocity(), 1e-3);
  EXPECT_NEAR(0.0, odom.LateralVelocity(), 1e-3);
  // Angular velocity should be zero since the "robot" is traveling in a
  // straight line.
  EXPECT_NEAR(0.0, *odom.AngularVelocity(), 1e-3);
}

TEST(SwerveDriveOdometryTest, StraightSide)
{
  math::SwerveDriveOdometry odom;

  double wheelSeparation = 0.5;
  double wheelBase = 0.5;
  double wheelRadius = 0.12;

  // Setup the wheel parameters, and initialize
  odom.SetWheelParams(wheelSeparation, wheelBase, wheelRadius);
  auto startTime = std::chrono::steady_clock::now();
  odom.Init(startTime);

  // Sleep for a little while, then update the odometry with the new wheel
  // velocity and steering position.
  auto time1 = startTime + std::chrono::milliseconds(100);
  odom.Update(1.0, 1.0, 1.0, 1.0,
              GZ_DTOR(90.0), GZ_DTOR(90.0), GZ_DTOR(90.0), GZ_DTOR(90.0),
              time1);
  double expectedDistTraveled = 1.0 * wheelRadius * 0.1;
  EXPECT_NEAR(0.0, odom.X(), 1e-3);
  EXPECT_NEAR(expectedDistTraveled, odom.Y(), 1e-3);
  EXPECT_NEAR(0.0, *odom.Heading(), 1e-3);
  EXPECT_NEAR(0.0, odom.LinearVelocity(), 1e-3);
  // Lateral velocity should be dist_traveled / time_elapsed.
  EXPECT_NEAR(expectedDistTraveled / 0.1, odom.LateralVelocity(), 1e-3);
  // Angular velocity should be zero since the "robot" is traveling in a
  // straight line.
  EXPECT_NEAR(0.0, *odom.AngularVelocity(), 1e-3);
}

TEST(SwerveDriveOdometryTest, StraightDiagonal)
{
  math::SwerveDriveOdometry odom;

  double wheelSeparation = 0.5;
  double wheelBase = 0.5;
  double wheelRadius = 0.12;

  // Setup the wheel parameters, and initialize
  odom.SetWheelParams(wheelSeparation, wheelBase, wheelRadius);
  auto startTime = std::chrono::steady_clock::now();
  odom.Init(startTime);

  // Sleep for a little while, then update the odometry with the new wheel
  // velocity and steering position.
  auto time1 = startTime + std::chrono::milliseconds(100);
  odom.Update(1.0, 1.0, 1.0, 1.0,
              GZ_DTOR(45.0), GZ_DTOR(45.0), GZ_DTOR(45.0), GZ_DTOR(45.0),
              time1);
  double expectedDistTraveled = 1.0 * wheelRadius * 0.1;
  EXPECT_NEAR(expectedDistTraveled / sqrt(2), odom.X(), 1e-3);
  EXPECT_NEAR(expectedDistTraveled / sqrt(2), odom.Y(), 1e-3);
  EXPECT_NEAR(0.0, *odom.Heading(), 1e-3);
  EXPECT_NEAR(expectedDistTraveled / sqrt(2) / 0.1,
    odom.LinearVelocity(), 1e-3);
  EXPECT_NEAR(expectedDistTraveled / sqrt(2) / 0.1,
    odom.LateralVelocity(), 1e-3);
  // Angular velocity should be zero since the "robot" is traveling in a
  // straight line.
  EXPECT_NEAR(0.0, *odom.AngularVelocity(), 1e-3);
}

TEST(SwerveDriveOdometryTest, RotateInPlace)
{
  math::SwerveDriveOdometry odom;

  double wheelSeparation = 0.5;
  double wheelBase = 0.5;
  double wheelRadius = 0.12;

  // The distance between the wheel axle and the center of the vehicle
  double wheelToCenter = sqrt((wheelSeparation * wheelSeparation) / 4.0
    + (wheelBase * wheelBase) / 4.0);

  // Setup the wheel parameters, and initialize
  odom.SetWheelParams(wheelSeparation, wheelBase, wheelRadius);
  auto startTime = std::chrono::steady_clock::now();
  odom.Init(startTime);

  // Sleep for a little while, then update the odometry with the new wheel
  // velocity and steering position.
  auto time1 = startTime + std::chrono::milliseconds(100);
  odom.Update(1.0, -1.0, 1.0, -1.0,
              GZ_DTOR(-45.0), GZ_DTOR(45.0), GZ_DTOR(45.0), GZ_DTOR(-45.0),
              time1);
  double expectedAngularTraveled = -1.0 * wheelRadius / wheelToCenter * 0.1;
  EXPECT_NEAR(0.0, odom.X(), 1e-3);
  EXPECT_NEAR(0.0, odom.Y(), 1e-3);
  EXPECT_NEAR(expectedAngularTraveled, *odom.Heading(), 1e-3);
  // Linear velocity should be zero since the "robot" is rotating in place.
  EXPECT_NEAR(0.0, odom.LinearVelocity(), 1e-3);
  EXPECT_NEAR(0.0, odom.LateralVelocity(), 1e-3);
  // Angular velocity should be angular_traveled / time_elapsed.
  EXPECT_NEAR(expectedAngularTraveled / 0.1, *odom.AngularVelocity(), 1e-3);
}

TEST(SwerveDriveOdometryTest, SlowRotationInPlace)
{
  math::SwerveDriveOdometry odom;
  const double wheelRadius = 0.12;
  odom.SetWheelParams(0.5, 0.5, wheelRadius);
  const auto start = std::chrono::steady_clock::time_point{};
  odom.Init(start);

  // Opposite wheel velocities cancel in translation even at 1.2 mm/s.
  const double speed = 0.01;
  ASSERT_TRUE(odom.Update(speed, -speed, speed, -speed,
      GZ_DTOR(-45.0), GZ_DTOR(45.0), GZ_DTOR(45.0), GZ_DTOR(-45.0),
      start + std::chrono::seconds(1)));

  const double wheelToCenter = std::sqrt(0.25 * 0.25 + 0.25 * 0.25);
  const double yawRate = -speed * wheelRadius / wheelToCenter;
  EXPECT_NEAR(0.0, odom.X(), 1e-9);
  EXPECT_NEAR(0.0, odom.Y(), 1e-9);
  EXPECT_NEAR(yawRate, *odom.AngularVelocity(), 1e-9);
  EXPECT_NEAR(yawRate, *odom.Heading(), 1e-9);
}

TEST(SwerveDriveOdometryTest, SlowTurnWhileDriving)
{
  math::SwerveDriveOdometry odom;

  const double wheelRadius = 0.12;
  const double halfWheelBase = 0.25;
  const double halfWheelSeparation = 0.25;
  const double linearVel = 0.5;
  const double yawRate = 0.01;

  odom.SetWheelParams(0.5, 0.5, wheelRadius);

  const auto start = std::chrono::steady_clock::time_point{};
  odom.Init(start);

  // Compute each wheel velocity from the commanded body twist.
  const double leftX =
      linearVel - yawRate * halfWheelSeparation;
  const double rightX =
      linearVel + yawRate * halfWheelSeparation;
  const double frontY = yawRate * halfWheelBase;
  const double backY = -frontY;

  const auto wheelSpeed = [wheelRadius](double x, double y)
  {
    return std::hypot(x, y) / wheelRadius;
  };

  for (int i = 1; i <= 100; ++i)
  {
    ASSERT_TRUE(odom.Update(
        wheelSpeed(leftX, frontY),
        wheelSpeed(rightX, frontY),
        wheelSpeed(leftX, backY),
        wheelSpeed(rightX, backY),
        std::atan2(frontY, leftX),
        std::atan2(frontY, rightX),
        std::atan2(backY, leftX),
        std::atan2(backY, rightX),
        start + std::chrono::milliseconds(100 * i)));
  }

  const double heading = yawRate * 10.0;
  const double turningRadius = linearVel / yawRate;

  EXPECT_NEAR(linearVel, odom.LinearVelocity(), 1e-9);
  EXPECT_NEAR(0.0, odom.LateralVelocity(), 1e-9);
  EXPECT_NEAR(yawRate, *odom.AngularVelocity(), 1e-9);
  EXPECT_NEAR(heading, *odom.Heading(), 1e-9);
  EXPECT_NEAR(turningRadius * std::sin(heading),
      odom.X(), 1e-9);
  EXPECT_NEAR(turningRadius * (1.0 - std::cos(heading)),
      odom.Y(), 1e-9);
}

TEST(SwerveDriveOdometryTest, NearRestNoise)
{
  math::SwerveDriveOdometry odom;
  odom.SetWheelParams(0.5, 0.5, 0.12);

  const auto start = std::chrono::steady_clock::time_point{};
  odom.Init(start);

  ASSERT_TRUE(odom.Update(
      0.001, 0.001, 0.001, 0.002,
      0.0, 1e-4, -1e-4, 0.0,
      start + std::chrono::seconds(1)));

  // Opposing lateral wheel velocity components cancel.
  EXPECT_NEAR(0.0, odom.LateralVelocity(), 1e-9);
  EXPECT_NEAR(0.0, odom.LinearVelocity(), 2.4e-4);
}
