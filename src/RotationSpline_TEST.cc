/*
 * Copyright (C) 2012 Open Source Robotics Foundation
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
#include <algorithm>
#include <cmath>

#include <gtest/gtest.h>

#include "gz/math/Helpers.hh"
#include "gz/math/Vector3.hh"
#include "gz/math/Quaternion.hh"
#include "gz/math/RotationSpline.hh"

using namespace gz;

/////////////////////////////////////////////////
TEST(RotationSplineTest, RotationSpline)
{
  math::RotationSpline s;

  s.AddPoint(math::Quaterniond(0, 0, 0));
  EXPECT_EQ(static_cast<unsigned int>(1), s.PointCount());

  s.Clear();
  EXPECT_EQ(static_cast<unsigned int>(0), s.PointCount());

  s.AddPoint(math::Quaterniond(0, 0, 0));
  EXPECT_TRUE(s.Point(0) == math::Quaterniond(0, 0, 0));
  s.AddPoint(math::Quaterniond(.1, .1, .1));
  EXPECT_TRUE(s.Point(1) == math::Quaterniond(.1, .1, .1));

  // ::UpdatePoint
  EXPECT_NO_THROW(s.UpdatePoint(2, math::Quaterniond(.2, .2, .2)));
  EXPECT_FALSE(s.UpdatePoint(2, math::Quaterniond(.2, .2, .2)));

  EXPECT_TRUE(s.UpdatePoint(1, math::Quaterniond(.2, .2, .2)));
  s.AutoCalculate(false);
  EXPECT_TRUE(s.UpdatePoint(0, math::Quaterniond(
    math::Vector3d(-.1, -.1, -.1))));
  s.AutoCalculate(true);

  // ::Interpolate
  EXPECT_TRUE(s.Interpolate(0.5) ==
      math::Quaterniond(0.998089, 0.0315333, 0.0427683, 0.0315333));

  // ::Interpolate
  s.AddPoint(math::Quaterniond(.4, .4, .4));
  EXPECT_NO_THROW(s.Interpolate(4, 0.2));
  EXPECT_FALSE(s.Interpolate(4, 0.2).IsFinite());

  EXPECT_EQ(s.Interpolate(s.PointCount()-1, 0.2),
            s.Point(s.PointCount()-1));
  EXPECT_TRUE(s.Interpolate(1, 0.2) ==
      math::Quaterniond(0.978787, 0.107618, 0.137159, 0.107618));
  EXPECT_EQ(s.Interpolate(1, 0.0), s.Point(1));
  EXPECT_EQ(s.Interpolate(1, 1.0), s.Point(2));
}

/////////////////////////////////////////////////
TEST(RotationSplineTest, GetPoint)
{
  math::RotationSpline s;
  EXPECT_NO_THROW(s.Point(0));
  EXPECT_FALSE(s.Point(0).IsFinite());
  EXPECT_NO_THROW(s.Point(1));
  EXPECT_FALSE(s.Point(1).IsFinite());

  s.AddPoint(math::Quaterniond(0, 0, 0));
  EXPECT_NO_THROW(s.Point(0));
  EXPECT_NO_THROW(s.Point(1));
  EXPECT_TRUE(s.Point(1).IsFinite());
}

/////////////////////////////////////////////////
TEST(RotationSplineTest, RecalcTangents)
{
  math::RotationSpline s;
  s.AddPoint(math::Quaterniond(0, 0, 0));
  s.AddPoint(math::Quaterniond(.4, .4, .4));
  s.AddPoint(math::Quaterniond(0, 0, 0));

  s.RecalcTangents();
  EXPECT_EQ(s.Interpolate(0, 0.5),
      math::Quaterniond(0.987225, 0.077057, 0.11624, 0.077057));

  EXPECT_EQ(s.Interpolate(1, 0.5),
      math::Quaterniond(0.987225, 0.077057, 0.11624, 0.077057));
}

/////////////////////////////////////////////////
TEST(RotationSplineTest, OppositeHemisphereNoWobble)
{
  // Quaternions from issue #568 (~0.386 rad apart, opposite hemispheres:
  // dot(q1, q2) ~= -0.981).
  math::Quaterniond q1(0.2261413, -0.1466788, 0.0344671, 0.9623708);
  math::Quaterniond q2(-0.042135711759328842, 0.10836052149534225,
                       -0.0045970650389790535, -0.99320769309997559);
  q1.Normalize();
  q2.Normalize();
  ASSERT_LT(q1.Dot(q2), 0.0);

  math::RotationSpline s;
  s.AddPoint(q1);
  s.AddPoint(q2);

  // Sample along the segment and verify Squad stays close to Slerp
  // (without hemisphere alignment, max deviation was ~1.67 rad).
  constexpr int kSteps = 20;
  for (int i = 0; i <= kSteps; ++i)
  {
    double t = static_cast<double>(i) / static_cast<double>(kSteps);
    math::Quaterniond interp = s.Interpolate(t);
    math::Quaterniond slerp = math::Quaterniond::Slerp(t, q1, q2, true);

    double dot = math::clamp(std::abs(interp.Dot(slerp)), 0.0, 1.0);
    double angleDiff = 2.0 * std::acos(dot);
    EXPECT_LT(angleDiff, 0.05) << "Wobble detected at t=" << t;
  }

  // Also test multi-segment opposite-hemisphere alignment across 3+ points
  // and closed-loop splines.
  math::Quaterniond q3(0.5, 0.5, -0.5, 0.5);
  q3.Normalize();
  s.AddPoint(q3);
  EXPECT_TRUE(s.Interpolate(0.5).IsFinite());

  s.AddPoint(q1);
  EXPECT_TRUE(s.Interpolate(0.75).IsFinite());
}

/////////////////////////////////////////////////
TEST(RotationSplineTest, ClosedLoopConstantVelocity)
{
  // A full 360-degree yaw rotation (0, 120, 240, 0 deg) lifts to a 180-degree
  // half-circle on S^3, ending at -q0 after sequential hemisphere alignment.
  // Verify isClosed still triggers and seam tangents maintain constant angular
  // speed (2 * pi rad / unit t).
  math::RotationSpline s;
  s.AddPoint(math::Quaterniond(0.0, 0.0, 0.0));
  s.AddPoint(math::Quaterniond(0.0, 0.0, 2.0 * IGN_PI / 3.0));
  s.AddPoint(math::Quaterniond(0.0, 0.0, 4.0 * IGN_PI / 3.0));
  s.AddPoint(math::Quaterniond(0.0, 0.0, 0.0));

  for (int i = 1; i < 20; ++i)
  {
    double t = static_cast<double>(i) / 20.0;
    double expectedYaw = 2.0 * IGN_PI * t;
    math::Quaterniond expected(0.0, 0.0, expectedYaw);
    math::Quaterniond actual = s.Interpolate(t);

    double dot = std::min(1.0, std::abs(actual.Dot(expected)));
    double angleDiff = 2.0 * std::acos(dot);
    EXPECT_NEAR(angleDiff, 0.0, 1e-3)
        << "at t=" << t;
  }
}

/////////////////////////////////////////////////
TEST(RotationSplineTest, InterpolateDoesNotModifyPoints)
{
  // Points on opposite hemispheres get flipped locally in Interpolate();
  // the stored points must stay as the user added them.
  math::Quaterniond q1(0.2261413, -0.1466788, 0.0344671, 0.9623708);
  math::Quaterniond q2(-0.042135711759328842, 0.10836052149534225,
                       -0.0045970650389790535, -0.99320769309997559);
  q1.Normalize();
  q2.Normalize();

  math::RotationSpline s;
  s.AddPoint(q1);
  s.AddPoint(q2);
  const math::Quaterniond first = s.Interpolate(0, 0.5);
  EXPECT_EQ(q1, s.Point(0));
  EXPECT_EQ(q2, s.Point(1));
  EXPECT_EQ(first, s.Interpolate(0, 0.5));
}
