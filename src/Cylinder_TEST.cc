/*
 * Copyright (C) 2018 Open Source Robotics Foundation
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

#include "gz/math/Cylinder.hh"
#include "gz/math/Plane.hh"

using namespace gz;

/////////////////////////////////////////////////
TEST(CylinderTest, Constructor)
{
  // Default constructor
  {
    math::Cylinderd cylinder;
    EXPECT_DOUBLE_EQ(0.0, cylinder.Length());
    EXPECT_DOUBLE_EQ(0.0, cylinder.Radius());
    EXPECT_EQ(math::Quaterniond::Identity, cylinder.RotationalOffset());
    EXPECT_EQ(math::Material(), cylinder.Mat());

    math::Cylinderd cylinder2;
    EXPECT_EQ(cylinder, cylinder2);
  }

  // Length and radius constructor
  {
    math::Cylinderd cylinder(1.0, 2.0);
    EXPECT_DOUBLE_EQ(1.0, cylinder.Length());
    EXPECT_DOUBLE_EQ(2.0, cylinder.Radius());
    EXPECT_EQ(math::Quaterniond::Identity, cylinder.RotationalOffset());
    EXPECT_EQ(math::Material(), cylinder.Mat());

    math::Cylinderd cylinder2(1.0, 2.0);
    EXPECT_EQ(cylinder, cylinder2);
  }

  // Length, radius, and rot constructor
  {
    math::Cylinderd cylinder(1.0, 2.0, math::Quaterniond(0.1, 0.2, 0.3));
    EXPECT_DOUBLE_EQ(1.0, cylinder.Length());
    EXPECT_DOUBLE_EQ(2.0, cylinder.Radius());
    EXPECT_EQ(math::Quaterniond(0.1, 0.2, 0.3),
        cylinder.RotationalOffset());
    EXPECT_EQ(math::Material(), cylinder.Mat());

    math::Cylinderd cylinder2(1.0, 2.0, math::Quaterniond(0.1, 0.2, 0.3));
    EXPECT_EQ(cylinder, cylinder2);
  }

  // Length, radius, mat and rot constructor
  {
    math::Cylinderd cylinder(1.0, 2.0,
        math::Material(math::MaterialType::WOOD),
        math::Quaterniond(0.1, 0.2, 0.3));
    EXPECT_DOUBLE_EQ(1.0, cylinder.Length());
    EXPECT_DOUBLE_EQ(2.0, cylinder.Radius());
    EXPECT_EQ(math::Quaterniond(0.1, 0.2, 0.3),
        cylinder.RotationalOffset());
    EXPECT_EQ(math::Material(math::MaterialType::WOOD), cylinder.Mat());

    math::Cylinderd cylinder2(1.0, 2.0,
        math::Material(math::MaterialType::WOOD),
        math::Quaterniond(0.1, 0.2, 0.3));
    EXPECT_EQ(cylinder, cylinder2);
  }
}

//////////////////////////////////////////////////
TEST(CylinderTest, Mutators)
{
  math::Cylinderd cylinder;
  EXPECT_DOUBLE_EQ(0.0, cylinder.Length());
  EXPECT_DOUBLE_EQ(0.0, cylinder.Radius());
  EXPECT_EQ(math::Quaterniond::Identity, cylinder.RotationalOffset());
  EXPECT_EQ(math::Material(), cylinder.Mat());

  cylinder.SetLength(100.1);
  cylinder.SetRadius(.123);
  cylinder.SetRotationalOffset(math::Quaterniond(1.2, 2.3, 3.4));
  cylinder.SetMat(math::Material(math::MaterialType::PINE));

  EXPECT_DOUBLE_EQ(100.1, cylinder.Length());
  EXPECT_DOUBLE_EQ(.123, cylinder.Radius());
  EXPECT_EQ(math::Quaterniond(1.2, 2.3, 3.4),
    cylinder.RotationalOffset());
  EXPECT_EQ(math::Material(math::MaterialType::PINE), cylinder.Mat());
}

//////////////////////////////////////////////////
TEST(CylinderTest, VolumeAndDensity)
{
  double mass = 1.0;
  math::Cylinderd cylinder(1.0, 0.001);
  double expectedVolume = (GZ_PI * std::pow(0.001, 2) * 1.0);
  EXPECT_DOUBLE_EQ(expectedVolume, cylinder.Volume());

  double expectedDensity = mass / expectedVolume;
  EXPECT_DOUBLE_EQ(expectedDensity, cylinder.DensityFromMass(mass));

  // Bad density
  math::Cylinderd cylinder2;
  EXPECT_GT(0.0, cylinder2.DensityFromMass(mass));
}

//////////////////////////////////////////////////
TEST(CylinderTest, Mass)
{
  double mass = 2.0;
  double l = 2.0;
  double r = 0.1;
  math::Cylinderd cylinder(l, r);
  cylinder.SetDensityFromMass(mass);

  math::MassMatrix3d massMat;
  double ixxIyy = (1/12.0) * mass * (3*r*r + l*l);
  double izz = 0.5 * mass * r * r;

  math::MassMatrix3d expectedMassMat;
  expectedMassMat.SetInertiaMatrix(ixxIyy, ixxIyy, izz, 0.0, 0.0, 0.0);
  expectedMassMat.SetMass(mass);

  cylinder.MassMatrix(massMat);
  EXPECT_EQ(expectedMassMat, massMat);
  EXPECT_DOUBLE_EQ(expectedMassMat.Mass(), massMat.Mass());

  auto massMatOpt = cylinder.MassMatrix();
  ASSERT_NE(std::nullopt, massMatOpt);
  EXPECT_EQ(expectedMassMat, *massMatOpt);
  EXPECT_EQ(expectedMassMat.DiagonalMoments(), massMatOpt->DiagonalMoments());
  EXPECT_DOUBLE_EQ(expectedMassMat.Mass(), massMatOpt->Mass());
}

//////////////////////////////////////////////////
TEST(CylinderTest, VolumeBelow)
{
  // Cylinder: length=4, radius=2, centered at origin, Z-aligned
  {
    math::Cylinderd cyl(4.0, 2.0);

    // Horizontal plane: fully above
    math::Planed planeAbove(math::Vector3d(0, 0, 1), -3.0);
    EXPECT_NEAR(0.0, cyl.VolumeBelow(planeAbove), 1e-10);

    // Horizontal plane: fully below
    math::Planed planeBelow(math::Vector3d(0, 0, 1), 3.0);
    EXPECT_NEAR(cyl.Volume(), cyl.VolumeBelow(planeBelow), 1e-10);

    // Horizontal plane through center: half volume
    math::Planed planeCenter(math::Vector3d(0, 0, 1), 0.0);
    EXPECT_NEAR(cyl.Volume() / 2, cyl.VolumeBelow(planeCenter), 1e-10);

    // Horizontal plane at z = -1 (bottom quarter)
    math::Planed planeQuarter(math::Vector3d(0, 0, 1), -1.0);
    EXPECT_NEAR(cyl.Volume() / 4, cyl.VolumeBelow(planeQuarter), 1e-10);
  }

  // Vertical plane through axis: half volume
  {
    math::Cylinderd cyl(4.0, 2.0);
    math::Planed planeV(math::Vector3d(1, 0, 0), 0.0);
    EXPECT_NEAR(cyl.Volume() / 2, cyl.VolumeBelow(planeV), 1e-10);

    // Vertical plane tangent to side: full volume
    math::Planed planeVTangent(math::Vector3d(1, 0, 0), 2.0);
    EXPECT_NEAR(cyl.Volume(), cyl.VolumeBelow(planeVTangent), 1e-10);

    // Vertical plane beyond cylinder: zero
    math::Planed planeVOut(math::Vector3d(1, 0, 0), -3.0);
    EXPECT_NEAR(0.0, cyl.VolumeBelow(planeVOut), 1e-10);
  }

  // Diagonal plane through center: half volume
  {
    math::Cylinderd cyl(4.0, 2.0);
    math::Vector3d normal(1, 0, 1);
    normal.Normalize();
    math::Planed plane(normal, 0.0);
    EXPECT_NEAR(cyl.Volume() / 2, cyl.VolumeBelow(plane), 1e-10);
  }

  // Complementary planes: V(n,d) + V(-n,-d) == totalVolume
  {
    math::Cylinderd cyl(4.0, 2.0);
    math::Vector3d normal(1, 2, 3);
    normal.Normalize();
    double offset = 0.5;

    math::Planed p1(normal, offset);
    math::Planed p2(-normal, -offset);

    EXPECT_NEAR(cyl.Volume(),
                cyl.VolumeBelow(p1) + cyl.VolumeBelow(p2), 1e-10);
  }

  // Non-unit normal
  {
    math::Cylinderd cyl(4.0, 2.0);
    math::Planed plane(math::Vector3d(0, 0, 5), 0.0);
    EXPECT_NEAR(cyl.Volume() / 2, cyl.VolumeBelow(plane), 1e-10);
  }

  // Invalid cylinder
  {
    math::Cylinderd cyl(0.0, 0.0);
    math::Planed plane(math::Vector3d(0, 0, 1), 0.0);
    EXPECT_DOUBLE_EQ(0.0, cyl.VolumeBelow(plane));
  }
}

//////////////////////////////////////////////////
TEST(CylinderTest, ObliquePlaneThroughCenter)
{
  // The cylinder section spans both chord endpoints. Non-exact radius
  // squares can expose rounding errors with fused multiply-add.
  const math::Planed plane(math::Vector3d(0.6, 0, 0.8), 0.0);
  for (int i = 1; i <= 50; ++i)
  {
    const math::Cylinderd shape(1.0, i / 100.0);
    SCOPED_TRACE(shape.Radius());
    EXPECT_NEAR(shape.Volume() / 2, shape.VolumeBelow(plane), 1e-12);
    const auto center = shape.CenterOfVolumeBelow(plane);
    ASSERT_TRUE(center.has_value());
    EXPECT_TRUE(center->IsFinite());
  }
}

//////////////////////////////////////////////////
TEST(CylinderTest, CenterOfVolumeBelow)
{
  // Fully below: centroid at origin
  {
    math::Cylinderd cyl(4.0, 2.0);
    math::Planed plane(math::Vector3d(0, 0, 1), 3.0);
    auto cov = cyl.CenterOfVolumeBelow(plane);
    ASSERT_TRUE(cov.has_value());
    EXPECT_NEAR(0.0, cov->X(), 1e-10);
    EXPECT_NEAR(0.0, cov->Y(), 1e-10);
    EXPECT_NEAR(0.0, cov->Z(), 1e-10);
  }

  // Fully above: nullopt
  {
    math::Cylinderd cyl(4.0, 2.0);
    math::Planed plane(math::Vector3d(0, 0, 1), -3.0);
    EXPECT_FALSE(cyl.CenterOfVolumeBelow(plane).has_value());
  }

  // Horizontal plane through center: centroid at (0,0,-1)
  {
    math::Cylinderd cyl(4.0, 2.0);
    math::Planed plane(math::Vector3d(0, 0, 1), 0.0);
    auto cov = cyl.CenterOfVolumeBelow(plane);
    ASSERT_TRUE(cov.has_value());
    EXPECT_NEAR(0.0, cov->X(), 1e-10);
    EXPECT_NEAR(0.0, cov->Y(), 1e-10);
    EXPECT_NEAR(-1.0, cov->Z(), 1e-10);
  }

  // Vertical plane through axis: centroid at (-4r/(3pi), 0, 0)
  {
    double r = 2.0;
    math::Cylinderd cyl(4.0, r);
    math::Planed plane(math::Vector3d(1, 0, 0), 0.0);
    auto cov = cyl.CenterOfVolumeBelow(plane);
    ASSERT_TRUE(cov.has_value());
    double expectedCx = -4.0 * r / (3.0 * GZ_PI);
    EXPECT_NEAR(expectedCx, cov->X(), 1e-10);
    EXPECT_NEAR(0.0, cov->Y(), 1e-10);
    EXPECT_NEAR(0.0, cov->Z(), 1e-10);
  }

  // Centroid direction: for plane through origin, n . centroid < 0
  {
    math::Cylinderd cyl(4.0, 2.0);
    math::Vector3d normal(1, 1, 1);
    normal.Normalize();
    math::Planed plane(normal, 0.0);
    auto cov = cyl.CenterOfVolumeBelow(plane);
    ASSERT_TRUE(cov.has_value());
    EXPECT_LT(normal.Dot(*cov), 0);
  }

  // Weighted sum: CoV_below * V_below + CoV_above * V_above == (0,0,0)
  {
    math::Cylinderd cyl(4.0, 2.0);
    math::Vector3d normal(1, 2, 3);
    normal.Normalize();
    double offset = 0.5;

    math::Planed plane(normal, offset);
    math::Planed flipped(-normal, -offset);

    auto vBelow = cyl.VolumeBelow(plane);
    auto vAbove = cyl.VolumeBelow(flipped);
    auto covBelow = cyl.CenterOfVolumeBelow(plane);
    auto covAbove = cyl.CenterOfVolumeBelow(flipped);

    ASSERT_TRUE(covBelow.has_value());
    ASSERT_TRUE(covAbove.has_value());

    auto ws = (*covBelow) * vBelow + (*covAbove) * vAbove;
    EXPECT_NEAR(0.0, ws.X(), 1e-6);
    EXPECT_NEAR(0.0, ws.Y(), 1e-6);
    EXPECT_NEAR(0.0, ws.Z(), 1e-6);
  }

  // With rotational offset
  {
    // Rotate 90 deg around Y: cylinder axis becomes X
    math::Quaterniond rot(math::Vector3d(0, 1, 0), GZ_PI / 2);
    math::Cylinderd cyl(4.0, 2.0, rot);

    // Horizontal plane through center: should now split along X axis
    math::Planed plane(math::Vector3d(1, 0, 0), 0.0);
    EXPECT_NEAR(cyl.Volume() / 2, cyl.VolumeBelow(plane), 1e-10);
  }
}

//////////////////////////////////////////////////
TEST(CylinderTest, NearParallelPlane)
{
  // Regression test for #947: a half-submerged cylinder lying on its
  // side, tilted by a tiny angle t from horizontal. The centre of
  // volume must move smoothly with t; the closed-form slice integrals
  // used to return values off by ~1e11 m at t = 1e-15.
  const double length = 0.4;
  const double r = 0.05;
  math::Cylinderd cyl(length, r);

  for (double t : {0.0, 1e-15, 1e-12, 1e-9, 1e-6, -1e-12})
  {
    math::Planed plane(
        math::Vector3d(std::cos(t), 0, std::sin(t)), 0.0);
    EXPECT_NEAR(cyl.Volume() / 2, cyl.VolumeBelow(plane), 1e-12);
    auto cov = cyl.CenterOfVolumeBelow(plane);
    ASSERT_TRUE(cov.has_value());
    EXPECT_NEAR(-4.0 * r / (3.0 * GZ_PI), cov->X(), 1e-9);
    EXPECT_NEAR(0.0, cov->Y(), 1e-12);
    // Exact to first order in t.
    EXPECT_NEAR(-t * length * length / (3.0 * GZ_PI * r), cov->Z(),
                1e-12);
  }

  // Near-parallel planes at other offsets: the centre must stay
  // inside the cylinder and complement the flipped plane.
  for (double offset : {-0.04, 0.013, 0.049})
  {
    math::Vector3d normal(std::cos(1e-12), 0, std::sin(1e-12));
    math::Planed plane(normal, offset);
    math::Planed flipped(-normal, -offset);
    auto cov = cyl.CenterOfVolumeBelow(plane);
    auto covFlipped = cyl.CenterOfVolumeBelow(flipped);
    ASSERT_TRUE(cov.has_value());
    ASSERT_TRUE(covFlipped.has_value());
    EXPECT_LE(std::abs(cov->Z()), length / 2);
    EXPECT_LE(std::hypot(cov->X(), cov->Y()), r);
    auto weighted = (*cov) * cyl.VolumeBelow(plane)
                  + (*covFlipped) * cyl.VolumeBelow(flipped);
    EXPECT_NEAR(0.0, weighted.X(), 1e-12);
    EXPECT_NEAR(0.0, weighted.Y(), 1e-12);
    EXPECT_NEAR(0.0, weighted.Z(), 1e-12);
  }
}

//////////////////////////////////////////////////
TEST(CylinderTest, VolumeBelowFloat)
{
  float length = 4.0f;
  float r = 2.0f;
  math::Cylinder<float> cyl(length, r);

  // Horizontal plane at z=0: half volume
  {
    math::Plane<float> plane(math::Vector3<float>{0, 0, 1}, 0.0f);
    EXPECT_NEAR(cyl.Volume() / 2.0f, cyl.VolumeBelow(plane), 1e-3f);
  }

  // Fully below
  {
    math::Plane<float> plane(math::Vector3<float>{0, 0, 1}, 10.0f);
    EXPECT_NEAR(cyl.Volume(), cyl.VolumeBelow(plane), 1e-3f);
  }

  // Fully above
  {
    math::Plane<float> plane(math::Vector3<float>{0, 0, 1}, -10.0f);
    EXPECT_NEAR(0.0f, cyl.VolumeBelow(plane), 1e-3f);
  }

  // CenterOfVolumeBelow with float
  {
    math::Plane<float> plane(math::Vector3<float>{0, 0, 1}, 0.0f);
    auto cov = cyl.CenterOfVolumeBelow(plane);
    ASSERT_TRUE(cov.has_value());
    EXPECT_NEAR(0.0f, cov.value().X(), 1e-3f);
    EXPECT_NEAR(0.0f, cov.value().Y(), 1e-3f);
    EXPECT_NEAR(-1.0f, cov.value().Z(), 1e-3f);
  }

  // Downward horizontal plane (nz < 0)
  {
    const math::Planef dry({0, 0, -1}, -10.0f);
    EXPECT_NEAR(0.0f, cyl.VolumeBelow(dry), 1e-3f);
    EXPECT_FALSE(cyl.CenterOfVolumeBelow(dry).has_value());
    EXPECT_NEAR(cyl.Volume(), cyl.VolumeBelow(math::Planef({0, 0, -1}, 10.0f)),
                1e-3f);

    const math::Planef quarter({0, 0, -1}, -1.0f);
    EXPECT_NEAR(cyl.Volume() / 4.0f, cyl.VolumeBelow(quarter), 1e-3f);
    auto cov = cyl.CenterOfVolumeBelow(quarter);
    ASSERT_TRUE(cov.has_value());
    EXPECT_NEAR(1.5f, cov->Z(), 1e-3f);
  }
}

//////////////////////////////////////////////////
TEST(CylinderTest, NearTangentVerticalPlaneFloat)
{
  // A shallow submerged segment needs higher intermediate precision:
  // the circular segment area is the difference of nearly equal terms.
  const math::Cylinderf cylinder(1.0f, 0.6f);
  const math::Planef plane(math::Vector3f(1, 0, 0), -0.59995f);

  const auto volume = cylinder.VolumeBelow(plane);
  EXPECT_GT(volume, 0.0f);
  EXPECT_NEAR(5.1652e-7f, volume, 1e-10f);

  const auto center = cylinder.CenterOfVolumeBelow(plane);
  ASSERT_TRUE(center.has_value());
  EXPECT_TRUE(center->IsFinite());
  EXPECT_NEAR(-0.59997f, center->X(), 1e-6f);
  EXPECT_FLOAT_EQ(0.0f, center->Y());
  EXPECT_NEAR(0.0f, center->Z(), 1e-6f);
}

//////////////////////////////////////////////////
TEST(CylinderTest, HorizontalDownwardPlane)
{
  const math::Cylinderd cyl(4.0, 2.0);
  const double fullVol = cyl.Volume();

  struct Case
  {
    math::Vector3d normal;
    double d;
    double vol;
    std::optional<double> cz;
  };

  const Case cases[] = {
    {{0, 0, -1}, -3.0, 0.0, std::nullopt},
    {{0, 0, -1}, -2.0, 0.0, std::nullopt},
    {{0, 0, -1}, -1.0, fullVol / 4.0, 1.5},
    {{0, 0, -1},  0.0, fullVol / 2.0, 1.0},
    {{0, 0, -1},  1.0, 3.0 * fullVol / 4.0, 0.5},
    {{0, 0, -1},  2.0, fullVol, 0.0},
    {{0, 0, -1},  3.0, fullVol, 0.0},
    {{0, 0, -5}, -15.0, 0.0, std::nullopt},
    {{0, 0, -5},  -5.0, fullVol / 4.0, 1.5},
    {{0, 0, -5},  15.0, fullVol, 0.0},
  };

  for (const auto &c : cases)
  {
    SCOPED_TRACE(testing::Message() << "n=" << c.normal << " d=" << c.d);
    const math::Planed plane(c.normal, c.d);
    EXPECT_NEAR(c.vol, cyl.VolumeBelow(plane), 1e-10);
    auto cov = cyl.CenterOfVolumeBelow(plane);
    ASSERT_EQ(c.cz.has_value(), cov.has_value());
    if (c.cz.has_value())
    {
      EXPECT_NEAR(0.0, cov->X(), 1e-10);
      EXPECT_NEAR(0.0, cov->Y(), 1e-10);
      EXPECT_NEAR(*c.cz, cov->Z(), 1e-10);
    }
  }

  // Upside-down cylinder in a +Z water plane.
  const math::Planed waterDry({0, 0, 1}, -3.0);
  const math::Planed waterQuarter({0, 0, 1}, -1.0);
  const math::Planed waterFull({0, 0, 1}, 3.0);
  for (const auto &rot : {math::Quaterniond(GZ_PI, 0, 0),
                          math::Quaterniond(0, GZ_PI, 0)})
  {
    SCOPED_TRACE(testing::Message() << "rot=" << rot);
    const math::Cylinderd inverted(4.0, 2.0, rot);
    EXPECT_NEAR(0.0, inverted.VolumeBelow(waterDry), 1e-10);
    EXPECT_FALSE(inverted.CenterOfVolumeBelow(waterDry).has_value());
    EXPECT_NEAR(fullVol, inverted.VolumeBelow(waterFull), 1e-10);
    EXPECT_NEAR(fullVol / 4.0, inverted.VolumeBelow(waterQuarter), 1e-10);
    auto cov = inverted.CenterOfVolumeBelow(waterQuarter);
    ASSERT_TRUE(cov.has_value());
    EXPECT_NEAR(-1.5, cov->Z(), 1e-10);
  }

  // Complementary horizontal half-spaces sum to full volume and centroid.
  for (const double d : {-1.0, 0.0, 1.0})
  {
    SCOPED_TRACE(testing::Message() << "d=" << d);
    const math::Planed pDown({0, 0, -1}, d);
    const math::Planed pUp({0, 0, 1}, -d);
    const double vDown = cyl.VolumeBelow(pDown);
    const double vUp = cyl.VolumeBelow(pUp);
    EXPECT_NEAR(fullVol, vDown + vUp, 1e-10);

    auto cDown = cyl.CenterOfVolumeBelow(pDown);
    auto cUp = cyl.CenterOfVolumeBelow(pUp);
    ASSERT_TRUE(cDown.has_value() && cUp.has_value());
    EXPECT_TRUE(((*cDown) * vDown + (*cUp) * vUp).Equal(
        cyl.Centroid() * fullVol, 1e-10));
  }

  // Continuity across the horizontal-plane threshold near 180 deg.
  for (const double tilt : {0.0, 1e-16, 1e-15, 1e-14, 1e-9, 1e-6, 1e-3})
  {
    for (const double d : {-1.0, 0.0, 1.0})
    {
      SCOPED_TRACE(testing::Message() << "tilt=" << tilt << " d=" << d);
      const math::Planed plane({std::sin(tilt), 0.0, -std::cos(tilt)}, d);
      const double tol = (tilt <= 1e-6) ? 1e-5 : 1e-2;
      EXPECT_NEAR(GZ_PI * 4.0 * (2.0 + d), cyl.VolumeBelow(plane), tol);
      auto cov = cyl.CenterOfVolumeBelow(plane);
      ASSERT_TRUE(cov.has_value());
      EXPECT_NEAR(0.5 * (2.0 - d), cov->Z(), tol);
    }
  }

  // Degenerate zero-normal plane.
  const math::Planed zeroPos(math::Vector3d::Zero, 0.0);
  const math::Planed zeroNeg(math::Vector3d::Zero, -1.0);
  EXPECT_NEAR(fullVol, cyl.VolumeBelow(zeroPos), 1e-10);
  EXPECT_EQ(cyl.Centroid(), cyl.CenterOfVolumeBelow(zeroPos));
  EXPECT_DOUBLE_EQ(0.0, cyl.VolumeBelow(zeroNeg));
  EXPECT_FALSE(cyl.CenterOfVolumeBelow(zeroNeg).has_value());
}

/////////////////////////////////////////////////
TEST(CylinderTest, Centroid)
{
  const math::Cylinderd cylinder(2.0, 0.5);
  EXPECT_EQ(math::Vector3d::Zero, cylinder.Centroid());

  const math::Planed above(math::Vector3d::UnitZ, 1e6);
  auto cov = cylinder.CenterOfVolumeBelow(above);
  ASSERT_TRUE(cov.has_value());
  EXPECT_EQ(cylinder.Centroid(), cov.value());
}

//////////////////////////////////////////////////
TEST(CylinderTest, FullySubmergedSidewaysCylinder)
{
  // The quadrature clamps the chord offset to the radius when the
  // cylinder is fully submerged. FMA must not introduce negative
  // rounding errors at this endpoint.
  const math::Quaterniond rotation(0, GZ_PI / 2, 0);
  const math::Planed plane(math::Vector3d::UnitZ, 1.0);

  for (int i = 1; i <= 50; ++i)
  {
    const math::Cylinderd cylinder(1.0, i / 100.0, rotation);
    SCOPED_TRACE(cylinder.Radius());

    EXPECT_NEAR(cylinder.Volume(),
                cylinder.VolumeBelow(plane), 1e-12);

    const auto center = cylinder.CenterOfVolumeBelow(plane);
    ASSERT_TRUE(center.has_value());
    EXPECT_TRUE(center->IsFinite());
    EXPECT_NEAR(0.0, center->X(), 1e-12);
    EXPECT_NEAR(0.0, center->Y(), 1e-12);
    EXPECT_NEAR(0.0, center->Z(), 1e-12);
  }
}

//////////////////////////////////////////////////
TEST(CylinderTest, FullySubmergedDistantPlane)
{
  const math::Cylinderf cylinder(0.01f, 0.001f);
  // For a distant plane the chord offsets at the two ends can lose
  // precision or even round to the same float.
  for (const float offset : {1000.0f, 1e6f})
  {
    SCOPED_TRACE(offset);
    const math::Planef plane({0.6f, 0.0f, 0.8f}, offset);
    EXPECT_FLOAT_EQ(cylinder.Volume(), cylinder.VolumeBelow(plane));

    const auto center = cylinder.CenterOfVolumeBelow(plane);
    ASSERT_TRUE(center.has_value());
    EXPECT_FLOAT_EQ(0.0f, center->X());
    EXPECT_FLOAT_EQ(0.0f, center->Y());
    EXPECT_FLOAT_EQ(0.0f, center->Z());
  }
}
