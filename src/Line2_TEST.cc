/*
 * Copyright (C) 2014 Open Source Robotics Foundation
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

#include "gz/math/Line2.hh"
#include "gz/math/Helpers.hh"

using namespace gz;

/////////////////////////////////////////////////
TEST(Line2Test, Constructor)
{
  math::Line2d lineA(0, 0, 10, 10);
  EXPECT_DOUBLE_EQ(lineA[0].X(), 0.0);
  EXPECT_DOUBLE_EQ(lineA[0].Y(), 0.0);
  EXPECT_DOUBLE_EQ(lineA[1].X(), 10.0);
  EXPECT_DOUBLE_EQ(lineA[1].Y(), 10.0);

  math::Line2d lineB(math::Vector2d(1, 2), math::Vector2d(3, 4));
  EXPECT_DOUBLE_EQ(lineB[0].X(), 1.0);
  EXPECT_DOUBLE_EQ(lineB[0].Y(), 2.0);
  EXPECT_DOUBLE_EQ(lineB[1].X(), 3.0);
  EXPECT_DOUBLE_EQ(lineB[1].Y(), 4.0);

  EXPECT_NO_THROW(lineB[2].X());
  EXPECT_DOUBLE_EQ(lineB[2].X(), lineB[1].X());
  EXPECT_NO_THROW(lineA[0].X());

  // Test Set method with Vector2
  lineA.Set(math::Vector2d(5, 6), math::Vector2d(7, 8));
  EXPECT_EQ(lineA[0], math::Vector2d(5, 6));
  EXPECT_EQ(lineA[1], math::Vector2d(7, 8));
}

/////////////////////////////////////////////////
TEST(Line2Test, CrossProduct)
{
  math::Line2d lineA(0, 0, 10, 0);
  math::Line2d lineB(0, 0, 0, 10);
  EXPECT_DOUBLE_EQ(lineA.CrossProduct(lineB), 100.0);

  math::Vector2d pt(5, 5);
  EXPECT_DOUBLE_EQ(lineA.CrossProduct(pt), 50.0);
}

/////////////////////////////////////////////////
TEST(Line2Test, OnSegmentAndWithin)
{
  math::Line2d line(0, 0, 10, 10);

  // Point on segment
  math::Vector2d pt1(5, 5);
  EXPECT_TRUE(line.Within(pt1));
  EXPECT_TRUE(line.OnSegment(pt1));

  // Point collinear with line, but outside segment bounds
  math::Vector2d pt2(15, 15);
  EXPECT_FALSE(line.Within(pt2));
  EXPECT_FALSE(line.OnSegment(pt2));

  // Point within bounding box of segment, but not collinear
  math::Vector2d pt3(5, 6);
  EXPECT_TRUE(line.Within(pt3));
  EXPECT_FALSE(line.OnSegment(pt3));

  // Endpoints
  EXPECT_TRUE(line.Within(line[0]));
  EXPECT_TRUE(line.OnSegment(line[0]));
  EXPECT_TRUE(line.Within(line[1]));
  EXPECT_TRUE(line.OnSegment(line[1]));
}

/////////////////////////////////////////////////
TEST(Line2Test, Length)
{
  math::Line2d lineA(0, 0, 10, 10);
  EXPECT_NEAR(lineA.Length(), sqrt(200), 1e-10);
}

#ifdef _MSC_VER
#pragma warning(push)
// C4723: potential divide by 0
#pragma warning(disable : 4723)
#endif
/////////////////////////////////////////////////
TEST(Line2Test, Slope)
{
  {
    math::Line2d line(0, 0, 10, 10);
    EXPECT_NEAR(line.Slope(), 1.0, 1e-10);
  }

  {
    math::Line2d line(0, 0, 0, 10);
    EXPECT_TRUE(math::isnan(line.Slope()));
  }

  {
    math::Line2d line(-10, 0, 100, 0);
    EXPECT_DOUBLE_EQ(line.Slope(), 0.0);
  }
}
#ifdef _MSC_VER
#pragma warning(pop)
#endif

/////////////////////////////////////////////////
TEST(Line2Test, ParallelLine)
{
  {
    // Line is always parallel with itself
    math::Line2d line(0, 0, 10, 0);
    EXPECT_TRUE(line.Parallel(line, 1e-10));
    EXPECT_DOUBLE_EQ(line.CrossProduct(line), 0.0);
  }

  {
    // Degenerate line segment
    // Still expect Line is parallel with itself
    math::Line2d line(0, 0, 0, 0);
    EXPECT_TRUE(line.Parallel(line, 1e-10));
    EXPECT_DOUBLE_EQ(line.CrossProduct(line), 0.0);
  }

  math::Line2d lineA(0, 0, 10, 0);
  math::Line2d lineB(0, 0, 10, 0);
  EXPECT_TRUE(lineA.Parallel(lineB, 1e-10));
  EXPECT_DOUBLE_EQ(lineA.CrossProduct(lineB), 0.0);

  lineB.Set(0, 0, 0, 10);
  EXPECT_FALSE(lineA.Parallel(lineB));

  lineB.Set(0, 10, 10, 10);
  EXPECT_TRUE(lineA.Parallel(lineB));
  EXPECT_DOUBLE_EQ(lineA.CrossProduct(lineB), 0.0);

  lineB.Set(0, 10, 10, 10.00001);
  EXPECT_FALSE(lineA.Parallel(lineB, 1e-10));
  EXPECT_FALSE(lineA.Parallel(lineB));
  EXPECT_TRUE(lineA.Parallel(lineB, 1e-3));
  EXPECT_NEAR(lineA.CrossProduct(lineB), 0.0, 1e-3);
}

/////////////////////////////////////////////////
TEST(Line2Test, CollinearLine)
{
  {
    // Line is always collinear with itself
    math::Line2d line(0, 0, 10, 0);
    EXPECT_TRUE(line.Collinear(line, 1e-10));
  }

  math::Line2d lineA(0, 0, 10, 0);
  math::Line2d lineB(0, 0, 10, 0);
  EXPECT_TRUE(lineA.Collinear(lineB, 1e-10));

  lineB.Set(0, 10, 10, 10);
  EXPECT_FALSE(lineA.Collinear(lineB));

  lineB.Set(9, 0, 10, 0.00001);
  EXPECT_FALSE(lineA.Collinear(lineB, 1e-10));
  EXPECT_FALSE(lineA.Collinear(lineB));
  EXPECT_TRUE(lineA.Collinear(lineB, 1e-3));
}

/////////////////////////////////////////////////
TEST(Line2Test, CollinearPoint)
{
  math::Line2d lineA(0, 0, 10, 0);
  math::Vector2d pt(0, 0);
  EXPECT_TRUE(lineA.Collinear(pt));
  {
    math::Line2d ptLine(pt, pt);
    EXPECT_TRUE(lineA.Collinear(ptLine));
  }

  pt.Set(1000, 0);
  EXPECT_TRUE(lineA.Collinear(pt, 1e-10));
  {
    math::Line2d ptLine(pt, pt);
    EXPECT_TRUE(lineA.Parallel(ptLine));
    EXPECT_FALSE(lineA.Intersect(ptLine));
    EXPECT_FALSE(lineA.Collinear(ptLine, 1e-10));

    pt.Set(10, 0);
    ptLine.Set(pt, pt);
    EXPECT_TRUE(lineA.Collinear(ptLine, 1e-10));
  }

  pt.Set(0, 0.00001);
  EXPECT_FALSE(lineA.Collinear(pt));
  EXPECT_TRUE(lineA.Collinear(pt, 1e-3));
  {
    math::Line2d ptLine(pt, pt);
    EXPECT_FALSE(lineA.Collinear(ptLine));
    EXPECT_TRUE(lineA.Parallel(ptLine));
    EXPECT_FALSE(lineA.Intersect(ptLine));
    EXPECT_TRUE(lineA.Intersect(ptLine, 1e-2));
    EXPECT_TRUE(lineA.Collinear(ptLine, 1e-3));
  }

  pt.Set(0, -0.00001);
  EXPECT_FALSE(lineA.Collinear(pt));
  EXPECT_TRUE(lineA.Collinear(pt, 1e-3));
  {
    math::Line2d ptLine(pt, pt);
    EXPECT_FALSE(lineA.Collinear(ptLine));
    EXPECT_TRUE(lineA.Collinear(ptLine, 1e-4));
  }
}

/////////////////////////////////////////////////
TEST(Line2Test, Intersect)
{
  math::Vector2d pt;

  // Parallel horizontal lines
  math::Line2d lineA(1, 1, 2, 1);
  math::Line2d lineB(1, 2, 2, 2);
  EXPECT_FALSE(lineA.Intersect(lineB, pt));

  // Parallel vertical lines
  lineA.Set(1, 1, 1, 10);
  lineB.Set(2, 1, 2, 10);
  EXPECT_FALSE(lineA.Intersect(lineB, pt));

  // Two lines that form an inverted T with a gap
  lineA.Set(1, 1, 1, 10);
  lineB.Set(0, 0, 2, 0);
  EXPECT_FALSE(lineA.Intersect(lineB, pt));

  // Two lines that form a T with a gap
  lineA.Set(1, 1, 1, 10);
  lineB.Set(0, 10.1, 2, 10.1);
  EXPECT_FALSE(lineA.Intersect(lineB, pt));

  // Two lines that form an inverted T with a gap
  lineA.Set(0, -10, 0, 10);
  lineB.Set(1, 0, 10, 0);
  EXPECT_FALSE(lineA.Intersect(lineB, pt));

  // Two lines that form a T with a gap
  lineA.Set(0, -10, 0, 10);
  lineB.Set(-1, 0, -10, 0);
  EXPECT_FALSE(lineA.Intersect(lineB, pt));

  // Two collinear lines, one starts where the other stopped
  lineA.Set(1, 1, 1, 10);
  lineB.Set(1, 10, 1, 11);
  EXPECT_TRUE(lineA.Intersect(lineB, pt));
  EXPECT_EQ(pt, math::Vector2d(1, 10));

  // Two collinear lines, one overlaps the other
  lineA.Set(0, 0, 0, 10);
  lineB.Set(0, 9, 0, 11);
  EXPECT_TRUE(lineA.Intersect(lineB, pt));
  EXPECT_EQ(pt, math::Vector2d(0, 9));

  // Two collinear lines, one overlaps the other
  lineA.Set(0, 0, 0, 10);
  lineB.Set(0, -10, 0, 1);
  EXPECT_TRUE(lineA.Intersect(lineB, pt));
  EXPECT_EQ(pt, math::Vector2d(0, 1));

  // Two intersecting lines
  lineA.Set(0, 0, 10, 10);
  lineB.Set(0, 10, 10, 0);
  EXPECT_TRUE(lineA.Intersect(lineB, pt));
  EXPECT_EQ(pt, math::Vector2d(5, 5));

  // Collinear parallel non-overlapping lines
  lineA.Set(0, 0, 10, 0);
  lineB.Set(20, 0, 30, 0);
  EXPECT_FALSE(lineA.Intersect(lineB, pt));
  EXPECT_FALSE(lineA.Intersect(lineB));

  // Collinear lines where lineB end point is within lineA but start point isn't
  lineA.Set(0, 0, 10, 0);
  lineB.Set(-5, 0, 5, 0);
  EXPECT_TRUE(lineA.Intersect(lineB, pt));
  EXPECT_EQ(pt, math::Vector2d(5, 0));

  // Lines whose extensions intersect, but intersection Y is outside bounds
  lineA.Set(-10, 0, 10, 0);
  lineB.Set(0, 2, 0, 10);
  EXPECT_FALSE(lineA.Intersect(lineB, pt));

  // Lines whose extensions intersect, but intersection X is outside bounds
  lineA.Set(0, -10, 0, 10);
  lineB.Set(2, 0, 10, 0);
  EXPECT_FALSE(lineA.Intersect(lineB, pt));
}

/////////////////////////////////////////////////
TEST(Line2Test, IntersectParallel)
{
  math::Vector2d pt;

  // Parallel lines that aren't collinear, but with overlapping bounds
  math::Line2d lineA(0, 0, 10, 10);
  math::Line2d lineB(0, 1, 10, 11);
  EXPECT_FALSE(lineA.Intersect(lineB, pt));
  EXPECT_FALSE(lineB.Intersect(lineA, pt));
  EXPECT_FALSE(lineA.Collinear(lineB));

  // One line contains the other
  lineA.Set(0, 0, 10, 0);
  lineB.Set(1, 0, 2, 0);
  EXPECT_TRUE(lineA.Intersect(lineB, pt));
  EXPECT_EQ(pt, math::Vector2d(1, 0));
  EXPECT_TRUE(lineB.Intersect(lineA, pt));
  EXPECT_EQ(pt, math::Vector2d(1, 0));
  EXPECT_TRUE(lineA.Collinear(lineB));
  EXPECT_TRUE(lineB.Collinear(lineA));

  // Collinear lines with a gap between them, with rounding errors
  for (int i = 0; i < 5; ++i)
  {
    for (int j = 0; j < 5; ++j)
    {
      lineA.Set(i * 0.1 - 0.2, i * 0.1 - 0.2, 0.3, 0.3);
      lineB.Set(0.1 * (j + 6), 0.1 * (j + 6), 1.3, 1.3);
      EXPECT_FALSE(lineA.Intersect(lineB)) << i << " " << j;
      EXPECT_FALSE(lineB.Intersect(lineA)) << i << " " << j;
    }
  }

  // Float coordinates that can't be represented exactly
  for (int i = 1; i < 10; ++i)
  {
    const float f = 12.34f * static_cast<float>(i);
    EXPECT_TRUE(math::Line2f(0, 0, 123.4f, 370.2f).Intersect(
          math::Line2f(f, 3 * f, 246.8f, 740.4f))) << i;
  }
}

/////////////////////////////////////////////////
TEST(Line2Test, IntersectCrossing)
{
  math::Vector2d pt;

  // Horizontal and vertical lines, where the computed point can have a
  // rounding error
  for (int i = 0; i < 1000; ++i)
  {
    const double x = (i % 97) * 0.0103 + 0.0007;
    const double y = i * 0.001 + 0.0005;
    const math::Line2d lineA(0, y, 1.1, y);
    const math::Line2d lineB(x, 0, x, 1.1);
    EXPECT_TRUE(lineA.Intersect(lineB, pt)) << x << " " << y;
    EXPECT_NEAR(pt.X(), x, 1e-12);
    EXPECT_NEAR(pt.Y(), y, 1e-12);
    EXPECT_TRUE(lineB.Intersect(lineA, pt)) << x << " " << y;
    EXPECT_NEAR(pt.X(), x, 1e-12);
    EXPECT_NEAR(pt.Y(), y, 1e-12);
  }

  // The result doesn't depend on the size of the lines
  for (const double scale : {1e-4, 1e-2, 1.0, 1e3, 1e6})
  {
    const math::Line2d lineA(0, 0, 3 * scale, 3 * scale);
    math::Line2d lineB(0, 2 * scale, 2 * scale, 0);
    EXPECT_TRUE(lineA.Intersect(lineB, pt)) << scale;
    EXPECT_NEAR(pt.X(), scale, 1e-9 * scale);
    EXPECT_NEAR(pt.Y(), scale, 1e-9 * scale);
    EXPECT_FALSE(lineA.Collinear(lineB)) << scale;

    lineB.Set(0, 2 * scale, 0.9 * scale, 1.1 * scale);
    EXPECT_FALSE(lineA.Intersect(lineB)) << scale;
    EXPECT_FALSE(lineB.Intersect(lineA)) << scale;
  }
}

/////////////////////////////////////////////////
TEST(Line2Test, IntersectEndPoints)
{
  math::Vector2d pt;
  const math::Line2d line(0, 0, 3, 1);

  // Lines that share an end point
  EXPECT_TRUE(line.Intersect(math::Line2d(3, 1, 4, -5), pt));
  EXPECT_EQ(pt, math::Vector2d(3, 1));

  // The end point of one line is between the end points of the other
  const math::Line2d lineT(1.5, 0.5, 1, 4);
  EXPECT_TRUE(line.Intersect(lineT, pt));
  EXPECT_EQ(pt, math::Vector2d(1.5, 0.5));
  EXPECT_TRUE(lineT.Intersect(line, pt));
  EXPECT_EQ(pt, math::Vector2d(1.5, 0.5));

  // _epsilon is the size of the largest gap, for lines of any length
  for (const double length : {0.1, 1.0, 1000.0})
  {
    const math::Line2d lineA(-length, 0, length, 0);
    const math::Line2d lineB(0, 0.001, 0, length);
    EXPECT_FALSE(lineA.Intersect(lineB)) << length;
    EXPECT_FALSE(lineA.Intersect(lineB, 0.0009)) << length;
    EXPECT_TRUE(lineA.Intersect(lineB, 0.0011)) << length;
    EXPECT_TRUE(lineB.Intersect(lineA, 0.0011)) << length;
  }

  // Lines with zero length
  const math::Line2d onLine(1.5, 0.5, 1.5, 0.5);
  EXPECT_TRUE(line.Intersect(onLine, pt));
  EXPECT_EQ(pt, math::Vector2d(1.5, 0.5));
  EXPECT_TRUE(onLine.Intersect(line, pt));
  EXPECT_EQ(pt, math::Vector2d(1.5, 0.5));
  EXPECT_TRUE(onLine.Intersect(onLine));

  // Inside the bounds of the line, but not on it
  const math::Line2d offLine(1, 0.5, 1, 0.5);
  EXPECT_FALSE(line.Intersect(offLine));
  EXPECT_FALSE(offLine.Intersect(line));
  EXPECT_FALSE(offLine.Intersect(onLine));
}

/////////////////////////////////////////////////
TEST(Line2Test, IntersectInteger)
{
  math::Vector2i pt;
  const math::Line2i line(0, 0, 10, 10);

  EXPECT_TRUE(line.Intersect(math::Line2i(0, 10, 10, 0), pt));
  EXPECT_EQ(pt, math::Vector2i(5, 5));

  // The lines intersect at (4.5, 4.5), which is rounded towards zero
  EXPECT_TRUE(line.Intersect(math::Line2i(0, 9, 9, 0), pt));
  EXPECT_EQ(pt, math::Vector2i(4, 4));
  EXPECT_TRUE(math::Line2i(0, 0, -10, -10).Intersect(
        math::Line2i(0, -9, -9, 0), pt));
  EXPECT_EQ(pt, math::Vector2i(-4, -4));

  // Parallel lines
  EXPECT_FALSE(line.Intersect(math::Line2i(0, 1, 10, 11)));
  EXPECT_TRUE(math::Line2i(1, 1, 2, 2).Intersect(line, pt));
  EXPECT_EQ(pt, math::Vector2i(1, 1));

  // The first line ends before (1.5, 1.5), but not before the rounded point
  EXPECT_FALSE(math::Line2i(0, 0, 1, 1).Intersect(math::Line2i(1, 0, 2, 3)));

  // Products of these coordinates don't fit in an int
  EXPECT_TRUE(math::Line2i(0, 0, 2000000, 2000000).Intersect(
        math::Line2i(0, 2000000, 2000000, 0), pt));
  EXPECT_EQ(pt, math::Vector2i(1000000, 1000000));
  EXPECT_FALSE(math::Line2i(0, 0, 2000000, 2000000).Intersect(
        math::Line2i(0, 1, 2000000, 2000001)));
}

/////////////////////////////////////////////////
TEST(Line2Test, Equality)
{
  math::Line2d lineA(1, 1, 2, 1);
  math::Line2d lineB(1, 2, 2, 2);

  EXPECT_TRUE(lineA != lineB);
  EXPECT_FALSE(lineA == lineB);
  EXPECT_TRUE(lineA == lineA);
  EXPECT_FALSE(lineA != lineA);

  lineB.Set(1, 1, 2, 1.1);
  EXPECT_FALSE(lineA == lineB);

  lineB.Set(1, 1, 2.1, 1);
  EXPECT_FALSE(lineA == lineB);

  lineB.Set(1, 1.1, 2, 1);
  EXPECT_FALSE(lineA == lineB);

  lineB.Set(1.1, 1, 2, 1);
  EXPECT_FALSE(lineA == lineB);
}

/////////////////////////////////////////////////
TEST(Line2Test, OperatorStreamOut)
{
  math::Line2d line(0, 1, 2, 3);
  std::ostringstream stream;
  stream << line;
  EXPECT_EQ(stream.str(), "0 1 2 3");
}

/////////////////////////////////////////////////
TEST(Line2Test, TemplateTypes)
{
  math::Line2i lineI(0, 0, 10, 10);
  EXPECT_EQ(lineI[0], math::Vector2i(0, 0));
  EXPECT_EQ(lineI[1], math::Vector2i(10, 10));
  EXPECT_EQ(lineI.Length(), 14);

  math::Line2f lineF(0.0f, 0.0f, 10.0f, 10.0f);
  EXPECT_FLOAT_EQ(lineF[0].X(), 0.0f);
  EXPECT_FLOAT_EQ(lineF[1].Y(), 10.0f);
  EXPECT_NEAR(lineF.Length(), 14.1421356f, 1e-4f);
}

