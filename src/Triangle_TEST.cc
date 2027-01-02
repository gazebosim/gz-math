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

#include "gz/math/Triangle.hh"
#include "gz/math/Helpers.hh"

using namespace gz;

/////////////////////////////////////////////////
TEST(TriangleTest, Constructor)
{
  {
    // Default constructor
    math::Triangled tri;
    EXPECT_EQ(tri[0], math::Vector2d(0, 0));
    EXPECT_EQ(tri[1], math::Vector2d(0, 0));
    EXPECT_EQ(tri[2], math::Vector2d(0, 0));
  }

  {
    // Construct from three points
    math::Triangled tri(math::Vector2d(0, 0),
                         math::Vector2d(0, 1),
                         math::Vector2d(1, 0));

    EXPECT_TRUE(tri.Valid());

    EXPECT_EQ(tri[0], math::Vector2d(0, 0));
    EXPECT_EQ(tri[1], math::Vector2d(0, 1));
    EXPECT_EQ(tri[2], math::Vector2d(1, 0));
    EXPECT_NO_THROW(tri[3]);
    EXPECT_EQ(tri[3], tri[2]);
  }

  {
    // Construct degenerate from 3 collinear points
    math::Triangled tri(math::Vector2d(0, 0),
                         math::Vector2d(0, 1),
                         math::Vector2d(0, 2));

    // Expect not Valid
    EXPECT_FALSE(tri.Valid());
  }
}

/////////////////////////////////////////////////
TEST(TriangleTest, Set)
{
  math::Triangled tri;

  tri.Set(0, math::Vector2d(3, 4));
  tri.Set(1, math::Vector2d(5, 6));
  tri.Set(2, math::Vector2d(7, 8));
  EXPECT_EQ(tri[0], math::Vector2d(3, 4));
  EXPECT_EQ(tri[1], math::Vector2d(5, 6));
  EXPECT_EQ(tri[2], math::Vector2d(7, 8));

  tri.Set(math::Vector2d(0.1, 0.2),
          math::Vector2d(0.3, 0.4),
          math::Vector2d(1.5, 2.6));
  EXPECT_EQ(tri[0], math::Vector2d(0.1, 0.2));
  EXPECT_EQ(tri[1], math::Vector2d(0.3, 0.4));
  EXPECT_EQ(tri[2], math::Vector2d(1.5, 2.6));

  EXPECT_NO_THROW(tri.Set(3, math::Vector2d(1.5, 2.6)));
}

/////////////////////////////////////////////////
TEST(TriangleTest, Side)
{
  math::Triangled tri(math::Vector2d(0, 0),
                      math::Vector2d(0, 1),
                      math::Vector2d(1, 0));

  EXPECT_TRUE(tri.Side(0) == math::Line2d(0, 0, 0, 1));
  EXPECT_TRUE(tri.Side(1) == math::Line2d(0, 1, 1, 0));
  EXPECT_TRUE(tri.Side(2) == math::Line2d(1, 0, 0, 0));

  EXPECT_NO_THROW(tri.Side(3));
}

/////////////////////////////////////////////////
TEST(TriangleTest, ContainsLine)
{
  math::Triangled tri(math::Vector2d(0, 0),
                      math::Vector2d(0, 1),
                      math::Vector2d(1, 0));

  EXPECT_TRUE(tri.Contains(tri.Side(0)));
  EXPECT_TRUE(tri.Contains(tri.Side(1)));
  EXPECT_TRUE(tri.Contains(tri.Side(2)));

  EXPECT_TRUE(tri.Contains(math::Line2d(0.1, 0.1, 0.5, 0.5)));

  EXPECT_FALSE(tri.Contains(math::Line2d(0.1, 0.1, 0.6, 0.6)));
  EXPECT_FALSE(tri.Contains(math::Line2d(-0.1, -0.1, 0.5, 0.5)));
}

/////////////////////////////////////////////////
TEST(TriangleTest, Intersects)
{
  math::Vector2d pt1, pt2;
  math::Triangled tri(math::Vector2d(0, 0),
                      math::Vector2d(0, 1),
                      math::Vector2d(1, 0));

  EXPECT_TRUE(tri.Intersects(tri.Side(0), pt1, pt2));
  EXPECT_EQ(pt1, math::Vector2d(0, 0));
  EXPECT_EQ(pt2, math::Vector2d(0, 1));

  EXPECT_TRUE(tri.Intersects(tri.Side(1), pt1, pt2));
  EXPECT_EQ(pt1, math::Vector2d(0, 1));
  EXPECT_EQ(pt2, math::Vector2d(1, 0));

  EXPECT_TRUE(tri.Intersects(tri.Side(2), pt1, pt2));
  EXPECT_EQ(pt1, math::Vector2d(1, 0));
  EXPECT_EQ(pt2, math::Vector2d(0, 0));


  EXPECT_TRUE(tri.Intersects(math::Line2d(0.1, 0.1, 0.5, 0.5), pt1, pt2));
  EXPECT_EQ(pt1, math::Vector2d(0.1, 0.1));
  EXPECT_EQ(pt2, math::Vector2d(0.5, 0.5));

  EXPECT_TRUE(tri.Intersects(math::Line2d(0.1, 0.1, 0.6, 0.6), pt1, pt2));
  EXPECT_EQ(pt1, math::Vector2d(0.5, 0.5));
  EXPECT_EQ(pt2, math::Vector2d(0.1, 0.1));

  EXPECT_TRUE(tri.Intersects(math::Line2d(-0.1, -0.1, 0.5, 0.5), pt1, pt2));
  EXPECT_EQ(pt1, math::Vector2d(0.0, 0.0));
  EXPECT_EQ(pt2, math::Vector2d(0.5, 0.5));

  EXPECT_TRUE(tri.Intersects(math::Line2d(-2, -2, 0.2, 0.2), pt1, pt2));
  EXPECT_EQ(pt1, math::Vector2d(0.0, 0.0));
  EXPECT_EQ(pt2, math::Vector2d(0.2, 0.2));

  EXPECT_FALSE(tri.Intersects(math::Line2d(-0.1, 0, -0.1, 1), pt1, pt2));
}

/////////////////////////////////////////////////
TEST(TriangleTest, ContainsPt)
{
  math::Triangled tri(math::Vector2d(0, 0),
                      math::Vector2d(0, 1),
                      math::Vector2d(1, 0));

  EXPECT_TRUE(tri.Contains(tri[0]));
  EXPECT_TRUE(tri.Contains(tri[1]));
  EXPECT_TRUE(tri.Contains(tri[2]));

  EXPECT_TRUE(tri.Contains(math::Vector2d(0.1, 0.1)));
  EXPECT_TRUE(tri.Contains(math::Vector2d(0, 0.5)));
  EXPECT_TRUE(tri.Contains(math::Vector2d(0.5, 0)));
  EXPECT_TRUE(tri.Contains(math::Vector2d(0.5, 0.5)));

  EXPECT_FALSE(tri.Contains(math::Vector2d(-0.01, -0.01)));
  EXPECT_FALSE(tri.Contains(math::Vector2d(1.01, 0)));
  EXPECT_FALSE(tri.Contains(math::Vector2d(0, 1.01)));
}

/////////////////////////////////////////////////
TEST(TriangleTest, ContainsPtCornersAndSides)
{
  const math::Triangled triangles[] = {
    {{1.3, 1.5}, {0.5, 1.4}, {0.2, 1.3}},
    {{-1.7, 0.3}, {1.1, -0.9}, {0.7, 1.9}},
    // Very small
    {{1.3e-9, 1.5e-9}, {0.5e-9, 1.4e-9}, {0.2e-9, 1.3e-9}},
    // Very thin
    {{0.1, 0.1}, {1.3, 0.7}, {0.7, 0.4000001}},
    // Far from the origin
    {{1000000.3, -2000000.1}, {1000001.1, -2000000.7}, {1000000.9, -1999999.2}}
  };

  for (const auto &tri : triangles)
  {
    // The same triangle with the corners in the opposite order
    const math::Triangled reversed(tri[2], tri[1], tri[0]);
    const math::Vector2d center = (tri[0] + tri[1] + tri[2]) / 3.0;
    EXPECT_TRUE(tri.Contains(center));
    EXPECT_TRUE(reversed.Contains(center));

    for (unsigned int i = 0; i < 3; ++i)
    {
      const math::Line2d side = tri.Side(i);
      EXPECT_TRUE(tri.Contains(side)) << side;
      EXPECT_TRUE(reversed.Contains(side)) << side;

      for (double t : {0.1, 0.25, 0.5, 0.7})
      {
        const math::Vector2d pt = side[0] + (side[1] - side[0]) * t;
        EXPECT_TRUE(tri.Contains(pt)) << side << ", " << t;
        EXPECT_TRUE(reversed.Contains(pt)) << side << ", " << t;

        // Move the point away from the center
        const math::Vector2d outside = pt + (pt - center) * 0.001;
        EXPECT_FALSE(tri.Contains(outside)) << side << ", " << t;
        EXPECT_FALSE(reversed.Contains(outside)) << side << ", " << t;
      }

      // Past the end of the side
      const math::Vector2d past = side[1] + (side[1] - side[0]) * 0.001;
      EXPECT_FALSE(tri.Contains(past)) << side;
      EXPECT_FALSE(reversed.Contains(past)) << side;
    }
  }

  // Thinner than the rounding error of the coordinates
  const math::Triangled needle({0.1, 0.1}, {0.7, 0.4}, {1.3, 0.7});
  EXPECT_FALSE(needle.Contains(math::Vector2d(1.9, 1.0)));
  EXPECT_FALSE(needle.Contains(math::Vector2d(-0.5, -0.2)));
  EXPECT_FALSE(needle.Contains(math::Vector2d(0.7, 0.41)));

  // No area
  const math::Triangled flat({0, 0}, {1, 1}, {2, 2});
  EXPECT_FALSE(flat.Contains(math::Vector2d(1, 1)));
  EXPECT_FALSE(flat.Contains(math::Vector2d(3, 3)));
}

/////////////////////////////////////////////////
TEST(TriangleTest, ContainsPtFloat)
{
  const math::Trianglef tri({1.3f, 1.5f}, {0.5f, 1.4f}, {0.2f, 1.3f});
  for (unsigned int i = 0; i < 3; ++i)
  {
    const math::Line2f side = tri.Side(i);
    EXPECT_TRUE(tri.Contains(side)) << side;
    for (float t : {0.1f, 0.25f, 0.5f, 0.7f})
    {
      const math::Vector2f pt = side[0] + (side[1] - side[0]) * t;
      EXPECT_TRUE(tri.Contains(pt)) << side << ", " << t;
    }
  }
  EXPECT_FALSE(tri.Contains(math::Vector2f(0.9f, 1.451f)));
  EXPECT_FALSE(tri.Contains(math::Vector2f(1.301f, 1.5f)));
}

/////////////////////////////////////////////////
TEST(TriangleTest, ContainsPtInt)
{
  // The products of the large coordinates don't fit in an int
  for (int size : {3, 50000, 2000000000})
  {
    const math::Trianglei tri({-size, -size}, {size, -size}, {-size, size});
    EXPECT_TRUE(tri.Contains(tri[0]));
    EXPECT_TRUE(tri.Contains(tri[1]));
    EXPECT_TRUE(tri.Contains(tri[2]));
    EXPECT_TRUE(tri.Contains(math::Vector2i(0, 0)));
    EXPECT_TRUE(tri.Contains(math::Vector2i(-1, -1)));
    EXPECT_TRUE(tri.Contains(math::Vector2i(-size, 1)));
    EXPECT_FALSE(tri.Contains(math::Vector2i(1, 0)));
    EXPECT_FALSE(tri.Contains(math::Vector2i(-size - 1, 0)));
    EXPECT_FALSE(tri.Contains(math::Vector2i(size, size)));
  }
}

/////////////////////////////////////////////////
TEST(TriangleTest, Perimeter)
{
  math::Triangled tri(math::Vector2d(0, 0),
                      math::Vector2d(0, 1),
                      math::Vector2d(1, 0));

  EXPECT_DOUBLE_EQ(tri.Perimeter(), 2.0 + sqrt(2.0));
}

/////////////////////////////////////////////////
TEST(TriangleTest, Area)
{
  math::Triangled tri(math::Vector2d(0, 0),
                      math::Vector2d(0, 1),
                      math::Vector2d(1, 0));

  EXPECT_NEAR(tri.Area(), 0.499999, 1e-6);
}
