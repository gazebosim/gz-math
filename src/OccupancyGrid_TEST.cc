/*
 * Copyright (C) 2025 Open Source Robotics Foundation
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

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <utility>
#include <vector>

#include "gz/math/OccupancyGrid.hh"

using namespace gz;
using namespace math;

/////////////////////////////////////////////////
TEST(OccupancyGridTest, Constructor)
{
  const double resolution = 0.1;
  const int width = 10;
  const int height = 20;
  const double originX = -5.0;
  const double originY = -10.0;

  OccupancyGrid grid(resolution, width, height, originX, originY);

  EXPECT_DOUBLE_EQ(grid.Resolution(), resolution);
  EXPECT_EQ(grid.Width(), width);
  EXPECT_EQ(grid.Height(), height);
  EXPECT_DOUBLE_EQ(grid.OriginX(), originX);
  EXPECT_DOUBLE_EQ(grid.OriginY(), originY);

  // Verify all cells are initialized to Unknown
  for (int y = 0; y < height; ++y)
  {
    for (int x = 0; x < width; ++x)
    {
      EXPECT_EQ(grid.CellState(x, y), OccupancyCellState::Unknown);
    }
  }
}

/////////////////////////////////////////////////
TEST(OccupancyGridTest, MoveOperations)
{
  OccupancyGrid grid1(0.1, 10, 10);
  grid1.CellState(1, 1, OccupancyCellState::Occupied);

  // Test Move Constructor
  OccupancyGrid grid2(std::move(grid1));
  EXPECT_EQ(grid2.CellState(1, 1), OccupancyCellState::Occupied);

  // grid1 should be in a valid but unspecified state.
  // Let's check if it's still usable.
  // For instance, we could try to re-assign to it.
  grid1 = OccupancyGrid(0.05, 5, 5);
  EXPECT_EQ(grid1.Width(), 5);

  // Test Move Assignment
  OccupancyGrid grid3(0.2, 20, 20);
  grid3.CellState(2, 2, OccupancyCellState::Free);
  grid1 = std::move(grid3);
  EXPECT_EQ(grid1.CellState(2, 2), OccupancyCellState::Free);
}

/////////////////////////////////////////////////
TEST(OccupancyGridTest, CoordinateConversions)
{
  OccupancyGrid grid(0.5, 10, 10, 1.0, 2.0);

  // Test WorldToGrid
  int gridX, gridY;
  EXPECT_TRUE(grid.WorldToGrid(1.0, 2.0, gridX, gridY));
  EXPECT_EQ(gridX, 0);
  EXPECT_EQ(gridY, 0);

  EXPECT_TRUE(grid.WorldToGrid(5.4, 6.4, gridX, gridY));
  EXPECT_EQ(gridX, 9);
  EXPECT_EQ(gridY, 9);

  // Test out of bounds
  EXPECT_FALSE(grid.WorldToGrid(0.0, 0.0, gridX, gridY));

  // Test GridToWorld
  double worldX, worldY;
  grid.GridToWorld(0, 0, worldX, worldY);
  EXPECT_DOUBLE_EQ(worldX, 1.0);
  EXPECT_DOUBLE_EQ(worldY, 2.0);

  grid.GridToWorld(9, 9, worldX, worldY);
  EXPECT_DOUBLE_EQ(worldX, 5.5);
  EXPECT_DOUBLE_EQ(worldY, 6.5);
}

/////////////////////////////////////////////////
TEST(OccupancyGridTest, CellState)
{
  OccupancyGrid grid(1.0, 5, 5);

  // Test initial state
  EXPECT_EQ(grid.CellState(2, 2), OccupancyCellState::Unknown);

  // Test setting and getting state
  grid.CellState(2, 2, OccupancyCellState::Occupied);
  EXPECT_EQ(grid.CellState(2, 2), OccupancyCellState::Occupied);

  grid.CellState(2, 2, OccupancyCellState::Free);
  EXPECT_EQ(grid.CellState(2, 2), OccupancyCellState::Free);

  // Test out-of-bounds access
  grid.CellState(10, 10, OccupancyCellState::Occupied);
  EXPECT_EQ(grid.CellState(10, 10), OccupancyCellState::Unknown);
}

/////////////////////////////////////////////////
TEST(OccupancyGridTest, MarkOccupiedAndFree)
{
  OccupancyGrid grid(0.1, 10, 10);

  // Mark a point as occupied
  grid.MarkOccupied(0.55, 0.55);
  int gridX, gridY;
  grid.WorldToGrid(0.55, 0.55, gridX, gridY);
  EXPECT_EQ(grid.CellState(gridX, gridY), OccupancyCellState::Occupied);

  // Mark a line as free
  grid.MarkFree(0.1, 0.1, 0.8, 0.1);
  for (int i = 1; i <= 8; ++i) {
    EXPECT_EQ(grid.CellState(i, 1), OccupancyCellState::Free);
  }
}

/////////////////////////////////////////////////
TEST(OccupancyGridTest, Bresenham)
{
  OccupancyGrid grid(1.0, 10, 10);

  // Mark a diagonal line
  grid.MarkLine(0, 0, 5, 5, OccupancyCellState::Occupied);
  for (int i = 0; i <= 5; ++i) {
    EXPECT_EQ(grid.CellState(i, i), OccupancyCellState::Occupied);
  }

  // Mark a non-steep line that does not overlap
  grid.MarkLine(0, 6, 8, 8, OccupancyCellState::Free);
  EXPECT_EQ(grid.CellState(0, 6), OccupancyCellState::Free);
  EXPECT_EQ(grid.CellState(1, 6), OccupancyCellState::Free);
  EXPECT_EQ(grid.CellState(2, 6), OccupancyCellState::Free);
  EXPECT_EQ(grid.CellState(3, 7), OccupancyCellState::Free);
  EXPECT_EQ(grid.CellState(4, 7), OccupancyCellState::Free);
  EXPECT_EQ(grid.CellState(5, 7), OccupancyCellState::Free);
  EXPECT_EQ(grid.CellState(6, 7), OccupancyCellState::Free);
  EXPECT_EQ(grid.CellState(7, 8), OccupancyCellState::Free);
  EXPECT_EQ(grid.CellState(8, 8), OccupancyCellState::Free);
}

/////////////////////////////////////////////////
TEST(OccupancyGridTest, IGain)
{
  OccupancyGrid grid(1.0, 10, 10);

  // Test on a completely unknown grid
  EXPECT_EQ(grid.CalculateIGain(0, 0, 5, 0), 6);

  // Introduce an obstacle
  grid.CellState(3, 0, OccupancyCellState::Occupied);
  EXPECT_EQ(grid.CalculateIGain(0, 0, 5, 0), 3);

  // Mark some as free
  grid.CellState(1, 0, OccupancyCellState::Free);
  EXPECT_EQ(grid.CalculateIGain(0, 0, 5, 0), 2);

  // Test out of bounds
  EXPECT_EQ(grid.CalculateIGain(0, 0, 15, 0), 2);
}

/////////////////////////////////////////////////
TEST(OccupancyGridTest, ExportToRGBImage)
{
  OccupancyGrid grid(1.0, 2, 2);
  grid.CellState(0, 0, OccupancyCellState::Free);
  grid.CellState(0, 1, OccupancyCellState::Occupied);
  grid.CellState(1, 0, OccupancyCellState::Unknown);
  // (1, 1) is implicitly Unknown

  std::vector<uint8_t> pixels;
  grid.ExportToRGBImage(pixels);

  // Expected size: 2x2 grid * 3 channels (RGB)
  ASSERT_EQ(pixels.size(), 12);

  // Check pixel colors (in row-major order)
  // (0, 0) - Free (White)
  EXPECT_EQ(pixels[0], 255);
  EXPECT_EQ(pixels[1], 255);
  EXPECT_EQ(pixels[2], 255);
  // (1, 0) - Unknown (Gray)
  EXPECT_EQ(pixels[3], 128);
  EXPECT_EQ(pixels[4], 128);
  EXPECT_EQ(pixels[5], 128);
  // (0, 1) - Occupied (Black)
  EXPECT_EQ(pixels[6], 0);
  EXPECT_EQ(pixels[7], 0);
  EXPECT_EQ(pixels[8], 0);
  // (1, 1) - Unknown (Gray)
  EXPECT_EQ(pixels[9], 128);
  EXPECT_EQ(pixels[10], 128);
  EXPECT_EQ(pixels[11], 128);
}

/////////////////////////////////////////////////
TEST(OccupancyGridTest, GetRawOccupancy)
{
  OccupancyGrid grid(1.0, 3, 2);
  grid.CellState(0, 0, OccupancyCellState::Free);
  grid.CellState(1, 0, OccupancyCellState::Occupied);
  grid.CellState(2, 0, OccupancyCellState::Unknown);
  grid.CellState(0, 1, OccupancyCellState::Occupied);
  grid.CellState(1, 1, OccupancyCellState::Free);
  grid.CellState(2, 1, OccupancyCellState::Unknown);

  std::vector<int8_t> data;
  grid.RawOccupancy(data);

  ASSERT_EQ(data.size(), 6);

  // Check values based on CellState enum
  EXPECT_EQ(data[0], 0);
  EXPECT_EQ(data[1], 100);
  EXPECT_EQ(data[2], -1);
  EXPECT_EQ(data[3], 100);
  EXPECT_EQ(data[4], 0);
  EXPECT_EQ(data[5], -1);
}

/////////////////////////////////////////////////
TEST(OccupancyGridTest, BoundaryConditions)
{
  OccupancyGrid grid(0.1, 10, 10, -0.5, -0.5);

  int gridX, gridY;
  // Test corners
  EXPECT_TRUE(grid.WorldToGrid(-0.5, -0.5, gridX, gridY));
  EXPECT_EQ(gridX, 0);
  EXPECT_EQ(gridY, 0);

  EXPECT_TRUE(grid.WorldToGrid(0.4, 0.4, gridX, gridY));
  EXPECT_EQ(gridX, 9);
  EXPECT_EQ(gridY, 9);

  // Test just outside boundaries
  EXPECT_FALSE(grid.WorldToGrid(-0.56, -0.5, gridX, gridY));

  // Test IsValidGridCoordinate
  EXPECT_TRUE(grid.IsValidGridCoordinate(0, 0));
  EXPECT_TRUE(grid.IsValidGridCoordinate(9, 9));
  EXPECT_FALSE(grid.IsValidGridCoordinate(-1, 5));
  EXPECT_FALSE(grid.IsValidGridCoordinate(5, -1));
  EXPECT_FALSE(grid.IsValidGridCoordinate(10, 5));
  EXPECT_FALSE(grid.IsValidGridCoordinate(5, 10));
}

/////////////////////////////////////////////////
TEST(OccupancyGridTest, MarkLineOverOccupied)
{
  OccupancyGrid grid(1.0, 10, 10);

  grid.CellState(3, 3, OccupancyCellState::Occupied);
  grid.CellState(5, 5, OccupancyCellState::Occupied);

  // Mark a line that passes through the occupied cells
  grid.MarkLine(1, 1, 7, 7, OccupancyCellState::Free);

  // The occupied cells should remain occupied
  EXPECT_EQ(grid.CellState(3, 3), OccupancyCellState::Occupied);
  EXPECT_EQ(grid.CellState(5, 5), OccupancyCellState::Occupied);

  // Other cells on the line befor the occupied location
  // should be free
  EXPECT_EQ(grid.CellState(1, 1), OccupancyCellState::Free);
  EXPECT_EQ(grid.CellState(2, 2), OccupancyCellState::Free);

  // Do not clear lines passed the occupied location,
  // leave them as unknown.
  EXPECT_EQ(grid.CellState(4, 4), OccupancyCellState::Unknown);
  EXPECT_EQ(grid.CellState(6, 6), OccupancyCellState::Unknown);
  EXPECT_EQ(grid.CellState(7, 7), OccupancyCellState::Unknown);
}

/////////////////////////////////////////////////
TEST(OccupancyGridTest, MarkLineStopsAtObstacle)
{
  // Lines from the center into all octants, and along the axes and diagonals
  const int c = 10;
  const std::vector<std::pair<int, int>> ends = {
    {9, 4}, {4, 9}, {-4, 9}, {-9, 4}, {-9, -4}, {-4, -9}, {4, -9}, {9, -4},
    {9, 0}, {0, 9}, {-9, 0}, {0, -9}, {9, 9}, {-9, 9}, {-9, -9}, {9, -9}};

  for (const auto &[ex, ey] : ends)
  {
    SCOPED_TRACE(testing::Message() << "end " << ex << ", " << ey);

    // Without an obstacle the line has 10 cells
    OccupancyGrid open(1.0, 21, 21);
    open.MarkLine(c, c, c + ex, c + ey, OccupancyCellState::Free);

    // The obstacle is the 5th cell of the line
    const int wx = c + static_cast<int>(std::lround(ex * 4 / 9.0));
    const int wy = c + static_cast<int>(std::lround(ey * 4 / 9.0));
    ASSERT_EQ(open.CellState(wx, wy), OccupancyCellState::Free);

    OccupancyGrid grid(1.0, 21, 21);
    grid.CellState(wx, wy, OccupancyCellState::Occupied);
    grid.MarkLine(c, c, c + ex, c + ey, OccupancyCellState::Free);

    OccupancyGrid wall(1.0, 21, 21);
    wall.CellState(wx, wy, OccupancyCellState::Occupied);
    wall.MarkLine(c, c, c + ex, c + ey, OccupancyCellState::Occupied);

    int openCount = 0;
    int freeCount = 0;
    for (int y = 0; y < 21; ++y)
    {
      for (int x = 0; x < 21; ++x)
      {
        const bool onLine = open.CellState(x, y) == OccupancyCellState::Free;
        openCount += onLine;

        // Only cells in front of the obstacle are marked
        const int dist = std::max(std::abs(x - c), std::abs(y - c));
        auto expected = OccupancyCellState::Unknown;
        if (x == wx && y == wy)
          expected = OccupancyCellState::Occupied;
        else if (onLine && dist < 4)
          expected = OccupancyCellState::Free;
        EXPECT_EQ(grid.CellState(x, y), expected) << x << ", " << y;
        freeCount += grid.CellState(x, y) == OccupancyCellState::Free;

        // An occupied line continues through the obstacle
        EXPECT_EQ(wall.CellState(x, y), onLine ?
          OccupancyCellState::Occupied : OccupancyCellState::Unknown)
          << x << ", " << y;
      }
    }
    EXPECT_EQ(openCount, 10);
    EXPECT_EQ(freeCount, 4);
  }
}

/////////////////////////////////////////////////
TEST(OccupancyGridTest, LineIsTheSameInBothDirections)
{
  for (int x = 0; x < 9; ++x)
  {
    for (int y = 0; y < 9; ++y)
    {
      OccupancyGrid forward(1.0, 9, 9);
      OccupancyGrid backward(1.0, 9, 9);
      forward.MarkLine(4, 4, x, y, OccupancyCellState::Free);
      backward.MarkLine(x, y, 4, 4, OccupancyCellState::Free);

      std::vector<int8_t> forwardData;
      std::vector<int8_t> backwardData;
      forward.RawOccupancy(forwardData);
      backward.RawOccupancy(backwardData);
      EXPECT_EQ(forwardData, backwardData) << x << ", " << y;
    }
  }
}

/////////////////////////////////////////////////
TEST(OccupancyGridTest, IGainCountsFromStart)
{
  // The obstacle is the 4th cell of each line, with 6 more cells behind it
  const int c = 10;
  const std::vector<std::pair<int, int>> dirs = {
    {1, 0}, {1, 1}, {0, 1}, {-1, 1}, {-1, 0}, {-1, -1}, {0, -1}, {1, -1}};

  for (const auto &[dx, dy] : dirs)
  {
    SCOPED_TRACE(testing::Message() << "direction " << dx << ", " << dy);
    OccupancyGrid grid(1.0, 21, 21);
    const int endX = c + 9 * dx;
    const int endY = c + 9 * dy;
    EXPECT_EQ(grid.CalculateIGain(c, c, endX, endY), 10);

    grid.CellState(c + 3 * dx, c + 3 * dy, OccupancyCellState::Occupied);
    EXPECT_EQ(grid.CalculateIGain(c, c, endX, endY), 3);
    EXPECT_EQ(grid.CalculateIGain(endX, endY, c, c), 6);

    // Starting on the obstacle, and ending on it
    EXPECT_EQ(grid.CalculateIGain(
      c + 3 * dx, c + 3 * dy, endX, endY), 0);
    EXPECT_EQ(grid.CalculateIGain(
      c, c, c + 3 * dx, c + 3 * dy), 3);

    // The end is outside of the grid, then the start
    OccupancyGrid empty(1.0, 21, 21);
    EXPECT_EQ(empty.CalculateIGain(
      c, c, c + 15 * dx, c + 15 * dy), 11);
    EXPECT_EQ(empty.CalculateIGain(
      c + 15 * dx, c + 15 * dy, c, c), 0);
  }

  // A line with a single cell
  OccupancyGrid grid(1.0, 21, 21);
  EXPECT_EQ(grid.CalculateIGain(c, c, c, c), 1);
  grid.CellState(c, c, OccupancyCellState::Occupied);
  EXPECT_EQ(grid.CalculateIGain(c, c, c, c), 0);
}
