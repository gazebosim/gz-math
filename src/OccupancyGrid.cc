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
#include "gz/math/OccupancyGrid.hh"

#include <cmath>
#include <cstdint>
#include <gz/utils/ImplPtr.hh>
#include <utility>
#include <vector>

using namespace gz;
using namespace math;

/////////////////////////////////////////////////
// Private implementation struct/class
class OccupancyGrid::Implementation
{
public:
  double resolutionMeters;
  int widthCells;
  int heightCells;

  // Origin of the grid in world coordinates (bottom-left corner of the grid)
  double originX;
  double originY;

  std::vector<OccupancyCellState> gridData;

  // Helper to get the 1D index from 2D grid coordinates
  int GetIndex(int _gridX, int _gridY) const
  {
    return _gridY * this->widthCells + _gridX;
  }

  // Constructor for Impl
  Implementation(double _resolutionMeters, int _widthCells, int _heightCells,
                 double _originX, double _originY)
      : resolutionMeters(_resolutionMeters),
        widthCells(_widthCells),
        heightCells(_heightCells),
        originX(_originX),
        originY(_originY),
        gridData(_widthCells * _heightCells, OccupancyCellState::Unknown)
  {
  }
};

/////////////////////////////////////////////////
// Visit the cells of a line with Bresenham's algorithm, in order from
// (_x0, _y0) to (_x1, _y1). Stops early when _visit returns false.
template <typename Visitor>
static void WalkLine(int _x0, int _y0, int _x1, int _y1, Visitor _visit)
{
  const bool steep = std::abs(_y1 - _y0) > std::abs(_x1 - _x0);

  if (steep)
  {
    std::swap(_x0, _y0);
    std::swap(_x1, _y1);
  }

  const int dx = std::abs(_x1 - _x0);
  const int dy = std::abs(_y1 - _y0);
  const int xStep = (_x0 < _x1) ? 1 : -1;
  const int yStep = (_y0 < _y1) ? 1 : -1;
  // The different start value makes a line visit the same cells in both
  // directions when there is a tie.
  int error = (_x0 < _x1) ? dx / 2 : (dx - 1) / 2;
  int y = _y0;

  for (int i = 0, x = _x0; i <= dx; ++i, x += xStep)
  {
    if (!(steep ? _visit(y, x) : _visit(x, y)))
    {
      return;
    }
    error -= dy;
    if (error < 0)
    {
      y += yStep;
      error += dx;
    }
  }
}

/////////////////////////////////////////////////
OccupancyGrid::OccupancyGrid(double resolutionMeters, int widthCells,
                             int heightCells, double originX, double originY)
    : dataPtr(gz::utils::MakeImpl<Implementation>(
          resolutionMeters, widthCells, heightCells, originX, originY))
{
}

/////////////////////////////////////////////////
bool OccupancyGrid::WorldToGrid(double worldX, double worldY, int &gridX,
                                int &gridY) const
{
  if (this->dataPtr->resolutionMeters < 1e-6)
  {
    return false;
  }
  gridX = static_cast<int>(std::round((worldX - this->dataPtr->originX) /
                                      this->dataPtr->resolutionMeters));
  gridY = static_cast<int>(std::round((worldY - this->dataPtr->originY) /
                                      this->dataPtr->resolutionMeters));
  return this->IsValidGridCoordinate(gridX, gridY);
}

/////////////////////////////////////////////////
void OccupancyGrid::GridToWorld(int gridX, int gridY, double &worldX,
                                double &worldY) const
{
  worldX = gridX * this->dataPtr->resolutionMeters + this->dataPtr->originX;
  worldY = gridY * this->dataPtr->resolutionMeters + this->dataPtr->originY;
}

/////////////////////////////////////////////////
bool OccupancyGrid::IsValidGridCoordinate(int gridX, int gridY) const
{
  return gridX >= 0 && gridX < this->dataPtr->widthCells && gridY >= 0 &&
         gridY < this->dataPtr->heightCells;
}

/////////////////////////////////////////////////
OccupancyCellState OccupancyGrid::CellState(int gridX, int gridY) const
{
  if (this->IsValidGridCoordinate(gridX, gridY))
  {
    return this->dataPtr->gridData[this->dataPtr->GetIndex(gridX, gridY)];
  }
  return OccupancyCellState::Unknown;
}

/////////////////////////////////////////////////
void OccupancyGrid::CellState(int gridX, int gridY, OccupancyCellState state)
{
  if (this->IsValidGridCoordinate(gridX, gridY))
  {
    this->dataPtr->gridData[this->dataPtr->GetIndex(gridX, gridY)] = state;
  }
}

/////////////////////////////////////////////////
void OccupancyGrid::MarkLine(int x0, int y0, int x1, int y1,
                             OccupancyCellState state)
{
  WalkLine(x0, y0, x1, y1, [&](int _x, int _y)
  {
    // Nothing is known about the cells behind an obstacle. Drawing more
    // occupied cells over an occupied one is fine though.
    if (state != OccupancyCellState::Occupied &&
        this->CellState(_x, _y) == OccupancyCellState::Occupied)
    {
      return false;
    }
    this->CellState(_x, _y, state);
    return true;
  });
}

/////////////////////////////////////////////////
int OccupancyGrid::CalculateIGain(int x0, int y0, int x1, int y1)
{
  int iGain = 0;

  WalkLine(x0, y0, x1, y1, [&](int _x, int _y)
  {
    auto res = this->CellState(_x, _y);
    if (res == OccupancyCellState::Occupied ||
        !this->IsValidGridCoordinate(_x, _y))
    {
      return false;
    }
    if (res == OccupancyCellState::Unknown)
    {
      iGain += 1;
    }
    return true;
  });
  return iGain;
}

/////////////////////////////////////////////////
bool OccupancyGrid::MarkOccupied(double worldX, double worldY)
{
  int gridX, gridY;
  if (WorldToGrid(worldX, worldY, gridX, gridY))
  {
    this->CellState(gridX, gridY, OccupancyCellState::Occupied);
    return true;
  }
  return false;
}

/////////////////////////////////////////////////
bool OccupancyGrid::MarkFree(double worldX0, double worldY0, double worldX1,
                             double worldY1)
{
  int gridX0, gridY0, gridX1, gridY1;
  if (WorldToGrid(worldX0, worldY0, gridX0, gridY0))
  {
    WorldToGrid(worldX1, worldY1, gridX1, gridY1);
    MarkLine(gridX0, gridY0, gridX1, gridY1, OccupancyCellState::Free);
    return true;
  }
  return false;
}

/////////////////////////////////////////////////
void OccupancyGrid::ExportToRGBImage(std::vector<uint8_t> &_pixels) const
{
  _pixels.assign(this->dataPtr->widthCells * this->dataPtr->heightCells * 3, 0);

  for (int gridY = 0; gridY < this->dataPtr->heightCells; ++gridY)
  {
    for (int gridX = 0; gridX < this->dataPtr->widthCells; ++gridX)
    {
      uint8_t r = 0, g = 0, b = 0;
      auto res = this->CellState(gridX, gridY);
      switch (res)
      {
        case OccupancyCellState::Occupied:
          r = 0;
          g = 0;
          b = 0;
          break;
        case OccupancyCellState::Free:
          r = 255;
          g = 255;
          b = 255;
          break;
        case OccupancyCellState::Unknown:
          r = 128;
          g = 128;
          b = 128;
          break;
        default:
          // Should never reach here
          r = 128;
          g = 128;
          b = 128;
          break;
      }

      int pixelIdx = (gridY * this->dataPtr->widthCells + gridX) * 3;

      _pixels[pixelIdx + 0] = r;
      _pixels[pixelIdx + 1] = g;
      _pixels[pixelIdx + 2] = b;
    }
  }
}

/////////////////////////////////////////////////
void OccupancyGrid::RawOccupancy(std::vector<int8_t> &_data) const
{
  _data.assign(this->dataPtr->widthCells * this->dataPtr->heightCells, 0);

  for (int gridY = 0; gridY < this->dataPtr->heightCells; ++gridY)
  {
    for (int gridX = 0; gridX < this->dataPtr->widthCells; ++gridX)
    {
      int8_t val = -1;
      auto res = this->CellState(gridX, gridY);
      switch (res)
      {
        case OccupancyCellState::Occupied:
          val = 100;
          break;
        case OccupancyCellState::Free:
          val = 0;
          break;
        case OccupancyCellState::Unknown:
          val = -1;
          break;
        default:
          val = -1;
          break;
      }

      int pixelIdx = (gridY * this->dataPtr->widthCells + gridX);
      _data[pixelIdx] = val;
    }
  }
}

/////////////////////////////////////////////////
double OccupancyGrid::Resolution() const
{
  return this->dataPtr->resolutionMeters;
}

/////////////////////////////////////////////////
int OccupancyGrid::Width() const
{
  return this->dataPtr->widthCells;
}

/////////////////////////////////////////////////
int OccupancyGrid::Height() const
{
  return this->dataPtr->heightCells;
}

/////////////////////////////////////////////////
double OccupancyGrid::OriginX() const
{
  return this->dataPtr->originX;
}

/////////////////////////////////////////////////
double OccupancyGrid::OriginY() const
{
  return this->dataPtr->originY;
}
