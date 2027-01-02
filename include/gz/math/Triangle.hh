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
#ifndef GZ_MATH_TRIANGLE_HH_
#define GZ_MATH_TRIANGLE_HH_

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <gz/math/Helpers.hh>
#include <gz/math/Line2.hh>
#include <gz/math/Vector2.hh>
#include <gz/math/config.hh>

namespace gz::math
{
  // Inline bracket to help doxygen filtering.
  inline namespace GZ_MATH_VERSION_NAMESPACE {
  //
  /// \class Triangle Triangle.hh gz/math/Triangle.hh
  /// \brief Triangle class and related functions.
  template<typename T>
  class Triangle
  {
    /// \brief Default constructor
    public: Triangle() = default;

    /// \brief Constructor
    /// \param[in] _pt1 First point that defines the triangle.
    /// \param[in] _pt2 Second point that defines the triangle.
    /// \param[in] _pt3 Third point that defines the triangle.
    public: Triangle(const math::Vector2<T> &_pt1,
                     const math::Vector2<T> &_pt2,
                     const math::Vector2<T> &_pt3)
    {
      this->Set(_pt1, _pt2, _pt3);
    }

    /// \brief Set one vertex of the triangle.
    /// \param[in] _index Index of the point to set, where
    /// 0 == first vertex, 1 == second vertex, and 2 == third vertex.
    /// The index is clamped to the range [0, 2].
    /// \param[in] _pt Value of the point to set.
    public: void Set(const unsigned int _index, const math::Vector2<T> &_pt)
    {
      this->pts[clamp(_index, 0u, 2u)] = _pt;
    }

    /// \brief Set all vertices of the triangle.
    /// \param[in] _pt1 First point that defines the triangle.
    /// \param[in] _pt2 Second point that defines the triangle.
    /// \param[in] _pt3 Third point that defines the triangle.
    public: void Set(const math::Vector2<T> &_pt1,
                     const math::Vector2<T> &_pt2,
                     const math::Vector2<T> &_pt3)
    {
      this->pts[0] = _pt1;
      this->pts[1] = _pt2;
      this->pts[2] = _pt3;
    }

    /// \brief Get whether this triangle is valid, based on triangle
    /// inequality: the sum of the lengths of any two sides must be greater
    /// than the length of the remaining side.
    /// \return True if the triangle inequality holds
    public: bool Valid() const
    {
      T a = this->Side(0).Length();
      T b = this->Side(1).Length();
      T c = this->Side(2).Length();
      return (a+b) > c && (b+c) > a && (c+a) > b;
    }

    /// \brief Get a line segment for one side of the triangle.
    /// \param[in] _index Index of the side to retrieve, where
    /// 0 == Line2(pt1, pt2),
    /// 1 == Line2(pt2, pt3),
    /// 2 == Line2(pt3, pt1)
    /// The index is clamped to the range [0, 2]
    /// \return Line segment of the requested side.
    public: Line2<T> Side(const unsigned int _index) const
    {
      if (_index == 0)
        return Line2<T>(this->pts[0], this->pts[1]);
      else if (_index == 1)
        return Line2<T>(this->pts[1], this->pts[2]);
      else
        return Line2<T>(this->pts[2], this->pts[0]);
    }

    /// \brief Check if this triangle completely contains the given line
    /// segment.
    /// \param[in] _line Line to check.
    /// \return True if the line's start and end points are both inside
    /// this triangle.
    public: bool Contains(const Line2<T> &_line) const
    {
      return this->Contains(_line[0]) && this->Contains(_line[1]);
    }

    /// \brief Get whether this triangle contains the given point.
    /// \param[in] _pt Point to check.
    /// \return True if the point is inside or on the triangle.
    public: bool Contains(const math::Vector2<T> &_pt) const
    {
      // Use doubles, so that integers can't overflow
      const Vector2d pt(_pt.X(), _pt.Y());
      const Vector2d corners[3] = {
        Vector2d(this->pts[0].X(), this->pts[0].Y()),
        Vector2d(this->pts[1].X(), this->pts[1].Y()),
        Vector2d(this->pts[2].X(), this->pts[2].Y())};

      // A triangle without an area doesn't contain any points
      const Vector2d v1 = corners[1] - corners[0];
      const Vector2d v2 = corners[2] - corners[0];
      const double left = v1.X() * v2.Y();
      const double right = v1.Y() * v2.X();
      if (!(left < right || left > right))
        return false;

      bool allLeft = true;
      bool allRight = true;
      for (int i = 0; i < 3; ++i)
      {
        const Vector2d &start = corners[i];
        const Vector2d &end = corners[(i + 1) % 3];
        const Vector2d side = end - start;
        const Vector2d diff = pt - start;

        // The sign is the side of the line that the point is on, and the value
        // is the distance to the line times its length.
        const double cross = side.X() * diff.Y() - side.Y() * diff.X();

        // A point on the line can be off by the rounding error of the
        // coordinates
        const double size = std::max(start.Abs().Max(), end.Abs().Max());
        const double tolerance = side.Length() * size * 2.0 *
          std::max(static_cast<double>(std::numeric_limits<T>::epsilon()),
                   std::numeric_limits<double>::epsilon());

        // Check if the point is on this side, between the two corners
        const double along = side.Dot(diff);
        if (std::abs(cross) < tolerance && along > -tolerance &&
            along < side.SquaredLength() + tolerance)
        {
          return true;
        }

        allLeft = allLeft && cross > 0.0;
        allRight = allRight && cross < 0.0;
      }

      // Inside if the point is on the same side of all three lines. Rounding
      // errors can hide that the point is past the end of a very thin triangle,
      // so check the bounds too.
      const auto [minX, maxX] = std::minmax(
        {corners[0].X(), corners[1].X(), corners[2].X()});
      const auto [minY, maxY] = std::minmax(
        {corners[0].Y(), corners[1].Y(), corners[2].Y()});
      return (allLeft || allRight) &&
        pt.X() >= minX && pt.X() <= maxX && pt.Y() >= minY && pt.Y() <= maxY;
    }

    /// \brief Get whether the given line intersects this triangle.
    /// \param[in] _line Line to check.
    /// \param[out] _ipt1 Return value of the first intersection point,
    /// only valid if the return value of the function is true.
    /// \param[out] _ipt2 Return value of the second intersection point,
    /// only valid if the return value of the function is true.
    /// \return True if the given line intersects this triangle.
    public: bool Intersects(const Line2<T> &_line,
                            math::Vector2<T> &_ipt1,
                            math::Vector2<T> &_ipt2) const
    {
      if (this->Contains(_line))
      {
        _ipt1 = _line[0];
        _ipt2 = _line[1];
        return true;
      }

      Line2<T> line1(this->pts[0], this->pts[1]);
      Line2<T> line2(this->pts[1], this->pts[2]);
      Line2<T> line3(this->pts[2], this->pts[0]);

      math::Vector2<T> pt;
      std::set<math::Vector2<T> > points;

      if (line1.Intersect(_line, pt))
        points.insert(pt);

      if (line2.Intersect(_line, pt))
        points.insert(pt);

      if (line3.Intersect(_line, pt))
        points.insert(pt);

      if (points.empty())
      {
        return false;
      }
      else if (points.size() == 1)
      {
        auto iter = points.begin();

        _ipt1 = *iter;
        if (this->Contains(_line[0]))
          _ipt2 = _line[0];
        else
        {
          _ipt2 = _line[1];
        }
      }
      else
      {
        auto iter = points.begin();
        _ipt1 = *(iter++);
        _ipt2 = *iter;
      }

      return true;
    }

    /// \brief Get the length of the triangle's perimeter.
    /// \return Sum of the triangle's line segments.
    public: T Perimeter() const
    {
      return this->Side(0).Length() + this->Side(1).Length() +
             this->Side(2).Length();
    }

    /// \brief Get the area of this triangle.
    /// \return Triangle's area.
    public: double Area() const
    {
      double s = this->Perimeter() / 2.0;
      T a = this->Side(0).Length();
      T b = this->Side(1).Length();
      T c = this->Side(2).Length();

      // Heron's formula
      // http://en.wikipedia.org/wiki/Heron%27s_formula
      return sqrt(s * (s-a) * (s-b) * (s-c));
    }

    /// \brief Get one of points that define the triangle.
    /// \param[in] _index The index, where 0 == first vertex,
    /// 1 == second vertex, and 2 == third vertex.
    /// The index is clamped to the range [0, 2]
    /// \return The point specified by _index.
    public: math::Vector2<T> operator[](const size_t _index) const
    {
      return this->pts[clamp(_index, GZ_ZERO_SIZE_T, GZ_TWO_SIZE_T)];
    }

    /// The points of the triangle
    private: math::Vector2<T> pts[3];
  };

  /// Integer specialization of the Triangle class.
  typedef Triangle<int> Trianglei;

  /// Double specialization of the Triangle class.
  typedef Triangle<double> Triangled;

  /// Float specialization of the Triangle class.
  typedef Triangle<float> Trianglef;
  }  // namespace GZ_MATH_VERSION_NAMESPACE
}  // namespace gz::math
#endif  // GZ_MATH_TRIANGLE_HH_
