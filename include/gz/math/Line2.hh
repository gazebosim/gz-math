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
#ifndef GZ_MATH_LINE2_HH_
#define GZ_MATH_LINE2_HH_

#include <algorithm>
#include <cmath>
#include <limits>
#include <gz/math/Vector2.hh>
#include <gz/math/config.hh>

namespace gz::math
{
  // Inline bracket to help doxygen filtering.
  inline namespace GZ_MATH_VERSION_NAMESPACE {
  //
  /// \class Line2 Line2.hh gz/math/Line2.hh
  /// \brief A two dimensional line segment. The line is defined by a
  /// start and end point.
  template<typename T>
  class Line2
  {
    /// \brief Constructor.
    /// \param[in] _ptA Start point of the line segment
    /// \param[in] _ptB End point of the line segment
    public: Line2(const math::Vector2<T> &_ptA, const math::Vector2<T> &_ptB)
    {
      this->Set(_ptA, _ptB);
    }

    /// \brief Constructor.
    /// \param[in] _x1 X coordinate of the start point.
    /// \param[in] _y1 Y coordinate of the start point.
    /// \param[in] _x2 X coordinate of the end point.
    /// \param[in] _y2 Y coordinate of the end point.
    public: Line2(T _x1, T _y1, T _x2, T _y2)
    {
      this->Set(_x1, _y1, _x2, _y2);
    }

    /// \brief Set the start and end point of the line segment
    /// \param[in] _ptA Start point of the line segment
    /// \param[in] _ptB End point of the line segment
    public: void Set(const math::Vector2<T> &_ptA,
                     const math::Vector2<T> &_ptB)
    {
      this->pts[0] = _ptA;
      this->pts[1] = _ptB;
    }

    /// \brief Set the start and end point of the line segment
    /// \param[in] _x1 X coordinate of the start point.
    /// \param[in] _y1 Y coordinate of the start point.
    /// \param[in] _x2 X coordinate of the end point.
    /// \param[in] _y2 Y coordinate of the end point.
    public: void Set(T _x1, T _y1, T _x2, T _y2)
    {
      this->pts[0].Set(_x1, _y1);
      this->pts[1].Set(_x2, _y2);
    }

    /// \brief Return the cross product of this line and the given line.
    /// Give 'a' as this line and 'b' as given line, the equation is:
    /// (a.start.x - a.end.x) * (b.start.y - b.end.y) -
    /// (a.start.y - a.end.y) * (b.start.x - b.end.x)
    /// \param[in] _line Line for the cross product computation.
    /// \return Return the cross product of this line and the given line.
    public: T CrossProduct(const Line2<T> &_line) const
    {
      return (this->pts[0].X() - this->pts[1].X()) *
             (_line[0].Y() -_line[1].Y()) -
             (this->pts[0].Y() - this->pts[1].Y()) *
             (_line[0].X() - _line[1].X());
    }

    /// \brief Return the cross product of this line and the given point.
    /// Given 'a' and 'b' as the start and end points, the equation is:
    //  (_pt.y - a.y) * (b.x - a.x) - (_pt.x - a.x) * (b.y - a.y)
    /// \param[in] _pt Point for the cross product computation.
    /// \return Return the cross product of this line and the given point.
    public: T CrossProduct(const Vector2<T> &_pt) const
    {
      return (_pt.Y() - this->pts[0].Y()) *
             (this->pts[1].X() - this->pts[0].X()) -
             (_pt.X() - this->pts[0].X()) *
             (this->pts[1].Y() - this->pts[0].Y());
    }

    /// \brief Check if the given point is collinear with this line.
    /// \param[in] _pt The point to check.
    /// \param[in] _epsilon The error bounds within which the collinear
    /// check will return true.
    /// \return Return true if the point is collinear with this line, false
    /// otherwise.
    public: bool Collinear(const math::Vector2<T> &_pt,
                           double _epsilon = 1e-6) const
    {
      return math::equal(this->CrossProduct(_pt),
          static_cast<T>(0), static_cast<T>(_epsilon));
    }

    /// \brief Check if the given line is parallel with this line.
    /// \param[in] _line The line to check.
    /// \param[in] _epsilon The error bounds within which the parallel
    /// check will return true.
    /// \return Return true if the line is parallel with this line, false
    /// otherwise. Return true if either line is a point (line with zero
    /// length).
    public: bool Parallel(const math::Line2<T> &_line,
                          double _epsilon = 1e-6) const
    {
      return math::equal(this->CrossProduct(_line),
          static_cast<T>(0), static_cast<T>(_epsilon));
    }

    /// \brief Check if the given line is collinear with this line. This
    /// is the AND of Parallel and Intersect, and the shorter line must also
    /// have the same direction as the longer one.
    /// \param[in] _line The line to check.
    /// \param[in] _epsilon The error bounds within which the collinear
    /// check will return true. The end points of the shorter line can differ
    /// by this distance, measured perpendicular to the longer line.
    /// \return Return true if the line is collinear with this line, false
    /// otherwise.
    public: bool Collinear(const math::Line2<T> &_line,
                           double _epsilon = 1e-6) const
    {
      if (!this->Parallel(_line, _epsilon) ||
          !this->Intersect(_line, _epsilon))
      {
        return false;
      }

      // Parallel compares an area with _epsilon, so short lines always pass.
      // The area divided by the longer length is a distance.
      const double length = std::max(
          std::hypot(Diff(this->pts[1].X(), this->pts[0].X()),
                     Diff(this->pts[1].Y(), this->pts[0].Y())),
          std::hypot(Diff(_line[1].X(), _line[0].X()),
                     Diff(_line[1].Y(), _line[0].Y())));
      const double tolerance = std::max(
          this->Tolerance(_line[0], _epsilon),
          this->Tolerance(_line[1], _epsilon));
      return std::abs(static_cast<double>(this->CrossProduct(_line))) <=
             tolerance * length;
    }

    /// \brief Return whether the given point is on this line segment.
    /// \param[in] _pt Point to check.
    /// \param[in] _epsilon The error bounds within which the OnSegment
    /// check will return true.
    /// \return True if the point is on the segment.
    public: bool OnSegment(const math::Vector2<T> &_pt,
                           double _epsilon = 1e-6) const
    {
      return this->Collinear(_pt, _epsilon) && this->Within(_pt, _epsilon);
    }

    /// \brief Check if the given point is between the start and end
    /// points of the line segment. This does not imply that the point is
    /// on the segment.
    /// \param[in] _pt Point to check.
    /// \param[in] _epsilon The error bounds within which the within
    /// check will return true.
    /// \return True if the point is on the segment.
    public: bool Within(const math::Vector2<T> &_pt,
                        double _epsilon = 1e-6) const
    {
      auto eps = static_cast<T>(_epsilon);
      return _pt.X() <= std::max(this->pts[0].X(),
                                 this->pts[1].X()) + eps &&
             _pt.X() >= std::min(this->pts[0].X(),
                                 this->pts[1].X()) - eps &&
             _pt.Y() <= std::max(this->pts[0].Y(),
                                 this->pts[1].Y()) + eps &&
             _pt.Y() >= std::min(this->pts[0].Y(),
                                 this->pts[1].Y()) - eps;
    }

    /// \brief Check if this line intersects the given line segment.
    /// \param[in] _line The line to check for intersection.
    /// \param[in] _epsilon The distance within which an end point of one line
    /// touches the other line.
    /// \return True if an intersection was found.
    public: bool Intersect(const Line2<T> &_line,
                           double _epsilon = 1e-6) const
    {
      math::Vector2<T> ignore;
      return this->Intersect(_line, ignore, _epsilon);
    }

    /// \brief Check if this line intersects the given line segment. The
    /// point of intersection is returned in the _pt parameter.
    /// \param[in] _line The line to check for intersection.
    /// \param[out] _pt The point of intersection. If an end point of one line
    /// touches the other line, then it is that end point, and the end points
    /// of _line are checked first. This value is only valid if the return
    /// value is true.
    /// \param[in] _epsilon The distance within which an end point of one line
    /// touches the other line.
    /// \return True if an intersection was found.
    public: bool Intersect(const Line2<T> &_line, math::Vector2<T> &_pt,
                           double _epsilon = 1e-6) const
    {
      // The lines intersect if an end point of one is on the other. This also
      // covers all parallel lines that intersect.
      for (const auto &pt : {_line[0], _line[1]})
      {
        if (this->Touches(pt, _epsilon))
        {
          _pt = pt;
          return true;
        }
      }
      for (const auto &pt : this->pts)
      {
        if (_line.Touches(pt, _epsilon))
        {
          _pt = pt;
          return true;
        }
      }

      // Otherwise the end points of each line must be on different sides of
      // the other line.
      const double sideA = _line.Side(this->pts[0]);
      const double sideB = _line.Side(this->pts[1]);
      const double sideC = this->Side(_line[0]);
      const double sideD = this->Side(_line[1]);
      if (!((sideA < 0.0 && sideB > 0.0) || (sideA > 0.0 && sideB < 0.0)) ||
          !((sideC < 0.0 && sideD > 0.0) || (sideC > 0.0 && sideD < 0.0)))
      {
        return false;
      }

      // Multiply before dividing, to be exact if T is an integer.
      const double d = sideA - sideB;
      _pt.Set(
          static_cast<T>(static_cast<double>(this->pts[0].X()) +
            Diff(this->pts[1].X(), this->pts[0].X()) * sideA / d),
          static_cast<T>(static_cast<double>(this->pts[0].Y()) +
            Diff(this->pts[1].Y(), this->pts[0].Y()) * sideA / d));

      // If the lines are collinear with a gap between them, then the signs
      // above are only rounding errors, and the point isn't on _line.
      return _line.Within(_pt, _line.Tolerance(_pt, _epsilon));
    }

    /// \brief Get the length of the line
    /// \return The length of the line.
    public: T Length() const
    {
      return static_cast<T>(this->pts[0].Distance(this->pts[1]));
    }

    /// \brief Get the slope of the line
    /// \return The slope of the line, NAN_D if the line is vertical.
    public: double Slope() const
    {
      if (math::equal(this->pts[1].X(), this->pts[0].X()))
        return NAN_D;

      return (this->pts[1].Y() - this->pts[0].Y()) /
             static_cast<double>(this->pts[1].X() - this->pts[0].X());
    }

    /// \brief Equality operator.
    /// \param[in] _line Line to compare for equality.
    /// \return True if the given line is equal to this line
    public: bool operator==(const Line2<T> &_line) const
    {
      return this->pts[0] == _line[0] && this->pts[1] == _line[1];
    }

    /// \brief Inequality operator.
    /// \param[in] _line Line to compare for inequality.
    /// \return True if the given line is not to this line
    public: bool operator!=(const Line2<T> &_line) const
    {
      return !(*this == _line);
    }

    /// \brief Get the start or end point.
    /// \param[in] _index 0 = start point, 1 = end point. The _index
    /// is clamped to the range [0, 1]
    public: math::Vector2<T> operator[](size_t _index) const
    {
      return this->pts[clamp(_index, GZ_ZERO_SIZE_T, GZ_ONE_SIZE_T)];
    }

    /// \brief Stream extraction operator
    /// \param[in] _out output stream
    /// \param[in] _line Line2 to output
    /// \return The stream
    public: friend std::ostream &operator<<(
                std::ostream &_out, const Line2<T> &_line)
    {
      _out << _line[0] << " " << _line[1];
      return _out;
    }

    /// \brief Subtract two coordinates as doubles, so that integers can't
    /// overflow.
    /// \param[in] _a First coordinate.
    /// \param[in] _b Second coordinate.
    /// \return _a - _b
    private: static double Diff(T _a, T _b)
    {
      return static_cast<double>(_a) - static_cast<double>(_b);
    }

    /// \brief Same as CrossProduct with a point, but computed with doubles.
    /// The sign is the side of the line that the point is on.
    /// \param[in] _pt The point.
    /// \return The cross product of this line and the point.
    private: double Side(const math::Vector2<T> &_pt) const
    {
      return Diff(_pt.Y(), this->pts[0].Y()) *
             Diff(this->pts[1].X(), this->pts[0].X()) -
             Diff(_pt.X(), this->pts[0].X()) *
             Diff(this->pts[1].Y(), this->pts[0].Y());
    }

    /// \brief Get the distance that a point can be away from this line.
    /// \param[in] _pt The point.
    /// \param[in] _epsilon The requested distance.
    /// \return _epsilon as T, or the rounding error of the coordinates if
    /// that is larger.
    private: double Tolerance(const math::Vector2<T> &_pt,
                              double _epsilon) const
    {
      double size = 0.0;
      for (const auto &p : {this->pts[0], this->pts[1], _pt})
      {
        size = std::max(size, std::abs(static_cast<double>(p.X())));
        size = std::max(size, std::abs(static_cast<double>(p.Y())));
      }
      return std::max(static_cast<double>(static_cast<T>(_epsilon)),
          2.0 * static_cast<double>(std::numeric_limits<T>::epsilon()) * size);
    }

    /// \brief Check if a point is on this line segment. Unlike OnSegment, the
    /// error bound is a distance and doesn't depend on the line's length.
    /// \param[in] _pt The point to check.
    /// \param[in] _epsilon The largest distance that counts as touching.
    /// \return True if the point is on the segment.
    private: bool Touches(const math::Vector2<T> &_pt, double _epsilon) const
    {
      if (!this->Within(_pt, _epsilon))
        return false;

      // The cross product is the distance to the line times its length.
      const double length = std::hypot(
          Diff(this->pts[1].X(), this->pts[0].X()),
          Diff(this->pts[1].Y(), this->pts[0].Y()));
      return std::abs(this->Side(_pt)) <=
             this->Tolerance(_pt, _epsilon) * length;
    }

    /// \brief The start and end points of the line segment.
    private: math::Vector2<T> pts[2];
  };


  typedef Line2<int> Line2i;
  typedef Line2<double> Line2d;
  typedef Line2<float> Line2f;
  }  // namespace GZ_MATH_VERSION_NAMESPACE
}  // namespace gz::math
#endif  // GZ_MATH_LINE2_HH_
