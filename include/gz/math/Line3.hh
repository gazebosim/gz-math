/*
 * Copyright (C) 2015 Open Source Robotics Foundation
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
#ifndef GZ_MATH_LINE3_HH_
#define GZ_MATH_LINE3_HH_

#include <algorithm>
#include <cmath>
#include <limits>
#include <gz/math/Vector3.hh>
#include <gz/math/config.hh>

namespace gz::math
{
  // Inline bracket to help doxygen filtering.
  inline namespace GZ_MATH_VERSION_NAMESPACE {
  //
  /// \class Line3 Line3.hh gz/math/Line3.hh
  /// \brief A three dimensional line segment. The line is defined by a
  /// start and end point.
  template<typename T>
  class Line3
  {
    /// \brief Line Constructor
    public: Line3() = default;

    /// \brief Constructor.
    /// \param[in] _ptA Start point of the line segment
    /// \param[in] _ptB End point of the line segment
    public: Line3(const math::Vector3<T> &_ptA, const math::Vector3<T> &_ptB)
    {
      this->Set(_ptA, _ptB);
    }

    /// \brief 2D Constructor where Z coordinates are 0
    /// \param[in] _x1 X coordinate of the start point.
    /// \param[in] _y1 Y coordinate of the start point.
    /// \param[in] _x2 X coordinate of the end point.
    /// \param[in] _y2 Y coordinate of the end point.
    public: Line3(const T _x1, const T _y1,
      const T _x2, const T _y2)
    {
      this->Set(_x1, _y1, _x2, _y2);
    }

    /// \brief Constructor.
    /// \param[in] _x1 X coordinate of the start point.
    /// \param[in] _y1 Y coordinate of the start point.
    /// \param[in] _z1 Z coordinate of the start point.
    /// \param[in] _x2 X coordinate of the end point.
    /// \param[in] _y2 Y coordinate of the end point.
    /// \param[in] _z2 Z coordinate of the end point.
    public: Line3(const T _x1, const T _y1,
      const T _z1, const T _x2,
      const T _y2, const T _z2)
    {
      this->Set(_x1, _y1, _z1, _x2, _y2, _z2);
    }

    /// \brief Set the start and end point of the line segment
    /// \param[in] _ptA Start point of the line segment
    /// \param[in] _ptB End point of the line segment
    public: void Set(const math::Vector3<T> &_ptA,
                     const math::Vector3<T> &_ptB)
    {
      this->pts[0] = _ptA;
      this->pts[1] = _ptB;
    }

    /// \brief Set the start point of the line segment
    /// \param[in] _ptA Start point of the line segment
    public: void SetA(const math::Vector3<T> &_ptA)
    {
      this->pts[0] = _ptA;
    }

    /// \brief Set the end point of the line segment
    /// \param[in] _ptB End point of the line segment
    public: void SetB(const math::Vector3<T> &_ptB)
    {
      this->pts[1] = _ptB;
    }

    /// \brief Set the start and end point of the line segment, assuming that
    /// both points have the same height.
    /// \param[in] _x1 X coordinate of the start point.
    /// \param[in] _y1 Y coordinate of the start point.
    /// \param[in] _x2 X coordinate of the end point.
    /// \param[in] _y2 Y coordinate of the end point.
    /// \param[in] _z Z coordinate of both points,
    /// by default _z is set to 0.
    public: void Set(const T _x1, const T _y1,
      const T _x2, const T _y2,
      const T _z = 0)
    {
      this->pts[0].Set(_x1, _y1, _z);
      this->pts[1].Set(_x2, _y2, _z);
    }

    /// \brief Set the start and end point of the line segment
    /// \param[in] _x1 X coordinate of the start point.
    /// \param[in] _y1 Y coordinate of the start point.
    /// \param[in] _z1 Z coordinate of the start point.
    /// \param[in] _x2 X coordinate of the end point.
    /// \param[in] _y2 Y coordinate of the end point.
    /// \param[in] _z2 Z coordinate of the end point.
    public: void Set(const T _x1, const T _y1,
      const T _z1, const T _x2,
      const T _y2, const T _z2)
    {
      this->pts[0].Set(_x1, _y1, _z1);
      this->pts[1].Set(_x2, _y2, _z2);
    }

    /// \brief Get the direction of the line
    /// \return The direction vector
    public: math::Vector3<T> Direction() const
    {
      return (this->pts[1] - this->pts[0]).Normalize();
    }

    /// \brief Get the length of the line
    /// \return The length of the line.
    public: T Length() const
    {
      return static_cast<T>(this->pts[0].Distance(this->pts[1]));
    }

    /// \brief Get the shortest line between this line and the
    /// provided line.
    ///
    /// If the two lines are parallel, there can be more than one shortest
    /// line. In that case the result starts or ends at an end point of one of
    /// the lines, and the first point of this line is preferred.
    /// \param[in] _line Line to compare against this.
    /// \param[out] _result The shortest line between _line and this.
    /// \param[in] _epsilon Error tolerance. A line is considered a point if it
    /// is shorter than this along every axis. It is also the largest squared
    /// sine of the angle between two lines that are handled as parallel.
    /// \return True if a solution was found. False if a solution is not
    /// possible.
    public: bool Distance(const Line3<T> &_line, Line3<T> &_result,
                          const double _epsilon = 1e-6) const
    {
      Vector3<T> p13 = this->pts[0] - _line[0];
      Vector3<T> p43 = _line[1] - _line[0];

      if (std::abs(p43.X()) < _epsilon && std::abs(p43.Y()) < _epsilon &&
          std::abs(p43.Z()) < _epsilon)
      {
        return false;
      }

      Vector3<T> p21 = this->pts[1] - this->pts[0];

      if (std::abs(p21.X()) < _epsilon && std::abs(p21.Y()) < _epsilon &&
          std::abs(p21.Z()) < _epsilon)
      {
        return false;
      }

      double d1343 = p13.Dot(p43);
      double d4321 = p43.Dot(p21);
      double d1321 = p13.Dot(p21);
      double d4343 = p43.Dot(p43);
      double d2121 = p21.Dot(p21);

      double denom = d2121 * d4343 - d4321 * d4321;

      // The lines are parallel, or almost parallel. The tolerance is relative,
      // so that it doesn't depend on the length of the lines.
      if (denom <= _epsilon * d2121 * d4343)
      {
        // Two parallel segments are always closest at an end point of one of
        // them, so check all four. The first point of this line is used if
        // there is a tie.
        _result.Set(this->pts[0], _line.ClosestPoint(this->pts[0]));

        const Line3<T> candidates[] = {
          Line3<T>(this->pts[1], _line.ClosestPoint(this->pts[1])),
          Line3<T>(this->ClosestPoint(_line[0]), _line[0]),
          Line3<T>(this->ClosestPoint(_line[1]), _line[1])};

        for (const auto &candidate : candidates)
        {
          if (candidate.Length() < _result.Length())
            _result = candidate;
        }

        // Lines that are almost parallel can also be closest in between.
        if (denom > 0.0)
        {
          const double s = (d1343 * d4321 - d1321 * d4343) / denom;
          const double t = (d1343 + d4321 * s) / d4343;
          if (s > 0.0 && s < 1.0 && t > 0.0 && t < 1.0)
          {
            const Line3<T> candidate(
                this->pts[0] + (p21 * static_cast<T>(s)),
                _line[0] + (p43 * static_cast<T>(t)));
            if (candidate.Length() < _result.Length())
              _result = candidate;
          }
        }

        return true;
      }

      double numer = d1343 * d4321 - d1321 * d4343;

      double mua = clamp(numer / denom, 0.0, 1.0);
      double mub = (d1343 + d4321 * mua) / d4343;

      // If the closest point is past an end of _line, then use that end, and
      // find the point on this line that is closest to it.
      if (mub < 0.0 || mub > 1.0)
      {
        mub = clamp(mub, 0.0, 1.0);
        mua = clamp((d4321 * mub - d1321) / d2121, 0.0, 1.0);
      }

      _result.Set(this->pts[0] + (p21 * static_cast<T>(mua)),
                  _line[0] + (p43 * static_cast<T>(mub)));

      return true;
    }

    /// \brief Calculate shortest distance between line and point
    /// \param[in] _pt Point which we are measuring distance to.
    /// \returns Distance from point to line.
    public: T Distance(const Vector3<T> &_pt)
    {
      auto line = this->pts[1] - this->pts[0];
      auto ptTo0 = _pt - this->pts[0];
      auto ptTo1 = _pt - this->pts[1];

      // Point is projected beyond pt0 or the line has length 0
      if (ptTo0.Dot(line) <= static_cast<T>(0))
      {
        return ptTo0.Length();
      }

      // Point is projected beyond pt1
      if (ptTo1.Dot(line) >= static_cast<T>(0))
      {
        return ptTo1.Length();
      }

      // Distance to point projected onto line
      // line.Length() will have to be > 0 at this point otherwise it would
      // return at line 244.
      auto d = ptTo0.Cross(line);
      auto lineLength = line.Length();
      assert(lineLength > 0);
      return d.Length() / lineLength;
    }

    /// \brief Check if this line intersects the given line segment.
    /// \param[in] _line The line to check for intersection.
    /// \param[in] _epsilon The error bounds within which the intersection
    /// check will return true.
    /// \return True if an intersection was found.
    public: bool Intersect(const Line3<T> &_line,
                           double _epsilon = 1e-6) const
    {
      math::Vector3<T> ignore;
      return this->Intersect(_line, ignore, _epsilon);
    }

    /// \brief Test if this line and the given line are coplanar.
    /// \param[in] _line Line to check against.
    /// \param[in] _epsilon The error bounds within which the
    /// check will return true.
    /// \return True if the two lines are coplanar.
    public: bool Coplanar(const Line3<T> &_line,
                          const double _epsilon = 1e-6) const
    {
      return std::abs((_line[0] - this->pts[0]).Dot(
            (this->pts[1] - this->pts[0]).Cross(_line[1] - _line[0])))
        <= _epsilon;
    }

    /// \brief Test if this line and the given line are parallel.
    /// \param[in] _line Line to check against.
    /// \param[in] _epsilon The error bounds within which the
    /// check will return true.
    /// \return True if the two lines are parallel.
    public: bool Parallel(const Line3<T> &_line,
                          const double _epsilon = 1e-6) const
    {
      return (this->pts[1] - this->pts[0]).Cross(
          _line[1] - _line[0]).Length() <= _epsilon;
    }

    /// \brief Check if this line intersects the given line segment. The
    /// point of intersection is returned in the _pt parameter.
    /// \param[in] _line The line to check for intersection.
    /// \param[out] _pt The point of intersection. This value is only
    /// valid if the return value is true.
    /// \param[in] _epsilon The error bounds within which the intersection
    /// check will return true.
    /// \return True if an intersection was found.
    public: bool Intersect(const Line3<T> &_line, math::Vector3<T> &_pt,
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

      // Only skip lines that are exactly parallel. Lines that are short or
      // almost parallel can still cross.
      if (this->Parallel(_line, 0.0))
        return false;

      // Get the line that is the shortest distance between this and _line
      math::Line3<T> distLine;
      if (!this->Distance(_line, distLine, _epsilon))
        return false;

      // If the length of the line is less than epsilon, then they
      // intersect.
      if (distLine.Length() < _epsilon)
      {
        _pt = distLine[0];
        return true;
      }

      return false;
    }

    /// \brief Check if the given point is between the start and end
    /// points of the line segment.
    /// \param[in] _pt Point to check.
    /// \param[in] _epsilon The error bounds within which the within
    /// check will return true.
    /// \return True if the point is on the segment.
    public: bool Within(const math::Vector3<T> &_pt,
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
                                 this->pts[1].Y()) - eps &&
             _pt.Z() <= std::max(this->pts[0].Z(),
                                 this->pts[1].Z()) + eps &&
             _pt.Z() >= std::min(this->pts[0].Z(),
                                 this->pts[1].Z()) - eps;
    }

    /// \brief Equality operator.
    /// \param[in] _line Line to compare for equality.
    /// \return True if the given line is equal to this line
    public: bool operator==(const Line3<T> &_line) const
    {
      return this->pts[0] == _line[0] && this->pts[1] == _line[1];
    }

    /// \brief Inequality operator.
    /// \param[in] _line Line to compare for inequality.
    /// \return True if the given line is not to this line
    public: bool operator!=(const Line3<T> &_line) const
    {
      return !(*this == _line);
    }

    /// \brief Get the start or end point.
    /// \param[in] _index 0 = start point, 1 = end point. The _index
    /// parameter is clamped to the range [0, 1].
    public: math::Vector3<T> operator[](const size_t _index) const
    {
      return this->pts[clamp(_index, GZ_ZERO_SIZE_T, GZ_ONE_SIZE_T)];
    }

    /// \brief Stream extraction operator
    /// \param[in] _out output stream
    /// \param[in] _line Line3 to output
    /// \return The stream
    public: friend std::ostream &operator<<(
                std::ostream &_out, const Line3<T> &_line)
    {
      _out << _line[0] << " " << _line[1];
      return _out;
    }

    /// \brief Get the point on this line segment that is closest to a point.
    /// \param[in] _pt The point.
    /// \return The closest point, which can be one of the end points.
    private: math::Vector3<T> ClosestPoint(const math::Vector3<T> &_pt) const
    {
      const math::Vector3<T> line = this->pts[1] - this->pts[0];
      const double lengthSquared = line.Dot(line);
      if (lengthSquared <= 0.0)
        return this->pts[0];

      const double t = clamp(
          (_pt - this->pts[0]).Dot(line) / lengthSquared, 0.0, 1.0);
      return math::Vector3<T>(
          static_cast<T>(this->pts[0].X() + line.X() * t),
          static_cast<T>(this->pts[0].Y() + line.Y() * t),
          static_cast<T>(this->pts[0].Z() + line.Z() * t));
    }

    /// \brief Check if a point is on this line segment, using the distance to
    /// the segment.
    /// \param[in] _pt The point to check.
    /// \param[in] _epsilon The largest distance that counts as touching. It is
    /// increased if the coordinates are too large to be that accurate in T.
    /// \return True if the point is on the segment.
    private: bool Touches(const math::Vector3<T> &_pt, double _epsilon) const
    {
      double size = 0.0;
      for (const auto &p : {this->pts[0], this->pts[1], _pt})
      {
        size = std::max(size, std::abs(static_cast<double>(p.X())));
        size = std::max(size, std::abs(static_cast<double>(p.Y())));
        size = std::max(size, std::abs(static_cast<double>(p.Z())));
      }
      const double tolerance = std::max(_epsilon,
          4.0 * static_cast<double>(std::numeric_limits<T>::epsilon()) * size);

      const Vector3d start(
          this->pts[0].X(), this->pts[0].Y(), this->pts[0].Z());
      const Vector3d line =
        Vector3d(this->pts[1].X(), this->pts[1].Y(), this->pts[1].Z()) - start;
      const Vector3d pt = Vector3d(_pt.X(), _pt.Y(), _pt.Z()) - start;

      const double lengthSquared = line.Dot(line);
      double t = 0.0;
      if (lengthSquared > 0.0)
        t = clamp(pt.Dot(line) / lengthSquared, 0.0, 1.0);

      return pt.Distance(line * t) <= tolerance;
    }

    /// \brief Vector for storing the start and end points of the line
    private: math::Vector3<T> pts[2];
  };

  typedef Line3<int> Line3i;
  typedef Line3<double> Line3d;
  typedef Line3<float> Line3f;
  }  // namespace GZ_MATH_VERSION_NAMESPACE_
}  // namespace gz::math
#endif  // GZ_MATH_LINE3_HH_
