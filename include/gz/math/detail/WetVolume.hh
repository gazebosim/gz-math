/*
 * Copyright (C) 2026 Open Source Robotics Foundation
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
/// \file WetVolume.hh
/// \brief Helpers for computing the volume and centroid of the portion
/// of a solid of revolution that lies below an arbitrary cutting plane
/// ("wet volume"), used by VolumeBelow / CenterOfVolumeBelow on
/// Cylinder, Cone, Capsule, and Ellipsoid.
///
/// Two families of helpers are provided:
///
/// **Circular-segment primitives** — closed-form area and moment
/// integrals for the region of a circle of radius R that lies on one
/// side of a chord at signed distance p from the center.  The area
/// formula is classical geometry (see Weisstein, "Circular Segment",
/// MathWorld, https://mathworld.wolfram.com/CircularSegment.html).
/// The antiderivatives (F, H, J) are obtained by integration by parts
/// and are used by the Cylinder implementation to evaluate the swept
/// volume and centroid in closed form via Cavalieri's principle.
///
/// **Gauss-Legendre 10-point quadrature** — numerical integration for
/// integrands that do not admit a closed-form antiderivative (e.g. the
/// Cone, whose cross-sectional radius varies with height).  Nodes and
/// weights are the standard GL-10 values (Abramowitz & Stegun,
/// Table 25.4; DLMF 3.5, https://dlmf.nist.gov/3.5).
#ifndef GZ_MATH_DETAIL_WET_VOLUME_HH_
#define GZ_MATH_DETAIL_WET_VOLUME_HH_

#include <algorithm>
#include <cmath>
#include <type_traits>
#include <utility>
#include <gz/math/config.hh>

namespace gz::math
{
inline namespace GZ_MATH_VERSION_NAMESPACE {
namespace detail
{
  // Factor R^2 - p^2 so it is exactly zero at p = +/-R even when
  // the compiler contracts a multiplication and subtraction into an FMA.
  template<typename T>
  T halfChordSquared(T p, T R)
  {
    return (R - p) * (R + p);
  }

  /// \brief Area of a circular segment for a circle of radius R at
  /// signed distance p from the center.  Valid for |p| <= R.
  /// A(p) = R^2 * arccos(-p/R) + p * sqrt(R^2 - p^2)
  /// \ref https://mathworld.wolfram.com/CircularSegment.html
  template<typename T>
  T circSegArea(T p, T R)
  {
    // Near p = -R the two terms nearly cancel. Evaluate float inputs
    // in double precision before rounding the segment area back to T.
    using CalcT = std::conditional_t<std::is_same_v<T, float>, double, T>;
    const auto pCalc = static_cast<CalcT>(p);
    const auto rCalc = static_cast<CalcT>(R);
    const auto R2 = rCalc * rCalc;
    const auto diff = halfChordSquared(pCalc, rCalc);
    return static_cast<T>(R2 * std::acos(-pCalc / rCalc)
        + pCalc * std::sqrt(diff));
  }

  /// \brief Antiderivative of circSegArea(p, R) w.r.t. p (|p| <= R).
  /// Used by Cylinder::VolumeBelow to integrate the swept segment area
  /// along the cylinder axis in closed form.
  /// F(p) = R^2*p*arccos(-p/R) + R^2*sqrt(R^2-p^2) - (R^2-p^2)^(3/2)/3
  /// F(-R) = 0, F(R) = pi*R^3.
  template<typename T>
  T circSegAreaAntideriv(T p, T R)
  {
    auto R2 = R * R;
    auto diff = halfChordSquared(p, R);
    auto sd = std::sqrt(diff);
    return R2 * p * std::acos(-p / R) + R2 * sd - diff * sd / 3;
  }

  /// \brief Antiderivative of p*circSegArea(p, R) w.r.t. p (|p| <= R).
  /// Used by Cylinder::CenterOfVolumeBelow for the z-moment integral.
  /// H(p) = R^2*(4p^2-R^2)/8 * arccos(-p/R) + p*(R^2+2p^2)/8 * sqrt(R^2-p^2)
  /// H(-R) = 0, H(R) = 3*pi*R^4/8.
  template<typename T>
  T circSegPAntideriv(T p, T R)
  {
    auto R2 = R * R;
    auto p2 = p * p;
    auto sd = std::sqrt(halfChordSquared(p, R));
    return R2 * (4 * p2 - R2) / 8 * std::acos(-p / R)
         + p * (R2 + 2 * p2) / 8 * sd;
  }

  /// \brief Antiderivative of (R^2 - p^2)^(3/2) w.r.t. p (|p| <= R).
  /// Used by Cylinder::CenterOfVolumeBelow for the perpendicular (x,y)
  /// moment integral, derived from the first moment of a circular
  /// segment: m_perp(p) = -(2/3)(R^2 - p^2)^(3/2).
  /// J(p) = p*(5R^2-2p^2)*sqrt(R^2-p^2)/8 + 3R^4*arcsin(p/R)/8
  template<typename T>
  T r2p2_32_Antideriv(T p, T R)
  {
    auto R2 = R * R;
    auto p2 = p * p;
    auto sd = std::sqrt(halfChordSquared(p, R));
    return p * (5 * R2 - 2 * p2) * sd / 8
         + 3 * R2 * R2 * std::asin(p / R) / 8;
  }

  /// \brief 10-point Gauss-Legendre nodes on [-1, 1].
  /// \ref Abramowitz & Stegun, Table 25.4; DLMF 3.5
  /// (https://dlmf.nist.gov/3.5)
  constexpr double gl10Nodes[10] = {
    -0.97390652851717172, -0.86506336668898451,
    -0.67940956829902441, -0.43339539412924719,
    -0.14887433898163122,  0.14887433898163122,
     0.43339539412924719,  0.67940956829902441,
     0.86506336668898451,  0.97390652851717172
  };

  /// \brief 10-point Gauss-Legendre weights on [-1, 1].
  constexpr double gl10Weights[10] = {
    0.06667134430868814, 0.14945134915058060,
    0.21908636251598204, 0.26926671930999636,
    0.29552422471475287, 0.29552422471475287,
    0.26926671930999636, 0.21908636251598204,
    0.14945134915058060, 0.06667134430868814
  };

  /// \brief Integrate a function f over [a, b] using 10-point
  /// Gauss-Legendre quadrature.  Exact for polynomials up to degree 19.
  /// Used by Cone::VolumeBelow and Cone::CenterOfVolumeBelow where the
  /// varying cross-sectional radius prevents closed-form integration.
  template<typename T, typename Func>
  T glIntegrate(Func f, T a, T b)
  {
    auto mid = (a + b) / 2;
    auto halfW = (b - a) / 2;
    T sum = 0;
    for (int i = 0; i < 10; ++i)
      sum += static_cast<T>(gl10Weights[i])
           * f(mid + halfW * static_cast<T>(gl10Nodes[i]));
    return sum * halfW;
  }

  /// \brief Axial interval [zLo, zHi] within [-halfLen, halfLen] where
  /// nz * z <= d for a horizontal plane (nz != 0).
  template<typename T>
  std::pair<T, T> horizontalZBounds(T d, T nz, T halfLen)
  {
    auto zCut = std::clamp(d / nz, -halfLen, halfLen);
    if (nz > 0)
      return {-halfLen, zCut};
    return {zCut, halfLen};
  }
}  // namespace detail
}  // namespace GZ_MATH_VERSION_NAMESPACE
}  // namespace gz::math

#endif  // GZ_MATH_DETAIL_WET_VOLUME_HH_
