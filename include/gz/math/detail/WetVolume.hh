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
#include <array>
#include <cmath>
#include <limits>
#include <type_traits>
#include <utility>
#include <gz/math/Helpers.hh>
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

  /// \brief Volume and first moments of the hemisphere z >= 0 below
  /// a plane. The divergence theorem reduces the volume to the boundary
  /// areas and the first moments to integrals over the two flat faces.
  /// \param[in] r Hemisphere radius.
  /// \param[in] d Plane offset: below means n . point <= d.
  /// \param[in] nxy Magnitude of the unit plane normal's radial component.
  /// \param[in] nz Axial component of the unit plane normal.
  /// \return {volume, axial moment, radial moment}.
  template<typename T>
  std::array<T, 3> hemisphereWetMoments(T r, T d, T nxy, T nz)
  {
    const T pi = static_cast<T>(GZ_PI);
    const T r2 = r * r;
    const T fullVolume = 2 * pi * r2 * r / 3;
    const T fullAxialMoment = pi * r2 * r2 / 4;
    // Roundoff in the normalized radial component can put it above 1.
    const T equator = std::min(r, r * nxy);
    if (d <= (nz > 0 ? -equator : -r))
      return {0, 0, 0};
    if (d >= (nz < 0 ? equator : r))
      return {fullVolume, fullAxialMoment, 0};

    const T rho2 = halfChordSquared(d, r);
    if (d <= -equator || d >= equator)
    {
      // A cut outside the equator leaves a spherical cap entirely on
      // one side of the plane. Use its moments directly near tangency.
      const T h = r - std::abs(d);
      const T capVolume = pi * h * h * (r - h / 3);
      const T capMoment = pi * rho2 * rho2 / 4;
      if (d <= -equator)
        return {capVolume, -nz * capMoment, -nxy * capMoment};
      return {fullVolume - capVolume, fullAxialMoment - nz * capMoment,
          -nxy * capMoment};
    }

    // The plane and equator each contribute a circular segment.
    const T rho = std::sqrt(rho2);
    const T q = std::clamp(d * nz / nxy, -rho, rho);
    const T p = std::clamp(d / nxy, -r, r);

    // Spherical boundary area divided by r^2, from Gauss-Bonnet.
    const T cosine = std::clamp(-nz * r / rho, T(-1), T(1));
    const T area = 2 * (pi + std::acos(-q / rho) * d / r -
        std::acos(cosine));
    const T volume = (r2 * r * area + d * circSegArea(q, rho)) / 3;
    if (volume <= 0)
      return {0, 0, 0};

    // Integral of R^2 - s^2 over the disk segment s <= u.
    const auto face = [pi](T u, T R)
    {
      return 4 * r2p2_32_Antideriv(u, R) / 3 + pi * R * R * R * R / 4;
    };
    const T cut = face(q, rho);
    return {volume, (face(p, r) - nz * cut) / 2, -nxy * cut / 2};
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

  /// \brief Whether a cutting plane is near enough to parallel to a
  /// cylinder's axis that the closed-form slice integrals cancel
  /// catastrophically. The chord offset p(z) = (d - nz*z) / nxy then
  /// varies by only dp = |nz| * length / nxy over the whole cylinder,
  /// so the antiderivatives are differenced over an interval of width
  /// dp and the axial moment divides that difference by nz again,
  /// leaving a relative error near eps * (r / dp)^2 in the centre of
  /// volume. Below dp ~ eps^(1/4) * r that error exceeds about
  /// sqrt(eps), so integrate over z by quadrature instead (see
  /// cylinderWetMoments), whose integrand barely varies there.
  template<typename T>
  bool cylinderNearParallel(T r, T length, T nxy, T nz)
  {
    auto dp = std::abs(nz) * length / nxy;
    return dp <= 4 * r * std::sqrt(std::sqrt(
        std::numeric_limits<T>::epsilon()));
  }

  /// \brief Volume and first moments of the part of a Z-aligned
  /// cylinder below a plane, by Gauss-Legendre quadrature over z.
  /// Used when the plane is near-parallel to the axis, where the
  /// closed-form antiderivatives cancel (see cylinderNearParallel);
  /// it also covers the exactly parallel case nz == 0.
  /// \param[in] r Cylinder radius.
  /// \param[in] halfLen Half the cylinder length.
  /// \param[in] d Plane offset: below means n . point <= d.
  /// \param[in] nxy Magnitude of the plane normal's radial component.
  /// \param[in] nz Axial component of the plane normal.
  /// \return {volume, axial moment integral of z * A(z),
  /// perpendicular moment integral of m_perp(p(z))}, where A(z) is
  /// the submerged slice area and m_perp is the slice's first moment
  /// along the radial normal direction.
  template<typename T>
  std::array<T, 3> cylinderWetMoments(T r, T halfLen,
                                      T d, T nxy, T nz)
  {
    // Split where p(z) crosses +-r, so the slice area is smooth on
    // each segment (p is clamped to [-r, r] outside).
    std::array<T, 4> bounds{-halfLen, halfLen, halfLen, halfLen};
    std::size_t count = 2;
    if (std::abs(nz) > 0)
    {
      for (auto pEdge : {r, -r})
      {
        auto zEdge = (d - nxy * pEdge) / nz;
        if (zEdge > -halfLen && zEdge < halfLen)
          bounds[count++] = zEdge;
      }
    }
    // Sort the whole array: the unused slots are halfLen, so the
    // first count entries are the segment bounds either way, and
    // this avoids a GCC false positive (as in Cone).
    std::sort(bounds.begin(), bounds.end());

    auto segArea = [&](T z)
    {
      auto p = std::clamp((d - nz * z) / nxy, -r, r);
      return circSegArea(p, r);
    };
    auto zTimesArea = [&](T z) { return z * segArea(z); };
    auto perpMoment = [&](T z)
    {
      auto p = std::clamp((d - nz * z) / nxy, -r, r);
      auto diff = halfChordSquared(p, r);
      return -(static_cast<T>(2) / 3) * diff * std::sqrt(diff);
    };

    std::array<T, 3> moments{0, 0, 0};
    for (std::size_t seg = 0; seg + 1 < count; ++seg)
    {
      moments[0] += glIntegrate(segArea, bounds[seg], bounds[seg + 1]);
      moments[1] += glIntegrate(zTimesArea, bounds[seg], bounds[seg + 1]);
      moments[2] += glIntegrate(perpMoment, bounds[seg], bounds[seg + 1]);
    }
    return moments;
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
