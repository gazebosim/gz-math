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

#include <pybind11/chrono.h>

#include <chrono>
#include <string>
#include <tuple>

#include "SpeedLimiter.hh"
#include <gz/math/SpeedLimiter.hh>

namespace gz
{
namespace math
{
namespace python
{
void defineMathSpeedLimiter(py::module &m, const std::string &typestr)
{
  using Class = gz::math::SpeedLimiter;
  using Duration = std::chrono::steady_clock::duration;
  std::string pyclass_name = typestr;
  py::class_<Class>(m,
                    pyclass_name.c_str(),
                    py::buffer_protocol(),
                    py::dynamic_attr())
  .def(py::init<>())
  .def("set_min_velocity", &Class::SetMinVelocity,
       "Set minimum velocity limit in m/s, usually <= 0.")
  .def("min_velocity", &Class::MinVelocity,
       "Get minimum velocity limit, defaults to negative infinity.")
  .def("set_max_velocity", &Class::SetMaxVelocity,
       "Set maximum velocity limit in m/s, usually >= 0.")
  .def("max_velocity", &Class::MaxVelocity,
       "Get maximum velocity limit, defaults to positive infinity.")
  .def("set_min_acceleration", &Class::SetMinAcceleration,
       "Set minimum acceleration limit in m/s^2, usually <= 0.")
  .def("min_acceleration", &Class::MinAcceleration,
       "Get minimum acceleration limit, defaults to negative infinity.")
  .def("set_max_acceleration", &Class::SetMaxAcceleration,
       "Set maximum acceleration limit in m/s^2, usually >= 0.")
  .def("max_acceleration", &Class::MaxAcceleration,
       "Get maximum acceleration limit, defaults to positive infinity.")
  .def("set_min_jerk", &Class::SetMinJerk,
       "Set minimum jerk limit in m/s^3, usually <= 0.")
  .def("min_jerk", &Class::MinJerk,
       "Get minimum jerk limit, defaults to negative infinity.")
  .def("set_max_jerk", &Class::SetMaxJerk,
       "Set maximum jerk limit in m/s^3, usually >= 0.")
  .def("max_jerk", &Class::MaxJerk,
       "Get maximum jerk limit, defaults to positive infinity.")
  // The C++ Limit* functions change the velocity passed by reference.
  // Python floats can't be changed in place, so these wrappers return a
  // tuple of (limiting difference, limited velocity) instead.
  .def("limit",
       [](const Class &self, double _vel, double _prevVel,
          double _prevPrevVel, const Duration &_dt)
       {
         double diff = self.Limit(_vel, _prevVel, _prevPrevVel, _dt);
         return std::make_tuple(diff, _vel);
       },
       py::arg("_vel"), py::arg("_prevVel"), py::arg("_prevPrevVel"),
       py::arg("_dt"),
       "Limit velocity, acceleration and jerk. Returns a tuple of "
       "(limiting difference, limited velocity).")
  .def("limit_velocity",
       [](const Class &self, double _vel)
       {
         double diff = self.LimitVelocity(_vel);
         return std::make_tuple(diff, _vel);
       },
       py::arg("_vel"),
       "Limit the velocity. Returns a tuple of "
       "(limiting difference, limited velocity).")
  .def("limit_acceleration",
       [](const Class &self, double _vel, double _prevVel,
          const Duration &_dt)
       {
         double diff = self.LimitAcceleration(_vel, _prevVel, _dt);
         return std::make_tuple(diff, _vel);
       },
       py::arg("_vel"), py::arg("_prevVel"), py::arg("_dt"),
       "Limit the acceleration using a first-order backward difference "
       "method. Returns a tuple of (limiting difference, limited velocity).")
  .def("limit_jerk",
       [](const Class &self, double _vel, double _prevVel,
          double _prevPrevVel, const Duration &_dt)
       {
         double diff = self.LimitJerk(_vel, _prevVel, _prevPrevVel, _dt);
         return std::make_tuple(diff, _vel);
       },
       py::arg("_vel"), py::arg("_prevVel"), py::arg("_prevPrevVel"),
       py::arg("_dt"),
       "Limit the jerk using a second-order backward difference method. "
       "Returns a tuple of (limiting difference, limited velocity).");
}
}  // namespace python
}  // namespace math
}  // namespace gz
