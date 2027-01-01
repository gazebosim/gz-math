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
//! [complete]
#include <chrono>
#include <iostream>

#include <gz/math/PID.hh>

int main()
{
  // Create a PID controller with gains (P, I, D), integral clamping
  // [iMax, iMin], command clamping [cmdMax, cmdMin], and feed-forward offset.
//! [constructor]
  gz::math::PID pid(2.0, 0.5, 0.1, 5.0, -5.0, 10.0, -10.0, 0.0);
//! [constructor]

  // Drive a simple 1D state toward a target using Gazebo's error convention:
  // error = state - target (so a negative command reduces positive error).
//! [update]
  const double target = 1.0;
  double state = 0.0;
  const std::chrono::duration<double> dt(0.1);

  for (int step = 0; step < 5; ++step)
  {
    const double error = state - target;
    const double cmd = pid.Update(error, dt);
    state += cmd * dt.count();
    std::cout << "step=" << step
              << " state=" << state
              << " error=" << error
              << " cmd=" << cmd << std::endl;
  }
//! [update]

  // Inspect the individual proportional, integral, and derivative error terms.
//! [errors]
  double pErr = 0.0;
  double iErr = 0.0;
  double dErr = 0.0;
  pid.Errors(pErr, iErr, dErr);
  std::cout << "Errors -> P: " << pErr
            << " I: " << iErr
            << " D: " << dErr << std::endl;
//! [errors]

  // Reset clears the accumulated errors and current command.
//! [reset]
  pid.Reset();
  std::cout << "After Reset(), cmd=" << pid.Cmd() << std::endl;
//! [reset]

  // You can also supply a custom smoothed error-rate estimate to Update().
//! [error_rate]
  const double customCmd = pid.Update(-0.5, -0.2, dt);
  std::cout << "Update with custom error rate, cmd=" << customCmd << std::endl;
//! [error_rate]

  return 0;
}
//! [complete]
