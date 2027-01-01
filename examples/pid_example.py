# Copyright (C) 2026 Open Source Robotics Foundation
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# This example will only work if the Python interface library was compiled and
# installed.
#
# Modify the PYTHONPATH environment variable to include the gz math
# library install path. For example, if you install to /usr:
#
# $ export PYTHONPATH=/usr/lib/python:$PYTHONPATH
#

import datetime
from gz.math import PID

# Create a PID controller with gains (P, I, D), integral clamping
# [iMax, iMin], command clamping [cmdMax, cmdMin], and feed-forward offset.
pid = PID(2.0, 0.5, 0.1, 5.0, -5.0, 10.0, -10.0, 0.0)

# Drive a simple 1D state toward a target using Gazebo's error convention:
# error = state - target (so a negative command reduces positive error).
target = 1.0
state = 0.0
dt = datetime.timedelta(seconds=0.1)

for step in range(5):
    error = state - target
    cmd = pid.update(error, dt)
    state += cmd * dt.total_seconds()
    print(
        f"step={step} state={state:.4f} error={error:.4f} cmd={cmd:.4f}"
    )

# Inspect the individual proportional, integral, and derivative error terms.
p_err, i_err, d_err = pid.errors()
print(f"Errors -> P: {p_err:.4f} I: {i_err:.4f} D: {d_err:.4f}")

# Reset clears the accumulated errors and current command.
pid.reset()
print(f"After reset(), cmd={pid.cmd()}")

# You can also supply a custom smoothed error-rate estimate to update().
custom_cmd = pid.update(-0.5, -0.2, dt)
print(f"update() with custom error rate, cmd={custom_cmd:.4f}")
