# Copyright (C) 2026 Open Source Robotics Foundation
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#       http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import math
import unittest
from datetime import timedelta

from gz.math7 import SpeedLimiter


class TestSpeedLimiter(unittest.TestCase):

    def assert_limit(self, expected_diff, expected_vel, result):
        # The limit methods return (limiting difference, limited velocity).
        diff, vel = result
        self.assertAlmostEqual(expected_diff, diff)
        self.assertAlmostEqual(expected_vel, vel)

    def test_default(self):
        # Unlimited by default, the velocity shouldn't change.
        limiter = SpeedLimiter()

        self.assertEqual(-math.inf, limiter.min_velocity())
        self.assertEqual(math.inf, limiter.max_velocity())
        self.assertEqual(-math.inf, limiter.min_acceleration())
        self.assertEqual(math.inf, limiter.max_acceleration())
        self.assertEqual(-math.inf, limiter.min_jerk())
        self.assertEqual(math.inf, limiter.max_jerk())

        dt = timedelta(milliseconds=1)
        self.assert_limit(0.0, 5.0, limiter.limit(5.0, 4.0, 3.0, dt))
        self.assert_limit(0.0, 5.0, limiter.limit_velocity(5.0))
        self.assert_limit(0.0, 5.0, limiter.limit_acceleration(5.0, 4.0, dt))
        self.assert_limit(0.0, 5.0, limiter.limit_jerk(5.0, 4.0, 3.0, dt))

    def test_limit_velocity(self):
        limiter = SpeedLimiter()
        limiter.set_min_velocity(-1.0)
        limiter.set_max_velocity(4.0)

        self.assertEqual(-1.0, limiter.min_velocity())
        self.assertEqual(4.0, limiter.max_velocity())

        # Within bounds
        self.assert_limit(0.0, 1.0, limiter.limit_velocity(1.0))
        # Above upper bound
        self.assert_limit(-1.0, 4.0, limiter.limit_velocity(5.0))
        # Under lower bound
        self.assert_limit(1.0, -1.0, limiter.limit_velocity(-2.0))

    def test_limit_acceleration(self):
        limiter = SpeedLimiter()
        limiter.set_min_acceleration(-2.0)
        limiter.set_max_acceleration(4.0)

        self.assertEqual(-2.0, limiter.min_acceleration())
        self.assertEqual(4.0, limiter.max_acceleration())

        dt = timedelta(seconds=1)
        # Within bounds
        self.assert_limit(0.0, 2.0, limiter.limit_acceleration(2.0, 1.0, dt))
        # Above upper bound
        self.assert_limit(-5.0, 5.0, limiter.limit_acceleration(10.0, 1.0, dt))
        # Under lower bound
        self.assert_limit(4.0, -4.0,
                          limiter.limit_acceleration(-8.0, -2.0, dt))

    def test_limit_jerk(self):
        limiter = SpeedLimiter()
        limiter.set_min_jerk(-1.0)
        limiter.set_max_jerk(1.0)

        self.assertEqual(-1.0, limiter.min_jerk())
        self.assertEqual(1.0, limiter.max_jerk())

        dt = timedelta(seconds=1)
        # Within bounds
        self.assert_limit(0.0, 2.0, limiter.limit_jerk(2.0, 1.0, 0.5, dt))
        # Above upper bound
        self.assert_limit(-2.0, 4.0, limiter.limit_jerk(6.0, 2.0, 1.0, dt))
        # Under lower bound
        self.assert_limit(2.0, -4.0, limiter.limit_jerk(-6.0, -2.0, -1.0, dt))

    def test_limit_all(self):
        limiter = SpeedLimiter()
        limiter.set_min_velocity(-4.0)
        limiter.set_max_velocity(4.0)
        limiter.set_min_acceleration(-2.0)
        limiter.set_max_acceleration(2.0)
        limiter.set_min_jerk(-1.0)
        limiter.set_max_jerk(1.0)

        dt = timedelta(seconds=1)
        # Within bounds
        self.assert_limit(0.0, 2.0, limiter.limit(2.0, 1.0, 0.5, dt))
        # Above upper velocity bound
        self.assert_limit(-1.0, 4.0, limiter.limit(5.0, 2.0, 1.0, dt))
        # Above upper acceleration bound (desired accel: 3.0)
        self.assert_limit(-1.0, 3.0, limiter.limit(4.0, 1.0, 0.0, dt))
        # Above upper jerk bound (desired jerk: 1.5, accel: 1.8)
        self.assert_limit(-0.5, 1.6, limiter.limit(2.1, 0.3, 0.0, dt))
        # No change in zero time
        self.assert_limit(0.0, 2.1, limiter.limit(2.1, 0.3, 0.0, timedelta(0)))

    def test_keyword_arguments(self):
        limiter = SpeedLimiter()
        limiter.set_max_velocity(1.0)
        self.assert_limit(-1.0, 1.0, limiter.limit_velocity(_vel=2.0))


if __name__ == '__main__':
    unittest.main()
