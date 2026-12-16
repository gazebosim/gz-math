# Copyright (C) 2021 Open Source Robotics Foundation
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

import unittest
from ignition.math import Rand


class TestRand(unittest.TestCase):

    def test_rand(self):
        d = Rand.dbl_uniform(1, 2)
        self.assertGreaterEqual(d, 1)
        self.assertLessEqual(d, 2)

        i = Rand.int_uniform(1, 2)
        self.assertGreaterEqual(i, 1)
        self.assertLessEqual(i, 2)

    def test_set_seed(self):
        N = 10
        first = []
        second = []

        for i in range(N):
            Rand.seed(i)
            first.append(Rand.int_uniform(-10, 10))
            second.append(Rand.int_uniform(-10, 10))

        for i in range(N):
            Rand.seed(i)
            self.assertEqual(Rand.seed(), i)
            self.assertEqual(first[i], Rand.int_uniform(-10, 10))
            self.assertEqual(second[i], Rand.int_uniform(-10, 10))

<<<<<<< HEAD
=======
    def test_static_methods_on_instance(self):
        inst = Rand()
        inst.seed(42)
        self.assertEqual(inst.seed(), 42)
        d = inst.dbl_uniform(1.0, 2.0)
        self.assertGreaterEqual(d, 1.0)
        self.assertLessEqual(d, 2.0)
        self.assertIsInstance(inst.dbl_normal(0.0, 1.0), float)
        i = inst.int_uniform(1, 5)
        self.assertGreaterEqual(i, 1)
        self.assertLessEqual(i, 5)
        self.assertIsInstance(inst.int_normal(0, 1), int)

    def test_default_arguments(self):
        Rand.seed(123)
        d = Rand.dbl_uniform()
        Rand.seed(123)
        self.assertEqual(d, Rand.dbl_uniform(0.0, 1.0))
        self.assertGreaterEqual(d, 0.0)
        self.assertLessEqual(d, 1.0)

        Rand.seed(123)
        d_min = Rand.dbl_uniform(0.5)
        Rand.seed(123)
        self.assertEqual(d_min, Rand.dbl_uniform(0.5, 1.0))
        self.assertGreaterEqual(d_min, 0.5)
        self.assertLessEqual(d_min, 1.0)

        d_kw = Rand.dbl_uniform(_min=2.0, _max=3.0)
        self.assertGreaterEqual(d_kw, 2.0)
        self.assertLessEqual(d_kw, 3.0)

        Rand.seed(123)
        n = Rand.dbl_normal()
        Rand.seed(123)
        self.assertEqual(n, Rand.dbl_normal(0.0, 1.0))
        self.assertIsInstance(n, float)

        Rand.seed(123)
        n_mean = Rand.dbl_normal(5.0)
        Rand.seed(123)
        self.assertEqual(n_mean, Rand.dbl_normal(5.0, 1.0))
        self.assertIsInstance(n_mean, float)

        self.assertIsInstance(Rand.dbl_normal(_mean=1.0, _sigma=0.5), float)

        with self.assertRaises(TypeError):
            Rand.int_uniform()
        with self.assertRaises(TypeError):
            Rand.int_normal()

>>>>>>> 5c8d6ab (Add missing Python default arguments for Rand, Vector3, and Vector4 (#911))

if __name__ == '__main__':
    unittest.main()
