/*
 * Copyright (C) 2012 Open Source Robotics Foundation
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
#include <iostream>
#include <gz/math/Vector4.hh>

int main(int argc, char **argv)
{
  // Create a Vector4 called vec4 of doubles using the typedef Vector4d.
  // The initial x y z and w values are zero.
  // The x y z and w component of vec4 can be set at anytime.
//! [constructor]
  gz::math::Vector4d vec4;
  vec4.Set(2.0, 4.0, 6.0, 8.0);
//! [constructor]

  // The Vector4 class is a template, so you can also create a Vector4 using
  // gz::math::Vector4<double>
  //! [constructor2]
  gz::math::Vector4<double> vec4a;

  vec4a.Set(1.0, 2.0, 3.0, 4.0);
  //! [constructor2]

  // It's also possible to set initial values. This time we are using
  // a Vector4 of floats
  //! [constructor3]
  gz::math::Vector4f vec4b(1.2f, 3.4f, 4.8f, 6.8f);
  //! [constructor3]

  // We can output the contents of each vector using std::cout
//! [stdout]
  std::cout << "vec4: " << vec4 << "\n"
            << "vec4a: " << vec4a << "\n"
            << "vec4b: " << vec4b << "\n";
//! [stdout]

  // You can also get access to each component in the vector using the
  // X(), Y(), Z(), W() accessors or the [] operator.
  //! [access]
  std::cout << "vec4: x=" << vec4.X() << " y=" << vec4.Y()
            << " z=" << vec4.Z() << " w=" << vec4.W() << "\n";
  std::cout << "vec4a: x=" << vec4a[0] << " y=" << vec4a[1]
            << " z=" << vec4a[2] << " w=" << vec4a[3] << "\n";
  std::cout << "vec4b: x=" << vec4b.X() << " y=" << vec4b[1]
            << " z=" << vec4b.Z() << " w=" << vec4b[3] << "\n";
  //! [access]

  // The [] operator is clamped to the range [0, 3]
  std::cout << vec4[5] << std::endl;

  // The Vector4 class overloads many common operators
//! [operators]
  std::cout << vec4 * vec4a << "\n"
            << vec4 + vec4a << "\n"
            << vec4 - vec4a << "\n"
            << vec4 / vec4a << "\n";
//! [operators]

  // There are also many useful function such as finding the distance
  // between two vectors
//! [distance]
  std::cout << vec4.Distance(vec4a) << std::endl;
//! [distance]

  // There are more functions in Vector4. Take a look at the API:
  // https://gazebosim.org/libs/math
}
//! [complete]