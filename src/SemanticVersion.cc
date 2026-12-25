/*
 * Copyright (C) 2016 Open Source Robotics Foundation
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

#include <charconv>
#include <sstream>

#include "gz/math/SemanticVersion.hh"

using namespace gz;
using namespace math;

<<<<<<< HEAD
namespace ignition
=======
namespace {

/// \brief Check that a prerelease or build string is made of dot separated
/// identifiers that are not empty. SemVer says "Identifiers MUST NOT be
/// empty", so "", "alpha.", ".alpha" and "alpha..1" are not valid.
bool HasNonEmptyIdentifiers(const std::string &_str)
{
  if (_str.empty() || _str.front() == '.' || _str.back() == '.')
    return false;
  return _str.find("..") == std::string::npos;
}

}  // namespace

namespace gz
>>>>>>> d9c1263 (Reject empty prerelease and build identifiers in SemanticVersion::Parse (#929))
{
  namespace math
  {
    inline namespace IGNITION_MATH_VERSION_NAMESPACE
    {
    class SemanticVersionPrivate
    {
      /// \brief Major revision (incompatible api changes)
      public: unsigned int maj = 0;

      /// \brief Minor revision (backwards compatible new functionality)
      public: unsigned int min = 0;

      /// \brief Patch (bug fixes)
      public: unsigned int patch = 0;

      /// \brief Optional pre-release info. A prerelease string may be
      /// denoted by appending a hyphen and a series of dot separated
      /// identifiers immediately following the patch version
      public: std::string prerelease = "";

      /// \brief Optional build meta-data. Build metadata may be denoted by
      /// appending a plus sign and a series of dot separated identifiers
      /// immediately following the patch or pre-release version
      public: std::string build = "";
    };
    }
  }
}

/////////////////////////////////////////////////
SemanticVersion::SemanticVersion()
: dataPtr(new SemanticVersionPrivate())
{
}

/////////////////////////////////////////////////
SemanticVersion::SemanticVersion(const std::string &_versionStr)
: dataPtr(new SemanticVersionPrivate())
{
  this->Parse(_versionStr);
}

/////////////////////////////////////////////////
SemanticVersion::SemanticVersion(const unsigned int _major,
  const unsigned int _minor,
  const unsigned int _patch,
  const std::string &_prerelease,
  const std::string &_build)
: dataPtr(new SemanticVersionPrivate())
{
  this->dataPtr->maj = _major;
  this->dataPtr->min = _minor;
  this->dataPtr->patch = _patch;
  this->dataPtr->prerelease = _prerelease;
  this->dataPtr->build = _build;
}

/////////////////////////////////////////////////
SemanticVersion::SemanticVersion(const SemanticVersion  &_copy)
: dataPtr(new SemanticVersionPrivate())
{
  *this->dataPtr = *_copy.dataPtr;
}

/////////////////////////////////////////////////
SemanticVersion& SemanticVersion::operator=(const SemanticVersion &_other)
{
  *this->dataPtr = *_other.dataPtr;
  return *this;
}

/////////////////////////////////////////////////
SemanticVersion::~SemanticVersion()
{
}

/////////////////////////////////////////////////
std::string SemanticVersion::Version() const
{
  std::string result = std::to_string(this->dataPtr->maj) + "." +
    std::to_string(this->dataPtr->min) + "." +
    std::to_string(this->dataPtr->patch);

  if (!this->dataPtr->prerelease.empty())
    result += "-" + this->dataPtr->prerelease;

  if (!this->dataPtr->build.empty())
    result += "+" + this->dataPtr->build;

  return result;
}

/////////////////////////////////////////////////
bool SemanticVersion::operator<(const SemanticVersion &_other) const
{
  if (this == &_other)
    return false;

  if (this->dataPtr->maj < _other.dataPtr->maj)
  {
    return true;
  }
  if (this->dataPtr->maj > _other.dataPtr->maj)
  {
    return false;
  }
  if (this->dataPtr->min < _other.dataPtr->min)
  {
    return true;
  }
  if (this->dataPtr->min > _other.dataPtr->min)
  {
    return false;
  }
  if (this->dataPtr->patch < _other.dataPtr->patch)
  {
    return true;
  }
  if (this->dataPtr->patch > _other.dataPtr->patch)
  {
    return false;
  }

  // If this version has prelrease and the _other doesn't, then this
  // version is lower. We don't compare the prerelease strings because
  // they can contain any alphanumeric values.
  if (!this->dataPtr->prerelease.empty() && _other.dataPtr->prerelease.empty())
    return true;

  // _other is equal
  return false;
}

/////////////////////////////////////////////////
bool SemanticVersion::operator<=(const SemanticVersion &_other) const
{
  return (_other > *this) || (_other == *this);
}

/////////////////////////////////////////////////
bool SemanticVersion::operator>(const SemanticVersion &_other) const
{
  return (_other < *this);
}

/////////////////////////////////////////////////
bool SemanticVersion::operator>=(const SemanticVersion &_other) const
{
  return (_other < *this) || (_other == *this);
}

/////////////////////////////////////////////////
bool SemanticVersion::operator==(const SemanticVersion &_other) const
{
  if (this == &_other)
    return true;

  return (_other.dataPtr->maj == this->dataPtr->maj)
    && (_other.dataPtr->min == this->dataPtr->min)
    && (_other.dataPtr->patch == this->dataPtr->patch);
}

/////////////////////////////////////////////////
bool SemanticVersion::operator!=(const SemanticVersion &_other) const
{
  return !(*this == _other);
}

/////////////////////////////////////////////////
unsigned int SemanticVersion::Major() const
{
  return this->dataPtr->maj;
}

/////////////////////////////////////////////////
unsigned int SemanticVersion::Minor() const
{
  return this->dataPtr->min;
}

/////////////////////////////////////////////////
unsigned int SemanticVersion::Patch() const
{
  return this->dataPtr->patch;
}

/////////////////////////////////////////////////
std::string SemanticVersion::Prerelease() const
{
  return this->dataPtr->prerelease;
}

/////////////////////////////////////////////////
std::string SemanticVersion::Build() const
{
  return this->dataPtr->build;
}

/////////////////////////////////////////////////
bool SemanticVersion::Parse(const std::string &_versionStr)
{
  // Ignore surrounding whitespace, e.g. a trailing newline
  const std::string whitespace = " \t\n\r";
  const size_t first = _versionStr.find_first_not_of(whitespace);
  if (first == std::string::npos)
    return false;
  const size_t last = _versionStr.find_last_not_of(whitespace);
  std::string numeric = _versionStr.substr(first, last - first + 1);

  // Build metadata starts at the first "+". It can contain hyphens, as in
  // "1.0.0+21AF26D3----117B344092BD" from the SemVer spec.
  std::string build;
  const size_t buildStart = numeric.find('+');
  if (buildStart != std::string::npos)
  {
    build = numeric.substr(buildStart + 1);
    numeric.resize(buildStart);
    if (!HasNonEmptyIdentifiers(build))
      return false;
  }

  // A prerelease starts at the first "-" before the build metadata.
  std::string prerelease;
  const size_t prereleaseStart = numeric.find('-');
  if (prereleaseStart != std::string::npos)
  {
    prerelease = numeric.substr(prereleaseStart + 1);
    numeric.resize(prereleaseStart);
    if (!HasNonEmptyIdentifiers(prerelease))
      return false;
  }

  // Up to three dot separated numbers: major[.minor[.patch]]. Parse into
  // local variables so that a failed parse leaves this version unchanged.
  if (numeric.empty() || numeric.back() == '.')
    return false;

  unsigned int numbers[3] = {0, 0, 0};
  std::istringstream is(numeric);
  std::string token;
  int count = 0;
  while (std::getline(is, token, '.'))
  {
    if (count == 3)
      return false;

    // std::from_chars doesn't throw, and it rejects empty tokens, signs,
    // whitespace and values that don't fit in an unsigned int.
    const char *end = token.data() + token.size();
    auto [ptr, ec] = std::from_chars(token.data(), end, numbers[count]);
    if (ec != std::errc() || ptr != end)
      return false;
    ++count;
  }

  this->dataPtr->maj = numbers[0];
  this->dataPtr->min = numbers[1];
  this->dataPtr->patch = numbers[2];
  this->dataPtr->prerelease = prerelease;
  this->dataPtr->build = build;
  return true;
}
