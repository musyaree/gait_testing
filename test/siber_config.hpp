// Copyright (c) 2026 Ichiro ITS
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

#ifndef HOKOU__TEST__SIBER_CONFIG_HPP_
#define HOKOU__TEST__SIBER_CONFIG_HPP_

#include <string>

#include "hokou/config/walk_config.hpp"
#include "keisan/angle/angle.hpp"

namespace
{

const std::string ROBOT_MODEL_DIRECTORY = HOKOU_ROBOT_MODEL_DIRECTORY;

hokou::WalkConfig siber_config()
{
  hokou::WalkConfig config;
  config.joints.arms["left_shoulder_roll"] = keisan::make_degree(10.0);
  config.joints.arms["right_shoulder_roll"] = keisan::make_degree(-10.0);
  config.joints.arms["left_elbow"] = keisan::make_degree(-40.0);
  config.joints.arms["right_elbow"] = keisan::make_degree(40.0);
  return config;
}

}  // namespace

#endif  // HOKOU__TEST__SIBER_CONFIG_HPP_
