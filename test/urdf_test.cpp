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


#include <gtest/gtest.h>

#include <stdexcept>
#include <string>

#include "hokou/gait/urdf.hpp"

using hokou::read_text_file;
using hokou::resolve_urdf_path;
using hokou::remove_geometry;

TEST(Urdf, RemovesVisualAndCollisionButKeepsTheMass)
{
  const std::string urdf_text =
    R"(<link name="a"><inertial><mass value="1"/></inertial>)"
    R"(<visual name="v"><geometry><mesh filename="package://robot_model/a.stl"/></geometry></visual>)"
    R"(<collision><geometry><box size="1 1 1"/></geometry></collision></link>)";
  EXPECT_EQ(
    remove_geometry(urdf_text), R"(<link name="a"><inertial><mass value="1"/></inertial></link>)");
}

TEST(Urdf, KeepsTagsWithALongerName)
{
  const std::string urdf_text = R"(<visual_frame/><collision_margin value="1"/>)";
  EXPECT_EQ(remove_geometry(urdf_text), urdf_text);
}

TEST(Urdf, UnclosedBlockThrows)
{
  EXPECT_THROW(remove_geometry("<link><visual><geometry/></link>"), std::runtime_error);
}

TEST(Urdf, ResolvesRelativePathsFromRobotModel)
{
  EXPECT_EQ(
    resolve_urdf_path("siber_urdf/robot.urdf", "/robot_model"),
    "/robot_model/siber_urdf/robot.urdf");
  EXPECT_EQ(resolve_urdf_path("/absolute/robot.urdf", "/robot_model"), "/absolute/robot.urdf");
}

TEST(Urdf, MissingFileThrowsWithThePath)
{
  try {
    read_text_file("/nonexistent/robot.urdf");
    FAIL();
  } catch (const std::runtime_error & error) {
    EXPECT_NE(std::string(error.what()).find("/nonexistent/robot.urdf"), std::string::npos);
  }
}
