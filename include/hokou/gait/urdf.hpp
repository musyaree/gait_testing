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


#ifndef HOKOU__GAIT__URDF_HPP_
#define HOKOU__GAIT__URDF_HPP_

#include <string>

namespace hokou
{

// throws when the file cannot be read
std::string read_text_file(const std::string & path);

// the walk only needs the masses, the meshes take seconds and hundreds of megabytes to load
std::string remove_geometry(const std::string & urdf_text);

// absolute paths are kept, relative ones start at the robot_model folder
std::string resolve_urdf_path(
  const std::string & urdf_path, const std::string & robot_model_directory);

}  // namespace hokou

#endif  // HOKOU__GAIT__URDF_HPP_
