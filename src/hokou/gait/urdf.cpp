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


#include "hokou/gait/urdf.hpp"

#include <cctype>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>

namespace hokou
{

namespace
{

std::string remove_blocks(const std::string & text, const std::string & tag)
{
  const std::string open = "<" + tag;
  const std::string close = "</" + tag + ">";

  std::string result;
  std::size_t copied = 0;
  std::size_t start = text.find(open);
  while (start != std::string::npos) {
    const std::size_t after = start + open.size();
    const char next = after < text.size() ? text[after] : '\0';
    // a longer name such as <visual_frame> is another tag
    if (next != '>' && !std::isspace(static_cast<unsigned char>(next))) {
      start = text.find(open, after);
      continue;
    }

    const std::size_t end = text.find(close, start);
    if (end == std::string::npos) {
      throw std::runtime_error("urdf has an unclosed <" + tag + ">");
    }
    result.append(text, copied, start - copied);
    copied = end + close.size();
    start = text.find(open, copied);
  }
  result.append(text, copied, std::string::npos);
  return result;
}

}  // namespace

std::string read_text_file(const std::string & path)
{
  std::ifstream file(path);
  if (!file.is_open()) {
    throw std::runtime_error("cannot open " + path);
  }

  std::stringstream buffer;
  buffer << file.rdbuf();
  return buffer.str();
}

std::string remove_geometry(const std::string & urdf_text)
{
  return remove_blocks(remove_blocks(urdf_text, "visual"), "collision");
}

std::string resolve_urdf_path(
  const std::string & urdf_path, const std::string & robot_model_directory)
{
  if (!urdf_path.empty() && urdf_path.front() == '/') {
    return urdf_path;
  }

  return robot_model_directory + "/" + urdf_path;
}

}  // namespace hokou
