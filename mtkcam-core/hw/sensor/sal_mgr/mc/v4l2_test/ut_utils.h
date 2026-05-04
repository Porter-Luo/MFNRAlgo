/*
 * Copyright (C) 2020 MediaTek Inc.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef HW_SENSOR_SAL_MGR_MC_V4L2_TEST_UT_UTILS_H_
#define HW_SENSOR_SAL_MGR_MC_V4L2_TEST_UT_UTILS_H_

#include <sys/stat.h>

#include <fstream>
#include <sstream>
#include <string>

#define SAVE_PATH "/data/vendor/"

bool saveBufToFile(char const* const fname,
                   uint8_t* const buf,
                   uint32_t const size);

int createPath(const std::string& path, mode_t mode);

class BinaryWriter {
 public:
  explicit BinaryWriter(const std::string& filename);
  ~BinaryWriter() = default;

  BinaryWriter& write(void* buf, size_t size);

 private:
  const std::string fname;
  std::fstream fs;
};

class BinaryReader {
 public:
  explicit BinaryReader(const std::string& filename);
  ~BinaryReader() = default;

  BinaryReader& read(void* buf, size_t size);

 private:
  const std::string fname;
  std::fstream fs;
};

template <typename... Args>
std::string sstr(Args&&... args) {
  std::ostringstream ss;
  (ss << ... << args);
  return ss.str();
}
#endif  // HW_SENSOR_SAL_MGR_MC_V4L2_TEST_UT_UTILS_H_
