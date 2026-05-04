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

#define LOG_TAG "test_utils"

#include "sal_mgr_v2_0/ut_utils.h"

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/utils/Log.h>

#include <cerrno>
#include <cstring>

// TODO(MTK): define a meaningful MOD name
CAM_ULOG_DECLARE_MODULE_ID(MOD_PHASED_OUT)

/******************************************************************************
 * save the buffer to the file
 *******************************************************************************/
bool saveBufToFile(char const* const fname,
                   uint8_t* const buf,
                   uint32_t const size) {
  int nw, cnt = 0;
  uint32_t written = 0;
  int ret = true;

  LOGD("(name, buf, size) = (%s, %d)\n", fname, size);
  // LOG_INF("opening file [%s]\n", fname);
  int fd = ::open(fname, O_RDWR | O_CREAT, S_IRWXU);
  if (fd < 0) {
    LOGE("failed to create file [%s]\n", fname);
    return false;
  }

  // LOG_INF("writing %d bytes to file [%s]\n", size, fname);
  while (written < size) {
    nw = ::write(fd, buf + written, size - written);
    if (nw < 0) {
      LOGE("failed to write to file [%s]\n", fname);
      ret = false;
      break;
    }
    written += nw;
    cnt++;
  }
  // LOG_INF("done writing %d bytes to file [%s] in %d passes\n", size, fname,
  // cnt);
  ::fsync(fd);
  ::close(fd);
  return ret;
}

BinaryReader::BinaryReader(const std::string& filename)
    : fname(filename),
      fs(std::fstream(filename, std::ios::in | std::ios::binary)) {
  LOGD("\t BinaryReader isopen %d bytes to %s", fs.is_open(), fname.c_str());
  if (!fs) {
    LOGE("r failed to open file [%s], errno %d(%s)", filename.c_str(), errno,
         strerror(errno));
  }
}

BinaryReader& BinaryReader::read(void* buf, size_t size) {
  LOGD("\t...try read %zu bytes to %s", size, fname.c_str());

  if (!fs)
    return *this;

  fs.read(reinterpret_cast<char*>(buf), size);
  LOGD("\t...read %zu bytes to %s", size, fname.c_str());
  return *this;
}
