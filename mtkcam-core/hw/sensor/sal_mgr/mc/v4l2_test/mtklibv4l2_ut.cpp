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

#define LOG_TAG "mtkv4l2_ut"

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/utils/Log.h>

#include <unistd.h>

#include "gtest/gtest.h"
#include "v4l2_test/p1_test.h"
#include "v4l2_test/ut_utils.h"

// TODO(MTK): define a meaningful MOD name
CAM_ULOG_DECLARE_MODULE_ID(MOD_DRV_COMMON)

int test_main() {
  LOGD("log level D");
  LOGW("log level W");
  LOGE("log level E");

  int rst = 0;
  int isdefault = 0;

  char s[16];
  int utcase;
  if (!isdefault) {
    LOGC("##############################\n");
    LOGC("case 1: P1                 UT\n");
    LOGC("case 2: TBD                UT\n");
    LOGC("case 3: TBD                IT\n");
    LOGC("select test case\n");
    LOGC("##############################\n");
    scanf("%s", s);
    utcase = atoi((const char*)s);
    LOGC("select UT case = 0x%x \n", utcase);
  } else {
    utcase = 3;  // P1+P2
  }

  switch (utcase) {
    case 1:
      testing::GTEST_FLAG(filter) = "P1Test.*";
      break;

    default:
      break;
  }

  return rst;
}

class TestEnvironment : public testing::Environment {
 public:
  virtual void SetUp() {
    // std::cout << "Test Environment SetUP" << std::endl;
    // test_main();
  }
  virtual void TearDown() {
    // std::cout << "Test Environment TearDown" << std::endl;
  }
};

int main(int argc, char** argv) {
  testing::AddGlobalTestEnvironment(new TestEnvironment);
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
