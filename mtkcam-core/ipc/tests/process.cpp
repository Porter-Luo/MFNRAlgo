/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein is
 * confidential and proprietary to MediaTek Inc. and/or its licensors. Without
 * the prior written permission of MediaTek inc. and/or its licensors, any
 * reproduction, modification, use or disclosure of MediaTek Software, and
 * information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2020. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER
 * ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 * WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 * NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 * RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY,
 * INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES
 * TO LOOK ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
 * RECEIVER EXPRESSLY ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO
 * OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK
 * SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE
 * RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE
 * RELEASED HEREUNDER WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE
 * MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE
 * CHARGE PAID BY RECEIVER TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#define LOG_TAG "process_test"

#include <unistd.h>

#include <mtkcam-core/ipc/utils/Process.h>
#include <mtkcam-core/ipc/utils/Log.h>

#include <internal/ipc/tests/TestBase.h>
#include <internal/ipc/tests/main_process.h>

#include <list>
#include <string>
#include <thread>
#include <utility>
#include <vector>

CAM_ULOG_DECLARE_MODULE_ID(MOD_CAMERA_HAL_SERVER);

namespace NSCam {
namespace testing {

using std::chrono_literals::operator""ms;
using ::NSCam::ipc::utils::Process;
using ::NSCam::testing::kDummyProcessName;

/**
 * This test fixture is for testing class Process.
 */
class ProcessTest : public TestBase {
 public:
  static constexpr std::size_t kChildProcesses = 5;
};  // class ProcessTest

TEST_F(ProcessTest, CreateAndTerminateProcesses) {
  Process parentProcess = Process::current();
  EXPECT_TRUE(parentProcess.id() == getpid())
      << "A mismatch between Process::id() and getpid()";

  const std::string filename("/proc/self/exe");
  const std::vector<std::string> argv{std::string(kDummyProcessName)};

  std::vector<Process> childProcessList;
  for (std::size_t i = 0; i < ProcessTest::kChildProcesses; ++i) {
    // NOTE: create child processes and avoid close standard POSIX file
    // descriptors reference:
    // https://pubs.opengroup.org/onlinepubs/9699919799/basedefs/unistd.h.html
    Process childProcess = parentProcess.create(
        filename, argv,
        std::vector<int>({0 /* stdin */, 1 /* stdout */, 2 /* stderr */}));

    EXPECT_TRUE(childProcess.id() != -1) << "create child process failed";

    childProcessList.push_back(std::move(childProcess));
  }

  // wait for a while to let child processes launched
  std::this_thread::sleep_for(500ms);

  EXPECT_TRUE(parentProcess.terminateAllChildProcess())
      << "terminate child processes failed";

  // remove terminated child processes from the parent process's observation
  // list
  for (const auto& childProcess : childProcessList)
    parentProcess.removeFromObservation(childProcess.id());
}

}  // namespace testing
}  // namespace NSCam
