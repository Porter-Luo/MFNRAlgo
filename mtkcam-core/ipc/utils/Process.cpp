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

#define LOG_TAG "Process"
#include <dirent.h>
#include <errno.h>
#include <unistd.h>

#include <mtkcam-core/ipc/utils/Log.h>

#include <mtkcam-core/ipc/utils/Process.h>

#include <algorithm>
#include <list>
#include <string>
#include <vector>

namespace NSCam {
namespace ipc {
namespace utils {

CAM_ULOG_DECLARE_MODULE_ID(MOD_IPC_BASIC);

Process::Process() : mPid(getpid()) {}

Process::Process(pid_t pid) : mPid(pid) {}

Process Process::current() {
  return Process();
}

Process Process::create(const std::string& filename,
                        const std::vector<std::string>& argv,
                        const std::vector<int>& /*fds*/) {
  // create a child process
  pid_t childPid = fork();
  if (childPid == -1) {
    CAM_ULOGME("create a child process failed(%s)", strerror(errno));
    return Process(-1);
  }

  if (!childPid) {
    // child process
    // FIXME: ::close() blocked and cannot close file descriptor 3
    // closeOpenFileDescriptors(fds);

    std::vector<char*> argv_cstr;
    argv_cstr.reserve(argv.size() + 2);
    argv_cstr.push_back(const_cast<char*>(filename.c_str()));
    for (const auto& arg : argv)
      argv_cstr.push_back(const_cast<char*>(arg.c_str()));
    argv_cstr.push_back(nullptr);

    SB_LOGD("execvp filename(%s) +", filename.c_str());
    for (auto&& arg : argv) {
      SB_LOGD("execvp argv(%s) +", arg.c_str());
    }

    int ret = execvp(filename.c_str(), argv_cstr.data());

    SB_LOGD("execvp filename(%s) -", filename.c_str());

    if (ret == -1) {
      CAM_ULOGME("execute a file (%s) failed(%s)", filename.c_str(),
                 strerror(errno));
      return Process(-1);
    }

    CAM_ULOGM_ASSERT(false, "should never reach here for a child process");
  }

  // parent process
  SB_LOGD("child process PID(%d) created", childPid);

  mChildProcessList.emplace_back(childPid);

  std::list<Process>::const_iterator result = std::find_if(
      mChildProcessList.begin(), mChildProcessList.end(),
      [childPid](const Process& process) { return process.id() == childPid; });

  CAM_ULOGM_ASSERT(result != mChildProcessList.end(),
                   "cannot find the child process");

  return *result;
}

bool Process::terminate() {
  SB_LOGD("Pid(%d)", mPid);

  if (mPid < 0) {
    CAM_ULOGME("invalid process ID (%d)", mPid);
    return false;
  }

  if (::kill(mPid, SIGTERM) < 0) {
    CAM_ULOGME("failed to kill the process (%s)", strerror(errno));
    return false;
  }

  return true;
}

bool Process::terminateAllChildProcess() {
  bool retval = true;

  // terminate all child processes
  for (auto it = mChildProcessList.begin(); it != mChildProcessList.end();) {
    if (!it->terminate()) {
      retval = false;
      ++it;
    }

    // remove terminated child process from the observation list
    it = mChildProcessList.erase(it);
  }

  return retval;
}

void Process::removeFromObservation(pid_t pid) {
  mChildProcessList.remove_if([pid](const Process& a) {
    if (a.id() == pid) {
      SB_LOGD("child process PID(%d) removed", pid);
      return true;
    }
    return false;
  });
}

void Process::closeOpenFileDescriptors(const std::vector<int>& excludedFds) {
  DIR* dir = opendir("/proc/self/fd");
  if (dir == nullptr) {
    CAM_ULOGME("open dir /proc/self/fd failed");
    return;
  }

  SB_LOGD("(1)");

  // the file descriptor associated with the directory stream,
  // which will be closed by closedir().
  int dir_fd = dirfd(dir);

  std::vector<int> sortedFds(excludedFds);
  std::sort(sortedFds.begin(), sortedFds.end());

  SB_LOGD("dirfd(%d) (2)", dir_fd);

  // close unused open file descriptors
  dirent* ent = nullptr;
  while ((ent = readdir(dir)) != nullptr) {
    SB_LOGD("d_name(%s) (3)", ent->d_name);

    char* str_end = nullptr;
    auto fd = std::strtoul(ent->d_name, &str_end, 10);
    if (fd == 0)
      CAM_ULOGMW("strtoul: no valid conversion");

    // no conversion is performed
    if (str_end == ent->d_name) {
      CAM_ULOGMW("no conversion occurs (3-1)");
      continue;
    }

    SB_LOGD("fd(%lu) (4)", fd);

    // return zeor value of strtoul is 'no valid conversion'
    if (fd > 0 && dir_fd != fd &&
        !std::binary_search(sortedFds.begin(), sortedFds.end(), fd)) {
      SB_LOGD("close fd(%lu) +", fd);
      if (::close(fd) == -1) {
        CAM_ULOGME("close fd(%lu) failed(%s)", fd, strerror(errno));
      }
      SB_LOGD("close fd(%lu) -", fd);
    }

    SB_LOGD("(5)");
  }

  SB_LOGD("(6)");

  closedir(dir);
}

}  // namespace utils
}  // namespace ipc
}  // namespace NSCam
