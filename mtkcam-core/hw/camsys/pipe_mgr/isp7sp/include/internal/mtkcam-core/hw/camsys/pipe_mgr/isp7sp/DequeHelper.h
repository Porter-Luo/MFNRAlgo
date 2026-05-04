/*
 * Copyright (C) 2022 MediaTek Inc.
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

#ifndef HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_DEQUEHELPER_H_
#define HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_DEQUEHELPER_H_

#include <mtkcam-interfaces/hw/camsys/pipe_mgr/PipeMgrDefs.h>
#include <mtkcam-interfaces/perfCtrl/Cam3PerfCtrl.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/PipeStream.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/DequeListener.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/utils/Log.h>

#include <tuple>
#include <utility>
#include <unordered_map>
#include <memory>
#include <list>
#include <vector>

using NSCam::NSCamFeature::NSCamPerfCtrl::Cam3PerfCtrl;
using NSCam::NSCamFeature::NSCamPerfCtrl::PerfOperator;
using NSCam::NSCamFeature::NSCamPerfCtrl::EEAS_PER_TASK_IDLEPREFER;
using NSCam::NSCamFeature::NSCamPerfCtrl::EEAS_PER_TASK_VIP;

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

enum UserType : int32_t {
  UNKNOWN,
  SENSOR_PIPE,
  RAW_PIPE,
};

class DequeHelper {
 public:
  explicit DequeHelper(bool logdEn, UserType type, uint32_t id,
                       const std::shared_ptr<PipeMgr>& pipeMgr) :
    pipemgr_(pipeMgr), mLogdEn(logdEn), mType(type), mId(id) {}
  virtual ~DequeHelper() = default;

  int32_t setPipeStream(ChannelId chId,
                        std::shared_ptr<PipeStream> pipeStream) {
    if (UNLIKELY(!pipeStream))
      return NSCam::toLiteral(EPipeMgr::ERROR);
    pipeStreams_.emplace(chId, pipeStream);
    return NSCam::toLiteral(EPipeMgr::NO_ERROR);
  }
  void resetPipeStream() {
    waitIsRunning(false);
    pipeStreams_.clear();
  }

  void appendDequeListener(
    std::unique_ptr<DequeListener>&& listener);
  void removeDequeListener();

  void startDequeLoop();
  void stopDequeLoop(bool exit);
  void exitDequeLoop();

  void waitIsRunning(bool run) {
    std::unique_lock _l(threadStatusLock_);
    threadStatusCv_.wait(_l, [this, &run]{ return isRunning == run;});
  }

 private:
  std::shared_ptr<PipeMgr> pipemgr_;

  std::unordered_map<ChannelId, std::shared_ptr<PipeStream>> pipeStreams_;
  std::list<std::unique_ptr<DequeListener>> dequeListenerList_;

  std::atomic<bool> dequeLooping_ {false};

  mutable std::mutex dequeSuspendLock_;
  std::condition_variable dequeSuspendCv_;
  std::atomic<bool> dequeSuspend_ {false};

  bool mLogdEn = false;
  UserType mType = UserType::UNKNOWN;
  uint32_t mId;

  // epoll fd for deque
  V4L2DeviceEPoller epoller_{
    V4L2DeviceEPoller(std::vector<SharedV4L2Device>({}))};

  mutable std::mutex threadStatusLock_;
  std::condition_variable threadStatusCv_;
  bool isRunning = false;

  std::thread dequeThread_;

  void dequeLoop();
  void applyThreadSettings(std::unique_ptr<PerfOperator>& idlePerf);
  auto getMainPipeStream() {
    return pipeStreams_.count(CHANNEL_ID_IMG0)
              ? pipeStreams_.at(CHANNEL_ID_IMG0)
              : nullptr;
  }
  auto getFrontDequeListener() {
    return dequeListenerList_.empty()
               ? nullptr
               : dequeListenerList_.front().get();
  }
  void setRunning(bool run) {
    {
      std::lock_guard _l(threadStatusLock_);
      isRunning = run;
    }
    threadStatusCv_.notify_one();
  }
  void checkJobTimeout(
      const std::tuple<std::vector<pipemgr::isp7::NodeId>,
                       std::vector<SharedV4L2Device>,
                       std::vector<ChannelId>>& noResponseLists,
      const bool isPollTimeout, int& pollInMs);
};  // class DequeHelper

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_DEQUEHELPER_H_
