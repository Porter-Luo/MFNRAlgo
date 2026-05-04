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

#ifndef HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_DEQUELISTENER_H_
#define HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_DEQUELISTENER_H_

#include <mtkcam-interfaces/hw/camsys/pipe_mgr/PipeMgrDefs.h>

#include <vector>

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

struct AvailableNode {
  AvailableNode(pipemgr::isp7::NodeId nodeId, pipemgr::isp7::ChannelId chId,
                uint32_t sequence = 0, uint64_t timestamp = 0,
                bool bad = false, int32_t deqStatus = 0) :
                nodeId_(nodeId), chId_(chId), sequence_(sequence),
                timestamp_(timestamp), bad_(bad), deqStatus_(deqStatus) {}

  pipemgr::isp7::NodeId nodeId_ = NodeId::NODE_ID_UNKNOWN;
  pipemgr::isp7::ChannelId chId_ = ChannelId::CHANNEL_ID_UNKNOWN;
  uint32_t sequence_ = 0;
  uint64_t timestamp_ = 0;
  bool bad_ = false;
  int32_t deqStatus_ = 0;
};

class DequeListener {
 public:
  virtual ~DequeListener() = default;

  virtual void deque(std::vector<AvailableNode>&) = 0;
  virtual void dropAll(void) = 0;
  virtual uint32_t getId(void) = 0;
};  // class EventAvailableListener

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_DEQUELISTENER_H_
