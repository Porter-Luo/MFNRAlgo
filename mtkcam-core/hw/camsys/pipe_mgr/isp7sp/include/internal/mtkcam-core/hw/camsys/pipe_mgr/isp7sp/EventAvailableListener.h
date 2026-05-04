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

#ifndef HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_EVENTAVAILABLELISTENER_H_
#define HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_EVENTAVAILABLELISTENER_H_

#include <video/mtk_camera-videodev2.h>

#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/Event.h>

#include <memory>

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

// This class is in charge of listening to a V4L2 subdevice belonging to
// a CAMSYS hardware engine.
// When a V4L2_EVENT_* event is available, the corresponding API is invocked:
// onFrameSync when receiving V4L2_EVENT_FRAME_SYNC
// onRequestDrained when receiving V4L2_EVENT_REQUEST_DRAINED
// onEndOfStream when receiving V4L2_EVENT_EOS
// onEsdRecovery when receiving V4L2_EVENT_ESD_RECOVERY
// onSensorTriggered when receiving V4L2_EVENT_REQUEST_SENSOR_TRIGGER
// onExtIspCamsysReady when receiving V4L2_EVENT_EXTISP_CAMSYS_READY
// onRequestDumped when receiving V4L2_EVENT_REQUEST_DUMPED
struct EventAvailableListener {
  virtual ~EventAvailableListener() = default;

  virtual void onFrameSync(const SofEvent& event) = 0;
  virtual void onRequestDrained(uint64_t timestamp) = 0;
  virtual void onEndOfStream() = 0;
  virtual void onEsdRecovery() = 0;
  virtual void onSensorTriggered(const mtk_cam_event_sensor_trigger& event) = 0;
  virtual void onExtIspCamsysReady() = 0;
  virtual void onRequestDumped(const v4l2_event_frame_sync& frameSync) = 0;
  virtual uint32_t getId() = 0;
};  // struct EventAvailableListener

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_EVENTAVAILABLELISTENER_H_
