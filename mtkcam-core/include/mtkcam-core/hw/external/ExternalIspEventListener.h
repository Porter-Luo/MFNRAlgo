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
#ifndef INCLUDE_MTKCAM_CORE_HW_EXTERNAL_EXTERNALISPEVENTLISTENER_H_
#define INCLUDE_MTKCAM_CORE_HW_EXTERNAL_EXTERNALISPEVENTLISTENER_H_

#include <video/mtk_camera-videodev2.h>

namespace NSCam {
namespace external {

// This class is in charge of listening to a V4L2 subdevice belonging to
// a CAMSYS hardware engine.
// When a V4L2_EVENT_* event is available, the corresponding API is invocked:
// onSensorTriggered when receiving V4L2_EVENT_REQUEST_SENSOR_TRIGGER
// onCamsysReady when receiving V4L2_EVENT_EXTISP_CAMSYS_READY
struct ExternalIspEventListener {
  virtual ~ExternalIspEventListener() = default;

  virtual void onSensorTriggered(const mtk_cam_event_sensor_trigger& event) = 0;
  virtual void onExtIspCamsysReady() = 0;
};  // class ExternalIspEventListener

}  // namespace external
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_HW_EXTERNAL_EXTERNALISPEVENTLISTENER_H_
