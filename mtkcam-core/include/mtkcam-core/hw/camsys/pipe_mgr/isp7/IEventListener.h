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
#ifndef INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_IEVENTLISTENER_H_
#define INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_IEVENTLISTENER_H_

#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/Event.h>

#include <memory>

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

class IEventListener {
 public:
  virtual ~IEventListener() = default;

 public:
  virtual void onFrameSync(const SofEvent& event) = 0;
  virtual void onRequestDrained() = 0;
};  // class IEventListener

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_IEVENTLISTENER_H_
