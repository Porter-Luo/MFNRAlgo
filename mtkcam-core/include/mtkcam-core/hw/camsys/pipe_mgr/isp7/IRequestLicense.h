/*
 * Copyright (C) 2021 MediaTek Inc.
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

#ifndef INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_IREQUESTLICENSE_H_
#define INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_IREQUESTLICENSE_H_

#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/ILicenseCallBack.h>
#include <cstdint>
#include <memory>

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

class IRequestLicense {
 public:
  virtual ~IRequestLicense() = default;

  /**
   * @brief Get the request file descriptor.
   *
   * @return an non-negative integer value.
   */
  virtual int32_t getFD() = 0;

  // preISP: mechanism to mutex enque and streamOff
  virtual void onRequestRelease() = 0;
  virtual void registerListener(std::weak_ptr<ILicenseCallBack> listener,
                                uint64_t userData) = 0;
};  // class IRequestLicense

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_IREQUESTLICENSE_H_
