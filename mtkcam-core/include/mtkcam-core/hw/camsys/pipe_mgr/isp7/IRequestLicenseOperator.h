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

#ifndef INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_IREQUESTLICENSEOPERATOR_H_
#define INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_IREQUESTLICENSEOPERATOR_H_

#include <memory>

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

class IRequestLicense;

class IRequestLicenseOperator {
 public:
  virtual ~IRequestLicenseOperator() = default;

  virtual std::unique_ptr<IRequestLicense> acquire() = 0;
  virtual std::unique_ptr<IRequestLicense> duplicate(int32_t availableFd) = 0;
  /**
   * @brief Transfers the RequestLicense ownership back to PipeMgr.
   * If there are several RequestLicense duplications, only the
   * last copy released triggers an eueueing request to the kernel driver.
   *
   * The RequestLicense instance becomes invalid after release().
   *
   * @param reqLicense a RequestLicense to be released.
   * @param synchronous set to true if needing the releasing flow to be
   * synchronous. Otherwise an asynchronous flow is set by default.
   */
  virtual void release(std::unique_ptr<IRequestLicense>&& reqLicense,
                       bool synchronous = false, bool verbose = true) = 0;
};  // class IRequestLicenseOperator

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_IREQUESTLICENSEOPERATOR_H_
