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

#ifndef INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_IPIPESTREAM_H_
#define INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_IPIPESTREAM_H_

#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/Error.h>

#include <tuple>

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

using ::NSCam::camsys::pipemgr::isp7::EPipeMgr;

class IPipeStream {
 public:
  virtual ~IPipeStream() = default;

  /**
   * Allocate camsys kernel working buffer
   *
   * @param[in] size: kernel working buffer size in bytes.
   * @return EPipeMgr::NO_ERROR means success
   *         EPipeMgr::NO_OPERATION if the kernel working buffer is allocated
   *         already
   *         EPipeMgr::ERROR means unknown error
   */
  virtual EPipeMgr allocateKernelWorkingBuffer(uint64_t size) = 0;

  /**
   * Free camsys kernel working buffer
   *
   * @return EPipeMgr::NO_ERROR means success
   *         EPipeMgr::NO_OPERATION if the kernel working buffer is freed
   *         already
   *         EPipeMgr::ERROR means unknown error
   */
  virtual EPipeMgr freeKernelWorkingBuffer() = 0;

  /**
   * Query the status of camsys kernel working buffer
   *
   * @return KernelMemoryStatus, the elements are defined as followed:
   * kernel working buffer size: 0 if released or not allocated yet.
   * the amount of kernel working buffer(s): 0 if released or not allocated yet.
   * status: EPipeMgr::NO_ERROR means success
   *         EPipeMgr::ERROR means unknown error
   */
  virtual uint64_t getKernelWorkingBufferSize() const = 0;
};  // class IPipeStream

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_IPIPESTREAM_H_
