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
#ifndef INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_IRAWPIPE_H_
#define INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_IRAWPIPE_H_

#include <stdint.h>

#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/Event.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/FrameJob.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/IRequestLicenseOperator.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/MetaData.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/PipeConfig.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/IPipeJobListener.h>

#include <mtkcam-interfaces/hw/camsys/pipe_mgr/PipeMgrDefs.h>

#include <memory>
#include <string>
#include <vector>

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

typedef IPipeJobListener<RawPipeJob&> RawPipeJobListener_T;

class IRequestLicense;

class IRawPipe : public virtual IRequestLicenseOperator {
 public:
  virtual ~IRawPipe() = default;

  virtual uint32_t getId() = 0;
  virtual int32_t start() = 0;
  virtual int32_t start(std::shared_ptr<RawPipeJobListener_T> jobListener) = 0;
  virtual int32_t stop(StopOption opt = RELEASE_ALL) = 0;
  virtual int32_t drain() = 0;
  virtual int32_t waitUntilDrain() = 0;
  virtual int32_t enque(RawPipeJob& job,
                        std::unique_ptr<IRequestLicense>&& requestLicense) = 0;
  virtual int32_t deque(RawPipeJob& job) = 0;
  virtual int32_t queryCoreInputSize(uint32_t& width, uint32_t& height) = 0;
  virtual int32_t queryPixelMode(uint32_t& pixelMode) = 0;
  virtual void cleanBufferCache(uint64_t nodeIds) = 0;
};  // class IRawPipe

class IRawPipeProvider {
 public:
  virtual ~IRawPipeProvider() = default;
  virtual std::shared_ptr<IRawPipe> createRawPipe(
                                      uint32_t const& rawPipeId) = 0;
  virtual void destroyRawPipe(uint32_t const& rawPipeId) = 0;
};  // IRawPipeProvider

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_IRAWPIPE_H_
