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

#ifndef HW_CAMSYS_PIPE_MGR_ISP7_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_TYPES_H_
#define HW_CAMSYS_PIPE_MGR_ISP7_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_TYPES_H_

#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/PipeConfig.h>

#include <mc/MediaEntity.h>
#include <mc/v4l2_device/v4l2_device.h>

#include <memory>
#include <vector>

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

using SharedMediaEntity = std::shared_ptr<MediaEntity>;

struct V4L2BufferPool {
  std::shared_ptr<StreamInfo> streamInfo;
  std::vector<V4L2Buffer> bufPool;
  int32_t nextAvailableIdx;
};  // struct V4L2BufferPool

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // HW_CAMSYS_PIPE_MGR_ISP7_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_TYPES_H_
