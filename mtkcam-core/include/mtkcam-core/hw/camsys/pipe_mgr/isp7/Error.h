/*
 * Copyright (C) 2020 MediaTek Inc.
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

#ifndef INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_ERROR_H_
#define INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_ERROR_H_

#include <errno.h>
#include <stdint.h>

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

enum class EPipeMgr : int32_t {
  AGAIN            = -EAGAIN,  // -11
  TIMEOUT          = -4,
  INVALID_ARGUMENT = -3,
  NO_OPERATION     = -2,
  ERROR            = -1,
  NO_ERROR         = 0,  // Naming reviewed
};

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_ERROR_H_
