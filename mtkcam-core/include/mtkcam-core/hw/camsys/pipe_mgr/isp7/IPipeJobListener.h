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
#ifndef INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_IPIPEJOBLISTENER_H_
#define INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_IPIPEJOBLISTENER_H_

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

template <typename PipeJob>
class IPipeJobListener {
 public:
  virtual ~IPipeJobListener() = default;

 public:
  virtual int32_t deque(PipeJob job) = 0;
};  // class IPipeJobListener

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_IPIPEJOBLISTENER_H_
