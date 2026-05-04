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

#ifndef INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_EVENT_H_
#define INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_EVENT_H_

#include <memory>

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

class IRequestLicense;

/**
 * SOF event
 *
 * @eventSequenceNum: V4L2 Event sequence number. Will count on until stream off
 * @sofSequenceNum: HW SOF frame processed index (sensor-view)
 * @timestamp: Event timestamp (from kernel base time in nanosecond)
 * @frameSequence: HW SOF frame processed index directly from camsys
 */
struct SofEvent {
  explicit SofEvent(uint32_t eventNum = 0, uint32_t sofNum = 0,
                    uint64_t ts = 0, uint32_t frameSeq = 0)
    : eventSequenceNum(eventNum), sofSequenceNum(sofNum),
      timestamp(ts), frameSequence(frameSeq) {}

  uint32_t eventSequenceNum;
  uint32_t sofSequenceNum;
  uint64_t timestamp;
  uint32_t frameSequence;
};

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_EVENT_H_
