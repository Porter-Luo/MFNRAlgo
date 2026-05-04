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

#ifndef HW_IMGSTREAM_INC_UTILS_V4L2_IDEVICEENUMERATOR_H_
#define HW_IMGSTREAM_INC_UTILS_V4L2_IDEVICEENUMERATOR_H_

#include <memory>
#include <string>
#include <vector>

#include "mtkcam-interfaces/utils/debug/IPrinter.h"

#include "IMediaDevice.h"

namespace NSCam {
namespace NSImgStream {

class IDeviceEnumerator {
 public:
  static        IDeviceEnumerator& instance();
  virtual       ~IDeviceEnumerator() = default;

 public:
  virtual void  dumpState(NSCam::IPrinter* printer) const = 0;
  virtual auto  search(const std::string& name)
                    -> std::shared_ptr<IMediaDevice> = 0;

 public:
  virtual auto  getDefaultSubDevEntityName() const -> std::string = 0;
  virtual auto  determineDefaultSubDevnodePath() -> std::string = 0;
  virtual auto  makeDefaultMediaDevice() -> std::shared_ptr<IMediaDevice> = 0;
};

};  // namespace NSImgStream
};  // namespace NSCam

#endif  // HW_IMGSTREAM_INC_UTILS_V4L2_IDEVICEENUMERATOR_H_
