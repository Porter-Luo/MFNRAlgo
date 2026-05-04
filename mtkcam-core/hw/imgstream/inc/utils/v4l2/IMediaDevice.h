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

#ifndef HW_IMGSTREAM_INC_UTILS_V4L2_IMEDIADEVICE_H_
#define HW_IMGSTREAM_INC_UTILS_V4L2_IMEDIADEVICE_H_

#include <linux/media.h>

#include <atomic>
#include <cassert>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "mtkcam-interfaces/utils/debug/IPrinter.h"

#include "DebugInfo.h"
#include "IEventObserver.h"

namespace NSCam {
namespace NSImgStream {

class IMediaRequest : public NSCam::NSImgStream::IEventObserver {
 public:
  using RequestDoneT = std::function<void()>;
  using IEventMonitorT = NSCam::NSImgStream::IEventMonitor;

 public:
  virtual       ~IMediaRequest() = default;
                IMediaRequest() = default;

  virtual auto  getDebugInfo() const -> std::shared_ptr<RequestDebugInfo> = 0;
  virtual auto  getTrackBuffer() const -> uint64_t* = 0;
  virtual void  setTrackBuffer(uint64_t* track) = 0;
  virtual int   getRequestFD() const = 0;
  virtual void  setRequestDone(RequestDoneT cb) = 0;
  virtual void  setMonitor(const std::shared_ptr<IEventMonitorT>& monitor) = 0;
  virtual int   queueRequest() = 0;
};

class IMediaDevice {
 public:
  virtual       ~IMediaDevice() = default;

  /**
   * @param detail Control how detailed to dump.
   *        'I': information, 'V': verbose.
   */
  virtual void  dumpState(NSCam::IPrinter* printer, int8_t detail) const = 0;
  virtual auto  getDeviceInfo() const -> const struct media_device_info& = 0;
  virtual bool  hasEntity(const std::string& entityName) const = 0;
  virtual auto  getEntityDevnodePath(const std::string& entityName) const
                    -> std::string = 0;

 public:
  virtual int   acquire() = 0;
  virtual void  release() = 0;
  virtual bool  enableLink(
                    bool enable,
                    const char* sourcePadName,
                    uint32_t sourcePadIndex,
                    const char* sinkPadName,
                    uint32_t sinkPadIndex) = 0;
  virtual auto  makeRequest() -> std::shared_ptr<IMediaRequest> = 0;
};

};  // namespace NSImgStream
};  // namespace NSCam

#endif  // HW_IMGSTREAM_INC_UTILS_V4L2_IMEDIADEVICE_H_
