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

#ifndef HW_IMGSTREAM_SRC_UTILS_V4L2_MC_MEDIADEVICE_H_
#define HW_IMGSTREAM_SRC_UTILS_V4L2_MC_MEDIADEVICE_H_

#include <linux/media.h>

#include <atomic>
#include <cassert>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "DebugInfo.h"
#include "IEventObserver.h"
#include "IMediaDevice.h"
#include "MediaTopology.h"

namespace NSCam {
namespace NSImgStream {
namespace mc {


class MediaRequest : public IMediaRequest {
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IEventObserver Interfaces.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
          auto  getEventName() const -> const std::string& { return mName; }
          int   getEventFD() const { return mRequestFD; }
          int   getEventType() const { return EPOLLPRI | EPOLLONESHOT; }
          void  onEvent(const OnEvent& e);

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IMediaRequest Interfaces.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
          auto  getDebugInfo() const -> std::shared_ptr<RequestDebugInfo>;
          auto  getTrackBuffer() const -> uint64_t* { return mRequestTrack; }
          void  setTrackBuffer(uint64_t* track) { mRequestTrack = track; }
          int   getRequestFD() const { return mRequestFD; }
          void  setRequestDone(RequestDoneT cb) { mRequestDone = cb; }
          void  setMonitor(const std::shared_ptr<IEventMonitorT>& monitor);
          int   queueRequest();

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Operations.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
                ~MediaRequest();
  explicit      MediaRequest(int mdevFd);
                MediaRequest(const MediaRequest&) = delete;

 protected:
          bool  reinit();

//------------------------------------------------------------------------------
// Setup at constructor
 private:
  const std::string                 mName;
  const int                         mRequestFD;
  std::shared_ptr<RequestDebugInfo> mDebugInfo;
  uint64_t*                         mRequestTrack = nullptr;

//------------------------------------------------------------------------------
// Runtime
 private:
  RequestDoneT                      mRequestDone;
  std::weak_ptr<IEventMonitorT>     mMonitor;

  enum { INITED = 0, QUEUING, QUEUED, ON_NOTIFIED, INVALID, };
  std::atomic<int>                  mState{INITED};
};


class MediaDevice : public IMediaDevice {
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IMediaRequest Interfaces.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  virtual void  dumpState(NSCam::IPrinter* printer, int8_t detail) const;
  virtual auto  getDeviceInfo() const -> const struct media_device_info& {
                  return *mDeviceInfo;
                }
  virtual bool  hasEntity(const std::string& entityName) const {
                  return (mTopology->findEntity(entityName.c_str()) != nullptr);
                }
  virtual auto  getEntityDevnodePath(const std::string& entityName) const
                    -> std::string;

 public:
  virtual int   acquire();
  virtual void  release();
  virtual bool  enableLink(
                    bool enable,
                    const char* sourcePadName,
                    uint32_t sourcePadIndex,
                    const char* sinkPadName,
                    uint32_t sinkPadIndex);
  virtual auto  makeRequest() -> std::shared_ptr<IMediaRequest>;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Operations.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
                ~MediaDevice();
                MediaDevice(
                    const std::string& path,
                    const std::shared_ptr<MediaDeviceInfo>& info,
                    const std::shared_ptr<MediaTopology>& topology);

 private:
  int           open();
  int           close();
  void          initLinks();

 private:
  std::string                       mDevicePath;
  std::shared_ptr<MediaDeviceInfo>  mDeviceInfo;
  std::shared_ptr<MediaTopology>    mTopology;
  std::map<std::string, MediaLink>  mLinks;
  int                               mFd = -1;
};


};  // namespace mc
};  // namespace NSImgStream
};  // namespace NSCam

#endif  // HW_IMGSTREAM_SRC_UTILS_V4L2_MC_MEDIADEVICE_H_
