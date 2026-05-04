/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein is
 * confidential and proprietary to MediaTek Inc. and/or its licensors. Without
 * the prior written permission of MediaTek inc. and/or its licensors, any
 * reproduction, modification, use or disclosure of MediaTek Software, and
 * information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2010. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER
 * ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 * WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 * NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 * RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY,
 * INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES
 * TO LOOK ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
 * RECEIVER EXPRESSLY ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO
 * OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK
 * SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE
 * RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE
 * RELEASED HEREUNDER WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE
 * MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE
 * CHARGE PAID BY RECEIVER TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#ifndef HW_IMGSTREAM_INC_UTILS_V4L2_SCENECONTROL_H_
#define HW_IMGSTREAM_INC_UTILS_V4L2_SCENECONTROL_H_

#include <atomic>
#include <ctime>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "DebugInfo.h"
#include "FrameBuffer.h"
#include "IMediaDevice.h"
#include "IV4L2BufferMonitor.h"
#include "IV4L2VideoDevice.h"
#include "PixelFormat.h"
#include "SceneEvent.h"
#include "ThreadLoop.h"
#include "Topology.h"

#include "mtkcam-interfaces/utils/debug/IPrinter.h"
#include "mtkcam-interfaces/utils/std/Trace.h"
#include "mtkcam-core/hw/imgstream/eightcc.h"

namespace NSCam {
namespace NSImgStream {

class IPort {
 public:
  virtual       ~IPort() = default;
  virtual void  dumpState(NSCam::IPrinter* printer) const = 0;
  virtual auto  toString() const -> std::string = 0;
  virtual auto  getName() const -> const std::string& = 0;
  virtual int   getIndex() const = 0;
  virtual int   getType() const = 0;
  virtual bool  isSingleDevice() const = 0;

 public:
  virtual int   getFormat(PixelFormat& format) = 0;
  virtual int   setFormat(PixelFormat& format) = 0;
  virtual int   importBuffer(int count) = 0;
};

class Port : public IPort {
 public:
  static constexpr unsigned int PORT_IN = 0;
  static constexpr unsigned int PORT_OUT = 2;
  static constexpr unsigned int PORT_META = 4;

  struct Const {
    std::string                     name;
    int                             index;
    uint32_t                        type;
    bool                            single;
    bool                            ctrlmeta;
    std::string                     deviceName;
  };

 protected:
  const Const                       mConst;
  IMediaDevice*                     mMediaDev;
  std::shared_ptr<IV4L2VideoDevice> mVideoDev;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Operations.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
                Port(Const&& c, IMediaDevice* mediadev)
                    : mConst(std::move(c)),
                      mMediaDev(mediadev) {}

 public:
  virtual auto  getVideoDevice() const -> std::shared_ptr<IV4L2VideoDevice> {
                  return mVideoDev;
                }

 public:
  virtual int   init();
  virtual void  deinit();
  virtual int   setMonitor(const std::shared_ptr<IV4L2BufferMonitor>& m);
  virtual int   start();
  virtual int   stop();

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IPort Interfaces.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
          void  dumpState(NSCam::IPrinter* printer) const;
          auto  toString() const -> std::string;
          auto  getName() const -> const std::string& { return mConst.name; }
          int   getIndex() const { return mConst.index; }
          int   getType() const { return mConst.type; }
          bool  isSingleDevice() const { return mConst.single; }

 public:
  virtual int   getFormat(PixelFormat& format);
  virtual int   setFormat(PixelFormat& format);
  virtual int   importBuffer(int count);
};

class IRequest {
 public:
  using IEventMonitorT = NSCam::NSImgStream::IEventMonitor;
  enum Status { OK = 0, TIMEOUT, };
  enum class State { INITED = 0, BUFFERS_QUEUED, REQUEST_QUEUED, };

 public:
  virtual       ~IRequest() = default;
  virtual auto  toString() const -> std::string = 0;
  virtual auto  getDebugInfo() const -> std::shared_ptr<RequestDebugInfo> = 0;
  virtual int   getRequestFD() const = 0;
  virtual int   getStatus() const = 0;
  virtual auto  getCookie() const -> void* = 0;
  virtual void  setCookie(void* cookie) = 0;
  virtual auto  getTrackBuffer() const -> uint64_t* = 0;
  virtual void  setTrackBuffer(uint64_t* track) = 0;
  virtual int   setMonitor(const std::shared_ptr<IEventMonitorT>& monitor) = 0;
  virtual int   addBuffer(int i, std::function<void(FrameBuffer&)> fill) = 0;
  virtual int   queueRequest(int timeout) = 0;
};

class Request : public IRequest {
//------------------------------------------------------------------------------
// Setup at constructor
 private:
  const std::shared_ptr<IMediaRequest>  mRequest;
  using QueryPortT = std::function<std::shared_ptr<Port>(int index)>;
  QueryPortT                        mQueryPort;
  using RequestDoneT = std::function<void(Request*, int[], size_t)>;
  RequestDoneT                      mRequestDone;

//------------------------------------------------------------------------------
// Setup once
 private:
  void*                             mCookie = nullptr;

//------------------------------------------------------------------------------
// Runtime
 private:
  std::atomic_int                   mState{static_cast<int>(State::INITED)};
  Status                            mStatus = OK;
  std::vector<int>                  mPortIndex;
  // port index -> FrameBuffer
  std::unordered_map<int, FrameBuffer>
                                    mBuffers;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Operations.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
          void  requestDone();
          int   queueBuffers(int timeout);

 public:
                Request(IMediaDevice*, QueryPortT, RequestDoneT);

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IRequest Interfaces.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
          auto  toString() const -> std::string;
          auto  getDebugInfo() const -> std::shared_ptr<RequestDebugInfo>;
          int   getRequestFD() const;
          int   getStatus() const { return mStatus; }
          auto  getCookie() const -> void* { return mCookie; }
          void  setCookie(void* cookie) { mCookie = cookie; }
          auto  getTrackBuffer() const -> uint64_t*;
          void  setTrackBuffer(uint64_t* track);
          int   setMonitor(const std::shared_ptr<IEventMonitorT>& monitor);
          int   addBuffer(int i, std::function<void(FrameBuffer&)> fill);
          int   queueRequest(int timeout);
};

class IScene {
 public:
  using RequestDoneT = std::function<void(IRequest*)>;

 public:
  virtual       ~IScene() = default;
  virtual void  dumpState(NSCam::IPrinter* printer) const = 0;
  virtual auto  getDebugInfo() const -> std::shared_ptr<SceneDebugInfo> = 0;
  virtual void  setRequestDoneCallback(RequestDoneT cb) = 0;
  virtual auto  getNumOfPorts() const -> size_t = 0;
  virtual void  iteratePorts(std::function<bool(std::shared_ptr<IPort>)>) = 0;

 public:
  virtual auto  createRequest() -> std::shared_ptr<IRequest> = 0;

 public:
  virtual int   acquire() = 0;
  virtual int   release() = 0;

  virtual int   getFormat(const std::shared_ptr<IPort>& port,
                          PixelFormat& format) const = 0;
  virtual int   setFormat(const std::shared_ptr<IPort>& port,
                          PixelFormat& format) = 0;
  virtual int   importBuffer(const std::shared_ptr<IPort>& port, int count) = 0;

 public:
  virtual int   start() = 0;
  virtual int   stop() = 0;
  virtual int   queueRequest(
                    IRequest* request,
                    int timeout = -1) = 0;
};

class Scene : public IScene {
//------------------------------------------------------------------------------
// Setup at constructor
 private:
  const SceneDesc&                    mSceneDesc;
  std::shared_ptr<SceneDebugInfo>     mDebugInfo;
  std::shared_ptr<IMediaDevice>       mMediaDev;
  std::shared_ptr<IV4L2BufferMonitor> mBufferMonitor;

//------------------------------------------------------------------------------
// Setup once
 private:
  using PortMapT = std::unordered_map<int, std::shared_ptr<Port>>;
  PortMapT                            mPortMap;

 private:
  RequestDoneT                        mRequestDone;

//------------------------------------------------------------------------------
// Setup at start/stop
 private:
  mutable std::mutex                  mStartStopOpsLock;
  mutable std::mutex                  mBufferThreadHandlerLock;
  using ThreadLoopHandlerT = NSCam::NSImgStream::ThreadLoopHandler;
  std::shared_ptr<ThreadLoopHandlerT> mBufferThreadHandler;

//------------------------------------------------------------------------------
// Runtime
 private:
  enum class State { IDLE = 0, ACQUIRED, STARTED, };
  static inline auto toString(const State o) -> std::string;
  std::atomic<State>                  mState{State::IDLE};

  std::atomic<uint32_t>               mRequestQueuedCount{0};
  std::atomic<uint32_t>               mRequestDoneCount{0};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Operations.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  virtual       ~Scene();
  explicit      Scene(std::shared_ptr<SceneDebugInfo> debuginfo,
                      const SceneDesc& scenedesc,
                      const std::shared_ptr<IMediaDevice>& mediadev);

 public:
          auto  getSceneDesc() const -> const SceneDesc& { return mSceneDesc; }
          int   init();
          void  uninit();

 protected:
          bool  initPorts();
          bool  initLinks();

 protected:
          int   addPort(const std::shared_ptr<Port>& port);
          auto  queryPort(int index) const -> std::shared_ptr<Port>;

          void  requestDone(Request* request, int portIndex[], size_t count);

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IScene Interfaces.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  virtual void  dumpState(NSCam::IPrinter* printer) const;
  virtual auto  getDebugInfo() const -> std::shared_ptr<SceneDebugInfo> {
                  return mDebugInfo;
                }
  virtual void  setRequestDoneCallback(RequestDoneT cb) { mRequestDone = cb; }
  virtual auto  getNumOfPorts() const -> size_t { return mPortMap.size(); }
  virtual void  iteratePorts(std::function<bool(std::shared_ptr<IPort>)>);

 public:
  virtual auto  createRequest() -> std::shared_ptr<IRequest>;

 public:
  virtual int   acquire();
  virtual int   release();

  virtual int   getFormat(const std::shared_ptr<IPort>& port,
                          PixelFormat& format) const;
  virtual int   setFormat(const std::shared_ptr<IPort>& port,
                          PixelFormat& format);
  virtual int   importBuffer(const std::shared_ptr<IPort>& port, int count);

 public:
  virtual int   start();
  virtual int   stop();
  virtual int   queueRequest(
                    IRequest* request,
                    int timeout);
};

inline auto Scene::toString(const State o) -> std::string {
  switch (o) {
    case State::IDLE:     return "IDLE";
    case State::ACQUIRED: return "ACQUIRED";
    case State::STARTED:  return "STARTED";
    default:              return "?";
  }
}

};  // namespace NSImgStream
};  // namespace NSCam

#endif  // HW_IMGSTREAM_INC_UTILS_V4L2_SCENECONTROL_H_
