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

#define LOG_TAG "imgstream-SceneControl"

#include <chrono>
#include <ios>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include "ImgstreamRequestTrack.h"
#include "ImgS-Aee.h"
#include "ImgS-Compiler.h"
#include "ImgS-Logs.h"
#include "ImgS-LogTool.h"
#include "ImgS-MyLogs.h"
#include "ImgS-swconfigs.h"
#include "ImgS-Trace.h"
#include "SceneControl.h"
#include "TimeGuard.h"

#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/Trace.h"

namespace NSCam {
namespace NSImgStream {

/******************************************************************************
 *
 ******************************************************************************/
#define WAIT_STATE_READY(_atomic_, _value_)   \
    while (_value_ != _atomic_.load(std::memory_order_acquire)) {}

#define CHANGE_STATE(_atomic_, _value_)       \
    _atomic_.store(_value_, std::memory_order_release)

/******************************************************************************
 *
 ******************************************************************************/
void
Port::dumpState(NSCam::IPrinter* printer) const {
  if (auto dev = mVideoDev) {
    dev->dumpState(printer);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto
Port::toString() const -> std::string {
  std::ostringstream oss;
  oss << std::hex << " 0x" << getIndex() << '(' << getName() << ")"
      << " type=" << getType()
      << (isSingleDevice() ? " singledev" : "");
  return oss.str();
}

/******************************************************************************
 *
 ******************************************************************************/
int
Port::init() {
  IMGS_TRACE_NAME(D_INIT, "Port::init");

  mVideoDev = IV4L2VideoDevice::make(
                  *mMediaDev,
                  mConst.name, mConst.deviceName, mConst.index);
  MY_LOGF_IF(!mVideoDev, "IV4L2VideoDevice::make: %s", mConst.name.c_str());

  int ret = mVideoDev->openDevice();
  if (cc_unlikely(ret)) {
    MY_LOGE("%s: Failed to open port", mConst.name.c_str());
    return ret;
  }

  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
void
Port::deinit() {
  IMGS_TRACE_NAME(D_INIT, "Port::deinit");

  if (cc_likely(mVideoDev)) {
    mVideoDev->closeDevice();
    mVideoDev.reset();
  }
}

/******************************************************************************
 *
 ******************************************************************************/
int
Port::setMonitor(const std::shared_ptr<IV4L2BufferMonitor>& m) {
  return mVideoDev->setMonitor(m);
}

/******************************************************************************
 *
 ******************************************************************************/
int
Port::getFormat(PixelFormat& format) {
  IMGS_TRACE_NAME(V_INIT, "Port::getFormat");
  int result = mVideoDev->getFormat(format);
  if (cc_unlikely(result)) {
    MY_LOGE("%s: Failed to get format", mConst.name.c_str());
    return result;
  }
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
int
Port::setFormat(PixelFormat& format) {
  IMGS_TRACE_NAME(V_INIT, "Port::setFormat");
  int result = mVideoDev->setFormat(format);
  if (cc_unlikely(result)) {
    MY_LOGE("%s: Failed to set format", mConst.name.c_str());
    return result;
  }
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
int
Port::importBuffer(int count) {
  IMGS_TRACE_NAME(D_INIT, "Port::importBuffer");
  int result = mVideoDev->importBuffer(count);
  if (cc_unlikely(result)) {
    MY_LOGE("%s: Failed to import buffer", mConst.name.c_str());
    return result;
  }
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
int
Port::start() {
  IMGS_TRACE_NAME(D_INIT, "Port::start");
  int result = mVideoDev->streamOn();
  if (cc_unlikely(result)) {
    MY_LOGE("%s: Failed to start port (streamOn)", mConst.name.c_str());
    return result;
  }
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
int
Port::stop() {
  IMGS_TRACE_NAME(D_INIT, "Port::stop");
  int result = mVideoDev->streamOff();
  if (cc_unlikely(result)) {
    MY_LOGE("%s: Failed to stop port (streamOff)", mConst.name.c_str());
    return result;
  }
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
Request::Request(IMediaDevice* mediaDev, QueryPortT queryport, RequestDoneT cb)
    : mRequest(mediaDev ? mediaDev->makeRequest() : nullptr),
      mQueryPort(queryport),
      mRequestDone(cb) {
  MY_LOGF_IF(!mRequest, "%p: Bad MediaRequest - mediaDev=%p", this, mediaDev);
  {
    // MIPS optimization for single video device node
    mPortIndex.reserve(1);
    mBuffers.reserve(1);
  }
  mRequest->setRequestDone(
      std::bind(&Request::requestDone, this));
}

/******************************************************************************
 *
 ******************************************************************************/
auto
Request::toString() const -> std::string {
  std::ostringstream oss;
  oss << '{';
  oss << " .requestFD=" << getRequestFD();

  if (auto s = getStatus()) {
    oss << " .status=" << s;
  }
  oss << " .state=" << static_cast<int>(mState);

  if (auto p = getDebugInfo()) {
    auto const& ts = p->ts;
    oss << ' ';
    char c = 'A';
    for (auto const& t : ts) {
      oss << '#' << (c++) << '=' << convertToFormattedLogTime(t);
    }
  }

  oss << " }";
  return oss.str();
}

/******************************************************************************
 *
 ******************************************************************************/
auto
Request::getDebugInfo() const -> std::shared_ptr<RequestDebugInfo> {
  return mRequest->getDebugInfo();
}

/******************************************************************************
 *
 ******************************************************************************/
int
Request::getRequestFD() const {
  return mRequest->getRequestFD();
}

/******************************************************************************
 *
 ******************************************************************************/
auto
Request::getTrackBuffer() const -> uint64_t* {
  return mRequest->getTrackBuffer();
}

/******************************************************************************
 *
 ******************************************************************************/
void
Request::setTrackBuffer(uint64_t* track) {
  mRequest->setTrackBuffer(track);
}

/******************************************************************************
 *
 ******************************************************************************/
int
Request::setMonitor(const std::shared_ptr<IEventMonitorT>& monitor) {
  mRequest->setMonitor(monitor);
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
int Request::addBuffer(int index, std::function<void(FrameBuffer&)> fill) {
  IMGS_TRACE_NAME(V_ENQ, "Request::addBuffer");
  MY_LOGF_IF(!fill, "Bad buffer fill: index=%#x", index);

  WAIT_STATE_READY(mState, static_cast<int>(State::INITED));
  {
    mPortIndex.push_back(index);
    auto& fb = mBuffers[index];
    if (cc_unlikely(fb.planeNum != 0)) {  // expect 0 after reset().
      MY_LOGE("(%#x, %s) has existed", index, ::toString(fb).c_str());
      goto lbError;
    }
    fill(fb);
  }
  return 0;

lbError:
  MY_LOGE("Something wrong - Request=%s", toString().c_str());
  {
    for (auto const& b : mBuffers) {
      MY_LOGE("Existed (%#x, %s)", b.first, ::toString(b.second).c_str());
    }
  }
  // std::this_thread::sleep_for(std::chrono::milliseconds(1000));
  MY_LOGF("FATAL");
  return -1;
}


/******************************************************************************
 *
 ******************************************************************************/
int Request::queueRequest(int timeout) {
  IMGS_TRACE_NAME(V_ENQ, "Request::queueRequest");

  int result;

  WAIT_STATE_READY(mState, static_cast<int>(State::INITED));
  {
    result = queueBuffers(timeout);
    if (cc_unlikely(result)) {
      MY_LOGE("Failed to queue request's buffers");
      return result;
    }
  }

  // Once we queue request to kernel, a callback of request done may happen
  // anytime, especially in poor performance environment (e.g. eng load).
  // So we have to change the state before doing it.
  CHANGE_STATE(mState, static_cast<int>(State::REQUEST_QUEUED));

  MY_LOGV("It's time to queue: %s", toString().c_str());
  result = mRequest->queueRequest();
  MY_LOGF_IF(result, "Failed to queue media request");
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
int Request::queueBuffers(int timeout) {
  IMGS_TRACE_NAME(I_ENQ, "Request::queueBuffers");
  {
    for (auto&[index, buffer] : mBuffers) {
      auto port = mQueryPort(index);
      MY_LOGF_IF(!port, "Bad port index:%#x", index);

      auto vdev = port->getVideoDevice();
      MY_LOGF_IF(!vdev, "Bad VideoDevice");

      int res = vdev->queueBuffer(buffer, mRequest.get(), timeout);
      if (cc_unlikely(res)) {
        MY_LOGE("Failed to queue buffer to port %s", port->getName().c_str());
        return res;
      }
      buffer.planeNum = 0;
    }
  }
  CHANGE_STATE(mState, static_cast<int>(State::BUFFERS_QUEUED));

  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
void
Request::requestDone() {
  IMGS_TRACE_NAME(D_CB, "Request::requestDone");
  reqtrack::doneToSubmodule(mRequest->getTrackBuffer(),
                            kReqTrack_Subflow_IRequest);

  std::vector<int>  portN;
  int               port1[1];
  int*              pPorts;
  size_t            count;

  WAIT_STATE_READY(mState, static_cast<int>(State::REQUEST_QUEUED));
  {
    count = mPortIndex.size();
    if (1 == count) {
      port1[0] = mPortIndex[0];  // copy to local
      pPorts = port1;
    } else {
      portN = mPortIndex;
      pPorts = portN.data();
    }
    mPortIndex.resize(0);

    mStatus = IRequest::OK;
  }
  CHANGE_STATE(mState, static_cast<int>(State::INITED));

  MY_LOGV("[Request::requestDone] %s", toString().c_str());

  // Don't modify any fields of this request after the callback.
  // This request could be reused immediately during or after the callback.
  if (cc_likely(mRequestDone)) {
    mRequestDone(this, pPorts, count);
  }
}


/******************************************************************************
 *
 ******************************************************************************/
void
Scene::dumpState(NSCam::IPrinter* printer) const {
  printer->printFormatLine(
      "<<Scene>> state=%s #Request(Queued,Done)=(%u,%u)",
      toString(mState.load(std::memory_order_relaxed)).c_str(),
      mRequestQueuedCount.load(std::memory_order_relaxed),
      mRequestDoneCount.load(std::memory_order_relaxed));

  if (auto m = mBufferMonitor) {
    m->dumpState(printer);
  }

  for (auto[index, port] : mPortMap) {
    if (port) {
      port->dumpState(printer);
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
Scene::~Scene() {
  IMGS_TRACE_NAME(I_INIT, "Scene::~Scene");
}

Scene::Scene(
    std::shared_ptr<SceneDebugInfo> debuginfo,
    const SceneDesc& scenedesc,
    const std::shared_ptr<IMediaDevice>& mediadev) :
      IScene(),
      mSceneDesc(scenedesc),
      mDebugInfo(debuginfo ? debuginfo : std::make_shared<SceneDebugInfo>()),
      mMediaDev(mediadev) {
  IMGS_TRACE_NAME(I_INIT, "Scene::Scene");
  {
    MY_LOGF_IF(!mDebugInfo, "std::make_shared<SceneDebugInfo>");
  }
  {
    mBufferMonitor = IV4L2BufferMonitor::make("V4L2BufferMonitor");
    MY_LOGF_IF(!mBufferMonitor, "IV4L2BufferMonitor::make");
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
Scene::uninit() {
  IMGS_TRACE_NAME(I_INIT, "Scene::uninit");
  MY_LOGK("Scene::uninit + %s", mSceneDesc.scene_name);
  CpuTimeProfiler ctpf(true);

  // links
  {
    IMGS_TRACE_FMT_NAME(I_INIT, "disable links #%d", mSceneDesc.link_count);
    for (int index = 0; index < mSceneDesc.link_count; index++) {
      const LinkDesc& link = mSceneDesc.scene_links[index];
      mMediaDev->enableLink(
          false,
          link.source_name, link.source_index,
          link.sink_name, link.sink_index);
    }
  }

  // ports
  {
    IMGS_TRACE_FMT_NAME(I_INIT, "deinit ports #%zu", mPortMap.size());
    for (auto[index, port] : mPortMap) {
      if (port) {
        port->deinit();
      }
    }
  }

  MY_LOGK("Scene::uninit - %s (cputime %s ns)",
          mSceneDesc.scene_name,
          std::to_string(ctpf.elapsedTime()).c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
int
Scene::init() {
  IMGS_TRACE_NAME(I_INIT, "Scene::init");
  MY_LOGK("Scene::init + %s", mSceneDesc.scene_name);
  CpuTimeProfiler ctpf(true);

  bool ret = initPorts()
          && initLinks();
  if (!ret) {
    uninit();
  }

  MY_LOGK("Scene::init - %s ret:%d (cputime %s ns)",
          mSceneDesc.scene_name, ret,
          std::to_string(ctpf.elapsedTime()).c_str());
  return ret ? 0 : -1;
}

/******************************************************************************
 *
 ******************************************************************************/
bool
Scene::initPorts() {
  IMGS_TRACE_NAME(I_INIT, "Scene::initPorts");

  for (int index = 0; index < mSceneDesc.port_count; index++) {
    const PortDesc& port_desc = mSceneDesc.scene_ports[index];

    if (!port_desc.port_name || !port_desc.device_name) {
      MY_LOGF("%s: Bad port/device name", ::toString(port_desc).c_str());
      return false;
    }

    Port::Const temp {
      .name = port_desc.port_name,
      .index = port_desc.port_index,
      .type = (port_desc.input_type ? Port::PORT_IN : Port::PORT_OUT),
      .single = port_desc.single_device,
      .ctrlmeta = port_desc.ctrl_meta,
      .deviceName = port_desc.device_name,
    };
    auto port = std::make_shared<Port>(std::move(temp), mMediaDev.get());
    MY_LOGF_IF(!port, "%s: make_shared<Port>", ::toString(port_desc).c_str());

    int ret = port->init();
    if (ret) {
      MY_LOGE("%s: Port::init", ::toString(port_desc).c_str());
      return false;
    }
    addPort(port);
  }

  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool
Scene::initLinks() {
  IMGS_TRACE_NAME(I_INIT, "Scene::initLinks");
  for (int index = 0; index < mSceneDesc.link_count; index++) {
    const LinkDesc& link_desc = mSceneDesc.scene_links[index];
    bool ret = mMediaDev->enableLink(
                  true,
                  link_desc.source_name,
                  link_desc.source_index,
                  link_desc.sink_name,
                  link_desc.sink_index);
    if (!ret) {
      MY_LOGE("%s: Failed on enableLink", ::toString(link_desc).c_str());
      return false;
    }
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
int
Scene::addPort(const std::shared_ptr<Port>& port) {
  if (cc_unlikely(!port)) {
    return 0;
  }

  auto index = port->getIndex();
  auto ret = mPortMap.try_emplace(index, port);
  if (cc_unlikely(!ret.second)) {  // already existed
    MY_LOGE("Port index %#x has already existed", index);
    return -1;
  }

  if (cc_likely(mBufferMonitor)) {
    int ret = port->setMonitor(mBufferMonitor);
    if (cc_unlikely(ret)) {
      MY_LOGE("setMonitor failed for buffer_monitor:%p - %d",
              mBufferMonitor.get(), ret);
      return ret;
    }
  }

  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
Scene::queryPort(int index) const -> std::shared_ptr<Port> {
  auto it = mPortMap.find(index);
  if (cc_unlikely(it == mPortMap.end())) {
    MY_LOGE("Invalid port index: %#x", index);
    return nullptr;
  }
  return it->second;
}

/******************************************************************************
 *
 ******************************************************************************/
void
Scene::requestDone(Request* request, int portIndex[], size_t portIndexNum) {
  IMGS_TRACE_NAME(D_CB, "Scene::requestDone");
  if (cc_unlikely(request == nullptr)) {
    MY_LOGW("Bad request");
    return;
  }

  if (cc_likely(mBufferMonitor)) {
    if (cc_likely(request->getStatus() == IRequest::OK)) {
      mBufferMonitor->notifyRequestDone(
          request->getRequestFD(), portIndex, portIndexNum);
    }
  }

  mRequestDoneCount.fetch_add(1, std::memory_order_relaxed);

  if (cc_likely(mRequestDone)) {
    mRequestDone(request);
  } else {
    MY_LOGW("Bad request done callback");
    return;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
Scene::iteratePorts(std::function<bool(std::shared_ptr<IPort>)> cb) {
  for (const auto& item : mPortMap) {
    if (!cb(item.second))
      break;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto
Scene::createRequest() -> std::shared_ptr<IRequest> {
  auto r = std::make_shared<Request>(
      mMediaDev.get(),
      std::bind(&Scene::queryPort, this, std::placeholders::_1),
      std::bind(&Scene::requestDone, this, std::placeholders::_1,
                std::placeholders::_2, std::placeholders::_3));
  MY_LOGF_IF(!r, "Fail to make");
  return r;
}

/******************************************************************************
 *
 ******************************************************************************/
int
Scene::acquire() {
  IMGS_TRACE_NAME(I_INIT, "Scene::acquire");
  auto oldState = mState.exchange(State::ACQUIRED);
  MY_LOGF_IF(oldState != State::IDLE,
            "Bad state transition: %d -> ACQUIRED", oldState);
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
int
Scene::release() {
  IMGS_TRACE_NAME(I_INIT, "Scene::release");
  auto oldState = mState.exchange(State::IDLE);
  MY_LOGF_IF(oldState != State::ACQUIRED,
            "Bad state transition: %d -> IDLE", oldState);
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
int
Scene::getFormat(
    const std::shared_ptr<IPort>& port,
    PixelFormat& format) const {
  IMGS_TRACE_NAME(D_INIT, "Scene::getFormat");
  MY_LOGF_IF(!port, "port == nullptr");

  if (cc_unlikely(mState.load(std::memory_order_relaxed) != State::ACQUIRED)) {
    MY_LOGE("state %d != ACQUIRED", mState.load());
    return -1;
  }

  return port->getFormat(format);
}

/******************************************************************************
 *
 ******************************************************************************/
int
Scene::setFormat(
    const std::shared_ptr<IPort>& port,
    PixelFormat& format) {
  IMGS_TRACE_NAME(D_INIT, "Scene::setFormat");
  MY_LOGF_IF(!port, "port == nullptr");

  if (cc_unlikely(mState.load(std::memory_order_relaxed) != State::ACQUIRED)) {
    MY_LOGE("state %d != ACQUIRED", mState.load());
    return -1;
  }

  return port->setFormat(format);
}

/******************************************************************************
 *
 ******************************************************************************/
int
Scene::importBuffer(const std::shared_ptr<IPort>& port, int count) {
  IMGS_TRACE_NAME(D_INIT, "Scene::importBuffer");
  MY_LOGF_IF(!port, "port == nullptr");

  if (cc_unlikely(mState.load(std::memory_order_relaxed) != State::ACQUIRED)) {
    MY_LOGE("state %d != ACQUIRED", mState.load());
    return -1;
  }

  return port->importBuffer(count);
}

/******************************************************************************
 *
 ******************************************************************************/
int
Scene::start() {
  IMGS_TRACE_NAME(I_INIT, "Scene::start");

  std::lock_guard<std::mutex> _lOps(mStartStopOpsLock);
  MY_LOGI("+ Scene::start");
  CpuTimeProfiler ctpf(true);

  if (cc_unlikely(mState.load(std::memory_order_relaxed) != State::ACQUIRED)) {
    MY_LOGE("state %d != ACQUIRED", mState.load());
    return -1;
  }

  // Start mBufferThreadHandler
  if (mBufferMonitor) {
    auto pThread = ThreadLoopHandlerT::make();
    MY_LOGF_IF(pThread == nullptr, "ThreadLoopHandler::make");
    pThread->setThreadName(mBufferMonitor->getThreadName());
    pThread->run(mBufferMonitor);
    {
      std::lock_guard<std::mutex> _l(mBufferThreadHandlerLock);
      mBufferThreadHandler = pThread;
      pThread = nullptr;
    }
  }

  {
    getCurrentLogTime(mDebugInfo->ts[SceneDebugInfo::TS_STREAMON_START]);
    {
      auto timebomb = MAKE_TIMEBOMB_MS(VIDIOC_STRAEMON_TIMEOUT_MS,
                          "ImgsysKernel", "VIDIOC_STREAMON timed out.");
      for (auto[index, port] : mPortMap) {
        MY_LOGK("Start port: %s", port->getName().c_str());
        int res = port->start();
        if (cc_unlikely(res < 0)) {
          timebomb = nullptr;   // disable timebomb before triggering aee.
          MY_LOGE("Failed to start port: %s", port->getName().c_str());
          TRIGGER_AEE_IMGSYS_KERNEL("VIDIOC_STREAMON fail err=%d(%s) <%s>",
              res, strerror(-res), port->getName().c_str());
        }
      }
    }
    getCurrentLogTime(mDebugInfo->ts[SceneDebugInfo::TS_STREAMON_END]);
  }

  mState.store(State::STARTED, std::memory_order_relaxed);

  MY_LOGI("- Scene::start (cputime %s ns)",
          std::to_string(ctpf.elapsedTime()).c_str());
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
int
Scene::stop() {
  IMGS_TRACE_NAME(I_INIT, "Scene::stop");

  std::lock_guard<std::mutex> _lOps(mStartStopOpsLock);
  MY_LOGI("+ Scene::stop");
  CpuTimeProfiler ctpf(true);

  if (cc_unlikely(mState.load(std::memory_order_relaxed) != State::STARTED)) {
    MY_LOGE("state %d != STARTED", mState.load());
    return -1;
  }

  {
    getCurrentLogTime(mDebugInfo->ts[SceneDebugInfo::TS_STREAMOFF_START]);
    {
      auto timebomb = MAKE_TIMEBOMB_MS(VIDIOC_STRAEMOFF_TIMEOUT_MS,
                          "ImgsysKernel", "VIDIOC_STREAMOFF timed out.");
      for (auto[index, port] : mPortMap) {
        int res = port->stop();
        if (cc_unlikely(res < 0)) {
          timebomb = nullptr;   // disable timebomb before triggering aee.
          MY_LOGE("Failed to stop port: %s", port->getName().c_str());
          TRIGGER_AEE_IMGSYS_KERNEL("VIDIOC_STREAMOFF fail err=%d(%s) <%s>",
              res, strerror(-res), port->getName().c_str());
        }
      }
    }
    getCurrentLogTime(mDebugInfo->ts[SceneDebugInfo::TS_STREAMOFF_END]);
  }

  // Stop mBufferThreadHandler
  {
    auto pThread = [this]() {
      std::lock_guard<std::mutex> _l(mBufferThreadHandlerLock);
      auto temp = mBufferThreadHandler;
      mBufferThreadHandler = nullptr;
      return temp;
    }();
    if (pThread) {
      pThread->requestExitAndWait();
      pThread = nullptr;
    }
  }

  mState.store(State::ACQUIRED, std::memory_order_relaxed);

  MY_LOGI("- Scene::stop (cputime %s ns)",
          std::to_string(ctpf.elapsedTime()).c_str());
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
int
Scene::queueRequest(
    IRequest* request,
    int timeout) {
  IMGS_TRACE_NAME(D_ENQ, "Scene::queueRequest");

  MY_LOGF_IF(!request, "Bad request");

  if (cc_unlikely(mState.load(std::memory_order_relaxed) != State::STARTED)) {
    MY_LOGE("state %d != STARTED", mState.load());
    return -1;
  }

  int ret = request->queueRequest(timeout);
  if (cc_unlikely(ret)) {
    MY_LOGE("Failed to queue request: %s", request->toString().c_str());
    return ret;
  }

  mRequestQueuedCount.fetch_add(1, std::memory_order_relaxed);
  return 0;
}

};  // namespace NSImgStream
};  // namespace NSCam
