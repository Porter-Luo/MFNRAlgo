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

#define LOG_TAG "imgstream-MediaDevice"

#include "hw/imgstream/src/utils/v4l2/mc/MediaDevice.h"

#include <cstring>
#include <memory>
#include <sstream>
#include <string>
#include <utility>

#include "ImgstreamRequestTrack.h"
#include "ImgS-Aee.h"
#include "ImgS-Compiler.h"
#include "ImgS-LinuxTypes.h"
#include "ImgS-Logs.h"
#include "ImgS-LogTool.h"
#include "ImgS-MyLogs.h"
#include "ImgS-Trace.h"
#include "SystemCall.h"

/******************************************************************************
 *
 ******************************************************************************/
#define FDSAN_OWNER_TAG(tag) reinterpret_cast<uint64_t>(tag)

namespace NSCam {
namespace NSImgStream {
namespace mc {

/*
 * MediaRequest member functions
 */

/******************************************************************************
 *
 ******************************************************************************/
MediaRequest::MediaRequest(int mdevFd) :
    mName("request"),
    mRequestFD(System::AllocMediaRequest(mdevFd, FDSAN_OWNER_TAG(this))) {
  MY_LOGF_IF(mRequestFD < 0, "Bad request fd < 0");

  mDebugInfo = std::make_shared<RequestDebugInfo>();
  MY_LOGF_IF(!mDebugInfo, "std::make_shared<RequestDebugInfo>");
}

MediaRequest::~MediaRequest() {
  IMGS_TRACE_FMT_NAME(I_INIT, "MediaRequest::~MediaRequest close fd=%d",
      mRequestFD);
  if (auto m = mMonitor.lock()) {
    m->detach(this);
    m.reset();
  }
  if (cc_likely(mRequestFD != -1)) {
    System::Close(mRequestFD, FDSAN_OWNER_TAG(this));
    *const_cast<int*>(&mRequestFD) = -1;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto
MediaRequest::getDebugInfo() const -> std::shared_ptr<RequestDebugInfo> {
  return mDebugInfo;
}

/******************************************************************************
 *
 ******************************************************************************/
void
MediaRequest::setMonitor(const std::shared_ptr<IEventMonitorT>& monitor) {
  mMonitor = monitor;
  monitor->attach(this, getEventType());
}

/******************************************************************************
 *
 ******************************************************************************/
bool
MediaRequest::reinit() {
  IMGS_TRACE_NAME(D_CB, "MediaRequest::reinit");
  if (mState.load(std::memory_order_relaxed) == INITED) {
    return true;
  }
  {
    IMGS_TRACE_NAME(V_CB, "MediaRequest: MEDIA_REQUEST_IOC_REINIT");
    int ret = System::ReinitMediaRequest(mRequestFD);
    MY_LOGF_IF(ret < 0, "Failed to reinit media request: %d", ret);
  }
  mState.store(INITED, std::memory_order_relaxed);
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
int MediaRequest::queueRequest() {
  IMGS_TRACE_NAME(D_ENQ, "MediaRequest::queueRequest");
  reqtrack::enqueToSubmodule(mRequestTrack, kReqTrack_Subflow_MediaDevice);

  // [Order]
  // This request could be reused immediately during or after the callback,
  // so we have to ensure all writes to mMonitor and mState in notify thread
  // are visible in this thread.
  std::atomic_thread_fence(std::memory_order_acquire);

  auto oldState = mState.exchange(QUEUING, std::memory_order_relaxed);
  MY_LOGF_IF(oldState != INITED,
            "Bad media request state:%d -> QUEUING", oldState);
  getCurrentLogTime(getDebugInfo()->
      ts[RequestDebugInfo::TS_ENQUE_REQUEST_TO_KERNEL_START]);
  reqtrack::enqueToKernel(mRequestTrack);
  {
    int ret = System::QueueMediaRequest(mRequestFD);
    if (cc_unlikely(ret < 0)) {
      mState.store(INVALID);
      MY_LOGE("Failed to queue media request(%d): %d", mRequestFD, ret);
      return ret;
    }
  }
  reqtrack::enqueFromKernelToSubmodule(mRequestTrack,
      kReqTrack_Subflow_MediaDevice);
  getCurrentLogTime(getDebugInfo()->
      ts[RequestDebugInfo::TS_ENQUE_REQUEST_TO_KERNEL_END]);

  // Here kernel may finish processing this request once we queue it to kernel.
  // But no callback should happen since we have not attached
  // this request fd to poll.
  mState.store(QUEUED, std::memory_order_relaxed);

  // [Order]
  // Don't modify any fields of this request after this line.
  // The notify callback thread could be resumed to access it immediately
  // once we attach this request to monitor, so we have to ensure
  // all writes to mMonitor and mState are visible in notify thread.
  std::atomic_thread_fence(std::memory_order_release);

  {
    auto m = mMonitor.lock();
    MY_LOGF_IF(!m, "Bad monitor");
    m->modify(this, getEventType());
  }

  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
void MediaRequest::onEvent(const OnEvent& e) {
  IMGS_TRACE_NAME(V_CB, "MediaRequest::onNotify");


  // 1) EPOLLERR events
  if (cc_unlikely(e.events & EPOLLERR)) {
    MY_LOGE_IF(
        // skip the 1st attach without enque anything
        mState.load(std::memory_order_relaxed) != INITED,
        "EPOLLERR: fd=%d with originally-set events=%#x is reporting "
        "events=%#x with EPOLLERR.",
        mRequestFD, getEventType(), e.events);
    return;
  }

  // 2) Unwanted events
  if (cc_unlikely(!(e.events & getEventType()))) {
    MY_LOGI("Unwanted events: fd=%d events(wanted/reported)=(%#x/%#x)",
            mRequestFD, getEventType(), e.events);
    return;
  }


  getCurrentLogTime(getDebugInfo()->
      ts[RequestDebugInfo::TS_REQUEST_DONE_FROM_KERNEL]);
  reqtrack::doneFromKernelToSubmodule(mRequestTrack,
      kReqTrack_Subflow_MediaDevice);

  // [Order]
  // This notify callback thread could be resumed to access data immediately
  // once we attach this request to monitor, so we have to ensure
  // all writes to mMonitor and mState in other threads (e.g. queueRequest)
  // are visible in this thread.
  std::atomic_thread_fence(std::memory_order_acquire);

  mState.store(ON_NOTIFIED, std::memory_order_relaxed);

  {
    reinit();
  }

  // [Order]
  // Don't modify any fields of this request after the callback.
  // This request could be reused immediately during or after the callback,
  // so we have to ensure all writes to mMonitor and mState are visible
  // in queueRequest threads.
  std::atomic_thread_fence(std::memory_order_release);
  {
    MY_LOGF_IF(!mRequestDone, "No request done callback");
    IMGS_TRACE_NAME(V_CB, "MediaRequest: request done callback");
    mRequestDone();
  }
}


/*
 * MediaDevice member functions
 */

/******************************************************************************
 *
 ******************************************************************************/
void
MediaDevice::
dumpState(NSCam::IPrinter* printer, int8_t detail) const {
  printer->printFormatLine(
      "<<MediaDevice>> fd=%d \'%s\' %s",
      mFd, mDevicePath.c_str(),
      ::toString(*mDeviceInfo).c_str());
  mTopology->dumpState(printer, detail);
}

/******************************************************************************
 *
 ******************************************************************************/
MediaDevice::
~MediaDevice() {
  close();
}

MediaDevice::
MediaDevice(
    const std::string& path,
    const std::shared_ptr<MediaDeviceInfo>& info,
    const std::shared_ptr<MediaTopology>& topology) :
    mDevicePath(path),
    mDeviceInfo(info),
    mTopology(topology) {
  IMGS_TRACE_CALL(I_INIT);
  MY_LOGF_IF(path.empty(), "Bad device path");
  MY_LOGF_IF(!info, "Bad device info");
  initLinks();
}

/******************************************************************************
 *
 ******************************************************************************/
auto
MediaDevice::
getEntityDevnodePath(const std::string& entityName) const
    -> std::string {
  auto entity = mTopology->findEntity(entityName.c_str());
  return (entity != nullptr) ? entity->determineDevnodePath() : "";
}

/******************************************************************************
 *
 ******************************************************************************/
int
MediaDevice::
acquire() {
  int ret = open();
  if (cc_unlikely(ret < 0)) {
    return ret;
  }
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
void
MediaDevice::
release() {
  close();
}

/******************************************************************************
 *
 ******************************************************************************/
int
MediaDevice::open() {
  IMGS_TRACE_FMT_NAME(I_INIT, "MediaDevice::open %s", mDevicePath.c_str());
  if (mFd != -1) {
    return 0;
  }

  int ret = System::Open(mDevicePath.c_str(), O_RDWR, FDSAN_OWNER_TAG(this));
  if (cc_unlikely(ret < 0)) {
    MY_LOGE("Failed to open %s: %d", mDevicePath.c_str(), ret);
    return ret;
  }
  mFd = ret;

  return 0;
}

int
MediaDevice::close() {
  IMGS_TRACE_FMT_NAME(I_INIT, "MediaDevice::close %s fd=%d",
      mDevicePath.c_str(), mFd);
  if (cc_likely(mFd != -1)) {
    int ret = System::Close(mFd, FDSAN_OWNER_TAG(this));
    mFd = -1;
    return ret;
  }
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
void
MediaDevice::
initLinks() {
  const auto& linkDesc = mTopology->getLinkDesc();
  IMGS_TRACE_FMT_NAME(I_INIT, "MediaDevice::initLinks #%zu", linkDesc.size());
  for (const auto& desc : linkDesc) {
    mLinks.emplace(
        MediaLink::key(desc.source.index, desc.sink.index),
        MediaLink(&desc));
  }
}

bool
MediaDevice::
enableLink(
    bool enable,
    const char* sourcePadName,
    uint32_t sourcePadIndex,
    const char* sinkPadName,
    uint32_t sinkPadIndex) {
  IMGS_TRACE_NAME(V_INIT, "MediaDevice::enableLink");
  auto it = mLinks.find(MediaLink::key(sourcePadIndex, sinkPadIndex));
  if (cc_unlikely(it == mLinks.end())) {
    MY_LOGW("Not found link(%s:%u-%s:%u) to enable:%d",
        sourcePadName, sourcePadIndex, sinkPadName, sinkPadIndex, enable);
    return true;
  }

  auto& link = it->second;
  if (cc_unlikely(!link.isMutable())) {
    MY_LOGW("Link is immutable");
    return true;
  }

  {
    link.enable(enable);  // enable() before copyLinkDesc()
    struct media_link_desc desc = link.copyLinkDesc();
    int ret = System::Ioctl(mFd, MEDIA_IOC_SETUP_LINK, &desc);
    if (cc_unlikely(ret < 0)) {
      MY_LOGE("MEDIA_IOC_SETUP_LINK fail err=%d", ret);
      TRIGGER_AEE_IMGSYS_KERNEL("MEDIA_IOC_SETUP_LINK fail err=%d(%s)",
          ret, strerror(-ret));
      return false;
    }
  }

  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
MediaDevice::
makeRequest() -> std::shared_ptr<IMediaRequest> {
  auto request = std::make_shared<MediaRequest>(mFd);
  MY_LOGF_IF(!request, "make_shared<MediaRequest>");
  return request;
}


};  // namespace mc
};  // namespace NSImgStream
};  // namespace NSCam
