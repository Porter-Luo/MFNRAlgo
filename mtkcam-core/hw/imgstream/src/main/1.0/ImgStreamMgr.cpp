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
 * MediaTek Inc. (C) 2020. All rights reserved.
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

#define LOG_TAG "ImgStreamMgr"

#include "hw/imgstream/src/main/1.0/ImgStreamMgr.h"

#include <stdint.h>
#include <sched.h>
#include <sys/prctl.h>
#include <sys/resource.h>

#include <chrono>
#include <functional>
#include <future>
#include <list>
#include <map>
#include <memory>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "mtkcam-interfaces/perfCtrl/ICam3PerfCtrl.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/ndd/INdd.h"
#include "mtkcam-interfaces/utils/std/common.h"

#include "hw/CtrlMeta.h"
#include "hw/ImgS-ModuleFunc.h"
#include "kernel/BufInfo.h"

#include "imgstream-internal/custom/imgstream-custom.h"
#include "ImgstreamRequestTrack.h"
#include "ImgStream.h"
#include "ImgS-Aee.h"
#include "ImgS-Compiler.h"
#include "ImgS-Dumpstate.h"
#include "ImgS-File.h"
#include "ImgS-Logs.h"
#include "ImgS-LogTool.h"
#include "ImgS-MyLogs.h"
#include "ImgS-Printer.h"
#include "ImgS-Properties.h"
#include "ImgS-Trace.h"

DECLARE_LOG_VARIABLES(ImgStreamMgr);

/******************************************************************************
 *
 ******************************************************************************/
// Copied from mtk_header_desc.h
#define V4L2_META_FMT_MTISP_DESC      v4l2_fourcc('M', 'T', 'f', 'd')
#define V4L2_META_FMT_MTISP_SD        v4l2_fourcc('M', 'T', 'f', 's')
#define V4L2_META_FMT_MTISP_DESC_NORM v4l2_fourcc('M', 'T', 'f', 'r')
#define V4L2_META_FMT_MTISP_SDNORM    v4l2_fourcc('M', 'T', 's', 'r')

/******************************************************************************
 *
 ******************************************************************************/
static const char
kTRACETAG_InFlightRequestsCount[] = "ImgStreamMgr-#InFlightRequests";

static const size_t kCtrlMetaSizeInBytes =
    NSCam::NSImgStream::getCtrlMetaSizeInBytes();

static const uint32_t kVideoNodeIdOfTuningMetaOut =
    NSCam::NSImgStream::getVideoNodeIdOfTuningMetaOut();

/******************************************************************************
 *
 ******************************************************************************/
// expose a global symbol without static
NSCam::NSImgStream::ImgStreamMgr gImgStreamMgrInst;

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace NSImgStream {


/******************************************************************************
 *
 ******************************************************************************/
static void dumpstateImgStreamMgr(IPrinter* printer) {
  NSCam::NSImgStream::ImgStreamMgr::getInstance()->debug(printer, {});
}

/******************************************************************************
 *
 ******************************************************************************/
ImgStreamMgr* ImgStreamMgr::getInstance() {
  MY_LOGK("&gImgStreamMgrInst(%p)", &gImgStreamMgrInst);
  return &gImgStreamMgrInst;
}

/******************************************************************************
 *
 ******************************************************************************/
ImgStreamMgr::ImgStreamMgr() :
    mGlobalTimeGuard(IGlobalTimeGuard::get()),
    mUninitAsyncMode(imgs_property_get_int32(
      "persist.vendor.camera.imgstream.uninit-async", 1)),
    mDirectSyncIovaFdToKernel(imgs_property_get_bool(
      "persist.vendor.camera.imgstream.directsyncfdtokernel",
      true)),   // By default, sync to kernel without pending.
    mNeedSyncIovaFdToKernel(mDirectSyncIovaFdToKernel),
    mV4L2Mode(getSWConfigs().V4L2_MODE),
    mFrameSyncTokenMgr(IFrameSyncTokenMgr::get()) {
  imgs_dumpstate_set_dumpstate_callback(dumpstateImgStreamMgr);

  mpTuningHelper = makeTuningHelper();  // nullptr since ISP7S
  if (mpTuningHelper != nullptr) {
    mpTuningHelper->init();
  }

  if (auto pDbgMgr = NSCam::IDebuggeeManager::get()) {
    mDebuggee = std::make_shared<Debuggee>(*const_cast<ImgStreamMgr*>(this));
    if (mDebuggee)
      mDebuggee->mDebuggeeCookie = pDbgMgr->attach(mDebuggee);
  }
  {
    const char name[16] = "ImgStreamFrmDeq";
    mEventMonitor = IEpollMonitor::make(name);
    MY_LOGF_IF(!mEventMonitor, "IEpollMonitor::make");

    mThreadHandler = ThreadLoopHandler::make();
    MY_LOGF_IF(!mThreadHandler, "ThreadLoopHandler::make");
    mThreadHandler->setThreadName(name);
    mThreadHandler->run(mEventMonitor);
  }

  for (size_t mem = 0; mem < mHeaderDescBufOps.size(); mem++) {
    auto& ops = mHeaderDescBufOps[mem];
    ops = makeHeaderDescBufOps(mem);
    MY_LOGF_IF(!ops, "Fail on makeHeaderDescBufOps");
  }
  if (mV4L2Mode == V4L2_MODE_SINGLE_DEVICE) {
    for (size_t mem = 0; mem < mSinglenodeDescBufOps.size(); mem++) {
      auto& ops = mSinglenodeDescBufOps[mem];
      ops = makeSinglenodeDescBufOps(mem);
      MY_LOGF_IF(!ops, "Fail on makeSinglenodeDescBufOps");
    }
  }

  {
    mFrameCbDataMgr = IFrameCbDataMgr::make();
    MY_LOGF_IF(!mFrameCbDataMgr, "IFrameCbDataMgr::make");
  }
  {
    for (size_t memMode = 0; memMode < mVNDescBufMgr.size(); memMode++) {
      auto mgr = IVNDescBufMgr::make(std::to_string(memMode),
                    mV4L2Mode, memMode);
      MY_LOGF_IF(!mgr, "IVNDescBufMgr::make %zu", memMode);
      mVNDescBufMgr[memMode] = mgr;
    }
  }
  {
    for (size_t memMode = 0; memMode < mCtrlMetaBufMgr.size(); memMode++) {
      auto mgr = ICtrlMetaBufMgr::make(std::to_string(memMode), memMode);
      MY_LOGF_IF(!mgr, "ICtrlMetaBufMgr::make %zu", memMode);
      mCtrlMetaBufMgr[memMode] = mgr;
    }
  }

  {
    mSubdevEventHandlerMap[V4L2_EVENT_FRAME_SYNC] =
      [this](const SceneEvent& event) {
        handleEventForFrameDoneCallback(event);
      };
  }
}

ImgStreamMgr::~ImgStreamMgr() {
  {
    if (mThreadHandler) {
      mThreadHandler->requestExit();
      mThreadHandler = nullptr;
    }
    mEventMonitor = nullptr;
  }
  if (auto pDbgMgr = IDebuggeeManager::get()) {
    if (mDebuggee)
      pDbgMgr->detach(mDebuggee->mDebuggeeCookie);
    mDebuggee = nullptr;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
ImgStreamMgr::
dumpImgStreamUsers(IPrinter* printer) const {
  auto imgstreams = [this]() {
    std::vector<std::shared_ptr<ImgStream>> temp;
    const std::lock_guard<std::timed_mutex> _l(mUserMapLock);
    for (auto const& [id, users] : mUserMap) {
      for (auto const& user : users) {
        if (auto pImgStream = user.second.lock())
          temp.push_back(pImgStream);
      }
    }
    return temp;
  }();
  printer->printFormatLine("<<ImgStream Users[%zu]>>", imgstreams.size());
  for (auto& imgstream : imgstreams) {
    if (imgstream) {
      printer->printLine("");
      imgstream->dumpState(printer);
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
ImgStreamMgr::debug(
    IPrinter* printer,
    const std::vector<std::string>& options __unused) {
  printer->printFormatLine(
      "mInitCount=%d %s %s %s "
      "mUninitAsyncMode=%d(#%zu)"
      "#InFlightRequests=%d",
      mInitCount,
      toString(mInitState.load(std::memory_order_relaxed)),
      toString_MemoryMode().c_str(),
      toString_SecurityMode().c_str(),
      mUninitAsyncMode,
      mUninitFutures.size(),
      mInFlightRequestsCount.load(std::memory_order_relaxed));
  {
    std::ostringstream oss;
    {
      // std::lock_guard<std::timed_mutex> _l(mMemoryUserGroupsLock);
      // just skip lock for a fixed size array
      const auto& groups = mMemoryUserGroups;
      for (size_t f = 0; f < groups.size(); f++) {
        for (size_t m = 0; m < groups[f].size(); m++) {
          const auto& group = groups[f][m];
          oss << " [" << f << ":" << m << "]={";
          oss << " .userCount=" << group.userCount;
          oss << " }";
        }
      }
    }
    printer->printFormatLine("mMemoryUserGroups={%s }", oss.str().c_str());
  }
  mGlobalTimeGuard.dumpState(printer);
  // ImgStream Users
  {
    printer->printLine("");
    dumpImgStreamUsers(printer);
  }
  // IFrameCbDataMgr
  if (auto mgr = mFrameCbDataMgr) {
    printer->printLine("");
    mgr->dumpState(printer);
  }
  // IVNDescBufMgr
  {
    for (size_t mem = 0; mem < mVNDescBufMgr.size(); mem++) {
      auto pInstance = mVNDescBufMgr[mem];
      if (pInstance) {
        pInstance->dumpState(printer);
      }
    }
  }
  // ICtrlMetaBuf
  {
    for (size_t mem = 0; mem < mCtrlMetaBufMgr.size(); mem++) {
      auto pInstance = mCtrlMetaBufMgr[mem];
      if (pInstance) {
        pInstance->dumpState(printer);
      }
    }
  }
  // IDefaultSubDeviceProvider
  {
    IDefaultSubDeviceProvider::instance().dumpState(printer);
  }
  // SceneManager
  {
    printer->printLine("");
    mScenMgr.dumpState(printer);
  }
  // IFrameSyncTokenMgr
  {
    printer->printLine("");
    mFrameSyncTokenMgr.dumpState(printer);
  }
  // Registered Fd
  {
    printer->printLine("");
    mRegisteredFdMgr.print(printer);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto
ImgStreamMgr::acquireVNDescBuf(
    uint32_t memMode,
    std::list<VNDescBuf>& list) -> VNDescBuf* {
  auto temp = mVNDescBufMgr[memMode]->acquire();
  MY_LOGF_IF(temp.size() != 1, "#VNDescBuf:%zu!=1", temp.size());
  MY_LOGF_IF(temp.front().bufva == 0, "Bad VNDescBuf");
  //
  list.splice(list.end(), temp);  // temp becomes illegal afterwards.
  auto buf = &list.back();
  return buf;
}

void ImgStreamMgr::releaseVNDescBuf(uint32_t memMode,
    std::list<VNDescBuf>& buf) {
  auto& mgr = mVNDescBufMgr[memMode];
  mgr->release(buf);
}

/******************************************************************************
 *
 ******************************************************************************/
auto
ImgStreamMgr::acquireCtrlMetaBuf(
    uint32_t memMode,
    std::list<CtrlMetaBuf>& list) -> CtrlMetaBuf* {
  auto temp = mCtrlMetaBufMgr[memMode]->acquire();
  MY_LOGF_IF(temp.size() != 1, "#CtrlMetaBuf:%zu!=1", temp.size());
  MY_LOGF_IF(temp.front().bufva == 0, "Bad CtrlMetaBuf");
  //
  list.splice(list.end(), temp);  // temp becomes illegal afterwards.
  auto buf = &list.back();
  return buf;
}

void ImgStreamMgr::releaseCtrlMetaBuf(uint32_t memMode,
    std::list<CtrlMetaBuf>& buf) {
  auto& mgr = mCtrlMetaBufMgr[memMode];
  mgr->release(buf);
}

/******************************************************************************
 *
 ******************************************************************************/
int ImgStreamMgr::registerIovaFd(int fd) {
  IMGS_TRACE_NAME(D_FDMAP, "ImgStreamMgr::registerIovaFd");
  std::lock_guard<std::mutex> _l(mNeedSyncIovaFdToKernelLock);
  return registerIovaFdLocked(fd);
}

int ImgStreamMgr::registerIovaFdLocked(int fd) {
  if (cc_unlikely(fd < 0)) {
    MY_LOGE("fd:%d < 0", fd);
    return -1;
  }

  int result = 0;
  bool syncToKernel = mNeedSyncIovaFdToKernel.load(std::memory_order_relaxed);
  bool success = mRegisteredFdMgr.attachFd(fd, syncToKernel);
  if (success && syncToKernel) {
    result = 1;
  }
  mDaemonComm.registerBufferFd(0/*register*/, fd);
  MY_LOGI2("%s fd:%d success:%d mNeedSyncIovaFdToKernel:%d",
            __FUNCTION__, fd, success, syncToKernel);

  return result;
}

/******************************************************************************
 *
 ******************************************************************************/
int ImgStreamMgr::deregisterIovaFd(int fd) {
  IMGS_TRACE_NAME(D_FDMAP, "ImgStreamMgr::deregisterIovaFd");
  std::lock_guard<std::mutex> _l(mNeedSyncIovaFdToKernelLock);
  return deregisterIovaFdLocked(fd);
}

int ImgStreamMgr::deregisterIovaFdLocked(int fd) {
  if (cc_unlikely(fd < 0)) {
    MY_LOGE("fd:%d < 0", fd);
    return -1;
  }

  int result = 0;
  bool syncToKernel = mNeedSyncIovaFdToKernel.load(std::memory_order_relaxed);
  bool success = mRegisteredFdMgr.detachFd(fd, syncToKernel);
  if (success && syncToKernel) {
    result = 1;
  }
  mDaemonComm.registerBufferFd(1/*deregister*/, fd);
  MY_LOGI2("%s fd:%d success:%d mNeedSyncIovaFdToKernel:%d",
            __FUNCTION__, fd, success, syncToKernel);

  return result;
}

/******************************************************************************
 *
 ******************************************************************************/
void ImgStreamMgr::registerAllIovaFdToKernelLocked() {
  IMGS_TRACE_CALL(I_FDMAP);
  CpuTimeProfiler ctpf(true);

  std::unordered_set<int> fds;
  auto logPrinter = LogPrinterI(__FUNCTION__);
  logPrinter.printFormatLine("+");

  mRegisteredFdMgr.print(&logPrinter);  // dump all fd ready to sync to kernel
  mRegisteredFdMgr.accessSafely([&](auto& map){
    for (auto& [fd, record] : map) {
      fds.insert(fd);
      // record the current timestamp when sync to kernel
      getCurrentLogTime(record->tsKernel);
    }
  });

  if (!fds.empty()) {
    mSubDev->mapIOVA(fds);
  }

  logPrinter.printFormatLine("- #%zu (cputime %s ns)",
      fds.size(), std::to_string(ctpf.elapsedTime()).c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
void ImgStreamMgr::deregisterAllIovaFdToKernelLocked() {
  IMGS_TRACE_CALL(I_FDMAP);
  CpuTimeProfiler ctpf(true);

  std::unordered_set<int> fds;
  auto logPrinter = LogPrinterI(__FUNCTION__);
  logPrinter.printFormatLine("+");

  mRegisteredFdMgr.print(&logPrinter);  // dump all fd ready to unsync to kernel
  mRegisteredFdMgr.accessSafely([&](auto& map){
    for (auto& [fd, record] : map) {
      fds.insert(fd);
      // reset the timestamp, indicating unsync to kernel
      memset(&record->tsKernel, 0, sizeof(record->tsKernel));
    }
  });

  if (!fds.empty()) {
    mSubDev->unmapIOVA(fds);
  }

  logPrinter.printFormatLine("- #%zu (cputime %s ns)",
      fds.size(), std::to_string(ctpf.elapsedTime()).c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
static void convertVNDescBufToFrameBuffer(
    const VNDescBuf& descbuf,
    FrameBuffer& fb) {
  fb.planeNum = 1;
  fb.planes[0].fd      = descbuf.fd;
  fb.planes[0].offset  = descbuf.offset;
  fb.planes[0].bufsize = descbuf.bufsize;
}

/******************************************************************************
 *
 ******************************************************************************/
bool ImgStreamMgr::handleTuningHelper(
    const HandleIOPort1& arg1,
    const HandleIOPort2& arg2,
    CacheDescBufList* pDescBufMap,
    void* pTuningMeta) {
  IMGS_TRACE_CALL(V_ENQ);

  if (cc_unlikely(isPDCEnabledFromTuningMeta(pTuningMeta))) {
    uint32_t sensorDevice = 0, sensorMode = 0;
    getSensorInfoFromTuningMeta(pTuningMeta, sensorDevice, sensorMode);
    handlePDCInput(arg1, arg2, pDescBufMap, sensorDevice, sensorMode);
  }


  if (cc_unlikely(mpTuningHelper != nullptr)) {
    ITuningHelper::DoHelperParams params{
      .requestNo = arg1.pReqInfo->pParams->mRequestNo,
      .frmOwner = arg1.pReqInfo->userId.u64(),
      .frameParams = &arg2.frameParams,
      .metai = pTuningMeta,
      .dl_table = arg2.dl_table,
    };
    mpTuningHelper->doHelper(params);
  }  // if (mpTuningHelper != nullptr)


  return true;
}

bool ImgStreamMgr::handleInputPort(
    const HandleIOPort1& arg1,
    const HandleIOPort2& arg2) {
  IMGS_TRACE_FMT_NAME(V_ENQ, "%s|#%zu", __FUNCTION__,
      arg2.frameParams.mvIn.size());
  void* pBufInfo = NULL;  // struct buf_info*

  CacheDescBufList cacheDescBufMap __unused;
  for (auto const& in : arg2.frameParams.mvIn) {
    IMG_PORT PortIdx = (IMG_PORT)in.mPortIdx;

#if MTK_V4L2_MODE_SWITCH_SUPPORT
    switch (getV4L2Mode()) {
      case V4L2_MODE_DESC: {
        auto ReMapPortIdx = NSCam::NSImgStream::ImgPortMapVideoNode(PortIdx);
        VNDescBuf* pVNDescBuf = cacheDescBufMap.mVNDescList[ReMapPortIdx];
        if (pVNDescBuf == NULL) {
          pVNDescBuf = acquireVNDescBuf(arg1.pReqInfo->memMode,
                                        arg1.pReqInfo->listVNDescBuf);
          arg1.pHeaderDescBufOps->resetBuf(
                      pVNDescBuf->bufva,
                      arg1.totalFrames);
          cacheDescBufMap.mVNDescList[ReMapPortIdx] = pVNDescBuf;  // cache
        }
        pBufInfo = arg1.pHeaderDescBufOps->getBufInfo(
                      pVNDescBuf->bufva, arg2.frameIndex);
        {
          arg1.pReqInfo->request->addBuffer(ReMapPortIdx,
            [pVNDescBuf](FrameBuffer& fb) {
            convertVNDescBufToFrameBuffer(*pVNDescBuf, fb);
          });
        }
        break;
      }
      case V4L2_MODE_SINGLE_DEVICE:
      case V4L2_MODE_STANDARD:
      default:
        break;
    }
#else
    if (PortIdx == IMG_PORT_METAI) {
      uint32_t vNodeID = kVideoNodeIdOfTuningMetaOut;
      arg1.pSNDescBufOps->setDmaEnable(
                    arg1.singlenodeDescBufVa, vNodeID, arg2.frameIndex);
      auto hd = arg1.pSNDescBufOps->getHeaderDescOfTuningMeta(
                    arg1.singlenodeDescBufVa);
      arg1.pHeaderDescBufOps->setFrameNum(hd, arg1.totalFrames);
      pBufInfo = arg1.pHeaderDescBufOps->getBufInfo(hd, arg2.frameIndex);

      MY_LOGI3("tuning meta fd/offset/va(%d/%zu/0x%" PRIXPTR ")",
          in.mBuffer->getPlaneFD(0),
          in.mBuffer->getPlaneOffsetInBytes(0),
          in.mBuffer->getBufVA(0));
      if (cc_unlikely(!handleTuningHelper(
              arg1, arg2,
              &cacheDescBufMap,
              reinterpret_cast<void*>(in.mBuffer->getBufVA(0))))) {
        MY_LOGE("handleTuningHelper fail IMG_PORT=%d in Input Port", PortIdx);
        return false;
      }
    } else {
      uint32_t vNodeID = mapImgPortToVideoNodeId(PortIdx);
      arg1.pSNDescBufOps->setDmaEnable(
                    arg1.singlenodeDescBufVa, vNodeID, arg2.frameIndex);
      auto hd = arg1.pSNDescBufOps->getHeaderDescOfDma(
                    arg1.singlenodeDescBufVa, vNodeID);
      arg1.pHeaderDescBufOps->setFrameNum(hd, arg1.totalFrames);
      pBufInfo = arg1.pHeaderDescBufOps->getBufInfo(hd, arg2.frameIndex);
    }
#endif
    bool ret = convertPortInfoToBufInfo(in, pBufInfo, false,
                [&](const std::string& msg) {
                  MY_LOGE("%s, input PortIndex=%d, RequestInfo=%s",
                      msg.c_str(), PortIdx,
                      ::toString(*arg1.pReqInfo).c_str());
                });
    if (cc_unlikely(!ret)) {
      return false;
    }
    MY_LOGI3(
        "Input idx=%d oriidx=%#x frameIndex=%u "
        "RequestFD=%d cs=%#x buf_info=%s",
        (PortIdx - MTK_ISP_IMGSYS_NODE_ID_BASE), PortIdx, arg2.frameIndex,
        arg1.pReqInfo->request->getRequestFD(),
        in.mBuffer->getColorSpace(),
        toString_buf_info(pBufInfo).c_str());
  }
  return true;
}

bool ImgStreamMgr::handleOutputPort(
    const HandleIOPort1& arg1,
    const HandleIOPort2& arg2) {
  IMGS_TRACE_FMT_NAME(V_ENQ, "%s|#%zu", __FUNCTION__,
      arg2.frameParams.mvOut.size());
  void* pBufInfo = NULL;  // struct buf_info*

  CacheDescBufList cacheDescBufMap __unused;
  for (auto const& out : arg2.frameParams.mvOut) {
    IMG_PORT PortIdx = (IMG_PORT)out.mPortIdx;

#if MTK_V4L2_MODE_SWITCH_SUPPORT
    switch (getV4L2Mode()) {
      case V4L2_MODE_DESC: {
        auto ReMapPortIdx = NSCam::NSImgStream::ImgPortMapVideoNode(PortIdx);
        VNDescBuf* pVNDescBuf = cacheDescBufMap.mVNDescList[ReMapPortIdx];
        if (pVNDescBuf == NULL) {
          pVNDescBuf = acquireVNDescBuf(arg1.pReqInfo->memMode,
                                        arg1.pReqInfo->listVNDescBuf);
          arg1.pHeaderDescBufOps->resetBuf(
                      pVNDescBuf->bufva,
                      arg1.totalFrames);
          cacheDescBufMap.mVNDescList[ReMapPortIdx] = pVNDescBuf;  // cache
        }
        pBufInfo = arg1.pHeaderDescBufOps->getBufInfo(
                      pVNDescBuf->bufva,
                      arg2.frameIndex);
        {
          arg1.pReqInfo->request->addBuffer(ReMapPortIdx,
            [pVNDescBuf](FrameBuffer& fb) {
            convertVNDescBufToFrameBuffer(*pVNDescBuf, fb);
          });
        }
        break;
      }
      case V4L2_MODE_SINGLE_DEVICE:
      case V4L2_MODE_STANDARD:
      default:
        break;
    }
#else
    {
      uint32_t vNodeID = mapImgPortToVideoNodeId(PortIdx);
      arg1.pSNDescBufOps->setDmaEnable(
                    arg1.singlenodeDescBufVa, vNodeID, arg2.frameIndex);
      auto hd = arg1.pSNDescBufOps->getHeaderDescOfDma(
                    arg1.singlenodeDescBufVa, vNodeID);
      arg1.pHeaderDescBufOps->setFrameNum(hd, arg1.totalFrames);
      pBufInfo = arg1.pHeaderDescBufOps->getBufInfo(hd, arg2.frameIndex);
    }
#endif
    bool ret = convertPortInfoToBufInfo(out, pBufInfo, true,
                [&](const std::string& msg) {
                  MY_LOGE("%s, output PortIndex=%d, RequestInfo=%s",
                      msg.c_str(), PortIdx,
                      ::toString(*arg1.pReqInfo).c_str());
                });
    if (cc_unlikely(!ret)) {
      return false;
    }
    MY_LOGI3(
        "Output idx=%d oriidx=%#x frameIndex=%u "
        "RequestFD=%d cs=%#x buf_info=%s",
        (PortIdx - MTK_ISP_IMGSYS_NODE_ID_BASE), PortIdx, arg2.frameIndex,
        arg1.pReqInfo->request->getRequestFD(),
        out.mBuffer->getColorSpace(),
        toString_buf_info(pBufInfo).c_str());
  }
  return true;
}

bool ImgStreamMgr::handlePDCInput(
    const HandleIOPort1& arg1,
    const HandleIOPort2& arg2,
    CacheDescBufList* pDescBufMap __unused,
    uint32_t sensorDevice,
    uint32_t sensorMode) {
  IMGS_TRACE_CALL(V_ENQ);
  void* pBufInfo = NULL;  // struct buf_info*

  std::shared_ptr<mcam::IImageBuffer> pImgBuf =
      mpImgSensorUtil->getPDBuf(sensorDevice, sensorMode);
  if (cc_unlikely(pImgBuf == NULL)) {
    MY_LOGE(
        "PDC Enable in this frm(%d) But I can't find the responding PDC "
        "Buffer!! sensor_device:%d sensor_mode:%d",
        arg2.frameIndex, sensorDevice, sensorMode);
    return false;
  }

  IMG_PORT PortIdx = IMG_PORT_DRV_PDCBUFI;
#if MTK_V4L2_MODE_SWITCH_SUPPORT
  switch (getV4L2Mode()) {
    case V4L2_MODE_DESC: {
      VNDescBuf* pVNDescBuf = pDescBufMap->mVNDescList[PortIdx];
      if (pVNDescBuf == NULL) {
        pVNDescBuf = acquireVNDescBuf(arg1.pReqInfo->memMode,
                                      arg1.pReqInfo->listVNDescBuf);
        arg1.pHeaderDescBufOps->resetBuf(
            pVNDescBuf->bufva, arg1.totalFrames);
        pDescBufMap->mVNDescList[PortIdx] = pVNDescBuf;  // cache
      }
      pBufInfo = arg1.pHeaderDescBufOps->getBufInfo(
                    pVNDescBuf->bufva, arg2.frameIndex);
      {
        arg1.pReqInfo->request->addBuffer(IMG_PORT_DRV_PDCBUFI,
          [pVNDescBuf](FrameBuffer& fb) {
          convertVNDescBufToFrameBuffer(*pVNDescBuf, fb);
        });
      }
      break;
    }
    case V4L2_MODE_SINGLE_DEVICE:
    case V4L2_MODE_STANDARD:
    default:
      break;
  }
#else
  uint32_t vNodeID = mapImgPortToVideoNodeId(PortIdx);
  arg1.pSNDescBufOps->setDmaEnable(
                  arg1.singlenodeDescBufVa, vNodeID, arg2.frameIndex);
  {
    auto hd = arg1.pSNDescBufOps->getHeaderDescOfDma(
                  arg1.singlenodeDescBufVa, vNodeID);
    arg1.pHeaderDescBufOps->resetBuf(hd, arg1.totalFrames);
    pBufInfo = arg1.pHeaderDescBufOps->getBufInfo(hd, arg2.frameIndex);
  }
#endif
  convertPDCInputToBufInfo(pImgBuf, pBufInfo, [](const std::string&){});
  MY_LOGI3(
      "Input idx=%d oriidx=%#x frameIndex=%u "
      "RequestFD=%d buf_info=%s",
      (PortIdx - MTK_ISP_IMGSYS_NODE_ID_BASE), PortIdx, arg2.frameIndex,
      arg1.pReqInfo->request->getRequestFD(),
      toString_buf_info(pBufInfo).c_str());
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
void ImgStreamMgr::onRequestEnqueued() {
  mInFlightRequestsCount.fetch_add(1, std::memory_order_relaxed);
  IMGS_TRACE_INT(ImgStreamMgr_InFlightRequests,
      kTRACETAG_InFlightRequestsCount,
      mInFlightRequestsCount.load(std::memory_order_relaxed));
}

void ImgStreamMgr::onRequestDone() {
  mInFlightRequestsCount.fetch_sub(1, std::memory_order_relaxed);
  IMGS_TRACE_INT(ImgStreamMgr_InFlightRequests,
      kTRACETAG_InFlightRequestsCount,
      mInFlightRequestsCount.load(std::memory_order_relaxed));
}

/******************************************************************************
 *
 ******************************************************************************/
bool ImgStreamMgr::enque(const EnqueParams0& arg0, RequestInfo* pReqInfo) {
  IMGS_TRACE_NAME(D_ENQ, "ImgStreamMgr::enque");
  reqtrack::enqueToSubmodule(pReqInfo->pTrack, kReqTrack_Subflow_ImgStreamMgr);
  onRequestEnqueued();

  uint64_t singlenodeDescBufVa = 0;   // VA of struct singlenode_desc[_norm]
  uint64_t ctrlmetaHeaderDesc = 0;    // VA of struct header_desc[_norm]
  uint64_t ctrlmetaFromUserHeaderDesc = 0;  // VA of ctrl_meta_from_user

  VNDescBuf* pVNDescBuf = NULL;
  VNDescBuf* pCMDescBuf = NULL;  // V4L2_MODE_DESC

  auto pParams = pReqInfo->pParams;
  const uint32_t TotalFrm = pParams->mvFrameParams.size();

  // ctrlmeta = ctrlmetaBase + ctrlmetaOffset, of struct ctrl_meta_t*
  uint32_t  ctrlmetaOffset = 0;
  void*     ctrlmetaBase = reinterpret_cast<void*>(pReqInfo->pCMBuf->bufva);
  void*     ctrlmeta = ctrlmetaBase;

#if MTK_V4L2_MODE_SWITCH_SUPPORT
  switch (getV4L2Mode()) {
    case V4L2_MODE_DESC: {
      {
        pCMDescBuf = acquireVNDescBuf(
                        pReqInfo->memMode,
                        pReqInfo->listVNDescBuf);
        ctrlmetaHeaderDesc = pCMDescBuf->bufva;
        arg0.pHeaderDescBufOps->resetBuf(ctrlmetaHeaderDesc, TotalFrm);
      }
      {
        auto temp = acquireVNDescBuf(
                        pReqInfo->memMode,
                        pReqInfo->listVNDescBuf);
        ctrlmetaFromUserHeaderDesc = temp->bufva;
        arg0.pHeaderDescBufOps->resetBuf(ctrlmetaFromUserHeaderDesc, TotalFrm);
      }
      break;
    }
    case V4L2_MODE_SINGLE_DEVICE:
    case V4L2_MODE_STANDARD:
    default:
      break;
  }
#else   // MTK_V4L2_MODE_SWITCH_SUPPORT
      // It has been prepared at ImgStream.
      MY_LOGF_IF(pReqInfo->listVNDescBuf.size() != 1, "#listVNDescBuf:%zu != 1",
                 pReqInfo->listVNDescBuf.size());
      pVNDescBuf = &pReqInfo->listVNDescBuf.front();
      singlenodeDescBufVa = pVNDescBuf->bufva;
      ctrlmetaHeaderDesc =
          arg0.pSNDescBufOps->getHeaderDescOfCtrlMeta(
              singlenodeDescBufVa);
      ctrlmetaFromUserHeaderDesc =
          arg0.pSNDescBufOps->getHeaderDescOfCtrlMetaFromUser(
              singlenodeDescBufVa);
      if (pReqInfo->memMode == MEMORY_MODE_NORMAL) {
        pReqInfo->request->addBuffer(IMG_PORT_DRV_SIGDEV_NORMI,
            [pVNDescBuf](FrameBuffer& fb) {
              convertVNDescBufToFrameBuffer(*pVNDescBuf, fb);
            });
      } else {
        pReqInfo->request->addBuffer(IMG_PORT_DRV_SINGLEDEVICEI,
            [pVNDescBuf](FrameBuffer& fb) {
              convertVNDescBufToFrameBuffer(*pVNDescBuf, fb);
            });
      }
#endif    // MTK_V4L2_MODE_SWITCH_SUPPORT

  const HandleIOPort1 paramsHandleIOPort1{
    .singlenodeDescBufVa    = singlenodeDescBufVa,
    .pHeaderDescBufOps      = arg0.pHeaderDescBufOps,
    .pSNDescBufOps          = arg0.pSNDescBufOps,
    .pReqInfo               = pReqInfo,
    .totalFrames            = TotalFrm,
  };

  for (uint32_t i = 0; i < pParams->mvFrameParams.size(); i++) {
    const auto& frame = pParams->mvFrameParams[i];
    NSCam::NSApuDcUtil::AlgoInfo* pApuAlgoInfo = NULL;
    bool ret;

    ret = (!frame.mvIn.empty() && !frame.mvOut.empty());
    if (cc_unlikely(!ret)) {
      MY_LOGE("frame %u has empty #in=%zu or #out=%zu. RequestInfo=%s",
              i, frame.mvIn.size(), frame.mvOut.size(),
              ::toString(*pReqInfo).c_str());
      return false;
    }

    // Record every frame whether have frame callback function .
    if (frame.mpfnCallback != NULL) {
      mFrameCbDataMgr->add(pReqInfo, i);
    }
    if (frame.mDCinfo.mtoken !=
        -1) {  // it represensts this frame have apu-xtraw
      pApuAlgoInfo = NSCam::NSApuDcUtil::IApuDcUtil::GetApuAlgoInfo(
          frame.mDCinfo.mtoken);
    }

    // Direct Link Table Update
    {
      ret = updateDirectLinkTable(
            UpdateDirectLinkTableParams{
              .dl_table     = NSCam::NSImgStream::getCtrlMetaDlTable(ctrlmeta),
              .frameParams  = frame,
              .frameIndex   = i,
              .pApuAlgoInfo = pApuAlgoInfo,
              .isDeviceTuningEnabled  = mIsOnDeviceTuningEnabled,
          });
      if (cc_unlikely(!ret)) {
        return false;
      }
    }
    {
      const HandleIOPort2 params2{
        .frameParams        = frame,
        .frameIndex         = i,
        .dl_table           = NSCam::NSImgStream::getCtrlMetaDlTable(ctrlmeta),
      };
      if (cc_unlikely(!handleInputPort(paramsHandleIOPort1, params2)))
        return false;
      if (cc_unlikely(!handleOutputPort(paramsHandleIOPort1, params2)))
        return false;
    }
    // Handle Per frame control meta from user
    {
      const HandleCtrlmetaFromUserParams params{
        .imgbuf         = frame.mCtrlMeta.get(),
        .pBufInfo       = arg0.pHeaderDescBufOps->getBufInfo(
                              ctrlmetaFromUserHeaderDesc, i),
      };
      handleCtrlmetaFromUser(params);
    }
    // Handle Per frame control meta
    {
      const HandleCtrlmetaParams params{
        .params = {
          .pCtrlMeta              = ctrlmeta,
          .frameParams            = frame,
          .frameIndex             = i,
          .totalFrames            = TotalFrm,
          .pReqInfo               = pReqInfo,
          .pUserParam             = arg0.pInitParam,
          .userid                 = arg0.userId,
          .imgstm_inst_value      = arg0.instance,
          .pApuAlgoInf            = pApuAlgoInfo,
        },
        .v4l2ModeSel            = getV4L2Mode(),
        .ctrlmetaOffset         = ctrlmetaOffset,
        .pCMDescBuf             = pCMDescBuf,
        .pBufInfo               = arg0.pHeaderDescBufOps->getBufInfo(
                                      ctrlmetaHeaderDesc, i),
      };
      bool ret = handleCtrlmeta(params);
      if (cc_unlikely(!ret))
        return false;
    }

    // move to next struct ctrl_meta_t*
    ctrlmetaOffset = ctrlmetaOffset + kCtrlMetaSizeInBytes;
    ctrlmeta = static_cast<uint8_t*>(ctrlmetaBase) + ctrlmetaOffset;
  }

  {
    std::string msg1, msg2;
    if (cc_unlikely(!isMipsInstrumentationEnabled())) {
      // Some fields may be illegal after enquing to kernel/daemon (due to
      // async request done callback), so we have to record them firstly.
      {
        const auto& o = *pReqInfo;
        std::stringstream oss;
        oss << '{'
            << ' ' << std::left << std::setw(8) << o.userId.c_str()
            << " .tid=" << o.tid << ',' << o.tidPoll;
        // oss << " .done=" << o.done;
        if (auto m = static_cast<uint32_t>(o.memMode)) {
          oss << " .memMode=" << m;
        }
        if (auto p = o.pTrack) {
          oss << " .track=" << std::hex << *p;
        }
        // if (auto p = o.request) {
        //   oss << " .request=" << p->toString();
        // }
        oss << " }";
        msg1 = oss.str();
      }
      {
        std::stringstream oss;
        if (auto p = pReqInfo->pParams) {
          oss << " ImgParams=" << ::toString(*p);
        }
        if (auto p = pVNDescBuf) {
          oss << " VNDescBuf=" << ::toString(*p);
        }
        if (auto p = pReqInfo->pCMBuf) {
          oss << " CtrlMetaBuf=" << ::toString(*p);
        }
        oss << " this=" << std::hex << arg0.instance;
        msg2 = oss.str();
      }
    }

    TimeProfiler tpf;

    // Queue Request
    auto queueRequestTo = [&](
        auto timeoutNS, const char* title,
        std::function<void(void)> queueRequestToXXX) {
      TimeProfiler tpf;
      queueRequestToXXX();
      auto durationNS = tpf.elapsedTime();
      if (cc_unlikely(durationNS >= timeoutNS)) {
        MY_LOGW("[%s] It takes %s ns for %s",
                title, std::to_string(durationNS).c_str(),
                pReqInfo->request->toString().c_str());
      }
    };

    queueRequestTo(
      QUEUE_REQUEST_TO_KERNEL_TIMEOUT_NS, "Queue request to kernel",
      [&]() {
        reqtrack::enqueToSubmodule(pReqInfo->pTrack,
              kReqTrack_Subflow_Scene);
        mScene->queueRequest(pReqInfo->request.get(), -1);
        reqtrack::enqueToSubmodule(pReqInfo->pTrack,
              kReqTrack_Subflow_ImgStreamMgr);
      });

    queueRequestTo(
      QUEUE_REQUEST_TO_DAEMON_TIMEOUT_NS, "Queue request to daemon",
      [&]() {
        mDaemonComm.queueRequest(pReqInfo, pVNDescBuf);
      });

    if (cc_unlikely(!msg1.empty())) {
      MY_LOGK("Queue Request End(%sus) %s .request=%s %s",
              std::to_string(tpf.elapsedTime() / 1000).c_str(),
              msg1.c_str(),
              pReqInfo->request->toString().c_str(),
              msg2.c_str());
    }
  }
  return true;
}

#define ALIGN(x, alignment) (((x) + ((alignment)-1)) & ~((alignment)-1))

int GetCompressionRate(const PortInfo& out, NSCam::EImageFormat& Imgfmt) {
  int32_t w = out.mBuffer->getImgSize().w;
  int32_t h = out.mBuffer->getImgSize().h;
  int32_t bpp = 0;
  const int32_t align = 64;

  int32_t bitStreamSize[2] = {0, 0};
  int32_t bitStreamOffset[2] = {0, 0};

  int32_t tableSize[2] = {0, 0};
  int32_t tableOffset[2] = {0, 0};

  switch (Imgfmt) {
    // 32bit is one unit of length table
    case eImgFmt_UFBC_NV12:
      bpp = 8;
      break;

    case eImgFmt_UFBC_YUV_P010:
      bpp = 10;
      break;

    case eImgFmt_UFBC_YUV_P012:
      bpp = 12;
      break;
    default:
      break;
  }

  bitStreamSize[0] = ALIGN(w, align) * h * bpp / 8;
  bitStreamOffset[0] = 4096;

  bitStreamSize[1] = ALIGN(w, align) * h * bpp / 8 / 2;
  bitStreamOffset[1] = bitStreamOffset[0] + bitStreamSize[0];

  tableSize[0] = ((w + align - 1) / align) * h;
  tableOffset[0] = bitStreamOffset[1] + bitStreamSize[1];
  tableSize[1] = ((w + align - 1) / align) * h / 2;
  tableOffset[1] = tableOffset[0] + tableSize[0];

  int Rem = w % 64;
  char* pBuf = NULL;
  char* pYTable = NULL;
  char* pUVTable = NULL;
  int ausize = w / 64;
  if (Rem != 0) {
    ausize += 1;
  }
  int lengthtablesize = ausize * h;
  unsigned int CompressionDataAmount = 0;
  unsigned int OriginalDataAmount = 0;
  if (out.mBuffer->getPlaneCount() <= 0) {
    MY_LOGE("getPlaneCount of DMA(%d) is zero\n", out.mPortIdx);
    return 0;
  } else {
    pBuf = reinterpret_cast<char*>(out.mBuffer->getBufVA(0));
    if (pBuf == NULL) {
      MY_LOGE("Buffer of DMA(%d) is NULL\n", out.mPortIdx);
      return 0;
    }
  }
  pYTable = pBuf + tableOffset[0];
  pUVTable = pBuf + tableOffset[1];
  for (int i = 0; i < lengthtablesize; i++) {
    CompressionDataAmount += pYTable[i];
  }
  for (int i = 0; i < lengthtablesize / 2; i++) {
    CompressionDataAmount += pUVTable[i];
  }

  // 32bit is one unit of length table
  OriginalDataAmount = ausize * h * (64 * bpp / 32);
  MY_LOGK(
      "w(%d), h(%d), lengthtablesize(%d), ausize(%d), bpp(%d), Imgfmt(%x), "
      "CompressionDataAmount(%d), OriginalDataAmount(%d) CompressionRate(%f), "
      "CompressionRate(%d)\n",
      w, h, lengthtablesize, ausize, bpp, Imgfmt, CompressionDataAmount,
      OriginalDataAmount,
      (static_cast<float>(CompressionDataAmount) /
       static_cast<float>(OriginalDataAmount)),
      static_cast<int>((CompressionDataAmount * 100.0f / OriginalDataAmount)));

  return (CompressionDataAmount * 100.0f / OriginalDataAmount);
}

bool ImgStreamMgr::OutputCompressionRate(RequestInfo* pReqInfo) {
  IMG_PORT PortIdx;
  NSCam::EImageFormat Imgfmt;
  int CompressionRate = 0;
  std::ostringstream oss;
  bool bFound = false;

  if (pReqInfo != NULL) {
    for (auto& pFrmParam : pReqInfo->pParams->mvFrameParams) {
      for (auto& out : pFrmParam.mvOut) {
        PortIdx = (IMG_PORT)out.mPortIdx;
        switch (PortIdx) {
          case IMG_PORT_TYUVO:
          case IMG_PORT_IMG4O:
          case IMG_PORT_IMG3O: {
            Imgfmt = (NSCam::EImageFormat)out.mBuffer->getImgFormat();
            switch (Imgfmt) {
              case eImgFmt_UFBC_NV12:
              case eImgFmt_UFBC_YUV_P010:
              case eImgFmt_UFBC_YUV_P012:
                CompressionRate = GetCompressionRate(out, Imgfmt);
                oss << "CompressionRate of DMA PortIdx["
                    << (PortIdx - MTK_ISP_IMGSYS_NODE_ID_BASE)
                    << "] = " << CompressionRate << " ";
                bFound = true;
                break;
              default:
                break;
            }
            break;
          }
          default:
            break;
        }
      }
    }
    if (bFound) {
      MY_LOGK("%s", oss.str().c_str());
    }
  } else {
    MY_LOGE("pReqInfo is NULL!!\n");
  }
  return true;
}

void ImgStreamMgr::notifyTimeout() {
  mDaemonComm.notifyTimeout();
}

/******************************************************************************
 *
 ******************************************************************************/
auto
ImgStreamMgr::toString_MemoryMode() const -> std::string {
  std::ostringstream oss;
  oss << "MemoryMode={"
      << "init=" << mMemoryMode.load(std::memory_order_relaxed)
      << "(" << convertToFormattedLogTime(mMemoryMode_LastChangedTS) << ")}";
  return oss.str();
}

/******************************************************************************
 *
 ******************************************************************************/
void
ImgStreamMgr::setMemoryMode(uint32_t newMemMode) {
  getCurrentLogTime(mMemoryMode_LastChangedTS);
  auto oldMemMode = mMemoryMode.exchange(newMemMode);

  std::ostringstream oss;
  oss << "MemoryMode:" << oldMemMode << "->" << newMemMode
      << ", mInitCount:" << mInitCount;
  if (mInitCount != 0) {
    oss << " != 0(expected)"
        << ", MemoryMode:" << mMemoryMode.load();
  }
  MY_LOGI("%s", oss.str().c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
auto
ImgStreamMgr::toString_SecurityMode() const -> std::string {
  std::ostringstream oss;
  oss << "SecurityMode={"
      << mSecurityMode.load(std::memory_order_relaxed)
      << "(" << convertToFormattedLogTime(mSecurityModeTS) << ")}";
  return oss.str();
}

/******************************************************************************
 *
 ******************************************************************************/
void
ImgStreamMgr::setSecurityMode(uint32_t newMode) {
  getCurrentLogTime(mSecurityModeTS);
  auto oldMode = mSecurityMode.exchange(newMode);

  std::ostringstream oss;
  oss << "SecurityMode:" << oldMode << "->" << newMode
      << ", mInitCount:" << mInitCount;
  if (mInitCount != 0) {
    oss << " != 0(expected)";
  }
  MY_LOGI("%s", oss.str().c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
bool
ImgStreamMgr::init(
    const EIGHTCC& userid,
    const std::shared_ptr<ImgStream>& pImgStream,
    const ImgInitParam& rUserParam,
    MEMORY_MODE& memMode) {
  bool ret = false;

  std::lock_guard<std::mutex> _l(mInitOpsLock);

  IMGS_TRACE_FMT_NAME(I_INIT,
      "ImgStreamMgr::init mInitCount:%d %s", mInitCount, userid.c_str());

  SCOPED_CALLBACK([&, this](char where) {
    IMGS_LOGI(
        "[ImgStreamMgr::init] %c"
        " mInitCount=%d userid=%" PRIx64 "(%s)",
        where,
        mInitCount, userid.u64(), userid.c_str());
  });

  {
    attachUser(userid, pImgStream);
    mInitCount++;
    CAM_TRACE_INT("ImgStreamMgr::InitCount", mInitCount);
  }

  if (mInitCount > 1) {
    // the n-th init
    memMode = static_cast<MEMORY_MODE>(mMemoryMode.load());  // out
    attachMemoryUser(memMode, rUserParam);
    ret = initN(userid, memMode, rUserParam);
  } else {
    // the first init
    waitUninit0Done();
    memMode = static_cast<MEMORY_MODE>(mMemoryMode.load());  // out

    uint32_t securityTag = mSecurityMode.load();
    if (0 == securityTag && 0 != rUserParam.mSecTag) {
      MY_LOGW("Why mSecurityMode==0 but the 1st ImgInitParam::mSecTag(%u)!=0",
              rUserParam.mSecTag);
      // securityTag = rUserParam.mSecTag;
    }

    attachMemoryUser(memMode, rUserParam);
    ret = init0(Init0Params{
        .memMode = memMode,
        .initDLWKBuf = rUserParam.mInitDLWKBuf,
        .securityTag = securityTag,
        });
  }

  ret = ret &&
        initEverytimeAfterStreamOn(userid, memMode, rUserParam);
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
bool
ImgStreamMgr::init0(const Init0Params& params) {
  const std::string atraceName(
      std::string("ImgStreamMgr::init0")
      + " memMode=" + std::to_string(params.memMode));
  CAM_TRACE_ASYNC_BEGIN(atraceName.c_str(), 0);
  mInitState = InitState::kInitInProgress;

  bool ret = true;
  auto doInit = [this](
      const Init0Params& params,
      const std::string& atraceName) {
    bool ret = init0Main(params);
    if (!mDirectSyncIovaFdToKernel && cc_likely(ret)) {
      std::lock_guard<std::mutex> _l(mNeedSyncIovaFdToKernelLock);
      mNeedSyncIovaFdToKernel = true;
      registerAllIovaFdToKernelLocked();
    }

    mInitState = InitState::kInit;
    CAM_TRACE_ASYNC_END(atraceName.c_str(), 0);
    return ret;
  };

  {
    // Boost this thread's policy/priority.
    int oldPolicy = 0, oldPriority = 0;
    NSCam::Utils::getThreadPriority(oldPolicy, oldPriority);
    if (oldPolicy == SCHED_OTHER) {
      int newPolicy = SCHED_OTHER, newPriority = -20;
#if 1
      newPolicy =
          imgs_property_get_int32(
              "persist.vendor.camera.imgstream.init.threadpolicy",
              SCHED_FIFO);
      newPriority =
          imgs_property_get_int32(
              "persist.vendor.camera.imgstream.init.threadpriority",
              sched_get_priority_min(SCHED_FIFO));
#endif
      // definitions: SCHED_OTHER=0, SCHED_FIFO=1
      MY_LOGK("Boost policy/priority from %d/%d to %d/%d",
              oldPolicy, oldPriority, newPolicy, newPriority);
      NSCam::Utils::setThreadPriority(newPolicy, newPriority);
    }

    ret = doInit(params, atraceName);

    // Restore to the original policy/priority.
    NSCam::Utils::setThreadPriority(oldPolicy, oldPriority);
  }

  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
bool
ImgStreamMgr::initN(
    const EIGHTCC& userid __unused,
    uint32_t memMode __unused,
    const ImgInitParam& rUserParam __unused) {
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool
ImgStreamMgr::init0Main(const Init0Params& params) {
  MEMORY_MODE memMode = params.memMode;
  IMGS_TRACE_FMT_NAME(I_INIT, "ImgStreamMgr::init0Main memMode:%d", memMode);
  MY_LOGI("+");
  CpuTimeProfiler ctpf(true);

  mSubDev = IDefaultSubDeviceProvider::instance().acquire(mEccID);
  MY_LOGF_IF(!mSubDev, "Bad mSubDev");

  mIsOnDeviceTuningEnabled = imgs_property_get_int32(
      "vendor.debug.odt.enable", 0);

  if (cc_unlikely(mScenMgr.init() != 0)) {
    MY_LOGE("Pipe manager init failed !!");
    return false;
  }
  {
    MY_LOGF_IF(getSWConfigs().scenes.empty(), "Empty scenes");
    auto const& name = *getSWConfigs().scenes.begin();
    mScene = mScenMgr.getScene(name);
    MY_LOGF_IF(!mScene, "%s: Bad scene", name.c_str());
  }

  startMonitorSubdevEvent();

  {
    // Get Maximum Sensor Widht and Height by Project
    auto maxSize = NSCam::DipUtils::getMaxSensorSize();
    init_info info;
    [&](auto& info) {
      info.sensor.full_wd = maxSize.w;
      info.sensor.full_ht = maxSize.h;
      info.sec_tag = params.securityTag;
      if constexpr (sizeof(init_info) >
                    sizeof(init_info::sensor) + sizeof(init_info::sec_tag)) {
        info.is_smvr = memMode;
      }
    }(info);
    mSubDev->setInitInfo(&info);
    MY_LOGK("Maximum Sensor Size:%dx%d SecTag:%d",
            maxSize.w, maxSize.h, info.sec_tag);
  }
  {
    mScene->acquire();
    MY_LOGK("getNumOfPorts #%zu +", mScene->getNumOfPorts());
    mScene->iteratePorts([this](auto port){
      IMGS_TRACE_NAME(I_INIT, port->getName().c_str());

      int res;
      PixelFormat format;
      res = mScene->getFormat(port, format);
      if (cc_unlikely(res != 0)) {
        MY_LOGF("Port %s: getFormat", port->getName().c_str());
        return false;
      }

      format.width = 640;
      format.height = 480;
      if (port->isSingleDevice()) {
        // Batch Mode format
        if (port->getIndex() == NSCam::NSImgStream::IMG_PORT_DRV_SIGDEV_NORMI) {
          format.fourCC = V4L2_META_FMT_MTISP_SDNORM;
        } else {
          format.fourCC = V4L2_META_FMT_MTISP_SD;
        }
      } else {
        // Desc format
        format.fourCC = V4L2_META_FMT_MTISP_DESC;
      }

      res = mScene->setFormat(port, format);
      MY_LOGF_IF(res, "Port %s: setFormat", port->getName().c_str());
      MY_LOGI1("Port %s: setFormat", port->getName().c_str());

      res = mScene->importBuffer(port, getSWConfigs().V4L2_BUFFER_SIZE);
      MY_LOGF_IF(res, "Port %s: importBuffer", port->getName().c_str());
      MY_LOGI1("Port %s: importBuffer", port->getName().c_str());
      return true;
    });

    mScene->setRequestDoneCallback(
        [this] (auto _1) {
          onRequestDone();
          ImgStream::handleIRequestDone(_1);
        });

    MY_LOGK("Scene init done");
  }
  {
    mFrameSyncTokenMgr.init();
    mFrameCbDataMgr->init();
  }
  {
    mpImgSensorUtil = ImgSensorUtil::createInstance();
    bool ret = mpImgSensorUtil->init();
    MY_LOGF_IF(!ret, "ImgSensorUtil init fail");
    MY_LOGK("ImgSensorUtil init done");
  }
  {
    int res = mScene->start();
    MY_LOGF_IF(res, "Scene start failed");
  }

  MY_LOGI("- (cputime %s ns)", std::to_string(ctpf.elapsedTime()).c_str());
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool
ImgStreamMgr::uninit(
    const EIGHTCC& userid,
    ImgStream* pImgStream,
    MEMORY_MODE memMode,
    const ImgInitParam& rUserParam,
    uint64_t insmgr_value) {
  std::lock_guard<std::mutex> _l(mInitOpsLock);

  IMGS_TRACE_FMT_NAME(I_INIT,
      "ImgStreamMgr::uninit mInitCount:%d %s", mInitCount, userid.c_str());

  SCOPED_CALLBACK([&, this](char where) {
    IMGS_LOGI(
        "[ImgStreamMgr::uninit] %c"
        " mInitCount=%d userid=%" PRIx64 "(%s)"
        " mUninitAsyncMode=%d inst=%" PRIx64,
        where,
        mInitCount, userid.u64(), userid.c_str(),
        mUninitAsyncMode, insmgr_value);
  });

  MY_LOGI("%s", mRegisteredFdMgr.toString().c_str());

  {
    detachUser(userid, pImgStream);
    MY_LOGF_IF(mInitCount == 0, "mInitCount == 0 before uninit?");
    mInitCount--;
    CAM_TRACE_INT("ImgStreamMgr::InitCount", mInitCount);
  }

  uninitEverytimeBeforeStreamOff(userid, memMode, insmgr_value, rUserParam);

  if (mInitCount > 0) {
    // the n-th uninit
    detachMemoryUser(memMode, rUserParam);
    uninitN(userid, memMode, insmgr_value, rUserParam);
  } else {
    // the last uninit
    // reset the following data members.
    mSecurityMode.store(0);
    detachMemoryUser(memMode, rUserParam);
    uninit0(Uninit0Params{
        .memMode = memMode,
        .initDLWKBuf = rUserParam.mInitDLWKBuf,
        });
  }

  if ((memMode == MEMORY_MODE_SMVR) &&
      ((mMemoryUserGroups[0][MEMORY_MODE_SMVR].
                      userCount.load(std::memory_order_relaxed) +
        mMemoryUserGroups[1][MEMORY_MODE_SMVR].
                      userCount.load(std::memory_order_relaxed)) == 0)) {
    mMemoryMode.store(MEMORY_MODE_NORMAL);
  }

  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
void
ImgStreamMgr::waitUninit0Done() {
  decltype(mUninitFutures) futures;
  {
    std::lock_guard<std::mutex> _l(mUninitFuturesLock);
    futures.swap(mUninitFutures);
  }

  auto msg(std::string(__FUNCTION__) + " #" + std::to_string(futures.size()));

  IMGS_TRACE_NAME(I_INIT, msg.c_str());
  SCOPED_CALLBACK([&](char where) {
    IMGS_LOGI("%c %s", where, msg.c_str());
  });

  for (size_t i = 0; i < futures.size(); i++) {
    futures[i].wait();
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
ImgStreamMgr::uninit0(const Uninit0Params& params) {
  const std::string atraceName(
      std::string("ImgStreamMgr::uninit0")
      + " memMode=" + std::to_string(params.memMode));
  CAM_TRACE_ASYNC_BEGIN(atraceName.c_str(), 0);
  mInitState = InitState::kUninitInProgress;

  if (!mDirectSyncIovaFdToKernel) {
    std::lock_guard<std::mutex> _l(mNeedSyncIovaFdToKernelLock);
    deregisterAllIovaFdToKernelLocked();
    mNeedSyncIovaFdToKernel = false;
  }

  auto doUninit = [this](
      const Uninit0Params& params,
      const std::string& atraceName) {
    uninit0Main(params);

    mInitState = InitState::kUninit;
    CAM_TRACE_ASYNC_END(atraceName.c_str(), 0);
  };

  if (mUninitAsyncMode == 0) {
    doUninit(params, atraceName);
  } else {
    std::lock_guard<std::mutex> _l(mUninitFuturesLock);
    mUninitFutures.push_back(
      std::async(std::launch::async,
        [=/*copy*/]() {
          const char threadName[] = "ImgSM:uninit";  // up to 16 char in linux
          int res = ::prctl(PR_SET_NAME, threadName, 0, 0, 0);
          MY_LOGW_IF(res < 0, "PR_SET_NAME errno:%d", errno);
          // do one-time customization initializations.
          customizeThreadReadyToRun(threadName, strlen(threadName));

          doUninit(params, atraceName);
        }));
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool
ImgStreamMgr::uninitN(
    const EIGHTCC& userid __unused,
    uint32_t memMode __unused,
    uint64_t insmgr_value __unused,
    const ImgInitParam& rUserParam __unused) {
  {
    if (mUserMapCount.load(std::memory_order_relaxed) > 0) {
      std::ostringstream oss;
      oss << "ImgStream Users["
          << mUserMapCount.load(std::memory_order_relaxed) << "]=";
      {
        std::lock_guard<std::timed_mutex> _l(mUserMapLock);
        for (auto const& users : mUserMap) {
          auto size = users.second.size();
          if (size > 0) {
            oss << ' ' << users.first.c_str();
            if (size > 1) {
              oss << "(x" << size << ')';
            }
          }
        }
      }
      MY_LOGK("%s", oss.str().c_str());
    }
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool
ImgStreamMgr::uninit0Main(const Uninit0Params& params) {
  const uint32_t memMode = params.memMode;
  IMGS_TRACE_FMT_NAME(I_INIT, "ImgStreamMgr::uninit0Main memMode:%d", memMode);
  MY_LOGI("+");
  CpuTimeProfiler ctpf(true);
  {
    bool ret = stopMonitorSubdevEvent();
    if (cc_unlikely(!ret))
      return false;
  }
  {
    IDefaultSubDeviceProvider::instance().release(mEccID, mSubDev);
  }
  {
    mScene->stop();
    mScene->release();
    mScenMgr.uninit();
    mFrameCbDataMgr->deinit();
    mFrameSyncTokenMgr.deinit();
    mpImgSensorUtil->uninit();
  }
  MY_LOGI("- (cputime %s ns)", std::to_string(ctpf.elapsedTime()).c_str());
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool
ImgStreamMgr::
initEverytimeAfterStreamOn(
    const EIGHTCC& userid,
    uint32_t memMode,
    const ImgInitParam& rUserParam) {
  if (auto mgr = mVNDescBufMgr[memMode]) {
    bool ret = mgr->init([this](int fd) {
        if (auto subdev = mSubDev) {
          MY_LOGI("Register descbuf fd=%d", fd);
          std::unordered_set<int> fds = {fd};
          subdev->mapKVA(fds);
        }
      });
    MY_LOGF_IF(!ret, "Failed on init");
  }
  if (auto mgr = mCtrlMetaBufMgr[memMode]) {
    bool ret = mgr->init([this](int fd) {
        {
          MY_LOGI("Register ctrlmetabuf fd=%d", fd);
          registerIovaFdLocked(fd);
        }
      });
    MY_LOGF_IF(!ret, "Failed on init");
  }
  {
    MY_LOGF_IF(!mSubDev, "Bad subdev - userid:%s", userid.c_str());
    if (rUserParam.mInitDLWKBuf == true) {
      MY_LOGK("+ Enable APU DC Wokring Buffer. mInitCount:%d userid:%s",
              mInitCount, userid.c_str());
      mSubDev->setControl(V4L2_CID_IMGSYS_APU_DC, true);
      MY_LOGK("- Enable APU DC Wokring Buffer.");
    }
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
void
ImgStreamMgr::
uninitEverytimeBeforeStreamOff(
    const EIGHTCC& userid,
    uint32_t memMode,
    uint64_t instanceValue,
    const ImgInitParam& rUserParam) {
  if (auto mgr = mVNDescBufMgr[memMode]) {
    mgr->uninit([this](int fd) {
        if (auto subdev = mSubDev) {
          MY_LOGI("Deregister descbuf fd=%d", fd);
          std::unordered_set<int> fds = {fd};
          subdev->unmapKVA(fds);
        }
      });
  }
  if (auto mgr = mCtrlMetaBufMgr[memMode]) {
    mgr->uninit([this](int fd) {
        {
          MY_LOGI("Deregister ctrlmetabuf fd=%d", fd);
          deregisterIovaFdLocked(fd);
        }
      });
  }
  {
    MY_LOGF_IF(!mSubDev, "Bad subdev - userid:%s", userid.c_str());
    if (rUserParam.mInitDLWKBuf == true) {
      MY_LOGK("+ Disable APU DC Wokring Buffer. mInitCount:%d userid:%s",
              mInitCount, userid.c_str());
      mSubDev->setControl(V4L2_CID_IMGSYS_APU_DC, false);
      MY_LOGK("- Disable APU DC Wokring Buffer.");
    }
  }
  {
    mDaemonComm.clearToken(userid.u64(), instanceValue);
    mFrameSyncTokenMgr.clearUserTokens(userid, instanceValue);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
ImgStreamMgr::
attachUser(const EIGHTCC& userid, const std::shared_ptr<ImgStream>& inst) {
  auto users_with_same_userid = [&, this]() {
    std::lock_guard<std::timed_mutex> _l(mUserMapLock);
    auto& rUsers = mUserMap[userid];

    auto it = rUsers.find(inst.get());
    MY_LOGF_IF(it != rUsers.end(),
              "%014" PRIx64 "(%s) %p has existed",
              userid.u64(), userid.c_str(), inst.get());

    rUsers[inst.get()] = inst;
    mUserMapCount.fetch_add(1, std::memory_order_relaxed);
    return rUsers;
  }();
  //
  if (users_with_same_userid.size() > 1) {
    MY_LOGW("x%zu ImgStream instances with the same userId: %014" PRIx64 "(%s)",
            users_with_same_userid.size(), userid.u64(), userid.c_str());
    bool isManualEnabled = imgs_property_get_bool(
          "persist.vendor.camera.imgstream.attachUser.logv", 0);
    if (isManualEnabled) {
      auto logPrinter = LogPrinterW("[attachUser] ");
      for (auto& [inst, imgstream] : users_with_same_userid) {
        if (auto p = imgstream.lock())
          p->dumpState(&logPrinter);
      }
    }
  }
}

void
ImgStreamMgr::
detachUser(const EIGHTCC& userid, const ImgStream* inst) {
  {
    std::lock_guard<std::timed_mutex> _l(mUserMapLock);
    auto& rUsers = mUserMap[userid];

    auto it = rUsers.find(const_cast<ImgStream*>(inst));
    MY_LOGF_IF(it == rUsers.end(),
              "%014" PRIx64 "(%s) %p has not existed",
              userid.u64(), userid.c_str(), inst);

    rUsers.erase(it);
    mUserMapCount.fetch_sub(1, std::memory_order_relaxed);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
ImgStreamMgr::
attachMemoryUser(uint32_t memMode, const ImgInitParam& initParam) {
  {
    std::lock_guard<std::timed_mutex> _l(mMemoryUserGroupsLock);
    bool feature = initParam.mIsCapture;
    auto& userGroup = mMemoryUserGroups[feature][memMode];
    int oldCount = userGroup.userCount.fetch_add(1, std::memory_order_relaxed);
    if (0 == oldCount) {
      char id[8] = "UserG??";   // max 7 chars
      id[5] = '0' + feature;    // int to ASCII char
      id[6] = '0' + memMode;    // int to ASCII char
      const EIGHTCC eccID(id);  // "UserG00", "UserG01", "UserG10", "UserG11"
      MY_LOGI("The 1st mem user. SubDev EIGHTCC(%s) feature:%d memMode:%d",
              eccID.c_str(), feature, memMode);
      userGroup.eccID = eccID;
      userGroup.subDev = IDefaultSubDeviceProvider::instance().acquire(eccID);
      MY_LOGF_IF(!userGroup.subDev, "Bad subdev");
      {
        userGroup.subDev->requestMemory(
          IV4L2SubDevice::RequestMemory{
          .request = 1, /*alloc: Kernel doesn't alloc memory until stream on*/
          .is_smvr = static_cast<uint8_t>(memMode),
          .is_capture = feature,
        });
      }
    }
  }
}

void
ImgStreamMgr::
detachMemoryUser(uint32_t memMode, const ImgInitParam& initParam) {
  {
    std::lock_guard<std::timed_mutex> _l(mMemoryUserGroupsLock);
    bool feature = initParam.mIsCapture;
    auto& userGroup = mMemoryUserGroups[feature][memMode];
    int oldCount = userGroup.userCount.fetch_sub(1, std::memory_order_relaxed);
    if (1 == oldCount) {
      MY_LOGI("The last mem user. SubDev EIGHTCC(%s) feature:%d memMode:%d",
              userGroup.eccID.c_str(), feature, memMode);
      MY_LOGF_IF(!userGroup.subDev, "Bad subdev");
      {
        userGroup.subDev->requestMemory(
          IV4L2SubDevice::RequestMemory{
          .request = 0, /*free*/
          .is_smvr = static_cast<uint8_t>(memMode),
          .is_capture = feature,
        });
      }
      IDefaultSubDeviceProvider::instance().release(userGroup.eccID,
                                                    userGroup.subDev);
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
ImgStreamMgr::
handleEventForFrameDoneCallback(const SceneEvent& event) {
  struct EventData {
    uint32_t  requestFd;
    uint32_t  index;
  };
  const auto& data = *reinterpret_cast<const EventData*>(event.u.data);
  mFrameCbDataMgr->removeAndFireCallback(data.requestFd, data.index);
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
bool
ImgStreamMgr::
startMonitorSubdevEvent() {
  IMGS_TRACE_CALL(D_INIT);
  {
    {
      auto& observer = mSubdevEventObserver[0];
      observer = std::make_shared<SubdevEventObserver>(
          SubdevEventObserver::CtorParams{
            .fd = mSubDev->getDeviceFd(),
            .eventMonitor = mEventMonitor,
            .eventHandlerMap = &mSubdevEventHandlerMap,
            .dequeEvent = [subdev = mSubDev](auto& event) {
                return subdev->queryEvent(event);
              },
          });
      MY_LOGF_IF(!observer, "make_shared");
    }
  }
  return true;
}

bool
ImgStreamMgr::
stopMonitorSubdevEvent() {
  IMGS_TRACE_CALL(D_INIT);
  {
    for (auto& observer : mSubdevEventObserver) {
      observer = nullptr;
    }
  }
  return true;
}

};  // namespace NSImgStream
};  // namespace NSCam
