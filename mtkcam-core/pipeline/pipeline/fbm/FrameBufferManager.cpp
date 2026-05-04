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

#define LOG_TAG "mtkcam-ppl_fbm"

#include "pipeline/pipeline/fbm/FrameBufferManager.h"
//
#include <errno.h>
//
#include <algorithm>
#include <chrono>
#include <functional>
#include <list>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>
#include <iterator>
#include <mutex>
//
#include "mtkcam-interfaces/pipeline/utils/stream/Factory.h"
#include "mtkcam-interfaces/utils/std/Aee.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
//
#include "MyUtils.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPELINE_CONTEXT);

#define ThisNamespace   FrameBufferManagerImpl

#define BUFFER_SOURCE(_a_)                                                  \
    static_cast<IFrameBufferManager::Attribute>(                            \
            static_cast<uint32_t>(_a_)                                      \
          & static_cast<uint32_t>(StreamAttribute::BUFFER_SOURCE_MASK) )


namespace ULog = NSCam::Utils::ULog;
using ULog::ULogPrinter;
using ULog::DetailsType;

using NSCam::v3::Utils::makeImageStreamInfoBuilder;

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam::v3::pipeline {


using AllocFuncT = BufferProducer::AllocFuncT;
using CallbackFuncT = BufferProducer::CallbackFuncT;

static constexpr uint8_t HBS_BLOCKING_RELEASE_MAX_NUM = 4;

/******************************************************************************
 *
 ******************************************************************************/
class FreeMetaObject {
 private:
  std::mutex mFreeBufLock;
  std::condition_variable mFreeCond;
  std::vector<std::shared_ptr<IMetaStreamBuffer>> mFreeMetaVec;
  std::thread mFreeThread;
  bool mExit = false;

 public:
  void freeBufferThreadLoop() {
    MY_LOGD("FreeMetaObject: thread +");
    while (!mExit) {
      std::vector<std::shared_ptr<IMetaStreamBuffer>> localVec;
      {
        std::unique_lock<std::mutex> _l(mFreeBufLock);
        if (mFreeMetaVec.size() == 0) {
          MY_LOGD("FreeMetaObject: wait +");
          mFreeCond.wait(_l);
          MY_LOGD("FreeMetaObject: wait -");
        }
        localVec = mFreeMetaVec;
        mFreeMetaVec.clear();
      }
      MY_LOGD("FreeMetaObject: free +");
      localVec.clear();
      MY_LOGD("FreeMetaObject: free -");
    }
    MY_LOGD("FreeMetaObject: thread -");
  }
  FreeMetaObject() {
    mFreeMetaVec.clear();
    mFreeThread = std::thread(
      &FreeMetaObject::freeBufferThreadLoop, this);
  }
  ~FreeMetaObject() {
    mExit = true;
    mFreeCond.notify_all();
    mFreeThread.join();
  }
  void freeBufferVec(std::vector<std::shared_ptr<IMetaStreamBuffer>>& vec) {
    std::unique_lock<std::mutex> _l(mFreeBufLock);
    mFreeMetaVec.insert(mFreeMetaVec.end(),
                        std::make_move_iterator(vec.begin()),
                        std::make_move_iterator(vec.end()));
    vec.clear();
    mFreeCond.notify_all();
  }
};

FreeMetaObject gFreeMetaObject;


/******************************************************************************
 *
 ******************************************************************************/
static inline std::string
toString_ConfigImageStream(const ThisNamespace::ConfigImageStream& o) {
  std::string os;

  os += toString(o.attribute);

  if ( o.pStreamInfo != nullptr ) {
    os += o.pStreamInfo->toString();
  }

  return os;
}


/******************************************************************************
 *
 ******************************************************************************/
static inline std::string
toString_ConfigMetaStream(const ThisNamespace::ConfigMetaStream& o) {
  std::string os;

  os += toString(o.attribute);

  if ( o.pStreamInfo != nullptr ) {
    os += o.pStreamInfo->toString();
  }

  return os;
}

/******************************************************************************
 *
 ******************************************************************************/
static inline std::string
toString_StreamSet(const std::set<StreamId_T>& streamSet) {
  std::ostringstream oss;
  oss << std::hex;
  for (auto s : streamSet)
    oss << s << " ";

  return oss.str();
}

/******************************************************************************
 *
 ******************************************************************************/
static auto generateBufferName(char const* arg) -> std::string {
  std::string str(arg), rm("Hal:Image:");
  auto it = str.find(rm);
  if (it != std::string::npos)
    str.erase(it, it + rm.size());
  return str;
};

/******************************************************************************
 *
 ******************************************************************************/
static auto
generateImgParam(
  IImageStreamInfo const* pStreamInfo)
  -> mcam::IImageBufferAllocator::ImgParam {
  auto setImgAdditionalParam = [&pStreamInfo]
    (mcam::IImageBufferAllocator::ImgParam&& param) {
    param.secType = pStreamInfo->getSecureInfo().type;
    param.dmaAddrEarlyMap = mcam::eImgsysEarlyMap;
    if (pStreamInfo->getDataSpace() != 0) {
      param.colorspace = pStreamInfo->getDataSpace();
    }
    return param;
  };

  auto const& bufPlanes = pStreamInfo->getAllocBufPlanes();

  switch (pStreamInfo->getAllocImgFormat()) {
    case eImgFmt_BLOB: {
      return setImgAdditionalParam(
          mcam::IImageBufferAllocator::ImgParam::getBlobParam(
              bufPlanes.planes[0].sizeInBytes,
              pStreamInfo->getUsageForAllocator()));
    } break;

    case eImgFmt_JPEG: {
      return setImgAdditionalParam(
          mcam::IImageBufferAllocator::ImgParam::getJpegParam(
              bufPlanes.planes[0].sizeInBytes,
              pStreamInfo->getUsageForAllocator()));
    } break;

    default:
      break;
  }
  auto imgParam = mcam::IImageBufferAllocator::ImgParam(
                                    pStreamInfo->getAllocImgFormat(),
                                    pStreamInfo->getImgSize(),
                                    pStreamInfo->getUsageForAllocator());
  for (size_t i = 0; (i < bufPlanes.count && i < MAXPLANECOUNT); i++) {
    imgParam.strideInByte[i] = bufPlanes.planes[i].rowStrideInBytes;
  }
  for (size_t i = 0; (i < bufPlanes.count && i < MAXPLANECOUNT); i++) {
    imgParam.bufSizeInByte[i] = bufPlanes.planes[i].sizeInBytes;
  }
  return setImgAdditionalParam(std::move(imgParam));
}


/******************************************************************************
 *
 ******************************************************************************/
static bool
isSameAllocLayout(IImageStreamInfo const* s1, IImageStreamInfo const* s2) {
  // CAM_ULOGME("<CONFIG > %s", s1->toString().c_str());
  // CAM_ULOGME("<REQUEST> %s", s2->toString().c_str());

  if ( s1 == s2 )
    return true;

  if ( s1->getAllocImgFormat() != s2->getAllocImgFormat() )
    return false;

  auto const& bp1 = s1->getAllocBufPlanes();
  auto const& bp2 = s2->getAllocBufPlanes();
  if ( bp1.count != bp2.count )
    return false;

  for (size_t i = 0; i < bp1.count; i++) {
    if ( bp1.planes[i].sizeInBytes != bp2.planes[i].sizeInBytes
      || bp1.planes[i].rowStrideInBytes != bp2.planes[i].rowStrideInBytes ) {
      return false;
    }
  }

  return true;
}


/******************************************************************************
 *
 ******************************************************************************/
/**
 * Determine the image stream info for allocating a buffer heap pool.
 *
 * Given a set of image stream info(s), determine an IImageStreamInfo instance
 * for allocating a buffer heap pool. This function could return an existing
 * IImageStreamInfo instance or create a new one.
 *
 * @return
 *  An IImageStreamInfo instance only if all given stream info(s) can share a
 *  buffer pool; otherwise nullptr.
 */
static auto
evaluateSharedAllocStreamInfo(
  std::shared_ptr<IImageStreamInfo> const* pStreamInfos,
  size_t count,
  int32_t traceLevel,
  IPrinter& logPrinter)
  -> std::shared_ptr<IImageStreamInfo> {
  if (traceLevel > 0)
    CAM_TRACE_CALL();

  MY_LOGF_IF(count == 0 || !pStreamInfos || !pStreamInfos[0].get(),
      "Bad arguments - count:%zu pStreamInfos:%p", count, pStreamInfos);

  if ( 1 == count ) {
    return nullptr;
    // return pStreamInfos[0];
  }


  /**
   * More than one stream info sharing a buffer pool.
   */

  /**
   * Validate the equality.
   */
  auto const secureInfo = pStreamInfos[0]->getSecureInfo();
  auto const allocImgFormat = pStreamInfos[0]->getAllocImgFormat();
  auto const imgSize = pStreamInfos[0]->getImgSize();

  /**
   * Determine the maximum
   */
  std::string streamName("sh-");
  streamName += generateBufferName(pStreamInfos[0]->getStreamName());
  size_t maxBufNum = 0, minInitBufNum = 0;

  size_t    allocBufSizeInBytes = 0;
  BufPlanes allocBufPlanes;
  ::memset(&allocBufPlanes, 0, sizeof(allocBufPlanes));
  auto toTotalSizeInBytes = [](auto const& bp) {
    size_t s = 0;
    for (size_t i = 0; i < bp.count; i++) {
        s += bp.planes[i].sizeInBytes;
    }
    return s;
  };

  for (size_t i = 0; i < count; i++) {
    if ( auto pStreamInfo = pStreamInfos[i].get() ) {
      /**
       * Validate
       */
      auto toErrorMsg = [&](){
            std::ostringstream oss;
            oss << "[" << i << "|" << count << "] "
                << "\'" << pStreamInfo->toString() << "\'" << " != "
                << "\'" << pStreamInfos[0]->toString() << "\'";
            return oss.str();
          };
      if ( secureInfo.type != pStreamInfo->getSecureInfo().type ) {
        logPrinter.printFormatLine(
            "ERROR [%s] Different SecureInfo: %s",
            __FUNCTION__, toErrorMsg().c_str());
        return nullptr;
      }
      if ( allocImgFormat != pStreamInfo->getAllocImgFormat() ) {
        logPrinter.printFormatLine(
            "ERROR [%s] Different AllocImgFormat: %s",
            __FUNCTION__, toErrorMsg().c_str());
        return nullptr;
      }
      if ( allocImgFormat != eImgFmt_BLOB
        && imgSize != pStreamInfo->getImgSize() ) {
        logPrinter.printFormatLine(
            "ERROR [%s] Different ImgSize & Non-BLOB: %s",
            __FUNCTION__, toErrorMsg().c_str());
        return nullptr;
      }

      /**
       * Determine the maximum
       */
      streamName += "-";
      streamName += toHexString(pStreamInfo->getStreamId());

      maxBufNum     = std::max(maxBufNum, pStreamInfo->getMaxBufNum());
      minInitBufNum = std::max(minInitBufNum, pStreamInfo->getMinInitBufNum());

      const size_t _allocBufSizeInBytes =
                      toTotalSizeInBytes(pStreamInfo->getAllocBufPlanes());
      if (allocBufSizeInBytes < _allocBufSizeInBytes) {
        allocBufSizeInBytes = _allocBufSizeInBytes;
        allocBufPlanes = pStreamInfo->getAllocBufPlanes();
      }
    }
  }
  if (auto builder = makeImageStreamInfoBuilder(pStreamInfos[0].get())) {
    builder->setStreamId(-1L);  // don't care
    builder->setStreamName(std::move(streamName));
    builder->setMaxBufNum(maxBufNum);
    builder->setMinInitBufNum(minInitBufNum);
    builder->setAllocBufPlanes(std::move(allocBufPlanes));

    auto ret = builder->build();
    if ( ret != nullptr ) {
      return ret;
    }
  }

  MY_LOGF("Never happen...");
  return nullptr;
}


/******************************************************************************
 *
 ******************************************************************************/
namespace {
struct Allocator {
  ////    Data Members.
  std::shared_ptr<IImageStreamInfo> mpStreamInfo;
  mcam::IImageBufferAllocator::ImgParam mAllocImgParam;
  int32_t mTraceLevel;

  ////    Operations.
  Allocator(
    std::shared_ptr<IImageStreamInfo> const& pStreamInfo,
    mcam::IImageBufferAllocator::ImgParam&& rAllocImgParam,
    int32_t const traceLevel)
      : mpStreamInfo(pStreamInfo)
      , mAllocImgParam(rAllocImgParam)
      , mTraceLevel(traceLevel) {}

  ////    Operator.
  std::shared_ptr<mcam::IImageBufferHeap> operator()() {
    if (mTraceLevel > 1)
      CAM_TRACE_NAME("Allocator");
    return mcam::IImageBufferHeapFactory::create(
            "fbm",
            generateBufferName(mpStreamInfo->getStreamName()).c_str(),
            mAllocImgParam);
  }
};
};  // namespace


/******************************************************************************
 *
 ******************************************************************************/
static auto
createHalStreamBufferPool(
  std::shared_ptr<IImageStreamInfo>const& pAllocatorStreamInfo,
  std::shared_ptr<IImageStreamInfo>const& pProducerStreamInfo,
  CallbackFuncT const& callbackFunc,
  std::shared_ptr<BufferProducer> pSharedPoolProducer = nullptr,
  int32_t traceLevel = 0)
  -> std::shared_ptr<BufferProducer> {
  auto pPool =
      std::make_shared<BufferProducer>(
              pAllocatorStreamInfo->getStreamName(),
              pProducerStreamInfo,
              callbackFunc,
              pSharedPoolProducer);  // implement w/ Heap_Pool + SB_Producer

  if ( pPool == nullptr ) {
    MY_LOGE("[P\"%s\" A\"%s\"] Failed to create a pool",
        pProducerStreamInfo->toString().c_str(),
        pAllocatorStreamInfo->toString().c_str());
    return nullptr;
  }
  int err = 0;
  if (pAllocatorStreamInfo->getAllocOnDemand() == false) {
    // disable allocating buffers in blocking call by setting minimum number
    // of buffers to 0.
    err = pPool->initProducer(
                      pAllocatorStreamInfo->getMaxBufNum(),
                      0  /*pAllocatorStreamInfo->getMinInitBufNum()*/,
                      Allocator(
                          pAllocatorStreamInfo,
                          generateImgParam(pAllocatorStreamInfo.get()),
                          traceLevel));
  }

  if ( 0 != err ) {
    MY_LOGE("[P\"%s\" A\"%s\"] (%p) failed on initPool - err:%d(%s)",
        pProducerStreamInfo->toString().c_str(),
        pAllocatorStreamInfo->toString().c_str(),
        pPool.get(), err, ::strerror(-err));
    return nullptr;
  }

  return pPool;
}


/******************************************************************************
 *
 ******************************************************************************/
void releaseBuffer(std::shared_ptr<IImageStreamBuffer>& rpBuffer) {
  rpBuffer->releaseBuffer();  // return to the pool
  rpBuffer = nullptr;
}

void releaseBuffer(std::shared_ptr<IMetaStreamBuffer>& rpBuffer) {
  rpBuffer = nullptr;
}

/******************************************************************************
 *
 ******************************************************************************/
template <typename T> inline
std::string toString_BuffersStreamId(const T& vBuffers) {
  std::ostringstream oss;
  oss << std::showbase << std::hex;
  for (auto const& buf : vBuffers) {
    oss << " (" << buf->getStreamInfo()->getStreamId() << ") ";
  }
  oss << std::dec;
  return oss.str();
}


/******************************************************************************
 *
 ******************************************************************************/
extern "C" void
createFrameBufferManager(
  std::shared_ptr<IFrameBufferManager>* out,
  char const* name) {
  if ( out == nullptr ) {
    return;
  }

  auto pInst = std::make_shared<FrameBufferManagerImpl>(name);
  if ( pInst == nullptr ) {
    return;
  }

  bool ret = pInst->initialize(pInst);
  if ( !ret ) {
    return;
  }

  *out = pInst;
}


/******************************************************************************
 *
 ******************************************************************************/
ThisNamespace::
FrameBufferManagerImpl(char const* name)
  : mName((name == nullptr) ? "" : name)
  , mLogLevel(NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.log.pipeline.fbm", 0))
  , mTraceLevel(NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.log.pipeline.fbm.trace", 0))
  , mAcquireTimeoutMS(NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.pipeline.fbm.acquire.timeout", 1500)) {
}


/******************************************************************************
 *
 ******************************************************************************/
ThisNamespace::
~FrameBufferManagerImpl() {
  MY_LOGI("+ mDebuggeeCookie:%p", mDebuggeeCookie.get());
  if (auto pDbgMgr = IDebuggeeManager::get()) {
    pDbgMgr->detach(mDebuggeeCookie);
  }
  mDebuggeeCookie = nullptr;
  MY_LOGI("-");
}


/******************************************************************************
 *
 ******************************************************************************/
auto
ThisNamespace::
initialize(std::shared_ptr<ThisT> sp) -> bool {
  if (sp != nullptr) {
    if (auto pDbgMgr = IDebuggeeManager::get()) {
      mDebuggeeCookie = pDbgMgr->attach(sp, 0);
    }
  }
  //
  mWeakThis = sp;
  return true;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
ThisNamespace::
dumpState(IPrinter& printer) -> void {
  dumpConfigStreams(printer);
  dumpBufferPools(printer);
  dumpBufferState(printer);
  dumpFlushBufferStreamSet(printer);
}


/******************************************************************************
 *
 ******************************************************************************/
auto
ThisNamespace::
dumpBufferState(IPrinter& printer) -> void {
  {
    std::unique_lock _li(mInFlightLock, std::defer_lock);
    if (_li.try_lock_for(std::chrono::milliseconds(500))) {
      dumpInFlightListLocked(printer);
    } else {
      printer.printLine("Timeout waiting for mInFlightLock");
    }
  }
  {
    std::unique_lock _lr(mReadyLock, std::defer_lock);
    if (_lr.try_lock_for(std::chrono::milliseconds(500))) {
      dumpReadyListLocked(printer);
    } else {
      printer.printLine("Timeout waiting for mReadyLock");
    }
  }
}


/******************************************************************************
 *
 ******************************************************************************/
auto
ThisNamespace::
dumpConfigStreams(IPrinter& printer) -> void {
  {
    printer.printLine("<image streams>");
    auto tmp = [this]() {
      std::lock_guard<std::mutex> _l(mConfigLock);
      return mConfigImageStreams;
    }();
    for (auto const& v : tmp) {
      if ( auto p = v.second.get() ) {
        printer.printFormatLine("    %s",
            toString_ConfigImageStream(*p).c_str());
      }
    }
  }
  {
    printer.printLine("<meta streams>");
    auto tmp = [this]() {
      std::lock_guard<std::mutex> _l(mConfigLock);
      return mConfigMetaStreams;
    }();
    for (auto const& v : tmp) {
      if ( auto p = v.second.get() ) {
        printer.printFormatLine("    %s",
            toString_ConfigMetaStream(*p).c_str());
      }
    }
  }
  {
    auto tmp = [this]() {
      std::lock_guard<std::mutex> _l(mConfigLock);
      return mConfigPoolSharedStreams;
    }();
    if ( tmp != nullptr && !(*tmp).empty() ) {
      printer.printLine("<pool-shared streams>");
      for (auto const& s : *tmp) {
        std::ostringstream oss;
        oss << '(';
        oss << std::hex;
        for (auto streamId : s) {
          oss << ' ' << streamId;
        }
        oss << " )";
        printer.printFormatLine("    %s", oss.str().c_str());
      }
    }
  }
  if (mConfigLogsLock.try_lock()) {
    if ( !mConfigLogs.empty() ) {
      printer.printLine("<config messages>");
      for (auto const& msg : mConfigLogs) {
        printer.printFormatLine("    %s", msg.c_str());
      }
    }
    mConfigLogsLock.unlock();
  }
}


/******************************************************************************
 *
 ******************************************************************************/
auto
ThisNamespace::
dumpBufferPools(IPrinter& printer) -> void {
  {
    printer.printLine("<image buffer pool>");
    auto tmp = [this]() {
      std::lock_guard<std::mutex> _l(mConfigLock);
      return mConfigImageStreams;
    }();
    for (auto const& v : tmp) {
      if (auto p = v.second.get()) {
        if (p->pPool != nullptr) {
          p->pPool->dump();  // TODO(MTK): dump by printer
        }
      }
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto
ThisNamespace::
dumpFlushBufferStreamSet(IPrinter& printer) -> void {
  {
    printer.printLine("<Flush buffer stream set>");
    auto tmp = [this]() {
      std::lock_guard<std::mutex> _l(mFlushSetLock);
      return mFlushBufferStreamSet;
    }();
    printer.printFormatLine("    %s", toString_StreamSet(tmp).c_str());
  }
}


/******************************************************************************
 *
 ******************************************************************************/
auto
ThisNamespace::
dumpInFlightListLocked(IPrinter& printer) -> void {
  printer.printLine("<InFlightList>");
  for (auto const& fbs : mInFlightList) {
    printer.printFormatLine(
        "    [R%u F%u]TS:%" PRIu64 " #%zu left {%s} {%s} {%s} {%s}",
        fbs.requestNo, fbs.frameNo, fbs.sensorTimestamp, fbs.trackCnt,
        toString_BuffersStreamId(fbs.vpHalImageStreamBuffers).c_str(),
        toString_BuffersStreamId(fbs.vpHalMetaStreamBuffers).c_str(),
        toString_BuffersStreamId(fbs.vpAppMetaStreamBuffers).c_str(),
        toString_BuffersStreamId(fbs.vpHalPrivateMetaStreamBuffers).c_str());
    // TODO(MTK): TrackFrameResultParams??
  }
}


/******************************************************************************
 *
 ******************************************************************************/
auto
ThisNamespace::
dumpReadyListLocked(IPrinter& printer) -> void {
  printer.printLine("<ReadyList>");
  for (auto const& hbs : mReadyList) {
    printer.printFormatLine(
        "    [R%u F%u]TS:%" PRIu64 " {%s} {%s} {%s} {%s}",
        hbs.requestNo, hbs.frameNo, hbs.sensorTimestamp,
        toString_BuffersStreamId(hbs.vpHalImageStreamBuffers).c_str(),
        toString_BuffersStreamId(hbs.vpHalMetaStreamBuffers).c_str(),
        toString_BuffersStreamId(hbs.vpAppMetaStreamBuffers).c_str(),
        toString_BuffersStreamId(hbs.vpHalPrivateMetaStreamBuffers).c_str());
  }
  //
  std::ostringstream oss;
  for (auto const& pr : mReadyStreamCounters) {
    oss << std::hex << pr.first << "(" << std::dec << pr.second << ") ";
  }
  printer.printFormatLine("mReadyStreamCounters: %s", oss.str().c_str());
}


/******************************************************************************
 *
 ******************************************************************************/
auto
ThisNamespace::
beginConfigure() -> void {
  {
    struct MyPrinter : public IPrinter {
      ULogPrinter             mLogPrinter;
      std::list<std::string>& mrLogs;
      std::mutex&             mrLogsLock;

      MyPrinter(std::list<std::string>& logs, std::mutex& logsLock)
        : mLogPrinter(__ULOG_MODULE_ID, LOG_TAG, DetailsType::DETAILS_INFO)
        , mrLogs(logs)
        , mrLogsLock(logsLock)
      {}

      virtual void printLine(const char* string) {
        mLogPrinter.printLine(string);

        if (mrLogsLock.try_lock()) {
          if (string != nullptr)
            mrLogs.push_back(std::string(string));
          mrLogsLock.unlock();
        }
      }
      virtual void printFormatLine(const char* format, ...) {
        va_list arglist;
        va_start(arglist, format);
        char* formattedString = nullptr;
        if (vasprintf(&formattedString, format, arglist) < 0) {
          va_end(arglist);
          return;
        }
        va_end(arglist);
        printLine(formattedString);
        free(formattedString);
      }
    };

    std::lock_guard<std::mutex> _l(mConfigLock);
    mConfigPrinter = std::make_shared<MyPrinter>(mConfigLogs, mConfigLogsLock);
    MY_LOGF_IF(!mConfigPrinter.get(), "Failed on std::make_shared<MyPrinter>");
  }
}


/******************************************************************************
 *
 ******************************************************************************/
auto
ThisNamespace::
endConfigure() -> int {
  {
    std::lock_guard<std::mutex> _l(mConfigLock);
    mConfigPrinter = nullptr;
  }
  return 0;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
ThisNamespace::
configureImageStreams(
  std::vector<AddImageStream> const& streams,
  std::vector<std::set<StreamId_T>> const* streamsWithSharedPool) -> int {
  if (mTraceLevel > 0)
    CAM_TRACE_CALL();

  /**
   * Given a target stream id, transfer it from a set of test streams to the
   * result streams.
   *
   * @targetStreamID A given target stream id.
   *
   * @testStreams A set of test streams.
   *
   * @resultStreams The result streams.
   */
  auto transferTo = [](
          auto const targetStreamID,
          std::vector<AddImageStream>& testStreams,
          std::vector<AddImageStream>& resultStreams) -> bool {
    for (auto it = testStreams.begin(); it != testStreams.end(); it++) {
      if (auto pStreamInfo = it->pStreamInfo.get()) {
        if ( pStreamInfo->getStreamId() == targetStreamID ) {
          resultStreams.push_back(*it);
          testStreams.erase(it);
          return true;
        }
      }
    }
    return false;
  };


  // Copy to a local variable.
  auto tempStreams = streams;

  // Process pool-shared streams.
  if ( streamsWithSharedPool != nullptr ) {
    for (auto const& sharedIDs : *streamsWithSharedPool) {
      std::vector<AddImageStream> tempSharedStreams;

      // Transfer all shared streams from tempStreams to tempSharedStreams.
      for (auto sharedID : sharedIDs) {
        if ( !transferTo(sharedID, tempStreams, tempSharedStreams) ) {
          mConfigPrinter->printFormatLine(
              "WARNING [%s] Couldn't find the shared streamId:%s",
              __FUNCTION__, toHexString(sharedID).c_str());
        }
      }

      // Validate all shared streams which having the same attributes.
      for ( auto it = tempSharedStreams.begin();
            it != tempSharedStreams.end(); ) {
        if ( BUFFER_SOURCE(it->attribute)
          != IFrameBufferManager::Attribute::BUFFER_SOURCE_POOL ) {
          mConfigPrinter->printFormatLine(
              "WARNING [%s] \'%s\': "
              "pool-shared but not BUFFER_SOURCE_POOL - attribute:%s",
              __FUNCTION__, it->pStreamInfo->getStreamName(),
              toString(it->attribute).c_str());
          tempStreams.push_back(*it);
          it = tempSharedStreams.erase(it);
          continue;
        }

        if ( it->attribute != tempSharedStreams[0].attribute ) {
          mConfigPrinter->printFormatLine(
              "WARNING [%s] \'%s\': "
              "different attribute - attribute:%s",
              __FUNCTION__, it->pStreamInfo->getStreamName(),
              toString(it->attribute).c_str());
          tempStreams.push_back(*it);
          it = tempSharedStreams.erase(it);
          continue;
        }

        it++;
      }

      // Add pool-shared streams.
      if ( !tempSharedStreams.empty() ) {
        AddImageStreams tmp;
        tmp.attribute = tempSharedStreams[0].attribute;
        tmp.pProvider = nullptr;
        for (auto const& v : tempSharedStreams) {
          tmp.vStreamInfo.push_back(v.pStreamInfo);
        }

        int err = addImageStreams(tmp);
        if (err != 0) {
          return err;
        }
      }
    }
  }

  // Add non-pool-shared streams.
  for (auto const& v : tempStreams) {
    int err = addImageStream(v);
    if (err != 0) {
      return err;
    }
  }

  return 0;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
ThisNamespace::
configureStreams(ConfigureStreams const& arg) -> int {
  if (mTraceLevel > 0)
    CAM_TRACE_NAME("IFrameBufferManager::configureStreams");

  // pool-shared (image) streams
  {
    std::lock_guard<std::mutex> _l(mConfigLock);
    mConfigPoolSharedStreams = arg.configPoolSharedStreams;
  }

  // image streams
  {
    int err = configureImageStreams(
                arg.configImageStreams,
                arg.configPoolSharedStreams.get());
    if (err != 0) {
      return err;
    }
  }

  // meta streams
  for (auto const& v : arg.configMetaStreams) {
    int err = addMetaStream(v);
    if (err != 0) {
        return err;
    }
  }

  return 0;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
ThisNamespace::
addImageStreams(AddImageStreams const& arg) -> int {
  if (mTraceLevel > 0)
    CAM_TRACE_CALL();

  auto addStream = [this, &arg](auto pStreamInfo, auto refineResult) -> int {
    auto pConfigStream = std::make_shared<ConfigImageStream>();
    if ( pConfigStream == nullptr ) {
      MY_LOGE("[%s] Failed on make_shared<ConfigImageStream>",
              pStreamInfo->toString().c_str());
      return -ENOMEM;
    }

    pConfigStream->pStreamInfo = pStreamInfo;
    pConfigStream->attribute = arg.attribute;
    refineResult(pConfigStream.get());
    {
      std::lock_guard<std::mutex> _l(mConfigLock);
      mConfigImageStreams[pStreamInfo->getStreamId()] = pConfigStream;
    }
    return 0;
  };

  //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

  switch (BUFFER_SOURCE(arg.attribute)) {
  case IFrameBufferManager::Attribute::BUFFER_SOURCE_POOL: {
    auto const& vStreamInfo = arg.vStreamInfo;
    if ( vStreamInfo.empty() ) {
      MY_LOGW("empty stream info");
      return 0;
    }

    std::shared_ptr<BufferProducer> pSharedPoolProducer;
    auto const pAllocatorStreamInfo =
                evaluateSharedAllocStreamInfo(
                    vStreamInfo.data(), vStreamInfo.size(),
                    mTraceLevel, *mConfigPrinter);
    for (auto const& pStreamInfo : vStreamInfo) {
      auto pAllocator = pAllocatorStreamInfo.get() ?
                          pAllocatorStreamInfo :pStreamInfo;
      auto pPool = createHalStreamBufferPool(
            /*Allocator*/ pAllocator,
            /*Producer*/  pStreamInfo,
            [this](StreamId_T streamId, int32_t const cnt, bool bDumpLog){
              tryReleaseHistoryBufferSets(streamId, cnt, bDumpLog);
            },
            pSharedPoolProducer,
            mTraceLevel);
      if ( pPool == nullptr ) {
        MY_LOGE("[%s] Failed on createHalStreamBufferPool",
                pStreamInfo->toString().c_str());
        return -EINVAL;
      }

      // Keep the first producer for pool-shared case
      // (i.e. pAllocatorStreamInfo!=nullptr)
      if (pSharedPoolProducer == nullptr && pAllocatorStreamInfo != nullptr) {
          pSharedPoolProducer = pPool;
      }

      int err = addStream(pStreamInfo,
             [&pPool, &pAllocator](ConfigImageStream* pConfigStream){
               pConfigStream->pPool = pPool;
               pConfigStream->pAllocStreamInfo = pAllocator;
             });
      if (err != 0) {
        return err;
      }
    }
    }break;

  case IFrameBufferManager::Attribute::BUFFER_SOURCE_PROVIDER: {
    for (auto const& pStreamInfo : arg.vStreamInfo) {
      if ( arg.pProvider == nullptr ) {
        MY_LOGE("[%s] Bad provider", pStreamInfo->toString().c_str());
        return -EINVAL;
      }
      int err = addStream(pStreamInfo,
                  [&arg](ConfigImageStream* pConfigStream){
                      pConfigStream->pProvider = arg.pProvider;
                  });
      if (err != 0) {
        return err;
      }
    }
    }break;

  default: {
    for (auto const& pStreamInfo : arg.vStreamInfo) {
      int err = addStream(pStreamInfo, [](ConfigImageStream* arg __unused){});
      if (err != 0) {
        return err;
      }
    }
    }break;
  }

  return 0;
}


auto
ThisNamespace::
addImageStream(AddImageStream const& arg) -> int {
  AddImageStreams tmp;
  tmp.attribute = arg.attribute;
  tmp.pProvider = arg.pProvider;
  if ( arg.pStreamInfo != nullptr ) {
    tmp.vStreamInfo.push_back(arg.pStreamInfo);
  }
  return addImageStreams(tmp);
}


/******************************************************************************
 *
 ******************************************************************************/
auto
ThisNamespace::
addMetaStream(AddMetaStream const& arg) -> int {
  auto pStreamInfo = arg.pStreamInfo;

  auto pConfigStream = std::make_shared<ConfigMetaStream>();
  if ( pConfigStream == nullptr ) {
    MY_LOGE("[%s] Failed on make_shared<ConfigMetaStream>",
            pStreamInfo->toString().c_str());
    return -ENOMEM;
  }

  pConfigStream->pStreamInfo = arg.pStreamInfo;
  pConfigStream->attribute = arg.attribute;

  {
    std::lock_guard<std::mutex> _l(mConfigLock);
    mConfigMetaStreams[pStreamInfo->getStreamId()] = pConfigStream;
  }

  return 0;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
ThisNamespace::
queryConfigImageStream(StreamId_T streamId) const
  -> std::shared_ptr<ConfigImageStream> {
  std::lock_guard<std::mutex> _l(mConfigLock);

  auto it = mConfigImageStreams.find(streamId);
  if ( it != mConfigImageStreams.end() ) {
    return it->second;
  }

  MY_LOGW("couldn't find streamId:%#" PRIx64 "", streamId);
  return nullptr;
}


/******************************************************************************
 *
 ******************************************************************************/
template <typename T> inline
auto targetLikelyFront(const T& _list, int64_t const& ts) {
  auto it = _list.begin();
  for (; it != _list.end(); ++it) {
    if (ts < it->sensorTimestamp) break;
  }
  return it;
}

template <typename T> inline
auto targetLikelyBack(const T& _list, int64_t const& ts) {
  auto rit = _list.rbegin();
  for (; rit != _list.rend(); ++rit) {
    if (ts > rit->sensorTimestamp) break;
  }
  if (rit == _list.rend()) {
    return _list.begin();
  }
  return rit.base();
}


/******************************************************************************
 *
 ******************************************************************************/
auto
ThisNamespace::
getPoolStreams(StreamId_T const streamId) -> std::set<StreamId_T> {
    if (!mConfigPoolSharedStreams) return {streamId};
    for (auto const& s : *mConfigPoolSharedStreams) {
        if (s.find(streamId) != s.end()) return s;
    }
    return {streamId};
}


/******************************************************************************
 *
 ******************************************************************************/
auto
ThisNamespace::
allocateHalImageStreamBufferRuntime(
  const std::shared_ptr<IImageStreamInfo>& pStreamInfo,
  std::shared_ptr<IImageStreamBuffer>& rpStreamBuffer)
  -> int {
  std::unique_lock _la(mAllocateLock);
  const StreamId_T streamId = pStreamInfo->getStreamId();
  auto it = mRuntimeImageStreams.find(streamId);
  if (it == mRuntimeImageStreams.end()) {
    std::string name = "RUNTIME:" + std::string(pStreamInfo->getStreamName());
    uint32_t maxBufNum = static_cast<uint32_t>(pStreamInfo->getMaxBufNum());
    MY_LOGI("runtime allocate stream(%s) at first time! "
        "create a runtime producer: %s with maxBufNum = %u",
        pStreamInfo->toString().c_str(), name.c_str(), maxBufNum);
    auto pBufferProducer =
        std::make_shared<BufferProducerRuntime>(
            name, maxBufNum, pStreamInfo,
            Allocator(pStreamInfo,
                      generateImgParam(pStreamInfo.get()),
                      mTraceLevel));
    MY_LOGF_IF(pBufferProducer == nullptr,
        "create BufferProducerRuntime failed!");
    auto ret = mRuntimeImageStreams.emplace(streamId, pBufferProducer);
    MY_LOGF_IF(!(ret.second),
        "emplace mRuntimeImageStreams return failed!");
    it = ret.first;
  }

  int ret = 0;
  if (auto pBufferProducer = it->second) {
    ret = pBufferProducer->acquireBuffer(
              pBufferProducer->poolName(),
              rpStreamBuffer,
              pStreamInfo,
              Allocator(pStreamInfo,
                        generateImgParam(pStreamInfo.get()),
                        mTraceLevel),
              1000000 * static_cast<int64_t>(mAcquireTimeoutMS));
  }

  if (ret != 0 || rpStreamBuffer == nullptr) {
    MY_LOGE("<REQUEST> %s acquire runtime stream buffer failed!",
        pStreamInfo->toString().c_str());
    return -EINVAL;
  }
  return 0;
};


/******************************************************************************
 *
 ******************************************************************************/
auto ThisNamespace::increaseReadyCounters(
  HistoryBufferSet const& hbs, int32_t const step) -> void {
  auto increaseCounter = [this, step](auto const& vSb) {
    for (auto const& sb : vSb) {
      auto const pStreamInfo = sb->getStreamInfo();
      if (pStreamInfo) {
        mReadyStreamCounters[
          *getPoolStreams(pStreamInfo->getStreamId()).begin()] += step;
      } else {
        MY_LOGE("pStreamInfo == nullptr");
      }
    }
  };
  //
  increaseCounter(hbs.vpHalImageStreamBuffers);
}

/******************************************************************************
 *
 ******************************************************************************/
template <typename T>
auto ThisNamespace::releaseOneBufferSet(T& bufferSet) -> void {
  auto releaseBuffers = [](auto& vBuffers) {
    for (auto& buf : vBuffers) {
        releaseBuffer(buf);
    }
  };
  releaseBuffers(bufferSet.vpHalImageStreamBuffers);
  // release meta stream buffers in blocking call.
  releaseBuffers(bufferSet.vpHalMetaStreamBuffers);
  releaseBuffers(bufferSet.vpAppMetaStreamBuffers);
  releaseBuffers(bufferSet.vpHalPrivateMetaStreamBuffers);
  MY_LOGD_IF((mLogLevel > 1),
      "release [R%u F%u]", bufferSet.requestNo, bufferSet.frameNo);
}

/******************************************************************************
 *
 ******************************************************************************/
template <typename T>
auto ThisNamespace::releaseBufferSets(T& bufferSets) -> void {
  if (bufferSets.size() <= HBS_BLOCKING_RELEASE_MAX_NUM) {
    for (; !bufferSets.empty(); bufferSets.pop_front()) {
      releaseOneBufferSet(bufferSets.front());
    }
    return;
  }

  // for better performance, use FreeMetaObject to free meta stream buffers
  // when multiple buffer sets are releasing.
  for (auto& bufferSet : bufferSets) {
    for (auto& buf : bufferSet.vpHalImageStreamBuffers) {
      releaseBuffer(buf);
    }
    gFreeMetaObject.freeBufferVec(bufferSet.vpHalMetaStreamBuffers);
    gFreeMetaObject.freeBufferVec(bufferSet.vpAppMetaStreamBuffers);
    gFreeMetaObject.freeBufferVec(bufferSet.vpHalPrivateMetaStreamBuffers);
    MY_LOGD_IF((mLogLevel > 1),
      "release [R%u F%u]", bufferSet.requestNo, bufferSet.frameNo);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto ThisNamespace::tryReleaseHistoryBufferSets(
  StreamId_T streamId, int32_t const releaseCnt, bool bDumpLog) -> void {
  if (releaseCnt < 1) {
    MY_LOGE("stream(%#" PRIx64 "), bad try release count(%d)",
        streamId, releaseCnt);
    return;
  }
  MY_LOGD_IF((mLogLevel > 1),
      "stream(%#" PRIx64 "), try release count(%d) +", streamId, releaseCnt);

  auto getOneHistoryBufferSetLocked = [this](
      HistoryBufferSet& hbs, std::set<StreamId_T> const& streamSet) -> bool {
    /// This method should be called after locking mReadyLock.
    /// Release rule: FIFO & release acquired stream buffers:
    ///   find the oldest hbs in ReadyList which contains streams from the same
    ///   stream buffer pool.
    auto hbsIt = std::find_first_of(
      mReadyList.begin(), mReadyList.end(), streamSet.begin(), streamSet.end(),
      [](auto const& hbs, auto const streamId) {
        auto doContain = [streamId](auto const& vSb) {
          return std::any_of(
            vSb.begin(), vSb.end(), [streamId](auto const& sb) {
              auto const pStreamInfo = sb->getStreamInfo();
              return pStreamInfo && (pStreamInfo->getStreamId() == streamId);
            });
        };
        return hbs.isRecyclable && doContain(hbs.vpHalImageStreamBuffers);
      });

    if (hbsIt == mReadyList.end())
      return false;

    // get one history buffer set success
    increaseReadyCounters(*hbsIt, -1);
    hbs = std::move(*hbsIt);
    mReadyList.erase(hbsIt);
    return true;
  };

  auto getOneFlushHistoryBufferSetsLocked = [this](
      std::list<HistoryBufferSet>& releaseHbsList) -> bool {
    std::lock_guard<std::mutex> _l(mFlushSetLock);
    if (mFlushBufferStreamSet.empty()) {
      return true;
    }
    // if releaseHbsList already contains any of the flush stream set, return
    // directly, avoiding release too many buffers at once
    for (auto const& hbs : releaseHbsList) {
      auto bContain = std::any_of(
        hbs.vpHalImageStreamBuffers.begin(), hbs.vpHalImageStreamBuffers.end(),
        [&](auto const& sb) {
          auto pStreamInfo = sb->getStreamInfo();
          if (pStreamInfo == nullptr) {
            return false;
          }
          auto streamId = pStreamInfo->getStreamId();
          auto iter = std::find(mFlushBufferStreamSet.begin(),
                                mFlushBufferStreamSet.end(), streamId);
          return (iter != mFlushBufferStreamSet.end());
        });
      if (bContain) {
        return true;
      }
    }
    auto hbsIt = std::find_first_of(
      mReadyList.begin(), mReadyList.end(),
      mFlushBufferStreamSet.begin(), mFlushBufferStreamSet.end(),
      [](auto const& hbs, auto const streamId) {
        auto doContain = [streamId](auto const& vSb) {
          return std::any_of(
            vSb.begin(), vSb.end(), [streamId](auto const& sb) {
              auto const pStreamInfo = sb->getStreamInfo();
              return pStreamInfo && (pStreamInfo->getStreamId() == streamId);
            });
        };
        return hbs.isRecyclable && doContain(hbs.vpHalImageStreamBuffers);
      });

    if (hbsIt != mReadyList.end()) {
      MY_LOGD_IF((mLogLevel > 1), "flushed hbs: %s" ,
                 toString(*hbsIt).c_str());
      increaseReadyCounters(*hbsIt, -1);
      releaseHbsList.emplace_back(*hbsIt);
      mReadyList.erase(hbsIt);
    }
    // clear mFlushBufferStreamSet if the number of allocated buffer == config
    // target buffer for given stream id
    for (auto it = mFlushBufferStreamSet.begin();
              it != mFlushBufferStreamSet.end(); ) {
      int maxBufCount = 0, allocatedBufCount = 0;
      int err = getBufferPoolMaxBufCount(*it, maxBufCount, allocatedBufCount);
      if (err == 0 && maxBufCount == allocatedBufCount) {
        auto id = *it;
        it = mFlushBufferStreamSet.erase(it);
        MY_LOGD("configured max buffer count == allocated buffer count == %d, "
                "erase (%#" PRIx64 ") from mFlushBufferStreamSet, "
                "size of mFlushBufferStreamSet: %zu (%s)",
                maxBufCount, id, mFlushBufferStreamSet.size(),
                toString_StreamSet(mFlushBufferStreamSet).c_str());
      } else {
        it++;
      }
    }
    return true;
  };

  auto streamSet = getPoolStreams(streamId);
  {
    // Wait for select done.
    // Avoid locking mReadyList between beginSelect() and endSelect() because
    // it has possible to release the latest history buffer set that just comes
    // into mReadyList.
    std::unique_lock<std::timed_mutex> _ls(mInSelectLock, std::defer_lock);
    if (_ls.try_lock_for(std::chrono::milliseconds(10))) {
      MY_LOGD_IF((mLogLevel > 2),
          "try_lock_for mInSelectLock within timeout (10ms)");
    } else {
      MY_LOGE("try_lock_for mInSelectLock timeout (10ms). "
          "Check the critical section between beginSelect() and endSelect()");
    }

    std::list<HistoryBufferSet> releaseHbsList;
    if (releaseCnt == 1) {
      HistoryBufferSet hbs = {};
      std::unique_lock _lr(mReadyLock);
      if (getOneHistoryBufferSetLocked(hbs, streamSet)) {
        releaseHbsList.emplace_back(hbs);
      } else {
        MY_LOGW("stream(%#" PRIx64 ") getOneHistoryBufferSetLocked failed! "
            "mReadyList(#%zu)",
            streamId, mReadyList.size());
      }
      getOneFlushHistoryBufferSetsLocked(releaseHbsList);
      _lr.unlock();
      // release buffers may take times, do releasing outside the lock.
      if (!releaseHbsList.empty())
        releaseBufferSets(releaseHbsList);
    } else {
      // releaseCnt is the target buffer heap count want to release.
      // However, a BufferSet can contain more than one buffer heap from the
      // same buffer heap pool, so adjust to use releaseBufferSetCnt when
      // multiple buffer sets want to release.
      int releaseBufferSetCnt = releaseCnt;

      std::unique_lock _lr(mReadyLock);
      while (releaseBufferSetCnt > 0) {
        HistoryBufferSet hbs = {};
        if (getOneHistoryBufferSetLocked(hbs, streamSet)) {
          int streamSharedPoolCnt = 1;
          // check if multiple buffers shared the same pool.
          if (streamSet.size() > 1) {
            streamSharedPoolCnt = 0;
            for (const auto& pStreamBuf : hbs.vpHalImageStreamBuffers) {
              if (auto pStreamInfo = pStreamBuf->getStreamInfo()) {
                if (streamSet.find(pStreamInfo->getStreamId()) !=
                    streamSet.end()) {
                  // contain at least 1
                  streamSharedPoolCnt++;
                }
              }
            }
          }

          releaseHbsList.emplace_back(hbs);
          releaseBufferSetCnt -= streamSharedPoolCnt;
        } else {
          MY_LOGW("stream(%#" PRIx64 ") getOneHistoryBufferSetLocked failed! "
              "mReadyList(#%zu)",
              streamId, mReadyList.size());
          break;
        }
      }
      getOneFlushHistoryBufferSetsLocked(releaseHbsList);
      _lr.unlock();
      // release buffers may take times, do releasing outside the lock.
      MY_LOGD("stream(%#" PRIx64 "), release bufferHeap count(%d), "
        "release bufferSet count(%zu)",
          streamId, releaseCnt, releaseHbsList.size());
      releaseBufferSets(releaseHbsList);

      if (releaseHbsList.size() == releaseCnt) {
        // all release success, return directly.
        return;
      }
    }
  }

  // dump pool info when try release failed.
  if (bDumpLog) {
    std::ostringstream oss;
    oss << std::hex;
    for (auto s : streamSet)
      oss << s << " ";
    MY_LOGD("stream(%#" PRIx64 "): no {%s} in ReadyList",
        streamId, oss.str().c_str());
    ULogPrinter printer(__ULOG_MODULE_ID, LOG_TAG, DetailsType::DETAILS_DEBUG);
    dumpBufferPools(printer);
    dumpBufferState(printer);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto
ThisNamespace::
triggerBufferPool(StreamId_T id) -> int32_t {
  auto pConfigImageStream = queryConfigImageStream(id);
  int err = 0;
  if (pConfigImageStream != nullptr &&
      pConfigImageStream->pAllocStreamInfo != nullptr) {
    auto pAllocatorStreamInfo = pConfigImageStream->pAllocStreamInfo;
    auto pPool = pConfigImageStream->pPool;
    if (pAllocatorStreamInfo->getAllocOnDemand() == true
        && pPool != nullptr) {
      // disable allocating buffers in blocking call by setting minimum number
      // of buffers to 0.
      err = pPool->initProducer(
                      pAllocatorStreamInfo->getMaxBufNum(),
                      0  /*pAllocatorStreamInfo->getMinInitBufNum()*/,
                      Allocator(
                          pAllocatorStreamInfo,
                          generateImgParam(pAllocatorStreamInfo.get()),
                          mTraceLevel));
    }
  }
  return err;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
ThisNamespace::
beginFlushHistoryBufferSets(StreamId_T const& id) -> int32_t {
  std::lock_guard<std::mutex> _l(mFlushSetLock);
  mFlushBufferStreamSet.emplace(id);

  MY_LOGD("begin flush stream %#" PRIx64 ", "
          "size of mFlushBufferStreamSet: %zu (%s)",
          id, mFlushBufferStreamSet.size(),
          toString_StreamSet(mFlushBufferStreamSet).c_str());
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
ThisNamespace::
endFlushHistoryBufferSets(StreamId_T const& id) -> int32_t {
  std::lock_guard<std::mutex> _l(mFlushSetLock);

  auto iter = mFlushBufferStreamSet.find(id);
  if (iter != mFlushBufferStreamSet.end()) {
    mFlushBufferStreamSet.erase(iter);
    MY_LOGD("end flush stream %#" PRIx64 ", "
            "size of mFlushBufferStreamSet: %zu",
            id, mFlushBufferStreamSet.size());
  }
  return 0;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
ThisNamespace::
updateBufferPoolMaxBufCount(
  StreamId_T id, int32_t& maxBuf) -> int32_t {
  auto pConfigImageStream = queryConfigImageStream(id);
  int err = 0;
  if (pConfigImageStream != nullptr &&
      pConfigImageStream->pAllocStreamInfo != nullptr) {
    if (auto pPool = pConfigImageStream->pPool) {
      if (!pPool->isPoolInited()) {
        MY_LOGE("Stream(%s) update maximum buffer count before init pool",
                pConfigImageStream->pAllocStreamInfo->toString().c_str());
        return -EINVAL;
      }
      int32_t currentMaxBuf = 0;
      err = pPool->getMaxBuffer(currentMaxBuf);
      if (err != 0) {
        MY_LOGE("Stream(%s) getMaxBuffer failed!",
            pConfigImageStream->pAllocStreamInfo->toString().c_str());
      }

      if (currentMaxBuf != maxBuf) {
        err = pPool->setMaxBufferCount(maxBuf);
        if (maxBuf == 0) {
          // user update max buffer count to 0, flush hbs
          beginFlushHistoryBufferSets(id);
        } else {
          // user update max buffer count to non 0, the given stream id should
          // not be in mFlushBufferStreamSet
          endFlushHistoryBufferSets(id);
        }
      } else {
        MY_LOGW("Stream(%s) has already been set to maxBufCount = %d",
            pConfigImageStream->pAllocStreamInfo->toString().c_str(), maxBuf);
      }
    }
  }
  return err;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
ThisNamespace::
getBufferPoolMaxBufCount(
  StreamId_T id, int32_t& maxBuf,
  int32_t& allocatedCount) -> int32_t {
  auto pConfigImageStream = queryConfigImageStream(id);
  int err = 0;
  if (pConfigImageStream != nullptr &&
      pConfigImageStream->pAllocStreamInfo != nullptr) {
    if (auto pPool = pConfigImageStream->pPool) {
      auto err1 = pPool->getMaxBuffer(maxBuf);
      if (err1 != 0) {
        MY_LOGE("getMaxBuffer failed!");
        err = err1;
      }

      auto err2 = pPool->getAllocatedBuffer(allocatedCount);
      if (err2 != 0) {
        MY_LOGE("getAllocatedBuffer failed!");
        err = err2;
      }
    }
  }
  return err;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
ThisNamespace::
requestStreamBuffer(
  requestStreamBuffer_cb cb,
  RequestStreamBuffer const& arg)
  -> int {
  auto trace = [this](auto const& arg, char const* title) {
    if (mTraceLevel > 1) {
      std::string titleStr = (title == nullptr) ? "" : title;
      std::string streamNameStr = (arg.streamInfo->getStreamName() == nullptr) ?
                                  "" : arg.streamInfo->getStreamName();
      CAM_TRACE_NAME(!CAM_TRACE_ENABLED()?"":
        (titleStr + " requestStreamBuffer " + streamNameStr +
        "|request:" + std::to_string(arg.requestNo) +
        " frame:" + std::to_string(arg.frameNo)).c_str());
    }
  };

  //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
  int err = -EINVAL;
  auto pStreamInfo = std::const_pointer_cast<IImageStreamInfo>(arg.streamInfo);
  auto const streamId = pStreamInfo->getStreamId();
  std::shared_ptr<IImageStreamBuffer> rpImageStreamBuffer;

  auto pConfigImageStream = queryConfigImageStream(streamId);
  if (pConfigImageStream == nullptr) {
    MY_LOGE("[requestNo:%u frameNo:%u] Couldn't find %#" PRIx64 "",
      arg.requestNo, arg.frameNo, streamId);
    return err;
  }

  switch (pConfigImageStream->attribute) {
  case IFrameBufferManager::Attribute::APP_IMAGE_PROVIDER: {
    auto pProvider = pConfigImageStream->pProvider;
    {
      trace(arg, "APP_IMAGE_PROVIDER");
      err = pProvider->requestStreamBuffer(
              [&](auto const& sb){
                  rpImageStreamBuffer = sb;
                  cb(rpImageStreamBuffer);
              },
              IImageStreamBufferProvider::RequestStreamBuffer{
                  .pStreamInfo = pStreamInfo,
                  .timeout = UINT64_MAX,
                  .requestNo = arg.requestNo,
              });
    }
    }break;

  case IFrameBufferManager::Attribute::HAL_IMAGE_PROVIDER: {
    if ( !isSameAllocLayout(pConfigImageStream->pStreamInfo.get(),
                            pStreamInfo.get()) ) {
      MY_LOGD("[requestNo:%u frameNo:%u] PROVIDER -> RUNTIME "
              "due to alloc layout change", arg.requestNo, arg.frameNo);
      {
        trace(arg, "PROVIDER -> RUNTIME");
        err = allocateHalImageStreamBufferRuntime(
                pStreamInfo, rpImageStreamBuffer);
        cb(rpImageStreamBuffer);
      }
    } else {
      auto pProvider = pConfigImageStream->pProvider;
      {
        trace(arg, "HAL_IMAGE_PROVIDER");
        err = pProvider->requestStreamBuffer(
                [&](auto const& sb){
                    rpImageStreamBuffer = sb;
                    cb(rpImageStreamBuffer);
                },
                IImageStreamBufferProvider::RequestStreamBuffer{
                    .pStreamInfo = pStreamInfo,
                    .timeout = UINT64_MAX,
                    .requestNo = arg.requestNo,
                });
      }
      //
      if (rpImageStreamBuffer != nullptr &&
          rpImageStreamBuffer->getStreamInfo() != pStreamInfo) {
        rpImageStreamBuffer->replaceStreamInfo(pStreamInfo);
      }
    }
    }break;

  case IFrameBufferManager::Attribute::HAL_IMAGE_POOL: {
    if ( !isSameAllocLayout(pConfigImageStream->pStreamInfo.get(),
                            pStreamInfo.get()) ) {
      MY_LOGD("[requestNo:%u frameNo:%u] POOL -> RUNTIME "
              "due to alloc layout change", arg.requestNo, arg.frameNo);
      {
        trace(arg, "POOL -> RUNTIME");
        err = allocateHalImageStreamBufferRuntime(
                pStreamInfo, rpImageStreamBuffer);
        cb(rpImageStreamBuffer);
      }
    } else {
      if (auto pPool = pConfigImageStream->pPool) {
        trace(arg, "POOL");
        MY_LOGD_IF((mLogLevel > 1),
                  "[requestNo:%u frameNo:%u] acquireFromPool (%s)",
                  arg.requestNo, arg.frameNo, pPool->poolName());
        err = pPool->acquireFromPool(
                  pPool->poolName(),
                  rpImageStreamBuffer,
                  1000000 * static_cast<int64_t>(mAcquireTimeoutMS));
        cb(rpImageStreamBuffer);
      } else {
        MY_LOGE("cannot get pConfigImageStream->pPool");
        err = -ENOMEM;
      }
      //
      if (rpImageStreamBuffer != nullptr &&
          rpImageStreamBuffer->getStreamInfo() != pStreamInfo) {
        rpImageStreamBuffer->replaceStreamInfo(pStreamInfo);
      }
    }
    }break;

  case IFrameBufferManager::Attribute::HAL_IMAGE_RUNTIME: {
    {
      trace(arg, "RUNTIME");
      err = allocateHalImageStreamBufferRuntime(
              pStreamInfo, rpImageStreamBuffer);
      cb(rpImageStreamBuffer);
    }
    }break;

  default: {
    MY_LOGE("[requestNo:%u frameNo:%u] Unsupported attribute:%s for %s",
            arg.requestNo, arg.frameNo,
            toString(pConfigImageStream->attribute).c_str(),
            toString_ConfigImageStream(*pConfigImageStream).c_str());
    }break;
  }
  //
  MY_LOGE_IF(0 != err || rpImageStreamBuffer == nullptr,
    "[requestNo:%u frameNo:%u] err:%d(%s) %s",
    arg.requestNo, arg.frameNo, err, ::strerror(-err),
    toString_ConfigImageStream(*pConfigImageStream).c_str());
  return err;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
ThisNamespace::addSharedImage(
  std::shared_ptr<IImageStreamBuffer>&& src,
  std::vector<std::shared_ptr<IImageStreamBuffer>>& target) -> void {
  // share images (pool/runtime)
  auto pStreamInfo = src->getStreamInfo();
  auto const streamId = pStreamInfo->getStreamId();
  auto pConfigImageStream = queryConfigImageStream(streamId);
  if (pConfigImageStream != nullptr) {
    if (pConfigImageStream->attribute ==
        IFrameBufferManager::Attribute::HAL_IMAGE_POOL) {
      auto pPool = pConfigImageStream->pPool;
      if (auto newSb = pPool->shareSB(src)) {
        target.emplace_back(newSb);
      }
    } else {
      MY_LOGW("Fail to share image (%#" PRIx64 ":%s, attribute:%s) ", streamId,
              pStreamInfo->getStreamName(),
              toString(pConfigImageStream->attribute).c_str());
    }
  } else {
    MY_LOGE("couldn't find %#" PRIx64 "", streamId);
  }
}

auto
ThisNamespace::addSharedImages(
  std::vector<std::shared_ptr<IImageStreamBuffer>> const& src,
  std::vector<std::shared_ptr<IImageStreamBuffer>>& target) -> void {
  for (auto const& sb : src) {
    std::shared_ptr<IImageStreamBuffer> c = sb;
    addSharedImage(std::move(c), target);
  }
}


/******************************************************************************
 *
 ******************************************************************************/
auto
ThisNamespace::addCopiedMeta(
  std::shared_ptr<IMetaStreamBuffer>&& src,
  std::vector<std::shared_ptr<IMetaStreamBuffer>>& target) -> void {
  auto pStreamInfo =
      std::const_pointer_cast<IMetaStreamInfo>(src->getStreamInfo());
  auto const streamId = pStreamInfo->getStreamId();
  IMetadata* metadata = src->tryReadLock(LOG_TAG);
  MY_LOGF_IF(metadata == nullptr, "fail to lock metaSB(%#" PRIx64 ")",
             streamId);
  IMetadata newMeta(*metadata);
  src->unlock(LOG_TAG, metadata);
  auto newSb = NSCam::v3::Utils::makeHalMetaStreamBuffer(
      NSCam::v3::Utils::MakeHalMetaStreamBuffer{.pStreamInfo = pStreamInfo,
                                                .metadata = &newMeta});
  if (newSb) {
    target.emplace_back(newSb);
  } else {
    MY_LOGW("Fail to copy meta (%#" PRIx64 ")", streamId);
  }
}

auto
ThisNamespace::addCopiedMetas(
  std::vector<std::shared_ptr<IMetaStreamBuffer>> const& src,
  std::vector<std::shared_ptr<IMetaStreamBuffer>>& target) -> void {
  for (auto const& sb : src) {
    std::shared_ptr<IMetaStreamBuffer> c = sb;
    addCopiedMeta(std::move(c), target);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto
ThisNamespace::
returnResult(
  ReturnResult const& arg)
  -> void {
  std::ostringstream oss, *pOss = ((mLogLevel > 1) ? &oss : nullptr);

  if (pOss) {
      (*pOss) << "[R" << arg.requestNo << " F" << arg.frameNo << "]"
              << "TS:" << arg.sensorTimestamp
              << ' ' << (arg.isFrameDestroyed ? 'X' : ' ');
  }
  //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
  // Lambda Functions
  //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
  auto releaseBuffers = [pOss](auto pBuffers) {
    if (pBuffers != nullptr) {
      for (auto& buf : *pBuffers) {
        if (buf != nullptr) {
          if (nullptr != pOss && nullptr != buf->getName()) {
            (*pOss) << ' ' << buf->getName() << "(X) ";  // release
          }
          releaseBuffer(buf);
        }
      }
      pBuffers->clear();
    }
  };
  //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

  bool addToReadyList = false;
  InFlightBufferSet tmp;
  if (!arg.isReturnToPool) {
    std::scoped_lock _li(mInFlightLock);
    auto pInFlight = find_if(mInFlightList.begin(), mInFlightList.end(),
                            [&arg](auto const& fbs) {
                              return fbs.frameNo == arg.frameNo;
                            });

    if (pInFlight != mInFlightList.end()) {
      /**
       * trackImageBuffers will save hal image buffers found in trackParams with
       * shallow-copy.
       * note: non-tracked buffers will be release in `releaseBuffers()`.
       */
      auto trackImageBuffers = [this, pOss, pInFlight]
          (auto pSrcList, auto& destVec, auto const& checkList) {
        if (pSrcList != nullptr) {
          for (auto it = (*pSrcList).begin(); it != (*pSrcList).end(); ) {
            auto const streamId = (*it)->getStreamInfo()->getStreamId();
            if (checkList.find(streamId) != checkList.end()) {
              if (nullptr != pOss && nullptr != (*it)->getName()) {
                (*pOss) << ' ' << (*it)->getName() << "(O) ";  // save
              }
              // destVec.push_back(std::move(*it));
              addSharedImage(std::move(*it), destVec);
              (pInFlight->trackCnt)--;
              // buffers left in SrcList will return to pool during
              // `releaseBuffers()`.
              it = (*pSrcList).erase(it);
            } else {
              ++it;
            }
          }
        }
      };
      /**
       * trackMetaBuffers will save hal/app meta buffers found in trackParams
       * with deep-copy.
       * note: non-tracked buffers will be release in `releaseBuffers()`.
       */
      auto trackMetaBuffers = [this, pOss, pInFlight]
          (auto pSrcList, auto& destVec, auto const& checkList) {
        if (pSrcList != nullptr) {
          for (auto it = (*pSrcList).begin(); it != (*pSrcList).end(); ) {
            auto const streamId = (*it)->getStreamInfo()->getStreamId();
            if (checkList.find(streamId) != checkList.end()) {
              if (nullptr != pOss && nullptr != (*it)->getName()) {
                (*pOss) << ' ' << (*it)->getName() << "(O) ";  // save
              }
              // destVec.push_back(std::move(*it));
              addCopiedMeta(std::move(*it), destVec);
              (pInFlight->trackCnt)--;
              // buffers left in SrcList will return to pool during
              // `releaseBuffers()`.
              it = (*pSrcList).erase(it);
            } else {
              ++it;
            }
          }
        }
      };
      //~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
      if (pInFlight->sensorTimestamp == 0 && arg.sensorTimestamp > 0)
        pInFlight->sensorTimestamp = arg.sensorTimestamp;

      // save hal images: producer users release.
      // buffer heap user count +1 for tracked buffers.
      trackImageBuffers(arg.pHalImageStreamBuffersO,
                        pInFlight->vpHalImageStreamBuffers,
                        pInFlight->trackParams->halImageStreams);
      trackMetaBuffers(arg.pHalMetaStreamBuffers,
                       pInFlight->vpHalMetaStreamBuffers,
                       pInFlight->trackParams->halMetaStreams);
      trackMetaBuffers(arg.pAppMetaStreamBuffers,
                       pInFlight->vpAppMetaStreamBuffers,
                       pInFlight->trackParams->appMetaStreams);
      trackMetaBuffers(arg.pHalPrivateMetaStreamBuffers,
                       pInFlight->vpHalPrivateMetaStreamBuffers,
                       pInFlight->trackParams->halPrivateMetaStreams);

      if (arg.isFrameDestroyed && (pInFlight->trackCnt > 0)) {
        MY_LOGI(
            "[requestNo:%u frameNo:%u] "
            "isFrameDestroyed(%d), but still have #%zu left",
            arg.requestNo, arg.frameNo, arg.isFrameDestroyed,
            pInFlight->trackCnt);
        // mark as error frame, releaseOneBufferSet in addToReadyList
        // pInFlight->sensorTimestamp = 0;
        // redirect to move to addToReadyList
        pInFlight->trackCnt = 0;
      }

      if (pInFlight->trackCnt == 0) {  // move to ReadyList
        if (mLogLevel >= 3)
          MY_LOGD("erase frameNo=%d from mInFlightList", pInFlight->frameNo);
        tmp = std::move(*pInFlight);
        mInFlightList.erase(pInFlight);
        addToReadyList = true;
      }
    }
  }

  // hal images: all users release.
  // buffer heap user count -1 for both tracked/non-tracked buffers.
  releaseBuffers(arg.pHalImageStreamBuffers);
  releaseBuffers(arg.pHalMetaStreamBuffers);
  releaseBuffers(arg.pAppMetaStreamBuffers);
  releaseBuffers(arg.pHalPrivateMetaStreamBuffers);

  if (addToReadyList) {
    if (tmp.sensorTimestamp == 0 /* error frame */ ||
        tmp.vpHalImageStreamBuffers.empty() /* has no hal image buffer */) {
      if (pOss) {
        (*pOss) << " => release bufferSet (TS: " << tmp.sensorTimestamp << ")";
      }
      MY_LOGE_IF(!tmp.trackParams->isRecyclable,
                 "release un-recyclable frame! (due to error)");
      releaseOneBufferSet(tmp);
    } else {
      std::scoped_lock _lr(mReadyLock);
      auto it = mReadyList.insert(
        targetLikelyBack(mReadyList, tmp.sensorTimestamp),
        HistoryBufferSet{
          .frameNo = tmp.frameNo,
          .requestNo = tmp.requestNo,
          .sensorTimestamp = tmp.sensorTimestamp,
          .isRecyclable = tmp.trackParams->isRecyclable,
          .vpHalImageStreamBuffers = std::move(tmp.vpHalImageStreamBuffers),
          .vpHalMetaStreamBuffers = std::move(tmp.vpHalMetaStreamBuffers),
          .vpAppMetaStreamBuffers = std::move(tmp.vpAppMetaStreamBuffers),
          .vpHalPrivateMetaStreamBuffers =
            std::move(tmp.vpHalPrivateMetaStreamBuffers),
        });
      increaseReadyCounters(*it, 1);

      if (pOss) {
        (*pOss) << " => move to ReadyList";
      }
    }
  }

  MY_LOGD_IF(pOss, "%s", (*pOss).str().c_str());
}


/******************************************************************************
 *
 ******************************************************************************/
auto ThisNamespace::trackFrameResult(TrackFrameResult const& arg) -> int {
  if (arg.trackParams && (arg.trackParams->halImageStreams.size() ||
                          arg.trackParams->halMetaStreams.size() ||
                          arg.trackParams->appMetaStreams.size())) {
    {
      std::scoped_lock _li(mInFlightLock);
      mInFlightList.emplace_back(arg.frameNo, arg.requestNo, arg.trackParams);
    }
    MY_LOGD_IF((mLogLevel > 1), "[R%u F%u] track:%s", arg.requestNo,
               arg.frameNo, toString(*arg.trackParams).c_str());
  } else {
    MY_LOGD_IF((mLogLevel > 1), "[R%u F%u] no streams to track", arg.requestNo,
               arg.frameNo);
  }
  return 0;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
ThisNamespace::
enableFrameResultRecyclable(
  uint32_t frameNo,
  bool forceToRecycle) -> void {
  MY_LOGE_IF((mLogLevel > 1), "TODO - frameNo:%u forceToRecycle:%d",
    frameNo, forceToRecycle);
}


/******************************************************************************
 *
 ******************************************************************************/
auto
ThisNamespace::
beginSelect() -> std::list<HistoryBufferSet> {
  MY_LOGD_IF((mLogLevel > 2), "in selection +");
  // beginSelect() and endSelect() should be called in a pair.
  mInSelectLock.lock();

  std::list<HistoryBufferSet> destList;
  {
    std::scoped_lock _lr(mReadyLock);
    destList.splice(destList.begin(), mReadyList);
    for (auto const& hbs : destList) {
      increaseReadyCounters(hbs, -1);
    }
  }
  return destList;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
ThisNamespace::
endSelect() -> void {
  // beginSelect() and endSelect() should be called in a pair.
  mInSelectLock.unlock();
  MY_LOGD_IF((mLogLevel > 2), "in selection -");
}


/******************************************************************************
 *
 ******************************************************************************/
auto
ThisNamespace::
returnUnselectedSet(
  ReturnUnselectedSet&& arg)
  -> void {
  MY_LOGD_IF((mLogLevel > 1), "[R%u F%u] welcome back, %s",
    arg.hbs.requestNo, arg.hbs.frameNo, arg.keep ? "keep" : "release");
  if (arg.keep == false) {
    releaseOneBufferSet(arg.hbs);
  } else {
    std::scoped_lock _lr(mReadyLock);
    increaseReadyCounters(arg.hbs, 1);
    mReadyList.insert(
      targetLikelyFront(mReadyList, arg.hbs.sensorTimestamp),
      std::move(arg.hbs));
  }
}


/******************************************************************************
 *
 ******************************************************************************/
auto ThisNamespace::cloneHBS(HistoryBufferSet const& sourceHbs)
    -> HistoryBufferSet {
  HistoryBufferSet targetHbs{.frameNo = sourceHbs.frameNo,
                             .requestNo = sourceHbs.requestNo,
                             .sensorTimestamp = sourceHbs.sensorTimestamp};
  // share images (pool/runtime)
  addSharedImages(sourceHbs.vpHalImageStreamBuffers,
                  targetHbs.vpHalImageStreamBuffers);
  // copy metas
  addCopiedMetas(sourceHbs.vpHalMetaStreamBuffers,
                 targetHbs.vpHalMetaStreamBuffers);
  addCopiedMetas(sourceHbs.vpAppMetaStreamBuffers,
                 targetHbs.vpAppMetaStreamBuffers);
  addCopiedMetas(sourceHbs.vpHalPrivateMetaStreamBuffers,
                 targetHbs.vpHalPrivateMetaStreamBuffers);
  //
  MY_LOGD("cloned HBS=%s", toString(targetHbs).c_str());
  return targetHbs;
}

/******************************************************************************
 *
 ******************************************************************************/
auto ThisNamespace::peekInflights() const
    -> std::map<uint32_t,
       std::map<uint32_t, std::shared_ptr<TrackFrameResultParams const>>> {
  std::map<uint32_t, std::map<uint32_t,
           std::shared_ptr<TrackFrameResultParams const>>> out;
  std::scoped_lock _l(mInFlightLock);
  for (auto const& fbs : mInFlightList) {
    std::map<uint32_t,
             std::shared_ptr<TrackFrameResultParams const>> trackParam;
    trackParam.emplace(fbs.requestNo, fbs.trackParams);
    out.emplace(fbs.frameNo, trackParam);
  }
  return out;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
ThisNamespace::
debuggeeName() const -> std::string {
  static const std::string
  s{"NSCam::v3::IFrameBufferManager"};
  return s;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
ThisNamespace::
debug(
  IPrinter* printer,
  const std::vector<std::string>& options __unused)
  -> void {
  // @TODO(MTK)
  dumpState(*printer);
}


};  // namespace NSCam::v3::pipeline

