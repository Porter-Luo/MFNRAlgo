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

#define LOG_TAG "MtkCam/IspTuningDataPackNode"

#include <mtkcam-interfaces/pipeline/hwnode/IspTuningDataPackNode.h>
#include <mtkcam-interfaces/pipeline/stream/IStreamBuffer.h>
#include <mtkcam-interfaces/pipeline/stream/IStreamInfo.h>
#include <mtkcam-interfaces/pipeline/utils/packutils/PackUtils_v2.h>
#include <mtkcam-interfaces/utils/hw/IFDContainer.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/utils/std/common.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <sys/prctl.h>
#include <sys/resource.h>
#include <stdio.h>
#include <stdlib.h>
#include "BaseNode.h"
#include "MyUtils.h"
//
#include <atomic>
#include <thread>
#include <unordered_map>
#include <list>
#include <vector>
#include <memory>
//
using NSCam::MERROR;
using mcam::IImageBuffer;
using NSCam::StreamId_T;
using NSCam::IMetadata;
using mcam::IImageBufferAllocator;
using NSCam::IFDContainer;
using mcam::IImageBufferHeap;
using NSCam::Type2Type;
using NSCam::v3::IImageStreamBuffer;
using NSCam::v3::IImageStreamInfo;
using NSCam::v3::IMetaStreamInfo;
using NSCam::v3::IStreamInfo;
using NSCam::v3::IMetaStreamBuffer;
using NSCam::v3::IUsersManager;
using NSCam::v3::IStreamBufferSet;
using NSCam::v3::STREAM_BUFFER_STATUS;
using NSCam::v3::pipeline::IOMap;
using NSCam::v3::pipeline::IPipelineFrame;
using NSCam::v3::pipeline::IPipelineNode;
using NSCam::v3::pipeline::BaseNode;
using NSCam::v3::pipeline::IspTuningDataPackNode;
using NSCam::v3::PackUtilV2::IIspTuningDataPackUtil;
using NSCam::Utils::ULog::MOD_PIPELINE_P1RAWPACK_NODE;
using NSCam::Utils::ULog::MOD_PIPELINE_P2RAWPACK_NODE;
using NSCam::Utils::ULog::MOD_PIPELINE_P2YUVPACK_NODE;
using ImgParam = mcam::IImageBufferAllocator::ImgParam;

/******************************************************************************
 *
 ******************************************************************************/
#define ISPPACKTHREAD_NAME ("Cam@IspPack")
#define ISPPACKTHREAD_POLICY (SCHED_OTHER)
#define ISPPACKTHREAD_PRIORITY (0)

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGV(mModuleId,      \
                      "[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGD(mModuleId,      \
                      "[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGI(mModuleId,      \
                      "[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGW(mModuleId,      \
                      "[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGE(mModuleId,      \
                      "[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOG_FATAL(mModuleId, \
                      "[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOG_FATAL(mModuleId, \
                      "[%s] " fmt, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGA_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGA(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGF_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGF(__VA_ARGS__);   \
    }                         \
  } while (0)

#define FUNC_START MY_LOGD("+")
#define FUNC_END MY_LOGD("-")

#define INIT_PACK_BUFFER_SIZE_FOR_RAW (8 * 1024 * 1024)
#define INIT_PACK_BUFFER_SIZE_FOR_YUV (8 * 1024 * 1024)
#define MIN_INCREASE_PACK_BUFFER_SIZE (8 * 1024 * 1024)

/******************************************************************************
 *
 ******************************************************************************/
class IspTuningDataPackNodeImp : public BaseNode, public IspTuningDataPackNode {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Implementations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  //// Definitions.
  typedef std::shared_ptr<IPipelineFrame> QueNode_T;
  typedef std::list<QueNode_T> Que_T;

 protected:
  class PackThread {
   public:
    explicit PackThread(IspTuningDataPackNodeImp* pNodeImp)
    : mpNodeImp(pNodeImp) {
      mthread = std::thread([this] { threadLoop(); });
    }
    ~PackThread() {}

   public:
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    //  Thread Interface.
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
   public:
    // Ask this object's thread to exit. This function is asynchronous, when the
    // function returns the thread might still be running. Of course, this
    // function can be called from a different thread.
    void requestExit();
    // Good place to do one-time initializations
    bool readyToRun();
    void join();
    void threadLoop();

   private:
    IspTuningDataPackNodeImp* mpNodeImp;
    std::thread mthread;
    ModuleId mModuleId = mpNodeImp->mModuleId;
  };
  //
 public:
  IspTuningDataPackNodeImp();

  ~IspTuningDataPackNodeImp();

  virtual MERROR config(ConfigParams const& rParams);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  IPipelineNode Interface.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  virtual MERROR init(InitParams const& rParams);

  virtual MERROR uninit();

  virtual MERROR flush();

  virtual MERROR flush(std::shared_ptr<IPipelineFrame> const& pFrame);

  virtual MERROR queue(std::shared_ptr<IPipelineFrame> pFrame);

 protected:
  MERROR allocateInternalBuffer(size_t allocateSize);
  MVOID releaseInternalBuffer();

 protected:
  MERROR onDequeRequest(std::shared_ptr<IPipelineFrame>& rpFrame);

  MVOID onProcessFrame(std::shared_ptr<IPipelineFrame> const& pFrame);

  MERROR unlockImgStream(std::shared_ptr<IPipelineFrame> const& pFrame,
                         std::shared_ptr<IImageStreamBuffer>& pStreamBuffer,
                         std::shared_ptr<mcam::IImageBuffer>& pImageBuffer,
                         MBOOL const isOut = MFALSE,
                         MBOOL const packSuccess = MFALSE);

  MVOID waitForRequestDrained();

  MERROR getImageBufferAndLock(
      std::shared_ptr<IPipelineFrame> const& pFrame,
      StreamId_T const streamId,
      std::shared_ptr<IImageStreamInfo> const streamInfo,
      std::shared_ptr<IImageStreamBuffer>& rpStreamBuffer,
      std::shared_ptr<mcam::IImageBuffer>& rpImageBuffer,
      MBOOL const isOutStream);

  MERROR errorHandle(std::shared_ptr<IPipelineFrame> const& pFrame);

  MVOID unlockImage(std::shared_ptr<IImageStreamBuffer>& rpStreamBuffer,
                    std::shared_ptr<mcam::IImageBuffer>& rpImageBuffer);

  MERROR getMetadataAndLock(std::shared_ptr<IPipelineFrame> const& pFrame,
                            StreamId_T const streamId,
                            MBOOL isOut,
                            std::shared_ptr<IMetaStreamBuffer>& rpStreamBuffer,
                            IMetadata*& rpMetadata);

  MVOID returnMetadataAndUnlock(
      std::shared_ptr<IPipelineFrame> const& pFrame,
      StreamId_T const streamId,
      std::shared_ptr<IMetaStreamBuffer> rpStreamBuffer,
      IMetadata* rpMetadata,
      MBOOL isOut = MFALSE,
      MBOOL success = MTRUE);

 protected:
  bool threadSetting();

 protected:
  MERROR processFrameWithIOMap(std::shared_ptr<IPipelineFrame> const& pFrame,
                               MINT32 id,
                               IOMap const& imageIOMap,
                               IOMap const& imageMetaMap);
  MBOOL processOnePackIOMapInfo(IOMap& metaIOMap,
                                IOMap& imageIOMap,
                                MINT32& id,
                                IOMap& packedImageIOMap,
                                IOMap& packedMetaIOMap);
  MERROR releaseAllBuffers(std::shared_ptr<IPipelineFrame> const& pFrame,
                           IPipelineFrame::IOMaps const& IOMapSet);

 protected:  //// Data Members. (Request Queue)
  mutable std::mutex mRequestQueueLock;
  std::condition_variable mRequestQueueCond;
  Que_T mRequestQueue;
  MBOOL mbRequestDrained;
  std::condition_variable mbRequestDrainedCond;
  MBOOL mbRequestExit;

 private:
  std::unordered_map<MINT32, struct ConfigParams::PackStreamInfo>
      mpvStreamInfoMap;
  std::shared_ptr<PackThread> mpPackThread;
  std::shared_ptr<mcam::IImageBuffer> mpInternalPackBuffer;
  size_t mInternalPackBufferSize;
  ssize_t mDebugBufferSize;
  MINT32 mLogLevel;
  SrcType mSourceType;
  MINT32 mEnablePackTuningToMeta = 0;
  ModuleId mModuleId = MOD_PIPELINE_P1RAWPACK_NODE;
};

/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<IspTuningDataPackNode> IspTuningDataPackNode::createInstance() {
  return std::make_shared<IspTuningDataPackNodeImp>();
}

/******************************************************************************
 *
 ******************************************************************************/
IspTuningDataPackNodeImp::IspTuningDataPackNodeImp()
    : BaseNode(),
      IspTuningDataPackNode(),
      mbRequestDrained(MFALSE),
      mbRequestExit(MFALSE),
      mpPackThread(nullptr),
      mpInternalPackBuffer(NULL),
      mInternalPackBufferSize(0),
      mLogLevel(0),
      mSourceType(YuvFromP2) {
  mNodeName = "IspTuningDataPackNode";  // default name
  mLogLevel = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.log", 0);
  if (mLogLevel == 0) {
    mLogLevel = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.log.IspTuningDataPackNode", 0);
  }

  mDebugBufferSize = NSCam::Utils::Properties::property_get_int32(
            "vendor.debug.camera.packtuning.bufSize", -1);
  mEnablePackTuningToMeta = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.packtuning.packToMeta", 0);
}

/******************************************************************************
 *
 ******************************************************************************/
IspTuningDataPackNodeImp::~IspTuningDataPackNodeImp() {}

/******************************************************************************
 *
 ******************************************************************************/
static inline MBOOL isStream(std::shared_ptr<IStreamInfo> pStreamInfo,
                             StreamId_T streamId) {
  return pStreamInfo.get() && pStreamInfo->getStreamId() == streamId;
}

/******************************************************************************
 *
 ******************************************************************************/
static inline MBOOL isStream(
    std::vector<std::shared_ptr<IImageStreamInfo>> pvStreamInfo,
    StreamId_T streamId) {
  std::vector<std::shared_ptr<IImageStreamInfo>>::iterator it =
      pvStreamInfo.begin();
  while (it != pvStreamInfo.end()) {
    if (isStream((*it), streamId))
      return MTRUE;
    it++;
  }
  return MFALSE;
}
/******************************************************************************
 *
 ******************************************************************************/
static inline MBOOL isStream(
    std::vector<std::shared_ptr<IMetaStreamInfo>> pvStreamInfo,
    StreamId_T streamId) {
  std::vector<std::shared_ptr<IMetaStreamInfo>>::iterator it =
      pvStreamInfo.begin();
  while (it != pvStreamInfo.end()) {
    if (isStream((*it), streamId))
      return MTRUE;
    it++;
  }
  return MFALSE;
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
IspTuningDataPackNodeImp::allocateInternalBuffer(size_t allocateSize) {
  mcam::IImageBufferAllocator::ImgParam imgParam(NSCam::eImgFmt_BLOB,
                                           NSCam::MSize(allocateSize, 1),
                                           mcam::eBUFFER_USAGE_SW_MASK);
  mpInternalPackBuffer =
    mcam::IImageBufferAllocator::alloc("IspPack",
                                       "InternalPackBuffer",
                                       imgParam);
  if (mpInternalPackBuffer.get() == 0) {
    MY_LOGE("NULL Buffer");
    return -1;
  }
  if (!mpInternalPackBuffer->lockBuf("mpInternalPackBuffer",
                                     (mcam::eBUFFER_USAGE_SW_MASK))) {
    MY_LOGE("lock Buffer failed");
    return -1;
  }
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
MVOID
IspTuningDataPackNodeImp::releaseInternalBuffer() {
  if (mpInternalPackBuffer != NULL) {
    mpInternalPackBuffer->unlockBuf("mpInternalPackBuffer");
    mpInternalPackBuffer = NULL;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
IspTuningDataPackNodeImp::init(InitParams const& rParams) {
  switch (rParams.nodeId) {
#define _ADD_MODULE_(_node_, _module_)                                  \
  case NSCam::v3::eNODEID_##_node_##IspTuningDataPackNode: {      \
    mModuleId = MOD_PIPELINE_##_module_##PACK_NODE; \
  } break;

  _ADD_MODULE_(P1Raw, P1RAW);
  _ADD_MODULE_(P2Raw, P2RAW);
  _ADD_MODULE_(P2Yuv, P2YUV);
  default: {MY_LOGW("Unknown Pack Node, use default module Id: P1RAW"); } break;

#undef _ADD_MODULE_
  }
  FUNC_START;
  //
  mOpenId = rParams.openId;
  mNodeId = rParams.nodeId;
  mNodeName = (rParams.nodeName)? rParams.nodeName : "null";
  //
  MY_LOGD("OpenId %d, nodeId %#" PRIxPTR ", name %s", getOpenId(), getNodeId(),
          getNodeName());
  //
  mpPackThread = std::make_shared<PackThread>(this);
  /*
  if( mpPackThread->run(ISPPACKTHREAD_NAME) != 0 ) {
      return -1;
  }*/

  FUNC_END;
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
IspTuningDataPackNodeImp::config(ConfigParams const& rParams) {
  FUNC_START;
  // map for pysical stream
  mpvStreamInfoMap = rParams.pvStreamInfoMap;
  mSourceType = rParams.sourceType;

  MY_LOGI(
      "config output image info is NULL, will put tuning data to APP "
      "out(mpOutAppMetaInfo)");
  if (mpInternalPackBuffer != NULL) {
    MY_LOGW("Already have mpInternalPackBuffer, is it correct flow?");
  }

  std::shared_ptr<IIspTuningDataPackUtil> pPackUtils =
      IIspTuningDataPackUtil::getInstance();
  if (pPackUtils == nullptr) {
    MY_LOGE("IIspTuningDataPackUtil::createInstance() fail!!");
    return -1;
  }
  if (mSourceType == RawFromP1) {
    for (auto& it : mpvStreamInfoMap) {
      std::unordered_map<int32_t /* sensor id */,
                       std::vector<std::shared_ptr<IImageStreamInfo>>>
        ImageInfo;
      std::unordered_map<int32_t /* sensor id */,
                       std::vector<std::shared_ptr<IMetaStreamInfo>>>
        MetaInfo;
      std::vector<std::shared_ptr<IImageStreamInfo>> tempImg;
      std::vector<std::shared_ptr<IMetaStreamInfo>> tempMeta;
      #define addStreamInfo(_vec, _info) \
        for (auto& data : _info) {       \
          if (data != nullptr) {         \
            _vec.push_back(data);        \
          }                              \
        }

      addStreamInfo(tempImg, it.second.pvInImgInfo_mainYuv)
      addStreamInfo(tempImg, it.second.pvInImgInfo_ainrYuv)
      addStreamInfo(tempImg, it.second.pvInImgInfo_statistics)
      addStreamInfo(tempImg, it.second.pvInImgInfo_qbinRaw)
      addStreamInfo(tempMeta, it.second.pvInAppCtlMetaInfo)
      addStreamInfo(tempMeta, it.second.pvInP1AppMetaInfo)
      addStreamInfo(tempMeta, it.second.pvInP2AppMetaInfo)
      addStreamInfo(tempMeta, it.second.pvInHalMetaInfo)

      ImageInfo.emplace(it.first, tempImg);
      MetaInfo.emplace(it.first, tempMeta);

      pPackUtils->configurePackInfo(ImageInfo, MetaInfo);
    }
  }

  FUNC_END;
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
IspTuningDataPackNodeImp::uninit() {
  FUNC_START;
  //
  if (0 != flush()) {
    MY_LOGE("flush failed");
    return -EINVAL;
  }
  //
  // exit threads
  mpPackThread->requestExit();
  // join
  mpPackThread->join();
  //
  mpPackThread = NULL;
  //
  releaseInternalBuffer();
  //
  FUNC_END;
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
IspTuningDataPackNodeImp::flush(std::shared_ptr<IPipelineFrame> const& pFrame) {
  return BaseNode::flush(pFrame);
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
IspTuningDataPackNodeImp::flush() {
  FUNC_START;
  //
  // 1. clear requests
  {
    std::unique_lock<std::mutex> _l(mRequestQueueLock);
    //
    Que_T::iterator it = mRequestQueue.begin();
    while (it != mRequestQueue.end()) {
      BaseNode::flush(*it);
      it = mRequestQueue.erase(it);
    }
  }
  //
  // 2. wait enque thread
  waitForRequestDrained();
  //
  FUNC_END;
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
IspTuningDataPackNodeImp::queue(std::shared_ptr<IPipelineFrame> pFrame) {
  FUNC_START;
  //
  if (!pFrame.get()) {
    MY_LOGE("Null frame");
    return -EINVAL;
  }

  std::unique_lock<std::mutex> _l(mRequestQueueLock);

  //  Make sure the request with a smaller frame number has a higher priority.
  MY_LOGI("queue in frame");
  Que_T::iterator it = mRequestQueue.end();
  for (; it != mRequestQueue.begin();) {
    --it;
    if (0 <= (MINT32)(pFrame->getFrameNo() - (*it)->getFrameNo())) {
      ++it;  // insert(): insert before the current node
      break;
    }
  }
  mRequestQueue.insert(it, pFrame);

  mRequestQueueCond.notify_one();
  //
  FUNC_END;
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
IspTuningDataPackNodeImp::onDequeRequest(
    std::shared_ptr<IPipelineFrame>& rpFrame) {
  FUNC_START;
  //
  std::unique_lock<std::mutex> _l(mRequestQueueLock);
  //
  //  Wait until the queue is not empty or not going exit
  MY_LOGI("onDequeRequest 1");
  while (mRequestQueue.empty() && !mbRequestExit) {
    // set dained flag
    mbRequestDrained = MTRUE;
    mbRequestDrainedCond.notify_one();
    //
    MY_LOGI("onDequeRequest 2");
    mRequestQueueCond.wait(_l);
    /*
    if  ( 0 != status ) {
        MY_LOGW(
                "wait status:%d:%s, mRequestQueue.size:%zu",
                status, ::strerror(-status), mRequestQueue.size()
               );
    }*/
  }
  MY_LOGI("onDequeRequest 3");
  //
  if (mbRequestExit) {
    MY_LOGW_IF(!mRequestQueue.empty(), "[flush] mRequestQueue.size:%zu",
               mRequestQueue.size());
    return -EPIPE;
  }
  //
  //  Here the queue is not empty, take the first request from the queue.
  mbRequestDrained = MFALSE;
  rpFrame = *mRequestQueue.begin();
  mRequestQueue.erase(mRequestQueue.begin());
  //
  FUNC_END;
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
MBOOL
IspTuningDataPackNodeImp::processOnePackIOMapInfo(IOMap& metaIOMap,
                                                  IOMap& imageIOMap,
                                                  MINT32& id,
                                                  IOMap& packedImageIOMap,
                                                  IOMap& packedMetaIOMap) {
  // mpvStreamInfoMap : < sensorId, PackStreamInfo >
  // Get image and meta iomaps for sensorId based on metaIOMap.out
  // 1. Extract one streamId from metaIOMap.out.
  // 2. Check it is in mpvStreamInfoMap.pOutAppMetaInfo or not.
  // 3. If YES, push it to packedMetaIOMap, and find other meta by the same
  //    sensorId which corresponds to this stream ID.

  MBOOL found = false;
  for (auto const& it : mpvStreamInfoMap) {
    for (auto streamId : metaIOMap.out) {
      if (isStream(it.second.pOutAppMetaInfo, streamId)) {
        found = true;
        id = it.first;
        packedMetaIOMap.out.emplace(streamId);
        metaIOMap.out.erase(streamId);
        MY_LOGD("found sensorID(%d) app out meta(%#" PRIx64 ")", id, streamId);
        break;
      }
    }
    if (found) {
      break;
    }
  }
  if (!found) {
    return found;
  }
  //
  for (auto streamId : imageIOMap.in) {
    if (isStream(mpvStreamInfoMap[id].pvInImgInfo_statistics, streamId)) {
      packedImageIOMap.in.emplace(streamId);
      MY_LOGD("found statistics(%#" PRIx64 ")", streamId);
    }
    if (isStream(mpvStreamInfoMap[id].pvInImgInfo_mainYuv, streamId)) {
      packedImageIOMap.in.emplace(streamId);
      MY_LOGD("found mainYuv(%#" PRIx64 ")", streamId);
    }
    if (isStream(mpvStreamInfoMap[id].pvInImgInfo_ainrYuv, streamId)) {
      packedImageIOMap.in.emplace(streamId);
      MY_LOGD("found ainrYuv(%#" PRIx64 ")", streamId);
    }
    if (isStream(mpvStreamInfoMap[id].pvInImgInfo_qbinRaw, streamId)) {
      packedImageIOMap.in.emplace(streamId);
      MY_LOGD("found QBinRaw(%#" PRIx64 ")", streamId);
    }
  }
  for (auto streamId : imageIOMap.out) {
    if (isStream(mpvStreamInfoMap[id].pOutImgInfo, streamId)) {
      packedImageIOMap.out.emplace(streamId);
      MY_LOGD("found outImg(%#" PRIx64 ")", streamId);
    }
  }
  //
  for (auto streamId : metaIOMap.in) {
    if (isStream(mpvStreamInfoMap[id].pvInAppCtlMetaInfo, streamId)) {
      packedMetaIOMap.in.emplace(streamId);
      MY_LOGD("found ctrl app meta(%#" PRIx64 ")", streamId);
    }
    if (isStream(mpvStreamInfoMap[id].pvInP1AppMetaInfo, streamId)) {
      packedMetaIOMap.in.emplace(streamId);
      MY_LOGD("found p1 app result meta(%#" PRIx64 ")", streamId);
    }
    if (isStream(mpvStreamInfoMap[id].pvInP2AppMetaInfo, streamId)) {
      packedMetaIOMap.in.emplace(streamId);
      MY_LOGD("found p2 app result meta(%#" PRIx64 ")", streamId);
    }
    if (isStream(mpvStreamInfoMap[id].pvInHalMetaInfo, streamId)) {
      packedMetaIOMap.in.emplace(streamId);
      MY_LOGD("found hal result meta(%#" PRIx64 ")", streamId);
    }
  }
  return found;
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
IspTuningDataPackNodeImp::processFrameWithIOMap(
    std::shared_ptr<IPipelineFrame> const& pFrame,
    MINT32 id,
    IOMap const& imageIOMap,
    IOMap const& metaIOMap) {
  FUNC_START;

  auto pStreamInfoSet = pFrame->getStreamInfoSets();
  if (pStreamInfoSet == nullptr) {
    MY_LOGE("getStreamInfoSets failed");
    return -1;
  }
  auto toImageStreamInfo = [&pStreamInfoSet](auto streamId) {
    auto it = pStreamInfoSet->image.find(streamId);
    return (it != pStreamInfoSet->image.end()) ? it->second : nullptr;
  };
  auto toMetaStreamInfo = [&pStreamInfoSet, this](auto streamId) {
    auto it = pStreamInfoSet->meta.find(streamId);
    if (it == pStreamInfoSet->meta.end()) {
      MY_LOGD("cannot find(%#" PRIx64 ")", streamId);
    }
    return (it != pStreamInfoSet->meta.end()) ? it->second : nullptr;
  };

  MBOOL bPackSuccess = MFALSE;
  MERROR err = 0;
  int32_t pack_ret = 0;

  std::shared_ptr<IImageStreamInfo> streamOutInfo = NULL;
  std::shared_ptr<IImageStreamInfo> streamInMainYuvInfo = NULL;
  std::shared_ptr<IImageStreamInfo> streamInSttInfo = NULL;
  std::shared_ptr<IImageStreamInfo> streamInR3YuvInfo = NULL;
  struct ConfigParams::PackStreamInfo streamSet = mpvStreamInfoMap[id];
  for (auto streamId : imageIOMap.in) {
    if (isStream(streamSet.pvInImgInfo_mainYuv, streamId)) {
      streamInMainYuvInfo = toImageStreamInfo(streamId);
    } else if (isStream(streamSet.pvInImgInfo_statistics, streamId)) {
      streamInSttInfo = toImageStreamInfo(streamId);
    } else if (isStream(streamSet.pvInImgInfo_ainrYuv, streamId)) {
      streamInR3YuvInfo = toImageStreamInfo(streamId);
    } else if (isStream(streamSet.pvInImgInfo_qbinRaw, streamId)) {
      streamInR3YuvInfo = toImageStreamInfo(streamId);
    }
  }

  for (auto streamId : imageIOMap.out) {
    if (isStream(streamSet.pOutImgInfo, streamId)) {
      streamOutInfo = toImageStreamInfo(streamId);
    }
  }
  if (streamOutInfo == NULL) {
    if (mEnablePackTuningToMeta) {
      MY_LOGD("No output image stream in request");
    } else {
      MY_LOGW("No output image stream in request is not expected, "
      "set vendor.debug.camera.packtuning.packToMeta to 1 if tuning return "
      "with meta is expected");
      return 0;
    }
  }
  //
  std::shared_ptr<IMetaStreamInfo> streamOutMetaInfo = NULL;
  std::shared_ptr<IMetaStreamInfo> streamInCtrlAppMetaInfo = NULL;
  std::shared_ptr<IMetaStreamInfo> streamInP1AppMetaInfo = NULL;
  std::shared_ptr<IMetaStreamInfo> streamInP2AppMetaInfo = NULL;
  std::shared_ptr<IMetaStreamInfo> streamInHalMetaInfo = NULL;
  for (auto streamId : metaIOMap.in) {
    if (isStream(streamSet.pvInAppCtlMetaInfo, streamId)) {
      streamInCtrlAppMetaInfo = toMetaStreamInfo(streamId);
    } else if (isStream(streamSet.pvInP1AppMetaInfo, streamId)) {
      streamInP1AppMetaInfo = toMetaStreamInfo(streamId);
    } else if (isStream(streamSet.pvInP2AppMetaInfo, streamId)) {
      streamInP2AppMetaInfo = toMetaStreamInfo(streamId);
    } else if (isStream(streamSet.pvInHalMetaInfo, streamId)) {
      streamInHalMetaInfo = toMetaStreamInfo(streamId);
    }
  }
  for (auto streamId : metaIOMap.out) {
    if (isStream(streamSet.pOutAppMetaInfo, streamId)) {
      streamOutMetaInfo = toMetaStreamInfo(streamId);
    }
  }
  if (streamOutMetaInfo == NULL) {
    MY_LOGD("No output meta stream in request");
  }
  //
  {
#define RETURN_IF_ERROR(_err_, _frame_) \
  if (_err_ != 0) { \
    errorHandle(_frame_); \
    return _err_; \
  }
    IStreamBufferSet& streamBufferSet = pFrame->getStreamBufferSet();
    std::shared_ptr<IMetaStreamBuffer> pInMetaStream_P1AppResult = NULL;
    std::shared_ptr<IMetaStreamBuffer> pInMetaStream_P2AppResult = NULL;
    std::shared_ptr<IMetaStreamBuffer> pInMetaStream_HalResult = NULL;
    std::shared_ptr<IMetaStreamBuffer> pInMetaStream_AppControl = NULL;
    std::shared_ptr<IMetaStreamBuffer> pOutMetaStream_AppPackRet = NULL;
    IMetadata* pInMeta_P1AppResult = NULL;
    IMetadata* pInMeta_P2AppResult = NULL;
    IMetadata* pInMeta_HalResult = NULL;
    IMetadata* pInMeta_AppControl = NULL;
    IMetadata* pOutMeta_AppResult = NULL;
    // handle input stream
    std::shared_ptr<IImageStreamBuffer> pInMainStreamBuffer = NULL;
    std::shared_ptr<mcam::IImageBuffer> pInMainBuffer = NULL;
    std::shared_ptr<IImageStreamBuffer> pInR3StreamBuffer = NULL;
    std::shared_ptr<mcam::IImageBuffer> pInR3Buffer = NULL;
    std::shared_ptr<IImageStreamBuffer> pInSttStreamBuffer = NULL;
    std::shared_ptr<mcam::IImageBuffer> pInSttBuffer = NULL;
    std::shared_ptr<IImageBufferHeap>   pDummyMainHeap = NULL;
    std::shared_ptr<IImageBufferHeap>   pDummyR3Heap = NULL;
    // handle output stream
    std::shared_ptr<IImageStreamBuffer> pOutImageStreamBuffer = NULL;
    std::shared_ptr<mcam::IImageBuffer> pOutImageBuffer = NULL;
    {
      // p1 app result meta
      if (streamInP1AppMetaInfo.get()) {
        err = getMetadataAndLock(pFrame, streamInP1AppMetaInfo->getStreamId(),
                                 MFALSE, pInMetaStream_P1AppResult,
                                 pInMeta_P1AppResult);
        RETURN_IF_ERROR(err, pFrame);
      } else {
        MY_LOGD("streamInP1AppMetaInfo is NULL, skip getMetadataAndLock()");
      }
      // p2 app result meta
      if (streamInP2AppMetaInfo.get()) {
        err = getMetadataAndLock(pFrame, streamInP2AppMetaInfo->getStreamId(),
                                 MFALSE, pInMetaStream_P2AppResult,
                                 pInMeta_P2AppResult);
        RETURN_IF_ERROR(err, pFrame);
      } else {
        MY_LOGD("streamInP2AppMetaInfo is NULL, skip getMetadataAndLock()");
      }
      // hal result meta
      if (streamInHalMetaInfo.get()) {
        err = getMetadataAndLock(pFrame, streamInHalMetaInfo->getStreamId(),
                                 MFALSE, pInMetaStream_HalResult,
                                 pInMeta_HalResult);

        if (mLogLevel >= 0x10) {
          MY_LOGD("HalResult dump");
          pInMeta_HalResult->dump();
        }
        RETURN_IF_ERROR(err, pFrame);
      } else {
        MY_LOGD("streamInHalMetaInfo is NULL, skip getMetadataAndLock()");
      }
      // ctrl app meta
      if (streamInCtrlAppMetaInfo.get()) {
        err = getMetadataAndLock(pFrame, streamInCtrlAppMetaInfo->getStreamId(),
                                 MFALSE, pInMetaStream_AppControl,
                                 pInMeta_AppControl);
        RETURN_IF_ERROR(err, pFrame);
      } else {
        MY_LOGD("streamInCtrlAppMetaInfo is NULL, skip getMetadataAndLock()");
      }
      //
      if (streamOutMetaInfo.get()) {
        // err =
          getMetadataAndLock(pFrame, streamOutMetaInfo->getStreamId(), MTRUE,
                             pOutMetaStream_AppPackRet, pOutMeta_AppResult);
        // RETURN_IF_ERROR(err, pFrame);
      } else {
        MY_LOGD("streamOutMetaInfo is NULL, skip getMetadataAndLock()");
      }
    }
    {  // out
      if (streamOutInfo != NULL) {
        err = getImageBufferAndLock(
            pFrame, streamSet.pOutImgInfo->getStreamId(), streamOutInfo,
            pOutImageStreamBuffer, pOutImageBuffer, MTRUE);

        if (err != 0) {
          MY_LOGE("getImageBufferAndLock err = %d", err);
          unlockImage(pOutImageStreamBuffer, pOutImageBuffer);
          errorHandle(pFrame);
          return err;
        }
      } else {
        MY_LOGD("mpOutImgInfo is NULL, skip getImageBufferAndLock()");
      }
    }
    {  // main
      if (streamInMainYuvInfo != NULL) {
        err = getImageBufferAndLock(pFrame, streamInMainYuvInfo->getStreamId(),
                                    streamInMainYuvInfo, pInMainStreamBuffer,
                                    pInMainBuffer, MFALSE);
        if (err != 0) {
          MY_LOGE("getImageBufferAndLock err = %d", err);
          unlockImage(pInMainStreamBuffer, pInMainBuffer);
          errorHandle(pFrame);
          return err;
        }
      } else {
        MY_LOGD("streamInMainYuvInfo is null!");
      }
    }
    {  // r3
      if (streamInR3YuvInfo != NULL) {
        err = getImageBufferAndLock(pFrame, streamInR3YuvInfo->getStreamId(),
                                    streamInR3YuvInfo, pInR3StreamBuffer,
                                    pInR3Buffer, MFALSE);
        if (err != 0) {
          MY_LOGE("getImageBufferAndLock err = %d", err);
          unlockImage(pInR3StreamBuffer, pInR3Buffer);
          errorHandle(pFrame);
          return err;
        }
      } else {
        MY_LOGD("streamInR3YuvInfo is null!");
      }
    }
    {  // Stto
      if (streamInSttInfo != NULL) {
        err = getImageBufferAndLock(pFrame, streamInSttInfo->getStreamId(),
                                    streamInSttInfo, pInSttStreamBuffer,
                                    pInSttBuffer, MFALSE);
        if (err != 0) {
          MY_LOGE("getImageBufferAndLock err = %d", err);
          unlockImage(pInSttStreamBuffer, pInSttBuffer);
          errorHandle(pFrame);
          return err;
        }
      } else {
        MY_LOGD("streamInSttInfo is null!");
      }
    }
    if (pOutImageBuffer == NULL && pOutMeta_AppResult == NULL) {
      MY_LOGE("No output image stream in request and no output app metadata");
      errorHandle(pFrame);
      return -1;
    }
    if (pInMeta_HalResult == NULL) {
      MY_LOGE("No Hal Result Metadata!");
      errorHandle(pFrame);
      return -1;
    }
    if (pInMeta_P1AppResult == NULL) {
      MY_LOGE("No P1 APP Result Metadata!");
      errorHandle(pFrame);
      return -1;
    }
    if (pInMeta_AppControl == NULL) {
      MY_LOGE("No P1 APP Control Metadata!");
      errorHandle(pFrame);
      return -1;
    }
    // Pack ISP Tunning Data
    IMetadata::IEntry HalTime =
        pInMeta_HalResult->entryFor(MTK_P1NODE_FRAME_START_TIMESTAMP);
    MINT64 HalTimeStamp = 0;
    if (!HalTime.isEmpty()) {
      HalTimeStamp = HalTime.itemAt(0, Type2Type<MINT64>());
    } else {
      if (pFrame->getTimestamps().size() != 0) {
        HalTimeStamp = pFrame->getTimestamps().front().sensor;
      } else {
        MY_LOGW("cannot get time by pipelineframe");
      }
      MY_LOGW(
          "cannot get MTK_P1NODE_FRAME_START_TIMESTAMP, use "
          "pFrame->getSensorTimestamp() : %" PRId64 "",
          HalTimeStamp);
    }
    IMetadata::IEntry sensorEntry =
        pInMeta_HalResult->entryFor(MTK_HAL_REQUEST_SENSOR_ID);
    MINT32 sensorId = -1;
    if (!sensorEntry.isEmpty()) {
      sensorId = sensorEntry.itemAt(0, Type2Type<MINT32>());
    } else {
      MY_LOGW("cannot get MTK_HAL_REQUEST_SENSOR_ID");
    }

    std::shared_ptr<IIspTuningDataPackUtil> pPackUtils =
        IIspTuningDataPackUtil::getInstance();
    if (pPackUtils == nullptr) {
      MY_LOGE("IIspTuningDataPackUtil::createInstance() fail!!");
      errorHandle(pFrame);
      return -1;
    }
    std::unordered_map<int32_t /* sensor id */,
                       std::vector<std::shared_ptr<IImageStreamInfo>>>
        tempInfo;
    tempInfo.emplace(sensorId,
                     std::vector<std::shared_ptr<IImageStreamInfo>>());
    IIspTuningDataPackUtil::PackInputParam packParam;
    std::shared_ptr<mcam::IImageBufferHeap> pOutImgBufHeap = nullptr;
    MBOOL needAPPRet = false;
    MBOOL needInitInternalBuffer = false;
    MINT32 totalPackSize = 0;
    MINT32 isCShot = 0;
    IMetadata::Tag_t updateTag = -1;
    packParam.requestNo = pFrame->getRequestNo();
    packParam.frameNo = pFrame->getFrameNo();
    packParam.timestamp = HalTimeStamp;
    packParam.sensorId = sensorId;
    packParam.haltimestamp = HalTimeStamp;
    packParam.appControlMeta = *pInMeta_AppControl;
    packParam.halResultMeta = *pInMeta_HalResult;
    packParam.pSttoImageBufferHeap =
        pInSttBuffer.get() ? pInSttBuffer->getImageBufferHeap() : nullptr;
    packParam.pRrzoImageBufferHeap =
        pInMainBuffer.get() ? pInMainBuffer->getImageBufferHeap() : nullptr;
    packParam.pYuvoR3ImageBufferHeap =
        pInR3Buffer.get() ? pInR3Buffer->getImageBufferHeap() : nullptr;
    packParam.pRrzoStreamInfo = streamInMainYuvInfo;
    packParam.pYuvoR3StreamInfo  = streamInR3YuvInfo;
    packParam.pSttoStreamInfo = streamInSttInfo;
    packParam.pSTTData = nullptr;
    packParam.STTDataSize = 0;
    auto createNewBufferHeap =
      [this](std::shared_ptr<IImageStreamInfo> pInfo,
          std::shared_ptr<IImageBufferHeap> pHeap)
            -> std::shared_ptr<IImageBufferHeap> {
      ImgParam param(pInfo->getImgFormat(),
                     pInfo->getImgSize(),
                     mcam::eBUFFER_USAGE_SW_MASK |
                       mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE);
      param.strideInByte[0] = pInfo->getBufPlanes().planes[0].rowStrideInBytes;
      param.strideInByte[1] = pInfo->getBufPlanes().planes[1].rowStrideInBytes;
      param.strideInByte[2] = pInfo->getBufPlanes().planes[2].rowStrideInBytes;
      param.bufSizeInByte[0] = pInfo->getBufPlanes().planes[0].sizeInBytes;
      param.bufSizeInByte[1] = pInfo->getBufPlanes().planes[1].sizeInBytes;
      param.bufSizeInByte[2] = pInfo->getBufPlanes().planes[2].sizeInBytes;
      auto retheap = mcam::IImageBufferHeapFactory::createDummyFromBufferFD(
        LOG_TAG, "pack-in-heap", pHeap->getHeapID(0), 0, param, 1);
      if (retheap == nullptr) {
        MY_LOGW("create buffer heap from dummy failed");
      } else {
        MY_LOGD("create buffer heap from dummy scuccess");
      }
      return retheap;
    };
    if (packParam.pRrzoImageBufferHeap != nullptr &&
      packParam.pRrzoStreamInfo != nullptr &&
      packParam.pRrzoImageBufferHeap->getImgFormat() == NSCam::eImgFmt_BLOB) {
      MY_LOGD("create mainyuv from blob heap");
      packParam.pRrzoImageBufferHeap = createNewBufferHeap(
        packParam.pRrzoStreamInfo,
        packParam.pRrzoImageBufferHeap);
      pDummyMainHeap = packParam.pRrzoImageBufferHeap;
      pDummyMainHeap->lockBuf(LOG_TAG, mcam::eBUFFER_USAGE_HW_CAMERA_READ |
                                 mcam::eBUFFER_USAGE_SW_READ_OFTEN);
    }
    if (packParam.pYuvoR3ImageBufferHeap != nullptr &&
      packParam.pYuvoR3StreamInfo != nullptr &&
      packParam.pYuvoR3ImageBufferHeap->getImgFormat() == NSCam::eImgFmt_BLOB) {
      MY_LOGD("create yuvR3 from blob heap");
      packParam.pYuvoR3ImageBufferHeap = createNewBufferHeap(
        packParam.pYuvoR3StreamInfo,
        packParam.pYuvoR3ImageBufferHeap);
      pDummyR3Heap = packParam.pYuvoR3ImageBufferHeap;
      pDummyR3Heap->lockBuf(LOG_TAG, mcam::eBUFFER_USAGE_HW_CAMERA_READ |
                                 mcam::eBUFFER_USAGE_SW_READ_OFTEN);
    }
    // remove rrzo tag first
    packParam.halResultMeta.remove(MTK_FEATURE_BSS_RRZO_DATA);

    //
    switch (mSourceType) {
      case YuvFromP2:
        if (pInMeta_P2AppResult) {
          packParam.appResultMeta =
              (*pInMeta_P1AppResult) + (*pInMeta_P2AppResult);
        } else {
          MY_LOGW("YuvFromP2 but pInMeta_P2AppResult is null");
          packParam.appResultMeta = *pInMeta_P1AppResult;
        }
        updateTag = MTK_CONTROL_CAPTURE_ISP_TUNING_DATA_YUV;
        break;
      case RawFromP1:
        packParam.appResultMeta = *pInMeta_P1AppResult;
        updateTag = MTK_CONTROL_CAPTURE_ISP_TUNING_DATA_RAW;
        break;
      case RawFromP2:
        if (pInMeta_P2AppResult) {
          packParam.appResultMeta =
              (*pInMeta_P1AppResult) + (*pInMeta_P2AppResult);
        } else {
          MY_LOGW("RawFromP2 but pInMeta_P2AppResult is null");
          packParam.appResultMeta = *pInMeta_P1AppResult;
        }
        updateTag = MTK_CONTROL_CAPTURE_ISP_TUNING_DATA_RAW;
        break;
      default:
        break;
    }
    if (pOutImageBuffer != NULL) {
      pOutImgBufHeap = pOutImageBuffer->getImageBufferHeap();
      mpInternalPackBuffer = NULL;
      needAPPRet = false;
    } else if (mpInternalPackBuffer != NULL && pOutMeta_AppResult != NULL) {
      needAPPRet = true;
      pOutImgBufHeap = mpInternalPackBuffer->getImageBufferHeap();
    } else if (pOutMeta_AppResult != NULL) {
      needAPPRet = true;
      needInitInternalBuffer = true;
    } else {
      MY_LOGE("Neither has pOutImageBuffer nor mpInternalPackBuffer nor "
        "pOutMeta_AppResult");
      errorHandle(pFrame);
      err = -1;
      goto _EXIT_;
    }
    pack_ret = pPackUtils->getHwBufferHeapFromIspTuningHeap(
        pOutImgBufHeap, tempInfo, nullptr, nullptr);
    pack_ret = pPackUtils->packIspTuningDataToHeap(pOutImgBufHeap,
                                                   totalPackSize, packParam);
    if (pack_ret == -ENOMEM) {
      if (!needAPPRet) {
        MY_LOGE("Request ISP tuning data buffer insufficient");
        errorHandle(pFrame);
        err = -1;
        goto _EXIT_;
      }
      // if internal buffer size is not enough, need to allocate bigger buffer
      // and retry pack flow again
      size_t retryCnt = 0;
      const size_t MAX_RETRY_CNT = 5;
      bool retrySuccess = false;
      for (retryCnt = 0; retryCnt < MAX_RETRY_CNT;) {
        size_t newSize = 0;
        if (needInitInternalBuffer) {
          if (mSourceType == YuvFromP2) {
            newSize = INIT_PACK_BUFFER_SIZE_FOR_YUV;
          } else {
            newSize = INIT_PACK_BUFFER_SIZE_FOR_RAW;
          }
          {
            if (mDebugBufferSize > 0) {
              MY_LOGI("Forced to set mInternalPackBufferSize(%zd)",
                      mDebugBufferSize);
              newSize = (size_t)mDebugBufferSize;
            }
          }
          needInitInternalBuffer = false;
        } else {
          newSize = mInternalPackBufferSize +
                         pPackUtils->getInsufficientBufferSize() +
                         MIN_INCREASE_PACK_BUFFER_SIZE;
          retryCnt++;
        }
        MY_LOGW(
            "retry packIspTuningDataToHeap:(%zu/%zu) "
            "mInternalPackBufferSize:old(%zu) new(%zu)",
            retryCnt, MAX_RETRY_CNT, mInternalPackBufferSize, newSize);
        //  (1) release old buffer
        releaseInternalBuffer();
        pOutImgBufHeap = NULL;
        // (2) calcu the new buffer size (original size + PackUtils Insufficient
        // Buffer Size + min backup buffer size)
        mInternalPackBufferSize = newSize;
        // (3) allocate bigger buffer
        MERROR ret = allocateInternalBuffer(mInternalPackBufferSize);
        if (ret != 0) {
          MY_LOGE("allocateInternalBuffer fail! mInternalPackBufferSize(%zu)",
                  mInternalPackBufferSize);
        } else {
          // (4) retry pack flow
          pOutImgBufHeap = mpInternalPackBuffer->getImageBufferHeap();
          pack_ret = pPackUtils->getHwBufferHeapFromIspTuningHeap(
            pOutImgBufHeap, tempInfo, nullptr, nullptr);
          pack_ret = pPackUtils->packIspTuningDataToHeap(
              pOutImgBufHeap, totalPackSize, packParam);
          if (pack_ret != -ENOMEM) {
            retrySuccess = true;
            break;
          }
        }
      }
      if (retrySuccess) {
        MY_LOGD("retry packIspTuningDataToHeap successfully! "
                "(mInternalPackBufferSize=%zu)",
                  mInternalPackBufferSize);
      } else {
        MY_LOGE("retry packIspTuningDataToHeap fail! Still NO_MEMORY "
                "(mInternalPackBufferSize=%zu)",
                  mInternalPackBufferSize);
      }
    }
    if (pack_ret == 0) {
      bPackSuccess = MTRUE;
      MY_LOGD("Pack isp meta(srcType:%d) to heap successfully!", mSourceType);
      if (needAPPRet) {
        MY_LOGD("Pack to APP result. size = %d", totalPackSize);
        IMetadata::IEntry entry(updateTag);
        entry.push_back(
                reinterpret_cast<MUINT8*>(mpInternalPackBuffer->getBufVA(0)),
                totalPackSize, Type2Type<MUINT8>());
        // entry.setCapacity(totalPackSize);
        // entry.setSize(totalPackSize);
        // memcpy((void *)(entry.data()), (void
        // *)(mpInternalPackBuffer->getBufVA(0)), totalPackSize);
        pOutMeta_AppResult->update(updateTag, entry);
        // debug
        // pOutMeta_AppResult->dump();
      }
    } else {
      bPackSuccess = MFALSE;
      MY_LOGE("Pack isp meta(srcType:%d) to heap fail! ret=%d", mSourceType,
              pack_ret);
    }
  _EXIT_:
    //
    if (pDummyMainHeap != nullptr) {
      pDummyMainHeap->unlockBuf(LOG_TAG);
    }
    if (pDummyR3Heap != nullptr) {
      pDummyR3Heap->unlockBuf(LOG_TAG);
    }
    //
    if (streamInMainYuvInfo != NULL)
      unlockImgStream(pFrame, pInMainStreamBuffer, pInMainBuffer);
    if (streamInR3YuvInfo != NULL)
      unlockImgStream(pFrame, pInR3StreamBuffer, pInR3Buffer);
    if (streamInSttInfo != NULL)
      unlockImgStream(pFrame, pInSttStreamBuffer, pInSttBuffer);
    if (streamOutInfo != NULL)
      unlockImgStream(pFrame, pOutImageStreamBuffer, pOutImageBuffer, MTRUE,
                      bPackSuccess);
    //
    if (streamInP1AppMetaInfo.get()) {
      returnMetadataAndUnlock(pFrame, streamInP1AppMetaInfo->getStreamId(),
        pInMetaStream_P1AppResult, pInMeta_P1AppResult, MFALSE);
    }
    if (streamInP2AppMetaInfo.get()) {
      returnMetadataAndUnlock(pFrame, streamInP2AppMetaInfo->getStreamId(),
        pInMetaStream_P2AppResult, pInMeta_P2AppResult, MFALSE);
    }
    if (streamInHalMetaInfo.get()) {
      returnMetadataAndUnlock(pFrame, streamInHalMetaInfo->getStreamId(),
        pInMetaStream_HalResult, pInMeta_HalResult, MFALSE);
    }
    if (streamInCtrlAppMetaInfo.get()) {
      returnMetadataAndUnlock(pFrame, streamInCtrlAppMetaInfo->getStreamId(),
        pInMetaStream_AppControl, pInMeta_AppControl, MFALSE);
    }
    if (streamOutMetaInfo.get()) {
      returnMetadataAndUnlock(pFrame, streamOutMetaInfo->getStreamId(),
        pOutMetaStream_AppPackRet, pOutMeta_AppResult, MTRUE);
    }

    //////////////////////////////////////////////////////////////

    // release
    // streamBufferSet.applyRelease(getNodeId());
  }

  FUNC_END;
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
IspTuningDataPackNodeImp::releaseAllBuffers(
    std::shared_ptr<IPipelineFrame> const& pFrame,
    IPipelineFrame::IOMaps const& IOMapSet) {
  IStreamBufferSet& rStreamBufferSet = pFrame->getStreamBufferSet();

#define RELEASE_BUFFER(_streamid_) \
  rStreamBufferSet.markUserStatus( \
      _streamid_, getNodeId(),     \
      IUsersManager::UserStatus::USED | IUsersManager::UserStatus::RELEASE);
  for (size_t i = 0; i < IOMapSet.image.size(); i++) {
    for (auto streamId : IOMapSet.image[i].in) {
      RELEASE_BUFFER(streamId);
    }
    for (auto streamId : IOMapSet.image[i].out) {
      RELEASE_BUFFER(streamId);
    }
  }

  for (size_t i = 0; i < IOMapSet.meta.size(); i++) {
    for (auto streamId : IOMapSet.meta[i].in) {
      RELEASE_BUFFER(streamId);
    }
    for (auto streamId : IOMapSet.meta[i].out) {
      RELEASE_BUFFER(streamId);
    }
  }

  rStreamBufferSet.applyRelease(getNodeId(), true);
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
MVOID
IspTuningDataPackNodeImp::onProcessFrame(
    std::shared_ptr<IPipelineFrame> const& pFrame) {
  FUNC_START;
  //
  IPipelineFrame::IOMaps IOMapSet;
  if (0 != pFrame->queryNodeIOMaps(getNodeId(), &IOMapSet) ||
      IOMapSet.image.size() == 0) {
    MY_LOGD("queryNodeIOMaps failed, IOMap img/meta: %zu/%zu",
            IOMapSet.image.size(), IOMapSet.meta.size());
  }
  //
  if (IOMapSet.image.size() != IOMapSet.meta.size()) {
    MY_LOGD(
        "IOMapSet.mImageInfoIOMapSet.size(%zu) != "
        "IOMapSet.mMetaInfoIOMapSet.size(%zu)",
        IOMapSet.image.size(), IOMapSet.meta.size());
  }
  //
  for (size_t i = 0; i < IOMapSet.meta.size(); i++) {
    MY_LOGD("process IOMap : (%zu/%zu)", i, IOMapSet.meta.size());

    IOMap imageIOMap;
    if (i < IOMapSet.image.size()) {
      imageIOMap = IOMapSet.image[i];
    }

    IOMap metaIOMap = IOMapSet.meta[i];
    IOMap packedImageIOMap;
    IOMap packedMetaIOMap;
    MINT32 id = 0;
    if (!mEnablePackTuningToMeta) {
      mEnablePackTuningToMeta = true;
      for (auto const& it : mpvStreamInfoMap) {
        if (it.second.pOutImgInfo != nullptr) {
          mEnablePackTuningToMeta = false;
        }
      }
    }
    while (processOnePackIOMapInfo(metaIOMap, imageIOMap, id, packedImageIOMap,
                                   packedMetaIOMap)) {
      MERROR err =
          processFrameWithIOMap(pFrame, id, packedImageIOMap, packedMetaIOMap);
      if (err != 0) {
        errorHandle(pFrame);
        return;
      }
      packedImageIOMap.in.clear();
      packedImageIOMap.out.clear();
    }
  }

  releaseAllBuffers(pFrame, IOMapSet);

  onDispatchFrame(pFrame);

  FUNC_END;
  return;
}

MERROR
IspTuningDataPackNodeImp::unlockImgStream(
    std::shared_ptr<IPipelineFrame> const& pFrame,
    std::shared_ptr<IImageStreamBuffer>& pStreamBuffer,
    std::shared_ptr<mcam::IImageBuffer>& pImageBuffer,
    MBOOL const isOut,
    MBOOL const packSuccess) {
  FUNC_START;
  IStreamBufferSet& streamBufferSet = pFrame->getStreamBufferSet();
  // unlock inputstream
  pImageBuffer->unlockBuf(getNodeName());
  pStreamBuffer->unlock(getNodeName(), pImageBuffer->getImageBufferHeap());

  if (isOut) {
    pStreamBuffer->markStatus(packSuccess ? STREAM_BUFFER_STATUS::WRITE_OK
                                          : STREAM_BUFFER_STATUS::WRITE_ERROR);
  }

  /*streamBufferSet.markUserStatus(
          pStreamBuffer->getStreamInfo()->getStreamId(),
          getNodeId(),
          IUsersManager::UserStatus::USED |
          IUsersManager::UserStatus::RELEASE
          );*/

  FUNC_END;
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
MVOID
IspTuningDataPackNodeImp::waitForRequestDrained() {
  FUNC_START;
  //
  std::unique_lock<std::mutex> _l(mRequestQueueLock);
  if (!mbRequestDrained) {
    MY_LOGD("wait for request drained");
    mbRequestDrainedCond.wait(_l);
  }
  //
  FUNC_END;
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
IspTuningDataPackNodeImp::getImageBufferAndLock(
    std::shared_ptr<IPipelineFrame> const& pFrame,
    StreamId_T const streamId,
    std::shared_ptr<IImageStreamInfo> const streamInfo,
    std::shared_ptr<IImageStreamBuffer>& rpStreamBuffer,
    std::shared_ptr<mcam::IImageBuffer>& rpImageBuffer,
    MBOOL const isOutStream) {
  IStreamBufferSet& rStreamBufferSet = pFrame->getStreamBufferSet();
  std::shared_ptr<mcam::IImageBufferHeap> pImageBufferHeap = NULL;
  MERROR const err = ensureImageBufferAvailable_(
      pFrame->getFrameNo(), streamId, rStreamBufferSet, rpStreamBuffer);

  if (err != 0)
    return err;
  //
  //  Query the group usage.
  MUINT const groupUsage = rpStreamBuffer->queryGroupUsage(getNodeId());

  if (!isOutStream) {
    pImageBufferHeap = (mModuleId == MOD_PIPELINE_P1RAWPACK_NODE)?
                       rpStreamBuffer->tryReadLock(getNodeName(), true)
                       : rpStreamBuffer->tryReadLock(getNodeName());
  } else {
    pImageBufferHeap = rpStreamBuffer->tryWriteLock(getNodeName());
  }

  if (pImageBufferHeap == NULL) {
    MY_LOGE("pImageBufferHeap == NULL");
    return -EINVAL;
  }
  MY_LOGD("@pImageBufferHeap->getBufSizeInBytes(0) = %zu",
          pImageBufferHeap->getBufSizeInBytes(0));
  if (pImageBufferHeap->getImgFormat() == NSCam::eImgFmt_BLOB) {
    std::vector<std::shared_ptr<mcam::IImageBuffer>> vImageBuffer =
        pImageBufferHeap->createImageBuffers_FromBlobHeap(
            streamInfo->getImageBufferInfo(), LOG_TAG);
    if (vImageBuffer.size() > 0)
      rpImageBuffer = vImageBuffer[0];
  } else {
    rpImageBuffer = pImageBufferHeap->createImageBuffer();
  }

  if (rpImageBuffer == NULL) {
    MY_LOGE("rpImageBuffer == NULL");
    return -EINVAL;
  }
  //
  if (isOutStream) {
    MY_LOGI("lock output stream");
    rpImageBuffer->lockBuf(getNodeName(), (mcam::eBUFFER_USAGE_HW_CAMERA_READ |
                                    mcam::eBUFFER_USAGE_SW_MASK));
  } else {
    MY_LOGI("lock input stream");
    rpImageBuffer->lockBuf(getNodeName(), (mcam::eBUFFER_USAGE_HW_CAMERA_READ |
                                 mcam::eBUFFER_USAGE_SW_READ_OFTEN));
  }
  //
  MY_LOGD("stream buffer: (%#" PRIx64 ") %p, heap: %p, buffer: %p, usage: 0x%x",
          streamId, rpStreamBuffer.get(), pImageBufferHeap.get(),
          rpImageBuffer.get(), groupUsage);

  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
void IspTuningDataPackNodeImp::PackThread::join() {
  mthread.join();
}

/******************************************************************************
 *
 ******************************************************************************/
bool IspTuningDataPackNodeImp::threadSetting() {
  //
  //  thread policy & priority
  //  Notes:
  //      Even if pthread_create() with SCHED_OTHER policy, a newly-created
  //      thread may inherit the non-SCHED_OTHER policy & priority of the thread
  //      creator. And thus, we must set the expected policy & priority after a
  //      thread creation.
  struct sched_param sched_p;
  auto ret = ::sched_getparam(0, &sched_p);
  if (ISPPACKTHREAD_POLICY == SCHED_OTHER) {
    sched_p.sched_priority = 0;
    ::sched_setscheduler(0, ISPPACKTHREAD_POLICY, &sched_p);
    ::setpriority(PRIO_PROCESS, 0,
                  ISPPACKTHREAD_PRIORITY);  //  Note: "priority" is nice value.
  } else {
    sched_p.sched_priority =
        ISPPACKTHREAD_PRIORITY;  //  Note: "priority" is real-time priority.
    ::sched_setscheduler(0, ISPPACKTHREAD_POLICY, &sched_p);
  }

  MY_LOGD("tid(%d) policy(%d) priority(%d)", ::gettid(), ISPPACKTHREAD_POLICY,
          ISPPACKTHREAD_PRIORITY);

  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
void IspTuningDataPackNodeImp::PackThread::requestExit() {
  // TODO(MTK): refine this
  std::unique_lock<std::mutex> _l(mpNodeImp->mRequestQueueLock);
  mpNodeImp->mbRequestExit = MTRUE;
  mpNodeImp->mRequestQueueCond.notify_one();
}

/******************************************************************************
 *
 ******************************************************************************/
bool IspTuningDataPackNodeImp::PackThread::readyToRun() {
  return mpNodeImp->threadSetting();
}

/******************************************************************************
 *
 ******************************************************************************/
void IspTuningDataPackNodeImp::PackThread::threadLoop() {
  FUNC_START;
  readyToRun();
  std::shared_ptr<IPipelineFrame> pFrame;
  while (1) {
    if (0 == mpNodeImp->onDequeRequest(pFrame) && pFrame != 0) {
      mpNodeImp->onProcessFrame(pFrame);
      pFrame = nullptr;
    } else {
      MY_LOGD("exit unpack thread");
      pFrame = nullptr;
      break;
    }
  }
  FUNC_END;
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
IspTuningDataPackNodeImp::errorHandle(
    std::shared_ptr<IPipelineFrame> const& pFrame) {
  MY_LOGE("Discard frameNo=%d", pFrame->getRequestNo());
  return BaseNode::flush(pFrame);
}

/******************************************************************************
 *
 ******************************************************************************/

MVOID
IspTuningDataPackNodeImp::unlockImage(
    std::shared_ptr<IImageStreamBuffer>& rpStreamBuffer,
    std::shared_ptr<mcam::IImageBuffer>& rpImageBuffer) {
  if (rpStreamBuffer == NULL || rpImageBuffer == NULL) {
    MY_LOGE("rpStreamBuffer %p, rpImageBuffer %p should not be NULL",
            rpStreamBuffer.get(), rpImageBuffer.get());
    return;
  }
  rpImageBuffer->unlockBuf(getNodeName());
  rpStreamBuffer->unlock(getNodeName(), rpImageBuffer->getImageBufferHeap());
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
IspTuningDataPackNodeImp::getMetadataAndLock(
    std::shared_ptr<IPipelineFrame> const& pFrame,
    StreamId_T const streamId,
    MBOOL isOut,
    std::shared_ptr<IMetaStreamBuffer>& rpStreamBuffer,
    IMetadata*& rpMetadata) {
  IStreamBufferSet& rStreamBufferSet = pFrame->getStreamBufferSet();
  MY_LOGD_IF(1, "nodeID %#" PRIxPTR " streamID %#" PRIx64 " ", getNodeId(),
             streamId);
  MERROR const err = ensureMetaBufferAvailable_(
      pFrame->getFrameNo(), streamId, rStreamBufferSet, rpStreamBuffer);

  if (err != 0) {
    MY_LOGD_IF(rpStreamBuffer == NULL,
               "streamId(%#" PRIx64 ") meta streamBuf not exit", streamId);
    return err;
  }

  rpMetadata = isOut ? rpStreamBuffer->tryWriteLock(getNodeName())
                      :mModuleId == MOD_PIPELINE_P1RAWPACK_NODE?
                      rpStreamBuffer->tryReadLock(getNodeName(), true)
                      : rpStreamBuffer->tryReadLock(getNodeName());

  if (rpMetadata == NULL) {
    MY_LOGE("[frame:%u node:%#" PRIxPTR
            "][stream buffer:%s] cannot get metadata",
            pFrame->getFrameNo(), getNodeId(), rpStreamBuffer->getName());
    return -EINVAL;
  }

  MY_LOGD_IF(1, "stream %#" PRIx64 ": stream buffer %p, metadata: %p", streamId,
             rpStreamBuffer.get(), rpMetadata);

  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
MVOID
IspTuningDataPackNodeImp::returnMetadataAndUnlock(
    std::shared_ptr<IPipelineFrame> const& pFrame,
    StreamId_T const streamId,
    std::shared_ptr<IMetaStreamBuffer> rpStreamBuffer,
    IMetadata* rpMetadata,
    MBOOL isOut,
    MBOOL success) {
  IStreamBufferSet& rStreamBufferSet = pFrame->getStreamBufferSet();
  //
  if (rpStreamBuffer.get() == NULL) {
    MY_LOGE("StreamId %#" PRIx64 ": rpStreamBuffer == NULL", streamId);
    return;
  }
  //
  // Buffer Producer must set this status.
  if (isOut) {
    if (success) {
      rpStreamBuffer->markStatus(STREAM_BUFFER_STATUS::WRITE_OK);
    } else {
      rpStreamBuffer->markStatus(STREAM_BUFFER_STATUS::WRITE_ERROR);
    }
  }
  //
  if (rpMetadata)
    rpStreamBuffer->unlock(getNodeName(), rpMetadata);
  //
  //  Mark this buffer as USED by this user.
  //  Mark this buffer as RELEASE by this user.
  /*rStreamBufferSet.markUserStatus(
          streamId, getNodeId(),
          IUsersManager::UserStatus::USED |
          IUsersManager::UserStatus::RELEASE
          );*/
}
