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

#define LOG_TAG "MtkCam/Raw16Node"
//
#include <mtkcam-interfaces/isphal/IDngInfo.h>
#include <mtkcam-interfaces/pipeline/hwnode/RAW16Node.h>
#include <mtkcam-interfaces/pipeline/stream/IStreamBuffer.h>
#include <mtkcam-interfaces/pipeline/stream/IStreamInfo.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/utils/std/common.h>
//
#include <sys/prctl.h>
#include <sys/resource.h>
//
#include <atomic>
#include <condition_variable>
#include <list>
#include <memory>
#include <mutex>
#include <thread>
//
#include "BaseNode.h"
//
#include <MTKDngOp.h>

namespace NSCam {
namespace v3 {
namespace pipeline {

/******************************************************************************
 *
 ******************************************************************************/
#define RAW16THREAD_NAME ("Cam@Raw16")
#define RAW16THREAD_POLICY (SCHED_OTHER)
#define RAW16THREAD_PRIORITY (0)

/******************************************************************************
 *
 ******************************************************************************/
CAM_ULOG_DECLARE_MODULE_ID(MOD_RAW16_NODE);
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGMA("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGMF("[%s] " fmt, __FUNCTION__, ##arg)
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

#ifndef PROPERTY_VALUE_MAX
#define PROPERTY_VALUE_MAX 92
#endif

/******************************************************************************
 *
 ******************************************************************************/
class RAW16NodeImp : public BaseNode, public RAW16Node {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Implementations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  ////                                            Definitions.
  typedef std::shared_ptr<IPipelineFrame> QueNode_T;
  typedef std::list<QueNode_T> Que_T;

 public:  ////                    Operations.
  RAW16NodeImp();

  ~RAW16NodeImp();

  virtual MERROR config(ConfigParams const& rParams);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  IPipelineNode Interface.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  ////                    Operations.
  virtual MERROR init(InitParams const& rParams);

  virtual MERROR uninit();

  virtual MERROR flush();

  virtual MERROR flush(std::shared_ptr<IPipelineFrame> const& pFrame);

  virtual MERROR queue(std::shared_ptr<IPipelineFrame> pFrame);

 protected:               ////                    Operations.
  MERROR onDequeRequest(  // TODO(MTK): check frameNo
      std::shared_ptr<IPipelineFrame>& rpFrame);

  MVOID onProcessFrame(std::shared_ptr<IPipelineFrame> const& pFrame);

  MVOID waitForRequestDrained();

  MERROR getImageBufferAndLock(
      std::shared_ptr<IPipelineFrame> const& pFrame,
      StreamId_T const streamId,
      std::shared_ptr<IImageStreamInfo> const streamInfo,
      std::shared_ptr<IImageStreamBuffer>& rpStreamBuffer,
      std::shared_ptr<mcam::IImageBuffer>& rpImageBuffer,
      MBOOL const isInStream);

  MBOOL unpackRaw10(std::shared_ptr<mcam::IImageBuffer>& rpInImageBuffer,
                    std::shared_ptr<mcam::IImageBuffer>& rpOutImageBuffer);

  MERROR errorHandle(std::shared_ptr<IPipelineFrame> const& pFrame);

  MVOID unlockImage(std::shared_ptr<IImageStreamBuffer>& rpStreamBuffer,
                    std::shared_ptr<mcam::IImageBuffer>& rpImageBuffer);

  MERROR getMetadataAndLock(std::shared_ptr<IPipelineFrame> const& pFrame,
                            StreamId_T const streamId,
                            std::shared_ptr<IMetaStreamBuffer>& rpStreamBuffer,
                            IMetadata*& rpMetadata);

  MVOID returnMetadataAndUnlock(
      std::shared_ptr<IPipelineFrame> const& pFrame,
      StreamId_T const streamId,
      std::shared_ptr<IMetaStreamBuffer> rpStreamBuffer,
      IMetadata* rpMetadata,
      MBOOL success = MTRUE);

  MERROR updateDNGMeta(std::shared_ptr<IPipelineFrame> const& pFrame);

  MBOOL isInMetaStream(StreamId_T const streamId) const;

 protected:
  MERROR threadSetting();

 protected:  ////                    Data Members. (Request Queue)
  mutable std::mutex mRequestQueueLock;
  std::condition_variable mRequestQueueCond;
  Que_T mRequestQueue;
  MBOOL mbRequestDrained;
  std::condition_variable mbRequestDrainedCond;
  MBOOL mbRequestExit;
  std::shared_ptr<IMetaStreamInfo> mpInAppMeta;
  std::shared_ptr<IMetaStreamInfo> mpInHalMeta;
  std::shared_ptr<IMetaStreamInfo> mpOutAppMeta;

 private:  ////                     Threads
  std::thread mUnpackThread;
  std::atomic_bool mbThreadExit;
  MINT32 mLogLevel;
};

/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<RAW16Node> RAW16Node::createInstance() {
  MY_LOGD("createInstance");
  return std::make_shared<RAW16NodeImp>();
}

/******************************************************************************
 *
 ******************************************************************************/
RAW16NodeImp::RAW16NodeImp()
    : BaseNode(),
      RAW16Node()
      //
      ,
      mbRequestDrained(MFALSE),
      mbRequestExit(MFALSE)
      //
      ,
      mbThreadExit(false)
      //
      ,
      mLogLevel(0) {
  mNodeName = "RAW16Node";  // default name
  mLogLevel = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.log", 0);
  if (mLogLevel == 0) {
    mLogLevel = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.log.Raw16Node", 0);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
RAW16NodeImp::~RAW16NodeImp() {}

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
MERROR
RAW16NodeImp::init(InitParams const& rParams) {
  FUNC_START;
  //
  mOpenId = rParams.openId;
  mNodeId = rParams.nodeId;
  mNodeName = rParams.nodeName != nullptr ? rParams.nodeName : "";
  //
  MY_LOGD("OpenId %d, nodeId %#" PRIxPTR ", name %s", getOpenId(), getNodeId(),
          getNodeName());
  //
  mUnpackThread = std::thread([this] {
    ::prctl(PR_SET_NAME, RAW16THREAD_NAME, 0, 0, 0);

    threadSetting();

    std::shared_ptr<IPipelineFrame> pFrame;
    while (!mbThreadExit.load(std::memory_order_acquire) &&
           0 == onDequeRequest(pFrame) && pFrame) {
      onProcessFrame(pFrame);
    }
    MY_LOGD("exit unpack thread");
  });

  FUNC_END;
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
RAW16NodeImp::config(ConfigParams const& rParams) {
  FUNC_START;
  mpInAppMeta = rParams.pInAppMeta;
  mpInHalMeta = rParams.pInHalMeta;
  mpOutAppMeta = rParams.pOutAppMeta;
  FUNC_END;
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
RAW16NodeImp::uninit() {
  FUNC_START;
  //
  if (0 != flush())
    MY_LOGE("flush failed");
  //
  // exit threads
  mbThreadExit.store(true, std::memory_order_release);
  {
    // TODO(MTK): refine this
    std::lock_guard<std::mutex> _l(mRequestQueueLock);
    mbRequestExit = MTRUE;
    mRequestQueueCond.notify_all();
  }
  // join
  if (mUnpackThread.joinable()) {
    mUnpackThread.join();
  }
  //
  FUNC_END;
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
RAW16NodeImp::flush(std::shared_ptr<IPipelineFrame> const& pFrame) {
  return BaseNode::flush(pFrame);
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
RAW16NodeImp::flush() {
  FUNC_START;
  //
  // 1. clear requests
  {
    std::lock_guard<std::mutex> _l(mRequestQueueLock);
    //
    auto it = mRequestQueue.begin();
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
RAW16NodeImp::queue(std::shared_ptr<IPipelineFrame> pFrame) {
  FUNC_START;
  //
  if (!pFrame.get()) {
    MY_LOGE("Null frame");
    return -EINVAL;
  }

  std::lock_guard<std::mutex> _l(mRequestQueueLock);

  //  Make sure the request with a smaller frame number has a higher priority.
  auto it = mRequestQueue.end();
  for (; it != mRequestQueue.begin();) {
    --it;
    if (0 <= (MINT32)(pFrame->getFrameNo() - (*it)->getFrameNo())) {
      ++it;  // insert(): insert before the current node
      break;
    }
  }

  mRequestQueue.insert(it, pFrame);

  mRequestQueueCond.notify_all();
  //
  FUNC_END;
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
RAW16NodeImp::onDequeRequest(std::shared_ptr<IPipelineFrame>& rpFrame) {
  FUNC_START;
  //
  std::unique_lock<std::mutex> _l(mRequestQueueLock);
  //
  //  Wait until the queue is not empty or not going exit
  while (mRequestQueue.empty() && !mbRequestExit) {
    // set dained flag
    mbRequestDrained = MTRUE;
    mbRequestDrainedCond.notify_all();
    //
    mRequestQueueCond.wait(_l);
  }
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
MVOID
RAW16NodeImp::onProcessFrame(std::shared_ptr<IPipelineFrame> const& pFrame) {
  FUNC_START;
  //
  IPipelineFrame::IOMaps IOMapSet;

  MBOOL bUnpackSuccess;

  auto pStreamInfoSet = pFrame->getStreamInfoSets();
  if (pStreamInfoSet == nullptr) {
    MY_LOGE("getStreamInfoSets failed");
    return;
  }
  auto toImageStreamInfo = [&pStreamInfoSet](auto streamId) {
    auto it = pStreamInfoSet->image.find(streamId);
    return (it != pStreamInfoSet->image.end()) ? it->second : nullptr;
  };

  if (0 != pFrame->queryNodeIOMaps(getNodeId(), &IOMapSet) ||
      IOMapSet.image.size() != 1) {
    MY_LOGE("queryNodeIOMaps failed, IOMap img/meta: %zu/%zu",
            IOMapSet.image.size(), IOMapSet.meta.size());
    errorHandle(pFrame);
    return;
  }

  auto const& imageIOMap = IOMapSet.image[0];
  StreamId_T const streamInId = *imageIOMap.in.begin();
  std::shared_ptr<IImageStreamInfo> const streamInInfo =
      toImageStreamInfo(streamInId);
  StreamId_T const streamOutId = *imageIOMap.out.begin();
  std::shared_ptr<IImageStreamInfo> const streamOutInfo =
      toImageStreamInfo(streamOutId);

  //
  {
    IStreamBufferSet& streamBufferSet = pFrame->getStreamBufferSet();
    // handle input stream
    std::shared_ptr<IImageStreamBuffer> pInImageStreamBuffer = NULL;
    std::shared_ptr<mcam::IImageBuffer> pInImageBuffer = NULL;

    MERROR const err =
        getImageBufferAndLock(pFrame, streamInId, streamInInfo,
                              pInImageStreamBuffer, pInImageBuffer, MTRUE);

    if (err != 0) {
      MY_LOGE("getImageBufferAndLock err = %d", err);
      unlockImage(pInImageStreamBuffer, pInImageBuffer);
      errorHandle(pFrame);
      return;
    }

    // handle output stream
    std::shared_ptr<IImageStreamBuffer> pOutImageStreamBuffer = NULL;
    std::shared_ptr<mcam::IImageBuffer> pOutImageBuffer = NULL;

    MERROR const err1 =
        getImageBufferAndLock(pFrame, streamOutId, streamOutInfo,
                              pOutImageStreamBuffer, pOutImageBuffer, MFALSE);

    if (err1 != 0) {
      MY_LOGE("getImageBufferAndLock err = %d", err);
      unlockImage(pOutImageStreamBuffer, pOutImageBuffer);
      errorHandle(pFrame);
      return;
    }
    //
    MINT const bufferInFormat = pInImageBuffer->getImgFormat();
    if (eImgFmt_BAYER10 != bufferInFormat)
      MY_LOGE("Not Support This Format:0x%x", pInImageBuffer->getImgFormat());

    bUnpackSuccess = unpackRaw10(pInImageBuffer, pOutImageBuffer);

    // unlock inputstream
    pInImageBuffer->unlockBuf(getNodeName());
    pInImageStreamBuffer->unlock(getNodeName(),
                                 pInImageBuffer->getImageBufferHeap());

    streamBufferSet.markUserStatus(
        pInImageStreamBuffer->getStreamInfo()->getStreamId(), getNodeId(),
        IUsersManager::UserStatus::USED | IUsersManager::UserStatus::RELEASE);

    // unlock outputstream
    pOutImageBuffer->unlockBuf(getNodeName());
    pOutImageStreamBuffer->unlock(getNodeName(),
                                  pOutImageBuffer->getImageBufferHeap());

    pOutImageStreamBuffer->markStatus(bUnpackSuccess
                                          ? STREAM_BUFFER_STATUS::WRITE_OK
                                          : STREAM_BUFFER_STATUS::WRITE_ERROR);

    streamBufferSet.markUserStatus(
        pOutImageStreamBuffer->getStreamInfo()->getStreamId(), getNodeId(),
        IUsersManager::UserStatus::USED | IUsersManager::UserStatus::RELEASE);
    //
    MERROR result = updateDNGMeta(pFrame);

    if (result != 0) {
      MY_LOGW("update DNG Metadata fail!");
    }

    // release
    streamBufferSet.applyRelease(getNodeId());
  }
  onDispatchFrame(pFrame);

  FUNC_END;
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
MVOID
RAW16NodeImp::waitForRequestDrained() {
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
RAW16NodeImp::getImageBufferAndLock(
    std::shared_ptr<IPipelineFrame> const& pFrame,
    StreamId_T const streamId,
    std::shared_ptr<IImageStreamInfo> const streamInfo,
    std::shared_ptr<IImageStreamBuffer>& rpStreamBuffer,
    std::shared_ptr<mcam::IImageBuffer>& rpImageBuffer,
    MBOOL const isInStream) {
  IStreamBufferSet& rStreamBufferSet = pFrame->getStreamBufferSet();
  std::shared_ptr<mcam::IImageBufferHeap> pImageBufferHeap = NULL;
  MERROR const err = ensureImageBufferAvailable_(
      pFrame->getFrameNo(), streamId, rStreamBufferSet, rpStreamBuffer);

  if (err != 0)
    return err;
  //
  //  Query the group usage.
  MUINT const groupUsage = rpStreamBuffer->queryGroupUsage(getNodeId());

  if (isInStream) {
    pImageBufferHeap = rpStreamBuffer->tryReadLock(getNodeName());
  } else {
    pImageBufferHeap = rpStreamBuffer->tryWriteLock(getNodeName());
  }

  if (pImageBufferHeap == NULL) {
    MY_LOGE("pImageBufferHeap == NULL");
    return -EINVAL;
  }
  MY_LOGD("@pImageBufferHeap->getBufSizeInBytes(0) = %zu",
          pImageBufferHeap->getBufSizeInBytes(0));
  if (pImageBufferHeap->getImgFormat() == eImgFmt_BLOB) {
    auto vImageBuffer = pImageBufferHeap->createImageBuffers_FromBlobHeap(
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
  rpImageBuffer->lockBuf(getNodeName(), groupUsage);

  MY_LOGD("stream buffer: (%#" PRIx64 ") %p, heap: %p, buffer: %p, usage: 0x%x",
          streamId, rpStreamBuffer.get(), pImageBufferHeap.get(),
          rpImageBuffer.get(), groupUsage);

  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
RAW16NodeImp::threadSetting() {
  //
  //  thread policy & priority
  //  Notes:
  //      Even if pthread_create() with SCHED_OTHER policy, a newly-created
  //      thread may inherit the non-SCHED_OTHER policy & priority of the thread
  //      creator. And thus, we must set the expected policy & priority after a
  //      thread creation.
  struct sched_param sched_p;
  ::sched_getparam(0, &sched_p);
  if (RAW16THREAD_POLICY == SCHED_OTHER) {
    sched_p.sched_priority = 0;
    ::sched_setscheduler(0, RAW16THREAD_POLICY, &sched_p);
    ::setpriority(PRIO_PROCESS, 0,
                  RAW16THREAD_PRIORITY);  //  Note: "priority" is nice value.
  } else {
    sched_p.sched_priority =
        RAW16THREAD_PRIORITY;  //  Note: "priority" is real-time priority.
    ::sched_setscheduler(0, RAW16THREAD_POLICY, &sched_p);
  }

  MY_LOGD("tid(%d) policy(%d) priority(%d)", ::gettid(), RAW16THREAD_POLICY,
          RAW16THREAD_PRIORITY);

  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
MBOOL
RAW16NodeImp::unpackRaw10(
    std::shared_ptr<mcam::IImageBuffer>& rpInImageBuffer,
    std::shared_ptr<mcam::IImageBuffer>& rpOutImageBuffer) {
  // for InImageBuffer is unpack format
  if (isHalUnpackRawFormat((EImageFormat)(rpInImageBuffer->getImgFormat()))) {
    if (rpInImageBuffer->getBufSizeInBytes(0) >
        rpOutImageBuffer->getBufSizeInBytes(0)) {
      MY_LOGE("in-imgbuf is oversize for out-imgbuf");
      return MFALSE;
    } else {
      memcpy(reinterpret_cast<void*>(rpOutImageBuffer->getBufVA(0)),
             reinterpret_cast<void*>(rpInImageBuffer->getBufVA(0)),
             rpOutImageBuffer->getBufSizeInBytes(0));
      return MTRUE;
    }
  }

  MTKDngOp* MyDngop = NULL;
  DngOpResultInfo MyDngopResultInfo;
  DngOpImageInfo MyDngopImgInfo;
  // upack parameter
  MyDngop = MyDngop->createInstance(DRV_DNGOP_UNPACK_OBJ_SW);

  MyDngopImgInfo.Width = rpInImageBuffer->getImgSize().w;
  MyDngopImgInfo.Height = rpInImageBuffer->getImgSize().h;
  MyDngopImgInfo.Stride_src = rpInImageBuffer->getBufStridesInBytes(0);
  MyDngopImgInfo.srcAddr =
      reinterpret_cast<void*>(rpInImageBuffer->getBufVA(0));
  MyDngopImgInfo.BIT_NUM = 10;
  switch (rpOutImageBuffer->getImgFormat()) {
    case eImgFmt_BAYER8_UNPAK:
      MyDngopImgInfo.BIT_NUM_DST = 8;
      MyDngopImgInfo.Bit_Depth = 8;
      break;
    case eImgFmt_BAYER10_UNPAK:
      MyDngopImgInfo.BIT_NUM_DST = 10;
      MyDngopImgInfo.Bit_Depth = 10;
      break;
    case eImgFmt_BAYER12_UNPAK:
      MyDngopImgInfo.BIT_NUM_DST = 12;
      MyDngopImgInfo.Bit_Depth = 12;
      break;
    case eImgFmt_BAYER14_UNPAK:
      MyDngopImgInfo.BIT_NUM_DST = 14;
      MyDngopImgInfo.Bit_Depth = 14;
      break;
    case eImgFmt_BAYER15_UNPAK:
      MyDngopImgInfo.BIT_NUM_DST = 15;
      MyDngopImgInfo.Bit_Depth = 15;
      break;
    case eImgFmt_BAYER16_UNPAK:
      MyDngopImgInfo.BIT_NUM_DST = 16;
      MyDngopImgInfo.Bit_Depth = 16;
      break;
    default:
      MY_LOGE("no matched unpack stream format");
      break;
  }
  MY_LOGD("unpack image:(wxh) = (%dx%d), srcStride = %d, srcAddr = %p",
          MyDngopImgInfo.Width, MyDngopImgInfo.Height,
          MyDngopImgInfo.Stride_src, MyDngopImgInfo.srcAddr);

  {
    if (mLogLevel) {
      char filename[256];
      if (0 > snprintf(filename, sizeof(filename),
                       "/sdcard/DCIM/Camera/RAW10_%d_%d_%d.raw",
                       rpInImageBuffer->getImgSize().w,
                       rpInImageBuffer->getImgSize().h,
                       (MINT32)rpInImageBuffer->getBufStridesInBytes(0))) {
        MY_LOGW("snprintf failed");
      }
      NSCam::Utils::saveBufToFile(filename,
                                  (unsigned char*)rpInImageBuffer->getBufVA(0),
                                  rpInImageBuffer->getBufSizeInBytes(0));
    }
  }

  MyDngopImgInfo.Stride_dst = rpOutImageBuffer->getBufStridesInBytes(0);
  MyDngopImgInfo.Buff_size =
      (MyDngopImgInfo.Stride_dst * MyDngopImgInfo.Height);

  MyDngopResultInfo.ResultAddr =
      reinterpret_cast<void*>(rpOutImageBuffer->getBufVA(0));
  MY_LOGD("dstStride = %d, buffsize = %d, ResultAddr = %p",
          MyDngopImgInfo.Stride_dst, MyDngopImgInfo.Buff_size,
          (MUINT16*)MyDngopResultInfo.ResultAddr);
  // unpack
  MyDngop->DngOpMain(reinterpret_cast<void*>(&MyDngopImgInfo),
                     reinterpret_cast<void*>(&MyDngopResultInfo));
  MY_LOGD("@@fist byte:%x",
          *(reinterpret_cast<MINT8*>(rpOutImageBuffer->getBufVA(0))));

  {
    if (mLogLevel) {
      char filename[256];
      if (0 > snprintf(filename, sizeof(filename),
                       "/sdcard/DCIM/Camera/RAW16_%d_%d_%d.raw",
                       rpOutImageBuffer->getImgSize().w,
                       rpOutImageBuffer->getImgSize().h,
                       (MINT32)rpOutImageBuffer->getBufStridesInBytes(0))) {
        MY_LOGW("snprintf failed");
      }
      NSCam::Utils::saveBufToFile(filename,
                                  (unsigned char*)rpOutImageBuffer->getBufVA(0),
                                  rpOutImageBuffer->getBufSizeInBytes(0));
    }
  }

  // destroy(unpack end)
  MyDngop->destroyInstance(MyDngop);

  MY_LOGE_IF(S_DNGOP_OK != MyDngopResultInfo.RetCode,
             "ErrPattern: %d, RetCode: %d", MyDngopResultInfo.ErrPattern,
             MyDngopResultInfo.RetCode);
  return (S_DNGOP_OK == MyDngopResultInfo.RetCode) ? MTRUE : MFALSE;
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
RAW16NodeImp::errorHandle(std::shared_ptr<IPipelineFrame> const& pFrame) {
  MY_LOGE("Discard frameNo=%d", pFrame->getRequestNo());

  MERROR err = BaseNode::flush(pFrame);

  return err;
}

/******************************************************************************
 *
 ******************************************************************************/

MVOID
RAW16NodeImp::unlockImage(std::shared_ptr<IImageStreamBuffer>& rpStreamBuffer,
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

MBOOL
RAW16NodeImp::isInMetaStream(StreamId_T const streamId) const {
  return isStream(mpInAppMeta, streamId) || isStream(mpInHalMeta, streamId);
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
RAW16NodeImp::getMetadataAndLock(
    std::shared_ptr<IPipelineFrame> const& pFrame,
    StreamId_T const streamId,
    std::shared_ptr<IMetaStreamBuffer>& rpStreamBuffer,
    IMetadata*& rpMetadata) {
  IStreamBufferSet& rStreamBufferSet = pFrame->getStreamBufferSet();
  MY_LOGD_IF(1, "nodeID %#" PRIxPTR " streamID %#" PRIxPTR " ", getNodeId(),
             streamId);
  MERROR const err = ensureMetaBufferAvailable_(
      pFrame->getFrameNo(), streamId, rStreamBufferSet, rpStreamBuffer);

  if (err != 0) {
    MY_LOGD_IF(rpStreamBuffer == NULL,
               "streamId(%#" PRIxPTR ") meta streamBuf not exit", streamId);
    return err;
  }

  rpMetadata = isInMetaStream(streamId)
                   ? rpStreamBuffer->tryReadLock(getNodeName())
                   : rpStreamBuffer->tryWriteLock(getNodeName());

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
RAW16NodeImp::returnMetadataAndUnlock(
    std::shared_ptr<IPipelineFrame> const& pFrame,
    StreamId_T const streamId,
    std::shared_ptr<IMetaStreamBuffer> rpStreamBuffer,
    IMetadata* rpMetadata,
    MBOOL success) {
  IStreamBufferSet& rStreamBufferSet = pFrame->getStreamBufferSet();
  //
  if (rpStreamBuffer.get() == NULL) {
    MY_LOGE("StreamId %#" PRIx64 ": rpStreamBuffer == NULL", streamId);
    return;
  }
  //
  // Buffer Producer must set this status.
  if (!isInMetaStream(streamId)) {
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
  rStreamBufferSet.markUserStatus(
      streamId, getNodeId(),
      IUsersManager::UserStatus::USED | IUsersManager::UserStatus::RELEASE);
}

MERROR
RAW16NodeImp::updateDNGMeta(std::shared_ptr<IPipelineFrame> const& pFrame) {
  IMetadata* pInMeta_App = NULL;
  IMetadata* pInMeta_Hal = NULL;
  IMetadata* pOutMeta_App = NULL;
  IMetadata rDngMeta;
  MERROR err = 0;
  std::shared_ptr<IMetaStreamBuffer> pInMetaStream_App = NULL;
  std::shared_ptr<IMetaStreamBuffer> pInMetaStream_Hal = NULL;
  std::shared_ptr<IMetaStreamBuffer> pOutMetaStream_App = NULL;

  if (mpInAppMeta == NULL || mpInHalMeta == NULL) {
    MY_LOGW("metadata is not given");
    return -EINVAL;
  }
  err = getMetadataAndLock(pFrame, mpInAppMeta->getStreamId(),
                           pInMetaStream_App, pInMeta_App);
  if (err != 0)
    return -EINVAL;

  err = getMetadataAndLock(pFrame, mpInHalMeta->getStreamId(),
                           pInMetaStream_Hal, pInMeta_Hal);

  if (err != 0)
    return -EINVAL;

  if (mpOutAppMeta != NULL) {
    err = getMetadataAndLock(pFrame, mpOutAppMeta->getStreamId(),
                             pOutMetaStream_App, pOutMeta_App);
  }

  if (err != 0)
    return -EINVAL;

  if (pInMeta_Hal != NULL && pInMeta_App != NULL && pOutMeta_App != NULL) {
    if (auto pDngInfo = NS3Av3::IDngInfo::getInstance(LOG_TAG, getOpenId())) {
      rDngMeta = pDngInfo->getShadingMapFromHal(*pInMeta_Hal, *pInMeta_App);
      *pOutMeta_App += rDngMeta;
    } else {
      MY_LOGE("IDngInfo::getInstance is nullptr");
    }
  }

  returnMetadataAndUnlock(pFrame, mpInAppMeta->getStreamId(), pInMetaStream_App,
                          pInMeta_App);

  returnMetadataAndUnlock(pFrame, mpInHalMeta->getStreamId(), pInMetaStream_Hal,
                          pInMeta_Hal);
  if (mpOutAppMeta != NULL) {
    returnMetadataAndUnlock(pFrame, mpOutAppMeta->getStreamId(),
                            pOutMetaStream_App, pOutMeta_App);
  }

  return err;
}
};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam
