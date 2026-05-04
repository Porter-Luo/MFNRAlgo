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

#define LOG_TAG "MtkCam/JpegNode"
//
#include <camera_custom_exif.h>
#include <pthread.h>
#include <sys/prctl.h>
#include <sys/mman.h>
#include <sys/syscall.h>
#include <algorithm>
#include <map>
#include <memory>
#include <string>
#include <future>
#include <utility>
#include <vector>
#include <type_traits>
#include <fstream>
#include "JpegNodeImp.h"
#include "debug_exif/cam/dbg_cam_param.h"
//
// ISP HIDL HEIF
#include "media/NdkMediaMuxer.h"
// JpegR
#include "MTKULTRAHDR.h"

#define USAGE (mcam::eBUFFER_USAGE_SW_READ_OFTEN  |             \
               mcam::eBUFFER_USAGE_SW_WRITE_OFTEN |             \
               mcam::eBUFFER_USAGE_HW_CAMERA_READ |             \
               mcam::eBUFFER_USAGE_HW_CAMERA_WRITE)

namespace NSCam {
namespace v3 {

using pipeline::BaseNode;
using pipeline::IPipelineFrame;
using pipeline::JpegNode;
using pipeline::prerelease::IPreReleaseRequestMgr;

using mediatek::ultrahdr::ultrahdr_color_gamut;
using mediatek::ultrahdr::jpegr_compressed_struct;
using mediatek::ultrahdr::jpegr_exif_struct;
using mediatek::ultrahdr::jpegr_uncompressed_struct;
using mediatek::ultrahdr::MTKULTRAHDR;
using mediatek::ultrahdr::ultrahdr_transfer_function;
using mediatek::ultrahdr::ultrahdr_pixel_format;

#ifdef MTKCAM_JPEG_ASYNC_WAIT_ENCODE_REQ
static const bool kIsAsyncWaitEncodeRequest = true;
#else
static const bool kIsAsyncWaitEncodeRequest = false;
#endif

// Jpeg encode block unit
static const int g_encodeUnit = 16;

static constexpr auto GRID_WIDTH = 512;
static constexpr auto GRID_HEIGHT = 512;
static constexpr size_t JPEG_SOI_MARKER_SIZE = 2;

// Alignment
#define ALIGN(_sz, _align) ((_sz + (_align - 1)) & ~(_align - 1))

/******************************************************************************
 *
 ******************************************************************************/
static inline MBOOL isStream(std::shared_ptr<IStreamInfo> pStreamInfo,
                             StreamId_T streamId) {
  return pStreamInfo.get() && pStreamInfo->getStreamId() == streamId;
}

template <typename T>
static inline MBOOL tryGetMetadata(IMetadata const* const pMetadata,
                                   MUINT32 const tag,
                                   T& rVal) {
  if (pMetadata == NULL) {
    MY_LOGE("pMetadata == NULL");
    return MFALSE;
  }

  IMetadata::IEntry entry = pMetadata->entryFor(tag);
  if (!entry.isEmpty()) {
    rVal = entry.itemAt(0, Type2Type<T>());
    return MTRUE;
  }
  return MFALSE;
}

template <typename T>
static inline MVOID updateEntry(IMetadata* pMetadata,
                                MUINT32 const tag,
                                T const& val) {
  if (pMetadata == NULL) {
    MY_LOGE("pMetadata == NULL");
    return;
  }

  IMetadata::IEntry entry(tag);
  entry.push_back(val, Type2Type<T>());
  pMetadata->update(tag, entry);
}

static MBOOL isHwEncodeSupported(int const format) {
  if (format == eImgFmt_YUY2 || format == eImgFmt_NV12 ||
      format == eImgFmt_NV21 || format == eImgFmt_AFBC_NV12 ||
      format == eImgFmt_AFBC_NV21)
    return MTRUE;
  return MFALSE;
}

static MRect calCropAspect(MSize const& srcSize, MSize const& dstSize) {
  MRect crop;
#define align2(x) (((x) + 1) & (~0x1))
  MUINT32 val0 = srcSize.w * dstSize.h;
  MUINT32 val1 = srcSize.h * dstSize.w;
  if (val0 > val1) {
    crop.s.w = align2(val1 / dstSize.h);
    crop.s.h = srcSize.h;
    crop.p.x = (srcSize.w - crop.s.w) / 2;
    crop.p.y = 0;
  } else if (val0 < val1) {
    crop.s.w = srcSize.w;
    crop.s.h = align2(val0 / dstSize.w);
    crop.p.x = 0;
    crop.p.y = (srcSize.h - crop.s.h) / 2;
  } else {
    crop = MRect(MPoint(0, 0), srcSize);
  }
#undef align2
  return crop;
}

static MUINT32 calcZoomRatio(MBOOL const jpeg_configured,
                             MRect const& cropRegion,
                             MRect const& activeArray,
                             MSize const& rSize,
                             MINT32 const enableLog) {
  MUINT32 zoomRatio = 100;
  if (!jpeg_configured) {
    MY_LOGW("jpeg stream is not configured");
    return zoomRatio;
  }

  MRect const cropAspect = calCropAspect(cropRegion.s, rSize);
  if (!cropAspect.s) {
    MY_LOGW("cropRegion(%d, %d, %dx%d), jpeg size %dx%d", cropRegion.p.x,
            cropRegion.p.y, cropRegion.s.w, cropRegion.s.h, rSize.w, rSize.h);
    return zoomRatio;
  }

  {
    MUINT32 val0 = cropAspect.s.w * activeArray.s.h;
    MUINT32 val1 = cropAspect.s.h * activeArray.s.w;
    if (val0 > val1)
      zoomRatio = activeArray.s.w * 100 / cropAspect.s.w;
    else
      zoomRatio = activeArray.s.h * 100 / cropAspect.s.h;
  }

  MY_LOGD_IF(enableLog,
             "active(%d, %d, %dx%d), cropRegion(%d, %d, %dx%d), zoomRatio %d",
             activeArray.p.x, activeArray.p.y, activeArray.s.w, activeArray.s.h,
             cropRegion.p.x, cropRegion.p.y, cropRegion.s.w, cropRegion.s.h,
             zoomRatio);
  return zoomRatio;
}

static MVOID dumpYUVBuffer(MUINT32 const reqNo,
                           MUINT32 const frameNo,
                           std::shared_ptr<mcam::IImageBuffer>& rpImageBuffer,
                           const string& name) {
  char filename[256] = {0};
  if (0 > ::snprintf(filename, sizeof(filename),
                     "/data/vendor/JpegYuv/%s_r%d_f%d_%dx%d_%d.yuv",
                     name.c_str(), reqNo, frameNo,
                     rpImageBuffer->getImgSize().w,
                     rpImageBuffer->getImgSize().h,
                     rpImageBuffer->getFD(0))) {
    MY_LOGW("snprintf failed");
  }

  MBOOL rets = rpImageBuffer->saveToFile(filename);
  MY_LOGI("[DUMP_YUV] SaveFile[%s]:(%d)", filename, rets);
}

std::shared_ptr<JpegNode> JpegNode::createInstance() {
  JpgLog();
  return std::make_shared<JpegNodeImp>();
}

JpegNodeImp::JpegNodeImp()
    : BaseNode(),
      JpegNode()
      //
      ,
      mConfigLock(),
      mpInAppMeta(NULL),
      mpInHalMeta_capture(NULL),
      mpInHalMeta_streaming(NULL),
      mpOutMetaStreamInfo_Result(NULL),
      mpInYuv_main(NULL),
      mpInYuv_thumbnail(NULL),
      mpInAppYuv_main(NULL),
      mpOutJpeg(NULL),
      mpOutJpegAppSegments(NULL),
      mpOutInternalJpeg(NULL),
      mpOutJpeg_r(NULL),
      mOutputJpegStreamBuf(NULL),
      mpMainYuvWorkingBufferHeap(NULL),
      mpMainJpegWorkingBufferHeap(NULL),
      mbRequestDrained(MFALSE),
      mbRequestExit(MFALSE),
      mbRequestDequeSuspend(MFALSE),
      mInQueuePreReleaseRequestNum(0),
      mIsPreReleaseRequest(MFALSE),
      mPropPreReleaseMode(0),
      mIsPreReleaseEnable(MFALSE),
      mbAppnOnly(MFALSE),
      mHeicYuvSize(),
      mGridInfoOffset(0),
      mpJpegFrame(NULL),
      mIsAsyncWaitEncodeReqEnable(MFALSE),
      mPropJpegAsyncMode(0),
      mJpegAsyncWaitEncodeReqLevel(0),
      mPropJpegSwMode(0) {
  JpgLog();
  mNodeName = "JpegNode";  // default name

  MINT32 enable = NSCam::Utils::Properties::property_get_int32(
      "vendor.jpeg.rotation.enable", 1);
  info.mJpegRotationEnable = (enable & 0x1) ? MTRUE : MFALSE;
  MY_LOGD_IF(info.mJpegRotationEnable, "Jpeg Rotation enable");

  info.mLogLevel = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.log", 0);
  if (info.mLogLevel == 0) {
    info.mLogLevel = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.log.JpegNode", 0);
  }
  MINT32 enableDbg;
#if (MTKCAM_HW_NODE_LOG_LEVEL_DEFAULT > 3)
  enableDbg = 1;  // for ENG build
#elif(MTKCAM_HW_NODE_LOG_LEVEL_DEFAULT > 2)
  enableDbg = 1;  // for USERDEBUG build
#else
  enableDbg = 0;  // for USER build
#endif
  info.mDbgInfoEnable = enableDbg;
  info.muDumpYuvBuffer = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.JpegNode.dump.yuv", 0);
  info.muDumpJpegBuffer = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.JpegNode.dump.jpg", 0);
  info.mFlip = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.Jpeg.flip", 0);
  mPropPreReleaseMode = NSCam::Utils::Properties::property_get_int32(
      "persist.vendor.camera.bgservice.mode", 0);

  MINT32 propAsyncMode = 0;
  MINT32 propJpegSwMode = 0;

  if (kIsAsyncWaitEncodeRequest)
    propAsyncMode = 4;

  mJpegAsyncWaitEncodeReqLevel = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.jpeg.async", propAsyncMode);

  mPropJpegSwMode = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.jpeg.swmode", propJpegSwMode);

  mpCtrler = CapturePerfCtrler::createInstance("JpegNode",
      CapturePerfCtrler::kBoostCPU | CapturePerfCtrler::kBoostDRAM);

  sem_init(&mRequestQueueCond, 0, 0);
  sem_init(&mbRequestDrainedCond, 0, 1);  // fix to 1
  sem_init(&mbRequestDequeSuspendCond, 0, 0);

  sem_init(&mReqNewTriggerEncodeCond, 0, 0);
  sem_init(&mReqWaitDoneQueueStillFreeCond, 0,
           1);  // depends on parallel degree (ex. 1,2,4)
  sem_init(&mReqWaitDoneQueueIdleCond, 0, 1);
}

JpegNodeImp::~JpegNodeImp() {
  JpgLog();
  sem_destroy(&mRequestQueueCond);
  sem_destroy(&mbRequestDrainedCond);
  sem_destroy(&mbRequestDequeSuspendCond);

  sem_destroy(&mReqNewTriggerEncodeCond);
  sem_destroy(&mReqWaitDoneQueueStillFreeCond);
  sem_destroy(&mReqWaitDoneQueueIdleCond);
}

static void onProcessRequest(JpegNodeImp& jpg, Request& req) {
  {
    // set thread naming
    pthread_setname_np(pthread_self(), JPEGTHREAD_NAME);
  }
  CAM_TRACE_NAME(__FUNCTION__);
  auto& enc_frame = req.getEncodeFrame();
  // lock buffer
  if (req.lockMeta() != 0) {
    MY_LOGE("lock request meta failed!");
    req.mbIsEncodeJpegError = MTRUE;
    return;
  }

  if (req.prepareMeta() != 0) {
    MY_LOGE("prepareMeta failed!");
    req.mbIsEncodeJpegError = MTRUE;
    return;
  }

  if (req.lockInImg() != 0) {
    MY_LOGE("lock request input image failed");
    req.mbIsEncodeJpegError = MTRUE;
    return;
  }

  if (req.prepareExif() != 0) {
    MY_LOGE("prepareExif failed!");
    return;
  }

  if (req.lockOutImg() != 0) {
    MY_LOGE("lock request output image failed");
    req.mbIsEncodeJpegError = MTRUE;
    return;
  }

  // CPU/DRAM boost setting
  static int debugBoostTime = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.jpegnode.cpu.boost.duration", 0);
  // JpegR: tone map & encode recovery map
  if (jpg.mIsJpegR) {
    int boostTime = 200;
    if (debugBoostTime != 0) {
      boostTime = debugBoostTime;
    }
    jpg.mpCtrler->perfBoost(boostTime);
    if (!jpg.toneMap(enc_frame)) {
      MY_LOGE("toneMap failed");
      req.mbIsEncodeJpegError = MTRUE;
      return;
    }

    jpg.mRecoveryMapAsyncStatus = std::async(std::launch::async,
      &JpegNodeImp::encodeRecoveryMap, &jpg, std::cref(enc_frame));
  }

  // encode flow
  enc_frame->muJpegSwMode = jpg.mPropJpegSwMode;
  if (!jpg.mbAppnOnly || jpg.mIsIspHidlHeif) {
    std::thread encodeThumbThread;
    if (enc_frame->mbHasThumbnail) {
      encodeThumbThread = std::thread(&JpegNodeImp::encodeThumbnailJpeg, &jpg,
                                      std::cref(enc_frame));
    }
    jpg.encodeMainJpeg(enc_frame);

    if (enc_frame->mbHasThumbnail && encodeThumbThread.joinable()) {
      encodeThumbThread.join();
    }
  } else {
    // Heif flow
    // CPU/DRAM boost
    int boostTime = 50;
    if (debugBoostTime != 0) {
      boostTime = debugBoostTime;
    }
    jpg.mpCtrler->perfBoost(boostTime);
    MY_LOGI("Heif: CPU boost duration: %d ms", boostTime);

    if (enc_frame->mbHasThumbnail)
      jpg.encodeThumbnailJpeg(enc_frame);
  }

  req.updateMetadata(enc_frame->mParams);

  // JpegR
  if (jpg.mIsJpegR) {
    if (jpg.mRecoveryMapAsyncStatus.valid()) {
      jpg.mRecoveryMapAsyncStatus.wait();
    }
    jpg.encodeJpegR(enc_frame);
    jpg.mpCtrler->perfRelease();
  }

  if (req.unlock() != 0) {
    MY_LOGE("request unlock failed!");
  }

  // exif
  jpg.encodeExif(enc_frame);

  if (jpg.mIsIspHidlHeif) {
    jpg.processHeif(enc_frame);
    {
      std::lock_guard<std::mutex> lock(jpg.mWorkingBufferLock);
      jpg.mvWorkingBuffer.push_back(JpegNodeImp::WorkingBuffer{
        std::move(enc_frame->mpHeifWorkingBuffer),
        std::move(enc_frame->mpAppSegmentWorkingBuffer)
      });
    }
    jpg.mWorkingBufferCV.notify_one();
  } else if (jpg.mIsJpegR) {
    {
      std::lock_guard<std::mutex> lock(jpg.mWorkingBufferLock);
      jpg.mvWorkingBuffer.push_back(JpegNodeImp::WorkingBuffer{
        nullptr, nullptr,
        std::move(enc_frame->mpThumbnailYuvWorkingBuffer)
      });
    }
    jpg.mWorkingBufferCV.notify_one();
  }

  return;
}

static void extractRequestLoop(JpegNodeImp& jpg) {
  JpgLog();

  bool stop = false;

  while (!stop) {
    std::shared_ptr<IPipelineFrame> pFrame = nullptr;
    {
      // wait for request queue & get the requestQueue lock
      jpg.mbRequestDrained = MTRUE;
      // sem_post(&jpg.mbRequestDrainedCond);

      // wait request enque
      MY_LOGD_IF(jpg.info.mLogLevel > 2, "wait mRequestQueueCond +");
      sem_wait(&jpg.mRequestQueueCond);
      MY_LOGD_IF(jpg.info.mLogLevel > 2, "wait mRequestQueueCond done -");

      if (jpg.mIsPreReleaseEnable) {
        // for bgs case, wait flush handle pre-release request

        MBOOL bSuspend = MFALSE;
        {
          std::lock_guard<std::mutex> _l(jpg.mRequestQueueLock);
          bSuspend = jpg.mbRequestDequeSuspend;
        }
        if (bSuspend == MTRUE) {
          // set dained flag
          {
            std::lock_guard<std::mutex> _l(jpg.mRequestQueueLock);
            jpg.mbRequestDrained = MTRUE;
          }
          // MY_LOGD("mbRequestDrainedCond broadcast!");
          // sem_post(&jpg.mbRequestDrainedCond);

          MY_LOGI("mRequestQueue.size:%zu mbRequestDequeSuspendCond wait+",
                  jpg.mRequestQueue.size());
          sem_wait(&jpg.mbRequestDequeSuspendCond);
          MY_LOGI("mRequestQueue.size:%zu mbRequestDequeSuspendCond wait-",
                  jpg.mRequestQueue.size());
          {
            std::lock_guard<std::mutex> _l(jpg.mRequestQueueLock);
            jpg.mbRequestDequeSuspend = MFALSE;
          }
        }
      }

      std::lock_guard<std::mutex> _l(jpg.mRequestQueueLock);
      MY_LOGD_IF(jpg.info.mLogLevel > 2, "extract Request ing...");

      // suspend flush, do this before mRequestQueueCond will block when empty
      // flush
      MY_LOGI("mbRequestDrainedCond wait + ");
      sem_wait(&jpg.mbRequestDrainedCond);
      MY_LOGI("mbRequestDrainedCond wait - ");

      if (jpg.mbRequestExit) {
        stop = true;
      } else if (!jpg.mRequestQueue.empty()) {
        // prepare Request
        if (jpg.mIsPreReleaseEnable) {
          if (jpg.mInQueuePreReleaseRequestNum > 0) {
            jpg.mIsPreReleaseRequest = MTRUE;
            jpg.mInQueuePreReleaseRequestNum--;

            jpg.mpJpegFrame = *jpg.mJpegFrameQueue.begin();
            jpg.mJpegFrameQueue.erase(jpg.mJpegFrameQueue.begin());
          } else {
            jpg.mIsPreReleaseRequest = MFALSE;
          }
        } else {
          jpg.mIsPreReleaseRequest = MFALSE;
        }

        //  Here the queue is not empty, take the first request from the queue.
        if (jpg.mIsPreReleaseRequest == MFALSE) {
          jpg.mbRequestDrained = MFALSE;
        } else {
          // pre-release flow
          // only first flush need to wait current frame done,
          // the rest flush don't need to wait.
          jpg.mbRequestDrained = MTRUE;
        }

        // jpg.mbRequestDrained = MFALSE;
        pFrame = *jpg.mRequestQueue.begin();
        jpg.mRequestQueue.erase(jpg.mRequestQueue.begin());
      }
    }
    if (pFrame != nullptr) {
      if (!jpg.mbAppnOnly) {
        jpg.processJpeg(pFrame, jpg);
      } else {
        jpg.processJpegAppSegments(pFrame, jpg);
      }
    }

    sem_post(&jpg.mbRequestDrainedCond);

    pFrame = nullptr;
    if (jpg.mIsPreReleaseRequest && jpg.mOutputJpegStreamBuf) {
      MY_LOGD("mark Jpeg buffer release");
      jpg.mOutputJpegStreamBuf->markUserStatus(jpg.getNodeId(),
        IUsersManager::UserStatus::USED | IUsersManager::UserStatus::RELEASE);
    }
  }
}

static void waitJpegEncodeReqDone(JpegNodeImp& jpg) {
  JpgLog();

  std::shared_ptr<jpeg_frame> pJpegWaitDoneFrame;

  while (1) {
    // wait encode new trigger
    MY_LOGI("mReqNewTriggerEncodeCond wait + ");
    sem_wait(&jpg.mReqNewTriggerEncodeCond);
    MY_LOGI("mReqNewTriggerEncodeCond wait - ");

    if (jpg.mbRequestExit) {
      MY_LOGD("got exit signal...");
      return;
    }

    {
      std::lock_guard<std::mutex> _l(jpg.mWaitDoneQueueLock);
      pJpegWaitDoneFrame = *jpg.mJpegWaitDoneQueue.begin();
      MY_LOGD("wait start: mJpegWaitDoneQueue size %lu! ",
              jpg.mJpegWaitDoneQueue.size());
    }

    auto& reqList(pJpegWaitDoneFrame->m_vReqList);
    auto& jpeg_threads(pJpegWaitDoneFrame->m_vReqEncodeThreads);
    std::shared_ptr<IPipelineFrame> pFrame = pJpegWaitDoneFrame->m_pFrame;

    MBOOL bIsEncodeError = MFALSE;
    for (size_t i = 0; i < jpeg_threads.size(); i++) {
      if (jpeg_threads[i].joinable())
        jpeg_threads[i].join();

      // check errors and do error handling
      if (reqList[i].mbIsEncodeJpegError == MTRUE) {
        MY_LOGE("encode error happens in req %zu!!", i);
        bIsEncodeError = MTRUE;
      }
    }

    if (bIsEncodeError == MFALSE) {
      jpg.finalizeEncodeFrame(pFrame);
    } else {
      jpg.errorHandle(pFrame);
    }
    jpg.mpJpegFrame = NULL;

    {
      std::lock_guard<std::mutex> _l(jpg.mWaitDoneQueueLock);

      int size = jpg.mJpegWaitDoneQueue.size();
      jpg.mJpegWaitDoneQueue.erase(jpg.mJpegWaitDoneQueue.begin());
      MY_LOGD("wait done: mJpegWaitDoneQueue size %d -> %lu! ", size,
              jpg.mJpegWaitDoneQueue.size());

      if (jpg.mJpegWaitDoneQueue.empty()) {
        sem_post(&jpg.mReqWaitDoneQueueIdleCond);
        MY_LOGD("post mReqWaitDoneQueueIdleCond ");
      }
    }

    // Notify encode done
    sem_post(&jpg.mReqWaitDoneQueueStillFreeCond);

    reqList.clear();
    jpeg_threads.clear();
    pJpegWaitDoneFrame = NULL;
  }
}

MERROR
JpegNodeImp::init(InitParams const& rParams) {
  JpgLog();
  mOpenId = rParams.openId;
  mNodeId = rParams.nodeId;
  mNodeName = rParams.nodeName;
  MY_LOGD("OpenId %d, nodeId %#" PRIxPTR ", name %s", getOpenId(), getNodeId(),
          getNodeName());
  mWorkerThread = std::async(std::launch::async, [&]() -> void {
    ::prctl(
        PR_SET_NAME,
        (MUINT64)((std::string("JpegNode-") + std::to_string(rParams.openId))
                      .c_str()),
        0, 0, 0);
    return extractRequestLoop(std::ref(*this));
  });

  // request encode thread
  mReqEncodeThread = std::async(std::launch::async, [&]() -> void {
    ::prctl(
        PR_SET_NAME,
        (MUINT64)((std::string("JpegNode-") + std::to_string(rParams.openId))
                      .c_str()),
        0, 0, 0);
    return waitJpegEncodeReqDone(std::ref(*this));
  });

  if (rParams.cameraInfoMap.empty()) {
    MY_LOGE("null cameraInfoMap");
    return -EINVAL;
  } else {
    auto cameraInfo = rParams.cameraInfoMap.at(getOpenId());
    // get static info: sensor info active array region
    {
      info.mActiveArray =
          MRect(MPoint(cameraInfo.activeArray[0], cameraInfo.activeArray[1]),
                MSize(cameraInfo.activeArray[2], cameraInfo.activeArray[3]));
    }
    // get static info: sensor info facing
    { info.muFacing = cameraInfo.sensorFacing; }
    MY_LOGD("active array(%d, %d, %dx%d), facing %d", info.mActiveArray.p.x,
            info.mActiveArray.p.y, info.mActiveArray.s.w, info.mActiveArray.s.h,
            info.muFacing);
  }

  {
    IMetadataProvider* pMetadataProvider =
      NSCam::NSMetadataProviderManager::valueFor(getOpenId());
    MUINT8 maxAppsSegment;

    if (!pMetadataProvider) {
      maxAppsSegment = 5;
      MY_LOGW("Get MetadataProvider failed.");
    } else {
      IMetadata static_meta = pMetadataProvider->getMtkStaticCharacteristics();
      if (!tryGetMetadata<MUINT8>(&static_meta,
        MTK_HEIC_INFO_MAX_JPEG_APP_SEGMENTS_COUNT, maxAppsSegment)) {
        MY_LOGW("Get static_meta failed.");
        maxAppsSegment = 5;
      }
    }

    info.mAppSegmentMaxSize = (maxAppsSegment < 1 ? 1 :
        maxAppsSegment > 16 ? 16 :
        maxAppsSegment) * (2 + 0xFFFF);
    MY_LOGD("AppsSegment:%zu AppSegmentMaxSize:%zu",
        static_cast<size_t>(maxAppsSegment), info.mAppSegmentMaxSize);
  }

  return 0;
}

MERROR
JpegNodeImp::config(ConfigParams const& rParams) {
  JpgLog();
  CHECK_ERROR(verifyConfigParams(rParams));
  flush();
  {
    std::lock_guard<std::mutex> _l(mConfigLock);
    // meta
    mpInAppMeta = rParams.pInAppMeta;
    mpInHalMeta_capture = rParams.pInHalMeta_capture;
    mpInHalMeta_streaming = rParams.pInHalMeta_streaming;
    mpOutMetaStreamInfo_Result = rParams.pOutAppMeta;

    if (mpInHalMeta_capture != NULL) {
      mHalMetaMap.emplace(std::make_pair(mpInHalMeta_capture->getStreamId(),
                                         mpInHalMeta_capture));
      MY_LOGD("debug capture InHalMeta streamId : %#" PRIx64 "",
              mpInHalMeta_capture->getStreamId());
    }
    if (mpInHalMeta_streaming != NULL) {
      mHalMetaMap.emplace(std::make_pair(mpInHalMeta_streaming->getStreamId(),
                                         mpInHalMeta_streaming));
      MY_LOGD("debug streaming InHalMeta streamId : %#" PRIx64 "",
              mpInHalMeta_streaming->getStreamId());
    }
    if (mpOutMetaStreamInfo_Result != NULL) {
      MY_LOGD("debug InOutMeta streamId : %#" PRIx64 "",
              mpOutMetaStreamInfo_Result->getStreamId());
    }

    mpInYuv_main = rParams.pInYuv_Main;
    mpInYuv_thumbnail = rParams.pInYuv_Thumbnail;
    mpInAppYuv_main = rParams.pInAppYuv_Main;
    mpOutJpeg = rParams.pOutJpeg;
    mpOutJpegAppSegments = rParams.pOutJpegAppSegment;
    mpOutInternalJpeg = rParams.pOutInternalJpeg;

    // JpegNode flow determined by the image format
    {
      // JpegR flow: Android U
      if (mpInYuv_main != nullptr &&
          mpInYuv_thumbnail != nullptr &&
          mpInYuv_main->getImgFormat() == eImgFmt_YUV_P010 &&
          mpInYuv_thumbnail->getImgFormat() == eImgFmt_YUV_P010) {
        MY_LOGD("Config JpegR and setup JpegRCodec.");
        mIsJpegR = MTRUE;

        mInitJpegRCodecStatus = std::async(std::launch::async, [&]() {
          mJpegRCodec = mediatek::ultrahdr::MTKULTRAHDR::createInstance();
          mJpegRCodec->setupJPEGR();

          mediatek::ultrahdr::jpegr_config_struct jpegr_config;
          jpegr_config.image_width = mpInYuv_main->getImgSize().w;
          jpegr_config.image_height = mpInYuv_main->getImgSize().h;
          mJpegRCodec->configJPEGR(&jpegr_config);
          MY_LOGD("Config JpegRCodec done.");
        });
      }

      // Heic flow control flag: Android Q
      if (mpOutJpegAppSegments != NULL) {
        MY_LOGD("Config Heic.");
        mbAppnOnly = MTRUE;
        mHeicYuvSize = rParams.heicYuvSize;
      }

      // ISP HIDL HEIF flow
      if (mpOutJpeg != nullptr
          && mpOutJpeg->getImgFormat() == eImgFmt_HEIF) {
        if (mpInYuv_main != nullptr) {
          mHeicYuvSize = MSize(
              mpInYuv_main->getImgSize().w,
              mpInYuv_main->getImgSize().h);
        } else {
          MY_LOGE("no mpInYuv_main");
        }
        MY_LOGD("Config ISP HIDL HEIF.");
        mbAppnOnly = MTRUE;
        mIsIspHidlHeif = MTRUE;
      }
    }

    if (mpInYuv_main != NULL && mpInYuv_thumbnail != NULL) {
      mvInYuv_main.resize(1, NULL);
      mvInYuv_thumbnail.resize(1, NULL);
    } else {
      mvInYuv_thumbnail.resize(1, NULL);
    }

    if (mPropPreReleaseMode == 0) {  // depends VendorTag
      mIsPreReleaseEnable = rParams.bIsPreReleaseEnable;
    } else if (mPropPreReleaseMode == 1) {  // force enable
      mIsPreReleaseEnable = MTRUE;
    } else if (mPropPreReleaseMode == 2) {  // force disable
      mIsPreReleaseEnable = MFALSE;
    }
    MY_LOGD(
        "mPropPreReleaseMode %d, bIsPreReleaseEnable %d, "
        "mIsPreReleaseEnable:%d !",
        mPropPreReleaseMode, rParams.bIsPreReleaseEnable, mIsPreReleaseEnable);
    if (mpInYuv_main != NULL) {
      MY_LOGD("mpInYuv_main:%dx%d", mpInYuv_main->getImgSize().w,
              mpInYuv_main->getImgSize().h);
    }
    if (mpInYuv_thumbnail != NULL) {
      MY_LOGD("mpInYuv_thumbnail:%dx%d", mpInYuv_thumbnail->getImgSize().w,
              mpInYuv_thumbnail->getImgSize().h);
    }
    if (mpInAppYuv_main != NULL) {
      MY_LOGD("mpInAppYuv_main:%dx%d", mpInAppYuv_main->getImgSize().w,
              mpInAppYuv_main->getImgSize().h);
    }

    if (mpOutJpeg != NULL) {
      MY_LOGD("mpOutJpeg:%dx%d", mpOutJpeg->getImgSize().w,
              mpOutJpeg->getImgSize().h);
    }

    if (mpOutJpegAppSegments != NULL) {
      MY_LOGD("mpOutJpegAppSegments:%dx%d",
              mpOutJpegAppSegments->getImgSize().w,
              mpOutJpegAppSegments->getImgSize().h);
    }

    if (mpOutInternalJpeg != NULL) {
      MY_LOGD("mpOutInternalJpeg:%dx%d", mpOutInternalJpeg->getImgSize().w,
              mpOutInternalJpeg->getImgSize().h);
    }

    if ((mJpegAsyncWaitEncodeReqLevel > 0) && (mbAppnOnly == MFALSE)) {
      mIsAsyncWaitEncodeReqEnable = MTRUE;
      sem_init(&mReqWaitDoneQueueStillFreeCond, 0,
               mJpegAsyncWaitEncodeReqLevel);
    }
    MY_LOGD(
        "defaultAsync %d, mbAppnOnly %d, propSwMode %d, propAsync %d, Level "
        "%d, AsyncEnable:%d, mIsIspHidlHeif:%d, mIsJpegR:%d!",
        kIsAsyncWaitEncodeRequest, mbAppnOnly, mPropJpegSwMode,
        mPropJpegAsyncMode, mJpegAsyncWaitEncodeReqLevel,
        mIsAsyncWaitEncodeReqEnable, mIsIspHidlHeif, mIsJpegR);
  }

  return 0;
}

MERROR
JpegNodeImp::uninit() {
  JpgLog();
  if (0 != flush())
    MY_LOGE("flush failed");
  {
    std::lock_guard<std::mutex> _l(mRequestQueueLock);
    mbRequestExit = true;
    MY_LOGD("release request queue +");
    sem_post(&mRequestQueueCond);
    sem_post(&mReqNewTriggerEncodeCond);
    MY_LOGD("release request queue -");
  }

  if (mWorkerThread.valid()) {
    MY_LOGD("join workerThread +");
    mWorkerThread.wait();
    MY_LOGD("join workerThread -");
  }

  if (mReqEncodeThread.valid()) {
    MY_LOGD("join mReqEncodeThread +");
    mReqEncodeThread.wait();
    MY_LOGD("join mReqEncodeThread -");
  }

  if (mIsIspHidlHeif) {
    deinitWorkingBufferThread();
  } else if (mIsJpegR) {
    if (mInitJpegRCodecStatus.valid()) {
      mInitJpegRCodecStatus.wait();
    }
    deinitWorkingBufferThread();
    MY_LOGD("Reset and destroy JpegRCodec.");
    mJpegRCodec->resetJPEGR();
    mJpegRCodec->destroyInstance();
  }

  return 0;
}
MERROR
JpegNodeImp::flush(std::shared_ptr<IPipelineFrame> const& pFrame) {
  if (mIsPreReleaseEnable) {
    if (!pFrame.get()) {
      MY_LOGE("Null frame");
      return -EINVAL;
    }

    MY_LOGI("FrameNo : %d, RequestNo : %d", pFrame->getFrameNo(),
            pFrame->getRequestNo());

    // queue ppFrame if not error
    IStreamBufferSet& rStreamBufferSet = pFrame->getStreamBufferSet();
    std::shared_ptr<IImageStreamBuffer> rpStreamBuffer =
        rStreamBufferSet.getImageBuffer(mpInYuv_main->getStreamId(),
                                        getNodeId());
    if (rpStreamBuffer == 0) {
      MY_LOGE("[frame:%d node:%#" PRIxPTR "], streamID(%#" PRIx64 ")",
              pFrame->getFrameNo(), getNodeId(), mpInYuv_main->getStreamId());
      return -ENOENT;
    }
    //  Check buffer status.
    if (rpStreamBuffer->hasStatus(STREAM_BUFFER_STATUS::ERROR)) {
      //  The producer ahead of this user may fail to render this buffer's
      //  content.
      MY_LOGE("[frame:%u node:%#" PRIxPTR "][stream buffer:%s] bad status:%d",
              pFrame->getFrameNo(), getNodeId(), rpStreamBuffer->getName(),
              rpStreamBuffer->getStatus());
      return BaseNode::flush(pFrame);
    }
    {
      std::lock_guard<std::mutex> _l(mRequestQueueLock);
      if (mbRequestDequeSuspend == MFALSE) {
        MY_LOGD("flush frame set mbRequestDequeSuspend!");
        mbRequestDequeSuspend = MTRUE;
      }
    }
    return this->queue(pFrame);
  }
  return BaseNode::flush(pFrame);
}

MERROR
JpegNodeImp::flush() {
  JpgLog();
#define MARK_USER_STATUS(sBufSet, streamBuffer, nId, status)          \
  do {                                                                \
    sBufSet.markUserStatus(streamBuffer->getStreamId(), nId, status); \
  } while (0)

  if (!mIsPreReleaseEnable) {
    // 1. clear requests
    {
      std::lock_guard<std::mutex> _l(mRequestQueueLock);
      //
      Que_T::iterator it = mRequestQueue.begin();
      while (it != mRequestQueue.end()) {
        BaseNode::flush(*it);
        it = mRequestQueue.erase(it);
      }
    }
    // 2. wait enque thread
    waitForRequestDrained();

    MY_LOGD("wait mReqWaitDoneQueueIdleCond + ");
    sem_wait(&mReqWaitDoneQueueIdleCond);
    sem_post(&mReqWaitDoneQueueIdleCond);
    MY_LOGD("wait mReqWaitDoneQueueIdleCond - ");

  } else {
    //
    // pre-release step
    // 1. suspend deque request thread
    MBOOL bIsReq = MFALSE;
    {
      std::lock_guard<std::mutex> _l(mRequestQueueLock);
      bIsReq = !mRequestQueue.empty();
      if (bIsReq == MTRUE) {
        if (mbRequestDequeSuspend == MFALSE) {
          MY_LOGI("flush set mbRequestDequeSuspend!");
          mbRequestDequeSuspend = MTRUE;
        }
      } else {
        if (mbRequestDequeSuspend == MTRUE) {
          MY_LOGI("flush disable mbRequestDequeSuspend!");
          mbRequestDequeSuspend = MFALSE;
        }
      }
    }
    //
    // 2. wait enque thread finish
    waitForRequestDrained();

    {
      // always wait until wait done queue idle cond,
      // after bgs flush frame, there supose no multi-thread encode

      MY_LOGD("wait mReqWaitDoneQueueIdleCond + ");
      sem_wait(&mReqWaitDoneQueueIdleCond);
      sem_post(&mReqWaitDoneQueueIdleCond);
      MY_LOGD("wait mReqWaitDoneQueueIdleCond - ");
    }

    if (bIsReq == MFALSE) {
      MY_LOGI("flush zero req return!");
      return 0;
    }
    //
    // 3. process enque buffer
    // a) get stream buffer
    // b) mark in/out buffer status as used and pre-release
    // c) apply & dispatch pre-release frame
    {
      std::lock_guard<std::mutex> _l(mRequestQueueLock);

      MUINT32 index = 0;
      Que_T::iterator it = mRequestQueue.begin();
      for (; it != mRequestQueue.end();) {
        if (index < mInQueuePreReleaseRequestNum) {
          index++;
          it++;
          continue;  // skip already dispatch preRelease frame
        }

        {
          // queue ppFrame if not error
          IStreamBufferSet& rStreamBufferSet = (*it)->getStreamBufferSet();
          MBOOL bIsBadRequest = MFALSE;

          std::shared_ptr<IImageStreamBuffer> rpStreamBuffer =
              rStreamBufferSet.getImageBuffer(mpInYuv_main->getStreamId(),
                                              getNodeId());
          if (rpStreamBuffer == 0) {
            MY_LOGE("[frame:%d node:%#" PRIxPTR "], streamID(%#" PRIx64 ")",
                    (*it)->getFrameNo(), getNodeId(),
                    mpInYuv_main->getStreamId());
            bIsBadRequest = MTRUE;
          } else if (rpStreamBuffer->hasStatus(STREAM_BUFFER_STATUS::ERROR)) {
            //  Check buffer status.
            //  The producer ahead of this user may fail to render this buffer's
            //  content.
            MY_LOGE("[frame:%u node:%#" PRIxPTR
                    "][stream buffer:%s] bad status:%d",
                    (*it)->getFrameNo(), getNodeId(), rpStreamBuffer->getName(),
                    rpStreamBuffer->getStatus());
            bIsBadRequest = MTRUE;
          }

          if (bIsBadRequest == MTRUE) {
            BaseNode::flush(*it);
            it = mRequestQueue.erase(it);
            continue;
          }
        }

        auto& pFrame(*it);
        mInQueuePreReleaseRequestNum++;
        MY_LOGI(
            "mark PreRelease FrameNo : %d, RequestNo : %d, PreReleaseNum : %d",
            pFrame->getFrameNo(), pFrame->getRequestNo(),
            mInQueuePreReleaseRequestNum);

        auto pEncodeFrameNode = std::make_shared<jpeg_frame>(pFrame);

        // enque encode_frame
        mJpegFrameQueue.push_back(pEncodeFrameNode);
        pEncodeFrameNode->m_NodeId = getNodeId();

        // call PreReleaseRequest
        IPreReleaseRequestMgr::getInstance()->registerStreamBuffer(pFrame);

        // 1. get stream buffer

        // 2. mark in/out buffer status as pre-release
        IStreamBufferSet& streamBufferSet = pFrame->getStreamBufferSet();
        auto status = IUsersManager::UserStatus::PRE_RELEASE;
        /*IUsersManager::UserStatus::USED | */

        std::shared_ptr<IImageStreamInfo> yuv_main2 = NULL;
        std::shared_ptr<IImageStreamInfo> yuv_y16 = NULL;
        {
          auto pStreamInfoSet = pFrame->getStreamInfoSets();
          if (pStreamInfoSet == nullptr) {
            MY_LOGA("getStreamInfoSets failed");
          }
          auto toImageStreamInfo = [&pStreamInfoSet](auto streamId) {
            auto it = pStreamInfoSet->image.find(streamId);
            return (it != pStreamInfoSet->image.end()) ? it->second : nullptr;
          };
          IPipelineFrame::IOMaps IOMapSet;
          if (0 != pFrame->queryNodeIOMaps(getNodeId(), &IOMapSet) ||
              IOMapSet.image.size() != 1 || IOMapSet.meta.size() != 1) {
            MY_LOGE("queryInfoIOMap failed, IOMap img/meta: %zu/%zu",
                    IOMapSet.image.size(), IOMapSet.meta.size());
          }

          {
            auto const& metaIOMap = IOMapSet.meta[0];
            for (auto streamId : metaIOMap.in) {
              auto search = mHalMetaMap.find(static_cast<int>(streamId));
              if (search != mHalMetaMap.end()) {
                MY_LOGD("StreamId : %#" PRIx64 "", streamId);
                pEncodeFrameNode->m_pInHalMeta = search->second;
                break;
              }
            }
            if (pEncodeFrameNode->m_pInHalMeta == nullptr) {
              MY_LOGE("PipelineContext doesn't setup input hal meta");
            }
          }

          // query if use thumbnail
          auto const& imageIOMap = IOMapSet.image[0];
          for (auto streamId : imageIOMap.in) {
            if (isStream(mpInYuv_thumbnail, streamId)) {
              pEncodeFrameNode->m_bHasThumbnail = MTRUE;
              MY_LOGD("need Thumbnail!");
              break;
            }
          }
        }

        // src main YUV
        {
          std::shared_ptr<IImageStreamBuffer> rpStreamBuffer;
          MERROR const err = ensureImageBufferAvailable_(
              pFrame->getFrameNo(), mpInYuv_main->getStreamId(),
              streamBufferSet,
              pEncodeFrameNode->m_pInYuv_ImgStreamBuffer /*rpStreamBuffer*/);

          if (err != 0) {
            MY_LOGE(
                "ensureImageBufferAvailable_ (InYUV) fail, FrameNo:%d, "
                "StreamId %#" PRIx64 "!!",
                pFrame->getFrameNo(), mpInYuv_main->getStreamId());
            // return err;
          }

          MARK_USER_STATUS(streamBufferSet, mpInYuv_main, getNodeId(), status);
        }

        // src thumbnail YUV
        if (pEncodeFrameNode->m_bHasThumbnail == MTRUE) {
          MERROR const err = ensureImageBufferAvailable_(
              pFrame->getFrameNo(), mpInYuv_thumbnail->getStreamId(),
              streamBufferSet,
              pEncodeFrameNode
                  ->m_pInThumbYuv_ImgStreamBuffer /*rpStreamBuffer*/);

          if (err != 0) {
            MY_LOGE(
                "ensureImageBufferAvailable_ (InThumbYUV) fail, FrameNo:%d, "
                "StreamId %#" PRIx64 "!!",
                pFrame->getFrameNo(), mpInYuv_thumbnail->getStreamId());
            // return err;
          }

          MARK_USER_STATUS(streamBufferSet, mpInYuv_thumbnail, getNodeId(),
                           status);
        }

        // dst bistream buffer
        {
          MERROR const err = ensureImageBufferAvailable_(
              pFrame->getFrameNo(), mpOutJpeg->getStreamId(), streamBufferSet,
              pEncodeFrameNode->m_pOutJpeg_ImgStreamBuffer /*rpStreamBuffer*/);
          if (err != 0) {
            MY_LOGE(
                "ensureImageBufferAvailable_ (Out) fail, FrameNo:%d, StreamId "
                "%#" PRIx64 "!!",
                pFrame->getFrameNo(), mpOutJpeg->getStreamId());
            // return err;
          }
          MARK_USER_STATUS(streamBufferSet, mpOutJpeg, getNodeId(), status);
        }

        // In App metadata
        {
          MERROR const err = ensureMetaBufferAvailable_(
              pFrame->getFrameNo(), mpInAppMeta->getStreamId(), streamBufferSet,
              pEncodeFrameNode->m_pInMetaStream_Request /*rpStreamBuffer*/);

          if (err != 0) {
            MY_LOGE(
                "ensureMetaBufferAvailable_ (InApp) fail, FrameNo:%d, StreamId "
                "%#" PRIx64 "!!",
                pFrame->getFrameNo(), mpInAppMeta->getStreamId());
            // return err;
          }

          MARK_USER_STATUS(streamBufferSet, mpInAppMeta, getNodeId(), status);
        }

        // In Hal Metadata
        {
          MERROR const err = ensureMetaBufferAvailable_(
              pFrame->getFrameNo(),
              pEncodeFrameNode->m_pInHalMeta->getStreamId(), streamBufferSet,
              pEncodeFrameNode->m_pInMetaStream_Hal /*rpStreamBuffer*/);

          if (err != 0) {
            MY_LOGE(
                "ensureMetaBufferAvailable_ (InHal) fail, FrameNo:%d, StreamId "
                "%#" PRIx64 "!!",
                pFrame->getFrameNo(),
                pEncodeFrameNode->m_pInHalMeta->getStreamId());
            // return err;
          }

          MARK_USER_STATUS(streamBufferSet, pEncodeFrameNode->m_pInHalMeta,
                           getNodeId(), status);
        }

        // Out Metadata
        {
          MERROR const err = ensureMetaBufferAvailable_(
              pFrame->getFrameNo(), mpOutMetaStreamInfo_Result->getStreamId(),
              streamBufferSet,
              pEncodeFrameNode->m_pOutMetaStream_Result /*rpStreamBuffer*/);

          if (err != 0) {
            MY_LOGE(
                "ensureMetaBufferAvailable_ (out) fail, FrameNo:%d, StreamId "
                "%#" PRIx64 "!!",
                pFrame->getFrameNo(),
                mpOutMetaStreamInfo_Result->getStreamId());
            // return err;
          }

          {
            if (pEncodeFrameNode->m_pOutMetaStream_Result == NULL) {
              MY_LOGE("[frame:%u node:%#" PRIxPTR "], streamID(%#" PRIx64 ")",
                      pFrame->getFrameNo(), getNodeId(),
                      mpOutMetaStreamInfo_Result->getStreamId());
            } else {
              pEncodeFrameNode->m_pOutMetaStream_Result->markStatus(
                  STREAM_BUFFER_STATUS::ERROR);
            }
          }

          MARK_USER_STATUS(streamBufferSet, mpOutMetaStreamInfo_Result,
                           getNodeId(), status);
        }

        // 3. apply pre-release
        streamBufferSet.applyPreRelease(getNodeId());
        MY_LOGD(
            "applyPreRelease FrameNo : %d, RequestNo : %d, PreReleaseNum : %d",
            pFrame->getFrameNo(), pFrame->getRequestNo(),
            mInQueuePreReleaseRequestNum);
        // 4. onDispatchFrame
        onDispatchFrame(pFrame);
        index++;
        it++;
      }
    }
    //
    // 4. resume deque request thread
    {
      std::lock_guard<std::mutex> _l(mRequestQueueLock);
      // mbRequestDequeSuspend = MFALSE;
      MY_LOGI("flush post mbRequestDequeSuspendCond!");
      sem_post(&mbRequestDequeSuspendCond);
    }
  }

  return 0;
}

MERROR
JpegNodeImp::queue(std::shared_ptr<IPipelineFrame> pFrame) {
  JpgLog();

  if (!pFrame.get()) {
    MY_LOGE("Null frame");
    return -EINVAL;
  }
  if (mIsIspHidlHeif) {
    std::call_once(mWorkingBufferThreadFlag, [this]() {
      {
        std::lock_guard<std::mutex> lock(mWorkingBufferLock);
        mvWorkingBuffer.reserve(mWorkingBufferNum);
      }
      mWorkingBufferThread = std::thread([this]() {
        mcam::IImageBufferAllocator::ImgParam appSegmentImgParam(
            eImgFmt_BLOB, MSize(info.mAppSegmentMaxSize, 1), USAGE);
        auto heifBufSize = NSSImager::ISImager::getHeifDstBufferSize(
              mpInYuv_main->getImgSize(),
              static_cast<EImageFormat>(
                mpInYuv_main->getImgFormat()));
        mcam::IImageBufferAllocator::ImgParam heifImgParam(
            eImgFmt_HEIF, MSize(heifBufSize, 1), USAGE);
        heifImgParam.bufSizeInByte[0] = heifBufSize;
        WorkingBuffer workingBuffer;
        {
          for (int i = 0; i < mWorkingBufferNum; ++i) {
            initWorkingBuffer(
                heifImgParam,
                "HeifWorkingBuffer",
                workingBuffer.mpHeifWorkingBuffer);
            initWorkingBuffer(
                appSegmentImgParam,
                "AppSegmentWorkingBuffer",
                workingBuffer.mpAppSegmentWorkingBuffer);
            {
              std::lock_guard<std::mutex> lock(
                  mWorkingBufferLock);
              mvWorkingBuffer.push_back(std::move(workingBuffer));
            }
            mWorkingBufferCV.notify_one();
          }
        }
      });
    });
  } else if (mIsJpegR) {
    std::call_once(mWorkingBufferThreadFlag, [this]() {
      {
        std::lock_guard<std::mutex> lock(mWorkingBufferLock);
        mvWorkingBuffer.reserve(mWorkingBufferNum);
      }
      mWorkingBufferThread = std::thread([this]() {
        MSize mainYuvSize =
          MSize(mpInYuv_main->getImgSize().w, mpInYuv_main->getImgSize().h);
        auto alignWidth = ALIGN(mainYuvSize.w, 64);
        auto alignHeight = ALIGN(mainYuvSize.h, 64);
        MY_LOGD("Main Yuv 64-align size(%dx%d = %d).",
          alignWidth, alignHeight, alignWidth*alignHeight);

        int mainYuvStride = alignWidth * alignHeight * 1.5;
        mcam::IImageBufferAllocator::ImgParam MainYuvImgParam(
          eImgFmt_BLOB, MSize(mainYuvStride, 1), USAGE);
        MainYuvImgParam.strideInByte[0] = mainYuvStride;

        int jpegStride =
          mpInYuv_main->getImgSize().w * mpInYuv_main->getImgSize().h * 1.5;
        mcam::IImageBufferAllocator::ImgParam MainJpegImgParam(
          eImgFmt_BLOB, MSize(jpegStride, 1), USAGE);
        MainJpegImgParam.strideInByte[0] = jpegStride;

        WorkingBuffer workingBuffer;
        {
          MY_LOGD("Create ImageBufferHeap thread start!");
          for (int i = 0; i < mWorkingBufferNum; ++i) {
            mpMainYuvWorkingBufferHeap = mcam::IImageBufferHeapFactory::create(
              LOG_TAG, "MainYuvWorkingBufferHeap", MainYuvImgParam);
            mpMainJpegWorkingBufferHeap = mcam::IImageBufferHeapFactory::create(
              LOG_TAG, "MainJpegWorkingBufferHeap", MainJpegImgParam);
            {
              std::lock_guard<std::mutex> lock(
                  mWorkingBufferLock);
              mvWorkingBuffer.push_back(std::move(workingBuffer));
            }
            mWorkingBufferCV.notify_one();
          }
        }
      });
    });
  }

  MY_LOGI("FrameNo : %d, RequestNo : %d", pFrame->getFrameNo(),
          pFrame->getRequestNo());

  std::lock_guard<std::mutex> _l(mRequestQueueLock);
  Que_T::iterator it = mRequestQueue.end();
  for (; it != mRequestQueue.begin();) {
    --it;
    if (0 <= (MINT32)(pFrame->getFrameNo() - (*it)->getFrameNo())) {
      ++it;  // insert(): insert before the current node
      break;
    }
  }
  mRequestQueue.insert(it, pFrame);
  sem_post(&mRequestQueueCond);
  //
  return 0;
}

MERROR
JpegNodeImp::verifyConfigParams(ConfigParams const& rParams) const {
  if (!rParams.pInAppMeta.get()) {
    MY_LOGE("no in app meta");
    return -EINVAL;
  }
  // check if halImage enable
  if (!rParams.pOutAppMeta.get() &&
      !NSCam::Utils::Properties::property_get_int32(
          "vendor.debug.camera.haljpeg", 0)) {
    MY_LOGE("no out app meta");
  }
  if (rParams.pOutJpeg.get() && NULL == rParams.pInYuv_Main.get()) {
    MY_LOGE("no in hal main yuv image");
    return -EINVAL;
  }
  if (!(rParams.pOutJpeg.get() || rParams.pOutInternalJpeg.get()) &&
      !rParams.pOutJpegAppSegment.get()) {
    MY_LOGE("no out hal jpeg image");
    return -EINVAL;
  }
  if (rParams.pOutJpeg.get() && rParams.pOutJpegAppSegment.get()) {
    MY_LOGE("cannot config Jpeg & JpegAppSegments in the same time");
    return -EINVAL;
  }
  //
  MY_LOGD_IF(rParams.pInAppMeta.get() && rParams.pOutAppMeta.get(),
             "stream: [meta] in app %#" PRIx64 ", out app %#" PRIx64,
             rParams.pInAppMeta->getStreamId(),
             rParams.pOutAppMeta->getStreamId());
  MY_LOGD_IF(rParams.pInHalMeta_capture.get(),
             "stream: [meta] in hal capture %#" PRIx64,
             rParams.pInHalMeta_capture->getStreamId());
  MY_LOGD_IF(rParams.pInHalMeta_streaming.get(),
             "stream: [meta] in hal streaming %#" PRIx64,
             rParams.pInHalMeta_streaming->getStreamId());
  MY_LOGD_IF(rParams.pInYuv_Main.get(), "stream: [img] in main %#" PRIx64,
             rParams.pInYuv_Main->getStreamId());
  MY_LOGD_IF(rParams.pInYuv_Thumbnail.get(),
             "stream: [img] in thumbnail %#" PRIx64,
             rParams.pInYuv_Thumbnail->getStreamId());
  MY_LOGD_IF(rParams.pInAppYuv_Main.get(), "stream: [img] in App Yuv %#" PRIx64,
             rParams.pInAppYuv_Main->getStreamId());
  MY_LOGD_IF(rParams.pOutJpeg.get(), "stream: [img] out Jpeg %#" PRIx64,
             rParams.pOutJpeg->getStreamId());
  MY_LOGD_IF(rParams.pOutJpegAppSegment.get(),
             "stream: [img] out JpegAppSegments %#" PRIx64
             "thumbnail size(%dx%d)",
             rParams.pOutJpegAppSegment->getStreamId(), rParams.heicYuvSize.w,
             rParams.heicYuvSize.h);
  MY_LOGD_IF(rParams.pOutInternalJpeg.get(),
             "stream: [img] out InternalJpeg %#" PRIx64,
             rParams.pOutInternalJpeg->getStreamId());
  //
  return 0;
}

MVOID
JpegNodeImp::waitForRequestDrained() {
  JpgLog();
  //
  std::lock_guard<std::mutex> _l(mRequestQueueLock);

  if (!mbRequestDrained) {
    MY_LOGD("wait for request drained + ");
    sem_wait(&mbRequestDrainedCond);
    MY_LOGD("wait for request drained - ");
    sem_post(&mbRequestDrainedCond);
  }
  //
}

MVOID
JpegNodeImp::finalizeEncodeFrame(std::shared_ptr<IPipelineFrame>& rpFrame) {
  IStreamBufferSet& streamBufferSet = rpFrame->getStreamBufferSet();

  if (mIsPreReleaseRequest == MFALSE) {
    streamBufferSet.applyRelease(getNodeId());
    onDispatchFrame(rpFrame);
  }
}

MVOID
JpegNodeImp::processJpeg(std::shared_ptr<IPipelineFrame>& pFrame,
                         JpegNodeImp& jpg) {
  std::shared_ptr<jpeg_frame> pTriggerFrame;

  if (jpg.mIsAsyncWaitEncodeReqEnable == MTRUE &&
      jpg.mIsPreReleaseRequest == MFALSE) {
    MY_LOGI("mReqWaitDoneQueueStillFreeCond wait + ");
    sem_wait(&jpg.mReqWaitDoneQueueStillFreeCond);
    MY_LOGI("mReqWaitDoneQueueStillFreeCond wait - ");
  }

  // jpeg_frame config
  if (jpg.mIsPreReleaseRequest) {
    jpg.mOutputJpegStreamBuf = jpg.mpJpegFrame->m_pOutJpeg_ImgStreamBuffer;
  }

  pTriggerFrame = std::make_shared<jpeg_frame>(pFrame);

  pTriggerFrame->m_NodeId = jpg.getNodeId();

  // prepare encode data
  auto& reqList(pTriggerFrame->m_vReqList);
  reqList.clear();

  jpg.mapRequest(pFrame, reqList, jpg.info);

  // do encode
  auto& jpeg_threads(pTriggerFrame->m_vReqEncodeThreads);
  jpeg_threads.clear();

  for (size_t i = 0; i < reqList.size(); i++) {
    jpeg_threads.push_back(
        std::thread(onProcessRequest, std::ref(jpg), std::ref(reqList[i])));
  }

  // return if async wait encode request
  if (jpg.mIsAsyncWaitEncodeReqEnable == MTRUE &&
      jpg.mIsPreReleaseRequest == MFALSE) {
    {
      // enque jpeg_frame
      std::lock_guard<std::mutex> _l(jpg.mWaitDoneQueueLock);

      int size = jpg.mJpegWaitDoneQueue.size();

      if (jpg.mJpegWaitDoneQueue.empty()) {
        MY_LOGD("wait mReqWaitDoneQueueIdleCond + ");
        sem_wait(&jpg.mReqWaitDoneQueueIdleCond);
        MY_LOGD("wait mReqWaitDoneQueueIdleCond - ");
      }
      jpg.mJpegWaitDoneQueue.push_back(pTriggerFrame);
      MY_LOGD("push request to mJpegWaitDoneQueue size %d -> %lu! ", size,
              jpg.mJpegWaitDoneQueue.size());
    }
    sem_post(&jpg.mReqNewTriggerEncodeCond);
    return;
  }

  MBOOL bIsEncodeError = MFALSE;
  for (size_t i = 0; i < jpeg_threads.size(); i++) {
    if (jpeg_threads[i].joinable())
      jpeg_threads[i].join();

    // check errors and do error handling
    if (reqList[i].mbIsEncodeJpegError == MTRUE) {
      MY_LOGE("encode error happens in req %zu!!", i);
      bIsEncodeError = MTRUE;
    }
  }

  if (bIsEncodeError == MFALSE) {
    jpg.finalizeEncodeFrame(pFrame);
  } else {
    jpg.errorHandle(pFrame);
  }
  jpg.mpJpegFrame = NULL;
}

MVOID
JpegNodeImp::processJpegAppSegments(std::shared_ptr<IPipelineFrame>& pFrame,
                                    JpegNodeImp& jpg) {
  // prepare encode data
  std::vector<Request> reqList;
  jpg.mapRequest(pFrame, reqList, jpg.info);
  // do encode
  std::vector<std::thread> jpeg_threads;
  for (size_t i = 0; i < reqList.size(); i++) {
    jpeg_threads.push_back(
        std::thread(onProcessRequest, std::ref(jpg), std::ref(reqList[i])));
  }
  MBOOL bIsEncodeError = MFALSE;
  for (size_t i = 0; i < jpeg_threads.size(); i++) {
    if (jpeg_threads[i].joinable())
      jpeg_threads[i].join();

    // check errors and do error handling
    if (reqList[i].mbIsEncodeJpegError == MTRUE) {
      MY_LOGE("encode error happens in req %zu!!", i);
      bIsEncodeError = MTRUE;
    }
  }

  if (bIsEncodeError == MFALSE) {
    jpg.finalizeEncodeFrame(pFrame);
  } else {
    jpg.errorHandle(pFrame);
  }
  jpg.mpJpegFrame = NULL;
}

MERROR
JpegNodeImp::mapRequest(std::shared_ptr<IPipelineFrame>& rpFrame,
                        std::vector<Request>& reqList,
                        static_info& info) {
  std::vector<std::shared_ptr<IImageStreamBuffer>> vpInMainYUV_StreamBuffer;
  std::vector<std::shared_ptr<IImageStreamBuffer>> vpInThumbYUV_StreamBuffer;

  mpOutJpeg_r = NULL;

  for (size_t i = 0; i < mvInYuv_main.size(); i++)
    mvInYuv_main[i] = NULL;

  for (size_t i = 0; i < mvInYuv_thumbnail.size(); i++)
    mvInYuv_thumbnail[i] = NULL;

  if (mIsPreReleaseRequest == MTRUE) {
    vpInMainYUV_StreamBuffer.resize(2);
    vpInThumbYUV_StreamBuffer.resize(1);
  }

  auto pStreamInfoSet = rpFrame->getStreamInfoSets();
  if (pStreamInfoSet == nullptr) {
    MY_LOGA("getStreamInfoSets failed");
  }
  auto toImageStreamInfo = [&pStreamInfoSet](auto streamId) {
    auto it = pStreamInfoSet->image.find(streamId);
    return (it != pStreamInfoSet->image.end()) ? it->second : nullptr;
  };

  IPipelineFrame::IOMaps IOMapSet;
  if (0 != rpFrame->queryNodeIOMaps(getNodeId(), &IOMapSet) ||
      IOMapSet.image.size() != 1 || IOMapSet.meta.size() != 1) {
    MY_LOGA("queryNodeIOMaps failed, IOMap img/meta: %zu/%zu",
            IOMapSet.image.size(), IOMapSet.meta.size());
  }

  // meta
  {
    // hal meta stream
    auto const& metaIOMap = IOMapSet.meta[0];
    for (auto streamId : metaIOMap.in) {
      auto search = mHalMetaMap.find(static_cast<int>(streamId));
      if (search != mHalMetaMap.end()) {
        MY_LOGD_IF(info.mLogLevel, "StreamId : %#" PRIx64 "", streamId);
        mvInHalMeta.push_back(search->second);
      }
    }
    MY_LOGA_IF(mvInHalMeta.size() == 0,
               "PipelineContext doesn't setup input hal meta");
    for (auto streamId : metaIOMap.in) {
      if (isStream(mpInAppMeta, streamId)) {
        MY_LOGD_IF(info.mLogLevel, "StreamId : %#" PRIx64 "", streamId);
        mvInAppMeta.push_back(mpInAppMeta);
      }
    }
    MY_LOGA_IF(mvInAppMeta.size() == 0,
               "PipelineContext doesn't setup input app meta");
  }

  // image
  {
    auto const& imageIOMap = IOMapSet.image[0];
    for (auto streamId : imageIOMap.in) {
      if (isStream(mpInYuv_thumbnail, streamId)) {
        MY_LOGD_IF(info.mLogLevel, "accept Thumbnail(%#" PRIx64 ")!", streamId);
        std::shared_ptr<IImageStreamInfo> yuv_thumb =
            toImageStreamInfo(streamId);
        mvInYuv_thumbnail[0] = yuv_thumb;
        if (mIsPreReleaseRequest == MTRUE) {
          vpInThumbYUV_StreamBuffer[0] =
              mpJpegFrame->m_pInThumbYuv_ImgStreamBuffer;
        }
      }
      if ((isStream(mpInYuv_main, streamId) ||
                          isStream(mpInAppYuv_main, streamId))) {
        MY_LOGD_IF(info.mLogLevel, "accept YUV Main1(%#" PRIx64 ")!", streamId);
        std::shared_ptr<IImageStreamInfo> yuv_main =
            toImageStreamInfo(streamId);
        mvInYuv_main[0] = yuv_main;
        if (mIsPreReleaseRequest == MTRUE) {
          vpInMainYUV_StreamBuffer[0] = mpJpegFrame->m_pInYuv_ImgStreamBuffer;
        }
      }
    }
    for (auto streamId : imageIOMap.out) {
      if (isStream(mpOutJpeg, streamId) ||
          isStream(mpOutInternalJpeg, streamId)) {
        MY_LOGD_IF(info.mLogLevel, "accept Jpeg(%#" PRIx64 ")!", streamId);
        std::shared_ptr<IImageStreamInfo> jpeg = toImageStreamInfo(streamId);
        mpOutJpeg_r = jpeg;
      }
    }
  }

  // create Request
  if (!mbAppnOnly) {
    for (size_t i = 0; i < mvInYuv_main.size(); i++) {
      // only Main encode thread(i == 0) needs to parse meta
      MBOOL skipParseMeta = (i != 0);

      if (mvInYuv_main[i] == NULL) {
        continue;
      }

      Request r(mvInYuv_main[i], mvInYuv_thumbnail[i], mpOutJpeg_r,
                mvInAppMeta[0], mvInHalMeta[0], mpOutMetaStreamInfo_Result,
                rpFrame, getNodeId(), getNodeName(), info, skipParseMeta,
                mbAppnOnly, MSize(0, 0));

      if (!mIsJpegR) {
        r.setWorkingBuffer();
      } else {
        if (mvInYuv_thumbnail[i] == NULL) {
          MY_LOGE("Error iomap setting no thumbnail input.");
          return -EINVAL;
        }
        std::unique_lock<std::mutex> lock(mWorkingBufferLock);
        mWorkingBufferCV.wait(lock, [this]() {
          return !mvWorkingBuffer.empty();
        });
        auto& workingBuffer = mvWorkingBuffer.back();
        MSize mainYuvSize = mvInYuv_main[i]->getImgSize();
        MSize thumbnailSize = mvInYuv_thumbnail[i]->getImgSize();
        MY_LOGD("JpegR req main YUV size(%dx%d = %d), "
          "thumbnail size(%dx%d = %d).",
          mainYuvSize.w, mainYuvSize.h, mainYuvSize.w * mainYuvSize.h,
          thumbnailSize.w, thumbnailSize.h, thumbnailSize.w * thumbnailSize.h);

        std::call_once(mThumbnailWorkingBufferFlag, [&]() {
          size_t alignWidth = ALIGN(thumbnailSize.w, 16);
          size_t alignHeight = ALIGN(thumbnailSize.h, 16);
          mcam::IImageBufferAllocator::ImgParam ThumbnailYuvImgParam(
              eImgFmt_NV12, MSize(alignWidth, alignHeight), USAGE);
          initWorkingBuffer(
              ThumbnailYuvImgParam,
              "ThumbnailYuvWorkingBuffer",
              workingBuffer.mpThumbnailYuvWorkingBuffer);
          workingBuffer.mpThumbnailYuvWorkingBuffer->setExtParam(thumbnailSize);
        });

        r.setWorkingBuffer(nullptr, nullptr,
                           mpMainYuvWorkingBufferHeap,
                           mpMainJpegWorkingBufferHeap,
                           workingBuffer.mpThumbnailYuvWorkingBuffer);
        mvWorkingBuffer.pop_back();
      }

      // pre-release flow
      if (mIsPreReleaseRequest == MTRUE) {
        if (i < vpInMainYUV_StreamBuffer.size())
          r.mpInMainImageStreamBuffer = vpInMainYUV_StreamBuffer[i];
        if (i < vpInThumbYUV_StreamBuffer.size())
          r.mpInThumbImageStreamBuffer = vpInThumbYUV_StreamBuffer[i];
        r.mpOutJpegImageStreamBuffer = mpJpegFrame->m_pOutJpeg_ImgStreamBuffer;

        r.mpInHalMetaStreamBuffer = mpJpegFrame->m_pInMetaStream_Hal;
        r.mpInAppMetaStreamBuffer = mpJpegFrame->m_pInMetaStream_Request;
        r.mpOutAppMetaStreamBuffer = mpJpegFrame->m_pOutMetaStream_Result;
        r.mbIsEncodePreRelease = mIsPreReleaseRequest;
      }
      reqList.push_back(r);
    }
  } else if (mIsIspHidlHeif) {
    if (mvInYuv_main.size() > 0 && mvInYuv_thumbnail.size() > 0) {
      std::shared_ptr<IImageStreamInfo> mainInfo = NULL;
      if (mvInYuv_thumbnail[0] == NULL) {
        MY_LOGD("app not set thumbnail size, so streamInfo is NULL");
      }
      std::unique_lock<std::mutex> lock(mWorkingBufferLock);
      mWorkingBufferCV.wait(lock, [this]() {
        return !mvWorkingBuffer.empty();
      });
      auto& workingBuffer = mvWorkingBuffer.back();
      Request r(mvInYuv_main[0], mvInYuv_thumbnail[0], nullptr,
          mvInAppMeta[0], mvInHalMeta[0], mpOutMetaStreamInfo_Result,
          rpFrame, getNodeId(), getNodeName(), info, MFALSE,
          mbAppnOnly, mHeicYuvSize);
      r.setWorkingBuffer(workingBuffer.mpHeifWorkingBuffer,
        workingBuffer.mpAppSegmentWorkingBuffer);
      mvWorkingBuffer.pop_back();
      reqList.push_back(r);
    } else {
      MY_LOGE("Error iomap setting no yuv or no thumbnail input");
      return -EINVAL;
    }
  } else {
    if (mvInYuv_thumbnail.size() > 0) {
      std::shared_ptr<IImageStreamInfo> mainInfo = NULL;
      if (mvInYuv_thumbnail[0] == NULL) {
        MY_LOGD("app not set thumbnail size, so streamInfo is NULL");
      }
      Request r(mainInfo, mvInYuv_thumbnail[0], mpOutJpegAppSegments,
                mvInAppMeta[0], mvInHalMeta[0], mpOutMetaStreamInfo_Result,
                rpFrame, getNodeId(), getNodeName(), info, MFALSE, mbAppnOnly,
                mHeicYuvSize);
      r.setWorkingBuffer();
      reqList.push_back(r);
    } else {
      MY_LOGE("Error iomap setting no thumbnail input");
      return -EINVAL;
    }
  }

  return 0;
}

MERROR
JpegNodeImp::checkBufferAvailable(std::shared_ptr<IPipelineFrame> const& pFrame,
                                  StreamId_T const streamId) {
  IStreamBufferSet& rStreamBufferSet = pFrame->getStreamBufferSet();
  std::shared_ptr<IImageStreamBuffer> rpStreamBuffer = NULL;
  MERROR const err = ensureImageBufferAvailable_(
      pFrame->getFrameNo(), streamId, rStreamBufferSet, rpStreamBuffer);
  if (err != 0) {
    return err;
  }

  return 0;
}

MERROR
JpegNodeImp::errorHandle(std::shared_ptr<IPipelineFrame> const& pFrame) {
  MY_LOGE("Discard frameNo=%d", pFrame->getRequestNo());

  MERROR err = BaseNode::flush(pFrame);

  return err;
}

MERROR
JpegNodeImp::getBufferAndLock(
    std::shared_ptr<IPipelineFrame> const& pFrame,
    StreamId_T const streamId,
    std::shared_ptr<IImageStreamBuffer>& rpStreamBuffer,
    std::shared_ptr<mcam::IImageBufferHeap>& rpImageBufferHeap,
    std::shared_ptr<mcam::IImageBuffer>& rpImageBuffer,
    MBOOL isIn) {
  IStreamBufferSet& rStreamBufferSet = pFrame->getStreamBufferSet();
  std::shared_ptr<mcam::IImageBufferHeap> pImageBufferHeap = NULL;
  if (NULL == pImageBufferHeap.get()) {
    if (NULL == rpStreamBuffer.get()) {
      MERROR const err = ensureImageBufferAvailable_(
          pFrame->getFrameNo(), streamId, rStreamBufferSet, rpStreamBuffer);
      if (err != 0)
        return err;
    }
    MY_LOGD_IF(info.mLogLevel,
               "getBufferAndLock streamId: %#" PRIx64
               ", isIn: %d, try R/W Lock + ",
               streamId, isIn);
    pImageBufferHeap = isIn ? rpStreamBuffer->tryReadLock(getNodeName(), true)
                            : rpStreamBuffer->tryWriteLock(getNodeName());
    MY_LOGD_IF(info.mLogLevel,
               "getBufferAndLock streamId: %#" PRIx64
               ", isIn: %d, try R/W Lock - ",
               streamId, isIn);
    if (NULL == pImageBufferHeap.get()) {
      MY_LOGE("rpImageBufferHeap is NULL");
      return -EINVAL;
    }
    MUINT groupUsage = rpStreamBuffer->queryGroupUsage(getNodeId());
    rpImageBuffer = pImageBufferHeap->createImageBuffer();
    if (rpImageBuffer == NULL) {
      rpStreamBuffer->unlock(getNodeName(), pImageBufferHeap);
      MY_LOGE("rpImageBuffer == NULL");
      return -EINVAL;
    }
    groupUsage |= mcam::eBUFFER_USAGE_SW_WRITE_OFTEN;
    MBOOL ret = rpImageBuffer->lockBuf(getNodeName(), groupUsage);
    MY_LOGA_IF(!ret, "%s", "lockBuffer failed, please check VA usage!");

    rpImageBufferHeap = pImageBufferHeap;
    MY_LOGD_IF(info.mLogLevel,
               "stream buffer: (%#" PRIx64
               ") %p, heap: %p, buffer: %p, usage: %u",
               streamId, rpStreamBuffer.get(), pImageBufferHeap.get(),
               rpImageBuffer.get(), groupUsage);
  }
  return 0;
}

MERROR
JpegNodeImp::returnBuffer(std::shared_ptr<IPipelineFrame> const& pFrame,
                          std::shared_ptr<IImageStreamBuffer>& rpStreamBuffer,
                          std::shared_ptr<mcam::IImageBuffer>& rpImageBuffer) {
  if (rpStreamBuffer == NULL || rpImageBuffer == NULL)
    return -EINVAL;
  IStreamBufferSet& streamBufferSet = pFrame->getStreamBufferSet();
  rpImageBuffer->unlockBuf(mNodeName.c_str());
  rpStreamBuffer->unlock(mNodeName.c_str(),
                         rpImageBuffer->getImageBufferHeap());

  if (mIsPreReleaseRequest == MFALSE) {
    streamBufferSet.markUserStatus(
        rpStreamBuffer->getStreamInfo()->getStreamId(), mNodeId,
        IUsersManager::UserStatus::USED | IUsersManager::UserStatus::RELEASE);
  } else {
    rpStreamBuffer->markUserStatus(
        getNodeId(),
        IUsersManager::UserStatus::USED | IUsersManager::UserStatus::RELEASE);
  }
  return 0;
}

MVOID
Request::getJpegParams(IMetadata* pMetadata_request,
                       jpeg_params& rParams) const {
  if (NULL == pMetadata_request) {
    MY_LOGE("pMetadata_request=NULL");
    return;
  }
  rParams.gpsCoordinates =
      pMetadata_request->entryFor(MTK_JPEG_GPS_COORDINATES);

  rParams.gpsProcessingMethod =
      pMetadata_request->entryFor(MTK_JPEG_GPS_PROCESSING_METHOD);

  rParams.gpsTimestamp = pMetadata_request->entryFor(MTK_JPEG_GPS_TIMESTAMP);

#define getParam(meta, tag, type, param, needWarn)       \
  do {                                                   \
    if (!tryGetMetadata<type>(meta, tag, param)) {       \
      if (needWarn)                                      \
        MY_LOGW("no tag: %s", #tag);                     \
      else                                               \
        MY_LOGW_IF(mInfo.mLogLevel, "no tag: %s", #tag); \
    }                                                    \
  } while (0)
#define getAppParam(tag, type, param, needWarn) \
  getParam(pMetadata_request, tag, type, param, needWarn)

  // request from app
  getAppParam(MTK_JPEG_ORIENTATION, MINT32, rParams.orientation, MTRUE);
  MY_LOGD("orientation:%d", rParams.orientation);
  getAppParam(MTK_JPEG_QUALITY, MUINT8, rParams.quality, MTRUE);
  getAppParam(MTK_JPEG_THUMBNAIL_QUALITY, MUINT8, rParams.quality_thumbnail,
              MTRUE);
  getAppParam(MTK_JPEG_THUMBNAIL_SIZE, MSize, rParams.size_thumbnail, MTRUE);
  getAppParam(MTK_CONTROL_HAL_ZOOM_RATIO, MFLOAT, rParams.zoomRatio, MTRUE);
  getAppParam(MTK_SCALER_CROP_REGION, MRect, rParams.cropRegion, MTRUE);

  getAppParam(MTK_CONTROL_CAPTURE_JPEG_FLIP_MODE, MINT32, rParams.flipMode,
              MFALSE);

#undef getAppParam
#undef getParam
}

MVOID
JpegNodeImp::encodeThumbnailJpeg(
    const std::shared_ptr<encode_frame>& pEncodeFrame) {
  {
    // set thread naming
    pthread_setname_np(pthread_self(), THUMBTHREAD_NAME);
  }
  MSize thumbsize = pEncodeFrame->mParams.size_thumbnail;
  MUINT32 imgTransform =
      (pEncodeFrame->mpYUV_MainStreamInfo.get())
          ? pEncodeFrame->mpYUV_MainStreamInfo->getTransform()
          : 0;
  // do encode
  {
    my_encode_params params;
    params.frameNo = pEncodeFrame->mpFrame->getFrameNo();
    params.requestNo = pEncodeFrame->mpFrame->getRequestNo();
    if (mIsJpegR) {
      params.pSrc = pEncodeFrame->mpThumbnailYuvWorkingBuffer.get();
    } else {
      params.pSrc = pEncodeFrame->mpYUV_Thumbnail.get();
    }
    params.pSrc->syncCache(mcam::eCACHECTRL_INVALID);
    params.pDst = pEncodeFrame->mpJpeg_Thumbnail.get();

    if (pEncodeFrame->mParams.flipMode || info.mFlip) {
      if (pEncodeFrame->mParams.orientation == 90 &&
          imgTransform & eTransform_ROT_90) {
        params.mTransform = eTransform_ROT_90 | eTransform_FLIP_V;
        std::swap(thumbsize.w, thumbsize.h);
      } else if (pEncodeFrame->mParams.orientation == 180 &&
                 imgTransform & eTransform_ROT_180) {
        params.mTransform = eTransform_FLIP_V;
      } else if (pEncodeFrame->mParams.orientation == 270 &&
                 imgTransform & eTransform_ROT_270) {
        params.mTransform = eTransform_ROT_90 | eTransform_FLIP_H;
        std::swap(thumbsize.w, thumbsize.h);
      } else {
        params.mTransform = eTransform_FLIP_H;
      }
#if MTKCAM_EARLY_FLIP_SUPPORT == 1
      // has flipped in P2A, need to un-flip
      auto doUnflip = [&](MUINT32& trans, MINT32 dvOri) -> MVOID {
        if (dvOri == 270) {
          MY_LOGD("dvOri %d, Capture vertical", dvOri);
          trans |= eTransform_FLIP_V;
        } else if (dvOri == 90) {
          MY_LOGD("dvOri %d, Capture vertical", dvOri);
          trans &= ~eTransform_FLIP_V;
        } else if (dvOri == 180) {
          MY_LOGD("dvOri %d, Capture horizontal", dvOri);
          trans |= eTransform_FLIP_H;
        } else if (dvOri == 0) {
          MY_LOGD("dvOri %d, Capture horizontal", dvOri);
          trans &= ~eTransform_FLIP_H;
        }
      };
      if (pEncodeFrame->mParams.isFlipped) {
        MY_LOGD("before trans 0x%" PRIx64, params.mTransform);
        doUnflip(params.mTransform, pEncodeFrame->mParams.orientation);
        MY_LOGD("after trans 0x%" PRIx64, params.mTransform);
      }
#endif
    } else {
      if (pEncodeFrame->mParams.orientation == 90 &&
          imgTransform & eTransform_ROT_90) {
        params.mTransform = eTransform_ROT_90;
        std::swap(thumbsize.w, thumbsize.h);
      } else if (pEncodeFrame->mParams.orientation == 180 &&
                 imgTransform & eTransform_ROT_180) {
        params.mTransform = eTransform_ROT_180;
      } else if (pEncodeFrame->mParams.orientation == 270 &&
                 imgTransform & eTransform_ROT_270) {
        params.mTransform = eTransform_ROT_270;
        std::swap(thumbsize.w, thumbsize.h);
      } else {
        params.mTransform = 0;
      }
    }

    params.crop =
        calCropAspect(pEncodeFrame->mpYUV_Thumbnail->getImgSize(), thumbsize);
    params.isSOI = 1;
    params.quality = pEncodeFrame->mParams.quality_thumbnail;
    params.codecType = NSCam::NSSImager::JPEGENC_SW;
    params.bsOffset = 0;
    //
    MINT32 quality = params.quality;
    while (quality > 0) {
      MERROR const err = hardwareOps_encode(params);
      if (err != 0) {
        MY_LOGE("thumb encode fail src %p, fmt 0x%x, dst %zx, fmt 0x%x",
                params.pSrc, params.pSrc->getImgFormat(),
                params.pDst->getBufVA(0), params.pDst->getImgFormat());
        pEncodeFrame->mbSuccess = MFALSE;
      } else {
        if (pEncodeFrame->thumbnailMaxSize < params.pDst->getBitstreamSize()) {
          if (params.pDst->getBitstreamSize() >
              (pEncodeFrame->thumbnailMaxSize +
               pEncodeFrame->exif.getDbgExifSize())) {
            MY_LOGE("Thumbnail over encode! encode bitstreamSize");
          } else {
            MY_LOGW(
                "Thumbnail bitStream size is too big, scale down quality and "
                "re-encode again!");
            quality -= 10;
            if (quality > 0) {
              params.quality = quality;
            }
            continue;
          }
        }
      }
      break;
    }
    if (quality <= 0 || !pEncodeFrame->mbSuccess) {
      MY_LOGE("Thumbnail encode fail!");
    }
  }
}

MVOID
JpegNodeImp::encodeMainJpeg(std::shared_ptr<encode_frame>& pEncodeFrame) {
  my_encode_params params;
  params.frameNo = pEncodeFrame->mpFrame->getFrameNo();
  params.requestNo = pEncodeFrame->mpFrame->getRequestNo();
  if (mIsJpegR) {
    params.pSrc = pEncodeFrame->mpMainYuvWorkingBuffer.get();
    params.pDst = pEncodeFrame->mpMainJpegWorkingBuffer.get();
    params.isSOI = 1;
    params.bsOffset = 0;
    params.crop =
      MRect(MPoint(0, 0), pEncodeFrame->mpMainYuvWorkingBuffer->getImgSize());
  } else {
    params.pSrc = pEncodeFrame->mpYUV_Main.get();
    params.pDst = pEncodeFrame->mpHeifWorkingBuffer ?
      pEncodeFrame->mpHeifWorkingBuffer.get() : pEncodeFrame->mpJpeg_Main.get();
    params.bsOffset = pEncodeFrame->exif.getHeaderSize();
    params.isSOI = (!pEncodeFrame->mbSkipParseMeta) ? 0 : 1;
    params.crop = MRect(MPoint(0, 0), pEncodeFrame->mpYUV_Main->getImgSize());
  }
  params.mTransform = 0;
  params.quality = pEncodeFrame->mParams.quality;

  MINT8 iEncTypeCheck;
  if (pEncodeFrame->muJpegSwMode > 0) {
    iEncTypeCheck = NSCam::NSSImager::JPEGENC_SW;
  } else if (pEncodeFrame->miJpegEncType != -1) {
    iEncTypeCheck = pEncodeFrame->miJpegEncType;
  } else if (mIsJpegR) {
    iEncTypeCheck = NSCam::NSSImager::JPEGENC_HW_ONLY;
  } else {
    iEncTypeCheck =
      isHwEncodeSupported(pEncodeFrame->mpYUV_Main->getImgFormat())
          ? NSCam::NSSImager::JPEGENC_HW_ONLY
          : NSCam::NSSImager::JPEGENC_SW;
  }
  params.codecType = iEncTypeCheck;
  //
  MERROR const err = hardwareOps_encode(params);
  if (err != 0) {
    pEncodeFrame->mbSuccess = MFALSE;
  }

  if (mIsJpegR) {
    pEncodeFrame->mpJpeg_Main->setBitstreamSize(
      params.pDst->getBitstreamSize());
  } else if (pEncodeFrame->mpHeifWorkingBuffer == nullptr) {
    pEncodeFrame->mpOutImgBufferHeap->setBitstreamSize(
      params.pDst->getBitstreamSize());
  }
}

MVOID
JpegNodeImp::encodeExif(std::shared_ptr<encode_frame>& pEncodeFrame) {
  if (pEncodeFrame->mbSkipParseMeta) {
    MY_LOGD_IF(info.mLogLevel, "SKIP encodeExif for main2 request");
    return;
  }
  auto& pOutImgStreamBuffer =
      pEncodeFrame->mpOutImgStreamBuffer;
  auto& pOutImgBufferHeap = pEncodeFrame->mpOutImgBufferHeap;
  std::shared_ptr<mcam::IImageBuffer> pOutImageBuffer = NULL;

  MY_LOGD("Exif header size: %lu", pEncodeFrame->exif.getHeaderSize());
  if (mbAppnOnly) {
    pOutImageBuffer = pOutImgBufferHeap->createImageBuffer_FromBlobHeap(
        0, pEncodeFrame->exif.getHeaderSize());
  } else {
    pOutImageBuffer = pOutImgBufferHeap->createImageBuffer_FromBlobHeap(
        0, pEncodeFrame->exif.getHeaderSize() +
        pEncodeFrame->mpJpeg_Main->getBitstreamSize());
  }

  if (pOutImageBuffer.get() == NULL) {
    MY_LOGE("rpImageBuffer == NULL");
    return;
  }

  MUINT const usage =
      mcam::eBUFFER_USAGE_SW_READ_OFTEN | mcam::eBUFFER_USAGE_SW_WRITE_OFTEN;
  MBOOL ret = pOutImageBuffer->lockBuf(getNodeName(), usage);
  MY_LOGA_IF(!ret, "%s", "lockBuffer failed, please check VA usage!");

  size_t exifSize = 0;
  MINT8* pExifBuf = reinterpret_cast<MINT8*>(pOutImageBuffer->getBufVA(0));
  if (pExifBuf == NULL ||
      StdExif::Status::OK != ExifUtils::makeExifHeader(pEncodeFrame, pExifBuf,
                                                       exifSize, mbAppnOnly)) {
    pEncodeFrame->mbSuccess = MFALSE;
    MY_LOGE("frame %u make exif header failed: buf %p, size %zu",
            pEncodeFrame->mpFrame->getFrameNo(), pExifBuf, exifSize);
  }

  size_t JpegBitStreamSize = 0;
  if (pEncodeFrame->mpJpeg_Main != NULL) {
    JpegBitStreamSize = pEncodeFrame->exif.getHeaderSize() +
                        pEncodeFrame->mpJpeg_Main->getBitstreamSize();
    pEncodeFrame->mpJpeg_Main->setBitstreamSize(JpegBitStreamSize);
    MY_LOGD("JpegBitStreamSize: %zu", JpegBitStreamSize);
  } else {
    JpegBitStreamSize = pEncodeFrame->exif.getHeaderSize();
  }

  if (mbAppnOnly) {
    if (!mIsIspHidlHeif) {
      auto buffer = reinterpret_cast<unsigned char*>(
          pOutImgBufferHeap->getBufVA(0));
      // shift two byte
      std::copy(buffer + JPEG_SOI_MARKER_SIZE, buffer +
                JpegBitStreamSize, buffer);
    }
    JpegBitStreamSize -= JPEG_SOI_MARKER_SIZE;
    pEncodeFrame->appSegmentBlobSize = JpegBitStreamSize;
  }

  if (!mIsIspHidlHeif) {
    pOutImgBufferHeap->setBitstreamSize(
        JpegBitStreamSize);
    NSCam::IImageBufferOps::updateBLOBInfo(pOutImgBufferHeap,
        pOutImgStreamBuffer->getStatus());
  }

  if (info.muDumpJpegBuffer && mbAppnOnly) {
    MBOOL rets = pOutImageBuffer->saveToFile(pEncodeFrame->filename);
    MY_LOGI("[DUMP_EXIF] SaveFile[%s]:(%d)", pEncodeFrame->filename, rets);
  }

  if (pEncodeFrame->mpJpeg_Main != NULL) {
    if (info.muDumpJpegBuffer) {
      MBOOL rets = pOutImageBuffer->saveToFile(pEncodeFrame->filename);
      MY_LOGI("[DUMP_JPG] SaveFile[%s]:(%d)", pEncodeFrame->filename, rets);
    }
    dumpNDD(pEncodeFrame, pOutImageBuffer.get());
  }
  pOutImageBuffer->unlockBuf(getNodeName());

  if (pOutImgStreamBuffer != NULL) {
    pOutImgStreamBuffer->unlock(getNodeName(),
                                pOutImageBuffer->getImageBufferHeap());
    if (mIsPreReleaseRequest) {
      MY_LOGD("mark Jpeg buffer released after");
    } else {
      pOutImgStreamBuffer->markUserStatus(
        getNodeId(),
        IUsersManager::UserStatus::USED | IUsersManager::UserStatus::RELEASE);
    }
  }
}

MVOID
JpegNodeImp::dumpNDD(const std::shared_ptr<encode_frame>& pEncodeFrame,
                     mcam::IImageBuffer* rpImgBuf) {
  NddData data = pEncodeFrame->mNddData;
  eCategory category = pEncodeFrame->mCategory;
  data.sensorId = static_cast<NSCam::TuningUtils::eSensorId>(getOpenId());
  data.stage = EStage_T::EStage_Default;
  MY_LOGD("dump jpeg: Uni-Key(%d) R(%d) F(%d) f(%d) s(%d) VA(%#" PRIxPTR
          ") FD(%d)",
          data.timestamp, data.requestNo, data.frameNo, data.feature,
          getOpenId(), rpImgBuf->getBufVA(0), rpImgBuf->getFD(0));
  NDD_DUMP(category, eModule::kJPG, data, rpImgBuf);
}

MERROR
JpegNodeImp::hardwareOps_encode(my_encode_params const& rParams) {
  CAM_TRACE_NAME(__FUNCTION__);
  MY_LOGD(
      "+ f(%d) r(%d) src(%p): %dx%d addr: 0x%zx, dst(%p): %dx%d addr: 0x%zx, "
      "format: 0x%x, crop(%d,%d;%d,%d), bsOffset(%zu), quality(%d)",
      rParams.frameNo, rParams.requestNo,
      rParams.pSrc, rParams.pSrc->getImgSize().w,
      rParams.pSrc->getImgSize().h, rParams.pSrc->getBufVA(0),
      rParams.pDst, rParams.pDst->getImgSize().w,
      rParams.pDst->getImgSize().h, rParams.pDst->getBufVA(0),
      rParams.pDst->getImgFormat(), rParams.crop.p.x, rParams.crop.p.y,
      rParams.crop.s.w, rParams.crop.s.h, rParams.bsOffset, rParams.quality);

  //
  MBOOL ret = MTRUE;
  //
  NSCam::NSSImager::ISImager* pSImager =
      NSCam::NSSImager::ISImager::createInstance(rParams.pSrc);
  if (pSImager == NULL) {
    MY_LOGE("create SImage failed");
    return INT32_MIN;
  }

  ret = pSImager->setTargetImgBuffer(rParams.pDst)

        && pSImager->setTransform(rParams.mTransform)

        && pSImager->setCropROI(rParams.crop)

        &&
        pSImager->setEncodeParam(rParams.isSOI, rParams.quality,
                                 rParams.codecType, false, rParams.bsOffset) &&
        pSImager->execute();

  if (rParams.pDst->getImgFormat() == eImgFmt_HEIF) {
    mGridInfoOffset = pSImager->getGridInfoOffset();
    MY_LOGD("Heif grid info offset = %u", mGridInfoOffset);
  }

  pSImager->destroyInstance();
  pSImager = NULL;
  //
  if (!ret) {
    MY_LOGE("encode failed");
    return INT32_MIN;
  }
  //
  MY_LOGD("- bistream size %zu. Check bit: 0x%x 0x%x",
          rParams.pDst->getBitstreamSize(),
          (*(reinterpret_cast<MUINT8*>(rParams.pDst->getBufVA(0)))),
          *(reinterpret_cast<MUINT8*>(rParams.pDst->getBufVA(0)) + 1));
  return 0;
}

MVOID
Request::unlockImage(std::shared_ptr<IImageStreamBuffer>& rpStreamBuffer,
                     std::shared_ptr<mcam::IImageBuffer>& rpImageBuffer) {
  if (rpStreamBuffer == NULL || rpImageBuffer == NULL) {
    MY_LOGE("rpStreamBuffer %p, rpImageBuffer %p should not be NULL",
            rpStreamBuffer.get(), rpImageBuffer.get());
    return;
  }
  rpImageBuffer->unlockBuf(mNodeName);
  rpStreamBuffer->unlock(mNodeName, rpImageBuffer->getImageBufferHeap());
}

MVOID
Request::setWorkingBuffer(const std::shared_ptr<mcam::IImageBuffer>&
                            heifWorkingBuffer,
                          const std::shared_ptr<mcam::IImageBuffer>&
                            appSegmentWorkingBuffer,
                          const std::shared_ptr<mcam::IImageBufferHeap>&
                            mainYuvWorkingBufferHeap,
                          const std::shared_ptr<mcam::IImageBufferHeap>&
                            mainJpegWorkingBufferHeap,
                          const std::shared_ptr<mcam::IImageBuffer>&
                            thumbnailYuvWorkingBuffer) {
  mpHeifWorkingBuffer = heifWorkingBuffer;
  mpAppSegmentWorkingBuffer = appSegmentWorkingBuffer;
  mpMainYuvWorkingBufferHeap = mainYuvWorkingBufferHeap;
  mpMainJpegWorkingBufferHeap = mainJpegWorkingBufferHeap;
  mpThumbnailYuvWorkingBuffer = thumbnailYuvWorkingBuffer;

  mpEncodeFrame = std::make_shared<encode_frame>(
    mpFrame, (mpThumbStreamInfo != NULL) /*useThumbnail*/, mbSkipParseMeta,
    heifWorkingBuffer, appSegmentWorkingBuffer, thumbnailYuvWorkingBuffer);
}

MERROR
Request::getInImageBuffer(
    std::shared_ptr<IPipelineFrame> const& pFrame,
    StreamId_T const streamId,
    std::shared_ptr<IImageStreamBuffer>& rpStreamBuffer,
    std::shared_ptr<mcam::IImageBuffer>& rpImageBuffer,
    std::shared_ptr<IImageStreamInfo>& rpImageStreamInfo) {
  IStreamBufferSet& rStreamBufferSet = pFrame->getStreamBufferSet();
  std::shared_ptr<mcam::IImageBufferHeap> pImageBufferHeap = NULL;

  if (rpStreamBuffer.get() == NULL) {
    MERROR const err = acquireImageBuffer(pFrame->getFrameNo(), streamId,
                                          rStreamBufferSet, rpStreamBuffer);

    if (err != 0)
      return err;
    if (rpStreamBuffer == NULL) {
      MY_LOGE("acquireImageBuffer failed! rpStreamBuffer is NULL");
      return -EINVAL;
    }
  }

  //  Query the group usage.
  MUINT groupUsage = rpStreamBuffer->queryGroupUsage(mNodeId);

  MY_LOGD_IF(mInfo.mLogLevel,
             "getInImageBuffer streamId: %#" PRIx64 ", try R/W Lock + ",
             streamId);
  pImageBufferHeap = isInImageStream(streamId)
                         ? rpStreamBuffer->tryReadLock(mNodeName, true)
                         : rpStreamBuffer->tryWriteLock(mNodeName);
  MY_LOGD_IF(mInfo.mLogLevel,
             "getInImageBuffer streamId: %#" PRIx64 ", try R/W Lock - ",
             streamId);

  if (pImageBufferHeap == NULL) {
    MY_LOGE("pImageBufferHeap == NULL");
    return -EINVAL;
  }

  rpImageBuffer = pImageBufferHeap->createImageBuffer();
  rpImageStreamInfo = std::const_pointer_cast<IImageStreamInfo>(
      rpStreamBuffer->getStreamInfo());
  if (rpImageBuffer == NULL) {
    rpStreamBuffer->unlock(mNodeName, pImageBufferHeap);
    MY_LOGE("rpImageBuffer == NULL");
    return -EINVAL;
  }
  if (rpImageBuffer->getImgSize().w % g_encodeUnit ||
      rpImageBuffer->getImgSize().h % g_encodeUnit) {
    // for sw padding when yuv size is not aligned with encode unit(16),
    // in case of encoding with garbage data
    groupUsage |= mcam::eBUFFER_USAGE_SW_WRITE_OFTEN;
  }
  MBOOL ret = rpImageBuffer->lockBuf(mNodeName, groupUsage);
  MY_LOGA_IF(!ret, "%s", "lockBuffer failed, please check VA usage!");

  MY_LOGD_IF(mInfo.mLogLevel,
             "stream buffer: (%#" PRIx64
             ") %p, heap: %p, buffer: %p, usage: %u",
             streamId, rpStreamBuffer.get(), pImageBufferHeap.get(),
             rpImageBuffer.get(), groupUsage);

  return 0;
}

MERROR
Request::getOutJpegImageBuffer(
    std::shared_ptr<IPipelineFrame> const& pFrame,
    StreamId_T const streamId,
    std::shared_ptr<IImageStreamBuffer>& rpStreamBuffer,
    std::shared_ptr<mcam::IImageBuffer>& rpImageBuffer,
    std::shared_ptr<encode_frame>& rpEncodeFrame,
    std::shared_ptr<mcam::IImageBufferHeap>& rpImageBufferHeap) {
  IStreamBufferSet& rStreamBufferSet = pFrame->getStreamBufferSet();

  if (NULL == rpImageBufferHeap.get()) {
    if (rpStreamBuffer.get() == NULL) {
      MERROR const err = acquireImageBuffer(pFrame->getFrameNo(), streamId,
                                            rStreamBufferSet, rpStreamBuffer);
      if (err != 0)
        return err;
    }

    MY_LOGD_IF(mInfo.mLogLevel,
               "getOutJpegImageBuffer streamId: %#" PRIx64 ", try R/W Lock + ",
               streamId);
    rpImageBufferHeap = isInImageStream(streamId)
                            ? rpStreamBuffer->tryReadLock(mNodeName, true)
                            : rpStreamBuffer->tryWriteLock(mNodeName);
    MY_LOGD_IF(mInfo.mLogLevel,
               "getOutJpegImageBuffer streamId: %#" PRIx64 ", try R/W Lock - ",
               streamId);

    if (NULL == rpImageBufferHeap.get()) {
      MY_LOGE("rpImageBufferHeap is NULL");
      return -EINVAL;
    }
  }
  if (rpEncodeFrame->mpYUV_MainStreamInfo.get()) {
    size_t mainOffset = rpEncodeFrame->exif.getHeaderSize();
    size_t mainMaxSize = rpImageBufferHeap->getBufSizeInBytes(0) - mainOffset;

    // precheck jpeg bit stream size
    size_t mainYUV = 0;
    std::shared_ptr<IImageStreamInfo> Main_YuvStreamInfo =
        rpEncodeFrame->mpYUV_MainStreamInfo;

    if (mpMainYuvWorkingBuffer != nullptr) {
      // JpegR
      for (size_t i = 0; i < mpMainYuvWorkingBuffer->getPlaneCount(); i++) {
        mainYUV += mpMainYuvWorkingBuffer->getBufSizeInBytes(i);
      }
    } else {
      for (size_t i = 0; i < Main_YuvStreamInfo->getBufPlanes().count; i++) {
        mainYUV += Main_YuvStreamInfo->getBufPlanes().planes[i].sizeInBytes;
      }
    }
    size_t warnRatioSize = mainYUV * JPEG_ENC_WARN_RATIO;
    if ((size_t)(mainMaxSize) < warnRatioSize) {
      MY_LOGW(
          "dst bs buffer size %zu is smaller than warnRatioSize %zu,"
          " input main YUV size %zu!",
          mainMaxSize, warnRatioSize, mainYUV);
    }

    MUINT32 imgTransform = Main_YuvStreamInfo->getTransform();
    MSize imageSize = MSize(Main_YuvStreamInfo->getImgSize().w,
                            Main_YuvStreamInfo->getImgSize().h);

    size_t const bufStridesInBytes[3] = {mainMaxSize, 0, 0};
    rpImageBuffer = rpImageBufferHeap->createImageBuffer_FromBlobHeap(
        mainOffset, eImgFmt_JPEG, imageSize, bufStridesInBytes);
    if (NULL == rpImageBuffer.get()) {
      if (rpStreamBuffer != NULL) {
        rpStreamBuffer->unlock(mNodeName, rpImageBufferHeap);
      }
      MY_LOGE("rpImageMainBuffer is NULL");
      return -EINVAL;
    }
    //  Query the group usage.
    MUINT const groupUsage = (rpStreamBuffer != NULL)
                                 ? rpStreamBuffer->queryGroupUsage(mNodeId)
                                 : USAGE;
    MBOOL ret = rpImageBuffer->lockBuf(mNodeName, groupUsage);
    MY_LOGA_IF(!ret, "%s", "lockBuffer failed, please check VA usage!");
    rpEncodeFrame->mbBufferLocked = MTRUE;

    MY_LOGD_IF(mInfo.mLogLevel,
               "stream buffer(%#" PRIx64
               ") %p, heap(0x%x): %p, buffer: %p, "
               "usage: %x, trans:%d, ori:%d, heapVA: %zx, bufferVA: %zx",
               streamId, rpStreamBuffer.get(),
               rpImageBufferHeap->getImgFormat(), rpImageBufferHeap.get(),
               rpImageBuffer.get(), groupUsage, imgTransform,
               rpEncodeFrame->mParams.orientation,
               rpImageBufferHeap->getBufVA(0), rpImageBuffer->getBufVA(0));
  }
  return 0;
}

MERROR
Request::getOutThumbImageBuffer(
    StreamId_T const streamId,
    std::shared_ptr<encode_frame> const& rpEncodeFrame,
    std::shared_ptr<mcam::IImageBufferHeap> const& rpImageBufferHeap,
    std::shared_ptr<mcam::IImageBuffer>& rpImageBuffer /*out*/
) {
  if (rpImageBufferHeap == NULL) {
    MY_LOGE("heap not exist");
    return -EINVAL;
  }

  // get thumb mcam::IImageBuffer
  size_t thumbnailMaxSize = rpEncodeFrame->thumbnailMaxSize;
  size_t thumbnailOffset = rpEncodeFrame->exif.getStdExifSize();

  size_t const bufStridesInBytes[3] = {thumbnailMaxSize, 0, 0};
  // ref v1 prepare heap & imagebuffer
  mcam::IImageBufferAllocator::ImgParam imgParam(
      eImgFmt_JPEG,
      MSize(rpEncodeFrame->mParams.size_thumbnail.w,
            rpEncodeFrame->mParams.size_thumbnail.h),
      0);
  imgParam.bufSizeInByte[0] = thumbnailMaxSize;
  std::copy_n(bufStridesInBytes,
              ::NSCam::Utils::Format::queryPlaneCount(
                  rpImageBufferHeap->getImgFormat()),
              imgParam.strideInByte);

  // MINT32 ion_fd = -1;
  // MINTPTR buf_va = 0;
  MUINT const groupUsage =
      mcam::eBUFFER_USAGE_SW_WRITE_OFTEN | mcam::eBUFFER_USAGE_HW_CAMERA_READ;
  MBOOL mbEnableIImageBufferLog = MTRUE;
  std::shared_ptr<mcam::IImageBufferHeap> pHeap = NULL;
  if (rpEncodeFrame->mbBufferLocked) {
    pHeap = mcam::IImageBufferHeapFactory::createDummyFromBlobHeap(
        LOG_TAG, "thumbnailJpeg", rpImageBufferHeap, thumbnailOffset, imgParam,
        mbEnableIImageBufferLog);
  } else {
    MBOOL ret = rpImageBufferHeap->lockBuf(mNodeName, groupUsage);
    MY_LOGA_IF(!ret, "%s", "lockBuffer failed, please check VA usage!");
    pHeap = mcam::IImageBufferHeapFactory::createDummyFromBlobHeap(
        LOG_TAG, "thumbnailJpeg", rpImageBufferHeap, thumbnailOffset, imgParam,
        mbEnableIImageBufferLog);
    rpImageBufferHeap->unlockBuf(mNodeName);
  }

  if (pHeap == 0) {
    MY_LOGE("pHeap is NULL");
    return -EINVAL;
  }
  rpImageBuffer = pHeap->createImageBuffer_FromBlobHeap(
      0, eImgFmt_JPEG, rpEncodeFrame->mParams.size_thumbnail,
      bufStridesInBytes);
  if (NULL == rpImageBuffer.get()) {
    MY_LOGE("rpImageThumbnailBuffer == NULL");
    return -EINVAL;
  }
  MBOOL ret = rpImageBuffer->lockBuf(mNodeName, groupUsage);
  MY_LOGA_IF(!ret, "%s", "lockBuffer failed, please check VA usage!");
  if (rpEncodeFrame->mbBufferLocked) {
    MY_LOGD_IF(
        mInfo.mLogLevel,
        "thumb stream buffer(%#" PRIx64
        "), "
        "heap(0x%x): %p, buffer: %p, usage: %x, heapVA: %zx, bufferVA: %zx",
        streamId, rpImageBufferHeap->getImgFormat(), rpImageBufferHeap.get(),
        rpImageBuffer.get(), groupUsage, rpImageBufferHeap->getBufVA(0),
        rpImageBuffer->getBufVA(0));
  } else {
    MBOOL ret = rpImageBufferHeap->lockBuf(mNodeName, groupUsage);
    MY_LOGA_IF(!ret, "%s", "lockBuffer failed, please check VA usage!");
    MY_LOGD_IF(
        mInfo.mLogLevel,
        "thumb stream buffer(%#" PRIx64
        "), "
        "heap(0x%x): %p, buffer: %p, usage: %x, heapVA: %zx, bufferVA: %zx",
        streamId, rpImageBufferHeap->getImgFormat(), rpImageBufferHeap.get(),
        rpImageBuffer.get(), groupUsage, rpImageBufferHeap->getBufVA(0),
        rpImageBuffer->getBufVA(0));
    rpImageBufferHeap->syncCache(mcam::eCACHECTRL_FLUSH);
    rpImageBufferHeap->unlockBuf(mNodeName);
  }
  return 0;
}

MERROR
Request::getMetadataBuffer(std::shared_ptr<IPipelineFrame> const& pFrame,
                           StreamId_T const streamId,
                           std::shared_ptr<IMetaStreamBuffer>& rpStreamBuffer,
                           IMetadata*& rpMetadata) {
  IStreamBufferSet& rStreamBufferSet = pFrame->getStreamBufferSet();
  MY_LOGD_IF(mInfo.mLogLevel, "nodeID %d streamID %#" PRIx64 " ", mNodeId,
             streamId);

  if (rpStreamBuffer.get() == NULL) {
    MERROR const err = acquireMetaBuffer(pFrame->getFrameNo(), streamId,
                                         rStreamBufferSet, rpStreamBuffer);

    if (err != 0) {
      MY_LOGD_IF(rpStreamBuffer == NULL,
                 "streamId(%#" PRIx64 ") meta streamBuf not exit", streamId);
      return err;
    }
  }

  MY_LOGD_IF(mInfo.mLogLevel,
             "getMetadataBuffer streamId: %#" PRIx64 ", try R/W Lock + ",
             streamId);
  rpMetadata = isInMetaStream(streamId)
                   ? rpStreamBuffer->tryReadLock(mNodeName, true)
                   : rpStreamBuffer->tryWriteLock(mNodeName);
  MY_LOGD_IF(mInfo.mLogLevel,
             "getMetadataBuffer streamId: %#" PRIx64 ", try R/W Lock - ",
             streamId);

  if (rpMetadata == NULL) {
    MY_LOGE("[frame:%u node:%d][stream buffer:%s] cannot get metadata",
            pFrame->getFrameNo(), mNodeId, rpStreamBuffer->getName());
    return -EINVAL;
  }

  MY_LOGD_IF(mInfo.mLogLevel,
             "stream %#" PRIx64 ": stream buffer %p, metadata: %p", streamId,
             rpStreamBuffer.get(), rpMetadata);

  return 0;
}

MERROR
Request::returnMetadataBuffer(std::shared_ptr<IPipelineFrame> const& pFrame,
                              StreamId_T const streamId,
                              std::shared_ptr<IMetaStreamBuffer> rpStreamBuffer,
                              IMetadata* rpMetadata,
                              MBOOL success) {
  IStreamBufferSet& rStreamBufferSet = pFrame->getStreamBufferSet();
  //
  if (rpStreamBuffer.get() == NULL) {
    MY_LOGE("StreamId %#" PRIx64 ": rpStreamBuffer == NULL", streamId);
    return -EINVAL;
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
    rpStreamBuffer->unlock(mNodeName, rpMetadata);
  //
  //  Mark this buffer as USED by this user.
  //  Mark this buffer as RELEASE by this user.
  if (mbIsEncodePreRelease == MFALSE) {
    rStreamBufferSet.markUserStatus(
        streamId, mNodeId,
        IUsersManager::UserStatus::USED | IUsersManager::UserStatus::RELEASE);
  } else {
    rpStreamBuffer->markUserStatus(
        mNodeId,
        IUsersManager::UserStatus::USED | IUsersManager::UserStatus::RELEASE);
  }
  return 0;
}

MERROR
Request::returnImageBuffer(std::shared_ptr<IPipelineFrame> const& pFrame,
                           StreamId_T const streamId,
                           std::shared_ptr<IImageStreamBuffer>& rpStreamBuffer,
                           std::shared_ptr<mcam::IImageBuffer> rpImageBuffer,
                           std::shared_ptr<mcam::IImageBuffer> rpImageBuffer2) {
  IStreamBufferSet& streamBufferSet = pFrame->getStreamBufferSet();
  if (rpImageBuffer != NULL)
    rpImageBuffer->unlockBuf(mNodeName);
  if (rpImageBuffer2 != NULL)
    rpImageBuffer2->unlockBuf(mNodeName);
  if (rpStreamBuffer != NULL && rpImageBuffer != NULL &&
    isInImageStream(streamId)) {
    rpStreamBuffer->unlock(mNodeName, rpImageBuffer->getImageBufferHeap());
    if (mbIsEncodePreRelease == MFALSE) {
      streamBufferSet.markUserStatus(
          rpStreamBuffer->getStreamInfo()->getStreamId(), mNodeId,
          IUsersManager::UserStatus::USED | IUsersManager::UserStatus::RELEASE);
    } else {
      rpStreamBuffer->markUserStatus(
          mNodeId,
          IUsersManager::UserStatus::USED | IUsersManager::UserStatus::RELEASE);
    }
  }

  return 0;
}

MERROR
Request::prepareMeta() {
  if (mbSkipParseMeta) {
    MY_LOGD_IF(mInfo.mLogLevel, "SKIP parse meta for main2 request");
    return 0;
  }
  if (mInAppMeta != NULL) {
    mpEncodeFrame->mParams.rotationEnable = mInfo.mJpegRotationEnable;
    getJpegParams(mInAppMeta, mpEncodeFrame->mParams);
  }

  MUINT8 encodeType;
  if (tryGetMetadata<MUINT8>(mInHalMeta, MTK_JPG_ENCODE_TYPE, encodeType)) {
    mpEncodeFrame->miJpegEncType = encodeType;
    MY_LOGD("Assign encode type manually.(%d)", mpEncodeFrame->miJpegEncType);
  }

#if MTKCAM_EARLY_FLIP_SUPPORT == 1
  MINT32 isFlipped;
  if (tryGetMetadata<MINT32>(mInHalMeta, MTK_FEATURE_FLIP_IN_P2A, isFlipped)) {
    mpEncodeFrame->mParams.isFlipped = isFlipped;
    MY_LOGD("Assign isFlipped %d if has flipped in capture P2ANode",
            mpEncodeFrame->mParams.isFlipped);
  }
#endif

  // Active array
  mpEncodeFrame->mParams.activeArray = mInfo.mActiveArray;
  mpEncodeFrame->mParams.configured =
      (mpJpegStreamInfo != NULL) ? MTRUE : MFALSE;
  mpEncodeFrame->mParams.facing = mInfo.muFacing;
  if (!tryGetMetadata<MINT32>(mInHalMeta, MTK_PIPELINE_UNIQUE_KEY,
                              mUniqueKey)) {
    MY_LOGW("no tag MTK_PIPELINE_UNIQUE_KEY");
    mUniqueKey = -1;
  } else {
    mpEncodeFrame->mUniqueKey = mUniqueKey;
  }
  if (!tryGetMetadata<MINT32>(mInHalMeta, MTK_PIPELINE_FRAME_NUMBER,
                              mFrameNumber)) {
    MY_LOGW("no tag MTK_PIPELINE_FRAME_NUMBER");
    mFrameNumber = -1;
  }
  if (!tryGetMetadata<MINT32>(mInHalMeta, MTK_PIPELINE_REQUEST_NUMBER,
                              mRequestNumber)) {
    MY_LOGW("no tag MTK_PIPELINE_REQUEST_NUMBER");
    mRequestNumber = -1;
  }
  if (!tryGetMetadata<MINT32>(mInHalMeta, MTK_FEATURE_FREE_MEMORY_MBYTE,
                              mFreeMemoryMBytes)) {
    MY_LOGW("no tag MTK_FEATURE_FREE_MEMORY_MBYTE");
    mFreeMemoryMBytes = -1;
  }
  if (!tryGetMetadata<MINT64>(mInHalMeta, MTK_TUNING_FEATURE_CAPTURE_HINT,
                              mpEncodeFrame->mFeature)) {
    MY_LOGW("no tag MTK_TUNING_FEATURE_CAPTURE_HINT");
    mpEncodeFrame->mFeature = NSIspTuning::EFeature_Preview;
  }

  // gen Jpeg filename
  if (mInfo.muDumpJpegBuffer) {
    TuningUtils::FILE_DUMP_NAMING_HINT hint;
    hint.UniqueKey = mUniqueKey;
    hint.FrameNo = mFrameNumber;
    hint.RequestNo = mRequestNumber;
    MBOOL res = MTRUE;
    res = extract(&hint, mInHalMeta);
    if (!res) {
      MY_LOGW("[DUMP_JPG] extract with metadata fail (%d)", res);
    }
    genFileName_JPG(mpEncodeFrame->filename, sizeof(mpEncodeFrame->filename),
                    &hint, nullptr);
    MY_LOGD("enable muDumpJpegBuffer FileName[%s]", mpEncodeFrame->filename);
  }

  if (!tryGetMetadata<MINT64>(mInHalMeta, MTK_P1NODE_FRAME_EXP_TIMESTAMP,
        mpEncodeFrame->timestamp)) {
    MY_LOGE("no tag: MTK_P1NODE_FRAME_EXP_TIMESTAMP");
  }

  TuningUtils::INdd* ins = TuningUtils::INdd::getInstance();
  if (ins) {
    ins->query_ndd_info(*mInHalMeta, mpEncodeFrame->mCategory,
                         mpEncodeFrame->mNddData);
  }

  return 0;
}

MVOID
Request::updateMetadata(jpeg_params& rParams) {
  if (mbSkipParseMeta) {
    MY_LOGD_IF(mInfo.mLogLevel, "SKIP update meta for main2 request");
    return;
  }
#define updateNonEmptyEntry(pMetadata, tag, entry) \
  do {                                             \
    if (!entry.isEmpty()) {                        \
      pMetadata->update(tag, entry);               \
    }                                              \
  } while (0)

  // gps related
  if (mOutAppMeta != NULL) {
    updateNonEmptyEntry(mOutAppMeta, MTK_JPEG_GPS_COORDINATES,
                        rParams.gpsCoordinates);
    updateNonEmptyEntry(mOutAppMeta, MTK_JPEG_GPS_PROCESSING_METHOD,
                        rParams.gpsProcessingMethod);
    updateNonEmptyEntry(mOutAppMeta, MTK_JPEG_GPS_TIMESTAMP,
                        rParams.gpsTimestamp);
    //
    updateEntry<MUINT8>(mOutAppMeta, MTK_JPEG_QUALITY, rParams.quality);
    updateEntry<MUINT8>(mOutAppMeta, MTK_JPEG_THUMBNAIL_QUALITY,
                        rParams.quality_thumbnail);
    updateEntry<MINT32>(mOutAppMeta, MTK_JPEG_ORIENTATION, rParams.orientation);
    updateEntry<MSize>(mOutAppMeta, MTK_JPEG_THUMBNAIL_SIZE,
                       rParams.size_thumbnail);
  }
}

MERROR
Request::prepareExif() {
  if (mbSkipParseMeta) {
    MY_LOGD_IF(mInfo.mLogLevel, "SKIP prepare exif for main2 request");
    return 0;
  }

  MBOOL needExifRotate = MTRUE;
  ExifParams stdParams;
  MSize imageSize(0, 0);
  MUINT32 imgTransform = eTransform_None;
  if (!mbAppnOnly || mpHeifWorkingBuffer != nullptr) {
    imageSize = mpEncodeFrame->mpYUV_MainStreamInfo->getImgSize();
    imgTransform = mpEncodeFrame->mpYUV_MainStreamInfo->getTransform();

    if ((mpEncodeFrame->mParams.orientation == 90 &&
         imgTransform & eTransform_ROT_90) ||
        (mpEncodeFrame->mParams.orientation == 270 &&
         imgTransform & eTransform_ROT_270) ||
        (mpEncodeFrame->mParams.orientation == 180 &&
         imgTransform & eTransform_ROT_180)) {
      needExifRotate = MFALSE;
      mpEncodeFrame->needExifRotate = false;
    }
  } else {
    imageSize = mHeicYuvSize;
  }
  //
  // update standard exif params
  if (ExifUtils::updateStdExifParam(needExifRotate, imageSize, mInAppMeta,
                                    mInHalMeta, mpEncodeFrame->mParams,
                                    stdParams,
                                    mInfo.mLogLevel) != StdExif::Status::OK) {
    MY_LOGW("updateStdExifParam fail");
  }
  std::map<MUINT32, MUINT32> debugInfoList;
  {
    debugInfoList[CMN_TAG_VERSION] = ((CMN_DEBUG_TAG_SUBVERSION << 16) |
        CMN_DEBUG_TAG_VERSION);
    // tag version : sub version(high 2 byte) | major version(low 2 byte)
    debugInfoList[CMN_TAG_PIPELINE_UNIQUE_KEY] = mUniqueKey;
    debugInfoList[CMN_TAG_PIPELINE_FRAME_NUMBER] = mFrameNumber;
    debugInfoList[CMN_TAG_PIPELINE_REQUEST_NUMBER] = mRequestNumber;
    debugInfoList[CMN_TAG_SYS_FREE_MEMORY_MBYTES] = mFreeMemoryMBytes;
    debugInfoList[CMN_TAG_PRI_UNIQUE_KEY] = CUSTOM_UNIQUE_KEY;
  }
  IMetadata exifMetadata;
  tryGetMetadata<IMetadata>(mInHalMeta, MTK_3A_EXIF_METADATA, exifMetadata);
  if (DebugExifUtils::setDebugExif(
          DebugExifUtils::DebugExifType::DEBUG_EXIF_CAM,
          static_cast<MUINT32>(MTK_CMN_EXIF_DBGINFO_KEY),
          static_cast<MUINT32>(MTK_CMN_EXIF_DBGINFO_DATA), debugInfoList,
          &exifMetadata) == nullptr) {
    MY_LOGW("set debug exif to metadata fail");
  }

  MINT32 appForceDbg = 0;
  int ret = tryGetMetadata<MINT32>(mInAppMeta, MTK_HALCORE_ENABLE_DEBUG_EXIF,
                         appForceDbg);
  MINT32 enableDbgExif = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.camera.dbginfo", ((!!appForceDbg) || mInfo.mDbgInfoEnable));

  MINT32 bound = DBG_BOUND_WIDTH * DBG_BOUND_HEIGH;
  if (imageSize.w * imageSize.h > bound) {
    stdParams.bNeedSOI = MTRUE;
    mpEncodeFrame->exif.init(stdParams, enableDbgExif);
    if (enableDbgExif) {
      if (ExifUtils::updateDebugInfoToExif(&exifMetadata, mpEncodeFrame->exif,
                                           mInfo.mLogLevel) !=
          StdExif::Status::OK) {
        MY_LOGW("updateDebugInfoToExif fail");
      }
    }

    MY_LOGD_IF(mInfo.mLogLevel, "init (%dx%d)", imageSize.w, imageSize.h);
  } else {
    stdParams.bNeedSOI = MTRUE;
    mpEncodeFrame->exif.init(stdParams, 0);
    MY_LOGD("skip init (%dx%d)", imageSize.w, imageSize.h);
  }

  // set thumbnail max size & thumbnail size need to be 128 alignment
  size_t& thumbMaxSize = mpEncodeFrame->thumbnailMaxSize;

  if (mpEncodeFrame->mbHasThumbnail) {
    thumbMaxSize = (mpEncodeFrame->mParams.size_thumbnail.w) *
                   (mpEncodeFrame->mParams.size_thumbnail.h) * 18 / 10;

    size_t thumbnailSize = 0;
    if ((EXIFAPP1_MAX_SIZE - mpEncodeFrame->exif.getStdExifSize()) <
        thumbMaxSize) {
      thumbnailSize = EXIFAPP1_MAX_SIZE - mpEncodeFrame->exif.getStdExifSize();
      size_t res = thumbnailSize % EXIFHEADER_ALIGN;
      if (res != 0)
        thumbnailSize = thumbnailSize - res;
    } else {
      thumbnailSize = thumbMaxSize;
      size_t res = thumbnailSize % EXIFHEADER_ALIGN;
      if (res != 0) {
        // prevent it would exceed EXIFAPP1_MAX_SIZE after doing thumbnail size
        // 128 alignemt
        if (thumbnailSize + EXIFHEADER_ALIGN > EXIFAPP1_MAX_SIZE) {
          thumbnailSize -= res;
        } else {
          thumbnailSize = thumbnailSize + EXIFHEADER_ALIGN - res;
        }
      }
    }
    thumbMaxSize = thumbnailSize;
  }

  size_t headerSize = mpEncodeFrame->exif.getStdExifSize() +
                      mpEncodeFrame->exif.getDbgExifSize() + thumbMaxSize;
  if (headerSize % EXIFHEADER_ALIGN != 0)
    MY_LOGW("not aligned header size %zu", headerSize);

  mpEncodeFrame->exif.setMaxThumbnail(thumbMaxSize);

  return 0;
}

StdExif::Status ExifUtils::updateStdExifParam(MBOOL const& rNeedExifRotate,
                                              MSize const& rSize,
                                              IMetadata* const rpAppMeta,
                                              IMetadata* const rpHalMeta,
                                              jpeg_params const& rParams,
                                              ExifParams& rStdParams,
                                              MINT32 const enableLog) {
  rStdParams.u4ImageWidth = rSize.w;
  rStdParams.u4ImageHeight = rSize.h;
  //
  // 3A
  if (rpHalMeta && rpAppMeta) {
    IMetadata exifMeta;
    if (!tryGetMetadata<IMetadata>(rpHalMeta, MTK_3A_EXIF_METADATA, exifMeta)) {
      MY_LOGW("no tag: MTK_3A_EXIF_METADATA");
    }
    if (ExifUtils::updateStdExifParam_3A(exifMeta, *rpAppMeta, rStdParams,
                                         enableLog) != StdExif::Status::OK) {
      MY_LOGW("updateStdExifParam_3A fail");
    }
  } else {
    MY_LOGW("no in hal meta or app meta");
  }
  // gps
  if (ExifUtils::updateStdExifParam_gps(
          rParams.gpsCoordinates, rParams.gpsProcessingMethod,
          rParams.gpsTimestamp, rStdParams) != StdExif::Status::OK) {
    MY_LOGW("updateStdExifParam_gps fail");
  }
  // icc profile
  MINT32 forceP3 = NSCam::Utils::Properties::property_get_int32(
    "vendor.jpeg.p3.enable", 0);
  if (rpHalMeta) {
    MINT32 iccIdx = -1;
    if (!!forceP3) {
      rStdParams.u4ICCIdx = EXIF_ICC_PROFILE_DCI_P3;
    } else {
      if (!tryGetMetadata<MINT32>(rpHalMeta, MTK_ISP_COLOR_SPACE, iccIdx)) {
        MY_LOGW_IF(enableLog, "no tag: MTK_ISP_COLOR_SPACE");
        if (mcam::isP3(rParams.dataSpace)) {
          rStdParams.u4ICCIdx = EXIF_ICC_PROFILE_DCI_P3;
        } else {
          // default exif colorspace value: sRGB
          rStdParams.u4ICCIdx = EXIF_ICC_PROFILE_SRGB;
        }
      } else {
        if (iccIdx == MTK_ISP_COLOR_SPACE_SRGB)
          rStdParams.u4ICCIdx = EXIF_ICC_PROFILE_SRGB;
        else if (iccIdx == MTK_ISP_COLOR_SPACE_DISPLAY_P3)
          rStdParams.u4ICCIdx = EXIF_ICC_PROFILE_DCI_P3;
        else
          MY_LOGW("not support isp profile in MTK_ISP_COLOR_SPACE %d ", iccIdx);
      }
    }
  }
  // others
  if (!rNeedExifRotate)
    rStdParams.u4Orientation = 22;
  else
    rStdParams.u4Orientation = rParams.orientation;

  rStdParams.u4ZoomRatio = static_cast<MUINT32>(rParams.zoomRatio * 100);
  rStdParams.u4Facing = (rParams.facing == MTK_LENS_FACING_BACK) ? 0 : 1;
  return StdExif::Status::OK;
}

StdExif::Status ExifUtils::updateStdExifParam_3A(IMetadata const& rMeta,
                                                 IMetadata const& rAppMeta,
                                                 ExifParams& rStdParams,
                                                 MINT32 const enableLog) {
#define getParam(meta, tag, type, param, needWarn) \
  do {                                             \
    type val = 0;                                  \
    if (!tryGetMetadata<type>(meta, tag, val)) {   \
      if (needWarn)                                \
        MY_LOGW("no tag: %s", #tag);               \
      else                                         \
        MY_LOGW_IF(enableLog, "no tag: %s", #tag); \
    }                                              \
    param = val;                                   \
  } while (0)
#if 1
  // from result meta of 3A
  // for Hal3 yuv reprocessing [must need!]
  getParam(&rMeta, MTK_3A_EXIF_FNUMBER, MINT32, rStdParams.u4FNumber,
           MTRUE); /**/
  if (rStdParams.u4FNumber == 0) {
    MFLOAT fNumber = 0.0f;
    getParam(&rAppMeta, MTK_LENS_APERTURE, MFLOAT, fNumber, MTRUE);
    rStdParams.u4FNumber = fNumber * FNUMBER_PRECISION;
    MY_LOGD("miss in Hal find APP MTK_LENS_APERTURE : %d",
            rStdParams.u4FNumber);
  }
  getParam(&rMeta, MTK_3A_EXIF_FOCAL_LENGTH, MINT32, rStdParams.u4FocalLength,
           MTRUE); /**/
  if (rStdParams.u4FocalLength == 0) {
    MFLOAT focalLength = 0.0f;
    getParam(&rAppMeta, MTK_LENS_FOCAL_LENGTH, MFLOAT, focalLength, MTRUE);
    rStdParams.u4FocalLength = focalLength * 1000;
    MY_LOGD("miss in Hal find APP MTK_LENS_FOCAL_LENGTH : %d",
            rStdParams.u4FocalLength);
  }
  getParam(&rMeta, MTK_3A_EXIF_CAP_EXPOSURE_TIME, MINT64,
           rStdParams.u4CapExposureTime, MTRUE); /**/
  if (rStdParams.u4CapExposureTime == 0) {
    MINT64 capExposure = 0;
    getParam(&rAppMeta, MTK_SENSOR_EXPOSURE_TIME, MINT64, capExposure, MTRUE);
    rStdParams.u4CapExposureTime = (MUINT64)(capExposure);
    MY_LOGD("miss in Hal find APP MTK_3A_EXIF_CAP_EXPOSURE_TIME : %" PRIu64,
            rStdParams.u4CapExposureTime);
  }
  getParam(&rMeta, MTK_3A_EXIF_AE_ISO_SPEED, MINT32, rStdParams.u4AEISOSpeed,
           MTRUE); /**/
  if (rStdParams.u4AEISOSpeed == 0) {
    getParam(&rAppMeta, MTK_SENSOR_SENSITIVITY, MINT32, rStdParams.u4AEISOSpeed,
             MTRUE);
    MY_LOGD("miss in Hal find APP MTK_SENSOR_SENSITIVITY : %d",
            rStdParams.u4AEISOSpeed);
  }

  //
  getParam(&rMeta, MTK_3A_EXIF_FOCAL_LENGTH_35MM, MINT32,
           rStdParams.u4FocalLength35mm, MFALSE);
  getParam(&rMeta, MTK_3A_EXIF_AWB_MODE, MINT32, rStdParams.u4AWBMode, MTRUE);
  getParam(&rMeta, MTK_3A_EXIF_LIGHT_SOURCE, MINT32, rStdParams.u4LightSource,
           MTRUE);
  getParam(&rMeta, MTK_3A_EXIF_EXP_PROGRAM, MINT32, rStdParams.u4ExpProgram,
           MTRUE);
  getParam(&rMeta, MTK_3A_EXIF_SCENE_CAP_TYPE, MINT32,
           rStdParams.u4SceneCapType, MTRUE);
  getParam(&rMeta, MTK_3A_EXIF_FLASH_LIGHT_TIME_US, MINT32,
           rStdParams.u4FlashLightTimeus, MTRUE);
  getParam(&rMeta, MTK_3A_EXIF_AE_METER_MODE, MINT32, rStdParams.u4AEMeterMode,
           MTRUE);
  getParam(&rMeta, MTK_3A_EXIF_AE_EXP_BIAS, MINT32, rStdParams.i4AEExpBias,
           MTRUE);
  getParam(&rMeta, MTK_3A_EXIF_AE_BRIGHTNESS_VALUE, MINT32,
           rStdParams.i4Brightness, MTRUE);
  getParam(&rMeta, MTK_3A_EXIF_FLASH_FIRING_STATUS, MINT32,
           rStdParams.u4FlashFiringStatus, MTRUE);
  getParam(&rMeta, MTK_3A_EXIF_FLASH_RETURN_DETECTION, MINT32,
           rStdParams.u4FlashReturnDetect, MTRUE);
  getParam(&rMeta, MTK_3A_EXIF_FLASH_MODE, MINT32,
           rStdParams.u4FlashMode, MTRUE);
  getParam(&rMeta, MTK_3A_EXIF_FLASH_FUNCTION, MINT32,
           rStdParams.u4FlashFunction, MTRUE);
  getParam(&rMeta, MTK_3A_EXIF_FLASH_REDEYE, MINT32,
           rStdParams.u4FlashRedEye, MTRUE);

#endif

#undef getParam
  return StdExif::Status::OK;
}

StdExif::Status ExifUtils::updateStdExifParam_gps(
    IMetadata::IEntry const& rGpsCoordinates,
    IMetadata::IEntry const& rGpsProcessingMethod,
    IMetadata::IEntry const& rGpsTimestamp,
    ExifParams& rStdParams) {
  if (rGpsCoordinates.count() == 3) {
    rStdParams.u4GpsIsOn = 1;
    // latitude
    if (0 > ::snprintf(reinterpret_cast<char*>(rStdParams.uGPSLatitude),
                       sizeof(rStdParams.uGPSLatitude), "%f",
                       rGpsCoordinates.itemAt(0, Type2Type<MDOUBLE>()))) {
      MY_LOGW("snprintf failed");
    }
    // longitude
    if (0 > ::snprintf(reinterpret_cast<char*>(rStdParams.uGPSLongitude),
                       sizeof(rStdParams.uGPSLongitude), "%f",
                       rGpsCoordinates.itemAt(1, Type2Type<MDOUBLE>()))) {
      MY_LOGW("snprintf failed");
    }
    // altitude
    rStdParams.u4GPSAltitude =
        (MUINT32)rGpsCoordinates.itemAt(2, Type2Type<MDOUBLE>());

    // timestamp
    if (!rGpsTimestamp.isEmpty()) {
      if (0 > ::snprintf(reinterpret_cast<char*>(rStdParams.uGPSTimeStamp),
                         sizeof(rStdParams.uGPSTimeStamp), "%" PRId64 "",
                         rGpsTimestamp.itemAt(0, Type2Type<MINT64>()))) {
        MY_LOGW("snprintf failed");
      }
    } else {
      MY_LOGW("no MTK_JPEG_GPS_TIMESTAMP");
    }

    if (!rGpsProcessingMethod.isEmpty()) {
      size_t size = rGpsProcessingMethod.count();
      if (size > 64) {
        MY_LOGW("gps processing method too long, size %zu", size);
        size = 64;
      }

      for (size_t i = 0; i < size; i++) {
        rStdParams.uGPSProcessingMethod[i] =
            rGpsProcessingMethod.itemAt(i, Type2Type<MUINT8>());
      }
      rStdParams.uGPSProcessingMethod[63] = '\0';  //  null-terminating
    } else {
      MY_LOGW("no MTK_JPEG_GPS_PROCESSING_METHOD");
    }

  } else {
    MY_LOGD_IF(1, "no gps data, coordinates count %d", rGpsCoordinates.count());
    // no gps data
    rStdParams.u4GpsIsOn = 0;
  }
  return StdExif::Status::OK;
}

StdExif::Status ExifUtils::updateDebugInfoToExif(IMetadata* const pExifMeta,
                                                 StdExif& exif,
                                                 MINT32 const enableLog) {
  if (pExifMeta == NULL) {
    MY_LOGW("pExifMeta is NULL, update debug info to exif fail");
    return StdExif::Status::BAD_VALUE;
  }
  MUINT32 dbgKey = MTK_3A_EXIF_DEBUGINFO_BEGIN;
  MUINT32 dbgVal = MTK_3A_EXIF_DEBUGINFO_BEGIN + 1;
  while (dbgVal < MTK_3A_EXIF_DEBUGINFO_END) {
    MINT32 key;
    IMetadata::Memory dbgmem;
    if (tryGetMetadata<MINT32>(pExifMeta, dbgKey, key) &&
        tryGetMetadata<IMetadata::Memory>(pExifMeta, dbgVal, dbgmem)) {
      MINT32 ID;
      void* data = static_cast<void*>(dbgmem.editArray());
      size_t size = dbgmem.size();
      if (size > 0) {
        MY_LOGD_IF(enableLog, "key 0x%x, data %p, size %zu", key, data, size);
        exif.sendCommand(CMD_REGISTER, key, reinterpret_cast<MUINTPTR>(&ID));
        exif.sendCommand(CMD_SET_DBG_EXIF, ID, reinterpret_cast<MUINTPTR>(data),
                         size);
      } else {
        MY_LOGW("key 0x%x with size %zu", key, size);
      }
    }
    //
    dbgKey += 2;
    dbgVal += 2;
  }
  return StdExif::Status::OK;
}

StdExif::Status ExifUtils::makeExifHeader(
    std::shared_ptr<encode_frame> rpEncodeFrame,
    MINT8* const pOutExif,
    size_t& rOutExifSize,  // [IN/OUT] in: exif buf size, out: exif header size
    MBOOL const isAppnOnly) {
  //
  MBOOL needSOI = MTRUE;
  auto ret =
      rpEncodeFrame->exif.make((MUINTPTR)pOutExif, rOutExifSize, needSOI);
  //
  rpEncodeFrame->exif.uninit();
  //
  return ret;
}

MBOOL
Request::isInImageStream(StreamId_T const streamId) const {
  //
  if (isStream(mpMainStreamInfo, streamId))
    return MTRUE;
  //
  if (isStream(mpThumbStreamInfo, streamId))
    return MTRUE;
  //
  MY_LOGD_IF(mInfo.mLogLevel, "stream id %#" PRIx64 " is not in-stream",
             streamId);
  return MFALSE;
}

MBOOL
Request::isInMetaStream(StreamId_T const streamId) const {
  return isStream(mpInAppMeta, streamId) || isStream(mpInHalMeta, streamId);
}

MERROR
Request::lockInImg() {
  if (!mbAppnOnly || mpHeifWorkingBuffer != nullptr) {
    std::shared_ptr<IImageStreamInfo> pYuvStreamInfo_req = NULL;
    // getImageBuffer
    if (getInImageBuffer(mpFrame, mpMainStreamInfo->getStreamId(),
                         mpInMainImageStreamBuffer, mpInMainImageBuffer,
                         pYuvStreamInfo_req) != 0) {
      MY_LOGE("get input main imagebuffer failed!");
      return -EINVAL;
    } else {
      mpEncodeFrame->mpYUV_Main = mpInMainImageBuffer;
      mpEncodeFrame->mpYUV_MainStreamInfo = pYuvStreamInfo_req;
      MUINT32 imgTransform =
          mpEncodeFrame->mpYUV_MainStreamInfo->getTransform();
      mpEncodeFrame->mParams.dataSpace =
          mpEncodeFrame->mpYUV_MainStreamInfo->getDataSpace();
      if (mpEncodeFrame->mParams.rotationEnable) {
        if ((mpEncodeFrame->mParams.orientation == 90 &&
             imgTransform & eTransform_ROT_90) ||
            (mpEncodeFrame->mParams.orientation == 270 &&
             imgTransform & eTransform_ROT_270)) {
          std::swap(mpEncodeFrame->mParams.size_thumbnail.w,
                    mpEncodeFrame->mParams.size_thumbnail.h);
        }
        MY_LOGD_IF(mInfo.mLogLevel, "@@getJpegParams thumb size(w,h)=(%dx%d)",
                   mpEncodeFrame->mParams.size_thumbnail.w,
                   mpEncodeFrame->mParams.size_thumbnail.h);
      }
      // check thumbnail size
      if (!mpEncodeFrame->mParams.size_thumbnail.w ||
          !mpEncodeFrame->mParams.size_thumbnail.h) {
        MY_LOGD(
            "App meta is not set thumbnail size, check request streamInfo "
            "size");
        if (mpThumbStreamInfo.get() != NULL) {
          if (mpThumbStreamInfo->getImgSize().w &&
              mpThumbStreamInfo->getImgSize().h) {
            mpEncodeFrame->mParams.size_thumbnail =
                mpThumbStreamInfo->getImgSize();
            if (mInfo.mJpegRotationEnable) {
              if (mpEncodeFrame->mParams.orientation == 90 ||
                  mpEncodeFrame->mParams.orientation == 270) {
                std::swap(mpEncodeFrame->mParams.size_thumbnail.w,
                          mpEncodeFrame->mParams.size_thumbnail.h);
              }
              MY_LOGD_IF(0, "@@getJpegParams thumb size(w,h)=(%dx%d)",
                         mpEncodeFrame->mParams.size_thumbnail.w,
                         mpEncodeFrame->mParams.size_thumbnail.h);
            }
          } else {
            MY_LOGW("Thumbnail size is not set!");
            mpEncodeFrame->mbHasThumbnail = MFALSE;
          }
        } else {
          MY_LOGW("Thumbnail size is not set!");
          mpEncodeFrame->mbHasThumbnail = MFALSE;
        }
      }
      if (mInfo.muDumpYuvBuffer) {
        dumpYUVBuffer(mpFrame->getRequestNo(), mpFrame->getFrameNo(),
                      mpInMainImageBuffer, "InMainYuv");
      }
    }
  }
  if (mpEncodeFrame->mbHasThumbnail) {
    std::shared_ptr<IImageStreamInfo> pYuvThumbStreamInfo_req = NULL;
    if (getInImageBuffer(mpFrame, mpThumbStreamInfo->getStreamId(),
                         mpInThumbImageStreamBuffer, mpInThumbImageBuffer,
                         pYuvThumbStreamInfo_req) != 0) {
      MY_LOGE("get input thumbnail imagebuffer failed!");
      return -EINVAL;
    } else {
      mpEncodeFrame->mpYUV_Thumbnail = mpInThumbImageBuffer;
      mpEncodeFrame->mpYUV_ThumbStreamInfo = pYuvThumbStreamInfo_req;
      if (mInfo.muDumpYuvBuffer) {
        dumpYUVBuffer(mpFrame->getRequestNo(), mpFrame->getFrameNo(),
                      mpInThumbImageBuffer, "InThumbnailYuv");
      }
    }
  }

  // JpegR create mainYuvWorkingBuffer
  if (mpMainYuvWorkingBufferHeap != nullptr) {
    MSize mainYuvSize = mpInMainImageBuffer->getImgSize();
    size_t alignWidth = ALIGN(mainYuvSize.w, 16);
    size_t alignHeight = ALIGN(mainYuvSize.h, 16);
    size_t strideInBytes[3]{alignWidth, alignWidth, 0};
    mpMainYuvWorkingBuffer =
      mpMainYuvWorkingBufferHeap->createImageBuffer_FromBlobHeap(
      0, eImgFmt_NV12, MSize(alignWidth, alignHeight), strideInBytes);
    auto ret = mpMainYuvWorkingBuffer->lockBuf(LOG_TAG, USAGE);
    if (!ret) {
      MY_LOGE("lock mpMainYuvWorkingBuffer failed, please check VA usage!");
      return -EINVAL;
    }
    mpMainYuvWorkingBuffer->setExtParam(mainYuvSize);
    mpEncodeFrame->mpMainYuvWorkingBuffer = mpMainYuvWorkingBuffer;
  }

  // JpegR create mainJpegWorkingBuffer
  if (mpMainJpegWorkingBufferHeap != nullptr) {
    MSize mainYuvSize = mpInMainImageBuffer->getImgSize();
    size_t stride0 = mainYuvSize.w * mainYuvSize.h * 1.5;
    size_t strideInBytes[3]{stride0, 0, 0};
    mpMainJpegWorkingBuffer =
      mpMainJpegWorkingBufferHeap->createImageBuffer_FromBlobHeap(
      0, eImgFmt_JPEG, mainYuvSize, strideInBytes);
    auto ret = mpMainJpegWorkingBuffer->lockBuf(LOG_TAG, USAGE);
    if (!ret) {
      MY_LOGE("lock mpMainJpegWorkingBuffer failed, please check VA usage!");
      return -EINVAL;
    }
    mpEncodeFrame->mpMainJpegWorkingBuffer = mpMainJpegWorkingBuffer;
  }

  return 0;
}

MERROR
Request::lockOutImg() {
  if (mpAppSegmentWorkingBuffer != nullptr) {
    mpEncodeFrame->mpOutImgBufferHeap =
      mpAppSegmentWorkingBuffer->getImageBufferHeap();
  } else if (getOutJpegImageBuffer(mpFrame, mpJpegStreamInfo->getStreamId(),
                            mpOutJpegImageStreamBuffer, mpOutJpegImageBuffer,
                            mpEncodeFrame,
                            mpEncodeFrame->mpOutImgBufferHeap) != 0) {
    MY_LOGE("get output Jpeg imagebuffer failed!");
    unlockImage(mpOutJpegImageStreamBuffer, mpOutJpegImageBuffer);
    mpEncodeFrame->mbBufValid = MFALSE;
    return -EINVAL;
  } else {
    mpEncodeFrame->mpJpeg_Main = mpOutJpegImageBuffer;
    mpEncodeFrame->mpOutImgStreamBuffer = mpOutJpegImageStreamBuffer;
  }

  if (mpAppSegmentWorkingBuffer != nullptr) {
    mpEncodeFrame->mbBufferLocked = MTRUE;
    if (mpEncodeFrame->mbHasThumbnail &&
        getOutThumbImageBuffer(-1,
          mpEncodeFrame, mpAppSegmentWorkingBuffer->getImageBufferHeap(),
          mpOutThumbImageBuffer) != 0) {
      MY_LOGE("get output thumb imagebuffer failed!");
      return -EINVAL;
    } else {
      mpEncodeFrame->mpJpeg_Thumbnail = mpOutThumbImageBuffer;
    }
  } else if (mpEncodeFrame->mbHasThumbnail &&
      getOutThumbImageBuffer(mpJpegStreamInfo->getStreamId(), mpEncodeFrame,
                             mpEncodeFrame->mpOutImgBufferHeap,
                             mpOutThumbImageBuffer) != 0) {
    MY_LOGE("get output thumb imagebuffer failed!");
    unlockImage(mpOutJpegImageStreamBuffer, mpOutThumbImageBuffer);
    mpEncodeFrame->mbBufValid = MFALSE;
    return -EINVAL;
  } else {
    mpEncodeFrame->mpJpeg_Thumbnail = mpOutThumbImageBuffer;
  }

  return 0;
}

MERROR
Request::lockMeta() {
  if (mbSkipParseMeta) {
    MY_LOGD_IF(mInfo.mLogLevel, "SKIP lockmeta for main2 request");
    return 0;
  }
  // getMetadataBuffer
  if (mpInAppMeta != NULL) {
    if (getMetadataBuffer(mpFrame, mpInAppMeta->getStreamId(),
      mpInAppMetaStreamBuffer, mInAppMeta) != 0) {
      MY_LOGE("get input app meta failed!");
      return -EINVAL;
    }
  } else {
    MY_LOGE("mpInAppMeta is NULL.");
    return -EINVAL;
  }

  if (mpInHalMeta != NULL) {
    if (getMetadataBuffer(mpFrame, mpInHalMeta->getStreamId(),
      mpInHalMetaStreamBuffer, mInHalMeta) != 0) {
      MY_LOGE("get input hal meta failed!");
      return -EINVAL;
    }
  } else {
    MY_LOGE("mpInHalMeta is NULL.");
    return -EINVAL;
  }

  if (mpOutAppMeta != NULL) {
    if (getMetadataBuffer(mpFrame, mpOutAppMeta->getStreamId(),
      mpOutAppMetaStreamBuffer, mOutAppMeta) != 0) {
      MY_LOGE("get output app meta failed!");
      return -EINVAL;
    }
  } else {
    MY_LOGE("mpOutAppMeta is NULL.");
    return -EINVAL;
  }
  return 0;
}

MERROR
Request::unlock() {
  // returnImageBuffer
  if (!mbAppnOnly || mpHeifWorkingBuffer != nullptr) {
    if (mpMainStreamInfo != NULL) {
      if (returnImageBuffer(mpFrame, mpMainStreamInfo->getStreamId(),
        mpInMainImageStreamBuffer, mpInMainImageBuffer) != 0) {
        MY_LOGE("return Main image buffer failed!");
        return -EINVAL;
      }
    } else {
      MY_LOGE("mpMainStreamInfo is NULL.");
      return -EINVAL;
    }
  }

  if (mpEncodeFrame->mbHasThumbnail) {
    if (mpThumbStreamInfo != NULL) {
      if (returnImageBuffer(mpFrame, mpThumbStreamInfo->getStreamId(),
        mpInThumbImageStreamBuffer, mpInThumbImageBuffer) != 0) {
        MY_LOGE("return Thumbnail image buffer failed!");
        return -EINVAL;
      }
    } else {
      MY_LOGE("mpThumbStreamInfo is NULL.");
      return -EINVAL;
    }
  }

  if (mpAppSegmentWorkingBuffer != nullptr) {
    if (returnImageBuffer(mpFrame, -1,
          mpOutJpegImageStreamBuffer, mpOutJpegImageBuffer,
          mpOutThumbImageBuffer) != 0) {
      MY_LOGE("return Heif Thumbnail image buffer failed!");
      return -EINVAL;
    }
  } else if (mpJpegStreamInfo && returnImageBuffer(mpFrame,
        mpJpegStreamInfo->getStreamId(),
        mpOutJpegImageStreamBuffer, mpOutJpegImageBuffer,
        mpOutThumbImageBuffer) != 0) {
    MY_LOGE("return Jpeg and Thumbnail image buffer failed!");
    return -EINVAL;
  }

  // JpegR unlockBuf
  if (mpMainYuvWorkingBufferHeap != nullptr) {
    mpMainYuvWorkingBuffer->unlockBuf(LOG_TAG);
    mpMainYuvWorkingBuffer = nullptr;
    mpEncodeFrame->mpMainYuvWorkingBuffer = nullptr;
    mpMainYuvWorkingBufferHeap = nullptr;
  }

  if (mpMainJpegWorkingBufferHeap != nullptr) {
    mpMainJpegWorkingBuffer->unlockBuf(LOG_TAG);
    mpMainJpegWorkingBuffer = nullptr;
    mpEncodeFrame->mpMainJpegWorkingBuffer = nullptr;
    mpMainJpegWorkingBufferHeap = nullptr;
  }

  if (mbSkipParseMeta) {
    MY_LOGD_IF(mInfo.mLogLevel, "SKIP return Meta for main2 request");
    return 0;
  }
  // returnMetadataBuffer
  if (returnMetadataBuffer(mpFrame, mpInAppMeta->getStreamId(),
                           mpInAppMetaStreamBuffer, mInAppMeta) != 0) {
    MY_LOGE("return App meta buffer failed!");
    return -EINVAL;
  }
  if (returnMetadataBuffer(mpFrame, mpInHalMeta->getStreamId(),
                           mpInHalMetaStreamBuffer, mInHalMeta) != 0) {
    MY_LOGE("return Hal meta buffer failed!");
    return -EINVAL;
  }

  if (returnMetadataBuffer(mpFrame, mpOutAppMeta->getStreamId(),
                           mpOutAppMetaStreamBuffer, mOutAppMeta) != 0) {
    MY_LOGE("return App meta buffer failed!");
    return -EINVAL;
  }

  return 0;
}

MERROR
Request::acquireImageBuffer(MUINT32 const frameNo,
                            StreamId_T const streamId,
                            IStreamBufferSet& rStreamBufferSet,
                            std::shared_ptr<IImageStreamBuffer>& rpStreamBuffer,
                            MBOOL acquire) {
  //  Ensure this buffer really comes with the request.
  //  A buffer may not exist due to partial requests.
  rpStreamBuffer = rStreamBufferSet.getImageBuffer(streamId, mNodeId);
  if (rpStreamBuffer == 0) {
    MY_LOGD("[frame:%d node:%d], streamID(%#" PRIx64 ")", frameNo, mNodeId,
            streamId);
    return -ENOENT;
  }
  if (acquire) {
    //  Mark this buffer as ACQUIRED by this user.
    rStreamBufferSet.markUserStatus(streamId, mNodeId,
                                    IUsersManager::UserStatus::ACQUIRE);
  }
  //  Check buffer status.
  if (rpStreamBuffer->hasStatus(STREAM_BUFFER_STATUS::ERROR)) {
    //  The producer ahead of this user may fail
    //  to render this buffer's content.
    MY_LOGE("[frame:%u node:%d][stream buffer:%s] bad status:%d", frameNo,
            mNodeId, rpStreamBuffer->getName(), rpStreamBuffer->getStatus());
    rpStreamBuffer = 0;
    return -EINVAL;
  }
  return 0;
}

MERROR
Request::acquireMetaBuffer(MUINT32 const frameNo,
                           StreamId_T const streamId,
                           IStreamBufferSet& rStreamBufferSet,
                           std::shared_ptr<IMetaStreamBuffer>& rpStreamBuffer,
                           MBOOL acquire) {
  rpStreamBuffer = rStreamBufferSet.getMetaBuffer(streamId, mNodeId);
  if (rpStreamBuffer == 0) {
    MY_LOGD("[frame:%u node:%d], streamID(%#" PRIx64 ")", frameNo, mNodeId,
            streamId);
    return -ENOENT;
  }
  if (acquire) {
    //  Mark this buffer as ACQUIRED by this user.
    rStreamBufferSet.markUserStatus(streamId, mNodeId,
                                    IUsersManager::UserStatus::ACQUIRE);
  }
  //  Check buffer status.
  if (rpStreamBuffer->hasStatus(STREAM_BUFFER_STATUS::ERROR)) {
    MY_LOGE("[frame:%u node:%d][stream buffer:%s] bad status:%d", frameNo,
            mNodeId, rpStreamBuffer->getName(), rpStreamBuffer->getStatus());
    rpStreamBuffer = 0;
    return -EINVAL;
  }

  return 0;
}

void
JpegNodeImp::
initWorkingBuffer(
    const mcam::IImageBufferAllocator::ImgParam& imgParam,
    const char* bufferName,
    std::shared_ptr<mcam::IImageBuffer>& buffer) {
  auto pHeap = mcam::IImageBufferHeapFactory::create(LOG_TAG, bufferName,
        imgParam);
  if (pHeap == nullptr) {
    MY_LOGE("Create image buffer heap fail");
    return;
  }
  buffer = pHeap->createImageBuffer();
  if (buffer == nullptr) {
    MY_LOGE("Create image buffer fail");
    return;
  }
  auto ret = buffer->lockBuf(LOG_TAG, USAGE);
  MY_LOGA_IF(!ret, "%s", "lockBuffer failed, please check VA usage!");
}

void
JpegNodeImp::
deinitWorkingBuffer(const std::shared_ptr<mcam::IImageBuffer>& buffer) {
  if (buffer != nullptr) {
    buffer->unlockBuf(mNodeName.c_str());
  }
}

void
JpegNodeImp::
deinitWorkingBufferThread() {
  if (mWorkingBufferThread.joinable()) {
    mWorkingBufferThread.join();
    {
      std::lock_guard<std::mutex> lock(mWorkingBufferLock);
      if (mvWorkingBuffer.size() != mWorkingBufferNum) {
        MY_LOGE("mvWorkingBuffer size incorrect, "
            "expected:%zu actual:%zu",
            mWorkingBufferNum, mvWorkingBuffer.size());
      }
      for (auto& workingBuffer : mvWorkingBuffer) {
        if (mIsIspHidlHeif) {
          deinitWorkingBuffer(workingBuffer.mpHeifWorkingBuffer);
          deinitWorkingBuffer(workingBuffer.mpAppSegmentWorkingBuffer);
        } else if (mIsJpegR) {
          mpMainYuvWorkingBufferHeap = nullptr;
          mpMainJpegWorkingBufferHeap = nullptr;
          deinitWorkingBuffer(workingBuffer.mpThumbnailYuvWorkingBuffer);
        }
      }
    }
  } else {
    MY_LOGW("mWorkingBufferThread is not joinable");
  }
}

void
JpegNodeImp::
setupMediaFormat(encode_frame& frame, AMediaFormat& mediaFormat) {
  auto& pInYuv = frame.mpYUV_Main;
  if (pInYuv == nullptr) {
    MY_LOGE("No in yuv");
    return;
  }
  auto width = static_cast<int32_t>(pInYuv->getImgSize().w);
  auto height = static_cast<int32_t>(pInYuv->getImgSize().h);

  // FIXME: frame rate
  AMediaFormat_setInt32(&mediaFormat, AMEDIAFORMAT_KEY_FRAME_RATE, 30);
  AMediaFormat_setInt32(&mediaFormat, AMEDIAFORMAT_KEY_TILE_WIDTH, GRID_WIDTH);
  AMediaFormat_setInt32(&mediaFormat, AMEDIAFORMAT_KEY_TILE_HEIGHT,
      GRID_HEIGHT);
  auto gridRows = static_cast<int32_t>(
      std::ceil(static_cast<float>(height) / GRID_HEIGHT));
  AMediaFormat_setInt32(&mediaFormat, AMEDIAFORMAT_KEY_GRID_ROWS, gridRows);
  auto gridCols = static_cast<int32_t>(
      std::ceil(static_cast<float>(width) / GRID_WIDTH));
  AMediaFormat_setInt32(&mediaFormat, AMEDIAFORMAT_KEY_GRID_COLUMNS, gridCols);
  frame.mGridNum = gridRows * gridCols;
  MY_LOGD("gridRows:%" PRId32 " gridCols:%" PRId32 " gridNum:%u",
      gridRows, gridCols, frame.mGridNum);

  AMediaFormat_setInt32(&mediaFormat, AMEDIAFORMAT_KEY_WIDTH, width);
  AMediaFormat_setInt32(&mediaFormat, AMEDIAFORMAT_KEY_HEIGHT, height);
  {
    int32_t colorRange = 0;
    int32_t colorStandard = 0;
    int32_t colorTransfer = 0;
    // TODO(MTK): get colorRange, colorStandard, colorTransfer.
    AMediaFormat_setInt32(&mediaFormat, AMEDIAFORMAT_KEY_COLOR_RANGE,
        colorRange);
    AMediaFormat_setInt32(&mediaFormat, AMEDIAFORMAT_KEY_COLOR_STANDARD,
        colorStandard);
    AMediaFormat_setInt32(&mediaFormat, AMEDIAFORMAT_KEY_COLOR_TRANSFER,
        colorTransfer);
  }

  AMediaFormat_setInt32(&mediaFormat, AMEDIAFORMAT_KEY_IS_DEFAULT, 1);
  AMediaFormat_setString(&mediaFormat, AMEDIAFORMAT_KEY_MIME,
      "image/vnd.android.heic");
}

void
JpegNodeImp::
processHeif(const std::shared_ptr<encode_frame>& pEncodeFrame) {
  CAM_TRACE_CALL();
  MY_LOGD("start");
  std::ostringstream tempFileName;
  tempFileName << "HEIF-" << pthread_self() << "-F"
    << pEncodeFrame->mpFrame->getFrameNo()
    << "-R" << pEncodeFrame->mpFrame->getRequestNo();
  auto fd = syscall(__NR_memfd_create, tempFileName.str().c_str(), MFD_CLOEXEC);
  if (fd < 0) {
    MY_LOGE("Failed to create file: %s", std::strerror(errno));
    return;
  }
  class FdHandle {
   public:
    explicit FdHandle(int fd)
      : fd(fd)
    {}
    FdHandle(const FdHandle&) = delete;
    FdHandle& operator=(const FdHandle&) = delete;
    ~FdHandle() {
      close(fd);
    }

   private:
    const int fd;
  } fdHandle(fd);

  pEncodeFrame->mpMediaFormat = AMediaFormat_new();
  auto pMediaFormat = pEncodeFrame->mpMediaFormat;
  if (pMediaFormat == nullptr) {
    MY_LOGE("Create AMediaFormat failed");
    return;
  }
  class MediaFormatHandle {
   public:
    explicit MediaFormatHandle(AMediaFormat* pFormat) : pFormat(pFormat) {
    }
    MediaFormatHandle(const MediaFormatHandle&) = delete;
    MediaFormatHandle& operator=(const MediaFormatHandle&) = delete;
    ~MediaFormatHandle() {
      AMediaFormat_delete(pFormat);
    }
   private:
    AMediaFormat* const pFormat;
  } formatHandle(pMediaFormat);

  setupMediaFormat(*pEncodeFrame, *pMediaFormat);

  // MediaMuxer::OUTPUT_FORMAT_HEIF == 3
  pEncodeFrame->mpMediaMuxer = AMediaMuxer_new(fd,
      static_cast<OutputFormat>(3));
  auto pMediaMuxer = pEncodeFrame->mpMediaMuxer;
  if (pMediaMuxer == nullptr) {
    MY_LOGE("Failed to create AMediaMuxer");
    return;
  }
  class MediaMuxerHandle {
   public:
    explicit MediaMuxerHandle(AMediaMuxer* pMuxer)
      : pMuxer(pMuxer)
    {}
    MediaMuxerHandle(const MediaMuxerHandle&) = delete;
    MediaMuxerHandle& operator=(const MediaMuxerHandle&) = delete;
    bool start() {
      return (isStarted = AMediaMuxer_start(pMuxer) == AMEDIA_OK);
    }
    bool stop() {
      isStarted = false;
      return AMediaMuxer_stop(pMuxer) == AMEDIA_OK;
    }
    ~MediaMuxerHandle() {
      if (isStarted) {
        stop();
      }
      AMediaMuxer_delete(pMuxer);
    }

   private:
    AMediaMuxer* const pMuxer;
    bool isStarted = false;
  } muxerHandle(pMediaMuxer);

  if (AMediaMuxer_setOrientationHint(pMediaMuxer,
        pEncodeFrame->needExifRotate ? pEncodeFrame->mParams.orientation : 0)
      != AMEDIA_OK) {
    MY_LOGE("Failed to setOrientationHint");
    return;
  }

  if (mEnableDumpHeif) {
    std::ostringstream oss;
    oss << "/data/vendor/heif/" << "Encode_output" << "-F"
      << pEncodeFrame->mpFrame->getFrameNo()
      << "-R" << pEncodeFrame->mpFrame->getRequestNo();
    pEncodeFrame->mpHeifWorkingBuffer->saveToFile(oss.str().c_str());
  }

  const auto heifWorkingBuffer = reinterpret_cast<const unsigned char*>(
      pEncodeFrame->mpHeifWorkingBuffer->getBufVA(0));
  if (heifWorkingBuffer == nullptr) {
    MY_LOGE("heifWorkingBuffer == nullptr");
    return;
  }

  const auto heifWorkingBufferSize =
    pEncodeFrame->mpHeifWorkingBuffer->getBitstreamSize();
  constexpr std::size_t gridInfoMaxSize = 4096;
  constexpr std::size_t csd0InfoSize = sizeof(uint32_t);
  const auto csd0Info = heifWorkingBuffer + mGridInfoOffset +
    gridInfoMaxSize - csd0InfoSize;

  std::uint32_t csd0Size;
  std::memcpy(&csd0Size, csd0Info, csd0InfoSize);
  MY_LOGD("csd0Size:%" PRIu32 ", heifWorkingBufferSize:%zu, csd0InfoSize:%zu",
    csd0Size, heifWorkingBufferSize, csd0InfoSize);
  AMediaFormat_setBuffer(pMediaFormat, AMEDIAFORMAT_KEY_CSD_0,
    heifWorkingBuffer, csd0Size);

  auto trackId = AMediaMuxer_addTrack(pMediaMuxer, pMediaFormat);
  if (trackId < 0) {
    MY_LOGE("Failed to addTrack");
    return;
  }
  pEncodeFrame->trackId = trackId;

  if (!muxerHandle.start()) {
    MY_LOGE("Failed to start muxer");
    return;
  }

  // write appSegment
  processAppSegment(pEncodeFrame);

  // write bitstream
  auto bitstreamBuffer = heifWorkingBuffer + csd0Size;
  MY_LOGD("heifWorkingBuffer:%p, bitstreamSize:%zu, gridInfoMaxSize:%zu",
      const_cast<void*>(static_cast<const void*>(heifWorkingBuffer)),
      static_cast<size_t>(heifWorkingBufferSize), gridInfoMaxSize);
  if (heifWorkingBufferSize <= gridInfoMaxSize) {
    MY_LOGE("HeifWorkingBufferSize:%zu <= gridInfoMaxSize:%zu",
        static_cast<size_t>(heifWorkingBufferSize),
        gridInfoMaxSize);
    return;
  }
  auto gridInfo = heifWorkingBuffer + mGridInfoOffset;
  processBitstream(pEncodeFrame, bitstreamBuffer, gridInfo);

  if (!muxerHandle.stop()) {
    MY_LOGE("Failed to stop muxer");
    return;
  }

  processCompleteFrame(pEncodeFrame, fd);

  MY_LOGD("success");
}


static inline void dumpBuffer(const unsigned char* buf, std::size_t size,
    const char* filename) {
  std::ofstream ostrm(filename, std::ios::binary);
  ostrm.write(reinterpret_cast<const char*>(buf), size);
}

void
JpegNodeImp::
processAppSegment(const std::shared_ptr<encode_frame>& pEncodeFrame) {
  auto pMediaMuxer = pEncodeFrame->mpMediaMuxer;
  const auto appSegmentWorkingBuffer = reinterpret_cast<const unsigned char*>(
      pEncodeFrame->mpAppSegmentWorkingBuffer->getBufVA(0));
  if (appSegmentWorkingBuffer == nullptr) {
    MY_LOGE("appSegmentWorkingBuffer == nullptr");
    return;
  }

  // Assemble the APP1 marker buffer required by MediaCodec
  const unsigned char exifMarker[] = {'E', 'x', 'i', 'f'};
  auto blobSize = pEncodeFrame->appSegmentBlobSize;
  MY_LOGD("blobSize:%zu", blobSize);
  size_t appSegmentBufferSize = sizeof(exifMarker) + blobSize;
  std::unique_ptr<unsigned char[]> appSegmentBuffer(
      new unsigned char[appSegmentBufferSize]);
  memcpy(appSegmentBuffer.get(), exifMarker, sizeof(exifMarker));
  memcpy(appSegmentBuffer.get() + sizeof(exifMarker), appSegmentWorkingBuffer
      + JPEG_SOI_MARKER_SIZE, blobSize);

  if (mEnableDumpHeif) {
    std::ostringstream oss;
    oss << "/data/vendor/heif/" << "AppSegment" << "-F"
      << pEncodeFrame->mpFrame->getFrameNo()
      << "-R" << pEncodeFrame->mpFrame->getRequestNo();
    dumpBuffer(appSegmentBuffer.get(), appSegmentBufferSize, oss.str().c_str());
  }
  // MediaCodec::BUFFER_FLAG_MUXER_DATA == 16
  AMediaCodecBufferInfo info = {0, static_cast<int32_t>(appSegmentBufferSize),
    pEncodeFrame->timestamp, 16};
  if (AMediaMuxer_writeSampleData(pMediaMuxer, pEncodeFrame->trackId,
        appSegmentBuffer.get(), &info) != AMEDIA_OK) {
    MY_LOGE("Failed to writeSampleData");
    return;
  }
  MY_LOGD("success");
}

void
JpegNodeImp::
processBitstream(
    const std::shared_ptr<encode_frame>& pEncodeFrame,
    const unsigned char* bitstreamBuffer,
    const unsigned char* gridInfo) {
  auto pMediaMuxer = pEncodeFrame->mpMediaMuxer;
  const auto gridInfoBegin = gridInfo;
  uint32_t gridIndex;
  uint32_t gridSize;
  constexpr auto elementSize = sizeof(gridIndex) + sizeof(gridSize);
  auto timestamp = pEncodeFrame->timestamp;
  auto trackId = pEncodeFrame->trackId;
  auto gridNum = pEncodeFrame->mGridNum;
  MY_LOGD("timestamp:%" PRId64 ", trackId:%zu, gridNum:%d",
    timestamp, trackId, gridNum);
  for (decltype(gridNum) i = 0; i < gridNum;
      ++i, gridInfo += elementSize, bitstreamBuffer += gridSize) {
    memcpy(&gridIndex, gridInfo, sizeof(gridIndex));
    memcpy(&gridSize, gridInfo + sizeof(gridIndex), sizeof(gridSize));
    if (i != gridIndex) {
      MY_LOGW("Grid index incorrect, expected:%u actual:%" PRIu32
          " size:%" PRIu32,
          i, gridIndex, gridSize);
    }
    if (gridSize == 0 || (bitstreamBuffer + gridSize) > gridInfoBegin) {
      MY_LOGE("GridInfo address:%p, Grid index:%u, gridSize:%" PRIu32 " <= 0 "
          "or bitstreamBuffer and gridInfo overlap",
          const_cast<void*>(static_cast<const void*>(gridInfo)),
          i, gridSize);
      return;
    }
    if (mEnableDumpHeif) {
      std::ostringstream oss;
      oss << "/data/vendor/heif/" << "Bitstream" << "-F"
        << pEncodeFrame->mpFrame->getFrameNo()
        << "-R" << pEncodeFrame->mpFrame->getRequestNo()
        << "-Grid" << i;
      dumpBuffer(bitstreamBuffer, gridSize, oss.str().c_str());
    }
    {
      AMediaCodecBufferInfo info = {0, static_cast<int32_t>(gridSize),
        timestamp, 0};
      if (AMediaMuxer_writeSampleData(pMediaMuxer, trackId,
            bitstreamBuffer, &info) != AMEDIA_OK) {
        MY_LOGE("Failed to writeSampleData");
        return;
      }
    }
  }
  MY_LOGD("success");
}

void
JpegNodeImp::
processCompleteFrame(const std::shared_ptr<encode_frame>& pEncodeFrame,
    int fd) {
  auto fSize = lseek(fd, 0, SEEK_END);
  lseek(fd, 0, SEEK_SET);
  std::shared_ptr<IImageStreamBuffer> outStreamBuffer;
  std::shared_ptr<IImageBufferHeap> outImageBufferHeap;
  lockOutJpeg(pEncodeFrame->mpFrame->getStreamBufferSet(),
      outStreamBuffer, outImageBufferHeap);
  if (outImageBufferHeap == nullptr) {
    MY_LOGE("outImageBufferHeap == nullptr");
    return;
  }
  class Handle {
   public:
    Handle(JpegNodeImp* pNode,
        const std::shared_ptr<IImageStreamBuffer>& outStreamBuffer,
        const std::shared_ptr<IImageBufferHeap>& outImageBufferHeap)
      : pNode(pNode),
      outStreamBuffer(outStreamBuffer),
      outImageBufferHeap(outImageBufferHeap)
    {}
    Handle(const Handle&) = delete;
    Handle& operator=(const Handle&) = delete;
    ~Handle() {
      pNode->unlockOutJpeg(outStreamBuffer, outImageBufferHeap);
    }

   private:
    JpegNodeImp* const pNode;
    const std::shared_ptr<IImageStreamBuffer>& outStreamBuffer;
    const std::shared_ptr<IImageBufferHeap>& outImageBufferHeap;
  } handle(this, outStreamBuffer, outImageBufferHeap);
  auto dstBuffer = reinterpret_cast<unsigned char*>(
      outImageBufferHeap->getBufVA(0));
  if (dstBuffer == nullptr) {
    MY_LOGE("dstBuffer == nullptr");
    return;
  }
  outImageBufferHeap->setBitstreamSize(fSize);
  NSCam::IImageBufferOps::updateBLOBInfo(outImageBufferHeap,
      outStreamBuffer->getStatus());
  MY_LOGD("File size:%zu", static_cast<std::size_t>(fSize));
  if (fSize < 0) {
    MY_LOGE("fSize < 0, it cannot be negative!");
    return;
  }
  auto bytesRead = read(fd, dstBuffer, fSize);
  if (bytesRead < fSize) {
    MY_LOGE("Only %zd of %ld bytes read", bytesRead, fSize);
  }
  MY_LOGD("success");
}

void
JpegNodeImp::
lockOutJpeg(
    IStreamBufferSet& streamBufferSet,
    std::shared_ptr<IImageStreamBuffer>& outStreamBuffer,
    std::shared_ptr<IImageBufferHeap>& outImageBufferHeap) {
  auto streamId = mpOutJpeg->getStreamId();
  outStreamBuffer = streamBufferSet.getImageBuffer(streamId, mNodeId);
  if (outStreamBuffer == nullptr) {
    MY_LOGD("[node:%" PRIu32 "], streamID(%#" PRIx64 ")",
        (MUINT32)mNodeId, streamId);
    return;
  }
  //  Mark this buffer as ACQUIRED by this user.
  streamBufferSet.markUserStatus(
      streamId, mNodeId, IUsersManager::UserStatus::ACQUIRE);
  //  Check buffer status.
  if (outStreamBuffer->hasStatus(STREAM_BUFFER_STATUS::ERROR)) {
    //  The producer ahead of this user may fail to render this buffer's content
    MY_LOGE("[node:%" PRIu32 "][stream buffer:%s] bad status:%d",
        (MUINT32)mNodeId, outStreamBuffer->getName(),
        outStreamBuffer->getStatus());
    return;
  }
  outImageBufferHeap = outStreamBuffer->tryWriteLock(mNodeName.c_str());

  if (outImageBufferHeap == nullptr) {
    MY_LOGE("outImageBufferHeap is nullptr");
    return;
  }

  MBOOL ret = outImageBufferHeap->lockBuf(mNodeName.c_str(),
      outStreamBuffer->queryGroupUsage(mNodeId));
  MY_LOGA_IF(!ret, "%s", "lockBuffer failed, please check VA usage!");
}

void
JpegNodeImp::
unlockOutJpeg(
    const std::shared_ptr<IImageStreamBuffer>& outStreamBuffer,
    const std::shared_ptr<IImageBufferHeap>& outImageBufferHeap) {
  MBOOL ret = outImageBufferHeap->unlockBuf(mNodeName.c_str());
  MY_LOGA_IF(!ret, "%s", "unlockBuffer failed");

  outStreamBuffer->unlock(mNodeName.c_str(), outImageBufferHeap);
  outStreamBuffer->markUserStatus(
      mNodeId,
      IUsersManager::UserStatus::USED |
      IUsersManager::UserStatus::RELEASE);
}

bool
JpegNodeImp::toneMap(const std::shared_ptr<encode_frame>& pEncodeFrame) {
  if (pEncodeFrame->mpYUV_Main == nullptr ||
      pEncodeFrame->mpYUV_Thumbnail == nullptr) {
    MY_LOGE("toneMap src image is nullptr.");
    return false;
  }

  CustomToneMap pCustomeToneMap;

  std::future<void> asyncStatus;
  // Thumbnail tonemap
  auto thumbnailToneMap = [&]() -> void {
    pCustomeToneMap.toneMap(
      pEncodeFrame->mpYUV_Thumbnail,
      pEncodeFrame->mpThumbnailYuvWorkingBuffer);
  };
  asyncStatus = std::async(std::launch::async, thumbnailToneMap);

  // Main Yuv tonemap
  pCustomeToneMap.toneMap(
    pEncodeFrame->mpYUV_Main,
    pEncodeFrame->mpMainYuvWorkingBuffer);

  if (asyncStatus.valid()) {
    asyncStatus.wait();
  }

  // Dump YUV
  if (info.muDumpYuvBuffer) {
    dumpYUVBuffer(pEncodeFrame->mpFrame->getRequestNo(),
                  pEncodeFrame->mpFrame->getFrameNo(),
                  pEncodeFrame->mpMainYuvWorkingBuffer,
                  "ToneMapMainYuv");
    dumpYUVBuffer(pEncodeFrame->mpFrame->getRequestNo(),
                  pEncodeFrame->mpFrame->getFrameNo(),
                  pEncodeFrame->mpThumbnailYuvWorkingBuffer,
                  "ToneMapThumbnailYuv");
  }

  return true;
}

void
JpegNodeImp::encodeRecoveryMap(
  const std::shared_ptr<encode_frame>& pEncodeFrame) {
  CAM_TRACE_NAME("encodeRecoveryMap");

  jpegr_uncompressed_struct p010;
  jpegr_uncompressed_struct yuv420;
  ultrahdr_transfer_function transferFunction;

  // Setting P010 YUV
  p010.height = pEncodeFrame->mpYUV_Main->getImgSize().h;
  p010.width = pEncodeFrame->mpYUV_Main->getImgSize().w;
  p010.data = reinterpret_cast<void*>(
    pEncodeFrame->mpYUV_Main->getBufVA(0));
  mcam::Dataspace p010ColorSpace =
    static_cast<mcam::Dataspace>(pEncodeFrame->mpYUV_Main->getColorSpace());
  p010.colorGamut = mapColorGamut(p010ColorSpace);
  p010.chroma_data = reinterpret_cast<void*>(
    pEncodeFrame->mpYUV_Main->getBufVA(0) +
    pEncodeFrame->mpYUV_Main->getBufStridesInBytes(0) *
    ALIGN(p010.height, 16));
  p010.luma_stride = pEncodeFrame->mpYUV_Main->getBufStridesInPixel(0);
  p010.chroma_stride = p010.luma_stride;
  p010.fd = pEncodeFrame->mpYUV_Main->getFD(0);
  p010.size = pEncodeFrame->mpYUV_Main->getBufSizeInBytes(0) +
              pEncodeFrame->mpYUV_Main->getBufSizeInBytes(1);
  p010.pixelformat = ultrahdr_pixel_format::ULTRAHDR_PIXELFORMAT_NV12;

  // Setting YUV420
  yuv420.height = pEncodeFrame->mpMainYuvWorkingBuffer->getImgSize().h;
  yuv420.width = pEncodeFrame->mpMainYuvWorkingBuffer->getImgSize().w;
  yuv420.data = reinterpret_cast<void*>(
    pEncodeFrame->mpMainYuvWorkingBuffer->getBufVA(0));
  yuv420.colorGamut =
    ultrahdr_color_gamut::ULTRAHDR_COLORGAMUT_BT709;
  yuv420.chroma_data = reinterpret_cast<void*>(
    pEncodeFrame->mpMainYuvWorkingBuffer->getBufVA(0) +
    pEncodeFrame->mpMainYuvWorkingBuffer->getBufStridesInBytes(0) *
    ALIGN(yuv420.height, 16));
  yuv420.luma_stride =
    pEncodeFrame->mpMainYuvWorkingBuffer->getBufStridesInPixel(0);
  yuv420.chroma_stride = yuv420.luma_stride;
  yuv420.fd = pEncodeFrame->mpMainYuvWorkingBuffer->getFD(0);
  yuv420.size = pEncodeFrame->mpMainYuvWorkingBuffer->getBufSizeInBytes(0) +
              pEncodeFrame->mpMainYuvWorkingBuffer->getBufSizeInBytes(1);
  yuv420.pixelformat = ultrahdr_pixel_format::ULTRAHDR_PIXELFORMAT_NV12;

  // Setting TransferFunction
  MINT64 dynamicRangeProfile =
    pEncodeFrame->mpYUV_MainStreamInfo->getDynamicRangeProfile();
  if (dynamicRangeProfile ==
      MTK_REQUEST_AVAILABLE_DYNAMIC_RANGE_PROFILES_MAP_HLG10) {
    transferFunction = ultrahdr_transfer_function::ULTRAHDR_TF_HLG;
  } else if (dynamicRangeProfile ==
             MTK_REQUEST_AVAILABLE_DYNAMIC_RANGE_PROFILES_MAP_HDR10 ||
             dynamicRangeProfile ==
             MTK_REQUEST_AVAILABLE_DYNAMIC_RANGE_PROFILES_MAP_HDR10_PLUS) {
    transferFunction = ultrahdr_transfer_function::ULTRAHDR_TF_PQ;
  } else {
    transferFunction = mapTransferFunction(p010ColorSpace);
  }
  MY_LOGD("p010ColorSpace: %d, p010ColorGamut: %d, transferFunction: %d,"
    " p010FD: %d, yuv420FD: %d",
    static_cast<MINT32>(p010ColorSpace), p010.colorGamut, transferFunction,
    p010.fd, yuv420.fd);

  // Encode Recovery Map
  if (mInitJpegRCodecStatus.valid()) {
    mInitJpegRCodecStatus.wait();
  }
  auto res = mJpegRCodec->encodeJPEGR_pipeline(&p010, &yuv420, nullptr,
    transferFunction, nullptr);
  MY_LOGD("encodeRecoveryMap done");
}

void
JpegNodeImp::encodeJpegR(const std::shared_ptr<encode_frame>& pEncodeFrame) {
  CAM_TRACE_NAME("encodeJpegR");

  jpegr_compressed_struct jpeg;
  jpegr_compressed_struct jpegr;

  // Setting Jpeg
  jpeg.data = reinterpret_cast<void*>(
    pEncodeFrame->mpMainJpegWorkingBuffer->getBufVA(0));
  jpeg.length =
    pEncodeFrame->mpMainJpegWorkingBuffer->getBitstreamSize();
  jpeg.colorGamut =
    ultrahdr_color_gamut::ULTRAHDR_COLORGAMUT_BT709;

  // Setting JpegR
  // Shift 2 bytes for SOI
  jpegr.data = reinterpret_cast<void*>(
    pEncodeFrame->mpJpeg_Main->getBufVA(0) - JPEG_SOI_MARKER_SIZE);
  jpegr.length = 0;
  unsigned char tempInfo[JPEG_SOI_MARKER_SIZE];
  std::memcpy(&tempInfo, jpegr.data, JPEG_SOI_MARKER_SIZE);
  size_t mainOffset = pEncodeFrame->exif.getHeaderSize();
  jpegr.maxLength =
    pEncodeFrame->mpOutImgBufferHeap->getBufSizeInBytes(0) - mainOffset;

  // Encode JpegR
  auto res = mJpegRCodec->encodeJPEGR_pipeline(nullptr, nullptr, &jpeg,
    mediatek::ultrahdr::ULTRAHDR_TF_UNSPECIFIED, &jpegr);
  MY_LOGD("encodeJpegR done");

  pEncodeFrame->mpJpeg_Main->setBitstreamSize(jpegr.length -
    JPEG_SOI_MARKER_SIZE);
  std::memcpy(&jpegr.data, tempInfo, JPEG_SOI_MARKER_SIZE);

  // Dump Image
  if (info.muDumpJpegBuffer) {
    // Dump Jpeg
    char jpegFileName[256] = {0};
    int snpret = snprintf(jpegFileName, sizeof(jpegFileName),
      "/data/vendor/camera_dump/Jpeg_r%d_f%d_%dx%d_%d.jpg",
      pEncodeFrame->mpFrame->getRequestNo(),
      pEncodeFrame->mpFrame->getFrameNo(),
      pEncodeFrame->mpMainJpegWorkingBuffer->getImgSize().w,
      pEncodeFrame->mpMainJpegWorkingBuffer->getImgSize().h,
      pEncodeFrame->mpMainJpegWorkingBuffer->getFD(0));
    if (snpret < 0) {
      MY_LOGE("snprintf failed!");
    }
    pEncodeFrame->mpMainJpegWorkingBuffer->saveToFile(jpegFileName);

    // Dump JpegR
    char jpegRFileName[256] = {0};
    snpret = snprintf(jpegRFileName, sizeof(jpegRFileName),
      "/data/vendor/camera_dump/JpegR_r%d_f%d_%dx%d_%d.jpg",
      pEncodeFrame->mpFrame->getRequestNo(),
      pEncodeFrame->mpFrame->getFrameNo(),
      pEncodeFrame->mpJpeg_Main->getImgSize().w,
      pEncodeFrame->mpJpeg_Main->getImgSize().h,
      pEncodeFrame->mpJpeg_Main->getFD(0));
    if (snpret < 0) {
      MY_LOGE("snprintf failed!");
    }
    pEncodeFrame->mpJpeg_Main->saveToFile(jpegRFileName);
  }
}

ultrahdr_color_gamut
JpegNodeImp::mapColorGamut(mcam::Dataspace colorSpace) {
  ultrahdr_color_gamut colorGamut;
  switch (colorSpace & mcam::Dataspace::STANDARD_MASK) {
    case mcam::Dataspace::STANDARD_BT709:
      colorGamut =
        ultrahdr_color_gamut::ULTRAHDR_COLORGAMUT_BT709;
      break;
    case mcam::Dataspace::STANDARD_DCI_P3:
      colorGamut =
        ultrahdr_color_gamut::ULTRAHDR_COLORGAMUT_P3;
      break;
    case mcam::Dataspace::STANDARD_BT2020:
    case mcam::Dataspace::STANDARD_BT2020_CONSTANT_LUMINANCE:
      colorGamut =
        ultrahdr_color_gamut::ULTRAHDR_COLORGAMUT_BT2100;
      break;
    default:
      MY_LOGW("Unexpected color gamut: %d, use ULTRAHDR_COLORGAMUT_BT2100",
        colorSpace & mcam::Dataspace::STANDARD_MASK);
      colorGamut =
        ultrahdr_color_gamut::ULTRAHDR_COLORGAMUT_BT2100;
      break;
  }
  return colorGamut;
}

ultrahdr_transfer_function
JpegNodeImp::mapTransferFunction(mcam::Dataspace colorSpace) {
  ultrahdr_transfer_function transferFunc;
  switch (colorSpace & mcam::Dataspace::TRANSFER_MASK) {
    case mcam::Dataspace::TRANSFER_LINEAR:
      transferFunc =
        ultrahdr_transfer_function::ULTRAHDR_TF_LINEAR;
      break;
    case mcam::Dataspace::TRANSFER_HLG:
      transferFunc =
        ultrahdr_transfer_function::ULTRAHDR_TF_HLG;
      break;
    case mcam::Dataspace::TRANSFER_ST2084:
      transferFunc =
        ultrahdr_transfer_function::ULTRAHDR_TF_PQ;
      break;
    default:
      MY_LOGW("Unexpected trnasfer function: %d, use ULTRAHDR_TF_LINEAR",
        colorSpace & mcam::Dataspace::TRANSFER_MASK);
      transferFunc =
        ultrahdr_transfer_function::ULTRAHDR_TF_LINEAR;
      break;
  }
  return transferFunc;
}

};  // namespace v3
};  // namespace NSCam
