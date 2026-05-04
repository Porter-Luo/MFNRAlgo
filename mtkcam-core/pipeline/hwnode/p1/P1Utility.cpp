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

#define LOG_TAG "MtkCam/P1NodeImp"

#include "./include/P1Utility.h"
//
#include <algorithm>
#include <memory>
#include <unordered_map>
#include <utility>
//
#include "./include/P1NodeImp.h"
#include "./include/Stream.h"
#include "./include/P1ImageStreamInfo.h"
#include "./include/Frame.h"
#include "mtkcam-interfaces/utils/hw/HwTransform.h"


using NSCam::camsys::p1dma::getNodeIdName;

namespace NSCam {
namespace v3 {
namespace pipeline {
namespace NSP1Node {

FrameImageStreamHandler::FrameImageStreamHandler(
    StreamId_T streamId,
    const std::shared_ptr<P1ImageStreamInfo>& pStreamInfo,
    std::weak_ptr<P1NodeImp>& p1,
    std::shared_ptr<IPipelineFrame>& frame,
    const std::weak_ptr<Frame>& wpFrame)
    : mStreamId(streamId),
      mpImageStreamInfo(pStreamInfo),
      mpframe(frame),
      mwp1_helper(p1),
      mStatus(STATUS::INIT),
      mpImageStreamBuffer(nullptr),
      mpImageBufferHeap(nullptr),
      mwpFrame(wpFrame),
      mClassName(__FUNCTION__),
      mIsAcquired(false) {
  auto sp1_helper = mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1NodeImp instance is expired!");
    return;
  }
  mLogLevel = sp1_helper->mLogLevel;
}

int32_t FrameImageStreamHandler::init() {
  auto& rStreamBufferSet = mpframe->getStreamBufferSet();
  auto sp1_helper = mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1NodeImp instance is expired!");
    return -EINVAL;
  }
  FUNCTION_TRACE_F_BEGIN("ensureImageBufferAvailable(%s)",
                         mpImageStreamInfo->getStreamName());
  auto err = sp1_helper->ensureImageBufferAvailable_(
      mpframe->getFrameNo(), mStreamId, rStreamBufferSet, mpImageStreamBuffer);

  if (unlikely(err != 0)) {
    MY_LOGE("acquire streamBuffer(%#" PRIx64 ") failed", mStreamId);
    return -EINVAL;
  }
  FUNCTION_TRACE_F_END();

  mpImageBufferHeap =
      mpImageStreamBuffer->tryWriteLock(sp1_helper->getNodeName());
  if (unlikely(mpImageBufferHeap == nullptr)) {
    MY_LOGE("acquire imagebuffer heap(%#" PRIx64 ") failed", mStreamId);
    return -EINVAL;
  }
  mIsAcquired = true;

  return 0;
}

int32_t FrameImageStreamHandler::acquireBuffer() {
  if (mpImageBufferHeap == nullptr) {
    MY_LOGE("mpImageBufferHeap is nullptr");
    return -EINVAL;
  }
  if (mpImageBufferHeap->getImgFormat() == eImgFmt_BLOB) {
    const ImageBufferInfo& info = mpImageStreamInfo->getImageBufferInfo();
    auto vImageBuffers = mpImageBufferHeap->createImageBuffers_FromBlobHeap(
        info, LOG_TAG, MTRUE);
    mvImageBuffer.reserve(vImageBuffers.size());
    for (auto& pBuf : vImageBuffers) {
      mvImageBuffer.emplace_back(std::move(pBuf), false);
    }
  } else {
    auto reqImgFormat = mpImageStreamInfo->getImgFormat();
    mcam::ImgBufCreator creator(reqImgFormat);
    auto pImageBuffer = mpImageBufferHeap->createImageBuffer(&creator);
    if (unlikely(pImageBuffer == nullptr)) {
      MY_LOGE("create image buffer(%#" PRIx64 ") failed!", mStreamId);
    }
    mvImageBuffer.emplace_back(std::move(pImageBuffer), false);
  }
  return 0;
}

/*
    if BatchNum == 1, the idx would only be 0

*/
int32_t FrameImageStreamHandler::getImageBuffer(
    MINT8 const idx,
    std::shared_ptr<mcam::IImageBuffer>& rImgBuf) {
  auto sp1_helper = mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1NodeImp instance is expired!");
    return -EINVAL;
  }
  auto groupUsage = getStreamUsage();
  rImgBuf = mvImageBuffer[idx].first;
  if (unlikely(rImgBuf == nullptr)) {
    MY_LOGE("rImgBufer is nullptr");
    return -EINVAL;
  }
  if (INdd* ins = INdd::getInstance(); sp1_helper->mDebugScanLineMask != 0
      || sp1_helper->mDumpEn != 0 || (ins != nullptr && ins->is_enable_ndd())) {
    groupUsage |= mcam::eBUFFER_USAGE_SW_WRITE_OFTEN
      | mcam::eBUFFER_USAGE_SW_READ_OFTEN;
  }
  if (!mvImageBuffer[idx].second) {
    auto ret = rImgBuf->lockBuf(sp1_helper->getNodeName(), groupUsage);
    if (unlikely(ret == MFALSE)) {
      MY_LOGE("lockBuf failed");
      return -EINVAL;
    }
    mvImageBuffer[idx].second = true;
  }
  return 0;
}

int32_t FrameImageStreamHandler::updateSetting(
                            IMetadata* appMeta,
                            std::unordered_map<StreamId_T, MRect>& cropTbl,
                            ImageSetting& setting,
                            Meta_setting& meta_setting) {
  // ~~~~~~~~~~~~~~~~~~~~~~~~~~  lambda function  ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
  auto bNeedCrop = [&setting]() -> bool {
      return setting.type == STREAM_IMG::OUT_YUV
      || setting.type == STREAM_IMG::OUT_ME
      || setting.type == STREAM_IMG::OUT_DRZB2N;
  };
  // ~~~~~~~~~~~~~~~~~~~~~~~~~~  lambda function  ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
  /*****************************************************************************
   *  [DstSize Overwrite Rule]
   *      All stream: Using ImageBuffer Size
   *
   *  [Crop Overwrite Rule]
   *      For Streams in needCrop:
   *          halMeta Tag (MTK_P1NODE_CONTROL_SENSOR_CROP_REGION) >
   *          appMeta Tag (MTK_SCALER_CROP_REGION) >
   *          active array size >
   *          ImageBuffer size
   *      Other Streams: Using ImageBuffer Size
   ****************************************************************************/

  if (bNeedCrop()) {
      // default active array size
      MRect appCrop = {MPoint(0, 0), meta_setting.activeArray.size()};
      meta_setting.useCropSource = CROP_SOURCE_ACT_ARRY;
      // overwritre with appMeta
      if (tryGetMetadata<MRect>(appMeta, MTK_SCALER_CROP_REGION, appCrop)) {
          P1_DETAIL_LOGD(mLogLevel, "has MetaScalerCrop (%d,%d, %dx%d)",
                  appCrop.p.x, appCrop.p.y, appCrop.s.w, appCrop.s.h);
          meta_setting.hasMetaScalerCrop = MTRUE;
          meta_setting.rectScalerCrop = appCrop;
          meta_setting.useCropSource = CROP_SOURCE_APP_META;
      }
      // overwrite with halMeta
      MBOOL bUseAppAndTransform = MTRUE;
      auto it = cropTbl.find(mStreamId);
      if (it != cropTbl.end()) {  // find
          setting.crop = it->second;
          bUseAppAndTransform = MFALSE;
          meta_setting.useCropSource = CROP_SOURCE_HAL_META;
          meta_setting.rectHalCrop = it->second;
      }
      if (bUseAppAndTransform) {
        if (auto sp1_helper = mwp1_helper.lock(); sp1_helper != nullptr
            && sp1_helper->mbNormalSeamlessConfig) {
          if (auto pFrame = mwpFrame.lock()) {
            NSCamHW::HwMatrix active2SensorMatrix;
            sp1_helper->getActive2SensorTransformMatrix(
              pFrame->mpFrameJob->mSensorMode, active2SensorMatrix);
            active2SensorMatrix.transform(appCrop, setting.crop);
            MY_LOGD("use hardware transform, F:%d R:%d stream:%s "
                "appCrop:(%d,%d,%dx%d) settingCrop:(%d,%d,%dx%d)",
                pFrame->mpFrame->getFrameNo(), pFrame->mpFrame->getRequestNo(),
                TO_STREAM_IMG_STR(setting.type),
                appCrop.p.x, appCrop.p.y, appCrop.s.w, appCrop.s.h,
                setting.crop.p.x, setting.crop.p.y,
                setting.crop.s.w, setting.crop.s.h);
          } else {
            MY_LOGE("frame expired");
          }
        } else {
          simpleTransform tranActive2Sensor = simpleTransform(MPoint(0, 0),
              meta_setting.activeArray.size(), meta_setting.sensorSize);
          setting.crop.p = transform(tranActive2Sensor, appCrop.leftTop());
          setting.crop.s = transform(tranActive2Sensor, appCrop.size());
        }
        meta_setting.rectScalerCropAfterTransform = setting.crop;
      }
  }
  auto sp1_helper = mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1NodeImp instance is expired!");
    return -EINVAL;
  }
  if (!sp1_helper->mIsExternalIsp
      || setting.node_id != camsys::p1dma::mapStreamPort(
        camsys::p1dma::SV_IMGO_1)) {
    validateStream(setting, meta_setting, setting.type);
  }
  return 0;
}

int32_t FrameImageStreamHandler::getStreamUsage() {
  return mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE;
}

int64_t FrameImageStreamHandler::getStreamUseCase() {
  return mpImageStreamInfo->getStreamUseCase();
}

MVOID
FrameImageStreamHandler::validateStream(ImageSetting& setting,
                                        Meta_setting& meta_setting,
                                        STREAM_IMG imgType) {
  auto sp1_helper = mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1NodeImp instance is expired!");
    return;
  }
  auto pFrame = mwpFrame.lock();
  if (pFrame == nullptr) {
    MY_LOGE("Frame instance is expired!");
    return;
  }
  auto& sensorSize = pFrame->mpFrameJob->mTargetSensorSize;
  auto& validExp = pFrame->mValidExpNum;
  auto& maxExpNum = sp1_helper->mMaxVhdrExpNum;
  const auto hdrUsage =
                      MTK_SCALER_AVAILABLE_STREAM_USE_CASES_CORE_COMMON_NE |
                      MTK_SCALER_AVAILABLE_STREAM_USE_CASES_CORE_COMMON_ME |
                      MTK_SCALER_AVAILABLE_STREAM_USE_CASES_CORE_COMMON_SE;
  bool dumpEn = false;
  auto dumpCrop = [&]() -> void {
    std::unordered_map<StreamId_T, Meta_setting*> vMetaSetting;
    vMetaSetting[mStreamId] = &meta_setting;
    dumpCropSetting(mpframe->getFrameNo(), mpframe->getRequestNo(),
                    vMetaSetting);
  };
  if (setting.dst_size.w > setting.crop.s.w) {
    MY_LOGE("[%s|%s|%#" PRIx64 "]cannot upscale DstW(%d) > SrcW(%d)",
            getNodeIdName(StreamIdUtils::getP1DMAPort(mStreamId)),
            TO_STREAM_IMG_STR(imgType), mStreamId, setting.dst_size.w,
            setting.crop.s.w);
    dumpEn = true;
  }
  if (setting.dst_size.h > setting.crop.s.h) {
    MY_LOGE("[%s|%s|%#" PRIx64 "]cannot upscale DstH(%d) > SrcH(%d)",
            getNodeIdName(StreamIdUtils::getP1DMAPort(mStreamId)),
            TO_STREAM_IMG_STR(imgType), mStreamId, setting.dst_size.h,
            setting.crop.s.h);
    dumpEn = true;
  }
  if (setting.crop.p.x + setting.crop.s.w > sensorSize.w) {
    MY_LOGE("[%s|%s|%#" PRIx64 "]originX(%d) + cropW(%d) > sensorW(%d))",
            getNodeIdName(StreamIdUtils::getP1DMAPort(mStreamId)),
            TO_STREAM_IMG_STR(imgType), mStreamId,
            setting.crop.p.x, setting.crop.s.w,
            sensorSize.w);
    dumpEn = true;
  }
  if (setting.crop.p.y + setting.crop.s.h > sensorSize.h) {
    MY_LOGE("[%s|%s|%#" PRIx64 "]originY(%d) + cropH(%d) > sensorH(%d))",
            getNodeIdName(StreamIdUtils::getP1DMAPort(mStreamId)),
            TO_STREAM_IMG_STR(imgType), mStreamId,
            setting.crop.p.y, setting.crop.s.h,
            sensorSize.h);
    dumpEn = true;
  }
  if (setting.crop.p.x < 0 || setting.crop.p.y < 0) {
    MY_LOGE("[%s|%s|%#" PRIx64 "]originX(%d) or originY(%d) < 0)",
            getNodeIdName(StreamIdUtils::getP1DMAPort(mStreamId)),
            TO_STREAM_IMG_STR(imgType), mStreamId,
            setting.crop.p.x, setting.crop.p.y);
    dumpEn = true;
  }
  if (/* assert 0exp with hdr usage */
      (validExp == 0 && (setting.use_case & hdrUsage)) ||
      /* assert 1exp with SE,ME usage */
      (validExp == 1 && (setting.use_case ==
       MTK_SCALER_AVAILABLE_STREAM_USE_CASES_CORE_COMMON_SE ||
                         setting.use_case ==
       MTK_SCALER_AVAILABLE_STREAM_USE_CASES_CORE_COMMON_ME)) ||
      /* assert 2exp with ME usage */
      (validExp == 2 && (setting.use_case ==
       MTK_SCALER_AVAILABLE_STREAM_USE_CASES_CORE_COMMON_ME))) {
    MY_LOGE("mismatch validExp(%d) & stream use case(%#" PRIx64 "), "
            "maxExpNum(%d)", validExp, setting.use_case, maxExpNum);
    sp1_helper->triggerP1db(DB_MW_INVALID_OPERATION_USE_CASE);
  }
  if (dumpEn) {
    dumpCrop();
    sp1_helper->triggerP1db(DB_MW_INVALID_OPERATION_CROP);
  }
}

int32_t FrameImageStreamHandler::putImageBuffer(MINT8 const idx) {
  if (mvImageBuffer.size() > idx && mvImageBuffer[idx].second) {
    auto imageBuffer = mvImageBuffer[idx].first;
    auto sp1_helper = mwp1_helper.lock();
    if (unlikely(sp1_helper == nullptr)) {
      MY_LOGE("P1NodeImp instance is expired!");
      return -EINVAL;
    }
    imageBuffer->unlockBuf(sp1_helper->getNodeName());
    mvImageBuffer[idx].second = false;
  }
  return 0;
}

int32_t FrameImageStreamHandler::releaseBuffer() {
  auto sp1_helper = mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1NodeImp instance is expired!");
    return -EINVAL;
  }
  if (!mIsAcquired) {
    if (unlikely(init() != 0))
      MY_LOGW("failed to acquire buffer after drop or flush, "
              "which results in missing of marking error buffer");
  }
  if (likely(mIsAcquired)) {
    mpImageStreamBuffer->markStatus((mStatus == STATUS::FAILED)
                                        ? STREAM_BUFFER_STATUS::WRITE_ERROR
                                        : STREAM_BUFFER_STATUS::WRITE_OK);
    mpImageStreamBuffer->unlock(sp1_helper->getNodeName(), mpImageBufferHeap);
    mIsAcquired = false;
  }
  auto& rStreamBufferSet = mpframe->getStreamBufferSet();
  MUINT32 uStatus =
      (IUsersManager::UserStatus::RELEASE | IUsersManager::UserStatus::USED);
  rStreamBufferSet.markUserStatus(mStreamId, sp1_helper->getNodeId(), uStatus);
  return 0;
}

int32_t FrameImageStreamHandler::uninit() {
  mvImageBuffer.clear();
  return 0;
}

void FrameImageStreamHandler::setStatus(STATUS status) {
  mStatus = status;
}

int32_t FrameImageStreamHandler::getBufferCount() {
  return mvImageBuffer.size();
}

};  // namespace NSP1Node
};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam
