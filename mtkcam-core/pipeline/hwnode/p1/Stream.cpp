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

#include <memory>
#include <unordered_map>
//
#include "./include/P1NodeImp.h"
#include "./include/Stream.h"
#include "./include/P1ImageStreamInfo.h"
#include "./include/P1Utility.h"
#include "./include/Frame.h"


namespace NSCam {
namespace v3 {
namespace pipeline {
namespace NSP1Node {

Stream::Stream(StreamId_T streamId,
               STREAM_IMG img_type,
               const std::shared_ptr<P1ImageStreamInfo>& streamInfo,
               std::weak_ptr<P1NodeImp>& p1,
               std::shared_ptr<IPipelineFrame>& frame,
               const std::weak_ptr<Frame>& wpFrame)
    : mpImgStreamBuffer(nullptr),
      mpImageStreamInfo(streamInfo),
      mStreamId(streamId),
      mwp1_helper(p1),
      mpframe(frame),
      mImg_type(img_type),
      mwpFrame(wpFrame),
      mStreamHandler(streamId, streamInfo, p1, frame, wpFrame),
      mClassName(__FUNCTION__) {}

int32_t Stream::init() {
  return mStreamHandler.init();
}

int32_t Stream::acquire() {
  return mStreamHandler.acquireBuffer();
}

int32_t Stream::updateSetting(IMetadata* appMeta,
                              std::unordered_map<StreamId_T, MRect>& cropTbl) {
  if (unlikely(appMeta == nullptr)) {
    MY_LOGE("input app metadata is nullptr");
    return -EINVAL;
  }
  auto sp1_helper = mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1NodeImp instance is expired!");
    return -EINVAL;
  }
  auto pFrame = mwpFrame.lock();
  if (pFrame == nullptr) {
    MY_LOGE("Frame instance is expired!");
    return -EINVAL;
  }
  auto& sensorSize = pFrame->mpFrameJob->mTargetSensorSize;
  mvImgSetting.resize(mStreamHandler.getBufferCount());
  for (size_t i = 0; i < mvImgSetting.size(); i++) {
    std::shared_ptr<mcam::IImageBuffer> buf = nullptr;
    auto ret = mStreamHandler.getImageBuffer(i, buf);
    if (unlikely(ret != 0)) {
      MY_LOGE("getImageBuffer failed");
      return -ENOMEM;
    }
    if (mImg_type == STREAM_IMG::OUT_OPAQUE) {
      /*FIXME: Stride/Length depends on hw limitation*/
      buf->unlockBuf(sp1_helper->getNodeName());
      if (0 != OpaqueReprocUtil::setOpaqueInfoToHeap(
                   buf->getImageBufferHeap(), sensorSize,
                   eImgFmt_BAYER10,
                   (sensorSize.w * 10 >> 3),
                   (sensorSize.w * 10 >> 3) *
                       sensorSize.h)) {
        MY_LOGE("OUT_OPAQUE setOpaqueInfoToHeap fail");
      } else {
        auto ret = buf->lockBuf(sp1_helper->getNodeName(),
                                mStreamHandler.getStreamUsage());
        if (unlikely(ret == MFALSE)) {
          MY_LOGE("lockBuf failed");
          return -EINVAL;
        }
      }
    }
    if (mImg_type == STREAM_IMG::OUT_OPAQUE ||
        mImg_type == STREAM_IMG::IN_OPAQUE) {
      buf->unlockBuf(sp1_helper->getNodeName());
      if (0 != OpaqueReprocUtil::getImageBufferFromHeap(
                   buf->getImageBufferHeap(), buf)) {
        MY_LOGE("Cannot get ImageBuffer from opaque ImageBufferHeap");
      } else {
        auto ret = buf->lockBuf(sp1_helper->getNodeName(),
                                mStreamHandler.getStreamUsage());
        if (unlikely(ret == MFALSE)) {
          MY_LOGE("lockBuf failed");
          return -EINVAL;
        }
      }
    }
    // initialize
    mvImgSetting[i].buf = buf.get();
    mvImgSetting[i].dst_size = buf->getImgSize();
    mvImgSetting[i].crop = MRect(MPoint(0, 0), buf->getImgSize());
    mvImgSetting[i].type = mImg_type;
    mvImgSetting[i].sub_idx = i;
    mvImgSetting[i].use_case = getStreamUseCase();
    // overwrite sub_idx for hdr multi-raw stream
    switch (mvImgSetting[i].use_case) {
      case MTK_SCALER_AVAILABLE_STREAM_USE_CASES_CORE_COMMON_NE:
        mvImgSetting[i].sub_idx = 0;
        break;
      case MTK_SCALER_AVAILABLE_STREAM_USE_CASES_CORE_COMMON_ME:
        if (pFrame->mValidExpNum == 3)
          mvImgSetting[i].sub_idx = 1;
        break;
      case MTK_SCALER_AVAILABLE_STREAM_USE_CASES_CORE_COMMON_SE:
        if (pFrame->mValidExpNum == 2)
          mvImgSetting[i].sub_idx = 1;
        else if (pFrame->mValidExpNum == 3)
          mvImgSetting[i].sub_idx = 2;
        break;
      default:
        break;
    }
    bool isExternalIsp = sp1_helper->mIsExternalIsp;
    // [TWA] for app raw out case
    if (StreamIdUtils::getP1DMAPort(mStreamId) == 0) {
      MY_LOGW("[TempWA] %#" PRIx64 " getP1DMAPort return 0,"
                  "maybe it is app full raw case", mStreamId);
      mvImgSetting[i].node_id =
        NSCam::camsys::p1dma::mapStreamPort(isExternalIsp ?
        NSCam::camsys::p1dma::SV_IMGO_1 : NSCam::camsys::p1dma::FULL_RAW);
    } else {
      mvImgSetting[i].node_id = NSCam::camsys::p1dma::mapStreamPort(
                            StreamIdUtils::getP1DMAPort(mStreamId));
    }
    mMeta_setting.activeArray = sp1_helper->mActiveArray;
    mMeta_setting.sensorSize = sensorSize;
    mMeta_setting.useCropSource = CROP_SOURCE_IMG_SIZE;
    mMeta_setting.rectImgSize = MRect(MPoint(0, 0), buf->getImgSize());
    mStreamHandler.updateSetting(appMeta, cropTbl,
                                  mvImgSetting[i], mMeta_setting);
  }
  return 0;
}

int32_t Stream::release() {
  auto sp1_helper = mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1NodeImp instance is expired!");
    return -EINVAL;
  }
  for (size_t i = 0; i < getImgSettingSize(); i++) {
    mStreamHandler.putImageBuffer(i);
  }
  return mStreamHandler.releaseBuffer();
}

int32_t Stream::uninit() {
  return mStreamHandler.uninit();
}

int32_t Stream::updateStatus(MBOOL bSucess) {
  mStreamHandler.setStatus((bSucess) ? IStreamHandler::STATUS::SUCCESS
                                      : IStreamHandler::STATUS::FAILED);
  return 0;
}

ImageSetting& Stream::getImgSetting(MINT32 index) {
  return mvImgSetting[index];
}

int32_t Stream::getImgSettingSize() {
  return mvImgSetting.size();
}

int64_t Stream::getStreamUseCase() {
  return mStreamHandler.getStreamUseCase();
}

void dumpCropSetting(MINT32 frmNo, MINT32 ReqNo,
        const std::unordered_map<StreamId_T, Meta_setting*>& vMetaSetting) {
  std::ostringstream oss;
  oss << "F:" << frmNo << " R:" << ReqNo;
  for (auto const& [streamId, meta_setting] : vMetaSetting) {
    oss << "|streamId:" << std::hex << std::showbase << streamId << std::dec;
    switch (meta_setting->useCropSource) {
      case CROP_SOURCE::CROP_SOURCE_IMG_SIZE:
        oss << ",source:ImageBufferSize(" << meta_setting->rectImgSize.p.x
            << "," << meta_setting->rectImgSize.p.y << ","
            << meta_setting->rectImgSize.s.w << "x"
            << meta_setting->rectImgSize.s.h << ")";
        break;
      case CROP_SOURCE::CROP_SOURCE_ACT_ARRY:
        oss << ",source:ActiveArray(" << meta_setting->activeArray.p.x
            << "," << meta_setting->activeArray.p.y << ","
            << meta_setting->activeArray.s.w << "x"
            << meta_setting->activeArray.s.h << ")";
        break;
      case CROP_SOURCE::CROP_SOURCE_APP_META:
        oss << ",source:AppScalarCrop(" << meta_setting->rectScalerCrop.p.x
            << "," << meta_setting->rectScalerCrop.p.y << ","
            << meta_setting->rectScalerCrop.s.w << "x"
            << meta_setting->rectScalerCrop.s.h << "),afterTransform("
            << meta_setting->rectScalerCropAfterTransform.p.x << ","
            << meta_setting->rectScalerCropAfterTransform.p.y << ","
            << meta_setting->rectScalerCropAfterTransform.s.w << "x"
            << meta_setting->rectScalerCropAfterTransform.s.h << ")";
        break;
      case CROP_SOURCE::CROP_SOURCE_HAL_META:
        oss << ",source:HalMeta(" << meta_setting->rectHalCrop.p.x
            << "," << meta_setting->rectHalCrop.p.y << ","
            << meta_setting->rectHalCrop.s.w << "x"
            << meta_setting->rectHalCrop.s.h << ")";
        break;
      default:  // CROP_SOURCE_NONE
        break;
    }
  }
  MY_LOGD("%s", oss.str().c_str());
}

};  // namespace NSP1Node
};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam
