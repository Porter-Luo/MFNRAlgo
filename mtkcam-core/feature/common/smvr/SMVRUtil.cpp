/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2018. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */
#define LOG_TAG "SMVRUtil"
#include "mtkcam-interfaces/feature/smvr/SMVRUtil.h"
#include <mtkcam-android/utils/gralloc/IGrallocHelper.h>
#include <mtkcam-android/utils/gralloc/mtk_buffer_usage_defs.h>
#include <mtkcam-halif/utils/gralloc/1.x/IGrallocInfoProvider.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <cutils/properties.h>

#include <algorithm>
#include <memory>
#include <vector>

#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/utils/std/Log.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_UTILITY);


/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_LOGA("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_LOGF("[%s] " fmt, __FUNCTION__, ##arg)

#define CC_UNLIKELY(exp) (__builtin_expect(!!(exp), false))

#define CHECK_ERROR(_err_)                          \
  do {                                              \
    MERROR const err = (_err_);                     \
    if (CC_UNLIKELY(err != OK)) {                   \
      MY_LOGE("err:%d(%s)", err, ::strerror(-err)); \
      return err;                                   \
    }                                               \
  } while (0)

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {

/******************************************************************************
 *
 ******************************************************************************/
bool getSMVRBatchNum(
    const mcam::StreamConfiguration& requestedConfiguration,
    const IMetadata& staticInfo,
    int32_t& batchNum) {
  const MUINT32 operationMode =
      (const MUINT32)requestedConfiguration.operationMode;
  const IMetadata& sessionParams = requestedConfiguration.sessionParams;

  bool bEnableBatch = EANBLE_SMVR_BATCH == 1;
  MINT32 customP2BatchNum = 1;
  MINT32 p2IspBatchNum = 1;
  int isFromApMeta = 0;
  int logLevel = ::property_get_int32("vendor.debug.smvrb.loglevel", 0);
  //
  bool isSMVR = false;
  int32_t imgW = 0;
  int32_t imgH = 0;
  int32_t minFps = 0;
  int32_t maxFps = 0;
  int32_t p2BatchNum = 1;
  int32_t p1BatchNum = 1;
  //

  bool useSMVRV2 = !sessionParams.entryFor(
      MTK_SMVR_FEATURE_SMVR_V2_MODE).isEmpty();
  IMetadata::IEntry const& entry = useSMVRV2 ?
      sessionParams.entryFor(MTK_SMVR_FEATURE_SMVR_V2_MODE) :
      sessionParams.entryFor(MTK_SMVR_FEATURE_SMVR_MODE);
  int check_count = useSMVRV2 ? 3 : 2;

  if (logLevel >= 2) {
    auto metaName = useSMVRV2 ? "MTK_SMVR_FEATURE_SMVR_V2_MODE"
                              : "MTK_SMVR_FEATURE_SMVR_MODE";
    MY_LOGD(
        "SMVRBatch: chk sessionParams.count()=%d, %s: count: %d",
        sessionParams.count(), metaName, entry.count());
    const_cast<IMetadata&>(sessionParams).dump();
  }

  auto findStream = [&](const std::vector<mcam::Stream>& streams)
      -> mcam::Stream const* {
    // find suitable stream
    // video stream > preview stream > 1st stream
    mcam::Stream const *videoStream = nullptr;
    mcam::Stream const *previewStream = nullptr;
    mcam::Stream const *firstStream = nullptr;
    for (const auto& srcStream : requestedConfiguration.streams) {
      if (firstStream == nullptr &&
          srcStream.height != 0) {
        firstStream = &srcStream;
      }
      if (srcStream.usage & GRALLOC_USAGE_HW_VIDEO_ENCODER) {
        videoStream = &srcStream;
      } else if ((srcStream.width >= 1280 && srcStream.height >= 720) &&
                 (previewStream == nullptr ||
                  srcStream.height < previewStream->height)) {
        previewStream = &srcStream;
      }
      MY_LOGD("[extractSMVRBatchInfo] SMVR: vImageStreams[%d]=%ux%u, "
              "isVideo=%d", srcStream.id, srcStream.width, srcStream.height,
              (srcStream.usage & GRALLOC_USAGE_HW_VIDEO_ENCODER) ? 1 : 0);
    }
    if (videoStream) {
      return videoStream;
    } else if (previewStream) {
      MY_LOGW("[extractSMVRBatchInfo] SMVR: video stream is not found, "
              "using vImageStreams[%d]=%ux%u may not match sensor mode",
              previewStream->id,
              previewStream->width, previewStream->height);
      return previewStream;
    } else if (firstStream) {
      MY_LOGW("[extractSMVRBatchInfo] SMVR: preview/video stream is not found, "
              "using vImageStreams[%d]=%ux%u may not match sensor mode",
              firstStream->id,
              firstStream->width, firstStream->height);
      return firstStream;
    } else {
      MY_LOGF("[extractSMVRBatchInfo] SMVR: No suitable stream");
      return nullptr;
    }
  };

  if (bEnableBatch && operationMode == 1) {
    // get image w/h
    auto stream = findStream(requestedConfiguration.streams);
    imgW = stream->width;
    imgH = stream->height;
    // get MTK_CONTROL_AE_TARGET_FPS_RANGE
    IMetadata::IEntry fpsEntry =
        sessionParams.entryFor(MTK_CONTROL_AE_TARGET_FPS_RANGE);
    MINT32 fps = 0;
    if (fpsEntry.isEmpty()) {
      MY_LOGW("no MTK_CONTROL_AE_TARGET_FPS_RANGE");
    } else {
      fps = fpsEntry.itemAt(1, Type2Type<MINT32>());
    }

    auto entryHighSpeed = staticInfo.entryFor(
            MTK_CONTROL_AVAILABLE_HIGH_SPEED_VIDEO_CONFIGURATIONS);
    MINT32 iBurstNum = !entryHighSpeed.isEmpty() && entryHighSpeed.count() >= 5
                       ? entryHighSpeed.itemAt(4, Type2Type<int32_t>()) : 4;
    int previewFPS = (!entryHighSpeed.isEmpty() && entryHighSpeed.count() >= 5)
                      ? entryHighSpeed.itemAt(2, Type2Type<int32_t>()) : 30;
    if (!entryHighSpeed.isEmpty()) {
      for (size_t i = 0; i < entryHighSpeed.count(); i += 5) {
        if (imgW == entryHighSpeed.itemAt(i, Type2Type<int32_t>()) &&
            imgH == entryHighSpeed.itemAt(i + 1, Type2Type<int32_t>())&&
            fps == entryHighSpeed.itemAt(i + 3, Type2Type<int32_t>())) {
          previewFPS = entryHighSpeed.itemAt(i + 2, Type2Type<int32_t>());
          iBurstNum = entryHighSpeed.itemAt(i + 4, Type2Type<MINT32>());
          break;
        }
      }
    }
    minFps = previewFPS;
    maxFps = iBurstNum * previewFPS;
    p2BatchNum = iBurstNum;
    p1BatchNum = iBurstNum;
    isSMVR = true;
  } else if (!entry.isEmpty() && entry.count() >= check_count) {
    isFromApMeta = 1;

    // get image w/h
    auto stream = findStream(requestedConfiguration.streams);
    imgW = stream->width;
    imgH = stream->height;

    if (!entry.isEmpty() && entry.count() >= check_count) {
      minFps = useSMVRV2 ?
          entry.itemAt(0, Type2Type<MINT32>()) : 30;  // meta[0]: LminFps
      maxFps = useSMVRV2 ?
          entry.itemAt(1, Type2Type<MINT32>()) :  // meta[1]: LmaxFps
          entry.itemAt(0, Type2Type<MINT32>());   // meta[0]: LmaxFps
      customP2BatchNum = useSMVRV2 ?
          entry.itemAt(2, Type2Type<MINT32>()) :  // meta[2]: customP2BatchNum
          entry.itemAt(1, Type2Type<MINT32>());   // meta[1]: customP2BatchNum
    }
    maxFps = ::property_get_int32("vendor.debug.smvrb.maxFps", maxFps);
#define min(a, b) ((a) < (b) ? (a) : (b))
    // NOTE!! May need to check 4K size
    // remove ro.vendor.smvr.p2batch
    MUINT32 vOutSize = imgW * imgH;
    if (vOutSize <= 640 * 480) {  // vga
      p2IspBatchNum = ::property_get_int32("ro.vendor.smvr.p2batch.vga", 0);
    } else if (vOutSize <= 1280 * 736) {  // hd
      p2IspBatchNum = ::property_get_int32("ro.vendor.smvr.p2batch.hd", 0);
    } else if (vOutSize <= 1920 * 1088) {  // fhd
      p2IspBatchNum = ::property_get_int32("ro.vendor.smvr.p2batch.fhd", 0);
    }
    // use img format to notify gralloc extra
    p2IspBatchNum = (p2IspBatchNum > 1 || minFps == 0) ? p2IspBatchNum
                                                       : maxFps / minFps;
    // change p2IspBatchNum by debug adb if necessary
    p2IspBatchNum =
        ::property_get_int32("vendor.debug.smvrb.P2BatchNum", p2IspBatchNum);
    // final P2BatchNum
    p2BatchNum = min(p2IspBatchNum, customP2BatchNum);
#undef min

    // P1BatchNum
    p1BatchNum = (minFps == 0) ? p2IspBatchNum : maxFps / minFps;
    isSMVR = true;
  } else {
    MINT32 propSmvrBatchEnable =
        ::property_get_int32("vendor.debug.smvrb.enable", 0);
    if (propSmvrBatchEnable) {
      // get image w/h
      auto stream = findStream(requestedConfiguration.streams);
      imgW = stream->width;
      imgH = stream->height;

      maxFps = ::property_get_int32("vendor.debug.smvrb.maxFps", maxFps);

      p2BatchNum = ::property_get_int32("vendor.debug.smvrb.P2BatchNum", 1);
      p1BatchNum = ::property_get_int32("vendor.debug.smvrb.P1BatchNum", 1);
      isSMVR = true;
    }
  }

  if (isSMVR) {
    batchNum = p2BatchNum;
    MY_LOGD(
        "SMVRBatch: isFromApMeta=%d, vOutImg=%dx%d, meta-info(minFps=%d, "
        "maxFps=%d, customP2BatchNum=%d), p2IspBatchNum=%d, "
        "final-P2BatchNum=%d, p1BatchNum=%d, opMode=%d, logLevel=%d",
        isFromApMeta, imgW, imgH, minFps, maxFps, customP2BatchNum,
        p2IspBatchNum, p2BatchNum, p1BatchNum, operationMode, logLevel);
  } else {
    MY_LOGD("SMVRBatch: no need");
  }
  return isSMVR;
}

}  // namespace NSCam
