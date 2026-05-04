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

#define LOG_TAG "MtkCam/CoreDeviecEISImp"

#include "coredev/CoreDeviceEISImpl.h"

#include <nvbuf_util.h>
#include <sys/prctl.h>
#include <camera_custom_nvram.h>

#include <cstdio>
#include <ctime>
#include <memory>
#include <unordered_map>
#include <utility>
#include <vector>
#include <string>
#include <algorithm>

#include "eis/MtkEis_CalibrationData.h"
#include "hal/inc/camera_custom_eis.h"
#include "mtkcam-interfaces/feature/eis/EisInfo.h"
#include "mtkcam-interfaces/feature/eis/eis_hal_mgr.h"
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/pipeline/hwnode/StreamId.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/Profile.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h"
#include "mtkcam-interfaces/utils/exif/StdExif.h"
#include "mtkcam-core/utils/SImager/ISImager.h"
#include "WarpMapResizer.h"

// Dump naming rule
// for sensor
using NSCam::StreamId_T;
using NSCam::Utils::SENSOR_TYPE_GYRO;
using std::shared_ptr;
using NSCam::MSize;
using NSCam::MRect;

namespace NSCam {
namespace v3 {
namespace CoreDev {
namespace model {

/******************************************************************************
 *
 ******************************************************************************/
#define PROPERTY_VALUE_MAX 128
#define GYRO_INTERVAL 5
#define WMAP_WIDTH 33
#define WMAP_HEIGHT 19
#define EIS50_ALGOMODE 7
#define EIS50_QUEUE_SIZE 25
#define FLUSH_BATCH_NUM 5

#define MAIN_SENSOR_ID 0
#define FRONT_SENSOR_ID 1
#define ULTRAWIDE_SENSOR_ID 2
#define TELE_SENSOR_ID 3
#define EIS_DUMP_FOLDER_PATH "/data/vendor/camera_dump/eis"

#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)

#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
            do {                        \
              if ((cond)) {             \
                MY_LOGE(__VA_ARGS__);   \
              }                         \
            } while (0)
#define MY_LOGF_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGF(__VA_ARGS__);   \
    }                         \
  } while (0)

#define IF_COND_RETURN_VALUE(cond, ret) \
        if (cond) {                           \
          MY_LOGE("Check fail!");             \
          return ret;                         \
        }

#define IF_COND_RETURN(cond) \
        if (cond) {                \
          MY_LOGE("Check fail!");  \
          return;                  \
        }

CAM_ULOG_DECLARE_MODULE_ID(_MOD_P2_INTEGRITY);

#define CORE_EIS_NAME "CoreEis"
#define Core_OK 0
#define Core_Fail -1
#define ALLOC_BUFFER_NUM 3

std::mutex JpegEncodeThread::sSingletonLock;
std::weak_ptr<JpegEncodeThread> JpegEncodeThread::sEncoder;
static inline MUINT32 _align16(MUINT32 x) {
  const MUINT32 MCU_ALIGN_LENGTH = 16;
  return (((x) + (MCU_ALIGN_LENGTH - 1)) / MCU_ALIGN_LENGTH) * MCU_ALIGN_LENGTH;
}

bool CoreDeviceEISImpl::Meta2CropAndDstSize(
    const IMetadata::IEntry& entry,
    std::unordered_map<StreamId_T, std::pair<MRect, MSize>>& tbl) {
  if (!entry.isEmpty()) {
    for (auto i = 0; i < entry.count(); i += 7) {
      NSCam::StreamId_T streamId =
          static_cast<NSCam::StreamId_T>(entry.itemAt(i, Type2Type<MINT64>()));
      std::vector<MINT64> v;
      for (auto j = i + 1; j < i + 7; ++j) {
        v.push_back(entry.itemAt(j, Type2Type<MINT64>()));
        if (mDebugDump > 0) {
          MY_LOGD("Meta2CropAndDstSize push %" PRId64 "",
                  entry.itemAt(j, Type2Type<MINT64>()));
        }
      }
      MRect r(MPoint(v[0], v[1]), MSize(v[2], v[3]));
      MSize s(v[4], v[5]);
      tbl[streamId] = std::make_pair(r, s);
    }
  } else {
    // MY_LOGE("entry is empty");
    return false;
  }
  return true;
}

static MVOID getEISRatio(float& widthRatio,
                         float& heightRatio,
                         const MSize inputSize,
                         const MSize outputSize,
                         const float factor) {
  MSizeF inSize(inputSize.w, inputSize.h);
  MSizeF outSize(outputSize.w, outputSize.h);
  float tolerance = 1.05;
  if (inSize.w <= 0 || inSize.h <= 0 || outSize.w <= 0 || outSize.h <= 0 ||
      factor <= 0) {
    MY_LOGW("Invalid value (%f,%f,%f,%f,%f)", inSize.w, inSize.h, outSize.w,
            outSize.h, factor);
    return;
  }
  MBOOL isWideIn = (inSize.h / inSize.w) < (9.0 / 16) * tolerance;
  MBOOL isWideOut = (outSize.h / outSize.w) < (9.0 / 16) * tolerance;
  float ratio = 100 / factor;
  MSizeF warpOutSize;
  MBOOL movieMode = isWideIn && isWideOut && ((outSize.h / outSize.w) < 0.5);

  // Different ratio between in/out
  if ((isWideIn != isWideOut) || movieMode) {
    if ((inSize.w / inSize.h) >= (outSize.w / outSize.h)) {
      warpOutSize.w = (inSize.h * ratio / (outSize.h / outSize.w)) * tolerance;
      warpOutSize.h = inSize.h * ratio;
    } else {
      warpOutSize.w = inSize.w * ratio;
      warpOutSize.h = (inSize.w * ratio / (outSize.w / outSize.h)) * tolerance;
    }
  } else {
    warpOutSize.w = inSize.w * ratio;
    warpOutSize.h = inSize.h * ratio;
  }

  widthRatio = warpOutSize.w / inputSize.w;
  heightRatio = warpOutSize.h / inputSize.h;
}

static MBOOL getAfData(EIS_AF_DATA& afData,
    const IMetadata* halIn) {
  NSCam::IMetadata::Memory afOutput;
  if (!IMetadata::getEntry<IMetadata::Memory>(halIn,
          MTK_3A_AF_PERFRAME_RESULT, afOutput)) {
    // MY_LOGE("cannot get AF_PERFRAME_RESULT");
    return false;
  }

  const mtk::hal3a::mtk_hal3a_af_info *afInfo =
      reinterpret_cast<const mtk::hal3a::mtk_hal3a_af_info *>(
          afOutput.array());
  if (!afInfo) {
    MY_LOGE("Cannot cast mtk_hal3a_af_info pointer");
    return false;
  }

  if ((afInfo->focus_range_max - afInfo->focus_range_min) != 0) {
    afData.afPos =
      static_cast<float>(afInfo->ref_cur_dac - afInfo->focus_range_min) /
        (afInfo->focus_range_max - afInfo->focus_range_min);
  }
  if ((afInfo->zoom_range_max - afInfo->zoom_range_min) != 0) {
    afData.ozPos =
      static_cast<float>(afInfo->zoom_position - afInfo->zoom_range_min) /
        (afInfo->zoom_range_max - afInfo->zoom_range_min);
  }

  // TRACE_FUNC("getAfPosition AF(%d,%d,%d) OZ(%d,%d,%d) result:(%f,%f)",
  //  afInfo->ref_cur_dac, afInfo->focus_range_max, afInfo->focus_range_min,
  //  afInfo->zoom_position, afInfo->zoom_range_max, afInfo->zoom_range_min,
  //  afData.afPos, afData.ozPos);

  return true;
}

CoreDeviceEISImpl::CoreDeviceEISImpl(int32_t id) : mId(id) {
  MY_LOGI("Create CoreDeviceEISImpl: %d", mId);
}

CoreDeviceEISImpl::~CoreDeviceEISImpl() {
  MY_LOGD("CoreDeviceEISImpl -");
}

MERROR CoreDeviceEISImpl::closeCore() {
  MY_LOGD("closeCore");
  // Flush FIR warpmap if flush()
  flush();

  if (mEisHalMgr) {
    mEisHalMgr->Uninit();
    mEisHalMgr = NULL;
  }

  return 0;
}

MERROR CoreDeviceEISImpl::configureCore(
  InternalStreamConfig const& config,
  ConfigResult& result) {
  mDebugDump = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.core.eis.dump", 0);
  mDebugMode = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.core.eis.debug.mode", mDebugMode);

  shared_ptr<IMetadata> configMeta = config.pConfigureParam;
  IMetadata::IEntry eisModeEntry =
      configMeta->entryFor(MTK_POSTPROCDEV_EIS_MODE);
  if (eisModeEntry.count() != 0) {
    MINT32 eisMode = eisModeEntry.itemAt(0, Type2Type<MINT32>());
    if (eisMode == MTK_POSTPROCDEV_EIS_MODE_FIR) {
      mEnableEisQ = true;
      mEisMaxQSize = EIS50_QUEUE_SIZE;
      mAction = EISQ_ACTION_NO;
    }
    prepareTempMap();
  }

  IMetadata::IEntry cropRatioEntry =
      configMeta->entryFor(MTK_POSTPROCDEV_EIS_CROP_RATIO);
  if (cropRatioEntry.count() != 0) {
    mEisCfg.eisWidthRatio = cropRatioEntry.itemAt(0, Type2Type<float>());
    mEisCfg.eisHeightRatio = cropRatioEntry.itemAt(1, Type2Type<float>());
  }

  // handle warpmap stream
  IMetadata::IEntry pMapEntry =
      configMeta->entryFor(MTK_POSTPROCDEV_EIS_STREAM_WARPMAP_IIR);
  if (pMapEntry.count() != 0) {
    mPrvMapStrmId = pMapEntry.itemAt(0, Type2Type<MINT32>());
  }
  IMetadata::IEntry rMapEntry =
      configMeta->entryFor(MTK_POSTPROCDEV_EIS_STREAM_WARPMAP_FIR);
  if (rMapEntry.count() != 0) {
    mRecMapStrmId = rMapEntry.itemAt(0, Type2Type<MINT32>());
  }

  // process scaled IIR warpmap if necessary
  IMetadata::IEntry scaledSizeEntry =
    configMeta->entryFor(MTK_POSTPROCDEV_EIS_SCALE_IIR_SIZE);
  if (scaledSizeEntry.count() != 0) {
    mScaledIIRSize = scaledSizeEntry.itemAt(0, Type2Type<MSize>());
    prepareTempMap();
  }

  MY_LOGD("config EIS FIR[%d] queue size[%d], ratio(%f,%f) wmap(%d,%d)",
    mEnableEisQ, mEisMaxQSize, mEisCfg.eisWidthRatio, mEisCfg.eisHeightRatio,
    mPrvMapStrmId, mRecMapStrmId);

  // Check correct?
  mSensorIdx = mSensorIds[0];

  if (mEisHalMgr == NULL) {
    EIS::EisInfo eisInfo;
    eisInfo.mode = EISCustom::getEISMode(EISCustom::USAGE_MASK_NONE);
    eisInfo.queueSize = mEisMaxQSize;
    mActiveCameras.push_back(mSensorIdx);
    mEisHalMgr = std::make_shared<EisHalMgr>(eisInfo, mActiveCameras);
    if (mEisHalMgr == NULL) {
      MY_LOGE("CoreDeviceEIS: Create EIS Instance failed");
      goto create_fail_exit;
    }

    if (!mEisHalMgr->Init()) {
      MY_LOGE("CoreDeviceEIS: EisHalMgr init failed");
      goto create_fail_exit;
    }
  }
  return Core_OK;

create_fail_exit:
  return 0;
}

int32_t CoreDeviceEISImpl::processReqCore(
    int32_t reqNo,
    std::vector<shared_ptr<RequestData>> reqs) {
  mReqNo = reqNo;
  // Why multiple reqs?
  for (size_t i = 0; i < reqs.size(); i++) {
    if (mDebugMode) {
      mQuickDump = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.core.eis.quick.dump", mQuickDump);
      if (mQuickDump) {
        mSourceDumpIdx++;
      }
      if (mQuickDump == 0 && mSourceDumpIdx != 0) {
        stopSourceDump();
        mSourceDumpIdx = 0;
      }
    }
    auto& req = reqs[i];
    extractParams(req);
    configMTKEis();
    doMTKEis();

    if (mNeedFlush) {
      flush();
    }

    if (mScaledMap != NULL) {
      mScaledMap->syncCache(mcam::eCACHECTRL_FLUSH);
      mScaledMap->unlockBuf(CORE_EIS_NAME);
    }
    if (mAlgPrvMap != NULL) {
      mAlgPrvMap->syncCache(mcam::eCACHECTRL_FLUSH);
      mAlgPrvMap->unlockBuf(CORE_EIS_NAME);
    }
    if (mAlgRecMap != NULL) {
      mAlgRecMap->syncCache(mcam::eCACHECTRL_FLUSH);
      mAlgRecMap->unlockBuf(CORE_EIS_NAME);
    }

    performEisCallback();
    if (mAction == EISQ_ACTION_RUN) {
      performEisCallback_FIR();
    }
  }

  return Core_OK;
}

bool CoreDeviceEISImpl::configMTKEis() {
  return mEisHalMgr->configEIS(mSensorIdx, mHalParam);
}

bool CoreDeviceEISImpl::doMTKEis() {
  MY_LOGD_IF(mDebugDump,
    "warpmap heap address: rec(%p) prv(%p) scaled(%d) stride(%d)",
    mRecMapHeap.get(), mPrvMapHeap.get(),
    mScaledIIRSize.size(), mWMapStrideW);
  return mEisHalMgr->doEIS(mSensorIdx, &mHalParam, &mHalParam.imgBaseData,
                           mAlgRecMap.get(),
                           mAlgPrvMap ? mAlgPrvMap.get() : NULL);
}

bool CoreDeviceEISImpl::extractParams(const shared_ptr<RequestData>& req) {
  // for single cam case  // TO-DO: Multicam case
  auto appMeta = req->mpAppControl;

// EIS ALG config params
#if 1
  mHalParam.isSAT = false;
  // output data
  // MUINT32 gyroNum = 0;
#endif

  IMetadata::IEntry entry = appMeta->entryFor(
    MTK_POSTPROCDEV_EIS_FIR_FILTER_HINT);
  if (mEnableEisQ && (entry.count() != 0)) {
    mEisCfg.firFilter = entry.itemAt(0, Type2Type<MINT32>());
  }
  if ((mEisCfg.firFilter == MTK_POSTPROCDEV_EIS_FIR_FILTER_POP_QUEUE) &&
      (mReqNoQueue.size() > 1)) {
    mNeedFlush = true;
  }
  setAlgMode();
  switch (mAction) {
    case EISQ_ACTION_NO:
      mHalParam.process_mode = EISALG_QUEUE_NONE;
      break;
    case EISQ_ACTION_PUSH:
      mHalParam.process_mode = EISALG_QUEUE_WAIT;
      break;
    case EISQ_ACTION_RUN:
      mHalParam.process_mode = EISALG_QUEUE;
      break;
    case EISQ_ACTION_STOP:
      mHalParam.process_mode = EISALG_QUEUE_STOP;
      break;
  }
  mHalParam.inFlush = (mAction == EISQ_ACTION_STOP);

  auto prvOutBuffer = req->mOutBufs.find(mPrvMapStrmId);
  auto recOutBuffer = req->mOutBufs.find(mRecMapStrmId);
  bool prvValid = (prvOutBuffer != req->mOutBufs.end());
  bool recValid = (recOutBuffer != req->mOutBufs.end()) ||
                  !mEnableEisQ;
  if (prvValid && recValid) {
    mPrvMapHeap = prvOutBuffer->second;
    mRecMapHeap = (recOutBuffer != req->mOutBufs.end()) ?
                  recOutBuffer->second : NULL;
    bool needPush = mEnableEisQ && (mRecMapHeap != NULL) && !mNeedFlush &&
      (mAction == EISQ_ACTION_PUSH || mAction == EISQ_ACTION_RUN);
    if (needPush) {
      mRecMapHeapQ.push(mRecMapHeap);
      mReqNoQueue.push(mReqNo);
    }
    if (mAction == EISQ_ACTION_PUSH) {
      mRecMapHeap = NULL;
    } else if (mAction == EISQ_ACTION_RUN) {
      mRecMapHeap = mRecMapHeapQ.front();
    }
    processWarpmap();
  } else {
    MY_LOGE("No available warpmap stream[%d,%d] (p,r)=(%d,%d)",
            mPrvMapStrmId, mRecMapStrmId,
            (prvOutBuffer != req->mOutBufs.end()),
            (recOutBuffer != req->mOutBufs.end()));
    return false;
  }
  mHalParam.warpmapSize = mPrvMapHeap->getImgSize();
  mWMapStrideW = mPrvMapHeap->getBufStridesInBytes(0) / sizeof(MINT32);
  mHalParam.warpmapStride = MSize(mWMapStrideW, mHalParam.warpmapSize.h);

  std::pair<MRect, MSize> sizeInfo;
  IMetadata::IEntry strmEntry =
      appMeta->entryFor(MTK_POSTPROCDEV_EIS_STREAM_IMAGE);
  MBOOL useP1Crop = false;
  auto privateMeta = req->mvPrivateMeta.find(mSensorIdx);
  shared_ptr<IMetadata> halMeta =
    (privateMeta != req->mvPrivateMeta.end()) ? privateMeta->second : NULL;
  if (strmEntry.count() != 0) {
    int32_t userStrmId = strmEntry.itemAt(0, Type2Type<int32_t>());
    bool matched = false;
    std::unordered_map<StreamId_T, std::pair<MRect, MSize>> p1Map;
    if (halMeta) {
      IMetadata::IEntry p1Entry =
        halMeta->entryFor(MTK_P1NODE_RESULT_STREAM_SIZE_INFO);
      Meta2CropAndDstSize(p1Entry, p1Map);
    }

    for (auto it = p1Map.begin(); it != p1Map.end(); ++it) {
      if (StreamIdUtils::getLSBStreamId(it->first) == userStrmId) {
        sizeInfo = it->second;
        matched = true;
      }
    }

    useP1Crop = matched;
    if (!matched) {
      // MY_LOGE("Could not found StreamId(%d) in"
      //        "MTK_P1NODE_RESULT_STREAM_SIZE_INFO",
      //        userStrmId);
    }
  }

  if (halMeta) {
    MINT32 hdrISO = 0, realISO = 0;
    IMetadata::IEntry hdrISOEntry =
          halMeta->entryFor(MTK_P1NODE_RESULT_STREAM_SIZE_INFO);
    IMetadata::getEntry<MINT32>(halMeta.get(),
        MTK_3A_AE_HDR_MIXED_ISO, hdrISO);
    IMetadata::getEntry<MINT32>(halMeta.get(),
        MTK_SENSOR_SENSITIVITY, realISO);
    mHalParam.iso = (hdrISO != 0) ? hdrISO : realISO;

    getAfData(mHalParam.afData, halMeta.get());
  }

  if (!useP1Crop) {
    IMetadata::IEntry cusEntry =
        appMeta->entryFor(MTK_POSTPROCDEV_EIS_CUSTOM_CROP);
    std::unordered_map<StreamId_T, std::pair<MRect, MSize>> cusMap;
    Meta2CropAndDstSize(cusEntry, cusMap);
    auto it = cusMap.begin();
    if (cusMap.count(it->first) != 0) {
      sizeInfo = cusMap.at(it->first);
    } else {
      MY_LOGE("Could not found crop info in MTK_EIS_CUSTOM_CROP");
      return false;
    }
  }

  mHalParam.sensorIdx = mSensorIdx;
  mHalParam.imgiW = sizeInfo.second.w;
  mHalParam.imgiH = sizeInfo.second.h;
  mHalParam.prvWarpInCrop = mHalParam.recWarpInCrop = sizeInfo.first;
  mHalParam.prvWarpInSize = mHalParam.recWarpInSize =
    MSize(mHalParam.imgiW, mHalParam.imgiH);
  mHalParam.prvWarpOutSize = mHalParam.recWarpOutSize =
    MSize(static_cast<float>(mHalParam.imgiW) * mEisCfg.eisWidthRatio,
          static_cast<float>(mHalParam.imgiH) * mEisCfg.eisHeightRatio);
  mHalParam.standard_EIS = 1;
  mHalParam.advanced_EIS = mEnableEisQ;
  mHalParam.queueSize = mEisMaxQSize;
  mHalParam.eisEffect = 1;
  mHalParam.isTkEIS = true;
  mHalParam.isInline = false;
  mHalParam.mwRequestNo = mReqNo;

  IMetadata::IEntry smEntry = appMeta->entryFor(MTK_P1NODE_SENSOR_MODE);
  if (smEntry.count() != 0) {
    mHalParam.sensorMode = smEntry.itemAt(0, Type2Type<MINT32>());
  }

  IMetadata::IEntry sszEntry = appMeta->entryFor(MTK_HAL_REQUEST_SENSOR_SIZE);
  if (sszEntry.count() != 0) {
    mHalParam.sensorSize = sszEntry.itemAt(0, Type2Type<MSize>());
  }

  IMetadata::IEntry tsEntry =
      appMeta->entryFor(MTK_P1NODE_FRAME_START_TIMESTAMP);
  if (tsEntry.count() != 0) {
    mHalParam.timestamp = tsEntry.itemAt(0, Type2Type<MINT64>());
  }

  IMetadata::IEntry fpsEntry =
      appMeta->entryFor(MTK_CONTROL_AE_TARGET_FPS_RANGE);
  if (fpsEntry.count() != 0) {
    // min FPS
    mHalParam.fps = fpsEntry.itemAt(0, Type2Type<MINT32>());
  }

  IMetadata::IEntry expTimeEntry =
      appMeta->entryFor(MTK_SENSOR_EXPOSURE_TIME);
  if (expTimeEntry.count() != 0) {
    MINT64 expTime = expTimeEntry.itemAt(0, Type2Type<MINT64>());
    MINT64 expTimeUs = expTime / ((MINT64)1000);
    mHalParam.expTime = mHalParam.longExpTime = expTimeUs;
  }

  // for source dump
  mHalParam.sourceDumpIdx = mSourceDumpIdx;
  mHalParam.quickDump = (mSourceDumpIdx != 0);
  // ascending order of SAT switching camera
  mHalParam.streamOrder = 1;
  // timestamp of first frame in source dump
  mHalParam.sourceDumpTs = mHalParam.timestamp;

  MY_LOGD(
      "[CoreEIS debug] reqNo[%d] ratio:(%f,%f) crop(%d,%d,%dx%d)"
      " imgi(%dx%d) outSize(%dx%d) sensorMode(%d)"
      " sensorSize(%dx%d) ts(%" PRId64 ") fps(%d) expTime(%" PRId64 ")"
      "(prvID,recID)=(%d,%d) firFilter(%s) warpmap(p:%p r:%p) qCount(%d)",
      mReqNo, mEisCfg.eisWidthRatio, mEisCfg.eisHeightRatio,
      mHalParam.recWarpInCrop.p.x, mHalParam.recWarpInCrop.p.y,
      mHalParam.recWarpInCrop.s.w, mHalParam.recWarpInCrop.s.h,
      mHalParam.imgiW, mHalParam.imgiH,
      mHalParam.recWarpOutSize.w, mHalParam.recWarpOutSize.h,
      mHalParam.sensorMode, mHalParam.sensorSize.w,
      mHalParam.sensorSize.h, mHalParam.timestamp,
      mHalParam.fps, mHalParam.expTime,
      mPrvMapStrmId, mRecMapStrmId,
      dumpFIRFilter(mEisCfg.firFilter).c_str(),
      mAlgPrvMap ? reinterpret_cast<void*>(mAlgPrvMap->getBufVA(0)) : NULL,
      mAlgRecMap ? reinterpret_cast<void*>(mAlgRecMap->getBufVA(0)) : NULL,
      mEisQCount);

  return true;
}

MERROR CoreDeviceEISImpl::processWarpmap() {
  mScaledMap = mScaledIIRSize.size() ? mPrvMapHeap->createImageBuffer() : NULL;
  mAlgPrvMap = mScaledIIRSize.size() ? mTempPrvMap :
                                       mPrvMapHeap->createImageBuffer();
  mAlgRecMap = mRecMapHeap ? mRecMapHeap->createImageBuffer() : mTempRecMap;

  if ((mAlgPrvMap != NULL) && (mAlgRecMap != NULL) &&
      (mAlgPrvMap->getImgFormat() == eImgFmt_WARP_2PLANE) &&
      (mAlgRecMap->getImgFormat() == eImgFmt_WARP_2PLANE)) {
    if (mScaledMap != NULL) {
      mScaledMap->lockBuf(CORE_EIS_NAME, mcam::eBUFFER_USAGE_SW_MASK);
    }
    mAlgPrvMap->lockBuf(CORE_EIS_NAME, mcam::eBUFFER_USAGE_SW_MASK);
    mAlgRecMap->lockBuf(CORE_EIS_NAME, mcam::eBUFFER_USAGE_SW_MASK);
    MY_LOGD_IF(mDebugDump, "Req[%d] Action(%s) (prvMap,recMap)=(%p,%p)",
      mReqNo, dumpEISQAction(mAction).c_str(),
      reinterpret_cast<void*>(mAlgPrvMap->getBufVA(0)),
      reinterpret_cast<void*>(mAlgRecMap->getBufVA(0)));
  } else {
    MY_LOGE("Invalid warpmap! (%p,%p)(%d,%d)",
            mAlgPrvMap.get(), mAlgRecMap.get(),
            (mAlgPrvMap != NULL) ? mAlgPrvMap->getImgFormat() : -1,
            (mAlgRecMap != NULL) ? mAlgRecMap->getImgFormat() : -1);
    return Core_Fail;
  }
  return Core_OK;
}

MERROR CoreDeviceEISImpl::prepareTempMap() {
  mcam::IImageBufferAllocator::ImgParam imgParam(
        eImgFmt_WARP_2PLANE, MSize(33, 19),
        mcam::eBUFFER_USAGE_SW_MASK);
  imgParam.strideAlignInByte = 8;

  if ((mTempPrvMap == NULL) && (mScaledIIRSize.size())) {
    mTempPrvMap = mcam::IImageBufferAllocator::alloc(
      "CoreDeviceEIS", "TempPrvMap", imgParam);
    if (mTempPrvMap.get() == NULL) {
      MY_LOGE("NULL temp prv warpmap");
    }
  }

  if (mTempRecMap == NULL) {
    mTempRecMap = mcam::IImageBufferAllocator::alloc(
      "CoreDeviceEIS", "mTempRecMap", imgParam);
    if (mTempRecMap.get() == NULL) {
      MY_LOGE("NULL temp rec warpmap");
    }
  }

  return Core_OK;
}

void CoreDeviceEISImpl::performEisCallback() {
  ResultData result;
  result.requestNo = mReqNo;
  IMetadata outMetadataResult;
  result.pMetaRet = std::make_shared<IMetadata>(outMetadataResult);
  if (mAction == EISQ_ACTION_NO) {
    result.bCompleted = true;
  } else {
    result.bCompleted = false;
  }
  result.completedBufs.push_back(mPrvMapHeap);

  mtk_platform_metadata_enum_postprocdev_eis_fir_state_t firState =
    MTK_POSTPROCDEV_EIS_FIR_STATE_NONE;

  IMetadata::IEntry firStateEntry(MTK_POSTPROCDEV_EIS_FIR_STATE);
  switch (mAction) {
    case EISQ_ACTION_NO:
      firState = MTK_POSTPROCDEV_EIS_FIR_STATE_NONE;
      break;
    case EISQ_ACTION_PUSH:
      firState = MTK_POSTPROCDEV_EIS_FIR_STATE_PUSH;
      break;
    case EISQ_ACTION_RUN:
      firState = MTK_POSTPROCDEV_EIS_FIR_STATE_PUSH_DONE;
      break;
    case EISQ_ACTION_STOP:
      firState = MTK_POSTPROCDEV_EIS_FIR_STATE_POP;
      break;
    default:
      MY_LOGE("Unknown action(%d)", mAction);
      break;
  }
  firStateEntry.push_back(static_cast<MINT32>(firState), Type2Type<MINT32>());
  result.pMetaRet->update(MTK_POSTPROCDEV_EIS_FIR_STATE, firStateEntry);

  MY_LOGD_IF(mDebugDump, "reqNo=%d complete(%d) FIRState(%s)",
    result.requestNo, result.bCompleted, dumpFIRState(firState).c_str());

  performCallback(result);
}

void CoreDeviceEISImpl::performEisCallback_FIR() {
  if (mAction == EISQ_ACTION_PUSH) {
    // push warpmap to queue, do nothing
  } else {
    ResultData result;
    bool needCallback = (mAction == EISQ_ACTION_RUN) ||
                        (mAction == EISQ_ACTION_STOP);
    if (needCallback) {
      result.requestNo = mReqNoQueue.front();
      result.bCompleted = true;
      result.completedBufs.push_back(mRecMapHeap);

      performCallback(result);
    }
    if (mRecMapHeapQ.size()) {
      mRecMapHeapQ.pop();
    }
    if (mReqNoQueue.size()) {
      mReqNoQueue.pop();
    }

    if (needCallback) {
      MY_LOGD_IF(mDebugDump, "reqNo(%d) completed, action(%s) sizeInfo:"
              " RecMapHeapQ(%zu) mReqNoQueue(%zu)",
        result.requestNo, dumpEISQAction(mAction).c_str(),
        mRecMapHeapQ.size(), mReqNoQueue.size());
    }
  }
}

MERROR CoreDeviceEISImpl::setAlgMode() {
  if (mEisCfg.firFilter == MTK_POSTPROCDEV_EIS_FIR_FILTER_PUSH_QUEUE) {
    if ((mEisQCount < mEisMaxQSize) &&
        ((mAction == EISQ_ACTION_NO) || (mAction == EISQ_ACTION_PUSH))) {
      mAction = EISQ_ACTION_PUSH;
      mAlgMode = EISALG_QUEUE_WAIT;
      mEisQCount++;
    } else if (mEisQCount == mEisMaxQSize) {
      mAction = EISQ_ACTION_RUN;
      mAlgMode = EISALG_QUEUE;
    } else {
      MY_LOGW("Should not be here! mAction=%d mEisQCount=%d", mAction,
              mEisQCount);
    }
  } else if (mEisCfg.firFilter == MTK_POSTPROCDEV_EIS_FIR_FILTER_POP_QUEUE) {
    if (mEisQCount > 0) {
      mAction = EISQ_ACTION_STOP;
      mAlgMode = EISALG_QUEUE_STOP;
    } else if (mEisQCount == 0) {
      mAction = EISQ_ACTION_NO;
      mAlgMode = EISALG_QUEUE_NONE;
    } else {
      MY_LOGW("Should not be here! mAction=%d mEisQCount=%d", mAction,
              mEisQCount);
    }
  }

  if (mDebugDump > 0) {
    MY_LOGD(
        "[action,algMode,eisQCount]=[%s,%d,%d]",
        dumpEISQAction(mAction).c_str(), mAlgMode, mEisQCount);
  }

  return Core_OK;
}

MERROR CoreDeviceEISImpl::shrinkIIRMap() {
  float ratio = mEisCfg.eisWidthRatio;
  MSize dstWarpoutSize(ratio * mScaledIIRSize.w,
                       ratio * mScaledIIRSize.h);

  if (mScaledIIRSize.w > 0 && mScaledIIRSize.h > 0 &&
      dstWarpoutSize.w > 0 && dstWarpoutSize.h > 0 &&
      mEisCfg.imgiW > 0 && mEisCfg.imgiH > 0 &&
      mEisCfg.warpOutW > 0 && mEisCfg.warpOutH > 0) {
    WarpMapResizer wmr(mScaledIIRSize.w, mScaledIIRSize.h,
                       dstWarpoutSize.w, dstWarpoutSize.h,
                       mEisCfg.imgiW, mEisCfg.imgiH,
                       mEisCfg.warpOutW, mEisCfg.warpOutH,
                       WMAP_WIDTH, WMAP_HEIGHT);
    wmr.Core_WarpMapResizer(
      reinterpret_cast<MINT32*>(mScaledMap->getBufVA(0)),
      reinterpret_cast<MINT32*>(mScaledMap->getBufVA(1)),
      reinterpret_cast<MINT32*>(mAlgPrvMap->getBufVA(0)),
      reinterpret_cast<MINT32*>(mAlgPrvMap->getBufVA(1)));
    MY_LOGD("dst map:(%dx%d)->(%dx%d) src map:(%dx%d)->(%dx%d)",
      mScaledIIRSize.w, mScaledIIRSize.h, dstWarpoutSize.w, dstWarpoutSize.h,
      mEisCfg.imgiW, mEisCfg.imgiH, mEisCfg.warpOutW, mEisCfg.warpOutH);
  } else {
    MY_LOGW("Invalid WMR input params! (%d,%d,%d,%d,%d,%d,%d,%d)",
      mScaledIIRSize.w, mScaledIIRSize.h, dstWarpoutSize.w, dstWarpoutSize.h,
      mEisCfg.imgiW, mEisCfg.imgiH, mEisCfg.warpOutW, mEisCfg.warpOutH);
  }

  return Core_OK;
}

MERROR CoreDeviceEISImpl::flush() {
  int queueSize = mRecMapHeapQ.size();
  MY_LOGD("flush queueSize[%d]", mEisQCount);
  if (queueSize == 0) {
    mNeedFlush = false;
    return Core_OK;
  } else {
    mEisCfg.firFilter = MTK_POSTPROCDEV_EIS_FIR_FILTER_POP_QUEUE;
    mAction = EISQ_ACTION_STOP;
    mAlgMode = EISALG_QUEUE_STOP;
    mNeedFlush = true;
  }

  EIS_FLUSH_DATA flushData;
  MUINT32 flushNum = std::min(FLUSH_BATCH_NUM, queueSize);
  MY_LOGD("Flushing req[%d] flushNum:%d", mReqNoQueue.front(), flushNum);
  for (int i = 0; i < flushNum; i++) {
    // for central crop debug usage
    flushData.warpInSize = MSize(mHalParam.imgiW, mHalParam.imgiH);
    flushData.warpOutSize =
      MSize(mHalParam.recWarpOutSize.w, mHalParam.recWarpOutSize.h);

    shared_ptr<IImageBuffer> flushMap =
      mRecMapHeapQ.front()->createImageBuffer();
    flushMap->lockBuf(CORE_EIS_NAME, mcam::eBUFFER_USAGE_SW_MASK);
    flushData.flushMapQueue.push(flushMap.get());
    MY_LOGD_IF(mDebugDump, "flush[%d] warpmap(va:%p)",
      i, reinterpret_cast<void*>(flushMap->getBufVA(0)));

    mEisHalMgr->flushMap(mSensorIdx, &flushData);
    flushMap->syncCache(mcam::eCACHECTRL_FLUSH);
    flushMap->unlockBuf(CORE_EIS_NAME);
    if (mEisQCount > 0) {
      mEisQCount--;
    }

    performEisCallback_FIR();
  }

  return Core_OK;
}

std::string CoreDeviceEISImpl::dumpFIRFilter(const MINT32 firFilter) {
  switch (firFilter) {
    case MTK_POSTPROCDEV_EIS_FIR_FILTER_PRESERVE:
      return std::string("PRESERVE");
    case MTK_POSTPROCDEV_EIS_FIR_FILTER_PUSH_QUEUE:
      return std::string("PUSH_QUEUE");
    case MTK_POSTPROCDEV_EIS_FIR_FILTER_POP_QUEUE:
      return std::string("POP_QUEUE");
    default:
      return std::string("unknown FIRFilter");
  }
}

std::string CoreDeviceEISImpl::dumpFIRState(const MINT32 firState) {
  switch (firState) {
    case MTK_POSTPROCDEV_EIS_FIR_STATE_NONE:
      return std::string("FIR_STATE_NONE");
    case MTK_POSTPROCDEV_EIS_FIR_STATE_PUSH:
      return std::string("FIR_STATE_PUSH");
    case MTK_POSTPROCDEV_EIS_FIR_STATE_PUSH_DONE:
      return std::string("FIR_STATE_PUSH_DONE");
    case MTK_POSTPROCDEV_EIS_FIR_STATE_POP:
      return std::string("FIR_STATE_POP");
    default:
      return std::string("unknown FIRState");
  }
}

std::string CoreDeviceEISImpl::dumpEISQAction(const EISQ_ACTION action) {
  switch (action) {
    case EISQ_ACTION_NO:
      return std::string("NO");
    case EISQ_ACTION_PUSH:
      return std::string("PUSH");
    case EISQ_ACTION_RUN:
      return std::string("RUN");
    case EISQ_ACTION_STOP:
      return std::string("STOP");
    default:
      return std::string("unknown EISQAction");
  }
}

MVOID CoreDeviceEISImpl::startSourceDump() {
  char path[100];
  MINT64 firstFrameTs = mEisCfg.timestamp;
  if (snprintf(path, sizeof(path), EIS_DUMP_FOLDER_PATH "/%" PRId64 "",
               firstFrameTs) < 0 ||
      mkdir(path, S_IRWXU | S_IRWXG)) {
    MY_LOGE("mkdir %s failed", path);
    return;
  }
  mJpegEncodeThread = NULL;
  mJpegEncodeThread = JpegEncodeThread::getInstance(
    MSizeF(0, 0), path);
}

MVOID CoreDeviceEISImpl::stopSourceDump() {
  mJpegEncodeThread = NULL;
}

// ===================== Jpeg image writer for EIS dump =====================

static MBOOL isHwEncodeSupported(int const format) {
  if (format == eImgFmt_YUY2 || format == eImgFmt_NV12 ||
      format == eImgFmt_NV21)
    return MTRUE;
  return MFALSE;
}

bool JpegEncodeThread::WorkThread::readyToRun() {
  prctl(PR_SET_NAME, mThreadName.c_str(), 0, 0, 0);
  return true;
}

bool JpegEncodeThread::WorkThread::threadLoop() {
  std::shared_ptr<IImageBuffer> buffer = NULL;

  while (mContinue.load(std::memory_order_acquire)) {
    {
      std::unique_lock<std::mutex> lock(mFullImgLock);
      if (mFullImgQueue.empty()) {
        mFullImgCond.wait(lock);
        continue;
      }
      buffer = mFullImgQueue.front();
      mFullImgQueue.pop();
    }

    std::shared_ptr<JpegEncodeThread> encoder = wpEncoder.lock();
    if (encoder == NULL) {
      MY_LOGE("JpegEncodeThread promote failed");
      return false;
    }
    encoder->encode(buffer);
    buffer = NULL;
  }

  return false;
}

void JpegEncodeThread::WorkThread::threadEntry() {
  if (!readyToRun()) {
    return;
  }

  while (threadLoop()) {
  }
}

void JpegEncodeThread::WorkThread::run(const char* name) {
  mThreadName = std::string(name ? name : "unknown");
  mThread = std::thread(&WorkThread::threadEntry, this);
}

void JpegEncodeThread::WorkThread::requestExit() {
  mContinue.store(false, std::memory_order_release);
}

void JpegEncodeThread::WorkThread::join() {
  mThread.join();
}

std::shared_ptr<JpegEncodeThread> JpegEncodeThread::getInstance(
    const MSizeF& finalCrop,
    const char* filename) {
  std::lock_guard<std::mutex> lock(sSingletonLock);

  std::shared_ptr<JpegEncodeThread> encoder = sEncoder.lock();
  if (encoder == NULL) {
    encoder =
        std::make_shared<JpegEncodeThread>(ProtectT(), finalCrop, filename);
    sEncoder = encoder;
    encoder->init();
  } else {
    MY_LOGE("JpegEncodeThread is occupied by other user");
    return NULL;
  }

  return encoder;
}

JpegEncodeThread::JpegEncodeThread(const ProtectT& protectT,
                                   const MSizeF& finalCrop,
                                   const char* filename) {
  MY_LOGD("JpegEncodeThread constructor, crop=(%.2f, %.2f)", finalCrop.w,
          finalCrop.h);
  if (filename != NULL) {
    mFilePath.assign(filename);
    mpJpegFp = fopen(mFilePath.c_str(), "ab");
    mFinalCrop = finalCrop;
    if (mpJpegFp == NULL) {
      MY_LOGE("fopen mpJpegFp failed");
    }
  } else {
    MY_LOGE("filename should not be null");
  }
  mJpegDebugDump = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.core.eis.jpeg.dump", 0);
}

JpegEncodeThread::~JpegEncodeThread() {
  MY_LOGD("JpegEncodeThread destructor");
  mpThread->requestExit();
  mpThread->mFullImgCond.notify_one();
  mpThread->join();

  if (mpJpegFp != NULL) {
    MY_LOGE_IF(fclose(mpJpegFp) != 0, "Close file failed !!!");
    mpJpegFp = NULL;
  }
  destroyFullImgPool();
}

bool JpegEncodeThread::init() {
  std::shared_ptr<JpegEncodeThread> sharedPtrThread = shared_from_this();
  mpThread = std::make_shared<WorkThread>(sharedPtrThread);
  mpThread->run("FpipeJpgEnc");

  return true;
}

bool JpegEncodeThread::makeExifHeader(MUINT32 width,
                                      MUINT32 height,
                                      MUINT8* exifBuf,
                                      size_t* exifSize) {
  StdExif camExif;
  ExifParams exifParam;
  exifParam.u4ImageWidth = width;
  exifParam.u4ImageHeight = height;
  camExif.init(exifParam, false);
  camExif.make((MUINTPTR)exifBuf, *exifSize);
  camExif.uninit();
  return true;
}

bool JpegEncodeThread::prepareDumpBuffers(MUINT32 width,
    MUINT32 height, EImageFormat format) {
  MY_LOGD_IF(mJpegDebugDump, "+ (%d,%d,%d)", width, height, format);
  if (mpJpegBuf == NULL) {
    mcam::IImageBufferAllocator::ImgParam imgParam(
        eImgFmt_JPEG, MSize(width, height),
        mcam::eBUFFER_USAGE_HW_CAMERA_WRITE | mcam::eBUFFER_USAGE_SW_MASK);
    imgParam.bufSizeInByte[0] = width * height * 2;
    mpJpegBuf =
        mcam::IImageBufferAllocator::alloc("FpipeJpgUser",
                                  "FpipeJpgEnc", imgParam);
    makeExifHeader(width, height, mExifBuf, &mExifSize);
  }
  if (mpFullImgPool.size() <= 1) {
    for (int32_t i = 0; i < ALLOC_BUFFER_NUM; i++) {
      mcam::IImageBufferAllocator::ImgParam imgParam(
          format, MSize(width, height),
          (mcam::eBUFFER_USAGE_HW_CAMERA_READ | mcam::eBUFFER_USAGE_SW_MASK));
      auto fullImgBuf = mcam::IImageBufferAllocator::alloc("CoreDeviceEIS",
                                                     "FullImgBuf", imgParam);
      if (fullImgBuf.get() == nullptr) {
        MY_LOGE("NULL full image buffer");
        return false;
      }
      if (!fullImgBuf->lockBuf("CoreDeviceEIS_Dump",
                              (mcam::eBUFFER_USAGE_HW_CAMERA_READ |
                               mcam::eBUFFER_USAGE_SW_MASK))) {
        MY_LOGE("lock Buffer failed\n");
        return false;
      }
      mpFullImgPool.push_back(fullImgBuf);
      mMaxBufNum++;
    }
  }

  MY_LOGD_IF(mJpegDebugDump, "-");
  return true;
}

shared_ptr<mcam::IImageBuffer> JpegEncodeThread::getFullImgFromPool() {
  std::unique_lock<std::mutex> _l(mPoolLock);
  if (mpFullImgPool.size() > 0) {
    auto buf = mpFullImgPool.back();
    mpFullImgPool.pop_back();
    return buf;
  }
  return nullptr;
}

int JpegEncodeThread::releaseFullImgToPool(
    shared_ptr<mcam::IImageBuffer> buf) {
  std::unique_lock<std::mutex> _l(mPoolLock);
  if (buf != nullptr) {
    mpFullImgPool.push_back(buf);
  }
  mPoolCond.notify_all();
  return Core_OK;
}

int JpegEncodeThread::destroyFullImgPool() {
  std::unique_lock<std::mutex> _l(mPoolLock);
  while (mpFullImgPool.size() < mMaxBufNum) {
    MY_LOGD("wait tuning buffer release to pool");
    MY_LOGD("current pool size : %zu, mMaxBufNum : %d",
            mpFullImgPool.size(), mMaxBufNum);
    mPoolCond.wait(_l);
  }

  for (auto& buf : mpFullImgPool) {
    buf->unlockBuf("CoreDeviceEIS_Dump");
  }
  mpFullImgPool.clear();
  mMaxBufNum = 0;
  return Core_OK;
}

MBOOL JpegEncodeThread::compressJpeg(
    const std::shared_ptr<IImageBuffer>& sourceBuffer) {
  if (sourceBuffer == NULL) {
    return false;
  }
  return compressJpeg(sourceBuffer.get());
}

MBOOL JpegEncodeThread::compressJpeg(const mcam::IImageBuffer* srcBuffer) {
  if (srcBuffer == NULL) {
    MY_LOGW("srcBuffer == NULL");
    return false;
  }
  MSize yPlaneSize = srcBuffer->getImgSize();
  EImageFormat format = (EImageFormat)srcBuffer->getImgFormat();

  MUINT32 pbpp = srcBuffer->getPlaneBitsPerPixel(0);
  MUINT32 ibpp = srcBuffer->getImgBitsPerPixel();
  MUINT32 stride = srcBuffer->getBufStridesInBytes(0);
  pbpp = pbpp ? pbpp : 8;
  MSize strideSize;
  strideSize.w = stride * 8 / pbpp;
  strideSize.w = strideSize.w ? strideSize.w : 1;
  ibpp = ibpp ? ibpp : 8;
  strideSize.h = srcBuffer->getBufSizeInBytes(0) / strideSize.w;
  if (srcBuffer->getPlaneCount() == 1) {
    strideSize.h = strideSize.h * 8 / ibpp;
  }

  prepareDumpBuffers(strideSize.w, strideSize.h, format);

  std::shared_ptr<IImageBuffer> dstBuffer = getFullImgFromPool();
  if (dstBuffer == NULL) {
    MY_LOGE("request dstBuffer failed");
    return false;
  }
  dstBuffer->setExtParam(yPlaneSize);
  dstBuffer->syncCache(mcam::eCACHECTRL_INVALID);

  MY_LOGD_IF(mJpegDebugDump,
      "compressJpeg format[%d] yPlaneSize=%dx%d, stride=%d, "
      "pbpp=%d, ibpp=%d, size=%d",
      format, yPlaneSize.w, yPlaneSize.h, srcBuffer->getBufStridesInBytes(0),
      srcBuffer->getPlaneBitsPerPixel(0), srcBuffer->getImgBitsPerPixel(),
      srcBuffer->getBufSizeInBytes(0));

  for (size_t plane = 0; plane < srcBuffer->getPlaneCount(); plane++) {
    if (format == eImgFmt_YV12) {
      memcpy(reinterpret_cast<void*>
             (dstBuffer->getBufVA(plane)),
             reinterpret_cast<void*>(srcBuffer->getBufVA(plane)),
             (plane == 0) ? (strideSize.w * strideSize.h)
                          : (strideSize.w * strideSize.h) / 4);
    } else if (format == eImgFmt_YUY2) {
      memcpy(reinterpret_cast<void*>
             (dstBuffer->getBufVA(plane)),
             reinterpret_cast<void*>(srcBuffer->getBufVA(plane)),
             strideSize.w * strideSize.h * 2);
    } else if (format == eImgFmt_NV21) {
      memcpy(reinterpret_cast<void*>
             (dstBuffer->getBufVA(plane)),
             reinterpret_cast<void*>(srcBuffer->getBufVA(plane)),
             (plane == 0) ? (strideSize.w * strideSize.h)
                          : (strideSize.w * strideSize.h) / 2);
    }
  }

  std::lock_guard<std::mutex> lock(mpThread->mFullImgLock);
  mpThread->mFullImgQueue.push(dstBuffer);
  mpThread->mFullImgCond.notify_one();

  return true;
}

bool JpegEncodeThread::encode(const std::shared_ptr<IImageBuffer>& srcBuf) {
  if (srcBuf == NULL || mpJpegFp == NULL || mpJpegBuf == NULL) {
    MY_LOGE("NULL value, %p %p %p", srcBuf.get(), mpJpegFp, mpJpegBuf.get());
    return false;
  }

  int64_t t1 = Utils::getTimeInMs();

  MUINT32 jpegSize = 0;
  mcam::IImageBuffer* srcBuffer = srcBuf.get();
  if (!srcBuffer) {
    MY_LOGE("srcBuffer get failed!");
    return false;
  }
  MSize imgSize = srcBuffer->getImgSize();
  MSize encodeSize = mStrideSize;
  MINT32 format = srcBuffer->getImgFormat();

  mpJpegBuf->syncCache(mcam::eCACHECTRL_INVALID);
  srcBuffer->syncCache(mcam::eCACHECTRL_FLUSH);
  if (!mpJpegBuf->lockBuf("FpipeJpgEnc", (mcam::eBUFFER_USAGE_HW_CAMERA_WRITE |
                                          mcam::eBUFFER_USAGE_SW_MASK))) {
    MY_LOGE("jpegBuf operation failed!");
    return false;
  }

  MINT8 iEncTypeCheck = isHwEncodeSupported(srcBuffer->getImgFormat())
                            ? NSCam::NSSImager::JPEGENC_HW_ONLY
                            : NSCam::NSSImager::JPEGENC_SW;

  jpg_encode_params params;
  params.pSrc = srcBuffer;
  params.pDst = mpJpegBuf.get();
  params.transform = 0;
  params.crop = MRect(MPoint(0, 0), srcBuffer->getImgSize());
  params.isSOI = 0;
  params.quality = 50;  // 1~100
  params.bsOffset = 0;
  params.codecType = iEncTypeCheck;

  MY_LOGD(
      "+ src: %dx%d, dst: %dx%d, src format: 0x%x, dst format: 0x%x, "
      "crop(%d,%d;%d,%d), bsOffset(%zu)",
      srcBuffer->getImgSize().w, srcBuffer->getImgSize().h,
      mpJpegBuf->getImgSize().w, mpJpegBuf->getImgSize().h,
      srcBuffer->getImgFormat(), mpJpegBuf->getImgFormat(), params.crop.p.x,
      params.crop.p.y, params.crop.s.w, params.crop.s.h, params.bsOffset);

  NSCam::NSSImager::ISImager* pSImager =
      NSCam::NSSImager::ISImager::createInstance(params.pSrc);
  MBOOL ret = MTRUE;

  ret = pSImager->setTargetImgBuffer(params.pDst) &&
        pSImager->setTransform(params.transform) &&
        pSImager->setCropROI(params.crop) &&
        pSImager->setEncodeParam(params.isSOI, params.quality, params.codecType,
                                 false, params.bsOffset) &&
        pSImager->execute();

  pSImager->destroyInstance();
  pSImager = NULL;

  bool success = true;
  releaseFullImgToPool(srcBuf);

  if (!mCropInfoSet) {
    success = success &&
              (fwrite(&mFinalCrop.w, sizeof(mFinalCrop.w), 1, mpJpegFp) > 0) &&
              (fwrite(&mFinalCrop.h, sizeof(mFinalCrop.h), 1, mpJpegFp) > 0) &&
              (fwrite(&imgSize.w, sizeof(imgSize.w), 1, mpJpegFp) > 0) &&
              (fwrite(&imgSize.h, sizeof(imgSize.h), 1, mpJpegFp) > 0) &&
              (fwrite(&encodeSize.w, sizeof(encodeSize.w), 1, mpJpegFp) > 0) &&
              (fwrite(&encodeSize.h, sizeof(encodeSize.h), 1, mpJpegFp) > 0);
    mCropInfoSet = true;
  }
  jpegSize = mpJpegBuf->getBitstreamSize();

  MUINT32 writeSize = mExifSize + jpegSize;
  success = success && (fwrite(&writeSize, sizeof(MUINT32), 1, mpJpegFp) > 0) &&
            (fwrite(mExifBuf, mExifSize, 1, mpJpegFp) > 0) &&
            (fwrite(reinterpret_cast<void*>(mpJpegBuf->getBufVA(0)),
             jpegSize, 1, mpJpegFp) > 0);
  MY_LOGE_IF(!success, "Write file has error !");
  mpJpegBuf->unlockBuf("FpipeJpgEnc");

  mFrameNum++;

  int64_t t2 = Utils::getTimeInMs();
  MY_LOGD("encode done[t %" PRId64
          "], imageSize=(%d, %d), crop=(%.2f, %.2f), encodeSize=(%d, %d) %d "
          "frames written",
          t2 - t1, imgSize.w, imgSize.h, mFinalCrop.w, mFinalCrop.h,
          encodeSize.w, encodeSize.h, mFrameNum);
  return true;
}

};  // namespace model
};  // namespace CoreDev
};  // namespace v3
};  // namespace NSCam
