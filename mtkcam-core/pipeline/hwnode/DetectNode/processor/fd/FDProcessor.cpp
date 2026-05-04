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

#define LOG_TAG "MtkCam/FdProcessor"
#include "pipeline/hwnode/DetectNode/processor/fd/FDProcessor.h"
//
#include <mtkcam-core/feature/FaceDetection/fd_hal_base.h>
#include <mtkcam-core/feature/FaceDetection/FDMainCamInfo.h>
#include <mtkcam-core/feature/FaceDetection/fd_warp_convert.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/utils/std/ULogClass.h>
#include <mtkcam-interfaces/perfCtrl/ICam3PerfCtrl.h>
//
#include <mtkcam-interfaces/pipeline/hwnode/DetectNodeFeatures.h>
#include <mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3ACommon.h>
#include <mtkcam-interfaces/feature/stereo/hal/stereo_fd_info_provider.h>
#include <mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h>
// Dump naming rule
#include <mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h>
//
#include <mtkcam-interfaces/utils/hw/IFDContainer.h>
// for sensor
#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>
#include <mtkcam-interfaces/utils/hw/HwTransform.h>
#include <mtkcam-interfaces/utils/sys/SensorProvider.h>
//
#include <stdio.h>
#include <faces.h>
#include <sys/prctl.h>
#include <math.h>
#include <semaphore.h>
#include <cstddef>
#include <cstdint>
//
#include <condition_variable>
#include <ctime>
#include <list>
#include <mutex>
#include <memory>
#include <vector>
#include <unordered_map>
#include <utility>
#include <string>

#include "pipeline/hwnode/MyUtils.h"

using NSCam::MERROR;
using mcam::IImageBuffer;
using mcam::IImageBufferAllocator;
using mcam::IImageBufferHeap;
using NSCam::Utils::SensorProvider;
using NSCam::Utils::SENSOR_TYPE_ACCELERATION;
using NSCam::Utils::ULog::ULogger;
using NSCam::Utils::ULog::MOD_FD_NODE;
using NSCam::Utils::ULog::DETAILS_DEBUG;
using NSCamHW::HwMatrix;
using NSCamHW::HwTransHelper;
using mtk::hal3a::mtk_hal3a_ae_info;

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGCAT(fmt, arg...) CAM_ULOGMD("[CAT][FD] " fmt, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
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
#define CAM_TRACE_IF(cond, ...)       \
  do {                               \
    if ((cond)) {                    \
      CAM_TRACE_NAME(__VA_ARGS__);   \
    }                                \
  } while (0)
#define CAM_TRACE_BEGIN_IF(cond, ...) \
  do {                               \
    if ((cond)) {                    \
      CAM_TRACE_BEGIN(__VA_ARGS__);  \
    }                                \
  } while (0)
#define CAM_TRACE_END_IF(cond)        \
  do {                               \
    if ((cond)) {                    \
      CAM_TRACE_END();               \
    }                                \
  } while (0)

#define max(a, b) ((a) < (b) ? (b) : (a))
#define min(a, b) ((a) < (b) ? (a) : (b))

CAM_ULOG_DECLARE_MODULE_ID(MOD_FD_NODE);

namespace NSCam {
namespace v3 {
namespace pipeline {

#define FD_SKIP_NUM (0)
#define DUMP_SENSOR_LOG (0)
#define DUMP_IMAGE (0)
#define LANDMARK_NUM (5)

#ifndef PROPERTY_VALUE_MAX
#define PROPERTY_VALUE_MAX 92
#endif

#define FREE_DATA(_P_) \
  if (_P_ != NULL) {   \
    delete[] _P_;      \
    _P_ = NULL;        \
  }

static MINT32 mainFDStatus[2] = {
    FULL,
    HWFD
};

static MINT32 subFDStatus[2] = {
    OT,
    HWFD
};

/******************************************************************************
 *
 ******************************************************************************/
FdProcessor::FdProcessor()
    : mConfigRWLock(),
      mpDetectedFaces(nullptr),
      mpDetected3AFaces(nullptr),
      mbInited(MFALSE),
      mbDoFD(MFALSE),
      mFDSkip(0),
      mImageWidth(0),
      mImageHeight(0),
      mCurrentMode(0),
      mBaseSensorId(-1),
      mSensorMode(0),
      mPrevSensorMode(0),
      mFDCountTime(0),
      mDegreeRatioW(1.0f),
      mDegreeRatioH(1.0f),
      mFdStartTime(0),
      mFdEndTime(0),
      mTraceLevel(0),
      mpFDContainerWriter(nullptr),
      mpFDContainerWriter_ISP(nullptr),
      mpFDContainerReader(nullptr),
      mpFDContainerReader_ISP(nullptr) {
  mp3AHal = nullptr;
  mpIspHal = nullptr;
  mpStereoFDProvider = nullptr;
  mDupImage.pImg = nullptr;
  mpSensorProvider = nullptr;

  char cLogLevel[PROPERTY_VALUE_MAX] = {"0"};
  NSCam::Utils::Properties::property_get("vendor.debug.camera.log", cLogLevel,
                                         "0");
  mLogLevel = atoi(cLogLevel);
  if (mLogLevel == 0) {
    NSCam::Utils::Properties::property_get("vendor.debug.camera.log.FDNode",
                                           cLogLevel, "0");
    mLogLevel = atoi(cLogLevel);
  }

  mTraceLevel = NSCam::Utils::Properties::property_get_int32(
      "vendor.systrace.camera.FDTrace", 0);

#ifdef MTKCAM_FD_PERIOD
  mConfigPeriod = mFDPeriod = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.FDPeriod", MTKCAM_FD_PERIOD);
#else
  mConfigPeriod = mFDPeriod = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.FDPeriod", 33);
#endif

  mForceFDEnable = NSCam::Utils::Properties::property_get_bool(
      "persist.vendor.debug.camera3.ForceFDOn", false);
  mVendorFdFps = -1;
  int secType = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.SecureFD", 0);
  switch (secType) {
    case 0:
      mSecureMemType = SecType::mem_normal;
      break;
    case 1:
      mSecureMemType = SecType::mem_protected;
      break;
    case 2:
      mSecureMemType = SecType::mem_secure;
      break;
    default:
      mSecureMemType = SecType::mem_normal;
  }
  // The proportion of the face in the preview screen
  mVisiblePercentThreshold = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.fd.visiblePercentThreshold", 80);
  mFilterFaceOnAA =  NSCam::Utils::Properties::property_get_bool(
      "vendor.debug.camera.fd.filterFaceOnAA", false);
}

/******************************************************************************
 *
 ******************************************************************************/
FdProcessor::~FdProcessor() {
  MY_LOGD("FdProcessor -");
}

MVOID
FdProcessor::syncMainCamRipRop() {
  if (misMainFD) return;
  if (mpDetectedFaces->number_of_faces != 1) return;

  // Query FD result of main cam from FD container
  MtkCameraFaceMetadata mainCamFaceMeta;
  MINT64 tolerance_ns = 100000000;  // 100 ms
  getResultFromFdContainer(mDupImage.timestamp, tolerance_ns, &mainCamFaceMeta);

  // Sync RIP/ROP of main cam to slave cam if both detected face is one
  if (mainCamFaceMeta.number_of_faces == 1 &&
      mpDetectedFaces->number_of_faces == 1) {
    for (unsigned int i = 0; i < mpDetectedFaces->number_of_faces; i++) {
      // Can expand any parameter of FD result
      mpDetectedFaces->fld_rip[i] = mpDetected3AFaces->fld_rip[i] =
        mainCamFaceMeta.fld_rip[i];
      mpDetectedFaces->fld_rop[i] = mpDetected3AFaces->fld_rop[i] =
        mainCamFaceMeta.fld_rop[i];
      mpDetectedFaces->fa_cv[i] = mpDetected3AFaces->fa_cv[i] =
        mainCamFaceMeta.fa_cv[i];
    }
    MY_LOGD_IF(mLogLevel, "master frame:%d, slave frame:%d, "
      "RIP/ROP/CV: (%d, %d)/(%d, %d)/(%d, %d)",
      mainCamFaceMeta.magicNo, mpDetectedFaces->magicNo,
      mainCamFaceMeta.fld_rip[0], mpDetectedFaces->fld_rip[0],
      mainCamFaceMeta.fld_rop[0], mpDetectedFaces->fld_rop[0],
      mainCamFaceMeta.fa_cv[0], mpDetectedFaces->fa_cv[0]);
  }
}

MINT32
FdProcessor::setFDInfo(MtkCameraFaceMetadata* meta, bool isUI) {
  if (isUI) {
    // copy fd info to fd container
    if (mSkipStoreFDData == false && quickSwitchDelayFrames == 0) {
      writeResultToFdContainer(meta);
      // If it is capture request, put result into isp container
      if (isStillCapture) {
        writeResultToFdContainer_ISP(meta);
      }
    } else if (mSkipStoreFDData == false && quickSwitchDelayFrames > 0) {
      MY_LOGD_IF(mLogLevel, "remaining delay frame: %d",
        quickSwitchDelayFrames);
    }
    return 0;
  }
  // set hal 3A
  if (mp3AHal) {
    if (meta->number_of_faces > 0) {
      CAT_LOGD("[CAT][FD] sensor_index:%d FrameNum:%d "
        "Rect_0:%d Rect_1:%d Rect_2:%d Rect_3:%d",
        mOpenId, meta->magicNo,
        meta->faces[0].rect[0], meta->faces[0].rect[1],
        meta->faces[0].rect[2], meta->faces[0].rect[3]);
    }
    MY_LOGI_IF(mLogLevel, "set 3A fd info");
    mp3AHal->setFDInfo(meta, mtk::hal3a::kForceEnable);
  }
  if (mpIspHal) {
    MY_LOGI_IF(mLogLevel, "set ISP fd info");
    mpIspHal->setFDInfo(meta, true /* enable FD */);
  }
  // set valid fd info to stereo fd provider when vsdof mode
  if (mpStereoFDProvider && !isUI) {
    mpStereoFDProvider->setFDInfo(meta->magicNo, *meta);
    MY_LOGI_IF(mLogLevel, "set Stereo fd info, frame:%d", meta->magicNo);
  }
  if (mpAISegHal) {
    MY_LOGI_IF(mLogLevel, "set AISeg fd info");
    mpAISegHal->setFDinfo(meta);
  }
  return 0;
}

MINT32
FdProcessor::calculateRotateDegree(MINT32& PhoneDevRot) {
  NSCam::Utils::SensorData acceDa;
  MBOOL acceDaVd =
      mpSensorProvider->getLatestSensorData(SENSOR_TYPE_ACCELERATION, acceDa);

  if (acceDaVd && acceDa.timestamp) {
    float X, Y, Z;
    float OneEightyOverPi = 57.29577957855f;
    float magnitude;
    float angle;
    int ori = 0;
    X = -(acceDa.acceleration[0]);
    Y = -(acceDa.acceleration[1]);
    Z = -(acceDa.acceleration[2]);
    magnitude = X * X + Y * Y;
    if (mLogLevel) {
      MY_LOGD("Acc(%f,%f,%f,%" PRId64 ")", acceDa.acceleration[0],
              acceDa.acceleration[1], acceDa.acceleration[2], acceDa.timestamp);
    }
    if (magnitude * 4 >= Z * Z) {
      angle = atan2(-Y, X) * OneEightyOverPi;
      ori = 180 - round(angle);

      while (ori >= 360) {
        ori -= 360;
      }
      while (ori < 0) {
        ori += 360;
      }

      MY_LOGD_IF(mLogLevel, "angle : %d", ori);
      if (ori >= 45 && ori < 135) {
        ori = 90;
      } else if (ori >= 135 && ori < 225) {
        ori = 180;
      } else if (ori >= 225 && ori < 315) {
        ori = 270;
      } else {
        ori = 0;
      }
      MY_LOGD_IF(mLogLevel, "grotation : %d", ori);
      PhoneDevRot = ori + mSensorRot;
      return true;
    } else {
      MY_LOGW_IF(mLogLevel, "magnitude too small, cannot trust");
    }
  }
  return false;
}

MVOID
FdProcessor::RunFaceDetection() {
  MINT32 RotateInfo = 0;
  MINT32 ret = false;
  MUINT8* pDstY = NULL;
  MINT32 Duration = 0;  // ms, use it to control FD fps
  if (mpSensorProvider != NULL) {
    ret = calculateRotateDegree(RotateInfo);
    MY_LOGD_IF(mLogLevel, "status : %d, after calculateRotateDegree : %d", ret,
               RotateInfo);
  } else {
    RotateInfo = 360;
  }
  MY_LOGI_IF(mLogLevel, "rotatetion : %d, sensor facing : %d", RotateInfo,
             mSensorFacing);
  if (ret) {
    if (mSensorFacing == MTK_LENS_FACING_BACK) {
    } else if (mSensorFacing == MTK_LENS_FACING_FRONT) {
      RotateInfo = -RotateInfo;
    } else {
      RotateInfo = 360;
    }
    while (RotateInfo < 0) {
      RotateInfo += 360;
    }
    while (RotateInfo >= 360) {
      RotateInfo -= 360;
    }
    mprvDegree = RotateInfo;
  } else {
    RotateInfo = mprvDegree;
  }
  MY_LOGD_IF(mLogLevel, "after calculate rot : %d", RotateInfo);

  int srcWidth = mDupImage.w;
  int srcHeight = mDupImage.h;
  int numFace = 0;
  int FDRet = 0;
  MINT32 AEStable = 1;

  // Fill in FDStrategy init param
  struct StrategyInitParam strategyInitParam;
  strategyInitParam.srcWidth = srcWidth;
  strategyInitParam.srcHeight = srcHeight;
  strategyInitParam.srcStride = mDupImage.pImg->getBufStridesInBytes(0);
  strategyInitParam.workingBuffer = nullptr;
  strategyInitParam.workBufSize = 0;
  strategyInitParam.currentMode = mCurrentMode;
  strategyInitParam.fldNum = LANDMARK_NUM;
  strategyInitParam.isNormalWorld = (!misSecure);
  strategyInitParam.camFov = mSensorFov;
  strategyInitParam.camId = mOpenId;

  if (mImageWidth == 0 || mImageHeight == 0) {
    FDRet |= mpFDStrategy->init(&strategyInitParam);
  } else if (mImageWidth != srcWidth || mImageHeight != srcHeight) {
    FDRet |= mpFDStrategy->reset(&strategyInitParam);
  }
  if (FDRet) {
    MY_LOGW("Init Failed!! FD status : %d", FDRet);
    return;
  }
  mImageWidth = srcWidth;
  mImageHeight = srcHeight;

  MINT32 isDoFD = 0;

  if (mLastFrameTime != 0) {
    Duration = (mDupImage.timestamp - mLastFrameTime) / 1000000;
    mFDCountTime += Duration;
  }
  // FD patch for Cshot ++
  if (Duration <= 0 || mFDCountTime > (mFDPeriod * 10)) {
    // wrong timestamp(maybe zsl mode) or worng count time
    // reset count time for FD work normally
    MY_LOGI("check FD frame timestamp : %ld", mDupImage.timestamp);
    MY_LOGI("check FD count : %d, duration : %d", mFDCountTime, Duration);
    mFDCountTime = mFDPeriod;
  }
  // FD patch for Cshot --
  if (mFDCountTime >= mFDPeriod) {
    isDoFD = 1;
  }
  MY_LOGI_IF(mLogLevel, "FD frame timestamp : %ld", mDupImage.timestamp);
  MY_LOGI_IF(mLogLevel, "FD count : %d, duration : %d", mFDCountTime, Duration);

  if (mFdDoCounter == 0) {
    mFdStartTime = mDupImage.timestamp;
  }

  if (isDoFD || mLastFrameTime == 0) {
    MY_LOGD_IF(mLogLevel, "halFDDo In.");

    pDstY = reinterpret_cast<MUINT8*>(mDupImage.AddrY);
    if (mp3AHal) {
      mtk::hal3a::mtk_hal3a_info hal3AInfo;
      mp3AHal->get3AInfo(&hal3AInfo);
      AEStable = hal3AInfo.ae_info.is_ae_stable;
      MY_LOGD_IF(mLogLevel, "AE Stable : %d", AEStable);
    }
    if (mFirstUpdate) {
      mTemporalFOVChange = static_cast<MUINT8>(
        (static_cast<MFLOAT>(mUIcropRegion.s.w) / mFDYUVCropUI.s.w) * 100);
    }
    MY_LOGD_IF(mLogLevel, "FOV change: %d", mTemporalFOVChange);
    mFDYUVCropUI = mUIcropRegion;
    // Do FD
    struct StrategyInputParam Param;
    Param.AddrY = reinterpret_cast<MUINT8*>(mDupImage.AddrY);
    Param.AddrUV = reinterpret_cast<MUINT8*>(mDupImage.AddrUV);
    Param.RotateInfo = RotateInfo;
    Param.AEStable = AEStable;
    Param.gammaType = mDupImage.gammaIndex;
    Param.lvdata = mDupImage.lvdata;
    Param.FD_Y = mDupImage.FD_Y;
    Param.FD_UV = mDupImage.FD_UV;
    Param.sensorSize = mSensorSize;
    Param.tgCrop = mcropRegion;
    Param.fovRatio_W = mFovRatioW;
    Param.fovRatio_H = mFovRatioH;
    Param.temporalFOVChange = mTemporalFOVChange;
    Param.fdStatus = HalFDStatus::FULL;
    Param.sensorStreamingNum = 1;
    if (mConcurStreamSensor > 1) {
      Param.fdStatus =
        (misMainFD)?
        mainFDStatus[mCurrentFDHWStatus] :
        subFDStatus[mCurrentFDHWStatus];

      if (mCurrentFDHWStatus == 1) {
        Param.sensorStreamingNum = mConcurStreamSensor;
      }
    }

    // reset face number
    mpDetectedFaces->number_of_faces = 0;
    mpDetected3AFaces->number_of_faces = 0;
    Param.pFaceResult = mpDetectedFaces.get();
    Param.p3AFaceResult = mpDetected3AFaces.get();

    bool fdDoSucceed = mpFDStrategy->runFDByStrategy(&Param);

    if (!fdDoSucceed) {
      mpFDStrategy->reset(&strategyInitParam);
      return;
    }
    mFdDoCounter++;
    if (mFdDoCounter == 60 || mbNeedReCount) {
      mFdEndTime = (mbNeedReCount)? mLastFrameTime : mDupImage.timestamp;
      if (mFdEndTime > mFdStartTime) {
        float fps = mFdDoCounter * 1000.0f
        / ((mFdEndTime - mFdStartTime) / 1000000);
        CAT_LOGD("[CAT][FD] sensor_index:%d FD_FPS:%f", mOpenId, fps);
      }
      mbNeedReCount = false;
      mFdDoCounter = 0;
    }
    mFDCountTime = (mFDCountTime < mFDPeriod) ? 0 : (mFDCountTime - mFDPeriod);
    numFace = mpDetectedFaces->number_of_faces;

    MY_LOGD_IF(mLogLevel, "halFDDo Out.");

    // apply EIS margin and sensor size if use P1 direct FD yuv
    if (misDirectYuv) {
      MY_LOGD_IF(mLogLevel,
        "mActiveArray size:(%d, %d), Sensor2Active size:(%d, %d), "
        "mAppScalerCrop Size:(%d, %d), FD UI crop Size:(%d, %d)",
        mActiveArray.s.w, mActiveArray.s.h,
        mSensorSize2Active.w, mSensorSize2Active.h,
        mAppScalerCrop.s.w, mAppScalerCrop.s.h,
        mFDYUVCropUI.s.w, mFDYUVCropUI.s.h);
      for (int i = 0; i < mpDetectedFaces->number_of_faces; i++) {
        for (int j = 0; j < 4; j++) {
          if (mbCalculateP1FD && !mIsDualZoom && !mIsEisOn
              && mActiveArray.s.w > mSensorSize.w
              && mActiveArray.s.h > mSensorSize.h) {
            mpDetectedFaces->faces[i].rect[j] =
              mpDetectedFaces->faces[i].rect[j] *
              mActiveArray.s.w / mSensorSize2Active.w;
          }
        }
      }
    }
    if (mIsEisOn && m3rdPartyEisMargin > 0) {
      for (int i = 0; i < mpDetectedFaces->number_of_faces; i++) {
        MSize faceSize;
        faceSize.w = (mpDetectedFaces->faces[i].rect[2] -
                      mpDetectedFaces->faces[i].rect[0]);
        faceSize.h = (mpDetectedFaces->faces[i].rect[3] -
                      mpDetectedFaces->faces[i].rect[1]);
        MSize faceExpandSize;
        faceExpandSize.w = faceSize.w * (100 + m3rdPartyEisMargin) / 100;
        faceExpandSize.h = faceSize.h * (100 + m3rdPartyEisMargin) / 100;

        mpDetectedFaces->faces[i].rect[0] -=
          (faceExpandSize.w - faceSize.w) / 2;
        mpDetectedFaces->faces[i].rect[1] -=
          (faceExpandSize.h - faceSize.h) / 2;
        mpDetectedFaces->faces[i].rect[2] +=
          (faceExpandSize.w - faceSize.w) / 2;
        mpDetectedFaces->faces[i].rect[3] +=
          (faceExpandSize.h - faceSize.h) / 2;
      }
    }

    if (mLogLevel) {
      if (numFace == 0 && mFaceDetected == true) {
        MY_LOGD("Face not found");
        mFaceDetected = false;
      } else if (numFace > 0 && mFaceDetected == false) {
        MY_LOGD("Face found");
        mFaceDetected = true;
      }
    }

    {
      MUINT32 faceArea = 0;
      for (int i = 0; i < mpDetectedFaces->number_of_faces; i++) {
        faceArea += (mpDetectedFaces->faces[i].rect[2] -
                     mpDetectedFaces->faces[i].rect[0]) *
                    (mpDetectedFaces->faces[i].rect[3] -
                     mpDetectedFaces->faces[i].rect[1]);
      }
      mFaceRatio = static_cast<float>(faceArea) / (2000.0 * 2000.0);
      MY_LOGD_IF(mLogLevel, "faceArea = %d, mFaceRatio = %f", faceArea,
                 mFaceRatio);
    }

    // if main FD, update main cam face size
    int totalWidth = 0;
    int totalHeight = 0;
    for (int i = 0; i < numFace; i++) {
      totalWidth +=
        mpDetected3AFaces->faces[i].rect[2] -
        mpDetected3AFaces->faces[i].rect[0];
      totalHeight +=
        mpDetected3AFaces->faces[i].rect[3] -
        mpDetected3AFaces->faces[i].rect[1];
    }
    if (misMainFD && numFace > 0) {
      FD_MainCamInfo* pInfo = FD_MainCamInfo::getInstance();
      // (w + h)/2
      pInfo->updateMainCamFaceSize(
        (totalWidth + totalHeight) / (2 * numFace));
      MY_LOGD_IF(mLogLevel,
        "[updateMainCamFaceSize] totalWidth: %d, totalHeight: %d, "
        "numFace: %d", totalWidth, totalHeight, numFace);
    }

    mpDetected3AFaces->ImgWidth = mpDetectedFaces->ImgWidth = srcWidth;
    mpDetected3AFaces->ImgHeight = mpDetectedFaces->ImgHeight = srcHeight;
    mpDetected3AFaces->timestamp = mpDetectedFaces->timestamp =
        mDupImage.timestamp;
    mpDetected3AFaces->magicNo = mpDetectedFaces->magicNo = mLastFrameNo;
    mpDetected3AFaces->sensorMode = mpDetectedFaces->sensorMode =
        mSensorMode;

    // Initialize visible percent to 100
    for (int i = 0; i < mpDetectedFaces->number_of_faces; ++i) {
      mpDetectedFaces->visible_percent[i] = 100;
      mpDetected3AFaces->visible_percent[i] = 100;
    }

    syncMainCamRipRop();

    // set FD result to fd container、hal3A、halisp、stereoFDProxy
    mCoordTransform->convertResult(mpDetectedFaces.get(), mUIcropRegion,
                                   "/UI Crop region/");
    // set FD result to fd container
    setFDInfo(mpDetectedFaces.get(), true);

    bool doEISSuccess = false;
    if (mIsEisOn && m3rdPartyEisMargin == 0) {
      auto eisCropInfo = mpEISCache->getEISCrop();

      // Check eisCropInfo
      if (eisCropInfo.warpInSize.w > 0 && eisCropInfo.warpInSize.h > 0 &&
          eisCropInfo.warpOutSize.w > 0 && eisCropInfo.warpOutSize.h > 0) {
        MY_LOGD_IF(mLogLevel, "EIS warpInCrop(%d, %d, %dx%d), "
          "warpInSize(%dx%d), warpOutCrop(%f, %f, %fx%f), warpOutSize(%dx%d)",
          eisCropInfo.warpInCrop.p.x, eisCropInfo.warpInCrop.p.y,
          eisCropInfo.warpInCrop.s.w, eisCropInfo.warpInCrop.s.h,
          eisCropInfo.warpInSize.w, eisCropInfo.warpInSize.h,
          eisCropInfo.warpOutCrop.p.x, eisCropInfo.warpOutCrop.p.y,
          eisCropInfo.warpOutCrop.s.w, eisCropInfo.warpOutCrop.s.h,
          eisCropInfo.warpOutSize.w, eisCropInfo.warpOutSize.h);
        mCoordTransform->revertResult(mpDetectedFaces.get(), mUIcropRegion,
                                      "/UI Crop region/");
        // transform fd result from tg domain to eis warp in buffer domain
        int resizeScaleW_x100 =
          eisCropInfo.warpInCrop.s.w * 100 / eisCropInfo.warpInSize.w;
        int resizeScaleH_x100 =
          eisCropInfo.warpInCrop.s.h * 100 / eisCropInfo.warpInSize.h;
        MRect fdCropOnWarpIn;
        fdCropOnWarpIn.s.w = mcropRegion.s.w * 100 / resizeScaleW_x100;
        fdCropOnWarpIn.s.h = mcropRegion.s.h * 100 / resizeScaleH_x100;
        fdCropOnWarpIn.p.x =
          (eisCropInfo.warpInSize.w - fdCropOnWarpIn.s.w) / 2;
        fdCropOnWarpIn.p.y =
          (eisCropInfo.warpInSize.h - fdCropOnWarpIn.s.h) / 2;

        MY_LOGD_IF(mLogLevel, "fdCropOnWarpIn(%d, %d, %dx%d)",
          fdCropOnWarpIn.p.x, fdCropOnWarpIn.p.y,
          fdCropOnWarpIn.s.w, fdCropOnWarpIn.s.h);

        mCoordTransform->convertResult(mpDetectedFaces.get(), fdCropOnWarpIn,
                                       "/EIS Buffer domain/");
        doEISSuccess = mCoordTransform->eisWarpTransform(mpEISCache,
                                                         mAppScalerCrop,
                                                         mpDetectedFaces.get());
        if (!doEISSuccess) {
          MY_LOGW("Do EIS warp transform failed!");
          mCoordTransform->revertResult(mpDetectedFaces.get(), fdCropOnWarpIn,
                                        "/EIS Buffer domain/");
          setFDInfo(mpDetectedFaces.get(), true);
        }
      } else {
        MY_LOGW("Invalid eis crop info, skip eis warp transform!");
      }
    }

    // for multicam
    if (!(mIsEisOn && doEISSuccess)) {
      if (abs(mDegreeRatioW - 1.0f) >= 0.05f) {
      // multizoom mode without SAT algorithm,
      // should return result in main cam active array domain
      MRect mainCamUICrop;
      MRect mainCamActiveArray;
      mainCamActiveArray.p.x = 0;
      mainCamActiveArray.p.y = 0;
      mainCamActiveArray.s.w =
        mAppScalerCrop.s.w + (mAppScalerCrop.p.x * 2);
      mainCamActiveArray.s.h =
        mAppScalerCrop.s.h + (mAppScalerCrop.p.y * 2);
      CoordinateTransform::MainUICropParam param {
        mainCamActiveArray, mAppScalerCrop, mcropRegion,
        mSensorSize, mDegreeRatioW, mDegreeRatioH};

      mCoordTransform->calculateMainCamUICrop(param, mainCamUICrop);
      if (mFscEnable && !mIsEisOn) {
        // Apply the FSC scale ratio to UI crop
        MY_LOGD_IF(mLogLevel, "FscScaleRatio:%f", mFscScaleRatio);
        mainCamUICrop.s.w /= mFscScaleRatio;
        mainCamUICrop.s.h /= mFscScaleRatio;
        mainCamUICrop.p.x = (mainCamActiveArray.s.w - mainCamUICrop.s.w) / 2;
        mainCamUICrop.p.y = (mainCamActiveArray.s.h - mainCamUICrop.s.h) / 2;
      }
      mCoordTransform->revertResult(mpDetectedFaces.get(), mUIcropRegion,
                                    "/UI Crop region/");
      mCoordTransform->convertResult(mpDetectedFaces.get(), mainCamUICrop,
                                     "/Base Cam Active Array/");
      }
    }

    mCoordTransform->convertResult(mpDetected3AFaces.get(), mcropRegion,
                                   "/TG Crop region/");

    if (mFilterFaceOnAA) {
      filterFaceNotInPreviewOnAA();
    } else {
      filterFaceNotInPreview();
    }
    setFDInfo(mpDetected3AFaces.get(), false);

    mFirstUpdate = 1;
  }
  if (mDupImage.timestamp > mLastFrameTime) {
    mLastFrameTime = mDupImage.timestamp;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
FdProcessor::init(IDetectInitParams const& params) {
  BaseDetectProcessor::init(params);
  std::string name{"FDProcessor"};
  name.append(std::to_string(mOpenId));
  auto ret =
    pthread_setname_np(mWorkingThread.native_handle(), name.c_str());
  if (ret != 0) {
    MY_LOGW("pthread setname fail! error code: %d", ret);
  } else {
    MY_LOGI("Thread %s starts running", name.c_str());
  }
  mtkcam_perfctrl_set_affinity();

  mImageWidth = 0;
  mImageHeight = 0;
  mFirstUpdate = 0;
  mSensorMode = -1;
  mPrevSensorMode = -1;
  mprvDegree = 360;
  mLastFrameTime = 0;
  mFDCountTime = 0;
  mbInited = MTRUE;

  mp3AHal = mtk::hal3a::IHal3AFlowCtrl::createInstance(mOpenId);
  mpIspHal =
    mtk::ispcf::IHalISPAdapter::createInstance(mOpenId, CAMSYS_USER_ID);
  mpAISegHal = AisegHal::createInstance(mOpenId);

  mpDetectedFaces = std::make_shared<MtkCameraFaceMetadata>();
  mpDetectedFaces->number_of_faces = 0;

  mpDetected3AFaces = std::make_shared<MtkCameraFaceMetadata>();
  mpDetected3AFaces->number_of_faces = 0;

  // create fd container
  mpFDContainerWriter = IFDContainer::createInstance(
        LOG_TAG, IFDContainer::eFDContainer_Opt_Write);
  MY_LOGI("Clear all fd container data");
  if (mpFDContainerWriter != NULL) {
    mpFDContainerWriter->clearInfo();
  } else {
    MY_LOGW("Fail to create FDContainer with eFDContainer_Opt_Write");
  }
  mpFDContainerWriter_ISP = IFDContainer::createInstance(
        LOG_TAG, IFDContainer::eFDContainer_ISP_Opt_Write);
  if (!mpFDContainerWriter_ISP) {
    MY_LOGW("Fail to create FDContainer with eFDContainer_ISP_Opt_Write");
  }

  mpFDContainerReader = IFDContainer::createInstance(
        LOG_TAG, IFDContainer::eFDContainer_Opt_Read);
  if (!mpFDContainerReader) {
    MY_LOGW("Fail to create FDContainer with eFDContainer_Opt_Read");
  }

  mpFDContainerReader_ISP = IFDContainer::createInstance(
        LOG_TAG, IFDContainer::eFDContainer_ISP_Opt_Read);
  if (!mpFDContainerReader_ISP) {
    MY_LOGW("Fail to create FDContainer with eFDContainer_ISP_Opt_Read");
  }

  if (mpSensorProvider == NULL) {
    mpSensorProvider = SensorProvider::createInstance(LOG_TAG);

    if (mpSensorProvider != NULL) {
      MUINT32 interval = 60;

      if (mpSensorProvider->enableSensor(SENSOR_TYPE_ACCELERATION, interval)) {
        CAM_ULOGMD("enable SensorProvider success");
      } else {
        CAM_ULOGME("Enable SensorProvider fail");
      }
    }
  }

  {
    auto cameraInfo = mCameraInfoMap.at(mOpenId);
    {
      mActiveArray =
          MRect(MPoint(cameraInfo.activeArray[0], cameraInfo.activeArray[1]),
                MSize(cameraInfo.activeArray[2], cameraInfo.activeArray[3]));
      MY_LOGD("Active array(%d, %d, %dx%d)", mActiveArray.p.x,
               mActiveArray.p.y, mActiveArray.s.w, mActiveArray.s.h);
      mCoordTransform = CoordinateTransform::createInstance();
      mCoordTransform->setActiveArray(mActiveArray);
    }
    {
      mSensorFacing = cameraInfo.sensorFacing;
      MY_LOGI("sensor facing : %d", mSensorFacing);
    }
    {
      switch (cameraInfo.sensorTransform) {
        case NSCam::eTransform_ROT_90:
          mSensorRot = 90;
          break;
        case NSCam::eTransform_ROT_180:
          mSensorRot = 180;
          break;
        case NSCam::eTransform_ROT_270:
          mSensorRot = 270;
          break;
        default:
          mSensorRot = 0;
      }
      MY_LOGI("sensor orientation : %d", mSensorRot);
      if (mSensorFacing == MTK_LENS_FACING_BACK) {
        mSensorRot -= 90;
      } else if (mSensorFacing == MTK_LENS_FACING_FRONT) {
        mSensorRot -= 270;
      } else {
        mSensorRot = 0;
      }
    }
  }
  //
  MY_LOGD("FdProcessor Initialize done!");
}

/******************************************************************************
 *
 ******************************************************************************/
void
FdProcessor::uninit() {
  MY_LOGD("FDProcessor uninit start");
  BaseDetectProcessor::uninit();

  // Destroy FDStrategy instance
  if (mpFDStrategy != nullptr) {
    mpFDStrategy->uninit();
    mpFDStrategy = nullptr;
  }

  mImageWidth = 0;
  mImageHeight = 0;

  {
    std::unique_lock<std::mutex> _l(mConfigRWLock);
    //
    mpOutMetaStreamInfo_Result = nullptr;
    mpInMetaStreamInfo_Request = nullptr;
    mpInImageStreamInfo_Yuv = nullptr;
    mpHalImage_P1_Rrzo = nullptr;
  }

  mpDetectedFaces = nullptr;
  mpDetected3AFaces = nullptr;
  mp3AHal = nullptr;
  mpIspHal = nullptr;

  if (mpSensorProvider != NULL) {
    mpSensorProvider->disableSensor(SENSOR_TYPE_ACCELERATION);
    mpSensorProvider = NULL;
  }

  if (mpSecureImageBuffer != nullptr) {
    mpSecureImageBuffer->unlockBuf("FDTempSecBuf");
    mpSecureImageBuffer = nullptr;
  }

  mbInited = MFALSE;
  MY_LOGD("FDProcessor uninit done");
}

/******************************************************************************
 *
 ******************************************************************************/
void
FdProcessor::config(IDetectConfigParams const& params) {
  std::unique_lock<std::mutex> _l(mConfigRWLock);
  //
  mpInMetaStreamInfo_Request = params.inAppMeta;
  mpInMetaStreamInfo_P2Result = params.inHalMeta;
  mpInImageStreamInfo_Yuv = params.inImage;
  mpOutMetaStreamInfo_Result = params.outAppMeta;
  misDirectYuv = params.isDirectYuv;
  mDisplaySize = params.displaySize;
  mIsEarlyCallback = params.isEarlyCallback;
  // set to ISP
  MUINT32 source = misDirectYuv ? 0 : 1;
  mpIspHal->sendIspCtrl(kISPCtrl_SetFdSource, (MINTPTR)(&source), 0, 0,
                              0);
  mIsEisOn = params.isEisOn;
  mBaseSensorId = params.baseSensorId;
  mSensorFov = calculateSensorFov();
  //
  if (mIsEisOn) {
    mpEISCache = EISCache::getInstance();
    mpEISCache->init();
    mMtkEisMargin = params.mtkEisMargin;
    mCurrentMode = mMtkEisMargin;  // pass eis margin to algo
  }
  MY_LOGD("Open sensorId: %d, FOV: %d, Is EIS On: %d, eisMargin: %d, "
    "displaySize(%dx%d)", mOpenId, mSensorFov, mIsEisOn, mMtkEisMargin,
    mDisplaySize.w, mDisplaySize.h);
  //
  mFscEnable = params.isFscOn;
  if (params.isVsdof) {
    mIsVsdof = true;
    mIsVsdofDualFD = NSCam::Utils::Properties::property_get_bool(
      "vendor.camera.stereo.dualFD", false);
    if (StereoSettingProvider::isFDInfoNeeded()) {
      mpStereoFDProvider = StereoHAL::IStereoFDInfoProvider::getInstance();
    }
  } else {
    mIsVsdof = false;
  }
  // For customer to control FD fps by different scenarios
  mVendorFdFps = params.fdFps;
  if (mVendorFdFps <= 0 || mVendorFdFps > 30) {
    MY_LOGD("FD FPS is out of limitation, set to 30 FPS");
    mVendorFdFps = 30;
  }
  MY_LOGD("Target FD FPS is %d", mVendorFdFps);

  // create FD strategy
  mpFDStrategy = IFDStrategyFactory::createFDStrategy(params.strategyType);

  if (mpInImageStreamInfo_Yuv != nullptr) {
    misSecure = mpInImageStreamInfo_Yuv->isSecure();
    MY_LOGI("is FD in secure mode : %d", misSecure);
    if (mSecureMemType != SecType::mem_normal) {
      misSecure = true;
      mcam::IImageBufferAllocator::ImgParam imgParam(
          NSCam::eImgFmt_BLOB, MSize(640 * 640 * 3 / 2, 1),
          (mcam::eBUFFER_USAGE_HW_CAMERA_READ | mcam::eBUFFER_USAGE_SW_MASK));
      imgParam.secType = mSecureMemType;
      mpSecureImageBuffer =
          mcam::IImageBufferAllocator::alloc("FdProcessor",
                                             "FDTempSecBuf",
                                             imgParam);

      if (!mpSecureImageBuffer->lockBuf(
              "FDTempSecBuf",
              (mcam::eBUFFER_USAGE_HW_CAMERA_READ |
              mcam::eBUFFER_USAGE_SW_MASK))) {
        MY_LOGE("lock Secure Buffer failed\n");
      }
      MY_LOGD("Property set, allocate new secure buffer to debug");
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
MVOID
FdProcessor::ReturnCustomResult(IMetadata* pOutMetadataResult,
                              MtkCameraFaceMetadata* pFaceMeta,
                              float FaceRatio) {
  // return custom vendor tag result
  // sample 1: return one value
  /*
   * IMetadata::IEntry tag1(CUSTOM_TAG1);
   * tag1.push_back(<data>, Type2Type<MINT32>()); // MINT32 is data type
   * pOutMetadataResult->update(CUSTOM_TAG1, tag1);
   * */

  // sample 2 : return a array
  /*
   * IMetadata::IEntry tag2(CUSTOM_TAG2);
   * forloop
   * {
   *     tag2.push_back(<data>, Type2Type<MINT32>()); // MINT32 is data type
   * }
   * pOutMetadataResult->update(CUSTOM_TAG2, tag2);
   * */
}

/******************************************************************************
 *
 ******************************************************************************/
MVOID
FdProcessor::ReturnFDResult(IMetadata* pOutMetadataResult,
                          IMetadata* pInpMetadataRequest) {
  MRect cropRegion;
  MRect face_rect;
  MINT32 face_landmark;
  MINT32 face_id;
  MUINT8 face_score;
  MINT32 FDEn = 0;
  MINT32 SDEn = 0;
  MUINT8 FDMode = MTK_STATISTICS_FACE_DETECT_MODE_OFF;
  bool bMultiZoomMode = false;
  bool isSatEnable = false;

  int fake_face = (mLogLevel >= 0x11);

  {
    pInpMetadataRequest->burstRead([&](const IMetadata::BurstEntry &entry) {
      entry.readEntry<MUINT8>(MTK_STATISTICS_FACE_DETECT_MODE, FDMode);
      if (FDMode != MTK_STATISTICS_FACE_DETECT_MODE_OFF) {
        FDEn = 1;
      }
      MINT32 SDMode = MTK_FACE_FEATURE_SMILE_DETECT_MODE_OFF;
      entry.readEntry<MINT32>(MTK_FACE_FEATURE_SMILE_DETECT_MODE, SDMode);
      if (SDMode != MTK_FACE_FEATURE_SMILE_DETECT_MODE_OFF) {
        SDEn = 1;
      }

      MINT32 multiFeatureMode = -1;
      entry.readEntry<MINT32>(MTK_MULTI_CAM_FEATURE_MODE, multiFeatureMode);
      if ((multiFeatureMode == MTK_MULTI_CAM_FEATURE_MODE_ZOOM) ||
          (multiFeatureMode == MTK_MULTI_CAM_FEATURE_MODE_VSDOF)) {
        bMultiZoomMode = true;
      }
      return 0;
    });
    /**
     * for 3rd party multi zoom algo
     */
    // if (bMultiZoomMode) isSatEnable = true;
  }
  FDEn = (FDEn || mForceFDEnable) && !isSatEnable;

  pOutMetadataResult->burstWrite([&](IMetadata::BurstEntry &entry) {
    if (SDEn) {
      // algo doesn't support smile detection anymore, return 0
      entry.writeEntry<MINT32>(MTK_FACE_FEATURE_SMILE_DETECT_RESULT, 0);
    }

    MtkCameraFaceMetadata* pFaceInfo = mpDetectedFaces.get();

    if (FDEn) {
      if (!mFirstUpdate) {
        MY_LOGW("Cannot get first detection result, set face num to 0...");
        mpDetectedFaces->number_of_faces = 0;
      }

      std::vector<MRect> faceRects;
      std::vector<MINT32> faceIDs;
      std::vector<MUINT8> faceScores;
      std::vector<MINT32> faceInfos;
      std::vector<MINT32> faceLMs;
      MUINT32 LM_Num = pFaceInfo->number_of_faces > LANDMARK_NUM
                     ? LANDMARK_NUM
                     : pFaceInfo->number_of_faces;
      for (unsigned int i = 0; i < pFaceInfo->number_of_faces; i++) {
        if (pFaceInfo->visible_percent[i] < mVisiblePercentThreshold) {
          continue;  // out of preview FOV, skip this face
        }
        if (pFaceInfo->faces[i].score > 100) {
          pFaceInfo->faces[i].score = 100;
        }
        // emplace_back Rectangles
        MRect face_rect;
        face_rect.p.x = pFaceInfo->faces[i].rect[0];  // Left
        face_rect.p.y = pFaceInfo->faces[i].rect[1];  // Top
        face_rect.s.w = pFaceInfo->faces[i].rect[2];  // Right
        face_rect.s.h = pFaceInfo->faces[i].rect[3];  // Bottom
        faceRects.emplace_back(face_rect);
        // emplace_back Scores
        faceScores.emplace_back(pFaceInfo->faces[i].score);
        // emplace_back IDs
        faceIDs.emplace_back(pFaceInfo->faces[i].id);
        if (i > LM_Num) continue;
        // Add additional metadata
        faceInfos.emplace_back(pFaceInfo->fld_rop[i]);
        faceInfos.emplace_back(pFaceInfo->fld_rip[i]);
        faceInfos.emplace_back(pFaceInfo->leyex0[i]);
        faceInfos.emplace_back(pFaceInfo->leyey0[i]);
        faceInfos.emplace_back(pFaceInfo->leyex1[i]);
        faceInfos.emplace_back(pFaceInfo->leyey1[i]);
        faceInfos.emplace_back(pFaceInfo->reyex0[i]);
        faceInfos.emplace_back(pFaceInfo->reyey0[i]);
        faceInfos.emplace_back(pFaceInfo->reyex1[i]);
        faceInfos.emplace_back(pFaceInfo->reyey1[i]);
        faceInfos.emplace_back(pFaceInfo->mouthx0[i]);
        faceInfos.emplace_back(pFaceInfo->mouthy0[i]);
        faceInfos.emplace_back(pFaceInfo->mouthx1[i]);
        faceInfos.emplace_back(pFaceInfo->mouthy1[i]);
        faceInfos.emplace_back(pFaceInfo->nosex[i]);
        faceInfos.emplace_back(pFaceInfo->nosey[i]);

        faceInfos.emplace_back(pFaceInfo->leyeux[i]);
        faceInfos.emplace_back(pFaceInfo->leyeuy[i]);
        faceInfos.emplace_back(pFaceInfo->leyedx[i]);
        faceInfos.emplace_back(pFaceInfo->leyedy[i]);
        faceInfos.emplace_back(pFaceInfo->reyeux[i]);
        faceInfos.emplace_back(pFaceInfo->reyeuy[i]);
        faceInfos.emplace_back(pFaceInfo->reyedx[i]);
        faceInfos.emplace_back(pFaceInfo->reyedy[i]);

        faceInfos.emplace_back(pFaceInfo->fa_cv[i]);
        // emplace_back Landmarks
        faceLMs.emplace_back((pFaceInfo->leyex0[i] +
                              pFaceInfo->leyex1[i]) >> 1);
        faceLMs.emplace_back((pFaceInfo->leyey0[i] +
                              pFaceInfo->leyey1[i]) >> 1);
        faceLMs.emplace_back((pFaceInfo->reyex0[i] +
                              pFaceInfo->reyex1[i]) >> 1);
        faceLMs.emplace_back((pFaceInfo->reyey0[i] +
                              pFaceInfo->reyey1[i]) >> 1);
        faceLMs.emplace_back((pFaceInfo->mouthx0[i] +
                              pFaceInfo->mouthx1[i]) >> 1);
        faceLMs.emplace_back((pFaceInfo->mouthy0[i] +
                              pFaceInfo->mouthy1[i]) >> 1);
      }
      entry.writeEntries<MRect>(MTK_STATISTICS_FACE_RECTANGLES,
                               faceRects.data(), faceRects.size());
      entry.writeEntries<MUINT8>(MTK_STATISTICS_FACE_SCORES,
                               faceScores.data(), faceScores.size());
      entry.writeEntries<MINT32>(MTK_STATISTICS_FACE_IDS,
                               faceIDs.data(), faceIDs.size());
      entry.writeEntries<MINT32>(MTK_FACE_FEATURE_FACE_ADDITIONAL_RESULT,
                               faceInfos.data(), faceInfos.size());
      entry.writeEntries<MINT32>(MTK_STATISTICS_FACE_LANDMARKS,
                               faceLMs.data(), faceLMs.size());
      // for customer
      ReturnCustomResult(pOutMetadataResult, mpDetectedFaces.get(), mFaceRatio);
    }
  });
}

static void getImageCrop(MRect& cropRegion, MSize& imgSize) {
  MINT32 oldCropW, oldCropH;
  oldCropW = cropRegion.s.w;
  oldCropH = cropRegion.s.h;
  if ((cropRegion.s.w * imgSize.h) >
      (cropRegion.s.h * imgSize.w)) {  // pillarbox
    // MY_LOGD("pillarbox");
    cropRegion.s.w = div_round(cropRegion.s.h * imgSize.w, imgSize.h);
    cropRegion.p.x = cropRegion.p.x + ((oldCropW - cropRegion.s.w) >> 1);
  } else if ((cropRegion.s.w * imgSize.h) <
             (cropRegion.s.h * imgSize.w)) {  // letterbox
    // MY_LOGD("letterbox");
    cropRegion.s.h = div_round(cropRegion.s.w * imgSize.h, imgSize.w);
    cropRegion.p.y = cropRegion.p.y + ((oldCropH - cropRegion.s.h) >> 1);
  }
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
MINT32
FdProcessor::calculateP1FDCrop(IMetadata* pInpMetadataHalResult,
                             StreamId_T streamId) {
  std::unordered_map<NSCam::StreamId_T, std::pair<MRect, MSize>> streamCropMap;
  bool getP1CropSucceed =
      NSCam::v3::Meta2CropAndDstSize(pInpMetadataHalResult, streamCropMap);
  mbCalculateP1FD = false;
  if (mSensorMode != -1 && getP1CropSucceed) {
    if (mPrevSensorMode != mSensorMode) {
      MY_LOGD("update sensor mode : %d", mSensorMode);
      HwTransHelper trans(mOpenId);
      if (!trans.getMatrixToActive(mSensorMode, mSensor2Active)) {
        return false;
      }
      mPrevSensorMode = mSensorMode;
    }
    auto iter = streamCropMap.find(streamId);
    if (iter == streamCropMap.end()) {
      MY_LOGE("Cannot get P1 FD crop region!");
      return false;
    }
    MRect FDYUVCrop = iter->second.first;

    MY_LOGD_IF(mLogLevel, "fdyuv CropRegion: p.x:%d, p.y:%d, s.w:%d, s.h:%d",
               FDYUVCrop.p.x, FDYUVCrop.p.y, FDYUVCrop.s.w, FDYUVCrop.s.h);
    mSensor2Active.transform(mSensorSize, mSensorSize2Active);
    mcropRegion = FDYUVCrop;
    mSensor2Active.transform(FDYUVCrop, mUIcropRegion);

    if (mFscEnable && !mIsEisOn) {
      // Apply the FSC scale ratio to UI crop
      mUIcropRegion.s.w /= mFscScaleRatio;
      mUIcropRegion.s.h /= mFscScaleRatio;
      mUIcropRegion.p.x = (mActiveArray.s.w - mUIcropRegion.s.w) / 2;
      mUIcropRegion.p.y = (mActiveArray.s.h - mUIcropRegion.s.h) / 2;
    }

    MY_LOGD_IF(mLogLevel, "UI: new CropRegion: p.x:%d, p.y:%d, s.w:%d, s.h:%d",
               mUIcropRegion.p.x, mUIcropRegion.p.y, mUIcropRegion.s.w,
               mUIcropRegion.s.h);
    mbCalculateP1FD = true;
    return true;
  }
  return false;
}

/******************************************************************************
 *
 ******************************************************************************/
MVOID
FdProcessor::prepareFDParams(IMetadata* pInpMetadataRequest,
                           IMetadata* pInpMetadataHalResult,
                           MSize imgSize,
                           StreamId_T streamId) {
  mIsDualZoom = false;
  pInpMetadataRequest->burstRead([&](const IMetadata::BurstEntry &entry) {
    int multicamMode = -1;
    entry.readEntry<MINT32>(MTK_MULTI_CAM_FEATURE_MODE, multicamMode);
    if (multicamMode == MTK_MULTI_CAM_FEATURE_MODE_ZOOM) {
      mIsDualZoom = true;
    }
    if (entry.readEntry<MRect>(MTK_SCALER_CROP_REGION, mUIcropRegion) != 0) {
      MY_LOGW("Get UI CropRegion Fail!");
    } else {
      mAppScalerCrop = mUIcropRegion;
    }
    float eisMargin = 0.0f;
    entry.readEntry<MFLOAT>(MTK_HALCORE_3RD_PARTY_EIS_MARGIN,
      eisMargin);
    m3rdPartyEisMargin = static_cast<int>(eisMargin);
    entry.readEntry<MINT32>(MTK_HALCORE_3RD_PARTY_EIS_OFFSET,
      m3rdPartyEisOffset.x, 0);
    entry.readEntry<MINT32>(MTK_HALCORE_3RD_PARTY_EIS_OFFSET,
      m3rdPartyEisOffset.y, 1);
    if (mIsEisOn && m3rdPartyEisMargin != 0) {
      mCurrentMode = static_cast<uint8_t>(m3rdPartyEisMargin);
    }
    return 0;
  });

  // burst read pInpMetadataHalResult
  int video = -1;
  bool isP2CropInfo = false;
  IMetadata::IEntry multiCamEntry =
    pInpMetadataHalResult->entryFor(MTK_MULTI_CAM_SYNC2A_MASTER_SLAVE);
  if (multiCamEntry.count() > 1) {
    mConcurStreamSensor = multiCamEntry.count();
  } else if (mIsVsdofDualFD) {
    mConcurStreamSensor = 2;
  } else {
    mConcurStreamSensor = 1;
  }

  // FSC
  if (mFscEnable) {
    IMetadata::IEntry fscEntry =
      pInpMetadataHalResult->entryFor(MTK_FSC_CROP_DATA);
    IMetadata::Memory metaMemory =
      fscEntry.itemAt(0, Type2Type<IMetadata::Memory>());
    FSC_CROPPING_DATA_STRUCT* cropData =
      const_cast<FSC_CROPPING_DATA_STRUCT*>(
        reinterpret_cast<const FSC_CROPPING_DATA_STRUCT*>(
                  metaMemory.array()));
    if (cropData != nullptr) {
      mFscScaleRatio = cropData->image_scale;
    } else {
      MY_LOGW("Get FSC crop data fail!");
    }
  }

  pInpMetadataHalResult->burstRead([&](const IMetadata::BurstEntry &entry) {
    entry.readEntry<MINT32>(MTK_PIPELINE_VIDEO_RECORD, video);
    if (mIsDualZoom) {
      // update prvSkipStoreFDData
      prvSkipStoreFDData = mSkipStoreFDData;
      if (!misMainFD) {
        mSkipStoreFDData = true;
      } else {
        mSkipStoreFDData = false;
      }
      // decrease quick switch delay frame num
      if (!mSkipStoreFDData && quickSwitchDelayFrames > 0) {
        quickSwitchDelayFrames--;
      } else if (mSkipStoreFDData) {
        quickSwitchDelayFrames = 5;
      }

      if (mFovRatio == 0.0) {
        entry.readEntry<MFLOAT>(MTK_DUALZOOM_FOV_RATIO, mFovRatio);
      }
      MPoint point;
      if (mShiftPoint.isOrigin() &&
          entry.readEntry<MPoint>(MTK_DUALZOOM_CENTER_SHIFT,
                                  mShiftPoint) == 0) {
        mShiftPoint.x =
            mActiveArray.p.x +
            ((mActiveArray.s.w - (mActiveArray.s.w / mFovRatio)) / 2) + point.x;
        mShiftPoint.y =
            mActiveArray.p.y +
            ((mActiveArray.s.h - (mActiveArray.s.h / mFovRatio)) / 2) + point.y;
      }
    }
    if (entry.readEntry<MRect>(MTK_P2NODE_FD_CROP_REGION,
                               mcropRegion) != 0) {
      MY_LOGD_IF(!mFirstUpdate, "no FDCrop from P2, use App scaler crop");
      mcropRegion = mUIcropRegion;
    } else {
      isP2CropInfo = true;
    }
    entry.readEntry<MINT32>(MTK_PIPELINE_VIDEO_RECORD, video);
    if (misDirectYuv) {
      if (entry.readEntry<MINT32>(MTK_FEATURE_FACE_APPLIED_TCY,
                                  mDupImage.gammaIndex) != 0) {
        MY_LOGW("Get gamma index fail!!!");
      }
      MY_LOGD_IF(mLogLevel, "applied gamma index : %d ", mDupImage.gammaIndex);
      IMetadata::Memory AEResult;
      if (entry.readEntry<IMetadata::Memory>(
            MTK_3A_AE_PERFRAME_RESULT,
            AEResult) != 0) {
        MY_LOGW("Get LV value fail!!!");
      } else {
        auto aeInfo =
          reinterpret_cast<const struct mtk_hal3a_ae_info*>(AEResult.array());
        if (aeInfo != nullptr) {
          mDupImage.lvdata = aeInfo->ae_lv_x10;
        } else {
          MY_LOGW("aeInfo is nullptr!");
        }
      }
      MY_LOGD_IF(mLogLevel, "Lv value : %d ", mDupImage.lvdata);
    }
    if (entry.readEntry(MTK_P1NODE_FRAME_START_TIMESTAMP,
                        mDupImage.timestamp) != 0) {
      MY_LOGW("Get timestamp fail!!!");
    }
    MY_LOGD_IF(mLogLevel, "frame start time : %" PRId64 " ",
               mDupImage.timestamp);
    if (entry.readEntry<MINT32>(MTK_P1NODE_SENSOR_MODE,
                                mSensorMode) != 0) {
      MY_LOGW("Get sensorMode fail!!!");
    }
    return 0;
  });
  if (mVendorFdFps > 0) {
    mFDPeriod = 1000 / mVendorFdFps;
  } else {
    mFDPeriod = mConfigPeriod;
  }

  bool useP1FDCrop =
    calculateP1FDCrop(pInpMetadataHalResult, streamId);
  // calculate fov ratio, update main cam id, fov, and fov ratio
  mFovRatioW = mcropRegion.s.w * 100 / mActiveArray.s.w;
  mFovRatioH = mcropRegion.s.h * 100 / mActiveArray.s.h;
  MY_LOGD_IF(mLogLevel,
    "cropRegion(%d, %d, %dx%d), activeArray(%dx%d), sensorSize(%dx%d)",
    mcropRegion.p.x, mcropRegion.p.y, mcropRegion.s.w, mcropRegion.s.h,
    mActiveArray.s.w, mActiveArray.s.h, mSensorSize.w, mSensorSize.h);
  if (misMainFD) {
    FD_MainCamInfo* pInfo = FD_MainCamInfo::getInstance();
    pInfo->updateMainCamIdAndFov((mIsDualZoom || mIsVsdof)? mOpenId : -1,
      mSensorFov, mFovRatioW, mFovRatioH);
    MY_LOGD_IF(mLogLevel,
      "[updateMainCamIdAndFov] id: %d, fovRatioW: %d, fovRatioH: %d",
      mOpenId, mFovRatioW, mFovRatioH);
  }
  if (useP1FDCrop) {
    return;
  }

  MY_LOGD_IF(mLogLevel, "old CropRegion: p.x:%d, p.y:%d, s.w:%d, s.h:%d, ",
             mcropRegion.p.x, mcropRegion.p.y, mcropRegion.s.w,
             mcropRegion.s.h);
  getImageCrop(mcropRegion, imgSize);
  MY_LOGD_IF(mLogLevel, "new CropRegion: p.x:%d, p.y:%d, s.w:%d, s.h:%d, ",
             mcropRegion.p.x, mcropRegion.p.y, mcropRegion.s.w,
             mcropRegion.s.h);

  MY_LOGD_IF(mLogLevel, "UI: old CropRegion: p.x:%d, p.y:%d, s.w:%d, s.h:%d, ",
             mUIcropRegion.p.x, mUIcropRegion.p.y, mUIcropRegion.s.w,
             mUIcropRegion.s.h);
  getImageCrop(mUIcropRegion, imgSize);
  MY_LOGD_IF(mLogLevel, "UI: new CropRegion: p.x:%d, p.y:%d, s.w:%d, s.h:%d, ",
             mUIcropRegion.p.x, mUIcropRegion.p.y, mUIcropRegion.s.w,
             mUIcropRegion.s.h);

  if (mIsDualZoom && !misMainFD && mFovRatio != 0.0 &&
      !mShiftPoint.isOrigin()) {
    if (!isP2CropInfo) {
      // calculate wide to tele
      mcropRegion.s.w = mcropRegion.s.w * mFovRatio;
      mcropRegion.s.h = mcropRegion.s.h * mFovRatio;
      mcropRegion.p.x = (mcropRegion.p.x - mShiftPoint.x) * mFovRatio;
      mcropRegion.p.y = (mcropRegion.p.y - mShiftPoint.y) * mFovRatio;
      MY_LOGD_IF(mLogLevel,
                 "dualzoom new CropRegion: p.x:%d, p.y:%d, s.w:%d, s.h:%d, ",
                 mcropRegion.p.x, mcropRegion.p.y, mcropRegion.s.w,
                 mcropRegion.s.h);
    }
  }
  mPrevSensorMode = mSensorMode;
}

/******************************************************************************
 *
 ******************************************************************************/
MVOID
FdProcessor::onProcessFrame(std::shared_ptr<IDetectFrame> pFrame) {
  if (CAM_TRACE_ENABLED()) {
    std::stringstream ssCamTraceName;
    ssCamTraceName << "FdProcessor[" << pFrame->openId << "] onProcessFrame: "
      << pFrame->frameNo;
    CAM_TRACE_BEGIN(ssCamTraceName.str().c_str());
  }

  if (pFrame->frameNo > 1) {
    if (pFrame->frameNo - mLastFrameNo > 1) {
      mbNeedReCount = true;
    }
  }
  MINT32 FDEn = 0;
  MINT32 evSetting = 0;
  MINT32 skipRunFD = 0;
  MUINT8 HalFDEn = 0;
  mCurrentFDHWStatus = pFrame->frameNo % 2;
  mLastFrameNo = pFrame->frameNo;
  int mainSensor = -1;

  StreamId_T const streamIdInpImageYuv =
      (mpInImageStreamInfo_Yuv != nullptr)
          ? mpInImageStreamInfo_Yuv->getStreamId()
          : -1;

  mbDoFD = (mQueueState == QueueState::NORMAL) ? MTRUE : MFALSE;

  // Get image & meta buffers
  // 1. If not getting meta buffer, directly callback
  // 2. If not doing FD, skip getting image buffer (avoid time waste)
  if (!tryGetBuffer(pFrame)) goto lbReturnFD;

  // In multizoom case, we may have detect node for sub sensor
  if (IMetadata::getEntry<MINT32>(pFrame->inHalMeta,
      MTK_DUALZOOM_REAL_MASTER, mainSensor)) {
    if (mainSensor == pFrame->openId) {
      misMainFD = true;
    } else {
      misMainFD = false;
    }
  }

  MY_LOGD_IF(mLogLevel,
             "[onProcessFrame] OpenId: %d, isMainFD: %d, In FrameNo : %d, "
             "Queue state/size: (%d/%zu)",
             mOpenId, misMainFD, pFrame->frameNo,
             mQueueState, mRequestQueue.size());

  if (!mbInited)
    goto lbExit;

  // ZSL request, query the corresponding result and return
  if (pFrame->isReprocessFrame) {
    MY_LOGD("ZSL request, query target result and bypass detection");
    if (IMetadata::getEntry<MINT64>(pFrame->inAppMeta,
        MTK_P1NODE_FRAME_START_TIMESTAMP, mDupImage.timestamp)) {
      getResultFromFdContainer_ISP(mDupImage.timestamp, 0,
                                   mpDetectedFaces.get());
    } else {
      MY_LOGW("Get timestamp fail!!!");
    }
    if (pFrame->outAppMeta != nullptr &&
        pFrame->inAppMeta != nullptr) {
      ReturnFDResult(pFrame->outAppMeta,
                     pFrame->inAppMeta);
    }
    goto lbExit;
  }

  // output physical metadata, direct return previous result
  if (!misMainFD) {
    if (pFrame->outPhysicalMeta != nullptr &&
        pFrame->inAppMeta != nullptr) {
      ReturnFDResult(pFrame->outPhysicalMeta,
                     pFrame->inAppMeta);
    }
  }

  // Should fill in this partialMeta by customer.
  // Sample: callback one value to VCF
  /*
   * pFrame->partialCbMeta.burstWrite([&](IMetadata::BurstEntry &entry) {
   *         entry.writeEntry<MINT32>(MTK_FACE_FEATURE_SMILE_DETECT_RESULT, 100);
   *  });
   * */
  if (!pFrame->partialCbMeta.isEmpty()) {
    pFrame->partialCallback(pFrame->frameNo, &pFrame->partialCbMeta);
  }

  if (mIsEarlyCallback) {
    if (pFrame->outAppMeta != nullptr &&
        pFrame->inAppMeta != nullptr) {
      ReturnFDResult(pFrame->outAppMeta,
                     pFrame->inAppMeta);
    }
    pFrame->earlyCallback(pFrame->frameNo, DetectFeature::FD);
  }

  {
    // burst read request input metadata
    MUINT8 faceDetectMode, captureIntent, controlSceneMode;
    if (pFrame->inAppMeta == nullptr) goto lbExit;
    int result =
      pFrame->inAppMeta->burstRead([&](const IMetadata::BurstEntry &entry) {
        int err = 0;
        err |= entry.readEntry<MUINT8>(MTK_STATISTICS_FACE_DETECT_MODE,
                                       faceDetectMode);
        err |= entry.readEntry<MUINT8>(MTK_CONTROL_SCENE_MODE,
                                       controlSceneMode);
        err |= entry.readEntry<MUINT8>(MTK_CONTROL_CAPTURE_INTENT,
                                       captureIntent);
        err |= entry.readEntry<MINT32>(MTK_CONTROL_AE_EXPOSURE_COMPENSATION,
                                       evSetting);
        return err;
    });
    if (result) {
      MY_LOGE("Burst read request input metadata error: %d", result);
    } else {
      if (faceDetectMode != MTK_STATISTICS_FACE_DETECT_MODE_OFF) {
        FDEn = 1;
      }
      #if MTKCAM_DISABLE_FACE_PRIORITY == 0
      if (controlSceneMode == MTK_CONTROL_SCENE_MODE_FACE_PRIORITY) {
        FDEn = 1;
      }
      #endif
      if (captureIntent == MTK_CONTROL_CAPTURE_INTENT_STILL_CAPTURE) {
        isStillCapture = 1;
      } else {
        isStillCapture = 0;
      }
    }
    // read Hal FD Mode from hal metadata
    if (pFrame->inHalMeta != nullptr) {
      IMetadata::IEntry const& entryHalFdMode =
        pFrame->inHalMeta->entryFor(MTK_FEATURE_FD_MODE);
      if (!entryHalFdMode.isEmpty() &&
        MTK_FEATURE_FD_MODE_OFF !=
          entryHalFdMode.itemAt(0, Type2Type<MUINT8>())) {
        HalFDEn = 1;
      }
    }
  }
  FDEn = FDEn || HalFDEn || mForceFDEnable;
  if (!FDEn) {
    MY_LOGI("FD disalbed.... Skip FD processing");
    goto lbExit;
  }

  if (isStillCapture && (evSetting < -8)) {
    MY_LOGD("still capture, evsetting(%d) is too small and skip FD", evSetting);
    skipRunFD = 1;
    mbDoFD = false;
  }

  if (pFrame->inImage != nullptr &&
      pFrame->inHalMeta != nullptr && !skipRunFD) {
    std::string name{"FDProcessor"};
    MUINT const usage =
      mcam::eBUFFER_USAGE_SW_READ_OFTEN |
      mcam::eBUFFER_USAGE_HW_CAMERA_READ;
    if (!pFrame->inImage->lockBuf(name.c_str(), usage)) {
      MY_LOGE("Frame %d: Lock image buffer fail!", pFrame->frameNo);
      goto lbReturnFD;
    }

    int result =
      pFrame->inHalMeta->burstRead([&](const IMetadata::BurstEntry &entry) {
        int err = 0;
        err |= entry.readEntry<MSize>(MTK_HAL_REQUEST_SENSOR_SIZE, mSensorSize);
        return err;
      });
    if (result) {
      MY_LOGE("Read MTK_HAL_REQUEST_SENSOR_SIZE fail");
    }
    mDupImage.pImg = pFrame->inImage;
    mDupImage.w = pFrame->inImage->getImgSize().w;
    mDupImage.h = pFrame->inImage->getImgSize().h;
    mDupImage.planes = pFrame->inImage->getPlaneCount();
    if (misSecure) {
      mDupImage.SecureHandle = pFrame->inImage->getBufVA(0);
      mDupImage.FD_Y = pFrame->inImage->getFD(0);
      mDupImage.FD_UV = pFrame->inImage->getFD(0);
    } else if (mDupImage.planes == 2) {
      // NV12 is 2 planes
      mDupImage.AddrY =
          reinterpret_cast<MUINT8*>(pFrame->inImage->getBufVA(0));
      mDupImage.AddrUV =
          reinterpret_cast<MUINT8*>(pFrame->inImage->getBufVA(1));
      mDupImage.FD_Y = pFrame->inImage->getFD(0);
      mDupImage.FD_UV = pFrame->inImage->getFD(0);
    } else {
      MY_LOGF("Unsupported input format, please check!");
    }

    prepareFDParams(pFrame->inAppMeta, pFrame->inHalMeta,
                    pFrame->inImage->getImgSize(),
                    streamIdInpImageYuv);
    // Skip FD if detection is late (even in secure mode)
    if (isStillCapture || mbDoFD) {
      RunFaceDetection();
    }

    pFrame->inImage->unlockBuf(name.c_str());
    mDupImage.pImg = nullptr;
  }
lbReturnFD:
  if (pFrame->outAppMeta != nullptr &&
      pFrame->inAppMeta != nullptr &&
      !mIsEarlyCallback) {
    ReturnFDResult(pFrame->outAppMeta, pFrame->inAppMeta);
  }

lbExit:
  pFrame->callback(pFrame->frameNo, DetectFeature::FD);

  if (CAM_TRACE_ENABLED()) {
    CAM_TRACE_END();
  }
}

/******************************************************************************
 *
 ******************************************************************************/

MUINT8
FdProcessor::
calculateSensorFov() {
  auto getTangent = [=](auto opposite, auto adjacent) -> float {
    return opposite / adjacent;
  };
  auto getFOVDegree = [=](auto tangent) -> float {
    return (2.0) * atan(tangent) * 180 / M_PI;
  };
  auto getRadianCorrection = [=](auto fovDeg1, auto fovDeg2) -> float {
    return abs(fovDeg1 - fovDeg2) * M_PI / 180;
  };

  auto cameraInfo = mCameraInfoMap.at(mOpenId);

  mThisCamInfo.focalLength = cameraInfo.focalLength;
  mThisCamInfo.physicalW = cameraInfo.sensorPhysicalSize[0];
  mThisCamInfo.physicalH = cameraInfo.sensorPhysicalSize[1];
  MY_LOGD("focalLength: %f, physicalWidth: %f, physicalHeight: %f",
    mThisCamInfo.focalLength,
    mThisCamInfo.physicalW,
    mThisCamInfo.physicalH);

  // calculate the view degree of current sensor
  mThisCamInfo.horizontalTangent =
    getTangent(mThisCamInfo.physicalW / 2.0, mThisCamInfo.focalLength);
  mThisCamInfo.verticalTangent =
    getTangent(mThisCamInfo.physicalH / 2.0, mThisCamInfo.focalLength);

  mThisCamInfo.FOVDegreeW = getFOVDegree(mThisCamInfo.horizontalTangent);
  mThisCamInfo.FOVDegreeH = getFOVDegree(mThisCamInfo.verticalTangent);

  if (mCameraInfoMap.find(mBaseSensorId) != mCameraInfoMap.end()) {
    cameraInfo = mCameraInfoMap.at(mBaseSensorId);
    mBaseCamInfo.focalLength = cameraInfo.focalLength;
    mBaseCamInfo.physicalW = cameraInfo.sensorPhysicalSize[0];
    mBaseCamInfo.physicalH = cameraInfo.sensorPhysicalSize[1];

    mBaseCamInfo.horizontalTangent =
      getTangent(mBaseCamInfo.physicalW / 2.0, mBaseCamInfo.focalLength);
    mBaseCamInfo.verticalTangent =
      getTangent(mBaseCamInfo.physicalH / 2.0, mBaseCamInfo.focalLength);

    mBaseCamInfo.FOVDegreeW = getFOVDegree(mBaseCamInfo.horizontalTangent);
    mBaseCamInfo.FOVDegreeH = getFOVDegree(mBaseCamInfo.verticalTangent);

    double deltaW = cos(getRadianCorrection(
      mThisCamInfo.FOVDegreeW, mBaseCamInfo.FOVDegreeW));
    double deltaH = cos(getRadianCorrection(
      mThisCamInfo.FOVDegreeH, mBaseCamInfo.FOVDegreeH));

    mDegreeRatioW = deltaW *
      (mThisCamInfo.horizontalTangent / mBaseCamInfo.horizontalTangent);
    mDegreeRatioH = deltaH *
      (mThisCamInfo.verticalTangent / mBaseCamInfo.verticalTangent);
  } else {
    MY_LOGE("The info of device main sensor %d is not in camera info map!",
      mOpenId);
  }
  MY_LOGD("Base sensor(%d), Sensor(%d), Fov_w(%lf), Fov_h(%lf), "
          "DegreeRatioW(%f), DegreeRatioH(%f)",
    mBaseSensorId, mOpenId,
    mThisCamInfo.FOVDegreeW,  mThisCamInfo.FOVDegreeH,
    mDegreeRatioW, mDegreeRatioH);

  return (MUINT8)mThisCamInfo.FOVDegreeW;
}

/******************************************************************************
 *
 ******************************************************************************/

void FdProcessor::filterFaceNotInPreview() {
  if (!mbDoFD) {
    return;
  }

  auto calculatePreviewTGCropRegion_EIS = [&](auto& previewTGCropRegion,
                                              auto& eisCrop) {
    int32_t leftTopX = eisCrop.leftTopX >> 5;
    int32_t leftTopY = eisCrop.leftTopY >> 5;
    int32_t rightDownX = eisCrop.rightDownX >> 5;
    int32_t rightDownY = eisCrop.rightDownY >> 5;
    MY_LOGD_IF(mLogLevel,
      "Warp In image domain: (L, T, R, B) = (%d, %d, %d, %d)",
      leftTopX, leftTopY, rightDownX, rightDownY);
    // based on TG domain
    previewTGCropRegion.p.x = leftTopX = eisCrop.warpInCrop.p.x +
      leftTopX * eisCrop.warpInCrop.s.w / eisCrop.warpInSize.w;
    previewTGCropRegion.p.y = leftTopY = eisCrop.warpInCrop.p.y +
      leftTopY * eisCrop.warpInCrop.s.h / eisCrop.warpInSize.h;
    rightDownX = eisCrop.warpInCrop.p.x +
      rightDownX * eisCrop.warpInCrop.s.w / eisCrop.warpInSize.w;
    rightDownY = eisCrop.warpInCrop.p.y +
      rightDownY * eisCrop.warpInCrop.s.h / eisCrop.warpInSize.h;
    previewTGCropRegion.s.w = rightDownX - leftTopX;
    previewTGCropRegion.s.h = rightDownY - leftTopY;
    MY_LOGD_IF(mLogLevel,
      "Warp In TG domain (L, T, R, B) = (%d, %d, %d, %d)",
      leftTopX, leftTopY, rightDownX, rightDownY);
  };

  auto calculatePreviewTGCropRegion_default = [&](auto& previewTGCropRegion) {
    MRect baseActiveArray;
    baseActiveArray.p.x = baseActiveArray.p.y = 0;
    baseActiveArray.s.w = mAppScalerCrop.s.w + (mAppScalerCrop.p.x * 2);
    baseActiveArray.s.h = mAppScalerCrop.s.h + (mAppScalerCrop.p.y * 2);

    float zoomRatio = mDegreeRatioW *
      (static_cast<float>(baseActiveArray.s.w) / mAppScalerCrop.s.w);
    float inSensorZoomRatio =
      (static_cast<float>(mActiveArray.s.w) / mSensorSize2Active.w);
    MY_LOGD_IF(mLogLevel, "Zoom ratio: (%f) based on current cam: %d",
                           zoomRatio, mOpenId);
    zoomRatio = zoomRatio / inSensorZoomRatio;
    MY_LOGD_IF(mLogLevel, "In sensor zoom ratio/further zoom ratio: (%f/%f)",
                          inSensorZoomRatio, zoomRatio);

    previewTGCropRegion.s.w = mSensorSize.w / zoomRatio;
    previewTGCropRegion.s.h = mSensorSize.h / zoomRatio;
    if (mIsEisOn && m3rdPartyEisMargin > 0) {
      // EIS crop w/ center cropping
      previewTGCropRegion.s.w = previewTGCropRegion.s.w * 100
                              / (100 + m3rdPartyEisMargin);
      previewTGCropRegion.s.h = previewTGCropRegion.s.h * 100
                              / (100 + m3rdPartyEisMargin);
      // EIS crop w/ shifting
      previewTGCropRegion.p.x += m3rdPartyEisOffset.x;
      previewTGCropRegion.p.y += m3rdPartyEisOffset.y;
    }
    previewTGCropRegion.p.x += (mSensorSize.w - previewTGCropRegion.s.w) / 2;
    previewTGCropRegion.p.y += (mSensorSize.h - previewTGCropRegion.s.h) / 2;
  };

  MRect previewTGCropRegion;
  if (mIsEisOn && m3rdPartyEisMargin == 0) {
    auto eisCrop = mpEISCache->getEISCrop();
    if (eisCrop.warpInSize.w > 0 && eisCrop.warpInSize.h > 0 &&
        eisCrop.warpOutSize.w > 0 && eisCrop.warpOutSize.h > 0) {
      calculatePreviewTGCropRegion_EIS(previewTGCropRegion, eisCrop);
    } else {
      MY_LOGW("Invalid eis crop info,"
              "cannot calculate preview TG crop by EIS Crop info");
      calculatePreviewTGCropRegion_default(previewTGCropRegion);
    }
  } else {
    calculatePreviewTGCropRegion_default(previewTGCropRegion);
  }

  if (mDisplaySize.w == 0 || mDisplaySize.h == 0) {
    MY_LOGW("Display size is not configured");
  } else { getImageCrop(previewTGCropRegion, mDisplaySize); }

  MY_LOGD_IF(mLogLevel, "Preview ratio TG crop: (%d, %d, %dx%d)",
    previewTGCropRegion.p.x, previewTGCropRegion.p.y,
    previewTGCropRegion.s.w, previewTGCropRegion.s.h);

  for (unsigned int i = 0; i < mpDetected3AFaces->number_of_faces; i++) {
    // Calcualte faceArea
    int faceWidth =
      mpDetected3AFaces->faces[i].rect[2] - mpDetected3AFaces->faces[i].rect[0];
    int faceHeight =
      mpDetected3AFaces->faces[i].rect[3] - mpDetected3AFaces->faces[i].rect[1];

    std::vector<int> cropFaceRect{mpDetected3AFaces->faces[i].rect[0],
      mpDetected3AFaces->faces[i].rect[1], mpDetected3AFaces->faces[i].rect[2],
      mpDetected3AFaces->faces[i].rect[3]};
    // face rect is out of app scaler crop
    if (cropFaceRect[0] >=
          (previewTGCropRegion.p.x + previewTGCropRegion.s.w) ||
        cropFaceRect[1] >=
          (previewTGCropRegion.p.y + previewTGCropRegion.s.h) ||
        cropFaceRect[2] <= previewTGCropRegion.p.x ||
        cropFaceRect[3] <= previewTGCropRegion.p.y) {
      mpDetectedFaces->visible_percent[i] = 0;
      mpDetected3AFaces->visible_percent[i] = 0;
    } else {
      if (cropFaceRect[0] < previewTGCropRegion.p.x) {
        cropFaceRect[0] = previewTGCropRegion.p.x;
      }
      if (cropFaceRect[1] < previewTGCropRegion.p.y) {
        cropFaceRect[1] = previewTGCropRegion.p.y;
      }
      if (cropFaceRect[2] > previewTGCropRegion.p.x + previewTGCropRegion.s.w) {
        cropFaceRect[2] = previewTGCropRegion.p.x + previewTGCropRegion.s.w;
      }
      if (cropFaceRect[3] > previewTGCropRegion.p.y + previewTGCropRegion.s.h) {
        cropFaceRect[3] = previewTGCropRegion.p.y + previewTGCropRegion.s.h;
      }
      int cropFaceWidth = cropFaceRect[2] - cropFaceRect[0];
      int cropFaceHeight = cropFaceRect[3] - cropFaceRect[1];
      mpDetected3AFaces->visible_percent[i] =
        100 * cropFaceWidth * cropFaceHeight / (faceWidth * faceHeight);
      mpDetectedFaces->visible_percent[i] =
        mpDetected3AFaces->visible_percent[i];

      MY_LOGD_IF(mLogLevel, "face[%d] (wxh) = (%dx%d), (crop wxh) = (%dx%d), "
        "visible percent: %d",
        i, faceWidth, faceHeight, cropFaceWidth, cropFaceHeight,
        mpDetected3AFaces->visible_percent[i]);
    }

    MY_LOGD_IF(mLogLevel, "face %d visible percent: %d",
      i, mpDetected3AFaces->visible_percent[i]);
  }
}

/******************************************************************************
 *
 ******************************************************************************/

void FdProcessor::filterFaceNotInPreviewOnAA() {
  if (!mbDoFD) {
    return;
  }

  MRect previewScalerCrop = mAppScalerCrop;
  // Adjust app scaler crop with preview size
  if (mDisplaySize.w == 0 || mDisplaySize.h == 0) {
    MY_LOGW("Display size is not configured");
  } else { getImageCrop(previewScalerCrop, mDisplaySize); }

  MY_LOGD_IF(mLogLevel, "Preview ratio app scaler crop: (%d, %d, %dx%d)",
    previewScalerCrop.p.x, previewScalerCrop.p.y,
    previewScalerCrop.s.w, previewScalerCrop.s.h);

  for (unsigned int i = 0; i < mpDetectedFaces->number_of_faces; i++) {
    // Calcualte faceArea
    int faceWidth =
      mpDetectedFaces->faces[i].rect[2] - mpDetectedFaces->faces[i].rect[0];
    int faceHeight =
      mpDetectedFaces->faces[i].rect[3] - mpDetectedFaces->faces[i].rect[1];

    std::vector<int> cropFaceRect{mpDetectedFaces->faces[i].rect[0],
      mpDetectedFaces->faces[i].rect[1], mpDetectedFaces->faces[i].rect[2],
      mpDetectedFaces->faces[i].rect[3]};
    // face rect is out of app scaler crop
    if (cropFaceRect[0] >=
          (previewScalerCrop.p.x + previewScalerCrop.s.w) ||
        cropFaceRect[1] >=
          (previewScalerCrop.p.y + previewScalerCrop.s.h) ||
        cropFaceRect[2] <= previewScalerCrop.p.x ||
        cropFaceRect[3] <= previewScalerCrop.p.y) {
      mpDetectedFaces->visible_percent[i] = 0;
      mpDetected3AFaces->visible_percent[i] = 0;
    } else {
      if (cropFaceRect[0] < previewScalerCrop.p.x) {
        cropFaceRect[0] = previewScalerCrop.p.x;
      }
      if (cropFaceRect[1] < previewScalerCrop.p.y) {
        cropFaceRect[1] = previewScalerCrop.p.y;
      }
      if (cropFaceRect[2] > previewScalerCrop.p.x + previewScalerCrop.s.w) {
        cropFaceRect[2] = previewScalerCrop.p.x + previewScalerCrop.s.w;
      }
      if (cropFaceRect[3] > previewScalerCrop.p.y + previewScalerCrop.s.h) {
        cropFaceRect[3] = previewScalerCrop.p.y + previewScalerCrop.s.h;
      }
      int cropFaceWidth = cropFaceRect[2] - cropFaceRect[0];
      int cropFaceHeight = cropFaceRect[3] - cropFaceRect[1];
      mpDetectedFaces->visible_percent[i] =
        100 * cropFaceWidth * cropFaceHeight / (faceWidth * faceHeight);
      mpDetected3AFaces->visible_percent[i] =
        mpDetectedFaces->visible_percent[i];

      MY_LOGD_IF(mLogLevel, "face[%d] (wxh) = (%dx%d), (crop wxh) = (%dx%d)"
        "visible percent: %d",
        i, faceWidth, faceHeight, cropFaceWidth, cropFaceHeight,
        mpDetectedFaces->visible_percent[i]);
    }

    MY_LOGD_IF(mLogLevel, "face %d visible percent: %d",
      i, mpDetected3AFaces->visible_percent[i]);
  }
}

bool FdProcessor::tryGetBuffer(std::shared_ptr<IDetectFrame> pFrame) {
  if (!tryGetInputMetaBuffer(pFrame) || !tryGetOutputMetaBuffer(pFrame)) {
    MY_LOGE("get meta fail!");
    return false;
  }

  if (!tryGetOutputPhysicalMetaBuffer(pFrame)) {
    MY_LOGE("get output physical metadata fail!");
  }

  if (mbDoFD == true) {
    if (!tryGetImageBuffer(pFrame)) { MY_LOGE("get image fail!"); }
  } else { MY_LOGD_IF(mLogLevel, "QueueState: BUSY, skip getting image buf"); }

  return true;
}

bool FdProcessor::tryGetImageBuffer(std::shared_ptr<IDetectFrame> pFrame) {
  if (pFrame == nullptr) {
    MY_LOGE("Unexpected null frame");
    return false;
  }

  if (pFrame->inImageStreamBuffer == nullptr) {
    MY_LOGE("Unexpected null image stream buffer of frame %d, "
      "please check DetectNode tryGetImage()", pFrame->frameNo);
    return false;
  }

  std::shared_ptr<IImageBufferHeap> inImageBufferHeap = nullptr;
  inImageBufferHeap =
    pFrame->inImageStreamBuffer->tryReadLock(pFrame->nodeName,
                                              true /* async */);

  pFrame->inImageBufferHeap = inImageBufferHeap;

  if (inImageBufferHeap == nullptr) {
    MY_LOGE("Frame %d: inImageBufferHeap is nullptr", pFrame->frameNo);
    return false;
  }
  // Check allocate format before create image buffer
  std::shared_ptr<IImageBuffer> inImage = nullptr;
  if (mpInImageStreamInfo_Yuv != nullptr &&
      mpInImageStreamInfo_Yuv->getAllocImgFormat() == NSCam::eImgFmt_BLOB) {
    const ImageBufferInfo& info =
      mpInImageStreamInfo_Yuv->getImageBufferInfo();
    size_t bufStridesInBytes[MAXPLANECOUNT] = {0};
    auto& bufPlanes = info.bufPlanes;
    for (size_t i = 0; i < bufPlanes.count; i++) {
      bufStridesInBytes[i] = bufPlanes.planes[i].rowStrideInBytes;
    }
    inImage =
      inImageBufferHeap->createImageBuffer_FromBlobHeap(
        0, info.imgFormat, MSize(info.imgWidth, info.imgHeight),
        bufStridesInBytes);
  } else {
    inImage = inImageBufferHeap->createImageBuffer();
  }

  if (inImage == nullptr) {
    MY_LOGE("Frame %d: Create input image buffer fail!", pFrame->frameNo);
    return false;
  }

  pFrame->inImage = inImage;
  return true;
}

bool FdProcessor::tryGetInputMetaBuffer(std::shared_ptr<IDetectFrame> pFrame) {
  if (pFrame == nullptr) {
    MY_LOGE("Unexpected null frame");
    return false;
  }
  IMetadata* inAppMeta = nullptr;
  if (pFrame->inAppMetaStreamBuffer != nullptr) {
    inAppMeta =
      pFrame->inAppMetaStreamBuffer->tryReadLock(pFrame->nodeName,
                                           true /* async */);
    if (inAppMeta == nullptr) {
      MY_LOGE("Frame %d: inAppMeta is nullptr!", pFrame->frameNo);
      return false;
    }
  } else {
    MY_LOGE("Unexpected null frame or null input meta stream buffer "
      "of frame %d, please check DetectNode tryGetInputMetadata()",
      pFrame->frameNo);
    return false;
  }
  pFrame->inAppMeta = inAppMeta;

  IMetadata* inHalMeta = nullptr;
  if (pFrame->inHalMetaStreamBuffer != nullptr) {
    inHalMeta =
      pFrame->inHalMetaStreamBuffer->tryReadLock(pFrame->nodeName,
                                                 true /* async */);
    if (inHalMeta == nullptr) {
      MY_LOGE("Frame %d: inHalMeta is nullptr!", pFrame->frameNo);
      return false;
    }
  } else {
    MY_LOGE("Unexpected null frame or null input meta stream buffer "
      "of frame %d, please check DetectNode tryGetInputMetadata()",
      pFrame->frameNo);
    return false;
  }
  pFrame->inHalMeta = inHalMeta;
  return true;
}

bool FdProcessor::tryGetOutputMetaBuffer(std::shared_ptr<IDetectFrame> pFrame) {
  if (pFrame == nullptr) {
    MY_LOGE("Unexpected null frame");
    return false;
  }
  IMetadata* outAppMeta = nullptr;
  if (pFrame->outAppMetaStreamBuffer != nullptr) {
    outAppMeta =
      pFrame->outAppMetaStreamBuffer->tryReadLock(pFrame->nodeName,
                                                  true /* async */);
    if (outAppMeta == nullptr) {
      MY_LOGE("Frame %d: outAppMeta is nullptr!", pFrame->frameNo);
      return false;
    }
  } else {
    MY_LOGE("Unexpect null frame or null output meta stream buffer "
      "of frame %d, please check DetectNode tryGetOutputMetadata()",
      pFrame->frameNo);
    return false;
  }
  pFrame->outAppMeta = outAppMeta;
  return true;
}

bool
FdProcessor::tryGetOutputPhysicalMetaBuffer(
  std::shared_ptr<IDetectFrame> pFrame) {
  if (pFrame == nullptr) {
    MY_LOGE("Unexpected null frame");
    return false;
  }
  IMetadata* outPhyMeta = nullptr;
  if (pFrame->outPhysicalMetaStreamBuffer != nullptr) {
    outPhyMeta =
      pFrame->outPhysicalMetaStreamBuffer->tryReadLock(pFrame->nodeName,
                                                  true /* async */);
    if (outPhyMeta == nullptr) {
      MY_LOGE("Frame %d: outPhyMeta is nullptr!", pFrame->frameNo);
      return false;
    }
  }
  pFrame->outPhysicalMeta = outPhyMeta;
  return true;
}

void FdProcessor::dumpFDInputBuffer(std::shared_ptr<IDetectFrame> pFrame) {
  if (NSCam::Utils::Properties::property_get_int32(
       "vendor.debug.camera.dump.fdPerframe", 0)) {
    char szFileName[150];
    FILE* pRawFp;
    int i4WriteCnt;
    NSCam::TuningUtils::FILE_DUMP_NAMING_HINT hint;

    {
      IMetadata::IEntry const& entry =
          pFrame->inHalMeta->entryFor(MTK_PIPELINE_UNIQUE_KEY);
      if (!entry.isEmpty()) {
        hint.UniqueKey = entry.itemAt(0, Type2Type<MINT32>());
      }
    }
    {
      IMetadata::IEntry const& entry =
          pFrame->inHalMeta->entryFor(MTK_PIPELINE_FRAME_NUMBER);
      if (!entry.isEmpty()) {
        hint.FrameNo = entry.itemAt(0, Type2Type<MINT32>());
      }
    }
    {
      IMetadata::IEntry const& entry =
          pFrame->inHalMeta->entryFor(MTK_PIPELINE_REQUEST_NUMBER);
      if (!entry.isEmpty()) {
        hint.RequestNo = entry.itemAt(0, Type2Type<MINT32>());
      }
    }
    hint.ImgFormat = NSCam::eImgFmt_NV12;
    hint.ImgWidth = mImageWidth;
    hint.ImgHeight = mImageHeight;
    NSCam::TuningUtils::extract_by_SensorOpenId(&hint, mOpenId);

    NSCam::TuningUtils::genFileName_YUV(
        szFileName, 128, &hint, NSCam::TuningUtils::YUV_PORT_CRZO1, "");

    pRawFp = fopen(szFileName, "wb");
    if (NULL == pRawFp) {
      MY_LOGW("Can't open file to save input image\n");
      return;
    }
    i4WriteCnt = fwrite(reinterpret_cast<void*>(pFrame->inImage->getBufVA(0)),
                        1, (mImageWidth * mImageHeight * 3 / 2), pRawFp);
    auto ret = fflush(pRawFp);
    if (ret != 0) {
      MY_LOGE("fflush fail!");
    }
    ret = fclose(pRawFp);
    if (ret != 0) {
      MY_LOGE("fclose fail!");
    }
  }
}

MVOID FdProcessor::getResultFromFdContainer(
  MINT64 timestamp, MINT64 tolerance, MtkCameraFaceMetadata* pFaceMeta) {
  if (!mpFDContainerReader) {
    return;
  }
  auto vFdData = mpFDContainerReader->queryLock(timestamp - tolerance,
                                                timestamp);
  if (!vFdData.empty()) {
    memcpy(pFaceMeta, &((vFdData.back())->facedata),
           sizeof(MtkCameraFaceMetadata));
    mpFDContainerReader->queryUnlock(vFdData);
  } else {
    MY_LOGD_IF(mLogLevel, "Fail to acquire fd result from container,"
      "timestamp(%lu->%lu)", timestamp - tolerance, timestamp);
  }
}

MVOID FdProcessor::getResultFromFdContainer_ISP(
  MINT64 timestamp, MINT64 tolerance, MtkCameraFaceMetadata* pFaceMeta) {
  if (!mpFDContainerReader_ISP) {
    return;
  }
  auto vFdData = mpFDContainerReader_ISP->queryLock(timestamp - tolerance,
                                                    timestamp);
  if (!vFdData.empty()) {
    memcpy(pFaceMeta, &((vFdData.back())->facedata),
           sizeof(MtkCameraFaceMetadata));
    mpFDContainerReader_ISP->queryUnlock(vFdData);
  } else {
    MY_LOGW("Fail to acquire fd result from container, timestamp(%lu->%lu)",
      timestamp - tolerance, timestamp);
  }
}

MVOID FdProcessor::writeResultToFdContainer(MtkCameraFaceMetadata* pFaceMeta) {
  if (!mpFDContainerWriter) {
    return;
  }
  auto fddata = mpFDContainerWriter->editLock(pFaceMeta->timestamp);
  MY_LOGI_IF(mLogLevel, "store to fd container %lu", pFaceMeta->timestamp);
  if (fddata != NULL) {
    memcpy(&(fddata->facedata), pFaceMeta, sizeof(MtkCameraFaceMetadata));
    fddata->sensorId = mOpenId;
    mpFDContainerWriter->editUnlock(fddata);
  } else {
    MY_LOGW("Fail to acquire fd buffer from container");
  }
}

MVOID FdProcessor::writeResultToFdContainer_ISP(
  MtkCameraFaceMetadata* pFaceMeta) {
  if (!mpFDContainerWriter_ISP) {
    return;
  }
  auto fddata = mpFDContainerWriter_ISP->editLock(pFaceMeta->timestamp);
  MY_LOGI_IF(mLogLevel, "store to fd isp container");
  if (fddata != NULL) {
    memcpy(&(fddata->facedata), pFaceMeta, sizeof(MtkCameraFaceMetadata));
    fddata->sensorId = mOpenId;
    mpFDContainerWriter_ISP->editUnlock(fddata);
  } else {
    MY_LOGW("Fail to acquire fd buffer from container");
  }
}


#if (1)
std::shared_ptr<FdProcessor> FdProcessor::createInstance() {
  return std::make_shared<FdProcessor>();
}
#endif

}  // namespace pipeline
}  // namespace v3
}  // namespace NSCam
