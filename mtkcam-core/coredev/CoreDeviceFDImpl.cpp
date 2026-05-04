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

#define LOG_TAG "MtkCam/CoreDeviceFDImp"

#include "coredev/CoreDeviceFDImpl.h"
//
#include <mtkcam-interfaces/def/SensorMap.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/utils/std/ULogClass.h>
//
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
// Dump naming rule
#include <mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h>
//
#include <sys/prctl.h>
// for sensor
#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>
#include <mtkcam-interfaces/utils/hw/HwTransform.h>
#include <ctime>
#include <memory>
#include <vector>



using NSCam::Utils::SENSOR_TYPE_ACCELERATION;
using NSCamHW::HwMatrix;
using NSCamHW::HwTransHelper;
using NSCam::Utils::ULog::ULogger;
using NSCam::Utils::ULog::MOD_FD_NODE;
using NSCam::Utils::ULog::DETAILS_DEBUG;

namespace NSCam {
namespace v3 {
namespace CoreDev {
namespace model {

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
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

#define ASD_DEFAULT_WIDTH (320)
#define MHAL_ASD_WORKING_BUF_SIZE (160 * 120 * 2 * 11 + 200 * 1024)
#define max(a, b) ((a) < (b) ? (b) : (a))
#define min(a, b) ((a) < (b) ? (a) : (b))

CAM_ULOG_DECLARE_MODULE_ID(MOD_FD_NODE);
#define FD_SKIP_NUM (0)
#define DUMP_SENSOR_LOG (0)
#define DUMP_IMAGE (0)
#define LANDMARK_NUM (5)

#define Core_OK 0
#define Core_Fail -1

#define FREE_DATA(_P_) \
  if (_P_ != NULL) {   \
    delete[] _P_;      \
    _P_ = NULL;        \
  }

static timespec gUpdateTime;

/******************************************************************************
 *
 ******************************************************************************/
CoreDeviceFDImpl::CoreDeviceFDImpl(int32_t id)
    : mId(id),
      mConfigRWLock(),
      mRequestQueueLock(),
      mResultLock(),
      mResultCond(),
      mFDRunningLock(),
      mRequestQueueCond(),
      mbRequestDrained(MFALSE),
      mbRequestDrainedCond(),
      mRequestQueue(),
      mpDetected3AFaces(NULL),
      mbInited(MFALSE),
      mbDoFD(true),
      mFDSkip(0),
      mFDWorkingBuffer(NULL),
      mFDWorkingBufferSize(0),
      mpFDHalObj(NULL),
      mImageWidth(0),
      mImageHeight(0),
      mPureYBuf(NULL),
      mCurrentMode(0),
      mLastFrameTime(0),
      mFDCountTime(0) {
  MY_LOGI("Create CoreDeviceFDImpl: %d", mId);
  mDupImage.pImg = NULL;
  mpSensorProvider = NULL;
  mvpFDHalObj.clear();
  mpFaceResultHandler = std::make_shared<IFaceResultHandler>();

  char cLogLevel[32];
  NSCam::Utils::Properties::property_get("vendor.debug.camera.log", cLogLevel,
                                         "0");
  mLogLevel = atoi(cLogLevel);
  if (mLogLevel == 0) {
    NSCam::Utils::Properties::property_get("vendor.debug.camera.log.FDNode",
                                           cLogLevel, "0");
    mLogLevel = atoi(cLogLevel);
  }
#ifdef MTKCAM_FD_PERIOD
  mConfigPeriod = mFDPeriod = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.FDPeriod", MTKCAM_FD_PERIOD);
#else
  mConfigPeriod = mFDPeriod = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.FDPeriod", 33);
#endif
}

/******************************************************************************
 *
 ******************************************************************************/
CoreDeviceFDImpl::~CoreDeviceFDImpl() {
  MY_LOGD("CoreDeviceFDImpl -");
}

/******************************************************************************
 *
 ******************************************************************************/
bool CoreDeviceFDImpl::exitPending() {
  return mexitThread;
}

/******************************************************************************
 *
 ******************************************************************************/
MINT32
CoreDeviceFDImpl::convertResult(MtkCameraFaceMetadata* meta) {
// Convert coordinate from algo normalized domain to image buffer domain
#define CONVERT_X(_val) _val = ((_val + 1000) * mImgSize.w / 2000)
#define CONVERT_Y(_val) _val = ((_val + 1000) * mImgSize.h / 2000)
  for (int i = 0; i < meta->number_of_faces; i++) {
    CONVERT_X(meta->faces[i].rect[0]);  // Left
    CONVERT_Y(meta->faces[i].rect[1]);  // Top
    CONVERT_X(meta->faces[i].rect[2]);  // Right
    CONVERT_Y(meta->faces[i].rect[3]);  // Bottom
    //
    CONVERT_X(meta->leyex0[i]);
    CONVERT_Y(meta->leyey0[i]);
    CONVERT_X(meta->leyex1[i]);
    CONVERT_Y(meta->leyey1[i]);
    CONVERT_X(meta->reyex0[i]);
    CONVERT_Y(meta->reyey0[i]);
    CONVERT_X(meta->reyex1[i]);
    CONVERT_Y(meta->reyey1[i]);
    CONVERT_X(meta->mouthx0[i]);
    CONVERT_Y(meta->mouthy0[i]);
    CONVERT_X(meta->mouthx1[i]);
    CONVERT_Y(meta->mouthy1[i]);
    CONVERT_X(meta->nosex[i]);
    CONVERT_Y(meta->nosey[i]);
    //
    CONVERT_X(meta->leyeux[i]);
    CONVERT_Y(meta->leyeuy[i]);
    CONVERT_X(meta->leyedx[i]);
    CONVERT_Y(meta->leyedy[i]);
    CONVERT_X(meta->reyeux[i]);
    CONVERT_Y(meta->reyeuy[i]);
    CONVERT_X(meta->reyedx[i]);
    CONVERT_Y(meta->reyedy[i]);
  }
#undef CONVERT_X
#undef CONVERT_Y

  return 0;
}

MINT32
CoreDeviceFDImpl::calculateRotateDegree(MINT32& PhoneDevRot) {
  Utils::SensorData acceDa;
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
CoreDeviceFDImpl::RunFaceDetection() {
  std::unique_lock<std::mutex> _l(mFDRunningLock);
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

#if 0
    if (mp3AHal) {
        mp3AHal->setFDEnable(true);
    }
#endif

  int srcWidth = mDupImage.w;
  int srcHeight = mDupImage.h;
  int numFace = 0;
  int FDRet = 0;
  int GSRet = 0;
  MINT32 AEStable = 1;
  if (mImageWidth == 0 || mImageHeight == 0) {
    for (size_t i = 0; i < mvpFDHalObj.size(); i++) {
      FDRet |= mvpFDHalObj[i]->halFDInit(srcWidth, srcHeight, mFDWorkingBuffer,
                                         mFDWorkingBufferSize, MTRUE,
                                         mCurrentMode, LANDMARK_NUM, true);
    }
  } else if (mImageWidth != srcWidth || mImageHeight != srcHeight) {
    for (size_t i = 0; i < mvpFDHalObj.size(); i++) {
      FDRet |= mvpFDHalObj[i]->halFDUninit();
      FDRet |= mvpFDHalObj[i]->halFDInit(srcWidth, srcHeight, mFDWorkingBuffer,
                                         mFDWorkingBufferSize, MTRUE,
                                         mCurrentMode, LANDMARK_NUM, true);
    }
  }
  if (FDRet || GSRet) {
    MY_LOGW("Init Failed!! FD status : %d, GS status : %d", FDRet, GSRet);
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
    MY_LOGI("check FD frame timestamp : %lld", mDupImage.timestamp);
    MY_LOGI("check FD count : %d, duration : %d", mFDCountTime, Duration);
    mFDCountTime = mFDPeriod;
  }
  // FD patch for Cshot --
  if (mFDCountTime >= mFDPeriod) {
    isDoFD = 1;
  }
  MY_LOGI_IF(mLogLevel, "FD frame timestamp : %lld", mDupImage.timestamp);
  MY_LOGI_IF(mLogLevel, "FD count : %d, duration : %d", mFDCountTime, Duration);

  if (isDoFD || mLastFrameTime == 0) {
    MY_LOGD_IF(mLogLevel, "halFDDo In.");

    if (mDupImage.planes == 1) {
      pDstY = mPureYBuf;
      if (mCurrentMode == HAL_FD_MODE_SD ||
          mpFDHalObj->halFDGetVersion() < HAL_FD_VER_HW40) {
        mpFDHalObj->halFDYUYV2ExtractY(
            pDstY, reinterpret_cast<MUINT8*>(mDupImage.AddrY), srcWidth,
            srcHeight);
      }
    } else {
      pDstY = reinterpret_cast<MUINT8*>(mDupImage.AddrY);
    }
    /*  if (mp3AHal)
        {
          mtk::hal3a::mtk_hal3a_info hal3AInfo;
          mp3AHal->get3AInfo(&hal3AInfo);
          AEStable = hal3AInfo.ae_info.is_ae_stable;
          MY_LOGD_IF(mLogLevel, "AE Stable : %d", AEStable);
        } */
    // Do FD
    struct FD_Frame_Parameters Param;
    Param.pScaleImages = NULL;
    Param.pRGB565Image = mDupImage.AddrY;
    Param.pPureYImage = pDstY;
    Param.pImageBufferVirtual = reinterpret_cast<MUINT8*>(mDupImage.AddrY);
    Param.pImageBufferPhyP0 = NULL;
    Param.pImageBufferPhyP1 = NULL;
    Param.pImageBufferPhyP2 = NULL;
    Param.pImageBufferY = reinterpret_cast<MUINT8*>(mDupImage.AddrY);
    Param.pImageBufferUV20 = reinterpret_cast<MUINT8*>(mDupImage.AddrUV);
    Param.Rotation_Info = RotateInfo;
    Param.SDEnable = (mCurrentMode == HAL_FD_MODE_SD);
    Param.AEStable = AEStable;
    Param.padding_w = 0;
    Param.padding_h = 0;
    Param.gammaType = mDupImage.gammaIndex;
    Param.LvValue = mDupImage.lvdata;
    Param.FD_Y = mDupImage.FD_Y;
    Param.FD_UV = mDupImage.FD_UV;
    FDRet = mpFDHalObj->halFDDo(Param);
    if (FDRet) {
      MY_LOGW("halFDDo Failed!! FD status : %d", FDRet);
      for (size_t i = 0; i < mvpFDHalObj.size(); i++) {
        mvpFDHalObj[i]->halFDUninit();
        mvpFDHalObj[i]->halFDInit(srcWidth, srcHeight, mFDWorkingBuffer,
                                  mFDWorkingBufferSize, MTRUE, mCurrentMode,
                                  LANDMARK_NUM, true);
      }
      mImageWidth = 0;
      mImageHeight = 0;
      return;
    }
    mFDCountTime = (mFDCountTime < mFDPeriod) ? 0 : (mFDCountTime - mFDPeriod);

    MY_LOGD_IF(mLogLevel, "halFDDo Out.");
  }
  if (mDupImage.timestamp > mLastFrameTime) {
    mLastFrameTime = mDupImage.timestamp;
  }

  {
    std::unique_lock<std::mutex> _l(mResultLock);

    mpDetected3AFaces->number_of_faces = 0;
    numFace = mpFDHalObj->halFDGetFaceResult(mpDetected3AFaces, 0);
    MY_LOGI_IF(mLogLevel, "3A NumFace = %d, ", numFace);

    mpDetected3AFaces->ImgWidth = srcWidth;
    mpDetected3AFaces->ImgHeight = srcHeight;
    mpDetected3AFaces->timestamp = mDupImage.timestamp;
    // convert FD result to meet hal3 type and send to 3A
    convertResult(mpDetected3AFaces);
  }
  mResultCond.notify_all();
}

MVOID
CoreDeviceFDImpl::setFDLock(MBOOL val) {
  std::unique_lock<std::mutex> _l(mFDLock);

  mIsFDBusy = val;
  return;
}

MVOID* CoreDeviceFDImpl::FDHalThreadLoop(MVOID* arg) {
  CoreDeviceFDImpl* _FDNode = reinterpret_cast<CoreDeviceFDImpl*>(arg);
  while (1) {
    sem_wait(&_FDNode->semFD);
    if (_FDNode->mStopFD)
      break;
    _FDNode->RunFaceDetection();
    _FDNode->setFDLock(MFALSE);
  }
  return NULL;
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
CoreDeviceFDImpl::closeCore() {
  flush();
  //
  { std::unique_lock<std::mutex> _l(mConfigRWLock); }

  requestExit();

  MY_LOGI("willdbg1 fd join++");

  pthread_join(mFDMainThread, NULL);

  MY_LOGI("willdbg1 fd join--");

  // +++ FD Async mode
  if (mpFDHalObj->halFDGetVersion() < HAL_FD_VER_HW50) {
    mStopFD = MTRUE;
    sem_post(&semFD);
    pthread_join(mFDHalThread, NULL);
    sem_destroy(&semFD);
    if (mDupImage.pImg != NULL) {
      mDupImage.pImg->unlockBuf("FDTempBuf");
      mDupImage.pImg = NULL;
    }
  } else {
    mDupImage.pImg = NULL;
  }
  // --- FD Async mode

  {
    // Delete face metadata buffer
    if (mpDetected3AFaces != NULL) {
      delete mpDetected3AFaces;
      mpDetected3AFaces = NULL;
    }
  }

  FREE_DATA(mFDWorkingBuffer)
  FREE_DATA(mPureYBuf)

  for (size_t i = 0; i < mvpFDHalObj.size(); i++) {
    mvpFDHalObj[i]->halFDUninit();
    mvpFDHalObj[i]->destroyInstance();
  }
  mpFDHalObj = NULL;
  mvpFDHalObj.clear();

  mImageWidth = 0;
  mImageHeight = 0;

  mSensorIds.clear();

  if (mpSensorProvider != NULL) {
    mpSensorProvider->disableSensor(SENSOR_TYPE_ACCELERATION);
    mpSensorProvider = NULL;
  }

  mbInited = MFALSE;
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
CoreDeviceFDImpl::configureCore(
InternalStreamConfig const& config,
ConfigResult& result) {
  MY_LOGD("+");
  std::unique_lock<std::mutex> _l(mConfigRWLock);
  //
  mpDetected3AFaces = new MtkCameraFaceMetadata;
  if (NULL != mpDetected3AFaces) {
    mpDetected3AFaces->number_of_faces = 0;
  } else {
    MY_LOGE("Fail to allocate GSMetadata buffer");
    return -1;
  }

  mFDWorkingBufferSize = 4194304;  // 4M: 1024*1024*4
  mFDWorkingBuffer = new unsigned char[mFDWorkingBufferSize];

  mPureYBuf = new unsigned char[640 * 480 * 3 / 2];

  for (auto sensorId : config.SensorIdSet) {
    auto pFDHal = halFDBase::createInstance(HAL_FD_OBJ_FDFT_SW);
    mvpFDHalObj.push_back(pFDHal);
    mSensorIds.push_back(sensorId);
  }

  // +++ FD Async mode
  mpFDHalObj = mvpFDHalObj[0];
  if (mpFDHalObj->halFDGetVersion() < HAL_FD_VER_HW50) {
    mIsFDBusy = MFALSE;
    mStopFD = MFALSE;
    mcam::IImageBufferAllocator::ImgParam imgParam(
        eImgFmt_BLOB, MSize(640 * 640 * 2, 1),
        (mcam::eBUFFER_USAGE_HW_CAMERA_READ | mcam::eBUFFER_USAGE_SW_MASK));
    mDupImage.pImg =
        mcam::IImageBufferAllocator::alloc("HWFDNode", "FDTempBuf", imgParam);
    if (mDupImage.pImg.get() == 0) {
      MY_LOGE("NULL Buffer\n");
      return -1;
    }
    if (!mDupImage.pImg->lockBuf("FDTempBuf",
                                 (mcam::eBUFFER_USAGE_HW_CAMERA_READ |
                                  mcam::eBUFFER_USAGE_SW_MASK))) {
      MY_LOGE("lock Buffer failed\n");
      return -1;
    }
    MY_LOGD("allocator buffer : %" PRIXPTR "", mDupImage.pImg->getBufVA(0));
    mDupImage.pImg->syncCache(mcam::eCACHECTRL_INVALID);
    mDupImage.AddrY = reinterpret_cast<MUINT8*>(mDupImage.pImg->getBufVA(0));
    mDupImage.AddrU = mDupImage.AddrY + 640 * 640;
    mDupImage.AddrV = mDupImage.AddrU + ((640 * 640) >> 2);

    sem_init(&semFD, 0, 0);
    pthread_create(&mFDHalThread, NULL, FDHalThreadLoop, this);
    pthread_setname_np(mFDHalThread, "FDExecThread");
  }
  // --- FD Async mode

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

  // create FD main thread
  pthread_create(&mFDMainThread, NULL, mainThreadLoop, this);
  pthread_setname_np(mFDMainThread, "Cam@CoreDeviceFDImpl");

  {
    auto cameraInfo = config.pCameraInfoMap->at(config.SensorIdSet[0]);
    {
      mSensorFacing = cameraInfo.sensorFacing;
      MY_LOGD_IF(1, "FD Node: sensor facing : %d", mSensorFacing);
    }
    {
      switch (cameraInfo.sensorTransform) {
      case eTransform_ROT_90:
        mSensorRot = 90;
        break;
      case eTransform_ROT_180:
        mSensorRot = 180;
        break;
      case eTransform_ROT_270:
        mSensorRot = 270;
        break;
      default:
        mSensorRot = 0;
      }
      MY_LOGD_IF(1, "FD Node: sensor orientation : %d", mSensorRot);
      if (mSensorFacing == MTK_LENS_FACING_BACK) {
        mSensorRot -= 90;
      } else if (mSensorFacing == MTK_LENS_FACING_FRONT) {
        mSensorRot -= 270;
      } else {
        mSensorRot = 0;
      }
    }
  }

  mbInited = MTRUE;
  mFDPeriod = mConfigPeriod;
  //
  MY_LOGD("-");
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
CoreDeviceFDImpl::queue(std::shared_ptr<RequestData> request) {
  std::unique_lock<std::mutex> _l(mRequestQueueLock);

  //
  //  Make sure the request with a smaller frame number has a higher priority.
  Que_T::iterator it = mRequestQueue.end();
  mRequestQueue.insert(it, request);
  mRequestQueueCond.notify_all();
  //
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
MVOID
CoreDeviceFDImpl::waitForRequestDrained() {
  //
  std::unique_lock<std::mutex> _l(mRequestQueueLock);
  if (!mbRequestDrained) {
    MY_LOGD("wait for request drained");
    mbRequestDrainedCond.wait(_l);
  }
  //
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
CoreDeviceFDImpl::flush() {
  MY_LOGD("+");
  //
  // 1. clear requests
  {
    std::unique_lock<std::mutex> _l(mRequestQueueLock);
    //
    Que_T::iterator it = mRequestQueue.begin();
    while (it != mRequestQueue.end()) {
      it = mRequestQueue.erase(it);
    }
  }
  //
  // 2. wait enque thread
  waitForRequestDrained();
  //
  // 3. clear working buffer

  MY_LOGD("-");

  // return INVALID_OPERATION;
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
CoreDeviceFDImpl::onDequeRequest(std::shared_ptr<RequestData>& rpRequest) {
  std::unique_lock<std::mutex> _l(mRequestQueueLock);

  MY_LOGD_IF(mLogLevel, "[onDequeRequest] In++");
  //
  //  Wait until the queue is not empty or this thread will exit.

  mbDoFD = false;

  while (mRequestQueue.empty() && !exitPending()) {
    // set dained flag
    mbRequestDrained = MTRUE;
    mbRequestDrainedCond.notify_one();
    //
    mbDoFD = true;
    mRequestQueueCond.wait(_l);
    MY_LOGD_IF(mLogLevel, "[onDequeRequest] In_1");
  }

  //
  if (exitPending()) {
    MY_LOGW("[exitPending] mRequestQueue.size:%zu", mRequestQueue.size());
    return -EPIPE;
  }

  // Disable skip request when FD is busy
  /*if (mRequestQueue.size() == 1)
  {
    mbDoFD = MTRUE;
  }*/
  mbDoFD = true;

  //
  //  Here the queue is not empty, take the first request from the queue.
  MY_LOGD_IF(mLogLevel,
             "[onDequeRequest] In_3 RequestQueue Size = %zu, IsDoFD : %d",
             mRequestQueue.size(), mbDoFD);
  mbRequestDrained = MFALSE;
  rpRequest = *mRequestQueue.begin();
  mRequestQueue.erase(mRequestQueue.begin());
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
// Ask this object's thread to exit. This function is asynchronous, when the
// function returns the thread might still be running. Of course, this
// function can be called from a different thread.
void CoreDeviceFDImpl::requestExit() {
  MY_LOGD("+");
  std::unique_lock<std::mutex> _l(mRequestQueueLock);

  mexitThread = true;

  mRequestQueueCond.notify_one();
  MY_LOGD("-");
}

/******************************************************************************
 *
 ******************************************************************************/
// Good place to do one-time initializations
MERROR
CoreDeviceFDImpl::readyToRun() {
  //
  // mi4ThreadId = ::gettid();
  //  thread policy & priority
  //  Notes:
  //      Even if pthread_create() with SCHED_OTHER policy, a newly-created
  //      thread may inherit the non-SCHED_OTHER policy & priority of the thread
  //      creator. And thus, we must set the expected policy & priority after a
  //      thread creation.
  // MY_LOGW("Not Implement !!! Need set thread priority & policy");

  int const policy = SCHED_OTHER;
  int const priority = 0;
  //
  //
  struct sched_param sched_p;
  ::sched_getparam(0, &sched_p);
  sched_p.sched_priority = priority;  //  Note: "priority" is nice value
  sched_setscheduler(0, policy, &sched_p);
  // setpriority(PRIO_PROCESS, 0, priority);
  ::sched_getparam(0, &sched_p);
  //
  //
  MY_LOGD("Tid: %d, policy: %d, priority: %d", ::gettid(),
          ::sched_getscheduler(0), sched_p.sched_priority);

  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
void* CoreDeviceFDImpl::mainThreadLoop(void* arg) {
  MY_LOGD("ThreadLoop In !!!");
  CoreDeviceFDImpl* _FDNode = reinterpret_cast<CoreDeviceFDImpl*>(arg);
  if (arg == NULL) {
    MY_LOGF("mainThreadLoop cannot get FDNode object");
    return NULL;
  }
  _FDNode->readyToRun();
  std::shared_ptr<RequestData> RequestData = NULL;
  while (!_FDNode->exitPending()) {
    if (0 == _FDNode->onDequeRequest(RequestData) && RequestData != 0) {
      _FDNode->onProcessFrame(RequestData);
    }
    RequestData = NULL;
  }

  MY_LOGD("FDnode exit threadloop");

  return NULL;
}

/******************************************************************************
 *
 ******************************************************************************/
MVOID
CoreDeviceFDImpl::ReturnFDResult(IMetadata* pOutMetadataResult) {
  const uint8_t* byteArray = reinterpret_cast<uint8_t*>(mpDetected3AFaces);
  IMetadata::IEntry reprocessResult(MTK_FACE_FEATURE_REPROCESS_RESULT);
  reprocessResult.push_back(byteArray,
                            sizeof(MtkCameraFaceMetadata),
                            Type2Type<MUINT8>());
  pOutMetadataResult->update(MTK_FACE_FEATURE_REPROCESS_RESULT,
                             reprocessResult);

  ResultData result;
  result.requestNo = mReqNo;
  result.pMetaRet = std::make_shared<IMetadata>(*pOutMetadataResult);
  result.bCompleted = true;
  performCallback(result);
}

/******************************************************************************
 *
 ******************************************************************************/
MVOID
CoreDeviceFDImpl::onProcessFrame(std::shared_ptr<RequestData> const& pRequest) {
  mReqNo = pRequest->mRequestNo;
  std::shared_ptr<mcam::IImageBuffer> pInpImageBufferYuv = NULL;  // input image
  //
  MINT32 success = 0;
  MINT32 RotateInfo = 0;
  MINT32 FDEn = 0;
  MINT32 RunFD = 0;
  MINT32 skipRunFD = 0;

  if (!mbInited) {
    goto lbExit;
  }
  success = 1;

  ////////////////////////////////////////////////////////////////////////////
  //  Prepare buffers before using.
  ////////////////////////////////////////////////////////////////////////////
  {
    // assume only one input image
    if (pRequest->mInBufs.size() != 1) {
      MY_LOGW("Expected only 1 input buffer");
      goto lbExit;
    }

    for (auto const& [streamId, pInpImageBufferHeapYuv] : pRequest->mInBufs) {
      pInpImageBufferYuv = pInpImageBufferHeapYuv->createImageBuffer();
      if (pInpImageBufferYuv == NULL) {
        MY_LOGW("pInpImageBufferYuv == NULL");
        goto lbExit;
      }
    }

    if (pInpImageBufferYuv == nullptr) {
      goto lbExit;
    }

    MUINT const usage =
        mcam::eBUFFER_USAGE_SW_READ_OFTEN |
        mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE;
    pInpImageBufferYuv->lockBuf(DevName.c_str(), usage);
  }

  //****************************************************//
  // Test
  // SDEn =  1; //Pass
  // GDEn =  1; //Pass
  // ASDEn = 1; //Pass
  //****************************************************//
  FDEn = 1;
  RunFD = FDEn;
  if (!RunFD) {
    MY_LOGD("FD disalbed....just skip FD node");
    goto lbExit;
  }

  while (mIsFDBusy) {
    MY_LOGD_IF(mLogLevel, "still cap request, fd need sync");
    usleep(5000);  // sleep 5ms
  }
  if (!mIsFDBusy && pInpImageBufferYuv != nullptr && !skipRunFD) {
    if (mpFDHalObj->halFDGetVersion() >= HAL_FD_VER_HW50) {
      mDupImage.pImg = pInpImageBufferYuv;
    }
    mDupImage.w = mImgSize.w = pInpImageBufferYuv->getImgSize().w;
    mDupImage.h = mImgSize.h = pInpImageBufferYuv->getImgSize().h;
    mDupImage.planes = pInpImageBufferYuv->getPlaneCount();

    if (mDupImage.planes == 3) {
      if (mpFDHalObj->halFDGetVersion() < HAL_FD_VER_HW50) {
        memcpy(mDupImage.AddrY,
               reinterpret_cast<void*>(pInpImageBufferYuv->getBufVA(0)),
               pInpImageBufferYuv->getImgSize().w *
                   pInpImageBufferYuv->getImgSize().h);
        memcpy(mDupImage.AddrU,
               reinterpret_cast<void*>(pInpImageBufferYuv->getBufVA(1)),
               (pInpImageBufferYuv->getImgSize().w *
                pInpImageBufferYuv->getImgSize().h) >>
                   2);
        memcpy(mDupImage.AddrV,
               reinterpret_cast<void*>(pInpImageBufferYuv->getBufVA(2)),
               (pInpImageBufferYuv->getImgSize().w *
                pInpImageBufferYuv->getImgSize().h) >>
                   2);
      } else {
        mDupImage.AddrY =
            reinterpret_cast<MUINT8*>(pInpImageBufferYuv->getBufVA(0));
        mDupImage.AddrU =
            reinterpret_cast<MUINT8*>(pInpImageBufferYuv->getBufVA(1));
        mDupImage.AddrV =
            reinterpret_cast<MUINT8*>(pInpImageBufferYuv->getBufVA(2));
      }
    } else if (mDupImage.planes == 1) {
      if (mpFDHalObj->halFDGetVersion() < HAL_FD_VER_HW50) {
        memcpy(mDupImage.AddrY,
               reinterpret_cast<void*>(pInpImageBufferYuv->getBufVA(0)),
               pInpImageBufferYuv->getImgSize().w *
                   pInpImageBufferYuv->getImgSize().h * 2);
      } else {
        mDupImage.AddrY =
            reinterpret_cast<MUINT8*>(pInpImageBufferYuv->getBufVA(0));
      }
    } else if (mDupImage.planes == 2) {
      mDupImage.AddrY =
            reinterpret_cast<MUINT8*>(pInpImageBufferYuv->getBufVA(0));
      mDupImage.AddrUV =
            reinterpret_cast<MUINT8*>(pInpImageBufferYuv->getBufVA(1));
    }
    if (mpFDHalObj->halFDGetVersion() < HAL_FD_VER_HW50) {
      mDupImage.FD_Y = mDupImage.pImg->getFD(0);
    } else {
      mDupImage.FD_Y = pInpImageBufferYuv->getFD(0);
      mDupImage.FD_UV = pInpImageBufferYuv->getFD(1);
    }
    mDupImage.pImg->syncCache(mcam::eCACHECTRL_FLUSH);

    if (mpFDHalObj->halFDGetVersion() >= HAL_FD_VER_HW50) {
      // Skip FD if detection is late
      if (mbDoFD) {
        RunFaceDetection();
      }
    } else {
      setFDLock(MTRUE);
      sem_post(&semFD);
    }
  }

lbExit:
  ////////////////////////////////////////////////////////////////////////////
  //  Release buffers after using.
  ////////////////////////////////////////////////////////////////////////////
  if (pInpImageBufferYuv != NULL) {
    pInpImageBufferYuv->unlockBuf(DevName.c_str());
  }
  IMetadata outMetadataResult;
  ReturnFDResult(&outMetadataResult);
}

/******************************************************************************
 *
 ******************************************************************************/
void CoreDeviceFDImpl::handleFDMetadata(
  std::shared_ptr<RequestData> request
) {
  auto pOutMetadataResult = std::make_shared<IMetadata>();

  // Get sensorMode from metadata, and construct sensorModeMap
  SensorMap<uint32_t> sensorModeMap;
  int previewSensor = -1;
  for (auto const& [sensorId, pMetadata] : request->mvPrivateMeta) {
    uint32_t sId = sensorId;
    pMetadata->burstRead([&](const IMetadata::BurstEntry &entry) {
      MINT32 sensorMode = 0;
      entry.readEntry<MINT32>(MTK_P1NODE_SENSOR_MODE, sensorMode);
      entry.readEntry<MINT32>(MTK_DUALZOOM_REAL_MASTER, previewSensor);
      sensorModeMap[sId] = sensorMode;
      return 0;
    });
  }

  // send result to hal3A, halISP, and fdcontainer
  if (request->mpAppControl != nullptr) {
    mpFaceResultHandler->handleFaceResult(sensorModeMap,
                                          request->mpAppControl.get(),
                                          mSensorIds[0]);
    const auto pAppFaceResult = mpFaceResultHandler->getAAFaceResult();

    // set result to output metadata
    MINT32 FDEn = 0;
    int LM_Num = 0;
    MINT32 detectMode = MTK_STATISTICS_FACE_DETECT_MODE_OFF;

    request->mpAppControl->burstRead([&](const IMetadata::BurstEntry &entry) {
      entry.readEntry<MINT32>(MTK_STATISTICS_FACE_DETECT_MODE,
                              detectMode);
      std::vector<MINT32> faceAddResult;
      entry.readEntries(MTK_FACE_FEATURE_FACE_ADDITIONAL_RESULT,
                        faceAddResult);
      LM_Num = faceAddResult.size() / 25;
      return 0;
    });

    if (detectMode != MTK_STATISTICS_FACE_DETECT_MODE_OFF) {
      FDEn = 1;
    }

    if (FDEn) {
      // Push_back Rectangle (face_rect)
      std::vector<MRect> faceRects;
      faceRects.reserve(pAppFaceResult->number_of_faces);
      for (int i = 0; i < pAppFaceResult->number_of_faces; i++) {
        MRect face_rect;
        face_rect.p.x = pAppFaceResult->faces[i].rect[0];  // Left
        face_rect.p.y = pAppFaceResult->faces[i].rect[1];  // Top
        face_rect.s.w = pAppFaceResult->faces[i].rect[2];  // Right
        face_rect.s.h = pAppFaceResult->faces[i].rect[3];  // Bottom
        faceRects.push_back(face_rect);
      }

      // Push_back IDs
      std::vector<MINT32> faceIDs;
      faceIDs.reserve(pAppFaceResult->number_of_faces);
      for (int i = 0; i < pAppFaceResult->number_of_faces; i++) {
        MINT32 face_id;
        face_id = pAppFaceResult->faces[i].id;
        faceIDs.push_back(face_id);
      }

      // Push_back Score
      std::vector<MUINT8> faceScores;
      faceScores.reserve(pAppFaceResult->number_of_faces);
      for (int i = 0; i < pAppFaceResult->number_of_faces; i++) {
        MUINT8 face_score;
        face_score = pAppFaceResult->faces[i].score;
        if (face_score > 100) {
          face_score = 100;
        }
        faceScores.push_back(face_score);
      }

      // Add additional metadata
      std::vector<MINT32> faceInfos;
      faceInfos.reserve(LM_Num * 25);
      for (int i = 0; i < LM_Num; i++) {
        faceInfos.push_back(pAppFaceResult->fld_rop[i]);
        faceInfos.push_back(pAppFaceResult->fld_rip[i]);
        faceInfos.push_back(pAppFaceResult->leyex0[i]);
        faceInfos.push_back(pAppFaceResult->leyey0[i]);
        faceInfos.push_back(pAppFaceResult->leyex1[i]);
        faceInfos.push_back(pAppFaceResult->leyey1[i]);
        faceInfos.push_back(pAppFaceResult->reyex0[i]);
        faceInfos.push_back(pAppFaceResult->reyey0[i]);
        faceInfos.push_back(pAppFaceResult->reyex1[i]);
        faceInfos.push_back(pAppFaceResult->reyey1[i]);
        faceInfos.push_back(pAppFaceResult->mouthx0[i]);
        faceInfos.push_back(pAppFaceResult->mouthy0[i]);
        faceInfos.push_back(pAppFaceResult->mouthx1[i]);
        faceInfos.push_back(pAppFaceResult->mouthy1[i]);
        faceInfos.push_back(pAppFaceResult->nosex[i]);
        faceInfos.push_back(pAppFaceResult->nosey[i]);

        faceInfos.push_back(pAppFaceResult->leyeux[i]);
        faceInfos.push_back(pAppFaceResult->leyeuy[i]);
        faceInfos.push_back(pAppFaceResult->leyedx[i]);
        faceInfos.push_back(pAppFaceResult->leyedy[i]);
        faceInfos.push_back(pAppFaceResult->reyeux[i]);
        faceInfos.push_back(pAppFaceResult->reyeuy[i]);
        faceInfos.push_back(pAppFaceResult->reyedx[i]);
        faceInfos.push_back(pAppFaceResult->reyedy[i]);

        faceInfos.push_back(pAppFaceResult->fa_cv[i]);
      }

      // Push_back Landmark (face_landmark)
      std::vector<MINT32> faceLMs;
      faceInfos.reserve(LM_Num * 6);
      for (int i = 0; i < LM_Num; i++) {
        MINT32 face_landmark;
        face_landmark =
          (pAppFaceResult->leyex0[i] + pAppFaceResult->leyex1[i]) >>
          1;  // left_eye_x
        faceLMs.push_back(face_landmark);
        face_landmark =
          (pAppFaceResult->leyey0[i] + pAppFaceResult->leyey1[i]) >>
          1;  // left_eye_y
        faceLMs.push_back(face_landmark);
        face_landmark =
          (pAppFaceResult->reyex0[i] + pAppFaceResult->reyex1[i]) >>
          1;  // right_eye_x
        faceLMs.push_back(face_landmark);
        face_landmark =
          (pAppFaceResult->reyey0[i] + pAppFaceResult->reyey1[i]) >>
          1;  // right_eye_y
        faceLMs.push_back(face_landmark);
        face_landmark =
          (pAppFaceResult->mouthx0[i] + pAppFaceResult->mouthx1[i]) >>
          1;  // mouth_x
        faceLMs.push_back(face_landmark);
        face_landmark =
          (pAppFaceResult->mouthy0[i] + pAppFaceResult->mouthy1[i]) >>
          1;  // mouth_y
        faceLMs.push_back(face_landmark);
      }

      // burst write output metadata
      pOutMetadataResult->burstWrite([&](IMetadata::BurstEntry &entry) {
        entry.writeEntries<MRect>(MTK_STATISTICS_FACE_RECTANGLES,
                                  faceRects.data(),
                                  faceRects.size());
        entry.writeEntries<MINT32>(MTK_STATISTICS_FACE_IDS,
                                  faceIDs.data(),
                                  faceIDs.size());
        entry.writeEntries<MUINT8>(MTK_STATISTICS_FACE_SCORES,
                                  faceScores.data(),
                                  faceScores.size());
        entry.writeEntries<MINT32>(MTK_FACE_FEATURE_FACE_ADDITIONAL_RESULT,
                                  faceInfos.data(),
                                  faceInfos.size());
        entry.writeEntries<MINT32>(MTK_STATISTICS_FACE_LANDMARKS,
                                  faceLMs.data(),
                                  faceLMs.size());
      });
    }
  }
  // callback result
  ResultData result;
  result.requestNo = request->mRequestNo;
  result.pMetaRet = pOutMetadataResult;
  result.bCompleted = true;
  performCallback(result);
}

/******************************************************************************
 *
 ******************************************************************************/
int32_t CoreDeviceFDImpl::processReqCore(
    int32_t reqNo,
    std::vector<std::shared_ptr<RequestData>> reqs) {
  for (auto const& req : reqs) {
    // 3rd party fd result flow.
    // Send result to 3A & output metadata
    if (req->mpAppControl != nullptr) {
      bool hasCustomizedFDResult = false;
      IMetadata::IEntry cusFaceInfoEntry =
        req->mpAppControl->entryFor(
          MTK_FACE_FEATURE_3RD_PARTY_FACE_INFORMATION);
      if (!cusFaceInfoEntry.isEmpty()) {
        hasCustomizedFDResult = true;
      }
      if (hasCustomizedFDResult) {
        handleFDMetadata(req);
      } else {
        queue(req);
      }
    } else {  // only have input image, run MTKFD
      queue(req);
    }
  }
  return Core_OK;
}

};  // namespace model
};  // namespace CoreDev
};  // namespace v3
};  // namespace NSCam
