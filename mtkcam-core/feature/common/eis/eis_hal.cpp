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
/* MediaTek Inc. (C) 2010. All rights reserved.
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
 * ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL
 * PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR
 * ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A
 * PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software")
 * have been modified by MediaTek Inc. All revisions are subject to any
 * receiver's
 * applicable license agreements with MediaTek Inc.
 */

/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
 *AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 *RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
 *"AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
 *IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
 *FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE
 *ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
 *USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
 *TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
 *MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
 *SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
 *LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
 *MEDIATEK'S OPTION,
 *      TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY
 *SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
 *SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
 *WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
 *PRINCIPLES.
 ************************************************************************************************/

/**
 * @file eis_hal.cpp
 *
 * EIS Hal Source File
 *
 */
#define LOG_TAG "EisHal"

#include <nvbuf_util.h>
#include <sys/stat.h>
#include <camera_custom_nvram.h>

#include <cstdio>
#include <memory>
#include <queue>
#include <vector>
#include <string>

#include "eis/MtkEis_CalibrationData.h"
#include "hal/inc/camera_custom_eis.h"
#include "mtkcam-core/feature/eis/eis_hal_imp.h"
#include "mtkcam-core/feature/eis/eis_macro.h"
#include "mtkcam-interfaces/def/UITypes.h"
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"
#include "mtkcam-interfaces/utils/std/common.h"
#include "mtkcam-interfaces/utils/sys/SensorProvider.h"
#include "mtkcam-interfaces/feature/featurepolicy/featurepolicy_ctrl_if.h"
#include "mtkcam-interfaces/feature/utils/FeatureCache.h"

using mcam::IImageBuffer;
using mtk::hal3a::IHal3AAssist;
using NSCam::EIS::EisInfo;
using NSCam::Utils::SENSOR_TYPE_ACCELERATION;
using NSCam::Utils::SENSOR_TYPE_GAME_ROTATION_VECTOR;
using NSCam::Utils::SENSOR_TYPE_GYRO;
using NSCam::Utils::SENSOR_TYPE_SOIS_WIDE_DATA;
using NSCam::Utils::SENSOR_TYPE_SOIS_TELE_DATA;
using NSCam::Utils::SENSOR_TYPE_SOIS_ULTRA_WIDE_DATA;
using NSCam::Utils::SENSOR_TYPE_SOIS_ULTRA_TELE_DATA;
using NSCam::Utils::SENSOR_TYPE_MAGNETIC_FIELD;
using NSCam::Utils::SensorData;
using NSCam::Feature::EISCache;
using NSCam::MSize;
using NSCam::MSizeF;
using NSCam::MRect;
using NSCam::MRectF;
using NSCam::MPoint;
using NSCam::MPointF;
using std::mutex;
using std::queue;
using std::vector;

/*******************************************************************************
 *
 ********************************************************************************/
#define EIS_HAL_DEBUG

#ifdef EIS_HAL_DEBUG

#undef __func__
#define __func__ __FUNCTION__

#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

CAM_ULOG_DECLARE_MODULE_ID(_MOD_P2_INTEGRITY);

#undef MY_LOGD
#undef MY_LOGD
#undef MY_LOGI
#undef MY_LOGW
#undef MY_LOGE
#undef MY_TRACE_API_LIFE
#undef MY_TRACE_FUNC_LIFE
#undef MY_TRACE_TAG_LIFE

#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s]" fmt, __func__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s]" fmt, __func__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("[%s] WRN(%5d):" fmt, __func__, __LINE__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("[%s] %s ERROR(%5d):" fmt, __func__, __FILE__, __LINE__, ##arg)

#define MY_S_LOGD(fmt, arg...) \
  CAM_ULOGMD("[%s][Cam::%d]" fmt, __func__, mSensorIdx, ##arg)
#define MY_S_LOGI(fmt, arg...) \
  CAM_ULOGMI("[%s][Cam::%d]" fmt, __func__, mSensorIdx, ##arg)
#define MY_S_LOGW(fmt, arg...) \
  CAM_ULOGMW("[%s][Cam::%d] WRN(%5d):" fmt, __func__, mSensorIdx, \
             __LINE__, ##arg)
#define MY_S_LOGE(fmt, arg...) \
  CAM_ULOGME("[%s][Cam::%d] %s ERROR(%5d):" fmt, __func__, mSensorIdx, \
             __FILE__, __LINE__, ##arg)
#define MY_LOGD_IF(cond, ...) \
      do {                        \
        if ((cond)) {             \
          MY_S_LOGD(__VA_ARGS__);   \
        }                         \
      } while (0)
#define MY_TRACE_API_LIFE() CAM_ULOGM_APILIFE()
#define MY_TRACE_FUNC_LIFE() CAM_ULOGM_FUNCLIFE()
#define MY_TRACE_TAG_LIFE(name) CAM_ULOGM_TAGLIFE(name)
#endif

#define EIS_HAL_NAME "EisHal"
#define START_NDD_CMD "vendor.debug.ndd.prv_ready"
#define intPartShift 8
#define floatPartShift (31 - intPartShift)
#define DEBUG_DUMP_FRAMW_NUM 10
mutex EisHalImp::sInstanceMutex;

#define IF_COND_RETURN_VALUE(cond, ret) \
  if (cond) {                           \
    MY_S_LOGE("Check fail!");           \
    return ret;                         \
  }

#define IF_COND_RETURN(cond)  \
  if (cond) {                 \
    MY_S_LOGE("Check fail!"); \
    return;                   \
  }

/*******************************************************************************
 *
 ********************************************************************************/
static char* mapPosition(MUINT32 idx) {
  switch (idx) {
    case 0:
      return "WIDE";
    case 1:
      return "FRONT";
    case 2:
      return "UW";
    case 3:
      return "TELE";
    default:
      MY_LOGW("Unsupported it(%d)", idx);
      return "UNKNOWN";
  }
}

template <const unsigned int aSensorIdx>
EisHal* EisHalObj<aSensorIdx>::GetInstance(const EisInfo& eisInfo) {
  static EisHalObj<aSensorIdx> spInstance(eisInfo);
  return &spInstance;
}

template <const unsigned int aSensorIdx>
void EisHalObj<aSensorIdx>::destroyInstance(void) {}

MVOID EisHalImp::GetSensorData(const MUINT32 sensorIdx) {
  vector<SensorData> sensorData;
  {
    MY_TRACE_TAG_LIFE("SensorProvider::getAllSensorData");
    mpSensorProvider->getAllSensorData(SENSOR_TYPE_GYRO, sensorData);
  }

  for (MUINT32 i = 0; i < sensorData.size(); i++) {
    // place with ascending timestamp
    int index = (sensorData.front().timestamp < sensorData.back().timestamp)
                    ? i
                    : sensorData.size() - (i + 1);

    EIS_GyroRecord tmp;
    tmp.x = sensorData[index].gyro[0];
    if (UNLIKELY(mGyroReverse)) {
      tmp.y = -sensorData[index].gyro[1];
      tmp.z = -sensorData[index].gyro[2];
    } else {
      tmp.y = sensorData[index].gyro[1];
      tmp.z = sensorData[index].gyro[2];
    }
    tmp.ts = sensorData[index].timestamp;

    mGyroTimestamp.push_back(tmp.ts);
    mGyroData.push_back(tmp.x);
    mGyroData.push_back(tmp.y);
    mGyroData.push_back(tmp.z);
  }

  if (mOisEnable && mpSensorProvider->isEnabled(mOisType)) {
    mpSensorProvider->getAllSensorData(mOisType, sensorData);
    for (MUINT32 i = 0; i < sensorData.size(); i++) {
        // place with ascending timestamp
        int index =
          (sensorData.front().timestamp < sensorData.back().timestamp) ?
            i : sensorData.size() - (i + 1);
        mOisTimestamp.push_back(sensorData[index].timestamp);
        mOisGyroX.push_back(sensorData[index].oisGyro[0]);
        mOisGyroY.push_back(sensorData[index].oisGyro[1]);
        mOisX.push_back(sensorData[index].ois[0]);
        mOisY.push_back(sensorData[index].ois[1]);
        mOisHallX.push_back(sensorData[index].oisHall[0]);
        mOisHallY.push_back(sensorData[index].oisHall[1]);
    }
  }

  if (mAssistSensor) {
    mpSensorProvider->getAllSensorData(SENSOR_TYPE_ACCELERATION, sensorData);
    for (MUINT32 i = 0; i < sensorData.size(); i++) {
      int index = (sensorData.front().timestamp < sensorData.back().timestamp)
                      ? i
                      : sensorData.size() - (i + 1);
      mAccTimestamp.push_back(sensorData[index].timestamp);
      mAccData.push_back(sensorData[index].acceleration[0]);
      mAccData.push_back(sensorData[index].acceleration[1]);
      mAccData.push_back(sensorData[index].acceleration[2]);
    }
    mpSensorProvider->getAllSensorData(SENSOR_TYPE_MAGNETIC_FIELD, sensorData);
    for (MUINT32 i = 0; i < sensorData.size(); i++) {
      int index = (sensorData.front().timestamp < sensorData.back().timestamp)
                      ? i
                      : sensorData.size() - (i + 1);
      mMagTimestamp.push_back(sensorData[index].timestamp);
      mMagData.push_back(sensorData[index].magnetic[0]);
      mMagData.push_back(sensorData[index].magnetic[1]);
      mMagData.push_back(sensorData[index].magnetic[2]);
    }
    mpSensorProvider->getAllSensorData(SENSOR_TYPE_GAME_ROTATION_VECTOR,
                                       sensorData);
    for (MUINT32 i = 0; i < sensorData.size(); i++) {
      int index = (sensorData.front().timestamp < sensorData.back().timestamp)
                      ? i
                      : sensorData.size() - (i + 1);
      mRotVecTimestamp.push_back(sensorData[index].timestamp);
      mRotVecData.push_back(sensorData[index].data[0]);
      mRotVecData.push_back(sensorData[index].data[1]);
      mRotVecData.push_back(sensorData[index].data[2]);
      mRotVecData.push_back(sensorData[index].data[3]);
    }
  }
}

/*******************************************************************************
 *
 ********************************************************************************/
EisHal* EisHal::CreateInstance(char const* userName,
                               const EisInfo& eisInfo,
                               const MUINT32& aSensorIdx) {
  return EisHalImp::GetInstance(eisInfo, aSensorIdx);
}

/*******************************************************************************
 *
 ********************************************************************************/
EisHal* EisHalImp::GetInstance(const EisInfo& eisInfo,
                               const MUINT32& aSensorIdx) {
  std::lock_guard<mutex> lock(sInstanceMutex);
  MY_LOGD("sensorIdx(%u)", aSensorIdx);

  switch (aSensorIdx) {
    case 0:
      return EisHalObj<0>::GetInstance(eisInfo);
    case 1:
      return EisHalObj<1>::GetInstance(eisInfo);
    case 2:
      return EisHalObj<2>::GetInstance(eisInfo);
    case 3:
      return EisHalObj<3>::GetInstance(eisInfo);
    case 4:
      return EisHalObj<4>::GetInstance(eisInfo);
    case 5:
      return EisHalObj<5>::GetInstance(eisInfo);
    case 6:
      return EisHalObj<6>::GetInstance(eisInfo);
    case 7:
      return EisHalObj<7>::GetInstance(eisInfo);
    case 8:
      return EisHalObj<8>::GetInstance(eisInfo);
    case 9:
      return EisHalObj<9>::GetInstance(eisInfo);
    default:
      MY_LOGW("Current limit is 10 sensors, use 0");
      return EisHalObj<0>::GetInstance(eisInfo);
  }
}

/*******************************************************************************
 *
 ********************************************************************************/
MVOID EisHalImp::DestroyInstance(char const* userName) {
  std::lock_guard<mutex> lock(mLock);
  MY_LOGD("%s", userName);

  //====== Check Reference Count ======
  if (mUsers <= 0) {
    std::lock_guard<mutex> lock(sInstanceMutex);
    MY_LOGD("mSensorIdx(%u) has 0 user", mSensorIdx);
    MUINT32 sensorIndex = mSensorIdx;

    switch (mSensorIdx) {
      case 0:
        EisHalObj<0>::destroyInstance();
        break;
      case 1:
        EisHalObj<1>::destroyInstance();
        break;
      case 2:
        EisHalObj<2>::destroyInstance();
        break;
      case 3:
        EisHalObj<3>::destroyInstance();
        break;
      case 4:
        EisHalObj<4>::destroyInstance();
        break;
      case 5:
        EisHalObj<5>::destroyInstance();
        break;
      case 6:
        EisHalObj<6>::destroyInstance();
        break;
      case 7:
        EisHalObj<7>::destroyInstance();
        break;
      case 8:
        EisHalObj<8>::destroyInstance();
        break;
      case 9:
        EisHalObj<9>::destroyInstance();
        break;
      default:
        MY_LOGW(" %d is not exist", mSensorIdx);
    }
    MY_LOGD("EISHal mSensorIdx(%u) is destroyed", sensorIndex);
  }
}

/*******************************************************************************
 *
 ********************************************************************************/
EisHalImp::EisHalImp(const EisInfo& eisInfo,
                     const MUINT32& aSensorIdx)
    : EisHal(),
      mEisInfo(eisInfo),
      mSensorIdx(aSensorIdx) {
  //> member variable
  mEisPlusResult.GridX = 0;
  mEisPlusResult.GridY = 0;
  mEisPlusResult.ClipX = 0;
  mEisPlusResult.ClipY = 0;
  mEisPlusResult.GridX_standard = 0;
  mEisPlusResult.GridY_standard = 0;

  memset(&mEisPlusAlgoInitData, 0, sizeof(mEisPlusAlgoInitData));
  memset(&mEisPlusGetProcData, 0, sizeof(mEisPlusGetProcData));
  memset(&mGyroAlgoInitData, 0, sizeof(mGyroAlgoInitData));
  memset(&mGyroSetProcData, 0, sizeof(mGyroSetProcData));
  memset(&mSatRTParam, 0, sizeof(mSatRTParam));
  memset(mSatInitParam.satToEis_realtimeParams, 0,
    sizeof(mSatInitParam.satToEis_realtimeParams));
  memset(mSensorInfo, 0, sizeof(mSensorInfo));
  memset(mWarpGrid, 0, sizeof(mWarpGrid));
  memset(&mEisPlusInitParam, 0, sizeof(mEisPlusInitParam));
}

/*******************************************************************************
 *
 ********************************************************************************/
MINT32 EisHalImp::Init() {
  MY_TRACE_API_LIFE();

  //====== Check Reference Count ======
  std::lock_guard<mutex> lock(mLock);

  if (mUsers > 0) {
    mUsers++;
    MY_LOGD("sensorIdx(%u) has %d users", mSensorIdx, mUsers);
    return EIS_RETURN_NO_ERROR;
  }

  //====== Dynamic Debug ======
  mEISInterval = 2;
  mOISInterval = 1;

  mDebugDump = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.eis.dump", mDebugDump);
  mEMEnabled = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.eis.EMEnabled", mEMEnabled);
  mEISInterval = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.eis.setinterval", mEISInterval);
  mOISInterval = property_get_int32(
    "vendor.debug.eis.ois.setinterval", mOISInterval);
  mDisableGyroData = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.eis.disableGyroData", mDisableGyroData);
  mSourceDump = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.eis.sourcedump", mSourceDump);
  mGyroOnly = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.eis.GyroOnly", mGyroOnly);
  mImageOnly = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.eis.ImageOnly", mImageOnly);
  mAssistSensor = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.eis.assistsensor", mAssistSensor);
  mCentralCrop = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.eis.centralcrop", mCentralCrop);
  mBypassWaitGyro = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.eis.bypasswaitgyro", mBypassWaitGyro);
  mOisHallValid = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.sensorprovider.ois.hall", mOisHallValid);
  if (mSourceDump >= 1) {
    if (mkdir(EIS_DUMP_FOLDER_PATH, S_IRWXU | S_IRWXG))
      MY_S_LOGW("mkdir %s failed", EIS_DUMP_FOLDER_PATH);
  }

  mCurSensorIdx = mSensorIdx;

  MY_LOGD("(%p)  mSensorIdx(%u) init", this, mSensorIdx);

  //====== Create Sensor Object ======

  m_pHalSensorList = NSCam::IHalSensorList::get();
  if (m_pHalSensorList == NULL) {
    MY_S_LOGE("IHalSensorList::get fail");
    goto create_fail_exit;
  }

  m_p3aHal = IHal3AAssist::createInstance(mSensorIdx);
  if (m_p3aHal == NULL) {
    MY_S_LOGE("m_p3aHal create fail");
    goto create_fail_exit;
  }

  //====== Create EIS Algorithm Object ======

  m_pEisPlusAlg = MTKEisPlus::createInstance(&mEisPlusInitParam);

  if (m_pEisPlusAlg == NULL) {
    MY_S_LOGE("MTKEisPlus::createInstance fail");
    goto create_fail_exit;
  }

  m_pGisAlg = MTKGyro::createInstance();

  if (m_pGisAlg == NULL) {
    MY_S_LOGE("MTKGyro::createInstance fail");
    goto create_fail_exit;
  }

  mOisMode = EISCache::getInstance()->getOisMode();
  if (mOisMode.count(mSensorIdx) &&
      mOisMode[mSensorIdx] != MTK_EIS_FEATURE_OIS_OFF) {
    mOisEnable = true;
    switch (mOisMode[mSensorIdx]) {
      case MTK_EIS_FEATURE_SOIS_WIDE:
        mOisType = SENSOR_TYPE_SOIS_WIDE_DATA;
        break;
      case MTK_EIS_FEATURE_SOIS_ULTRA_WIDE:
        mOisType = SENSOR_TYPE_SOIS_ULTRA_WIDE_DATA;
        break;
      case MTK_EIS_FEATURE_SOIS_TELE:
        mOisType = SENSOR_TYPE_SOIS_TELE_DATA;
        break;
      case MTK_EIS_FEATURE_SOIS_ULTRA_TELE:
        mOisType = SENSOR_TYPE_SOIS_ULTRA_TELE_DATA;
        break;
      default:
        MY_LOGW("Unknown mOisMode[%d]", mOisMode[mSensorIdx]);
        mOisType = SENSOR_TYPE_SOIS_WIDE_DATA;
    }
    MY_LOGD("cam[%d] oisMode(%d)", mSensorIdx, mOisMode[mSensorIdx]);
  }

  //====== Increase User Count ======
  mUsers++;

  if (mDBHandler == NULL) {
    mDBHandler = NSCam::FeaturePolicy::DBHandler::create();
  }

  MY_LOGD("-");
  return EIS_RETURN_NO_ERROR;

create_fail_exit:

  if (m_pHalSensorList != NULL) {
    m_pHalSensorList = NULL;
  }

  if (m_pEisPlusAlg != NULL) {
    m_pEisPlusAlg->EisPlusReset();
    m_pEisPlusAlg->destroyInstance(m_pEisPlusAlg);
    m_pEisPlusAlg = NULL;
  }

  MY_LOGD("-");
  return EIS_RETURN_NULL_OBJ;
}

/*******************************************************************************
 *
 ********************************************************************************/
MINT32 EisHalImp::Uninit() {
  MY_TRACE_API_LIFE();

  std::lock_guard<mutex> lock(mLock);

  //====== Check Reference Count ======

  if (mUsers <= 0) {
    MY_LOGD("mSensorIdx(%u) has 0 user", mSensorIdx);
    return EIS_RETURN_NO_ERROR;
  }

  //====== Uninitialize ======

  mUsers--;  // decrease referebce count

  if (mUsers == 0) {
    MINT32 err = EIS_RETURN_NO_ERROR;

    MY_LOGD("mSensorIdx(%u) uninit", mSensorIdx);

    //======  Release EIS Algo Object ======

    if (UNLIKELY(mDebugDump >= 2)) {
      MY_S_LOGD("mIsEisPlusConfig(%d)", mIsEisPlusConfig);
      if (mIsEisPlusConfig == 1) {
        err = m_pEisPlusAlg->EisPlusFeatureCtrl(
            EIS_PLUS_FEATURE_SAVE_LOG,
            reinterpret_cast<MVOID*>(&mTsForAlgoDebug), NULL);
        if (err != S_EIS_PLUS_OK) {
          MY_S_LOGE("EisPlusFeatureCtrl(EIS_PLUS_FEATURE_SAVE_LOG) fail(0x%x)",
                  err);
        }
      }
    }

    if (UNLIKELY(mSourceDump || mDebugDump >= 2 || mEMEnabled == 1)) {
      MY_S_LOGD("mIsEisPlusConfig(%d)", mIsEisPlusConfig);
      if (mIsEisPlusConfig == 1) {
        err = m_pGisAlg->GyroFeatureCtrl(
            GYRO_FEATURE_SAVE_LOG, reinterpret_cast<MVOID*>(&mTsForAlgoDebug),
            NULL);
        if (err != S_GYRO_OK) {
          MY_S_LOGE("GyroFeatureCtrl(GYRO_FEATURE_SAVE_LOG) fail(0x%x)", err);
        }
      }
    }

    if (m_pGisAlg != NULL) {
      MY_LOGD("m_pGisAlg uninit");
      m_pGisAlg->GyroReset();
      m_pGisAlg->destroyInstance(m_pGisAlg);
      m_pGisAlg = NULL;
    }

    if (m_pEisPlusAlg != NULL) {
      MY_LOGD("m_pEisPlusAlg uninit");
      m_pEisPlusAlg->EisPlusReset();
      m_pEisPlusAlg->destroyInstance(m_pEisPlusAlg);
      m_pEisPlusAlg = NULL;
    }

    // Next-Gen EIS
    if (mpSensorProvider != NULL) {
      MY_LOGD("mpSensorProvider uninit");
      mpSensorProvider->disableSensor(SENSOR_TYPE_GYRO);
      if (mOisEnable) {
        mpSensorProvider->disableSensor(mOisType);
      }

      if (mAssistSensor) {
        mpSensorProvider->disableSensor(SENSOR_TYPE_ACCELERATION);
        mpSensorProvider->disableSensor(SENSOR_TYPE_MAGNETIC_FIELD);
        mpSensorProvider->disableSensor(SENSOR_TYPE_GAME_ROTATION_VECTOR);
      }
      mpSensorProvider = NULL;
    }
    mOisEnable = MFALSE;

    //====== Destroy Sensor Object ======
    if (m_pHalSensorList != NULL) {
      m_pHalSensorList = NULL;
    }

    //======  Release Memory and IMem Object ======
    //>  free EIS Plus working buffer
    if (m_pEisPlusWorkBuf != NULL) {
      m_pEisPlusWorkBuf->unlockBuf("EIS_HAL");
      m_pEisPlusWorkBuf = NULL;
    }

    //>  free GIS working buffer
    if (m_pGisWorkBuf != NULL) {
      m_pGisWorkBuf->unlockBuf("EIS_HAL");
      m_pGisWorkBuf = NULL;
    }
    EISCache::getInstance()->resetTGCrop();

    //======  Reset Member Variable ======
    mIsEisConfig = 0;
    mIsEisPlusConfig = 0;
    mWarpmapW = 0;
    mWarpmapH = 0;
    mMVWidth = 0;
    mMVHeight = 0;

    mEISInterval = 0;
    mEMEnabled = 0;
    mDebugDump = 0;
    mDisableGyroData = 0;
    mDBHandler = NULL;
    mDumpConfiged = MFALSE;
    mStreamOrder = 0;

    mFSCInfo = FSC_INFO_T();
    memset(&mEisPlusAlgoInitData, 0, sizeof(mEisPlusAlgoInitData));
    memset(&mEisPlusGetProcData, 0, sizeof(mEisPlusGetProcData));
    memset(&mGyroAlgoInitData, 0, sizeof(mGyroAlgoInitData));
    memset(&mGyroSetProcData, 0, sizeof(mGyroSetProcData));
  } else {
    MY_LOGD("mSensorIdx(%u) has %d users", mSensorIdx, mUsers);
  }

  if (mpSourceDumpFp != NULL) {
    closeSourceDumpFile();
  }

  return EIS_RETURN_NO_ERROR;
}

/*******************************************************************************
 *
 ********************************************************************************/
MINT32 EisHalImp::CreateMemBuf(
    MUINT32 memSize,
    std::shared_ptr<mcam::IImageBuffer>& spImageBuf) {
  MY_TRACE_FUNC_LIFE();

  MINT32 err = EIS_RETURN_NO_ERROR;
  MY_S_LOGD("Size(%u)", memSize);
  mcam::IImageBufferAllocator::ImgParam param(NSCam::eImgFmt_BLOB,
                                              NSCam::MSize(memSize, 1),
                                              mcam::eBUFFER_USAGE_SW_MASK);

  spImageBuf =
      mcam::IImageBufferAllocator::alloc("EIS_HAL", "EisWorkBuf", param);
  return err;
}

/*******************************************************************************
 *
 ********************************************************************************/
MINT32 EisHalImp::GetSensorInfo(MUINT32 sensorID) {
  MY_TRACE_FUNC_LIFE();

  MINT32 err = EIS_RETURN_NO_ERROR;

  mSensorInfo[sensorID].mSensorDev =
      m_pHalSensorList->querySensorDevIdx(sensorID);

  m_pHalSensor = m_pHalSensorList->createSensor(EIS_HAL_NAME, 1, &sensorID);

  if (LIKELY(m_pHalSensor != NULL)) {
    err = m_pHalSensor->sendCommand(
        mSensorInfo[sensorID].mSensorDev,
        NSCam::SENSOR_CMD_GET_PIXEL_CLOCK_FREQ,
        (MUINTPTR)&mSensorInfo[sensorID].mSensorPixelClock, 0, 0);
    if (err != EIS_RETURN_NO_ERROR) {
      MY_S_LOGE("SENSOR_CMD_GET_PIXEL_CLOCK_FREQ is fail(0x%x)", err);
      return EIS_RETURN_API_FAIL;
    }
    mFacing = m_pHalSensorList->queryFacingDirection(sensorID);

    err = m_pHalSensor->sendCommand(
        mSensorInfo[sensorID].mSensorDev,
        NSCam::SENSOR_CMD_GET_FRAME_SYNC_PIXEL_LINE_NUM,
        (MUINTPTR)&mSensorInfo[sensorID].mSensorLinePixel, 0, 0);
    if (err != EIS_RETURN_NO_ERROR) {
      MY_S_LOGE("SENSOR_CMD_GET_PIXEL_CLOCK_FREQ is fail(0x%x)", err);
      return EIS_RETURN_API_FAIL;
    }

    SensorCropWinInfo cropInfo;
    err = m_pHalSensor->sendCommand(mSensorInfo[sensorID].mSensorDev,
                                    NSCam::SENSOR_CMD_GET_SENSOR_CROP_WIN_INFO,
                                    (MUINTPTR)&mSensorMode, (MUINTPTR)&cropInfo,
                                    0);

    if (err != 0 || cropInfo.full_w == 0 || cropInfo.full_h == 0 ||
        cropInfo.w0_size == 0 || cropInfo.h0_size == 0) {
      MY_S_LOGW("Get sensor crop info failed[%d], (%d,%d,%d,%d)", err,
              cropInfo.full_w, cropInfo.full_h, cropInfo.w0_size,
              cropInfo.h0_size);
    } else {
      mSensorInfo[sensorID].mSensorCropInfo = cropInfo;
    }

    m_pHalSensor->destroyInstance(EIS_HAL_NAME);
    m_pHalSensor = NULL;

  } else {
    MY_S_LOGE("m_pHalSensorList->createSensor fail, m_pHalSensor == NULL");
  }

  MY_LOGD("sensorIdx(%u) mSensorDev(%u), pixelclock (%d), pixelline(%x) "
          "facing(%d)",
          sensorID, mSensorInfo[sensorID].mSensorDev,
          mSensorInfo[sensorID].mSensorPixelClock,
          mSensorInfo[sensorID].mSensorLinePixel,
          mFacing);

  return EIS_RETURN_NO_ERROR;
}

MINT32 EisHalImp::EnableSensor() {
  {
    MY_TRACE_TAG_LIFE("SensorProvider::createInstance");
    mpSensorProvider =
        NSCam::Utils::SensorProvider::createInstance(EIS_HAL_NAME);
  }

  {
    MY_TRACE_TAG_LIFE("SensorProvider::enableSensor");
    mGyroEnable =
      mpSensorProvider->enableSensor(SENSOR_TYPE_GYRO, mEISInterval);
    if (mOisEnable) {
      mpSensorProvider->enableSensor(mOisType, mOISInterval);
    }
    if (mAssistSensor) {
      // Check performance impact
      mAccEnable = mpSensorProvider->enableSensor(SENSOR_TYPE_ACCELERATION,
                                                  mEISInterval);
      mpSensorProvider->enableSensor(SENSOR_TYPE_MAGNETIC_FIELD, mEISInterval);
      mpSensorProvider->enableSensor(SENSOR_TYPE_GAME_ROTATION_VECTOR,
                                     mEISInterval);
    }
  }
  MY_S_LOGD("EN:(Acc,Gyro)=(%d,%d), interval(gyro,ois)=(%d,%d)",
    mAccEnable, mGyroEnable, mEISInterval, mOISInterval);

  return EIS_RETURN_NO_ERROR;
}

MINT32 EisHalImp::CalcSensorTrs(MUINT32 sensorID, double rst) {
  MDOUBLE tRS = rst;

  MY_S_LOGD("calculated tRS: %f", tRS);

  // Replace the tRS from the table by current sensor mode
  mSensorInfo[sensorID].mRecordParameter[0] = tRS;
  tRS += mSensorInfo[sensorID].mRecordParameter[5];

  // Check 30 fps maxmum
  if (tRS > 0.042f) {
    MY_S_LOGW("30 fps tRS+tOffset: %f should be small than 0.042 ms", tRS);
  }
  mSensorInfo[sensorID].mtRSTime = (MINT64)((MDOUBLE)tRS * 1000000.0f);
  MY_LOGD_IF(mDebugDump, "waiting gyro time: %" PRIi64 " ",
    mSensorInfo[sensorID].mtRSTime);
  return EIS_RETURN_NO_ERROR;
}

MVOID EisHalImp::configMVNumber(const EIS_HAL_CONFIG_DATA& apEisConfig,
                                MINT32* mvWidth,
                                MINT32* mvHeight) {
  if (apEisConfig.imgiW == 0 || apEisConfig.imgiH == 0) {
    MY_S_LOGE("configMVNumber failed, width=%d, height=%d",
      apEisConfig.imgiW, apEisConfig.imgiH);
    return;
  }

  EISCustom::getMVNumber(apEisConfig.imgiW, apEisConfig.imgiH, mvWidth,
                         mvHeight);
}

MBOOL EisHalImp::getEisTuningData(const NSCam::MSize prvImgSize) {
  // EIS50_CALIBRATION_DATA
  EIS50_CALIBRATION_DATA& caliData =
    mEisPlusAlgoInitData.EIS50_CalibrationData;
  caliData.sensor_id = mEisOptGeoCalTuning->sensor_id;
  // char* camera_position;
  caliData.calibration_source = mEisOptGeoCalTuning->calibration_source;
  caliData.num_AfLensPosition = mEisOptGeoCalTuning->num_AfLensPosition;
  caliData.num_OpticalZoomPosition =
    mEisOptGeoCalTuning->num_OpticalZoomPosition;
  caliData.calibration_Domain_Width =
    mEisOptGeoCalTuning->calibration_Domain_Width;
  caliData.calibration_Domain_Height =
    mEisOptGeoCalTuning->calibration_Domain_Height;
  caliData.mesh_width = mEisOptGeoCalTuning->mesh_Width;
  caliData.mesh_height = mEisOptGeoCalTuning->mesh_Height;
  caliData.normalized_AfLensPositions =
    mEisOptGeoCalTuning->normalized_AfLensPositions;
  caliData.normalized_OpticalZoomPositions =
    mEisOptGeoCalTuning->normalized_OpticalZoomPositions;
  caliData.meshVertXY = mEisOptGeoCalTuning->meshVertXY;
  caliData.meshVertLngLat = mEisOptGeoCalTuning->meshVertLngLat;
  // currently not used
  // caliData.meshTriangleVertIndices =
  //   mEisOptGeoCalTuning->meshTriangleVertIndices;
  MY_LOGD_IF(mDebugDump, "EIS50_CalibrationData (s:%d NULL source:%d "
    "pos:%d %d domain:%d %d mesh:%d %d)",
    caliData.sensor_id, caliData.calibration_source,
    caliData.num_AfLensPosition, caliData.num_OpticalZoomPosition,
    caliData.calibration_Domain_Width, caliData.calibration_Domain_Height,
    caliData.mesh_width, caliData.mesh_height);

  // EIS50_TUNING_PARAM
  EIS50_TUNING_PARA_STRUCT& eisTuning =
    mEisPlusAlgoInitData.EIS50_TuningParameters;
  eisTuning.z_compensationRatio = mEisTuning->z_compensation_ratio;
  eisTuning.record_currentWeight = mEisTuning->record_current_weight;
  eisTuning.record_marginSafeRatio = mEisTuning->record_margin_safe_ratio;
  eisTuning.record_fallbackRatio = mEisTuning->record_fallback_ratio;
  eisTuning.preview_currentWeight = mEisTuning->preview_current_weight;
  eisTuning.preview_v_marginRatio = mEisTuning->preview_v_margin_ratio;
  eisTuning.preview_v_fallbackRatio = mEisTuning->preview_v_fallback_ratio;
  eisTuning.preview_p_fallbackRatio = mEisTuning->preview_p_fallback_ratio;
  memcpy(eisTuning.preview_v_fallback_controlPoint,
    mEisTuning->preview_v_fallback_controlpoint,
    sizeof(eisTuning.preview_v_fallback_controlPoint));
  memcpy(eisTuning.preview_p_fallback_controlPoint,
    mEisTuning->preview_p_fallback_controlpoint,
    sizeof(eisTuning.preview_p_fallback_controlPoint));
  eisTuning.preview_defaultFallbackRate =
    mEisTuning->preview_default_fallback_rate;
  eisTuning.mblur_enable = mEisTuning->mblur_enable;
  eisTuning.mblur_expBase = mEisTuning->mblur_exp_base;
  eisTuning.mblur_expConst = mEisTuning->mblur_exp_const;
  eisTuning.ois_control_active_exposure_threshold =
    mEisTuning->ois_control_active_exposure_threshold;
  eisTuning.force_fullcomp_angle_rad_threshold =
    mEisTuning->force_fullcomp_angle_rad_threshold;
  eisTuning.frontcam_rsc_strength = mEisTuning->frontcam_rsc_strength;
  eisTuning.ignore_gyro_noise_angle_rad_threshold =
    mEisTuning->ignore_gyro_noise_angle_rad_threshold;
  eisTuning.mesh_morphed_to_rectilinear__proportion =
    mEisTuning->mesh_morphed_to_rectilinear__proportion;
  memcpy(eisTuning.reserved_parameters, mEisTuning->reserved_parameters,
    sizeof(eisTuning.reserved_parameters));
  mEisPlusAlgoInitData.num_vertical_samples = mEisTuning->num_vertical_samples;
  mEisPlusAlgoInitData.margin_definition = mEisTuning->margin_definition;
  mEisPlusAlgoInitData.margin_definition1_side_length_proportion =
    mEisTuning->margin_definition1_side_length_proportion;
  mEisPlusAlgoInitData.margin_definition2_available_angle_degree =
    mEisTuning->margin_definition2_available_angle_degrees;
  mEisPlusAlgoInitData.to_enable_stabilization =
    mEisTuning->to_enable_stabilization;
  mEisPlusAlgoInitData.viewpoint_shift = mEisTuning->viewpoint_shift;
  MY_LOGD_IF(mDebugDump, "EIS50_TuningParameters (z:%f rec:%f %f %f "
    "prv:%f %f %f %f %f blur:%d %d %d thres:%d %f %f mesh:%f stren:%f) "
    "sample:%d margin:%d %f %f en_stab:%d shift:%f",
    eisTuning.z_compensationRatio, eisTuning.record_currentWeight,
    eisTuning.record_marginSafeRatio, eisTuning.record_fallbackRatio,
    eisTuning.preview_currentWeight, eisTuning.preview_v_marginRatio,
    eisTuning.preview_v_fallbackRatio, eisTuning.preview_p_fallbackRatio,
    eisTuning.preview_defaultFallbackRate, eisTuning.mblur_enable,
    eisTuning.mblur_expBase, eisTuning.mblur_expConst,
    eisTuning.ois_control_active_exposure_threshold,
    eisTuning.force_fullcomp_angle_rad_threshold,
    eisTuning.ignore_gyro_noise_angle_rad_threshold,
    eisTuning.mesh_morphed_to_rectilinear__proportion,
    eisTuning.frontcam_rsc_strength,
    mEisPlusAlgoInitData.num_vertical_samples,
    mEisPlusAlgoInitData.margin_definition,
    mEisPlusAlgoInitData.margin_definition1_side_length_proportion,
    mEisPlusAlgoInitData.margin_definition2_available_angle_degree,
    mEisPlusAlgoInitData.to_enable_stabilization,
    mEisPlusAlgoInitData.viewpoint_shift);

  return true;
}

MVOID EisHalImp::startFlushPhase() {
  MY_S_LOGD("trigger START_FLUSH_PHASE");
  m_pEisPlusAlg->EisPlusFeatureCtrl(EIS_PLUS_FEATURE_START_FLUSH_PHASE,
                                    NULL, NULL);
}

MVOID EisHalImp::getPrvSwitchParam(
    EIS_TO_EIS__CAMERA_SWITCHING_PARAMS& param) {
  m_pEisPlusAlg->EisPlusFeatureCtrl(
    EIS_PLUS_FEATURE_GET_PREVIEW_CAMERA_SWITCHING_PARAMS, NULL, &param);
  if (mOisEnable) {
    mpSensorProvider->disableSensor(mOisType);
  }
}

MVOID EisHalImp::setPrvSwitchParam(
    EIS_TO_EIS__CAMERA_SWITCHING_PARAMS& param) {
  m_pEisPlusAlg->EisPlusFeatureCtrl(
    EIS_PLUS_FEATURE_SET_PREVIEW_CAMERA_SWITCHING_PARAMS, &param, NULL);
  if (mOisEnable) {
    mpSensorProvider->enableSensor(mOisType, mOISInterval);
  }
}

MVOID EisHalImp::getRecSwitchParam(
    EIS_TO_EIS__CAMERA_SWITCHING_PARAMS& param) {
  m_pEisPlusAlg->EisPlusFeatureCtrl(
    EIS_PLUS_FEATURE_GET_RECORD_CAMERA_SWITCHING_PARAMS, NULL, &param);
}

MVOID EisHalImp::setRecSwitchParam(
    EIS_TO_EIS__CAMERA_SWITCHING_PARAMS& param) {
  m_pEisPlusAlg->EisPlusFeatureCtrl(
    EIS_PLUS_FEATURE_SET_RECORD_CAMERA_SWITCHING_PARAMS, &param, NULL);
}

MVOID EisHalImp::getGyroSwitchParam(
    GYRO_TO_GYRO__CAMERA_SWITCHING_PARAMS& param) {
  m_pGisAlg->GyroFeatureCtrl(GYRO_FEATURE_GET_CAMERA_SWITCHING_PARAMS,
                             NULL, &param);
}

MVOID EisHalImp::setGyroSwitchParam(
    GYRO_TO_GYRO__CAMERA_SWITCHING_PARAMS& param) {
  m_pGisAlg->GyroFeatureCtrl(GYRO_FEATURE_SET_CAMERA_SWITCHING_PARAMS,
                             &param, NULL);
}

MINT32 EisHalImp::ConfigGyroAlgo(
    const EIS_HAL_CONFIG_DATA& aEisConfig,
    const EIS_PLUS_SET_ENV_INFO_STRUCT& eisInitData) {
  MY_TRACE_FUNC_LIFE();

  MINT32 err = EIS_RETURN_NO_ERROR;

  GYRO_GET_PROC_INFO_STRUCT gyroGetProcData;
  GYRO_SET_WORKING_BUFFER_STRUCT gyroSetworkingbuffer;

  mGyroAlgoInitData.GyroCalInfo.GYRO_sample_rate = 1000 / mEISInterval;
  mGyroAlgoInitData.eis_mode = eisInitData.EIS_mode;

  // Enable available sensor
  mSensorInfo[mSensorIdx].mUsed = MTRUE;  // Default sensor must be enabled.

  if (EIS_RETURN_NO_ERROR != GetSensorInfo(mSensorIdx)) {
    MY_S_LOGE("GetSensorInfo fail");
    return EIS_RETURN_INVALID_DRIVER;
  }

  mGyroAlgoInitData.MVWidth = mMVWidth;
  mGyroAlgoInitData.MVHeight = mMVHeight;

  mGyroAlgoInitData.sensor_Width = aEisConfig.sensorSize.w;
  mGyroAlgoInitData.sensor_Height = aEisConfig.sensorSize.h;

  mGyroAlgoInitData.rrz_crop_X = aEisConfig.recWarpInCrop.p.x;
  mGyroAlgoInitData.rrz_crop_Y = aEisConfig.recWarpInCrop.p.y;

  mGyroAlgoInitData.rrz_crop_Width = aEisConfig.recWarpInCrop.s.w;
  mGyroAlgoInitData.rrz_crop_Height = aEisConfig.recWarpInCrop.s.h;

  mGyroAlgoInitData.rrz_scale_Width = aEisConfig.recWarpInSize.w;
  mGyroAlgoInitData.rrz_scale_Height = aEisConfig.recWarpInSize.h;

  mGyroAlgoInitData.fov_align_Width = aEisConfig.fov_align_Width;
  mGyroAlgoInitData.fov_align_Height = aEisConfig.fov_align_Height;

  mGyroAlgoInitData.FSCSlices = mFSCInfo.numSlices;
  mGyroAlgoInitData.FSC_en = mFSCInfo.isEnabled;
  mGyroAlgoInitData.EnableInterIntraAngle =
      (mAlgoEisMode == ALGO_EIS50_MODE) ? true : false;
  mGyroAlgoInitData.RowSliceNum = RowSliceNum;
  memcpy(mGyroAlgoInitData.NVRAM_TuningParameters,
    mOisCalTuning->oisK_reserved_parameters,
    sizeof(mGyroAlgoInitData.NVRAM_TuningParameters));

  //====== Turn on Eis Configure One Time Flag ======
  if (mFacing == 1) {
    mGyroReverse = MTRUE;
    MY_S_LOGD("Facing(%d), GYRO data reversed", mFacing);
  } else {
    mGyroReverse = MFALSE;
    MY_S_LOGD("Facing(%d), GYRO data normal", mFacing);
  }

  double focalLength = 0;
  double tOffset = 0;
  switch (aEisConfig.sensorMode) {
    case SENSOR_SCENARIO_ID_NORMAL_PREVIEW:
      focalLength = mOisLock ? mGisCalTuning->gisK_focallen_oislock_preview :
                               mGisCalTuning->gisK_focallen_oisunlock_preview;
      tOffset = mOisLock ? mGisCalTuning->gisK_toffset_oislock_preview :
                           mGisCalTuning->gisK_toffset_oisunlock_preview;
      break;
    case SENSOR_SCENARIO_ID_NORMAL_CAPTURE:
      focalLength = mOisLock ? mGisCalTuning->gisK_focallen_oislock_capture :
                               mGisCalTuning->gisK_focallen_oisunlock_capture;
      tOffset = mOisLock ? mGisCalTuning->gisK_toffset_oislock_capture :
                           mGisCalTuning->gisK_toffset_oisunlock_capture;
      break;
    case SENSOR_SCENARIO_ID_NORMAL_VIDEO:
      focalLength = mOisLock ? mGisCalTuning->gisK_focallen_oislock_video :
                               mGisCalTuning->gisK_focallen_oisunlock_video;
      tOffset = mOisLock ? mGisCalTuning->gisK_toffset_oislock_video :
                           mGisCalTuning->gisK_toffset_oisunlock_video;
      break;
    default:
      MY_S_LOGW("Unsupported sensorMode %d, use previewMode as default",
              aEisConfig.sensorMode);
      focalLength = mOisLock ? mGisCalTuning->gisK_focallen_oislock_preview :
                               mGisCalTuning->gisK_focallen_oisunlock_preview;
      tOffset = mOisLock ? mGisCalTuning->gisK_toffset_oislock_preview :
                           mGisCalTuning->gisK_toffset_oisunlock_preview;
      break;
  }

  mSensorInfo[mSensorIdx].mDefWidth = mGisCalTuning->gisK_focallen_domain_x;
  mSensorInfo[mSensorIdx].mDefHeight = mGisCalTuning->gisK_focallen_domain_y;
  mSensorInfo[mSensorIdx].mDefCrop = 0;
  mSensorInfo[mSensorIdx].mRecordParameter[4] = focalLength;
  mSensorInfo[mSensorIdx].mRecordParameter[5] = tOffset;

  CalcSensorTrs(mSensorIdx, aEisConfig.rst);
  EISCustom::getGISParameter(mSensorIdx,
                             mSensorInfo[mSensorIdx].mRecordParameter,
                             &(mSensorInfo[mSensorIdx].mDefWidth),
                             &(mSensorInfo[mSensorIdx].mDefHeight),
                             &(mSensorInfo[mSensorIdx].mDefCrop));
  mTRS = mSensorInfo[mSensorIdx].mRecordParameter[0];

  //> prepare eisPlusAlgoInitData
  ////////////////////////////////////////////////////////////////////////////////////////////////////////

  mGyroAlgoInitData.param_Width = mSensorInfo[mSensorIdx].mDefWidth;
  mGyroAlgoInitData.param_Height = mSensorInfo[mSensorIdx].mDefHeight;
  mGyroAlgoInitData.param_crop_Y = mSensorInfo[mSensorIdx].mDefCrop;
  mGyroAlgoInitData.ProcMode = GYRO_PROC_MODE_MV;
  mGyroAlgoInitData.param = mSensorInfo[mSensorIdx].mRecordParameter;
  mGyroAlgoInitData.param[0] = mTRS;
  mGyroAlgoInitData.sleep_t = 0;
  // memcpy(mGyroAlgoInitData.NVRAM_TuningParameters, m_pNvram->gis.gis_deftRS,
  //   sizeof(mGyroAlgoInitData.NVRAM_TuningParameters));
  mFocalLength = mSensorInfo[mSensorIdx].mRecordParameter[4];

  MY_S_LOGD(
      "def data Rec:(%d, %d)(sensorMode:%d) %f    %f    %f    %f    %f    %f",
      mSensorInfo[mSensorIdx].mDefWidth, mSensorInfo[mSensorIdx].mDefHeight,
      aEisConfig.sensorMode, mSensorInfo[mSensorIdx].mRecordParameter[0],
      mSensorInfo[mSensorIdx].mRecordParameter[1],
      mSensorInfo[mSensorIdx].mRecordParameter[2],
      mSensorInfo[mSensorIdx].mRecordParameter[3],
      mSensorInfo[mSensorIdx].mRecordParameter[4],
      mSensorInfo[mSensorIdx].mRecordParameter[5]);

  mGyroAlgoInitData.crz_crop_X = 0;
  mGyroAlgoInitData.crz_crop_Y = 0;

  mGyroAlgoInitData.crz_crop_Width = aEisConfig.imgiW;
  mGyroAlgoInitData.crz_crop_Height = aEisConfig.imgiH;

  MBOOL isEIS30Opt = EIS_MODE_IS_EIS_30_ENABLED(mEisMode) ? MTRUE : MFALSE;

  if ((aEisConfig.imgiW <= D1_WIDTH) && (aEisConfig.imgiH <= D1_HEIGHT)) {
    mGyroAlgoInitData.block_size = 8;
  } else if ((aEisConfig.imgiW <= ALGOPT_FHD_THR_W) &&
             (aEisConfig.imgiH <= ALGOPT_FHD_THR_H)) {
    mGyroAlgoInitData.block_size = isEIS30Opt ? 48 : 16;
  } else {
    mGyroAlgoInitData.block_size = 96;
  }

  if (UNLIKELY(mSourceDump || mQuickDump || mDebugDump >= 2)) {
    mGyroAlgoInitData.debug = MTRUE;
  }
  if (mDebugDump) {
    MY_S_LOGD("EisConfig IMG w(%d),h(%d)", aEisConfig.imgiW, aEisConfig.imgiH);
    MY_S_LOGD("crz offset x(%d),y(%d)", mGyroAlgoInitData.crz_crop_X,
            mGyroAlgoInitData.crz_crop_Y);
    MY_S_LOGD("crzOut w(%d),h(%d)", mGyroAlgoInitData.crz_crop_Width,
            mGyroAlgoInitData.crz_crop_Height);
    MY_S_LOGD("gyroAlgoInitData block_size(%f) oisToff(%f)",
      mGyroAlgoInitData.block_size, mOisCalTuning->oisK_toffset);
  }

  if (UNLIKELY(mDebugDump > 0) && mFSCInfo.isEnabled) {
    MY_S_LOGD("FSC_en=%d(slice=%d)", mGyroAlgoInitData.FSC_en,
            mGyroAlgoInitData.FSCSlices);
  }

  err = m_pGisAlg->GyroInit(&mGyroAlgoInitData);
  if (err != S_GYRO_OK) {
    MY_S_LOGE("GyroInit fail(0x%x)", err);
    return EIS_RETURN_API_FAIL;
  }

  err = m_pGisAlg->GyroFeatureCtrl(GYRO_FEATURE_GET_PROC_INFO, NULL,
                                   &gyroGetProcData);
  if (err != S_GYRO_OK) {
    MY_S_LOGE("get Gyro proc info fail(0x%x)", err);
    return EIS_RETURN_API_FAIL;
  }

  CreateMemBuf(gyroGetProcData.ext_mem_size, m_pGisWorkBuf);
  m_pGisWorkBuf->lockBuf("EIS_HAL", mcam::eBUFFER_USAGE_SW_MASK);
  if (!m_pGisWorkBuf->getBufVA(0)) {
    MY_S_LOGE("m_pGisWorkBuf create ImageBuffer fail");
    return EIS_RETURN_MEMORY_ERROR;
  }

  gyroSetworkingbuffer.extMemStartAddr =
      reinterpret_cast<MVOID*>(m_pGisWorkBuf->getBufVA(0));
  gyroSetworkingbuffer.extMemSize = gyroGetProcData.ext_mem_size;

  err = m_pGisAlg->GyroFeatureCtrl(GYRO_FEATURE_SET_WORK_BUF_INFO,
                                   &gyroSetworkingbuffer, NULL);
  if (err != S_GYRO_OK) {
    MY_S_LOGE("mGisWorkBuf create IMem fail");
    return EIS_RETURN_API_FAIL;
  }

  return EIS_RETURN_NO_ERROR;
}

MINT32 EisHalImp::CreateEISPlusAlgoBuf() {
  MY_TRACE_FUNC_LIFE();

  MINT32 err = EIS_RETURN_NO_ERROR;
  EIS_PLUS_SET_WORKING_BUFFER_STRUCT eisPlusWorkBufData;

  mEisPlusGetProcData.ext_mem_size = 0;
  mEisPlusGetProcData.Grid_H = 0;
  mEisPlusGetProcData.Grid_W = 0;
  mEisPlusGetProcData.iWidth = mGyroAlgoInitData.rrz_scale_Width;
  mEisPlusGetProcData.iHeight = mGyroAlgoInitData.rrz_scale_Height;

  eisPlusWorkBufData.extMemSize = 0;
  eisPlusWorkBufData.extMemStartAddr = NULL;

  //> Preapre EIS Plus Working Buffer

  err = m_pEisPlusAlg->EisPlusFeatureCtrl(EIS_PLUS_FEATURE_GET_PROC_INFO, NULL,
                                          &mEisPlusGetProcData);
  if (err != S_EIS_PLUS_OK) {
    MY_S_LOGE("EisPlus: EIS_PLUS_FEATURE_GET_PROC_INFO fail(0x%x)", err);
    return EIS_RETURN_API_FAIL;
  }

  MY_S_LOGD("ext_mem_size(%u)", mEisPlusGetProcData.ext_mem_size);

  CreateMemBuf(mEisPlusGetProcData.ext_mem_size, m_pEisPlusWorkBuf);
  m_pEisPlusWorkBuf->lockBuf("EIS_HAL", mcam::eBUFFER_USAGE_SW_MASK);
  if (!m_pEisPlusWorkBuf->getBufVA(0)) {
    MY_S_LOGE("m_pEisPlusWorkBuf create ImageBuffer fail");
    return EIS_RETURN_MEMORY_ERROR;
  }

  MY_S_LOGD("m_pEisPlusWorkBuf : size(%u),virAdd(0x%p)",
          mEisPlusGetProcData.ext_mem_size,
          (MVOID*)m_pEisPlusWorkBuf->getBufVA(0));

  eisPlusWorkBufData.extMemSize = mEisPlusGetProcData.ext_mem_size;
  eisPlusWorkBufData.extMemStartAddr =
      reinterpret_cast<MVOID*>(m_pEisPlusWorkBuf->getBufVA(0));

  err = m_pEisPlusAlg->EisPlusFeatureCtrl(EIS_PLUS_FEATURE_SET_WORK_BUF_INFO,
                                          &eisPlusWorkBufData, NULL);
  if (err != S_EIS_PLUS_OK) {
    MY_S_LOGE("EisPlus: EIS_PLUS_FEATURE_SET_WORK_BUF_INFO fail(0x%x)", err);
    return EIS_RETURN_API_FAIL;
  }

  return EIS_RETURN_NO_ERROR;
}

/*******************************************************************************
 *
 ********************************************************************************/
MINT32 EisHalImp::ConfigRSCMEEis(const EIS_HAL_CONFIG_DATA& aEisConfig,
                                 const MUINT32 eisMode,
                                 const FSC_INFO_T* fscInfo) {
  MY_TRACE_API_LIFE();

  MINT32 err = EIS_RETURN_NO_ERROR;
  mSourceDumpIdx = aEisConfig.sourceDumpIdx;
  mQuickDump = aEisConfig.quickDump;
  bool satValid = false;

  if (mIsEisPlusConfig == 0) {
    MY_S_LOGD("EIS Plus first config");

    EnableSensor();
    mEisMode = eisMode;
    mSensorMode = aEisConfig.sensorMode;
    mStaggerNum = aEisConfig.staggerNum;

    /* Configure matrix dimension
     */
    mAlgoEisMode = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.algo.eis.mode", mAlgoEisMode);
    mEisPlusAlgoInitData.EIS_mode = mAlgoEisMode;

    if (mAlgoEisMode == ALGO_EIS35_MODE) {
      mWarpmapW = EIS35_WARPMAP_WIDTH;
      mWarpmapH = EIS35_WARPMAP_HEIGHT;
    } else {
      mWarpmapW = EIS50_WARPMAP_WIDTH;
      mWarpmapH = EIS50_WARPMAP_HEIGHT;
    }

    MY_S_LOGD(
      "EISMode = (0x%x) isTkEIS(%d) EIS Warp Matrix = Grid W(%d), H(%d)",
      eisMode, aEisConfig.isTkEIS, mWarpmapW, mWarpmapH);

    // get EIS Plus customized data
    GetEisPlusCustomize(&mEisPlusAlgoInitData.eis_plus_tuning_data,
                        &aEisConfig);

    if (UNLIKELY(mDebugDump >= 2)) {
      mEisPlusAlgoInitData.debug = MTRUE;
      MY_S_LOGD("eisPlus debug(%d)", mEisPlusAlgoInitData.debug);
      MY_S_LOGD("EIS Plus tuning_data");
      MY_S_LOGD("warping_mode(%d),effort(%d)",
        mEisPlusAlgoInitData.eis_plus_tuning_data.warping_mode,
        mEisPlusAlgoInitData.eis_plus_tuning_data.effort);
      MY_S_LOGD("search_range(%d,%d)",
        mEisPlusAlgoInitData.eis_plus_tuning_data.search_range_x,
        mEisPlusAlgoInitData.eis_plus_tuning_data.search_range_y);
      MY_S_LOGD("crop_ratio(%d),stabilization_strength(%f)",
        mEisPlusAlgoInitData.eis_plus_tuning_data.crop_ratio,
        mEisPlusAlgoInitData.eis_plus_tuning_data.stabilization_strength);
    }

    //> Init Eis plus

    // EIS 3.0
    GetEis30Customize(&mEisPlusAlgoInitData.eis30_tuning_data, &aEisConfig);

    mEisPlusAlgoInitData.MVWidth = mMVWidth;
    mEisPlusAlgoInitData.MVHeight = mMVHeight;

    mEisPlusAlgoInitData.Gvalid = mAccEnable;
    mEisPlusAlgoInitData.GyroValid = mGyroEnable;
    mEisPlusAlgoInitData.EIS_standard_en = aEisConfig.standard_EIS;
    mEisPlusAlgoInitData.EIS_advance_en = aEisConfig.advanced_EIS;
    mEisPlusAlgoInitData.FSC_margin = EISCustom::getFSCMargin();
    mEisPlusAlgoInitData.eis_LDC_data.DC_n = 0;
    mEisPlusAlgoInitData.sleep_t = 0;
    mEisPlusAlgoInitData.SensorID = mSensorIdx;
    mEisPlusAlgoInitData.WarpGrid_ActualWidth = aEisConfig.warpmapSize.w;
    mEisPlusAlgoInitData.WarpGrid_ActualHeight = aEisConfig.warpmapSize.h;
    mEisPlusAlgoInitData.WarpGrid_StrideWidth = aEisConfig.warpmapStride.w;
    mEisPlusAlgoInitData.WarpGrid_StrideHeight = aEisConfig.warpmapStride.h;
    mEisPlusAlgoInitData.isTurnkeyEis = aEisConfig.isTkEIS;

    mEisPlusAlgoInitData.SAT_Enabled = aEisConfig.isSAT;
    mEisPlusAlgoInitData.isCameraMvEnabled_ForMcnr_AfterEis =
      aEisConfig.isInline;
    mEisPlusAlgoInitData.eis50_CameraMv_InitParams.num_columns =
      aEisConfig.camMvData.camMVColumns;
    mEisPlusAlgoInitData.eis50_CameraMv_InitParams.num_rows =
      aEisConfig.camMvData.camMVRows;
    mEisPlusAlgoInitData.NumOfMaximumFrameBuffered = aEisConfig.queueSize;
    mEisPlusAlgoInitData.Gyro_Enabled = true;
    mEisPlusAlgoInitData.OIS_Enabled = mOisEnable;
    mEisPlusAlgoInitData.is_able_to_consume_margin_in_advance =
      aEisConfig.isInline;

    /* Set up EIS algo mode
     */
    if (EIS_MODE_IS_EIS_GYRO_ENABLED(mEisMode) &&
        EIS_MODE_IS_EIS_IMAGE_ENABLED(mEisMode)) {
      // Fusion
      mEisPlusAlgoInitData.en_gyro_fusion = 1;
      if (UNLIKELY(mDebugDump > 0)) {
        MY_S_LOGD("Run EIS 3.0 Fusion");
      }
    } else if (EIS_MODE_IS_EIS_GYRO_ENABLED(mEisMode) &&
               !EIS_MODE_IS_EIS_IMAGE_ENABLED(mEisMode)) {
      // Gyro-based Only
      mEisPlusAlgoInitData.en_gyro_fusion = 1;
      if (UNLIKELY(mDebugDump > 0)) {
        MY_S_LOGD("Run EIS 3.0 Gyro-based only");
      }
    } else if (EIS_MODE_IS_EIS_IMAGE_ENABLED(mEisMode) &&
               !EIS_MODE_IS_EIS_GYRO_ENABLED(mEisMode)) {
      // Image-based Only
      mEisPlusAlgoInitData.en_gyro_fusion = 0;
      mEisPlusAlgoInitData.GyroValid = 0;
      if (UNLIKELY(mDebugDump > 0)) {
        MY_S_LOGD("Run EIS 3.0 Image-based only");
      }
    } else {
      // fallthrough
      mEisPlusAlgoInitData.en_gyro_fusion = 0;
      MY_S_LOGE("Unknown EIS Mode!");
    }

    if (UNLIKELY((mSourceDump || mQuickDump) && mGyroOnly == 1)) {
      mEisPlusAlgoInitData.en_gyro_fusion = 1;
    }

    if (UNLIKELY((mSourceDump || mQuickDump) && mImageOnly == 1)) {
      mGyroOnly = 0;
      mEisPlusAlgoInitData.en_gyro_fusion = 0;
    }

    mEisPlusAlgoInitData.Customer_LDC_Data.CUSTOMER_LDC_TYPE = 0;

    switch (aEisConfig.warp_precision) {
      case 4:
        mEisPlusAlgoInitData.warpPrecision = EIS_PLUS_WARP_PRECISION_4_BITS;
        break;
      case 5:
        mEisPlusAlgoInitData.warpPrecision = EIS_PLUS_WARP_PRECISION_5_BITS;
        break;
      default:
        mEisPlusAlgoInitData.warpPrecision = EIS_PLUS_WARP_PRECISION_5_BITS;
        MY_S_LOGW(
            "Unsupported warp precision=%d, use default precision=5(idx=%d)",
            aEisConfig.warp_precision, mEisPlusAlgoInitData.warpPrecision);
        break;
    }

    if (fscInfo != NULL) {
      mFSCInfo.numSlices = fscInfo->numSlices;
      mFSCInfo.isEnabled = fscInfo->isEnabled;

      mEisPlusAlgoInitData.FSCSlices = mFSCInfo.numSlices;
      mEisPlusAlgoInitData.FSC_en = mFSCInfo.isEnabled;
    }

    parseEisDB(mSensorIdx);
    ConfigGyroAlgo(aEisConfig, mEisPlusAlgoInitData);

    setEisImgSize(mEisPlusAlgoInitData.sizeSetting_Preview,
                  aEisConfig.prvWarpInCrop,
                  aEisConfig.prvWarpInSize,
                  mSensorInfo[mSensorIdx].mSensorCropInfo,
                  aEisConfig.prvWarpOutSizeF,
                  aEisConfig.prvZoomROI,
                  false);
    setEisImgSize(mEisPlusAlgoInitData.sizeSetting_Record,
                  aEisConfig.recWarpInCrop,
                  aEisConfig.recWarpInSize,
                  mSensorInfo[mSensorIdx].mSensorCropInfo,
                  aEisConfig.recWarpOutSizeF,
                  aEisConfig.recZoomROI,
                  true);
    mEisPlusAlgoInitData.FocalLength = mFocalLength;

    if (UNLIKELY(mDebugDump > 0)) {
      MY_S_LOGD(
        "EIS_MODE=%d,GYRO_VALID=%d,en_gyro_fusion=%d,warpPrecision=%d,FSC_en="
        "%d(slice=%d) camMV(%dx%d) queueSize(%d) FocalLength=%f OIS_En(%d) "
        "consume_margin_in_advance(%d)",
        mEisPlusAlgoInitData.EIS_mode, mEisPlusAlgoInitData.GyroValid,
        mEisPlusAlgoInitData.en_gyro_fusion,
        mEisPlusAlgoInitData.warpPrecision, mEisPlusAlgoInitData.FSC_en,
        mEisPlusAlgoInitData.FSCSlices,
        aEisConfig.camMvData.camMVColumns, aEisConfig.camMvData.camMVRows,
        aEisConfig.queueSize, mEisPlusAlgoInitData.FocalLength,
        mEisPlusAlgoInitData.OIS_Enabled,
        mEisPlusAlgoInitData.is_able_to_consume_margin_in_advance);
    }

    getEisTuningData(aEisConfig.prvWarpInSize);
    satValid = mEisPlusAlgoInitData.SAT_Enabled &&
               (aEisConfig.imgBaseData.satInitData != NULL);
    if (satValid) {
      handleSatData(true, &aEisConfig.imgBaseData, &aEisConfig);
      err = m_pEisPlusAlg->EisPlusFeatureCtrl(
        EIS_PLUS_FEATURE_SET_INIT_PARAMS_FROM_SAT, &mSatInitParam, NULL);
      if (err != S_EIS_PLUS_OK) {
        MY_S_LOGE("set INIT_PARAMS_FROM_SAT fail(0x%x)", err);
        return EIS_RETURN_API_FAIL;
      }
    }

    err = m_pEisPlusAlg->EisPlusInit(&mEisPlusAlgoInitData);
    if (err != S_EIS_PLUS_OK) {
      MY_S_LOGE("EisPlusInit fail(0x%x)", err);
      return EIS_RETURN_API_FAIL;
    }

    CreateEISPlusAlgoBuf();
    mIsEisPlusConfig = 1;
  }

  if (aEisConfig.sourceDumpIdx == 0) {
    mDumpConfiged = false;
  }
  if (mSourceDump || mQuickDump) {
    bool createFile = false;
    if ((mStreamOrder != 0) && (aEisConfig.streamOrder != mStreamOrder)) {
      closeSourceDumpFile();
      createFile = true;
    } else {
      createFile = !mDumpConfiged && (aEisConfig.sourceDumpIdx >= 1);
    }
    if (createFile) {
      createSourceDumpFile(aEisConfig);
      mStreamOrder = aEisConfig.streamOrder;

      BitTrueData data;
      data.eisPlusAlgoInitData = &mEisPlusAlgoInitData;
      data.eisPlusGetProcData = &mEisPlusGetProcData;
      data.gyroInitInfo = &mGyroAlgoInitData;
      data.satInitData = aEisConfig.isSAT ? &mSatInitParam : NULL;
      data.initFile = true;
      dumpBitTrue(data);
    }
  }

  return EIS_RETURN_NO_ERROR;
}

MINT32 EisHalImp::ExecuteGyroAlgo(const EIS_HAL_CONFIG_DATA* apEisConfig,
                                  const MINT64 frameTsBoot,
                                  const MUINT32 aExpTime,
                                  MUINT32 aLExpTime,
                                  GYRO_MV_RESULT_INFO_STRUCT& gyroMVresult,
                                  IMAGE_BASED_DATA* imgBaseData) {
  MY_TRACE_FUNC_LIFE();

  MINT32 err = EIS_RETURN_NO_ERROR;
  if (UNLIKELY(mTsForAlgoDebug == 0)) {
    mTsForAlgoDebug = frameTsBoot;
  }

  MBOOL gyroEnabled = mpSensorProvider->isEnabled(SENSOR_TYPE_GYRO);

  if ((frameTsBoot != 0) && gyroEnabled) {
    MY_TRACE_TAG_LIFE("GetSensorData");

    MINT32 waitTime = 0;
    EIS_GyroRecord lastGyro;
    lastGyro.ts = 0;
    const MINT64 currentTarget =
      frameTsBoot + (mSensorInfo[mCurSensorIdx].mtRSTime * 1000L);
    do {
      if (waitTime >= 10) {
        MY_S_LOGW("Wait gyro timedout! currentTarget= %" PRId64
                " ms, lastGyro= %" PRId64 " ms, systemTime= %" PRId64 " ms",
                currentTarget / 1000000, lastGyro.ts / 1000000,
                getNanosecondsByClockId(CLOCK_BOOTTIME) / 1000000);
        MY_S_LOGW(
          "Detect no gyro data coming timeout(%d ms), now force skip waiting",
          waitTime);
        break;
      }

      // Get sensor data from SensorProvider and push to GyroQueue
      GetSensorData(apEisConfig->sensorIdx);

      MBOOL bGTTarget = MFALSE;
      if (mGyroTimestamp.size()) {
        lastGyro.ts = mGyroTimestamp.back();
      }

      if ((lastGyro.ts >= currentTarget) || mBypassWaitGyro) {
        // Get gyro data successfully
        break;
      }

      waitTime++;

      if (UNLIKELY(mDebugDump >= 1)) {
        if (UNLIKELY(waitTime > 1)) {
          MY_S_LOGD("wait Gyro(%d) target: %" PRId64 " ms, "
            "lastGyro: %" PRId64 " ms, systemTime: %" PRId64 " ms",
            waitTime, currentTarget / 1000000, lastGyro.ts / 1000000,
            getNanosecondsByClockId(CLOCK_BOOTTIME) / 1000000);
        }
      }
      (void) usleep(1000);  // 1ms
    } while (1);
  }

  mGyroSetProcData.MVWidth = mMVWidth;
  mGyroSetProcData.MVHeight = mMVHeight;

  mGyroSetProcData.frame_t = frameTsBoot;
  mGyroSetProcData.frame_AE = aExpTime;

  // New for EIS 3.0
  mGyroSetProcData.cam_idx = mCurSensorIdx;
  mGyroSetProcData.sensor_Width = apEisConfig->sensorSize.w;
  mGyroSetProcData.sensor_Height = apEisConfig->sensorSize.h;
  mGyroSetProcData.param = mSensorInfo[mCurSensorIdx].mRecordParameter;
  mGyroSetProcData.param[0] = apEisConfig->rst;
  mGyroSetProcData.vHDR_idx = apEisConfig->vHDREnabled;
  mGyroSetProcData.frame_LE = aLExpTime;
  mGyroSetProcData.frame_SE = aExpTime;

  mGyroSetProcData.gyro_num = mGyroTimestamp.size();
  mGyroSetProcData.gyro_t_frame = &mGyroTimestamp[0];
  mGyroSetProcData.gyro_xyz_frame = &mGyroData[0];
  if (UNLIKELY(mDebugDump >= 1)) {
    MY_S_LOGD("Gyro data num: %d, video ts: %" PRIi64 " ",
            mGyroSetProcData.gyro_num, frameTsBoot);
  }
  if (mAssistSensor) {
    mGyroSetProcData.acc_num = mAccTimestamp.size() ? mAccTimestamp.size() : 0;
    mGyroSetProcData.mag_num = mMagTimestamp.size() ? mMagTimestamp.size() : 0;
    mGyroSetProcData.grv_num =
        mRotVecTimestamp.size() ? mRotVecTimestamp.size() : 0;
    mGyroSetProcData.acc_t_frame = &mAccTimestamp[0];
    mGyroSetProcData.acc_xyz_frame = &mAccData[0];
    mGyroSetProcData.mag_t_frame = &mMagTimestamp[0];
    mGyroSetProcData.mag_xyz_frame = &mMagData[0];
    mGyroSetProcData.grv_t_frame = &mRotVecTimestamp[0];
    mGyroSetProcData.grv_frame = &mRotVecData[0];
  }

  SensorCropWinInfo& senCrop = mSensorInfo[mSensorIdx].mSensorCropInfo;
  bool sizeRefine =
    (apEisConfig->recWarpInCrop.s.w > senCrop.w2_tg_size) ||
    (apEisConfig->recWarpInCrop.s.h > senCrop.h2_tg_size) ||
    (apEisConfig->recWarpInSize.w > senCrop.w2_tg_size) ||
    (apEisConfig->recWarpInSize.h > senCrop.h2_tg_size);

  mGyroSetProcData.rrz_crop_X = apEisConfig->recWarpInCrop.p.x;
  mGyroSetProcData.rrz_crop_Y = apEisConfig->recWarpInCrop.p.y;

  mGyroSetProcData.rrz_crop_Width = sizeRefine ?
    senCrop.w2_tg_size : apEisConfig->recWarpInCrop.s.w;
  mGyroSetProcData.rrz_crop_Height = sizeRefine ?
    senCrop.h2_tg_size : apEisConfig->recWarpInCrop.s.h;

  mGyroSetProcData.rrz_scale_Width = sizeRefine ?
    senCrop.w2_tg_size : apEisConfig->recWarpInSize.w;
  mGyroSetProcData.rrz_scale_Height = sizeRefine ?
    senCrop.h2_tg_size : apEisConfig->recWarpInSize.h;

  mGyroSetProcData.crz_crop_X = 0;
  mGyroSetProcData.crz_crop_Y = 0;

  mGyroSetProcData.crz_crop_Width = apEisConfig->imgiW;
  mGyroSetProcData.crz_crop_Height = apEisConfig->imgiH;

  mGyroSetProcData.fov_align_Width = apEisConfig->fov_align_Width;
  mGyroSetProcData.fov_align_Height = apEisConfig->fov_align_Height;
  mGyroSetProcData.warp_grid[0].x = mWarpGrid[0].x;
  mGyroSetProcData.warp_grid[1].x = mWarpGrid[1].x;
  mGyroSetProcData.warp_grid[2].x = mWarpGrid[2].x;
  mGyroSetProcData.warp_grid[3].x = mWarpGrid[3].x;
  mGyroSetProcData.warp_grid[0].y = mWarpGrid[0].y;
  mGyroSetProcData.warp_grid[1].y = mWarpGrid[1].y;
  mGyroSetProcData.warp_grid[2].y = mWarpGrid[2].y;
  mGyroSetProcData.warp_grid[3].y = mWarpGrid[3].y;
  mGyroSetProcData.NDD_num.ukey = apEisConfig->mwUKey;
  mGyroSetProcData.NDD_num.mwReqNo = apEisConfig->mwRequestNo;
  mGyroSetProcData.NDD_num.mwFrameNo = apEisConfig->mwFrameNo;

  setGyroImgSize(mGyroSetProcData.sensorSizeInfo,
                 apEisConfig->recWarpInCrop,
                 apEisConfig->recWarpInSize,
                 mSensorInfo[mSensorIdx].mSensorCropInfo,
                 sizeRefine);

  if (mFSCInfo.isEnabled && imgBaseData != NULL &&
      imgBaseData->fscData != NULL) {
    mGyroSetProcData.FSCScalingFactor = imgBaseData->fscData->scalingFactor;
  }

  if (mOisEnable) {
    size_t oisNum = mOisTimestamp.size();
    mGyroSetProcData.ois_t_frame = &mOisTimestamp[0];
    if (mOisHallValid) {
      mGyroSetProcData.ois_x_frame = &mOisHallX[0];
      mGyroSetProcData.ois_y_frame = &mOisHallY[0];
    } else {
      mGyroSetProcData.ois_x_frame = &mOisX[0];
      mGyroSetProcData.ois_y_frame = &mOisY[0];
    }
    mGyroSetProcData.ois_num = oisNum;
    if (mDebugDump > 0) {
      MY_S_LOGD("Got %zu OIS data", oisNum);
      for (MINT32 i = 0; i < oisNum; i++) {
          MY_S_LOGD("OIS data: [%d] TS(%" PRId64 ") "
            "gyro(x,y)=(%f,%f) (hall_x,hall_y)=(%f,%f) target(x,y)=(%f,%f)",
            i, mOisTimestamp[i], mOisGyroX[i], mOisGyroY[i],
            mOisHallX[i], mOisHallY[i], mOisX[i], mOisY[i]);
      }
    }
  } else {
    /*
    OISInfo_T rOISInfo;
    MINT32 oisDataNum = 0;
    m_p3aHal->send3ACtrl(E3ACtrl_GetOISPos, (MINTPTR)&rOISInfo, 0);

    for (int i = 0; i < OIS_DATA_NUM; i++)
    {
        if (rOISInfo.TimeStamp[i] == 0) {
            break;
        }
        oisDataNum++;
    }

    mGyroSetProcData.ois_t_frame = (MUINT64*)rOISInfo.TimeStamp;
    mGyroSetProcData.ois_x_frame = rOISInfo.i4OISHallPosX;
    mGyroSetProcData.ois_y_frame = rOISInfo.i4OISHallPosY;
    mGyroSetProcData.ois_num = oisDataNum;

    if (mDebugDump > 0)
    {
        for (MINT32 i = 0; i < oisDataNum; i++)
        {
            MY_LOGD("OIS data: [%d] TS(%" PRId64 ") (%d, %d)", i,
    rOISInfo.TimeStamp[i], rOISInfo.i4OISHallPosX[i],
                rOISInfo.i4OISHallPosY[i]);
        }
    }

    if ((mSourceDump || mQuickDump) && mpOISFp != NULL) {
        fwrite(&rOISInfo, sizeof(rOISInfo), 1, mpOISFp);
    }
    */
  }

  if (UNLIKELY(mDebugDump >= 1)) {
    MY_S_LOGD("crz offset x(%d),y(%d)", mGyroSetProcData.crz_crop_X,
            mGyroSetProcData.crz_crop_Y);
    MY_S_LOGD("crzOut w(%d),h(%d)", mGyroSetProcData.crz_crop_Width,
            mGyroSetProcData.crz_crop_Height);
    MY_S_LOGD(
        "cam_idx(%d), sensor_Width(%d), sensor_Height(%d), vHDR_idx(%d), "
        "SE(%d), LE(%d)",
        mGyroSetProcData.cam_idx, mGyroSetProcData.sensor_Width,
        mGyroSetProcData.sensor_Height, mGyroSetProcData.vHDR_idx,
        mGyroSetProcData.frame_SE, mGyroSetProcData.frame_LE);
    MY_S_LOGD("fov_align_Width(%d), fov_align_Height(%d)",
            mGyroSetProcData.fov_align_Width,
            mGyroSetProcData.fov_align_Height);
    MY_S_LOGD(
        "warp_gridX[0]=%f, warp_gridX[1]=%f, warp_gridX[2]=%f, "
        "warp_gridX[3]=%f",
        mGyroSetProcData.warp_grid[0].x, mGyroSetProcData.warp_grid[1].x,
        mGyroSetProcData.warp_grid[2].x, mGyroSetProcData.warp_grid[3].x);
    MY_S_LOGD(
        "warp_gridY[0]=%f, warp_gridY[1]=%f, warp_gridY[2]=%f, "
        "warp_gridY[3]=%f",
        mGyroSetProcData.warp_grid[0].y, mGyroSetProcData.warp_grid[1].y,
        mGyroSetProcData.warp_grid[2].y, mGyroSetProcData.warp_grid[3].y);
    MY_S_LOGD("MVWidth=%d, MVHeight=%d", mGyroSetProcData.MVWidth,
            mGyroSetProcData.MVHeight);
  }
  if (UNLIKELY(mDebugDump >= 2)) {
    MY_S_LOGD(
        "gyroSetProcData.param[0]=%f, gyroSetProcData.param[1]=%f, "
        "gyroSetProcData.param[2]=%f",
        mSensorInfo[mCurSensorIdx].mRecordParameter[0],
        mSensorInfo[mCurSensorIdx].mRecordParameter[1],
        mSensorInfo[mCurSensorIdx].mRecordParameter[2]);
    MY_S_LOGD(
        "gyroSetProcData.param[3]=%f, gyroSetProcData.param[4]=%f, "
        "gyroSetProcData.param[5]=%f",
        mSensorInfo[mCurSensorIdx].mRecordParameter[3],
        mSensorInfo[mCurSensorIdx].mRecordParameter[4],
        mSensorInfo[mCurSensorIdx].mRecordParameter[5]);
    if (mFSCInfo.isEnabled) {
      MUINT32* ptr =
          reinterpret_cast<MUINT32*>(mGyroSetProcData.FSCScalingFactor);
      MY_S_LOGD("FSCFactor(%p)", mGyroSetProcData.FSCScalingFactor);
      for (MINT32 i = 0; i < mFSCInfo.numSlices; ++i) {
        MY_S_LOGD("FSC[%d]=%d", i, ptr[i]);
      }
    }
  }
  if (mDisableGyroData) {
    memset(mGyroSetProcData.gyro_xyz_frame, 0,
           sizeof(MDOUBLE) * mGyroData.size());
  }
  //====== GIS Algorithm ======

  err = m_pGisAlg->GyroFeatureCtrl(GYRO_FEATURE_SET_PROC_INFO,
                                   &mGyroSetProcData, NULL);
  if (err != S_GYRO_OK) {
    MY_S_LOGE("GIS:GYRO_FEATURE_SET_PROC_INFO fail(0x%x)", err);
    err = EIS_RETURN_API_FAIL;
    return err;
  }

  err = m_pGisAlg->GyroMain();
  if (err != S_GYRO_OK) {
    MY_S_LOGE("GIS:GyroMain fail(0x%x)", err);
    err = EIS_RETURN_API_FAIL;
    return err;
  }

  err = m_pGisAlg->GyroFeatureCtrl(GYRO_FEATURE_GET_MV_RESULT_INFO, NULL,
                                   &gyroMVresult);
  if (err != S_GYRO_OK) {
    MY_S_LOGE("GIS:GYRO_FEATURE_SET_PROC_INFO fail(0x%x)", err);
    err = EIS_RETURN_API_FAIL;
    return err;
  }

  if (mSourceDump || mQuickDump) {
    BitTrueData data;
    data.gyroProcData = &mGyroSetProcData;
    data.gyroResult = &gyroMVresult;
    data.isOIS = mOisEnable;
    dumpBitTrue(data);
  }

  return EIS_RETURN_NO_ERROR;
}

MINT32 EisHalImp::DoRSCMEEis(EIS_HAL_CONFIG_DATA* apEisConfig,
                             IMAGE_BASED_DATA* imgBaseData) {
  MY_TRACE_API_LIFE();

  MINT32 err = EIS_RETURN_NO_ERROR;
  MUINT32 i;

  //====== Check Config Data ======
  if (apEisConfig == NULL) {
    MY_S_LOGE("apEisConfig is NULL");
    err = EIS_RETURN_NULL_OBJ;
    return err;
  }
  mStaggerNum = apEisConfig->staggerNum;
  if (apEisConfig->sensorMode != mSensorMode) {
    MY_S_LOGD("sensor mode changed from %d -> %d, reconfig sensor info",
      mSensorMode, apEisConfig->sensorMode);
    mSensorMode = apEisConfig->sensorMode;
    GetSensorInfo(apEisConfig->sensorIdx);
  }

  //====== Setting EIS Plus Algo Process Data ======

  EIS_PLUS_SET_PROC_INFO_STRUCT eisPlusProcData;
  memset(&eisPlusProcData, 0, sizeof(eisPlusProcData));

  //> Set EisPlusProcData

  eisPlusProcData.imgiWidth = apEisConfig->imgiW;
  eisPlusProcData.imgiHeight = apEisConfig->imgiH;
  eisPlusProcData.CRZoWidth = apEisConfig->imgiW;
  eisPlusProcData.CRZoHeight = apEisConfig->imgiH;
  eisPlusProcData.SRZoWidth = apEisConfig->imgiW;
  eisPlusProcData.SRZoHeight = apEisConfig->imgiH;
  eisPlusProcData.oWidth = apEisConfig->imgiW;
  eisPlusProcData.oHeight = apEisConfig->imgiH;
  eisPlusProcData.TargetWidth = apEisConfig->recWarpOutSize.w;
  eisPlusProcData.TargetHeight = apEisConfig->recWarpOutSize.h;
  eisPlusProcData.cropX = 0;
  eisPlusProcData.cropY = 0;
  eisPlusProcData.MVWidth = mMVWidth;
  eisPlusProcData.MVHeight = mMVHeight;
  eisPlusProcData.InterFrameAngleWidth = 3;
  eisPlusProcData.InterFrameAngleHeight = 1;
  eisPlusProcData.IntraFrameAngleWidth = 3;
  eisPlusProcData.IntraFrameAngleHeight = RowSliceNum;

  // New for EIS 3.0
  eisPlusProcData.RSSoWidth = apEisConfig->rssoWidth;
  eisPlusProcData.RSSoHeight = apEisConfig->rssoHeight - 1;
  eisPlusProcData.RSCLevel = 6;
  eisPlusProcData.mv_idx = mCurSensorIdx;
  eisPlusProcData.Trs = mSensorInfo[mCurSensorIdx].mRecordParameter[0];
  eisPlusProcData.FovAlignWidth = apEisConfig->fov_align_Width;
  eisPlusProcData.FovAlignHeight = apEisConfig->fov_align_Height;
  eisPlusProcData.WarpGrid[0].x = mWarpGrid[0].x;
  eisPlusProcData.WarpGrid[1].x = mWarpGrid[1].x;
  eisPlusProcData.WarpGrid[2].x = mWarpGrid[2].x;
  eisPlusProcData.WarpGrid[3].x = mWarpGrid[3].x;
  eisPlusProcData.WarpGrid[0].y = mWarpGrid[0].y;
  eisPlusProcData.WarpGrid[1].y = mWarpGrid[1].y;
  eisPlusProcData.WarpGrid[2].y = mWarpGrid[2].y;
  eisPlusProcData.WarpGrid[3].y = mWarpGrid[3].y;

  if (mFSCInfo.isEnabled && imgBaseData != NULL &&
      imgBaseData->fscData != NULL) {
    eisPlusProcData.FSCProcWidth = imgBaseData->fscData->procWidth;
    eisPlusProcData.FSCProcHeight = imgBaseData->fscData->procHeight;
    eisPlusProcData.FSCScalingFactor = imgBaseData->fscData->scalingFactor;
    eisPlusProcData.fromFsc_NormalizedAfDacList
                              = imgBaseData->fscData->normalizedAfDacList;
    eisPlusProcData.fromFsc_normalizedAfDac_inf
                              = imgBaseData->fscData->normalizedAfDacInf;
    eisPlusProcData.fromFsc_normalizedAfDac_macro
                              = imgBaseData->fscData->normalizedAfDacMacro;
    eisPlusProcData.fromFsc_maxScale
                              = imgBaseData->fscData->maxScale;
    eisPlusProcData.fromFsc_maxScale_Limited
                              = imgBaseData->fscData->maxScaleLimited;
  }

  //> config EIS Plus data
  eisPlusProcData.frame_t = (MUINT64)apEisConfig->timestamp;
  eisPlusProcData.ShutterTime = apEisConfig->expTime;
  eisPlusProcData.process_idx = apEisConfig->process_idx;
  eisPlusProcData.process_mode = apEisConfig->process_mode;
  eisPlusProcData.AE_data.ISO = apEisConfig->iso;
  eisPlusProcData.AE_data.exposure_time = apEisConfig->expTime;
  eisPlusProcData.frame_rate = apEisConfig->fps;
  vector<MFLOAT> afPos;
  for (int i = 0; i < mEisPlusAlgoInitData.EIS50_CalibrationData.mesh_height;
      i++) {
    afPos.push_back(apEisConfig->afData.afPos);
  }
  eisPlusProcData.normalized_AfLensPositions_ThisFrame = &afPos[0];
  eisPlusProcData.normalized_OpticalZoomPosition_ThisFrame =
    apEisConfig->afData.ozPos;
  eisPlusProcData.frame_ndd_prefix.UniqueKey = apEisConfig->mwUKey;
  eisPlusProcData.frame_ndd_prefix.RequestNo = apEisConfig->mwRequestNo;
  eisPlusProcData.frame_ndd_prefix.FrameNo = apEisConfig->mwFrameNo;

  if (UNLIKELY(mDebugDump >= 1)) {
    MY_S_LOGD("eisPlusProcData");
    MY_S_LOGD("algMode(%d), algCounter(%d)", eisPlusProcData.process_mode,
            eisPlusProcData.process_idx);
    MY_S_LOGD("eis_gmv_conf[0](%d)", eisPlusProcData.eis_info.eis_gmv_conf[0]);
    MY_S_LOGD("eis_gmv_conf[1](%d)", eisPlusProcData.eis_info.eis_gmv_conf[1]);
    MY_S_LOGD("eis_gmv[0](%f)", eisPlusProcData.eis_info.eis_gmv[0]);
    MY_S_LOGD("eis_gmv[1](%f)", eisPlusProcData.eis_info.eis_gmv[1]);
    MY_S_LOGD("block_size(%u)", (MUINT32)eisPlusProcData.block_size);
    MY_S_LOGD("imgi(%d,%d)", eisPlusProcData.imgiWidth,
            eisPlusProcData.imgiHeight);
    MY_S_LOGD("CRZ(%d,%d)", eisPlusProcData.CRZoWidth,
            eisPlusProcData.CRZoHeight);
    MY_S_LOGD("SRZ(%d,%d)", eisPlusProcData.SRZoWidth,
            eisPlusProcData.SRZoHeight);
    MY_S_LOGD("FeTarget(%u,%u)",
        eisPlusProcData.oWidth, eisPlusProcData.oHeight);
    MY_S_LOGD("target(%d,%d)", eisPlusProcData.TargetWidth,
            eisPlusProcData.TargetHeight);
    MY_S_LOGD("RSSoWidth(%d), RSSoHeight(%d), mv_idx(%d), Trs(%f)",
            eisPlusProcData.RSSoWidth, eisPlusProcData.RSSoHeight,
            eisPlusProcData.mv_idx, eisPlusProcData.Trs);
    MY_S_LOGD("FovAlignWidth(%d), FovAlignHeight(%d)",
            eisPlusProcData.FovAlignWidth, eisPlusProcData.FovAlignHeight);
    MY_S_LOGD(
        "WarpGridX[0]=%f, WarpGridX[1]=%f, WarpGridX[2]=%f, WarpGridX[3]=%f",
        eisPlusProcData.WarpGrid[0].x, eisPlusProcData.WarpGrid[1].x,
        eisPlusProcData.WarpGrid[2].x, eisPlusProcData.WarpGrid[3].x);
    MY_S_LOGD(
        "WarpGridY[0]=%f, WarpGridY[1]=%f, WarpGridY[2]=%f, WarpGridY[3]=%f",
        eisPlusProcData.WarpGrid[0].y, eisPlusProcData.WarpGrid[1].y,
        eisPlusProcData.WarpGrid[2].y, eisPlusProcData.WarpGrid[3].y);
    MY_S_LOGD("FSCProc(%dx%d)Factor@(%p)", eisPlusProcData.FSCProcWidth,
            eisPlusProcData.FSCProcHeight, eisPlusProcData.FSCScalingFactor);
    MY_S_LOGD("IntraFrameAngleHeight(%d)",
        eisPlusProcData.IntraFrameAngleHeight);
    MY_S_LOGD("afPos(%f) ozPos(%f)",
        apEisConfig->afData.afPos, apEisConfig->afData.ozPos);
    MY_S_LOGD("UKey(%d) mwReqNo(%d) mwFrmNo(%d)", apEisConfig->mwUKey,
        apEisConfig->mwRequestNo, apEisConfig->mwFrameNo);
    MY_S_LOGD("Received RST(%f) expTime(%" PRId64 ") frameTs(%" PRId64 ")",
      apEisConfig->rst, apEisConfig->expTime, apEisConfig->timestamp);
  }

  GYRO_MV_RESULT_INFO_STRUCT gyroMVresult;
  ExecuteGyroAlgo(apEisConfig, apEisConfig->timestamp, apEisConfig->expTime,
                  apEisConfig->longExpTime, gyroMVresult, imgBaseData);

  SensorData sensorData;
  if (mpSensorProvider->getLatestSensorData(SENSOR_TYPE_GYRO, sensorData)) {
    for (i = 0; i < 3; i++) {
      // eisPlusProcData.sensor_info.AcceInfo[i] = sensorData.acceleration[i];
      eisPlusProcData.sensor_info.GyroInfo[i] = sensorData.gyro[i];
    }
  }

  eisPlusProcData.sensor_info.gyro_in_mv = gyroMVresult.mv;
  eisPlusProcData.sensor_info.valid_gyro_num = gyroMVresult.valid_gyro_num;
  eisPlusProcData.InterAngle = gyroMVresult.inter_frame_angle;
  eisPlusProcData.IntraAngle = gyroMVresult.intra_frame_angle;
  eisPlusProcData.frame_AE = mGyroSetProcData.frame_AE;
  eisPlusProcData.OIS_positionX = gyroMVresult.OIS_positionX;
  eisPlusProcData.OIS_positionY = gyroMVresult.OIS_positionY;
  eisPlusProcData.Gyro_Enabled = !mGyroTimestamp.empty();
  eisPlusProcData.OIS_Enabled = !mOisTimestamp.empty();
  eisPlusProcData.OIS_position_num_columns =
    gyroMVresult.OIS_position_num_columns;
  eisPlusProcData.OIS_position_num_rows =
    gyroMVresult.OIS_position_num_rows;

  setEisImgSize(eisPlusProcData.sizeSetting_Preview,
                apEisConfig->prvWarpInCrop,
                apEisConfig->prvWarpInSize,
                mSensorInfo[mSensorIdx].mSensorCropInfo,
                apEisConfig->prvWarpOutSizeF,
                apEisConfig->prvZoomROI,
                false);
  setEisImgSize(eisPlusProcData.sizeSetting_Record,
                apEisConfig->recWarpInCrop,
                apEisConfig->recWarpInSize,
                mSensorInfo[mSensorIdx].mSensorCropInfo,
                apEisConfig->recWarpOutSizeF,
                apEisConfig->recZoomROI,
                true);

  //====== EIS Plus Algorithm ======
  bool satValid = mEisPlusAlgoInitData.SAT_Enabled && imgBaseData &&
                  (imgBaseData->satRealtimeData != NULL);
  if (satValid) {
    handleSatData(false, imgBaseData, apEisConfig);
    err = m_pEisPlusAlg->EisPlusFeatureCtrl(
            EIS_PLUS_FEATURE_SET_PARAMS_FROM_SAT, &mSatRTParam, NULL);
    if (err != S_EIS_PLUS_OK) {
      MY_S_LOGE("SET_PARAMS_FROM_SAT fail(0x%x)", err);
      err = EIS_RETURN_API_FAIL;
      return err;
    }
  }

  err = m_pEisPlusAlg->EisPlusFeatureCtrl(EIS_PLUS_FEATURE_SET_PROC_INFO,
                                          &eisPlusProcData, NULL);
  if (err != S_EIS_PLUS_OK) {
    MY_S_LOGE("EisPlus:EIS_PLUS_FEATURE_SET_PROC_INFO fail(0x%x)", err);
    err = EIS_RETURN_API_FAIL;
    return err;
  }

  err = m_pEisPlusAlg->EisPlusMain(&mEisPlusResult);
  if (err != S_EIS_PLUS_OK) {
    MY_S_LOGE("EisPlus:EisMain fail(0x%x)", err);
    err = EIS_RETURN_API_FAIL;
    return err;
  }

  apEisConfig->previewSourceSize_ForWMR.w =
    mEisPlusResult.previewSourceSize_ForWMR_WH[0];
  apEisConfig->previewSourceSize_ForWMR.h =
    mEisPlusResult.previewSourceSize_ForWMR_WH[1];
  apEisConfig->previewTargetSize_ForWMR.w =
    mEisPlusResult.previewTargetSize_ForWMR_WH[0];
  apEisConfig->previewTargetSize_ForWMR.h =
    mEisPlusResult.previewTargetSize_ForWMR_WH[1];

  MY_LOGD_IF(mDebugDump, "PrvS_ForWMR(%dx%d) PrvT_ForWMR(%dx%d)",
    apEisConfig->previewSourceSize_ForWMR.w,
    apEisConfig->previewSourceSize_ForWMR.h,
    apEisConfig->previewTargetSize_ForWMR.w,
    apEisConfig->previewTargetSize_ForWMR.h);

  MUINT32 wmapStrideW = mEisPlusAlgoInitData.WarpGrid_StrideWidth;
  apEisConfig->gyroNum = mGyroTimestamp.size();
  if (mCentralCrop || mGyroTimestamp.empty()) {
    centralCrop(
      MSizeF(apEisConfig->recWarpInSize.w, apEisConfig->recWarpInSize.h),
      MSizeF(apEisConfig->recWarpOutSize.w, apEisConfig->recWarpOutSize.h),
      MSizeF(mWarpmapW, mWarpmapH), wmapStrideW,
      mEisPlusResult.GridX, mEisPlusResult.GridY);
    if ((mEisPlusResult.GridX_standard != NULL) &&
        (mEisPlusResult.GridY_standard != NULL)) {
      MSize prvInSize = (apEisConfig->previewSourceSize_ForWMR.w !=
                        apEisConfig->previewTargetSize_ForWMR.w) ?
        MSize(apEisConfig->recWarpInSize.w, apEisConfig->recWarpInSize.h) :
        MSize(apEisConfig->prvWarpInSize.w, apEisConfig->prvWarpInSize.h);
      MSize prvOutSize = (apEisConfig->previewSourceSize_ForWMR.w !=
                        apEisConfig->previewTargetSize_ForWMR.w) ?
        MSize(apEisConfig->recWarpOutSize.w, apEisConfig->recWarpOutSize.h) :
        MSize(apEisConfig->prvWarpOutSize.w, apEisConfig->prvWarpOutSize.h);
      centralCrop(
        MSizeF(prvInSize.w, prvInSize.h),
        MSizeF(prvOutSize.w, prvOutSize.h),
        MSizeF(mWarpmapW, mWarpmapH), wmapStrideW,
        mEisPlusResult.GridX_standard, mEisPlusResult.GridY_standard);
    }
    MY_S_LOGI("Force central crop warpmap [%d,%d]",
      mCentralCrop, mGyroTimestamp.empty());
  }

  MY_S_LOGD(
    "mwReq(%d) EisPlusMain- [Rec]X:%d Y:%d, [Prev]X:%d Y:%d "
    "Gyro num:%d streamOrder:%d",
    apEisConfig->mwRequestNo,
    mEisPlusResult.GridX ? mEisPlusResult.GridX[0] / 32 : 0,
    mEisPlusResult.GridY ? mEisPlusResult.GridY[0] / 32 : 0,
    mEisPlusResult.GridX_standard ? mEisPlusResult.GridX_standard[0] / 32 : 0,
    mEisPlusResult.GridY_standard ? mEisPlusResult.GridY_standard[0] / 32 : 0,
    mGyroSetProcData.gyro_num, apEisConfig->streamOrder);

  if (mSourceDump || mQuickDump) {
    BitTrueData data;
    data.eisResult = &mEisPlusResult;
    data.eisProcInfo = &eisPlusProcData;
    if (imgBaseData != NULL) {
      data.fscData = imgBaseData->fscData;
    }
    data.satRTData = satValid ? &mSatRTParam : NULL;
    data.mwRequestNo = apEisConfig->mwRequestNo;
    data.inFlush = apEisConfig->inFlush;
    dumpBitTrue(data);

    if (apEisConfig->isInline && (mSourceDumpIdx == 0) &&
        (mPrevSrcDumpIdx != 0)) {
        // NSCam::Utils::Properties::property_set(START_NDD_CMD, "0");
        // MY_LOGD("[EIS srcDump] last mwRequestNo=%d", data.mwRequestNo - 1);
    }
    mPrevSrcDumpIdx = mSourceDumpIdx;
  }

  if (UNLIKELY(mDebugDump >= 3) && (mEisPlusResult.GridX != NULL) &&
      (mEisPlusResult.GridY != NULL)) {
    MY_S_LOGD("EIS WARP MAP");
    for (MUINT32 i = 0; i < mWarpmapW * mWarpmapH; ++i) {
      MY_LOGD("X[%u]=%d", i, mEisPlusResult.GridX[i]);
      MY_LOGD("Y[%u]=%d", i, mEisPlusResult.GridY[i]);
    }
    if (mFSCInfo.isEnabled) {
      MUINT32* ptr =
          reinterpret_cast<MUINT32*>(eisPlusProcData.FSCScalingFactor);
      for (MINT32 i = 0; i < mFSCInfo.numSlices; ++i) {
        MY_LOGD("FSC[%d]=%d", i, ptr[i]);
      }
    }
  }
  EIS_CROPPING_RECT_FLOAT& cropRect =
    mEisPlusResult.approx_CropRect_of_grid_standard;
  if (cropRect.w != 0 && cropRect.h != 0) {
    EISCache::TGCropInfo tgCropInfo;
    tgCropInfo.camId = mSensorIdx;
    tgCropInfo.tgCrop = MRectF(MPointF(cropRect.x, cropRect.y),
                               MSizeF(cropRect.w, cropRect.h));
    EISCache::getInstance()->setTGCrop(apEisConfig->mwFrameNo, tgCropInfo);
    MY_LOGD_IF(mDebugDump >= 2, "[EIS TGCrop] FrameNo(%d) crop(%f,%f,%fx%f)",
      apEisConfig->mwFrameNo, cropRect.x, cropRect.y, cropRect.w, cropRect.h);
  } else {
    MY_S_LOGE("Invalid TGCrop(%f,%f,%fx%f)",
      cropRect.x, cropRect.y, cropRect.w, cropRect.h);
  }

  mGyroTimestamp.clear();
  mGyroData.clear();
  mAccTimestamp.clear();
  mAccData.clear();
  mMagTimestamp.clear();
  mMagData.clear();
  mRotVecTimestamp.clear();
  mRotVecData.clear();
  mOisTimestamp.clear();
  mOisGyroX.clear();
  mOisGyroY.clear();
  mOisX.clear();
  mOisY.clear();
  mOisHallX.clear();
  mOisHallY.clear();

  if (UNLIKELY(mDebugDump >= 1)) {
    MY_S_LOGD("-");
  }

  return EIS_RETURN_NO_ERROR;
}

MVOID EisHalImp::SetEisPlusWarpInfo(MINT32* const aGridX,
                                    MINT32* const aGridY,
                                    MINT32* const aGridX_standard,
                                    MINT32* const aGridY_standard) {
  mEisPlusResult.GridX = aGridX;
  mEisPlusResult.GridY = aGridY;
  mEisPlusResult.GridX_standard = aGridX_standard;
  mEisPlusResult.GridY_standard = aGridY_standard;

  if (UNLIKELY(mDebugDump >= 1)) {
    MY_S_LOGD("[IN]grid VA(0x%p,0x%p), grid_standard VA(0x%p,0x%p)",
            (MVOID*)aGridX, (MVOID*)aGridY, (MVOID*)aGridX_standard,
            (MVOID*)aGridY_standard);
    MY_S_LOGD("[MEMBER]grid VA(0x%p,0x%p), , grid_standard VA(0x%p,0x%p)",
            (MVOID*)mEisPlusResult.GridX, (MVOID*)mEisPlusResult.GridY,
            (MVOID*)mEisPlusResult.GridX_standard,
            (MVOID*)mEisPlusResult.GridY_standard);
  }
}

MVOID EisHalImp::setCameraMVInfo(double* const prvMVBuf,
    double* const recMVBuf) {
  mEisPlusResult.cameraMV_grid_forPreview = prvMVBuf;
  mEisPlusResult.cameraMV_grid_forRecording = recMVBuf;
  MY_LOGD_IF(mDebugDump > 0, "prvMVBuf(%p) recMVBuf(%p)", prvMVBuf, recMVBuf);
}

MVOID EisHalImp::setEisImgSize(SIZE_SETTING_FROM_SENSOR_TO_EIS& info,
                                      const NSCam::MRect& warpInCrop,
                                      const NSCam::MSize& warpInSize,
                                      const SensorCropWinInfo& cropInfo,
                                      const NSCam::MSizeF& warpOutSize,
                                      const NSCam::MRectF& zoomROI,
                                      const MBOOL& isRecord) {
  info.SensorSizeInfo.full_Width = cropInfo.full_w;
  info.SensorSizeInfo.full_Height = cropInfo.full_h;
  info.SensorSizeInfo.cropX1 = cropInfo.x0_offset;
  info.SensorSizeInfo.cropY1 = cropInfo.y0_offset;
  info.SensorSizeInfo.cropped_Width1 = cropInfo.w0_size;
  info.SensorSizeInfo.cropped_Height1 = cropInfo.h0_size;
  info.SensorSizeInfo.resized_Width = cropInfo.scale_w;
  info.SensorSizeInfo.resized_Height = cropInfo.scale_h;
  info.SensorSizeInfo.cropX2 = cropInfo.x1_offset;
  info.SensorSizeInfo.cropY2 = cropInfo.y1_offset;
  info.SensorSizeInfo.cropped_Width2 = cropInfo.w1_size;
  info.SensorSizeInfo.cropped_Height2 = cropInfo.h1_size;
  info.SensorSizeInfo.cropX3 = cropInfo.x2_tg_offset;
  info.SensorSizeInfo.cropY3 = cropInfo.y2_tg_offset;
  info.SensorSizeInfo.cropped_Width3 = cropInfo.w2_tg_size;
  info.SensorSizeInfo.cropped_Height3 = cropInfo.h2_tg_size;

  info.SensorSizeInfo.P1_CropX = warpInCrop.p.x;
  info.SensorSizeInfo.P1_CropY = warpInCrop.p.y;
  info.SensorSizeInfo.P1_CropWidth = warpInCrop.s.w;
  info.SensorSizeInfo.P1_CropHeight = warpInCrop.s.h;
  info.SensorSizeInfo.P1_ResizedWidth = warpInSize.w;
  info.SensorSizeInfo.P1_ResizedHeight = warpInSize.h;
  info.EisOutputWidth = warpOutSize.w;
  info.EisOutputHeight = warpOutSize.h;
  info.pqdip_Cropping.x = zoomROI.p.x;
  info.pqdip_Cropping.y = zoomROI.p.y;
  info.pqdip_Cropping.w = zoomROI.s.w;
  info.pqdip_Cropping.h = zoomROI.s.h;

  if (mDebugDump >= 1) {
    MY_S_LOGD("%s info: full(%dx%d) crop1(%d,%d,%dx%d) resize(%dx%d)"
            " crop2(%d,%d,%dx%d) crop3(%d,%d,%dx%d)"
            " WarpInCrop(%d,%d,%dx%d) WarpInResize(%dx%d) WarpOutSize(%fx%f)"
            " zoomROI(%f,%f,%fx%f)",
            isRecord ? "Record" : "Preview",
            cropInfo.full_w, cropInfo.full_h,
            cropInfo.x0_offset, cropInfo.y0_offset,
            cropInfo.w0_size, cropInfo.h0_size,
            cropInfo.scale_w, cropInfo.scale_h,
            cropInfo.x1_offset, cropInfo.y1_offset,
            cropInfo.w1_size, cropInfo.h1_size,
            cropInfo.x2_tg_offset, cropInfo.y2_tg_offset,
            cropInfo.w2_tg_size, cropInfo.h2_tg_size,
            warpInCrop.p.x, warpInCrop.p.y, warpInCrop.s.w, warpInCrop.s.h,
            warpInSize.w, warpInSize.h,
            warpOutSize.w, warpOutSize.h,
            zoomROI.p.x, zoomROI.p.y, zoomROI.s.w, zoomROI.s.h);
  }
}

MVOID EisHalImp::setGyroImgSize(SENSOR_SIZE_INFO_GYROLIB& info,
                                       const NSCam::MRect& warpInCrop,
                                       const NSCam::MSize& warpInSize,
                                       const SensorCropWinInfo& cropInfo,
                                       const bool& sizeRefine) {
  info.full_Width = cropInfo.full_w;
  info.full_Height = cropInfo.full_h;
  info.cropX1 = cropInfo.x0_offset;
  info.cropY1 = cropInfo.y0_offset;
  info.cropped_Width1 = cropInfo.w0_size;
  info.cropped_Height1 = cropInfo.h0_size;
  info.resized_Width = cropInfo.scale_w;
  info.resized_Height = cropInfo.scale_h;
  info.cropX2 = cropInfo.x1_offset;
  info.cropY2 = cropInfo.y1_offset;
  info.cropped_Width2 = cropInfo.w1_size;
  info.cropped_Height2 = cropInfo.h1_size;
  info.cropX3 = cropInfo.x2_tg_offset;
  info.cropY3 = cropInfo.y2_tg_offset;
  info.cropped_Width3 = cropInfo.w2_tg_size;
  info.cropped_Height3 = cropInfo.h2_tg_size;

  info.P1_CropX = warpInCrop.p.x;
  info.P1_CropY = warpInCrop.p.y;
  info.P1_CropWidth = sizeRefine ? cropInfo.w2_tg_size :
                                   warpInCrop.s.w;
  info.P1_CropHeight = sizeRefine ? cropInfo.h2_tg_size :
                                    warpInCrop.s.h;
  info.P1_ResizedWidth = sizeRefine ? cropInfo.w2_tg_size :
                                      warpInSize.w;
  info.P1_ResizedHeight = sizeRefine ? cropInfo.h2_tg_size :
                                       warpInSize.h;
  if (sizeRefine) {
    MY_S_LOGW("Refine (%dx%d) to (%dx%d)", warpInCrop.s.w, warpInCrop.s.h,
      cropInfo.w2_tg_size, cropInfo.h2_tg_size);
  }
  if (mDebugDump >= 1) {
    MY_S_LOGD("size info: full(%dx%d) crop1(%d,%d,%dx%d) resize(%dx%d)"
            " crop2(%d,%d,%dx%d) crop3(%d,%d,%dx%d)"
            " WarpInCrop(%d,%d,%dx%d) WarpInResize(%dx%d)",
            cropInfo.full_w, cropInfo.full_h,
            cropInfo.x0_offset, cropInfo.y0_offset,
            cropInfo.w0_size, cropInfo.h0_size,
            cropInfo.scale_w, cropInfo.scale_h,
            cropInfo.x1_offset, cropInfo.y1_offset,
            cropInfo.w1_size, cropInfo.h1_size,
            cropInfo.x2_tg_offset, cropInfo.y2_tg_offset,
            cropInfo.w2_tg_size, cropInfo.h2_tg_size,
            warpInCrop.p.x, warpInCrop.p.y, warpInCrop.s.w, warpInCrop.s.h,
            warpInSize.w, warpInSize.h);
  }
}

MVOID EisHalImp::GetEisPlusCustomize(
    EIS_PLUS_TUNING_PARA_STRUCT* a_pTuningData,
    const EIS_HAL_CONFIG_DATA* apEisConfig) {
  MY_TRACE_FUNC_LIFE();

  configMVNumber(*apEisConfig, &mMVWidth, &mMVHeight);

  EIS_PLUS_Customize_Para_t customSetting;
  EISCustom::getEISPlusData(&customSetting, mEisInfo.videoConfig);

  a_pTuningData->warping_mode =
    static_cast<MINT32>(customSetting.warping_mode);
  a_pTuningData->effort = 2;  // limit to 400 points
  a_pTuningData->search_range_x = customSetting.search_range_x;
  a_pTuningData->search_range_y = customSetting.search_range_y;
  a_pTuningData->crop_ratio = customSetting.crop_ratio;
  a_pTuningData->gyro_still_time_th = customSetting.gyro_still_time_th;
  a_pTuningData->gyro_max_time_th = customSetting.gyro_max_time_th;
  a_pTuningData->gyro_similar_th = customSetting.gyro_similar_th;
  a_pTuningData->stabilization_strength = customSetting.stabilization_strength;
}

MVOID EisHalImp::GetEis30Customize(
    EIS30_TUNING_PARA_STRUCT* a_pTuningData,
    const EIS_HAL_CONFIG_DATA* apEisConfig) {
  MY_TRACE_FUNC_LIFE();

  (void)apEisConfig;

  EIS30_Customize_Tuning_Para_t customSetting;

  EISCustom::getEIS30Data(&customSetting);

  a_pTuningData->stabilization_strength = customSetting.stabilization_strength;
  a_pTuningData->stabilization_level = customSetting.stabilization_level;
  a_pTuningData->gyro_still_mv_th = customSetting.gyro_still_mv_th;
  a_pTuningData->gyro_still_mv_diff_th = customSetting.gyro_still_mv_diff_th;
}

MVOID EisHalImp::dumpBitTrue(const BitTrueData& data) {
  MUINT32 type = 0, writeSize = 0;
  if (mpSourceDumpFp == NULL || mSourceDumpIdx == 0) {
    MY_LOGD("Returned, mpSourceDumpFp = %p, SourceDumpIdx = %d", mpSourceDumpFp,
            mSourceDumpIdx);
    return;
  }

  // dump record warpmap
  bool dumpRecMap = ((data.eisResult != NULL) && !data.inFlush) ||
                    ((data.flushResult != NULL) && data.inFlush);
  if (dumpRecMap) {
    MUINT32 wmapStride = mEisPlusAlgoInitData.WarpGrid_StrideWidth;
    type = BitTrueData::TYPE_WARPMAP_R;
    writeSize = sizeof(MINT32) * mWarpmapH * wmapStride * 2;
    MINT32* gridX = data.inFlush ? data.flushResult->GridX_Flush :
                                   data.eisResult->GridX;
    MINT32* gridY = data.inFlush ? data.flushResult->GridY_Flush :
                                   data.eisResult->GridY;
    if (fwrite(&type, sizeof(type), 1, mpSourceDumpFp) == 0 ||
        fwrite(&writeSize, sizeof(writeSize), 1, mpSourceDumpFp) == 0 ||
        fwrite(gridX, sizeof(MINT32) * mWarpmapH * wmapStride,
          1, mpSourceDumpFp) == 0 ||
        fwrite(gridY, sizeof(MINT32) * mWarpmapH * wmapStride,
          1, mpSourceDumpFp) == 0) {
      MY_S_LOGW("IO failed. errno(%d) reason: %s", errno, strerror(errno));
    }

    if (!mSizeInfoLog[BitTrueData::TYPE_WARPMAP_R]) {
      MY_LOGD_IF(mDebugDump, "WARPMAP_R%zu",
              sizeof(MINT32) * mWarpmapH * wmapStride * 2);
      mSizeInfoLog[BitTrueData::TYPE_WARPMAP_R] = 1;
    }
    if (data.inFlush) {
      mFlushRMapCnt++;
    } else {
      mDumpRMapCnt++;
    }
  }

  // dump preview warpmap
  if (data.eisResult != NULL) {
    MUINT32 wmapStride = mEisPlusAlgoInitData.WarpGrid_StrideWidth;
    type = BitTrueData::TYPE_WARPMAP_P;
    writeSize = sizeof(MINT32) * mWarpmapH * wmapStride * 2;
    if (fwrite(&type, sizeof(type), 1, mpSourceDumpFp) == 0 ||
        fwrite(&writeSize, sizeof(writeSize), 1, mpSourceDumpFp) == 0 ||
        fwrite(data.eisResult->GridX_standard,
           sizeof(MINT32) * mWarpmapH * wmapStride, 1, mpSourceDumpFp) == 0 ||
        fwrite(data.eisResult->GridY_standard,
           sizeof(MINT32) * mWarpmapH * wmapStride, 1, mpSourceDumpFp) == 0) {
      MY_S_LOGW("IO failed. errno(%d) reason: %s", errno, strerror(errno));
    }

    if (!mSizeInfoLog[BitTrueData::TYPE_WARPMAP_P]) {
      MY_LOGD_IF(mDebugDump, "WARPMAP_P%zu",
              sizeof(MINT32) * mWarpmapH * wmapStride * 2);
      mSizeInfoLog[BitTrueData::TYPE_WARPMAP_P] = 1;
    }
  }

  // dump eisPlusProcInfo
  bool dumpEisProc = (data.eisProcInfo != NULL);
  if (dumpEisProc) {
    type = BitTrueData::TYPE_EISPROC;
    MINT32 afpSize =
        sizeof(float) * mEisPlusAlgoInitData.EIS50_CalibrationData.mesh_height;
    writeSize =
        sizeof(MUINT64) + sizeof(EIS_PLUS_SET_PROC_INFO_STRUCT) +
        afpSize;
    if (fwrite(&type, sizeof(type), 1, mpSourceDumpFp) == 0 ||
        fwrite(&writeSize, sizeof(writeSize), 1, mpSourceDumpFp) == 0 ||
        fwrite(&data.eisProcInfo->frame_t, sizeof(MUINT64), 1,
          mpSourceDumpFp) == 0 ||
        fwrite(data.eisProcInfo, sizeof(EIS_PLUS_SET_PROC_INFO_STRUCT), 1,
           mpSourceDumpFp) == 0 ||
        fwrite(data.eisProcInfo->normalized_AfLensPositions_ThisFrame,
           afpSize, 1, mpSourceDumpFp) == 0) {
      MY_S_LOGW("IO failed. errno(%d) reason: %s", errno, strerror(errno));
    } else {
      MY_S_LOGD("packing (%zu+%zu+%d)=%d", sizeof(MUINT64),
        sizeof(EIS_PLUS_SET_PROC_INFO_STRUCT), afpSize, writeSize);
    }

    if (!mSizeInfoLog[BitTrueData::TYPE_EISPROC]) {
      MY_LOGD_IF(mDebugDump, "EIS_PLUS_SET_PROC_INFO_STRUCT%zu",
              sizeof(EIS_PLUS_SET_PROC_INFO_STRUCT));
      mSizeInfoLog[BitTrueData::TYPE_EISPROC] = 1;
    }
    mDumpStatCnt++;
  }

  // dump gyroProcData
  if (data.gyroProcData != NULL) {
    type = BitTrueData::TYPE_GYROPROC;
    writeSize = sizeof(MUINT32) + sizeof(GYRO_SET_PROC_INFO_STRUCT) +
                sizeof(mSensorInfo[mCurSensorIdx].mRecordParameter) +
                sizeof(MUINT64) * mGyroTimestamp.size() +
                sizeof(MDOUBLE) * mGyroData.size();
    if (data.gyroProcData->val_LMV)
      writeSize += sizeof(MINT32) * EIS_WIN_NUM * 4;
    if (fwrite(&type, sizeof(type), 1, mpSourceDumpFp) == 0 ||
        fwrite(&writeSize, sizeof(writeSize), 1, mpSourceDumpFp) == 0 ||
        fwrite(&data.gyroProcData->val_LMV, sizeof(MUINT32), 1,
          mpSourceDumpFp) == 0 ||
        fwrite(data.gyroProcData, sizeof(GYRO_SET_PROC_INFO_STRUCT), 1,
           mpSourceDumpFp) == 0 ||
        fwrite(data.gyroProcData->param,
           sizeof(mSensorInfo[mCurSensorIdx].mRecordParameter), 1,
           mpSourceDumpFp) == 0 ||
        fwrite(data.gyroProcData->gyro_t_frame,
           sizeof(MUINT64) * mGyroTimestamp.size(), 1, mpSourceDumpFp) == 0 ||
        fwrite(data.gyroProcData->gyro_xyz_frame,
           sizeof(MDOUBLE) * mGyroData.size(), 1, mpSourceDumpFp) == 0) {
      MY_S_LOGW("IO failed. errno(%d) reason: %s", errno, strerror(errno));
    }

    if (data.gyroProcData->val_LMV) {
      if (fwrite(data.gyroProcData->EIS_LMV, sizeof(MINT32) * EIS_WIN_NUM * 4,
            1, mpSourceDumpFp) == 0) {
        MY_S_LOGW("IO failed. errno(%d) reason: %s", errno, strerror(errno));
      }
    }
    if (!mSizeInfoLog[BitTrueData::TYPE_GYROPROC]) {
      MY_LOGD_IF(mDebugDump, "GYRO_SET_PROC_INFO_STRUCT%zu",
              sizeof(GYRO_SET_PROC_INFO_STRUCT));
      mSizeInfoLog[BitTrueData::TYPE_GYROPROC] = 1;
    }
  }

  if ((data.gyroResult != NULL) &&
      (data.gyroResult->inter_frame_angle != NULL) &&
      (data.gyroResult->intra_frame_angle != NULL)) {
    if (fwrite(data.gyroResult->inter_frame_angle,
          3 * sizeof(double), 1, mpGyroResultFp) == 0 ||
        fwrite(data.gyroResult->intra_frame_angle,
          3 * RowSliceNum * sizeof(double), 1, mpGyroResultFp) == 0) {
      MY_S_LOGW("IO failed. errno(%d) reason: %s", errno, strerror(errno));
    }
  }

  if (mAssistSensor) {
    type = BitTrueData::TYPE_ASSIST;
    size_t accSize = mAccTimestamp.size();
    size_t magSize = mMagTimestamp.size();
    size_t rotSize = mRotVecTimestamp.size();
    if (fwrite(&accSize, sizeof(size_t), 1, mpAssistFp) == 0 ||
        fwrite(&mAccTimestamp[0], sizeof(MUINT64) * mAccTimestamp.size(), 1,
               mpAssistFp) == 0 ||
        fwrite(&mAccData[0], sizeof(MDOUBLE) * mAccData.size(), 1,
               mpAssistFp) == 0 ||
        fwrite(&magSize, sizeof(size_t), 1, mpAssistFp) == 0 ||
        fwrite(&mMagTimestamp[0], sizeof(MUINT64) * mMagTimestamp.size(), 1,
               mpAssistFp) == 0 ||
        fwrite(&mMagData[0], sizeof(MDOUBLE) * mMagData.size(), 1,
               mpAssistFp) == 0 ||
        fwrite(&rotSize, sizeof(size_t), 1, mpAssistFp) == 0 ||
        fwrite(&mRotVecTimestamp[0], sizeof(MUINT64) * mRotVecTimestamp.size(),
               1, mpAssistFp) == 0 ||
        fwrite(&mRotVecData[0], sizeof(MDOUBLE) * mRotVecData.size(), 1,
               mpAssistFp) == 0) {
      MY_S_LOGW("IO failed. errno(%d) reason: %s", errno, strerror(errno));
    }
  }

  if (data.eisPlusAlgoInitData != NULL) {
    type = BitTrueData::TYPE_EISENV;
    writeSize = sizeof(EIS_PLUS_SET_ENV_INFO_STRUCT);
    if (fwrite(&type, sizeof(type), 1, mpSourceDumpFp) == 0 ||
        fwrite(&writeSize, sizeof(writeSize), 1, mpSourceDumpFp) == 0 ||
        fwrite(data.eisPlusAlgoInitData, sizeof(EIS_PLUS_SET_ENV_INFO_STRUCT),
          1, mpSourceDumpFp) == 0) {
      MY_S_LOGW("IO failed. errno(%d) reason: %s", errno, strerror(errno));
    }
  }

  if (data.eisPlusGetProcData != NULL) {
    type = BitTrueData::TYPE_GETPROC;
    writeSize = sizeof(EIS_PLUS_GET_PROC_INFO_STRUCT);
    if (fwrite(&type, sizeof(type), 1, mpSourceDumpFp) == 0 ||
        fwrite(&writeSize, sizeof(writeSize), 1, mpSourceDumpFp) == 0 ||
        fwrite(data.eisPlusGetProcData, sizeof(EIS_PLUS_GET_PROC_INFO_STRUCT),
        1, mpSourceDumpFp) == 0) {
      MY_S_LOGW("IO failed. errno(%d) reason: %s", errno, strerror(errno));
    }
  }

  if (data.gyroInitInfo != NULL) {
    type = BitTrueData::TYPE_GYROINIT;
    writeSize = sizeof(GYRO_INIT_INFO_STRUCT);
    if (fwrite(&type, sizeof(type), 1, mpSourceDumpFp) == 0 ||
        fwrite(&writeSize, sizeof(writeSize), 1, mpSourceDumpFp) == 0 ||
        fwrite(data.gyroInitInfo,
          sizeof(GYRO_INIT_INFO_STRUCT), 1, mpSourceDumpFp) == 0) {
      MY_S_LOGW("IO failed. errno(%d) reason: %s", errno, strerror(errno));
    }
  }

  if (data.fscData != NULL && data.fscData->scalingFactor != NULL) {
    MUINT32 fscsize = sizeof(MINT32) * mFSCInfo.numSlices;
    MUINT32 dacListSize = sizeof(MFLOAT) * mFSCInfo.numSlices;
    type = BitTrueData::TYPE_FSC;
    writeSize = sizeof(MINT32) + fscsize + dacListSize;
    if (fwrite(&type, sizeof(type), 1, mpSourceDumpFp) == 0 ||
        fwrite(&writeSize, sizeof(writeSize), 1, mpSourceDumpFp) == 0 ||
        fwrite(&data.mwRequestNo, sizeof(MINT32), 1, mpSourceDumpFp) == 0 ||
        fwrite((unsigned char*)data.fscData->scalingFactor, fscsize, 1,
           mpSourceDumpFp) == 0 ||
        fwrite((unsigned char*)data.fscData->normalizedAfDacList,
            dacListSize, 1, mpSourceDumpFp) == 0) {
      MY_S_LOGW("IO failed. errno(%d) reason: %s", errno, strerror(errno));
    }
    if (!mSizeInfoLog[BitTrueData::TYPE_FSC]) {
      MY_LOGD_IF(mDebugDump, "fscScalingFactor%d", fscsize);
      mSizeInfoLog[BitTrueData::TYPE_FSC] = 1;
    }
  }

  if (data.isOIS && (mpOISFp != NULL) && (mpOISResultFp != NULL) &&
      (data.gyroResult != NULL)) {
    if (data.gyroResult->OIS_positionX != NULL &&
        data.gyroResult->OIS_positionY != NULL) {
      size_t oisNum = mOisTimestamp.size();
      if (fwrite(&oisNum, sizeof(oisNum), 1, mpOISFp) == 0 ||
        fwrite(&mOisTimestamp[0],
          sizeof(MUINT64) * mOisTimestamp.size(), 1, mpOISFp) == 0 ||
        fwrite(&mOisGyroX[0],
          sizeof(MDOUBLE) * mOisGyroX.size(), 1, mpOISFp) == 0 ||
        fwrite(&mOisGyroY[0],
          sizeof(MDOUBLE) * mOisGyroY.size(), 1, mpOISFp) == 0 ||
        fwrite(&mOisHallX[0],
          sizeof(MDOUBLE) * mOisHallX.size(), 1, mpOISFp) == 0 ||
        fwrite(&mOisHallY[0],
          sizeof(MDOUBLE) * mOisHallY.size(), 1, mpOISFp) == 0 ||
        fwrite(&mOisX[0], sizeof(MDOUBLE) * mOisX.size(), 1, mpOISFp) == 0 ||
        fwrite(&mOisY[0], sizeof(MDOUBLE) * mOisY.size(), 1, mpOISFp) == 0) {
        MY_S_LOGW("IO failed. errno(%d) reason: %s", errno, strerror(errno));
      }
      int& colSize = data.gyroResult->OIS_position_num_columns;
      int& rowSize = data.gyroResult->OIS_position_num_rows;
      if (fwrite(data.gyroResult->OIS_positionX,
            sizeof(double) * colSize * rowSize, 1, mpOISResultFp) == 0 ||
          fwrite(data.gyroResult->OIS_positionY,
            sizeof(double) * colSize * rowSize, 1, mpOISResultFp) == 0) {
          MY_S_LOGW("IO failed. errno(%d) reason: %s", errno, strerror(errno));
      }
    } else {
      MY_S_LOGE("error OIS_position (X,Y)=(%p,%p)",
        data.gyroResult->OIS_positionX, data.gyroResult->OIS_positionY);
    }
  }

  // dump requestNo
  if (fwrite(&data.mwRequestNo, sizeof(MINT32), 1, mpRequestNoFp) == 0)
    MY_S_LOGW("IO failed. errno(%d) reason: %s", errno, strerror(errno));

  if (mSatToEisRTFp != NULL && data.satRTData != NULL) {
    if (fwrite(data.satRTData, sizeof(EIS_FROM_SAT__REALTIME_PARAMS),
          1, mSatToEisRTFp) == 0) {
      MY_S_LOGW("IO failed. errno(%d) reason: %s", errno, strerror(errno));
    }
  }

  if (data.initFile) {
    MY_S_LOGD("[EIS srcDump] first mwRequestNo=%d", data.mwRequestNo);

    if (mpDumpVersionFp != NULL && m_pGisAlg && m_pEisPlusAlg) {
      MINT32 version = PARSER_VERSION_ISP7_SAT_EIS;
      MINT32 gyroVersion = m_pGisAlg->getGyrolibVersion();
      MINT32 eisVersion = m_pEisPlusAlg->GetInterfaceVersion();
      if (fwrite(&version, sizeof(MINT32), 1, mpDumpVersionFp) == 0 ||
          fwrite(&gyroVersion, sizeof(MINT32), 1, mpDumpVersionFp) == 0 ||
          fwrite(&eisVersion, sizeof(MINT32), 1, mpDumpVersionFp) == 0) {
        MY_S_LOGW("IO failed. errno(%d) reason: %s", errno, strerror(errno));
      }
    }

    if (mSatToEisInitFp != NULL && data.satInitData != NULL) {
      if (fwrite(mSatInitParam.satToEis_realtimeParams,
                  sizeof(mSatInitParam.satToEis_realtimeParams), 1,
                  mSatToEisInitFp) == 0) {
        MY_S_LOGW("IO failed. errno(%d) reason: %s", errno, strerror(errno));
      }
    }
    dumpCalibrationData();
  }
  MY_LOGD_IF(mDebugDump && (dumpRecMap || dumpEisProc),
    "[eis dump] StatCnt(%d) RMapCnt(%d) FlushMapCnt(%d)",
    mDumpStatCnt, mDumpRMapCnt, mFlushRMapCnt);
}

MVOID EisHalImp::dumpCalibrationData() {
  // Consider use struct instead
  if (mpCalibrationFp != NULL) {
    EIS50_CALIBRATION_DATA& caliData =
      mEisPlusAlgoInitData.EIS50_CalibrationData;
    char position[10];
    if (snprintf(position, sizeof(position), "%s",
                 mapPosition(caliData.sensor_id)) < 0) {
        MY_S_LOGE("snprintf mapPosition failed");
        return;
    }

    if (fwrite(position, sizeof(position), 1, mpCalibrationFp) == 0 ||
        fwrite(&caliData.calibration_source, sizeof(MINT32),
          1, mpCalibrationFp) == 0 ||
        fwrite(&caliData.calibration_Domain_Width,
          sizeof(MINT32), 1, mpCalibrationFp) == 0 ||
        fwrite(&caliData.calibration_Domain_Height,
          sizeof(MINT32), 1, mpCalibrationFp) == 0 ||
        fwrite(&caliData.mesh_width,
          sizeof(MINT32), 1, mpCalibrationFp) == 0 ||
        fwrite(&caliData.mesh_height,
          sizeof(MINT32), 1, mpCalibrationFp) == 0) {
      MY_S_LOGW("IO failed. errno(%d) reason: %s", errno, strerror(errno));
    }
    if (caliData.calibration_source != 3) {
      if (fwrite(&caliData.num_AfLensPosition, sizeof(MINT32),
            1, mpCalibrationFp) == 0 ||
          fwrite(caliData.normalized_AfLensPositions,
            sizeof(double) * caliData.num_AfLensPosition,
            1, mpCalibrationFp) == 0 ||
          fwrite(&caliData.num_OpticalZoomPosition, sizeof(MINT32), 1,
            mpCalibrationFp) == 0 ||
          fwrite(caliData.normalized_OpticalZoomPositions,
            sizeof(double) * caliData.num_OpticalZoomPosition,
            1, mpCalibrationFp) == 0 ||
          fwrite(caliData.meshVertXY,
            sizeof(double) * caliData.mesh_width * caliData.mesh_height * 2,
            1, mpCalibrationFp) == 0 ||
          fwrite(caliData.meshVertLngLat,
            sizeof(double) * caliData.num_AfLensPosition *
            caliData.num_OpticalZoomPosition *
            caliData.mesh_width * caliData.mesh_height * 2,
            1, mpCalibrationFp) == 0) {
        MY_S_LOGW("IO failed. errno(%d) reason: %s", errno, strerror(errno));
      }
    }
  }
}

MVOID EisHalImp::createSourceDumpFile(const EIS_HAL_CONFIG_DATA& aEisConfig) {
  char path[100];
  char dumpFolder[100];
  mFirstFrameTs = aEisConfig.sourceDumpTs;
  if (snprintf(path, sizeof(path), EIS_DUMP_FOLDER_PATH "/%" PRId64 "",
               mFirstFrameTs) < 0 ||
      mkdir(path, S_IRWXU | S_IRWXG)) {
    if (errno != EEXIST) {
      MY_S_LOGE("mkdir %s failed", path);
      return;
    }
  }

  if (snprintf(dumpFolder, sizeof(dumpFolder),
    EIS_DUMP_FOLDER_PATH "/%" PRId64 "/%d_cam%d_req%d", mFirstFrameTs,
    aEisConfig.streamOrder, mSensorIdx, aEisConfig.mwRequestNo) < 0) {
    MY_S_LOGE("make path %s failed", path);
    return;
  }

  MY_S_LOGD("[eis dump] streamOrder=%d dumpFolder=%s",
    aEisConfig.streamOrder, dumpFolder);

  if (mkdir(dumpFolder, S_IRWXU | S_IRWXG)) {
    MY_S_LOGE("mkdir %s failed", dumpFolder);
    return;
  }

  // close previous file if needed
  if (mpSourceDumpFp != NULL) {
    closeSourceDumpFile();
  }

  IF_COND_RETURN(snprintf(path, sizeof(path), "%s/%" PRId64 ".bin",
                          dumpFolder, mFirstFrameTs) < 0);
  mpSourceDumpFp = fopen(path, "ab");
  IF_COND_RETURN(mpSourceDumpFp == NULL);

  if (mOisEnable) {
    IF_COND_RETURN(snprintf(path, sizeof(path), "%s/%" PRId64 "_OIS.bin",
                            dumpFolder, mFirstFrameTs) < 0);
    mpOISFp = fopen(path, "ab");
    IF_COND_RETURN(mpOISFp == NULL);

    IF_COND_RETURN(snprintf(path, sizeof(path),
      "%s/%" PRId64 "_OIS_Result.bin", dumpFolder, mFirstFrameTs) < 0);
    mpOISResultFp = fopen(path, "ab");
    IF_COND_RETURN(mpOISResultFp == NULL);
  }

  if (mAssistSensor) {
    IF_COND_RETURN(snprintf(path, sizeof(path), "%s/%" PRId64 "_ASSIST.bin",
                            dumpFolder, mFirstFrameTs) < 0);
    mpAssistFp = fopen(path, "ab");
    IF_COND_RETURN(mpAssistFp == NULL);
  }

  if (mEisPlusAlgoInitData.SAT_Enabled) {
    IF_COND_RETURN(
      snprintf(path, sizeof(path), "%s/%" PRId64 "_SAT_TO_EIS_INIT.bin",
               dumpFolder, mFirstFrameTs) < 0);
    mSatToEisInitFp = fopen(path, "ab");
    IF_COND_RETURN(mSatToEisInitFp == NULL);

    IF_COND_RETURN(
      snprintf(path, sizeof(path), "%s/%" PRId64 "_SAT_TO_EIS_REALTIME.bin",
               dumpFolder, mFirstFrameTs) < 0);
    mSatToEisRTFp = fopen(path, "ab");
    IF_COND_RETURN(mSatToEisRTFp == NULL);
  }

  memset(&mSizeInfoLog, 0, sizeof(mSizeInfoLog));

  IF_COND_RETURN(snprintf(path, sizeof(path), "%s/%" PRId64 "_RequestNo.bin",
                          dumpFolder, mFirstFrameTs) < 0);
  mpRequestNoFp = fopen(path, "ab");
  IF_COND_RETURN(mpRequestNoFp == NULL);

  IF_COND_RETURN(snprintf(path, sizeof(path), "%s/%" PRId64 "_VERSION.bin",
                          dumpFolder, mFirstFrameTs) < 0);
  mpDumpVersionFp = fopen(path, "ab");
  IF_COND_RETURN(mpDumpVersionFp == NULL);

  IF_COND_RETURN(snprintf(path, sizeof(path), "%s/%" PRId64 "_CALIBRATION.bin",
                          dumpFolder, mFirstFrameTs) < 0);
  mpCalibrationFp = fopen(path, "ab");
  IF_COND_RETURN(mpCalibrationFp == NULL);

  IF_COND_RETURN(snprintf(path, sizeof(path), "%s/%" PRId64 "_GYRO_RESULT.bin",
                          dumpFolder, mFirstFrameTs) < 0);
  mpGyroResultFp = fopen(path, "ab");
  IF_COND_RETURN(mpGyroResultFp == NULL);

  if (aEisConfig.isInline) {
    IF_COND_RETURN(snprintf(path, sizeof(path), "%s/UKey_%d.bin",
                            dumpFolder, aEisConfig.mwUKey) < 0);
    mwUKeyFp = fopen(path, "ab");
    IF_COND_RETURN(mwUKeyFp == NULL);
  }

  memset(&mSizeInfoLog, 0, sizeof(mSizeInfoLog));
  mDumpRMapCnt = 0;
  mFlushRMapCnt = 0;
  mDumpStatCnt = 0;
  mDumpConfiged = true;
}

MVOID EisHalImp::closeSourceDumpFile() {
  if (fclose(mpSourceDumpFp) != 0 ||
      fclose(mpRequestNoFp) != 0 || fclose(mpDumpVersionFp) != 0 ||
      fclose(mpCalibrationFp) != 0 || fclose(mpGyroResultFp) != 0) {
    MY_S_LOGW("IO failed. errno(%d) reason: %s", errno, strerror(errno));
  }
  if ((mwUKeyFp != NULL) && (fclose(mwUKeyFp) != 0)) {
    MY_S_LOGW("IO failed. errno(%d) reason: %s", errno, strerror(errno));
  }

  mpSourceDumpFp = NULL;
  mpRequestNoFp = NULL;
  mpDumpVersionFp = NULL;
  mpCalibrationFp = NULL;
  mpGyroResultFp = NULL;
  mwUKeyFp = NULL;
  if ((mpOISFp != NULL) && (fclose(mpOISFp) != 0)) {
    MY_S_LOGW("IO failed. errno(%d) reason: %s", errno, strerror(errno));
  }
  if ((mpOISResultFp != NULL) && (fclose(mpOISResultFp) != 0)) {
    MY_S_LOGW("IO failed. errno(%d) reason: %s", errno, strerror(errno));
  }
  if (mAssistSensor && (fclose(mpAssistFp) != 0)) {
    MY_S_LOGW("IO failed. errno(%d) reason: %s", errno, strerror(errno));
  }
  if ((mSatToEisInitFp != NULL) && (fclose(mSatToEisInitFp) != 0)) {
    MY_S_LOGW("IO failed. errno(%d) reason: %s", errno, strerror(errno));
  }
  if ((mSatToEisRTFp != NULL) && (fclose(mSatToEisRTFp) != 0)) {
    MY_S_LOGW("IO failed. errno(%d) reason: %s", errno, strerror(errno));
  }
  mpOISFp = NULL;
  mpOISResultFp = NULL;
  mpAssistFp = NULL;
  mSatToEisInitFp = NULL;
  mSatToEisRTFp = NULL;
  mDumpConfiged = false;
  MY_S_LOGD("[eis dump] close dump file");
}

MVOID EisHalImp::parseEisDB(MUINT32 sensorId) {
  mSensorFovList = EISCache::getInstance()->getSensorFovList();
  if (mDBHandler != NULL) {
    const char* sensorName = m_pHalSensorList->queryDriverName(sensorId);
    pipeline_db_ParamMap key = pipeline_db_ParamMap {
      .db_CustomIDPipeline = NSIspTuning::ECustom_Custom_00,
      .db_ProjectIDPipeline = NSIspTuning::EProject_Project_00,
      .db_SensorIDPipeline = EISDBData::mapSensorName(sensorName),
      .db_ActionIDPipeline = NSIspTuning::EAction_Preview,
      .db_SensorModeIDPipeline = NSIspTuning::ESensorMode_Preview,
      .db_AppIDPipeline = NSIspTuning::EApp_MTKCam,
      .db_FeatureIDPipeline = NSIspTuning::EFeature_Preview,
      .db_AppSizeIDPipeline = NSIspTuning::EAppSize_SIZE_4K,
      .db_FPSIDPipeline = NSIspTuning::EFPS_FPS_30,
      .db_LatencyIDPipeline = NSIspTuning::ELatency_LATENCY_DEFAULT,
      .db_CameraModuleIDPipeline =
          NSIspTuning::ECameraModule_CameraModule_00,
      .db_CustomFeatureIDPipeline = NSIspTuning::ECustomFeature_OFF,
      .db_SensorIndexIDPipeline =
          EISDBData::mapSensorIndex(sensorId, mSensorFovList),
      .db_IdentifierIDPipeline = NSIspTuning::EIdentifier_EIS,
    };

    mEisTuning = reinterpret_cast<EISDBData::EISTuning*>(
      mDBHandler->loadData(key, PIPELINE_DB_QUERY_EISTUNING));
    mGisCalTuning = reinterpret_cast<EISDBData::GISCalTuning*>(
      mDBHandler->loadData(key, PIPELINE_DB_QUERY_GISCALTUNING));
    mOisCalTuning = reinterpret_cast<EISDBData::OISCalTuning*>(
      mDBHandler->loadData(key, PIPELINE_DB_QUERY_OISCALTUNING));
    mEisOptGeoCalTuning = reinterpret_cast<EISDBData::EISOptGeoCalTuning*>(
      mDBHandler->loadData(key, PIPELINE_DB_QUERY_EISOPTGEOCALTUNING));

    MUINT32 meshTail = (mEisOptGeoCalTuning->mesh_Width *
                        mEisOptGeoCalTuning->mesh_Height *
                        mEisOptGeoCalTuning->num_AfLensPosition *
                        mEisOptGeoCalTuning->num_OpticalZoomPosition * 2) - 1;
    double meshElements = sizeof(mEisOptGeoCalTuning->meshVertLngLat) /
                          sizeof(double);
    double errCode = 0xFFFF;

    MY_S_LOGD("[%d%d%d%d] z_compensation_ratio=%f "
      "preview_v_fallback_controlpoint[5]=%f meshVertLngLat(%f,%f) "
      "dbKey(%d,%d)",
      mEisTuning != NULL,
      mGisCalTuning != NULL,
      mOisCalTuning != NULL,
      mEisOptGeoCalTuning != NULL,
      mEisTuning->z_compensation_ratio,
      mEisTuning->preview_v_fallback_controlpoint[5],
      mEisOptGeoCalTuning->meshVertLngLat[0],
      meshTail < meshElements ?
        mEisOptGeoCalTuning->meshVertLngLat[meshTail] : errCode,
      EISDBData::mapSensorName(sensorName),
      EISDBData::mapSensorIndex(sensorId, mSensorFovList));
  } else {
    MY_S_LOGE("mDBHandler == NULL!");
  }
}

MVOID EisHalImp::flushWarpMap(EIS_FLUSH_DATA* flushData) {
  EIS_PLUS_RESULT_INFO_STRUCT eisResult;
  MINT32 ret = 0;

  while (!flushData->flushMapQueue.empty()) {
    mcam::IImageBuffer* map = flushData->flushMapQueue.front();
    flushData->flushMapQueue.pop();
    if (map != NULL) {
      eisResult.GridX_Flush = reinterpret_cast<MINT32*>(map->getBufVA(0));
      eisResult.GridY_Flush = reinterpret_cast<MINT32*>(map->getBufVA(1));

      ret = m_pEisPlusAlg->EisPlusFeatureCtrl(
        EIS_PLUS_FEATURE_GET_FLUSH_WARP_GRID, NULL, &eisResult);
      if (mCentralCrop) {
        centralCrop(
          MSizeF(flushData->warpInSize.w, flushData->warpInSize.h),
          MSizeF(flushData->warpOutSize.w, flushData->warpOutSize.h),
          MSizeF(mWarpmapW, mWarpmapH),
          mEisPlusAlgoInitData.WarpGrid_StrideWidth,
          eisResult.GridX_Flush, eisResult.GridY_Flush);
      }
      MY_S_LOGD("flush(%p) done, X:%d Y:%d, %d eis maps remaining", map,
        eisResult.GridX_Flush ? eisResult.GridX_Flush[0] / 32 : 0,
        eisResult.GridY_Flush ? eisResult.GridY_Flush[0] / 32 : 0,
        ret);

      if (mSourceDump || mQuickDump) {
        BitTrueData data;
        data.flushResult = &eisResult;
        data.inFlush = true;
        dumpBitTrue(data);
      }
    }
  }
}

MVOID EisHalImp::centralCrop(
    NSCam::MSizeF inSize, NSCam::MSizeF warpoutSize,
    NSCam::MSizeF wmapSize, MUINT32 wmapStrideW,
    MINT32* gridX, MINT32* gridY) {
  if ((gridX != NULL) && (gridY != NULL)) {
    MUINT32 t, s;
    float iWidth = inSize.w;
    float iHeight = inSize.h;
    float oWidth = warpoutSize.w;
    float oHeight = warpoutSize.h;
    float wmapW = wmapSize.w;
    float wmapH = wmapSize.h;
    for (t = 0; t < mWarpmapH; t++) {
      for (s = 0; s < wmapStrideW; s++) {
        if (s < wmapW) {
          float indx_x = ((oWidth - 1) * s / (wmapW - 1)) +
                         ((iWidth - oWidth) / 2);
          float indx_y = ((oHeight - 1) * t / (wmapH - 1)) +
                         ((iHeight - oHeight) / 2);
          gridX[t * wmapStrideW + s] = static_cast<int>(indx_x * 32);
          gridY[t * wmapStrideW + s] = static_cast<int>(indx_y * 32);
        }
      }
    }
  } else {
    MY_S_LOGW("Grid (X,Y)->(%d,%d)", (gridX != NULL), (gridY != NULL));
  }
}

MVOID EisHalImp::handleSatData(bool isInit, const IMAGE_BASED_DATA* satData,
    const EIS_HAL_CONFIG_DATA* apEisConfig) {
  if (isInit) {
    memcpy(mSatInitParam.satToEis_realtimeParams,
      satData->satInitData->satToEis_realtimeParams,
      sizeof(mSatInitParam.satToEis_realtimeParams));
    for (int i = 0; i < MAX_NUM_CAMERAS; i++) {
      auto &initParams = mSatInitParam.satToEis_realtimeParams[i];
      MY_LOGD_IF(mDebugDump, "[eisFromSAT init %d]: validity(%d), "
        "sensorID_Source(%d), sensorID_Target(%d), rotation[0](%f), "
        "rotation[1](%f), rotation[2](%f), rotation[3](%f), "
        "rotation[4](%f), rotation[5](%f), "
        "translationOnInput_Pixels_XY[0](%f), "
        "translationOnInput_Pixels_XY[1](%f)",
        i, initParams.validity, initParams.sensorID_Source,
        initParams.sensorID_Target,
        initParams.rotationMat_ForColumnMajorVectors[0],
        initParams.rotationMat_ForColumnMajorVectors[1],
        initParams.rotationMat_ForColumnMajorVectors[2],
        initParams.rotationMat_ForColumnMajorVectors[3],
        initParams.rotationMat_ForColumnMajorVectors[4],
        initParams.rotationMat_ForColumnMajorVectors[5],
        initParams.translationOnInput_Pixels_XY[0],
        initParams.translationOnInput_Pixels_XY[1]);
    }
  } else {
    memcpy(&mSatRTParam, satData->satRealtimeData, sizeof(mSatRTParam));
    MY_LOGD_IF(mDebugDump, "[eisFromSAT rt]: validity(%d), "
            "sensorID_Source(%d), sensorID_Target(%d), rotation[0](%f), "
            "rotation[1](%f), rotation[2](%f), rotation[3](%f), "
            "rotation[4](%f), rotation[5](%f), rotation[6](%f), "
            "rotation[7](%f), rotation[8](%f) "
            "translationOnInput_Pixels_XY[0](%f), "
            "translationOnInput_Pixels_XY[1](%f) "
            "need_stabilization(%d)",
            mSatRTParam.validity, mSatRTParam.sensorID_Source,
            mSatRTParam.sensorID_Target,
            mSatRTParam.rotationMat_ForColumnMajorVectors[0],
            mSatRTParam.rotationMat_ForColumnMajorVectors[1],
            mSatRTParam.rotationMat_ForColumnMajorVectors[2],
            mSatRTParam.rotationMat_ForColumnMajorVectors[3],
            mSatRTParam.rotationMat_ForColumnMajorVectors[4],
            mSatRTParam.rotationMat_ForColumnMajorVectors[5],
            mSatRTParam.rotationMat_ForColumnMajorVectors[6],
            mSatRTParam.rotationMat_ForColumnMajorVectors[7],
            mSatRTParam.rotationMat_ForColumnMajorVectors[8],
            mSatRTParam.translationOnInput_Pixels_XY[0],
            mSatRTParam.translationOnInput_Pixels_XY[1],
            mSatRTParam.need_stabilization);
  }
}

