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
#define LOG_TAG "GISCalibration"
#include <nvbuf_util.h>
#include <camera_custom_nvram.h>
#include <time.h>
#include <atomic>
#include <cstdio>
#include <memory>
#include <vector>
#include "hal/inc/camera_custom_eis.h"
#include "mtkcam-core/feature/eis/gis_calibration_imp.h"
#include "mtkcam-interfaces/def/UITypes.h"
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"
#include "mtkcam-interfaces/utils/sys/SensorProvider.h"
#define GIS_CALIBRATION_HAL_DEBUG
#ifdef GIS_CALIBRATION_HAL_DEBUG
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
#define MY_TRACE_API_LIFE() CAM_ULOGM_APILIFE()
#define MY_TRACE_FUNC_LIFE() CAM_ULOGM_FUNCLIFE()
#define MY_TRACE_TAG_LIFE(name) CAM_ULOGM_TAGLIFE(name)
#endif
#define intPartShift 8
#define floatPartShift (31 - intPartShift)
#define DEBUG_DUMP_FRAMW_NUM 10
#define GYRO_INTERVAL_MS 5
#define UNREASONABLE_GYRO_VALUE (10.0f)
std::shared_ptr<GisCalibration> GisCalibration::createInstance(
    const MUINT32& aSensorIdx,
    const MUINT32 eisFactor) {
  MY_LOGD("sensor ID:%d", aSensorIdx);
  return std::make_shared<GisCalibrationImp>(aSensorIdx, eisFactor);
}
MVOID GisCalibrationImp::destroyInstance() {
  MY_LOGD("sensor ID:%d is destroyed", mSensorIdx);
  delete this;
}
GisCalibrationImp::GisCalibrationImp(const MUINT32& aSensorIdx,
                                     const MUINT32 eisFactor)
    : GisCalibration(), mSensorIdx(aSensorIdx) {}
MINT32 GisCalibrationImp::init() {
  MY_TRACE_API_LIFE();
  MY_LOGD("+");
  //====== Check Reference Count ======
  std::lock_guard<std::mutex> lock(mLock);
  mDebugDump = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.eis.giscalibration", mDebugDump);
  mEMEnabled = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.eis.EMEnabled", mEMEnabled);
  mEISInterval = NSCam::Utils::Properties::property_get_int32(
      "vendor.eisrecord.setinterval", GYRO_INTERVAL_MS);
  m_pNVRAM_defParameter = new NVRAM_CAMERA_FEATURE_GIS_STRUCT;
  memset(m_pNVRAM_defParameter, 0, sizeof(NVRAM_CAMERA_FEATURE_GIS_STRUCT));
  memset(mSensorInfo, 0, sizeof(mSensorInfo));
  MY_LOGD("(%p)  mSensorIdx(%u) init", this, mSensorIdx);
  m_pHalSensorList = NSCam::IHalSensorList::get();
  if (m_pHalSensorList == NULL) {
    MY_LOGE("IHalSensorList::get fail");
    goto create_fail_exit;
  }
  mMTKGyro = MTKGyro::createInstance();
  if (mMTKGyro == NULL) {
    MY_LOGE("MTKGyro::createInstance fail");
    goto create_fail_exit;
  }
  mpSensorProvider = NSCam::Utils::SensorProvider::createInstance(LOG_TAG);
  MY_LOGD("-");
  return EIS_RETURN_NO_ERROR;
create_fail_exit:
  if (m_pHalSensorList != NULL) {
    m_pHalSensorList = NULL;
  }
  MY_LOGD("-");
  return EIS_RETURN_NULL_OBJ;
}
MINT32 GisCalibrationImp::unInit() {
  MY_TRACE_API_LIFE();
  std::lock_guard<std::mutex> lock(mLock);
  MINT32 err = EIS_RETURN_NO_ERROR;
  MY_LOGD("mSensorIdx(%u) uninit", mSensorIdx);
  //======  Release EIS Algo Object ======
  if (UNLIKELY((mDebugDump >= 2) || (mEMEnabled == 1))) {
    MY_LOGD("mIsEisPlusConfig(%d)", mIsEisPlusConfig);
    if (mIsEisPlusConfig == 1) {
      MY_TRACE_TAG_LIFE("GISCalibration::SaveLog");
      err = mMTKGyro->GyroFeatureCtrl(
          GYRO_FEATURE_SAVE_LOG, reinterpret_cast<MVOID*>(&mTsForAlgoDebug),
          NULL);
      if (err != S_GYRO_OK) {
        MY_LOGE("GyroFeatureCtrl(GYRO_FEATURE_SAVE_LOG) fail(0x%x)", err);
      }
    }
  }
  // Writeback to NVRAM
  if (mNVRAMRead) {
    // Force update the NVRAM tmp buffer
    if (m_pNvram && m_pNVRAM_defParameter) {
      memcpy(&(m_pNvram->gis), m_pNVRAM_defParameter,
             sizeof(NVRAM_CAMERA_FEATURE_GIS_STRUCT));
    }
    if (NvBufUtil::getInstance().write(CAMERA_NVRAM_DATA_FEATURE,
                                       mSensorInfo[mSensorIdx].mSensorDev)) {
      MY_LOGE("NvBufUtil write failed");
    }
  }
  if (mMTKGyro != NULL) {
    MY_LOGD("MTKGyro uninit");
    mMTKGyro->GyroReset();
    mMTKGyro->destroyInstance(mMTKGyro);
    mMTKGyro = NULL;
  }
  if (mpSensorProvider != NULL) {
    MY_LOGD("mpSensorProvider uninit");
    // mpSensorProvider->disableSensor(SensorType_Acc);
    mpSensorProvider->disableSensor(NSCam::Utils::SENSOR_TYPE_GYRO);
    mpSensorProvider = NULL;
  }
  if (m_pHalSensorList != NULL) {
    m_pHalSensorList = NULL;
  }
  if (m_pGisWorkBuf != NULL) {
    m_pGisWorkBuf->unlockBuf("GIS_calibration");
    m_pGisWorkBuf = NULL;
  }
  if (NULL != m_pNVRAM_defParameter) {
    delete m_pNVRAM_defParameter;
    m_pNVRAM_defParameter = NULL;
  }
  return EIS_RETURN_NO_ERROR;
}
MINT32 GisCalibrationImp::createMemBuf(
    MUINT32 memSize,
    std::shared_ptr<mcam::IImageBuffer>& spImageBuf) {
  MY_TRACE_FUNC_LIFE();
  MINT32 err = EIS_RETURN_NO_ERROR;
  MY_LOGD("Size(%u)", memSize);
  mcam::IImageBufferAllocator::ImgParam param(NSCam::eImgFmt_BLOB,
                                               NSCam::MSize(memSize, 1),
                                               mcam::eBUFFER_USAGE_SW_MASK);
  spImageBuf = mcam::IImageBufferAllocator::alloc("GIS_calibration",
                                                   "GisWorkBuf", param);
  MY_LOGD("X");
  return err;
}
MINT32 GisCalibrationImp::getSensorInfo(MUINT32 sensorID) {
  MY_TRACE_FUNC_LIFE();
  MINT32 err = EIS_RETURN_NO_ERROR;
  mSensorInfo[sensorID].mSensorDev =
      m_pHalSensorList->querySensorDevIdx(sensorID);
  MY_LOGD("[mSensorInfo] sensorIdx(%u), mSensorDev(%u)", sensorID,
          mSensorInfo[sensorID].mSensorDev);
  m_pHalSensor = m_pHalSensorList->createSensor(LOG_TAG, 1, &sensorID);
  if (LIKELY(m_pHalSensor != NULL)) {
    err = m_pHalSensor->sendCommand(
        mSensorInfo[sensorID].mSensorDev,
        NSCam::SENSOR_CMD_GET_PIXEL_CLOCK_FREQ,
        (MUINTPTR)&mSensorInfo[sensorID].mSensorPixelClock, 0, 0);
    if (err != EIS_RETURN_NO_ERROR) {
      MY_LOGE("SENSOR_CMD_GET_PIXEL_CLOCK_FREQ is fail(0x%x)", err);
      return EIS_RETURN_API_FAIL;
    }
    err = m_pHalSensor->sendCommand(
        mSensorInfo[sensorID].mSensorDev,
        NSCam::SENSOR_CMD_GET_FRAME_SYNC_PIXEL_LINE_NUM,
        (MUINTPTR)&mSensorInfo[sensorID].mSensorLinePixel, 0, 0);
    if (err != EIS_RETURN_NO_ERROR) {
      MY_LOGE("SENSOR_CMD_GET_PIXEL_CLOCK_FREQ is fail(0x%x)", err);
      return EIS_RETURN_API_FAIL;
    }
    m_pHalSensor->destroyInstance(LOG_TAG);
    m_pHalSensor = NULL;
  } else {
    MY_LOGE("m_pHalSensorList->createSensor fail, m_pHalSensor == NULL");
  }
  MY_LOGD("mSensorDev(%u), pixelclock (%d), pixelline(%x)",
          mSensorInfo[sensorID].mSensorDev,
          mSensorInfo[sensorID].mSensorPixelClock,
          mSensorInfo[sensorID].mSensorLinePixel);
  return EIS_RETURN_NO_ERROR;
}
MINT32 GisCalibrationImp::enableSensor() {
  mGyroEnable = mpSensorProvider->enableSensor(NSCam::Utils::SENSOR_TYPE_GYRO,
                                               mEISInterval);
  MY_LOGD("EN:(Acc,Gyro)=(%d,%d)", mAccEnable, mGyroEnable);
  return EIS_RETURN_NO_ERROR;
}
MINT32 GisCalibrationImp::calcSensorTrs(MUINT32 sensorID,
                                        MUINT32 sensorHeight) {
  MDOUBLE tRS = 0.0f, numLine;
  numLine = mSensorInfo[sensorID].mSensorLinePixel & 0xFFFF;
  if (mSensorInfo[sensorID].mSensorPixelClock != 0) {
    tRS = numLine / mSensorInfo[sensorID].mSensorPixelClock;
    tRS = tRS * static_cast<float>(sensorHeight - 1);
  } else {
    MY_LOGW("mSensorPixelClock is 0, so can NOT get tRS");
  }
  MY_LOGD("tRS in table: %f, calculated tRS: %f",
          m_pNVRAM_defParameter->gis_deftRS[0], tRS);
  // Replace the tRS from the table by current sensor mode
  mSensorInfo[sensorID].mRecordParameter[0] = tRS;
  tRS += mSensorInfo[sensorID].mRecordParameter[5];
  // Check 30 fps maxmum
  if (tRS > 0.042f) {
    MY_LOGW("30 fps tRS+tOffset: %f should be small than 0.042 ms", tRS);
  }
  mSensorInfo[sensorID].mtRSTime = (MINT64)((MDOUBLE)tRS * 1000000.0f);
  MY_LOGD("waiting gyro time: %" PRIi64 " ", mSensorInfo[sensorID].mtRSTime);
  return EIS_RETURN_NO_ERROR;
}
MINT32 GisCalibrationImp::configCalibration(const NSCam::MSize& meSize) {
  MY_TRACE_API_LIFE();
  MINT32 err = EIS_RETURN_NO_ERROR;
  if (mIsEisPlusConfig == 0) {
    enableSensor();
    MY_LOGD("GIS first config for calibration");
    GYRO_INIT_INFO_STRUCT gyroAlgoInitData;
    GYRO_GET_PROC_INFO_STRUCT gyroGetProcData;
    GYRO_SET_WORKING_BUFFER_STRUCT gyroSetworkingbuffer;
    //====== Read NVRAM calibration data ======
    MUINT32 sensorDev;
    sensorDev = m_pHalSensorList->querySensorDevIdx(mSensorIdx);
    if (NvBufUtil::getInstance().getBufAndRead(CAMERA_NVRAM_DATA_FEATURE,
                                               sensorDev, (void*&)m_pNvram)) {
      MY_LOGE("NvBufUtil getBufAndRead failed");
    }
    if (m_pNVRAM_defParameter && m_pNvram) {
      memcpy(m_pNVRAM_defParameter, &(m_pNvram->gis),
             sizeof(NVRAM_CAMERA_FEATURE_GIS_STRUCT));
    } else {
      MY_LOGE("m_pNVRAM_defParameter OR m_pNVRAM_defParameter is NULL\n");
      return EIS_RETURN_NULL_OBJ;
    }
    mNVRAMRead = MTRUE;
    memset(&gyroAlgoInitData, 0, sizeof(gyroAlgoInitData));
    struct timespec ts1, ts2;
    clock_gettime(CLOCK_REALTIME, &ts1);
    clock_gettime(CLOCK_MONOTONIC, &ts2);
    MUINT64 timeBootMS = (static_cast<MUINT64>(ts1.tv_sec) * 1000000000 +
                         ts1.tv_nsec) / 1000000;
    MUINT64 timeMonoMS = (static_cast<MUINT64>(ts2.tv_sec) * 1000000000 +
                         ts2.tv_nsec) / 1000000;
    if (EIS_RETURN_NO_ERROR != getSensorInfo(mSensorIdx)) {
      MY_LOGE("getSensorInfo fail");
      return LMV_RETURN_INVALID_DRIVER;
    }
    //====== Turn on Eis Configure One Time Flag ======
    if ((mSensorInfo[mSensorIdx].mSensorDev == NSCam::SENSOR_DEV_SUB) ||
        (mSensorInfo[mSensorIdx].mSensorDev == NSCam::SENSOR_DEV_SUB_2)) {
      mGyroReverse = MTRUE;
      MY_LOGI("mSensorDev(%u), GYRO data reversed",
              mSensorInfo[mSensorIdx].mSensorDev);
    } else {
      mGyroReverse = MFALSE;
      MY_LOGD("mSensorDev(%u), GYRO data normal",
              mSensorInfo[mSensorIdx].mSensorDev);
    }
    gyroAlgoInitData.param_Width = m_pNVRAM_defParameter->gis_defWidth;
    gyroAlgoInitData.param_Height = m_pNVRAM_defParameter->gis_defHeight;
    gyroAlgoInitData.param_crop_Y = m_pNVRAM_defParameter->gis_defCrop;
    calcSensorTrs(mSensorIdx, gyroAlgoInitData.param_Height);
    m_pNVRAM_defParameter->gis_defParameter1[0] =
        mSensorInfo[mSensorIdx].mRecordParameter[0];
    m_pNVRAM_defParameter->gis_defParameter2[0] =
        mSensorInfo[mSensorIdx].mRecordParameter[0];
    m_pNVRAM_defParameter->gis_defParameter3[0] =
        mSensorInfo[mSensorIdx].mRecordParameter[0];
    MY_LOGD("def data 0: %f    %f    %f    %f    %f    %f",
            m_pNVRAM_defParameter->gis_defParameter1[0],
            m_pNVRAM_defParameter->gis_defParameter1[1],
            m_pNVRAM_defParameter->gis_defParameter1[2],
            m_pNVRAM_defParameter->gis_defParameter1[3],
            m_pNVRAM_defParameter->gis_defParameter1[4],
            m_pNVRAM_defParameter->gis_defParameter1[5]);
    MY_LOGD("def data 1: %f    %f    %f    %f    %f    %f",
            m_pNVRAM_defParameter->gis_defParameter2[0],
            m_pNVRAM_defParameter->gis_defParameter2[1],
            m_pNVRAM_defParameter->gis_defParameter2[2],
            m_pNVRAM_defParameter->gis_defParameter2[3],
            m_pNVRAM_defParameter->gis_defParameter2[4],
            m_pNVRAM_defParameter->gis_defParameter2[5]);
    MY_LOGD("def data 2: %f    %f    %f    %f    %f    %f",
            m_pNVRAM_defParameter->gis_defParameter3[0],
            m_pNVRAM_defParameter->gis_defParameter3[1],
            m_pNVRAM_defParameter->gis_defParameter3[2],
            m_pNVRAM_defParameter->gis_defParameter3[3],
            m_pNVRAM_defParameter->gis_defParameter3[4],
            m_pNVRAM_defParameter->gis_defParameter3[5]);
    mSensorInfo[mSensorIdx].mRecordParameter[0] =
        m_pNVRAM_defParameter->gis_defParameter3[0];
    mSensorInfo[mSensorIdx].mRecordParameter[1] =
        m_pNVRAM_defParameter->gis_defParameter3[1];
    mSensorInfo[mSensorIdx].mRecordParameter[2] =
        m_pNVRAM_defParameter->gis_defParameter3[2];
    mSensorInfo[mSensorIdx].mRecordParameter[3] =
        m_pNVRAM_defParameter->gis_defParameter3[3];
    mSensorInfo[mSensorIdx].mRecordParameter[4] =
        m_pNVRAM_defParameter->gis_defParameter3[4];
    mSensorInfo[mSensorIdx].mRecordParameter[5] =
        m_pNVRAM_defParameter->gis_defParameter3[5];
    // Check: Do we need these?
    gyroAlgoInitData.sensor_Width = 0;
    gyroAlgoInitData.sensor_Height = 0;
    gyroAlgoInitData.rrz_crop_X = 0;
    gyroAlgoInitData.rrz_crop_Y = 0;
    gyroAlgoInitData.rrz_crop_Width = 0;
    gyroAlgoInitData.rrz_crop_Height = 0;
    gyroAlgoInitData.rrz_scale_Width = 0;
    gyroAlgoInitData.rrz_scale_Height = 0;
    gyroAlgoInitData.ProcMode = GYRO_PROC_MODE_CAL;
    gyroAlgoInitData.param = m_pNVRAM_defParameter->gis_defParameter1;
    gyroAlgoInitData.sleep_t = timeBootMS - timeMonoMS;
    gyroAlgoInitData.GyroCalInfo.GYRO_sample_rate = 1000 / mEISInterval;
    gyroAlgoInitData.GyroCalInfo.EIS_HWME_H_num = meSize.w;
    gyroAlgoInitData.GyroCalInfo.EIS_HWME_V_num = meSize.h;
    MY_LOGD("sleep_t is (%" PRIu64 ")", gyroAlgoInitData.sleep_t);
    MY_LOGD("rrz crop w(%d),h(%d)", gyroAlgoInitData.rrz_crop_Width,
            gyroAlgoInitData.rrz_crop_Height);
    MY_LOGD("rrzOut w(%d),h(%d)", gyroAlgoInitData.rrz_scale_Width,
            gyroAlgoInitData.rrz_scale_Height);
    MY_LOGD("aEisConfig  PIXEL_MODE(%d),op h(%d), opv(%d), rp h(%d), rp v(%d)"
            "EIS_HWME_H_num(%d), EIS_HWME_V_num(%d)",
            gyroAlgoInitData.GyroCalInfo.PIXEL_MODE,
            gyroAlgoInitData.GyroCalInfo.EIS_OP_H_step,
            gyroAlgoInitData.GyroCalInfo.EIS_OP_V_step,
            gyroAlgoInitData.GyroCalInfo.EIS_RP_H_num,
            gyroAlgoInitData.GyroCalInfo.EIS_RP_V_num,
            gyroAlgoInitData.GyroCalInfo.EIS_HWME_H_num,
            gyroAlgoInitData.GyroCalInfo.EIS_HWME_V_num);
    if (UNLIKELY(mEMEnabled == 1)) {
      gyroAlgoInitData.debug = MTRUE;
      gyroAlgoInitData.EMmode = MTRUE;
      mbEMSaveFlag = MFALSE;
    }
    if (UNLIKELY(mDebugDump >= 2)) {
      gyroAlgoInitData.debug = MTRUE;
    }
    err = mMTKGyro->GyroInit(&gyroAlgoInitData);
    if (err != S_GYRO_OK) {
      MY_LOGE("GyroInit fail(0x%x)", err);
      return EIS_RETURN_API_FAIL;
    }
    err = mMTKGyro->GyroFeatureCtrl(GYRO_FEATURE_GET_PROC_INFO, NULL,
                                    &gyroGetProcData);
    if (err != S_GYRO_OK) {
      MY_LOGE("get Gyro proc info fail(0x%x)", err);
      return EIS_RETURN_API_FAIL;
    }
    createMemBuf(gyroGetProcData.ext_mem_size, m_pGisWorkBuf);
    m_pGisWorkBuf->lockBuf("GIS_calibration", mcam::eBUFFER_USAGE_SW_MASK);
    if (!m_pGisWorkBuf->getBufVA(0)) {
      MY_LOGE("m_pGisWorkBuf create ImageBuffer fail");
      return EIS_RETURN_MEMORY_ERROR;
    }
    gyroSetworkingbuffer.extMemStartAddr =
        reinterpret_cast<MVOID*>(m_pGisWorkBuf->getBufVA(0));
    gyroSetworkingbuffer.extMemSize = gyroGetProcData.ext_mem_size;
    err = mMTKGyro->GyroFeatureCtrl(GYRO_FEATURE_SET_WORK_BUF_INFO,
                                    &gyroSetworkingbuffer, NULL);
    if (err != S_GYRO_OK) {
      MY_LOGE("mGisWorkBuf GYRO_FEATURE_SET_WORK_BUF_INFO fail");
      return EIS_RETURN_API_FAIL;
    }
    mIsEisPlusConfig = 1;
  }
  return EIS_RETURN_NO_ERROR;
}
MINT32 GisCalibrationImp::doCalibration(LMV_HAL_CONFIG_DATA* apLMVConfig,
                                        MINT64 aTimeStamp,
                                        MINT64 aExpTime,
                                        const GISData& gisData) {
  MY_TRACE_API_LIFE();
  MINT32 err = EIS_RETURN_NO_ERROR;
  MUINT32 aWidth = 0, aHeight = 0;
  if (UNLIKELY(mTsForAlgoDebug == 0)) {
    mTsForAlgoDebug = aTimeStamp;
  }
  //====== Check Config Data ======
  if (gisData.meBuffer == NULL || apLMVConfig == NULL) {
    MY_LOGE("NULL value! meBuffer:%p apLMVConfig:%p", gisData.meBuffer,
      apLMVConfig);
    err = EIS_RETURN_NULL_OBJ;
    return err;
  }
  GYRO_INIT_INFO_STRUCT gyroAlgoInitData;
  memset(&gyroAlgoInitData, 0, sizeof(gyroAlgoInitData));
  if ((aWidth != mGisInputW) || (aHeight != mGisInputH)) {
    mChangedInCalibration++;
  }
  GYRO_SET_PROC_INFO_STRUCT gyroSetProcData;
  memset(&gyroSetProcData, 0, sizeof(gyroSetProcData));
  gyroSetProcData.frame_t = aTimeStamp;
  gyroSetProcData.frame_AE = (MINT32)(aExpTime / 1000);
  gyroSetProcData.rrz_crop_X = gyroAlgoInitData.rrz_crop_X;
  gyroSetProcData.rrz_crop_Y = gyroAlgoInitData.rrz_crop_Y;
  gyroSetProcData.rrz_crop_Width = gyroAlgoInitData.rrz_crop_Width;
  gyroSetProcData.rrz_crop_Height = gyroAlgoInitData.rrz_crop_Height;
  gyroSetProcData.rrz_scale_Width = gyroAlgoInitData.rrz_scale_Width;
  gyroSetProcData.rrz_scale_Height = gyroAlgoInitData.rrz_scale_Height;
  gyroSetProcData.EIS_HWME =
    reinterpret_cast<MINT32*>(gisData.meBuffer->getBufVA(0));
  MY_LOGD(
      "frame_AE(%d), rrz_crop_X(%d), rrz_crop_Y(%d), rrz_crop_Width(%d), "
      "rrz_crop_Height(%d), rrz_out_Width(%d), rrz_out_Height(%d)",
      gyroSetProcData.frame_AE, gyroSetProcData.rrz_crop_X,
      gyroSetProcData.rrz_crop_Y, gyroSetProcData.rrz_crop_Width,
      gyroSetProcData.rrz_crop_Height, gyroSetProcData.rrz_scale_Width,
      gyroSetProcData.rrz_scale_Height);
  // Get sensor data from SensorProvider
  getSensorData(gyroSetProcData);
  GyroEISStatistics currentEisResult;
  // EIS statistics
  for (MINT32 i = 0; i < EIS_WIN_NUM; i++) {
    currentEisResult.eis_data[4 * i + 0] = apLMVConfig->lmvData.i4LMV_X[i];
    currentEisResult.eis_data[4 * i + 1] = apLMVConfig->lmvData.i4LMV_Y[i];
    currentEisResult.eis_data[4 * i + 2] = apLMVConfig->lmvData.NewTrust_X[i];
    currentEisResult.eis_data[4 * i + 3] = apLMVConfig->lmvData.NewTrust_Y[i];
  }
  //====== GIS Algorithm ======
  if (1) {
    gyroSetProcData.val_LMV = mbLastCalibration;
    mbLastCalibration = MTRUE;
    gyroSetProcData.EIS_LMV = currentEisResult.eis_data;
    err = mMTKGyro->GyroFeatureCtrl(GYRO_FEATURE_SET_PROC_INFO,
                                    &gyroSetProcData, NULL);
    if (err != S_GYRO_OK) {
      MY_LOGE("GIS:GYRO_FEATURE_SET_PROC_INFO fail(0x%x)", err);
      err = EIS_RETURN_API_FAIL;
      return err;
    }
    err = mMTKGyro->GyroMain();
    if (err != S_GYRO_OK) {
      MY_LOGE("GIS:GyroMain fail(0x%x)", err);
      err = EIS_RETURN_API_FAIL;
      return err;
    }
  } else {
    mbLastCalibration = MFALSE;
    MY_LOGD("Bypass calibration");
  }
  GYRO_CAL_RESULT_INFO_STRUCT gyroCal;
  memset(&gyroCal, 0, sizeof(gyroCal));
  err = mMTKGyro->GyroFeatureCtrl(GYRO_FEATURE_GET_CAL_RESULT_INFO, NULL,
                                  &gyroCal);
  if (err != S_GYRO_OK) {
    MY_LOGE("GIS:GYRO_FEATURE_SET_PROC_INFO fail(0x%x)", err);
    err = EIS_RETURN_API_FAIL;
    return err;
  }
  {
    MY_LOGD("Cal:frame valid (%d) , %f    %f    %f    %f    %f    %f",
            gyroCal.dataValid, gyroCal.paramFinal[0], gyroCal.paramFinal[1],
            gyroCal.paramFinal[2], gyroCal.paramFinal[3], gyroCal.paramFinal[4],
            gyroCal.paramFinal[5]);
  }
  if (mChangedInCalibration > 0) {
    gyroCal.dataValid = 3;  // Means size is changed in the calibration
  }
  if (mChangedInCalibration == 1) {
    MY_LOGD("Cal:frame Initial W/H (%d/%d) , Current W/H    (%d/%d)",
            mGisInputW, mGisInputH, aWidth, aHeight);
  }
  if (gyroCal.dataValid == 0) {  // Calibration pass and write to the nvram
    m_pNVRAM_defParameter->gis_defParameter3[0] = gyroCal.paramFinal[0];
    m_pNVRAM_defParameter->gis_defParameter3[1] = gyroCal.paramFinal[1];
    m_pNVRAM_defParameter->gis_defParameter3[2] = gyroCal.paramFinal[2];
    m_pNVRAM_defParameter->gis_defParameter3[3] = gyroCal.paramFinal[3];
    m_pNVRAM_defParameter->gis_defParameter3[4] = gyroCal.paramFinal[4];
    m_pNVRAM_defParameter->gis_defParameter3[5] = gyroCal.paramFinal[5];
    mSensorInfo[mSensorIdx].mRecordParameter[0] = gyroCal.paramFinal[0];
    mSensorInfo[mSensorIdx].mRecordParameter[1] = gyroCal.paramFinal[1];
    mSensorInfo[mSensorIdx].mRecordParameter[2] = gyroCal.paramFinal[2];
    mSensorInfo[mSensorIdx].mRecordParameter[3] = gyroCal.paramFinal[3];
    mSensorInfo[mSensorIdx].mRecordParameter[4] = gyroCal.paramFinal[4];
    mSensorInfo[mSensorIdx].mRecordParameter[5] = gyroCal.paramFinal[5];
  } else if ((gyroCal.dataValid == 1) || (gyroCal.dataValid == 2) ||
             (gyroCal.dataValid == 4)) {
    // Calibration failed and only used in recording
    mSensorInfo[mSensorIdx].mRecordParameter[0] = gyroCal.paramFinal[0];
    mSensorInfo[mSensorIdx].mRecordParameter[1] = gyroCal.paramFinal[1];
    mSensorInfo[mSensorIdx].mRecordParameter[2] = gyroCal.paramFinal[2];
    mSensorInfo[mSensorIdx].mRecordParameter[3] = gyroCal.paramFinal[3];
    mSensorInfo[mSensorIdx].mRecordParameter[4] = gyroCal.paramFinal[4];
    mSensorInfo[mSensorIdx].mRecordParameter[5] = gyroCal.paramFinal[5];
  } else {
    mSensorInfo[mSensorIdx].mRecordParameter[0] =
        m_pNVRAM_defParameter->gis_defParameter3[0];
    mSensorInfo[mSensorIdx].mRecordParameter[1] =
        m_pNVRAM_defParameter->gis_defParameter3[1];
    mSensorInfo[mSensorIdx].mRecordParameter[2] =
        m_pNVRAM_defParameter->gis_defParameter3[2];
    mSensorInfo[mSensorIdx].mRecordParameter[3] =
        m_pNVRAM_defParameter->gis_defParameter3[3];
    mSensorInfo[mSensorIdx].mRecordParameter[4] =
        m_pNVRAM_defParameter->gis_defParameter3[4];
    mSensorInfo[mSensorIdx].mRecordParameter[5] =
        m_pNVRAM_defParameter->gis_defParameter3[5];
  }
  if (UNLIKELY(mEMEnabled == 1)) {
    if ((gyroCal.dataValid == 0) || (gyroCal.dataValid == 2) ||
        (gyroCal.dataValid == 5)) {
      if (mbEMSaveFlag == MFALSE) {
        err = mMTKGyro->GyroFeatureCtrl(
            GYRO_FEATURE_SAVE_EM_INFO,
            reinterpret_cast<MVOID*>(&mTsForAlgoDebug), NULL);
        if (err != S_GYRO_OK) {
          MY_LOGE("GyroFeatureCtrl(GYRO_FEATURE_SAVE_EM_INFO) fail(0x%x)", err);
        }
        mbEMSaveFlag = MTRUE;
      }
    }
  }
  if (UNLIKELY(mDebugDump >= 1)) {
    MY_LOGD("-");
  }
  return EIS_RETURN_NO_ERROR;
}
MVOID GisCalibrationImp::getSensorData(
    GYRO_SET_PROC_INFO_STRUCT& gyroSetProcData) {
  std::vector<NSCam::Utils::SensorData> sensorData;
  mGyroTimestamp.clear();
  mGyroData.clear();
  mpSensorProvider->getAllSensorData(NSCam::Utils::SENSOR_TYPE_GYRO,
                                     sensorData);
  for (MUINT32 i = 0; i < sensorData.size(); i++) {
    // place with ascending timestamp
    int index = (sensorData.front().timestamp < sensorData.back().timestamp)
                    ? i
                    : sensorData.size() - (i + 1);
    mGyroTimestamp.push_back(sensorData[index].timestamp);
    mGyroData.push_back(sensorData[index].gyro[0]);
    if (UNLIKELY(mGyroReverse)) {
      mGyroData.push_back(-sensorData[index].gyro[1]);
      mGyroData.push_back(-sensorData[index].gyro[2]);
    } else {
      mGyroData.push_back(sensorData[index].gyro[1]);
      mGyroData.push_back(sensorData[index].gyro[2]);
    }
  }
  if (UNLIKELY(mDebugDump >= 1)) {
    MY_LOGD("Gyro data num: %zu, video ts: %" PRIi64 " ", mGyroTimestamp.size(),
            gyroSetProcData.frame_t);
  }
  gyroSetProcData.gyro_num = mGyroTimestamp.size();
  gyroSetProcData.gyro_t_frame = &mGyroTimestamp[0];
  gyroSetProcData.gyro_xyz_frame = &mGyroData[0];
}

