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

#define LOG_TAG "mtkcam-interfaces/exif"
//
#include "mtkcam-interfaces/utils/exif/StdExif.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include <limits>
#include <vector>

#include "../common/Exif.h"
#include "../common/exif_errcode.h"
#include "../common/exif_type.h"
#include "../common/IBaseExif.h"
#include "mtkcam-core/custom/ExifFactory.h"
#include "mtkcam-interfaces/def/common.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/exif/IBaseCamExif.h"
#include "mtkcam-interfaces/utils/exif/IICCProfile.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
//
/**************************  Basic format for Marker **************************
 *  [ 0xFF+Marker Number(1 byte) ] + [ DataSize desciptor (2 bytes) ] + [ Data
 *(n bytes) ] DataSize desciptor should be (2+n). For example: FF E1 00 0C means
 *marker APP1(0xFFE1) has 0x000C(equal 12)bytes of data. But the data size '12'
 *includes "Data size" descriptor, it follows only 10 bytes of data after
 *0x000C. DEFAULT_DATA: Data content DEFAULT_SIZE: DataSize desciptor =
 *DEFAULT_DATA + 0x02
 **************************************************************************/
#define DEFAULT_DATA (0xFF7C)
#define DEFAULT_SIZE \
  (DEFAULT_DATA + 0x02)  // 0xFF7E: include "Data size" descriptor
#define APPN_SIZE \
  (DEFAULT_SIZE + 0x02)  // 0xFF80: should be 128-aligned after include 0xFFEn.
#define APPN_COUNT (4)

/*******************************************************************************
 *
 ********************************************************************************/
CAM_ULOG_DECLARE_MODULE_ID(MOD_EXIF);
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGMA("[%s] " fmt, __FUNCTION__, ##arg)
//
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

#ifndef PROPERTY_VALUE_MAX
#define PROPERTY_VALUE_MAX 92
#endif

/******************************************************************************
 *
 ******************************************************************************/
static auto getDebugExif() {
  static auto const inst = MAKE_DebugExif();
  return inst;
}

static auto getBufInfo_cam() {
  static auto const inst =
      ((NULL != getDebugExif())
           ? getDebugExif()->getBufInfo(DEBUG_EXIF_KEYID_CAM)
           : NULL);
  return inst;
}

/******************************************************************************
 *
 ******************************************************************************/
static MUINT32 mapMID(MUINT32 mid) {
  switch (mid) {
#define MY_MAP(id1, id2) \
  case id1:              \
    return id2

    MY_MAP(DEBUG_EXIF_MID_CAM_CMN, ID_CMN);
    MY_MAP(DEBUG_EXIF_MID_CAM_MF, ID_MF);
    MY_MAP(DEBUG_EXIF_MID_CAM_N3D, ID_N3D);
    MY_MAP(DEBUG_EXIF_MID_CAM_SENSOR, ID_SENSOR);
    MY_MAP(DEBUG_EXIF_MID_CAM_RESERVE1, ID_RESERVE1);
    MY_MAP(DEBUG_EXIF_MID_CAM_RESERVE2, ID_RESERVE2);
    MY_MAP(DEBUG_EXIF_MID_CAM_RESERVE3, ID_RESERVE3);

#undef MY_MAP
  }
  return ID_ERROR;
}

/*******************************************************************************
 *
 ********************************************************************************/
StdExif::StdExif()
    : mExifParam(),
      mpBaseExif(NULL)
      //
      ,
      mbEnableDbgExif(MFALSE),
      mApp1Size(0),
      mDbgAppnSize(0),
      mMaxThumbSize(0),
      mpOutputExifBuf(0)
      //
      ,
      mDbgInfo(),
      mMapModuleID(),
      mi4DbgModuleType(0),
      mpDebugIdMap(NULL),
      mICCIdx(0),
      mICCSize(0) {
  mLogLevel = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.log", 0);
  if (mLogLevel == 0) {
    mLogLevel = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.log.exif", 0);
  }
  MY_LOGI_IF(mLogLevel >= 1, "- this:%p", this);
}

/*******************************************************************************
 *
 ********************************************************************************/
StdExif::~StdExif() {
  MY_LOGI_IF(mLogLevel >= 1, "- this:%p", this);
}

/*******************************************************************************
 *
 ********************************************************************************/
MBOOL
StdExif::init(ExifParams const& rExifParams, MBOOL const enableDbgExif) {
  mExifParam = rExifParams;
  MY_LOGI(
      "mpExifParam(%p) ImageSize(%dx%d) FNumber(%d/%f) FocalLegth(%d/1000) "
      "AWBMode(%d) Strobe(%d) AEMeterMode(%d) AEExpBias(%d) Brightness(%d)",
      &mExifParam, mExifParam.u4ImageWidth, mExifParam.u4ImageHeight,
      mExifParam.u4FNumber, FNUMBER_PRECISION, mExifParam.u4FocalLength,
      mExifParam.u4AWBMode, mExifParam.u4FlashLightTimeus,
      mExifParam.u4AEMeterMode, mExifParam.i4AEExpBias,
      mExifParam.i4Brightness);
  MY_LOGI(
      "CapExposureTime(%ld) AEISOSpeed(%d) LightSource(%d) ExpProgram(%d) "
      "SceneCapType(%d) Orientation(%d) ZoomRatio(%d) Facing(%d) ICC(%d)",
      mExifParam.u4CapExposureTime, mExifParam.u4AEISOSpeed,
      mExifParam.u4LightSource, mExifParam.u4ExpProgram,
      mExifParam.u4SceneCapType, mExifParam.u4Orientation,
      mExifParam.u4ZoomRatio, mExifParam.u4Facing, mExifParam.u4ICCIdx);
  MY_LOGI(
      "GPS(%d), Altitude(%d), Latitude(%s), Longitude(%s), TimeStamp(%s), "
      "ProcessingMethod(%s)",
      mExifParam.u4GpsIsOn, mExifParam.u4GPSAltitude, mExifParam.uGPSLatitude,
      mExifParam.uGPSLongitude, mExifParam.uGPSTimeStamp,
      mExifParam.uGPSProcessingMethod);
  MY_LOGI("FlashFiringStatus(%d), FlashReturnDetect(%d), FlashMode(%d), "
          "FlashFunction(%d), FlashRedEye(%d)",
      mExifParam.u4FlashFiringStatus, mExifParam.u4FlashReturnDetect,
      mExifParam.u4FlashMode, mExifParam.u4FlashFunction,
      mExifParam.u4FlashRedEye);

  // DebugExif: reset debug information
  mDbgInfo.clear();
  mMapModuleID.clear();
  //
  // Exif Utilitis
  mpBaseExif = new ExifUtils();
  if (!(mpBaseExif->init(mExifParam.u4GpsIsOn))) {
    MY_LOGE("mpBaseExif->init() fail");
    return MFALSE;
  }
  //
  mpDebugIdMap = new ExifIdMap();
  //
  mbEnableDbgExif = enableDbgExif;
  // If no need SOI(FFD8), APP1 size needs to be minus 2 bytes
  mApp1Size = (rExifParams.bNeedSOI) ? mpBaseExif->exifApp1SizeGet()
                                     : mpBaseExif->exifApp1SizeGet() - 2;
  mDbgAppnSize = isEnableDbgExif() ? (APPN_SIZE * APPN_COUNT) : 0;
  mICCIdx = mExifParam.u4ICCIdx;  // sRGB
  mICCIdx = NSCam::Utils::Properties::property_get_int32(
      "jpeg.exif.icc.profile", mExifParam.u4ICCIdx);
  mICCSize =
      mICCIdx == EXIF_ICC_PROFILE_SRGB
          ? sizeof(NSCam::Exif::icc_profile_srgb) / sizeof(int8_t)
          : (mICCIdx == EXIF_ICC_PROFILE_DCI_P3
                 ? sizeof(NSCam::Exif::icc_profile_display_p3) / sizeof(int8_t)
                 : 0);
  MY_LOGD_IF(mLogLevel, "ICCIdx %" PRId32 " ICCSize %" PRId32, mICCIdx,
             mICCSize);
  //
  if (!getDebugExif()) {
    MY_LOGE("bad getDebugExif()");
    return MFALSE;
  }
  //
  if (!getBufInfo_cam()) {
    MY_LOGE("bad getBufInfo_cam()");
    return MFALSE;
  }
  //
  return MTRUE;
}

/*******************************************************************************
 *
 ********************************************************************************/
MBOOL
StdExif::uninit() {
  //
  for (MUINT32 idx = 0; idx < mDbgInfo.size(); idx++) {
    if (NULL != mDbgInfo[idx].puDbgBuf) {
      MY_LOGD_IF(mLogLevel >= 1, "idx %d", idx);
      delete[] mDbgInfo[idx].puDbgBuf;
      mDbgInfo[idx].puDbgBuf = NULL;
    }
  }

  //
  if (mpBaseExif != NULL) {
    if (!(mpBaseExif->uninit())) {
      MY_LOGE("mpBaseExif->uninit() fail");
    }
    delete mpBaseExif;
    mpBaseExif = NULL;
  }
  //
  if (mpDebugIdMap != NULL) {
    delete mpDebugIdMap;
    mpDebugIdMap = NULL;
  }
  //
  return MTRUE;
}

/*******************************************************************************
 *
 ********************************************************************************/
MBOOL
StdExif::reset(ExifParams const& rExifParams, MBOOL const enableDbgExif) {
  uninit();
  init(rExifParams, enableDbgExif);

  return MTRUE;
}

/*******************************************************************************
 *
 ********************************************************************************/
size_t StdExif::getHeaderSize() const {
  size_t size =
      getStdExifSize() + getThumbnailSize() + getDbgExifSize() + getAPP2Size();
  MY_LOGI_IF(
      mLogLevel >= 1,
      "header size(%zu) thumbSize(%zu) getDbgExifSize(%zu) getAPP2Size(%zu)",
      size, getThumbnailSize(), getDbgExifSize(), getAPP2Size());
  return size;
}

/*******************************************************************************
 *
 ********************************************************************************/
void StdExif::setMaxThumbnail(size_t const thumbnailSize) {
  mMaxThumbSize = thumbnailSize;
}

/*******************************************************************************
 *
 ********************************************************************************/
void StdExif::updateStdExif(exifAPP1Info_s* exifApp1Info) {
  ::memset(exifApp1Info, 0, sizeof(exifAPP1Info_s));

  /*********************************************************************************
                                         GPS
  **********************************************************************************/
  if (mExifParam.u4GpsIsOn == 1) {
    float latitude = atof(reinterpret_cast<char*>(mExifParam.uGPSLatitude));
    float longitude = atof(reinterpret_cast<char*>(mExifParam.uGPSLongitude));
    MINT64 timestamp = atol(reinterpret_cast<char*>(mExifParam.uGPSTimeStamp));
    char const* pgpsProcessingMethod =
        reinterpret_cast<char*>(mExifParam.uGPSProcessingMethod);
    //
    // Set GPS Info
    if (latitude >= 0) {
      strncpy(reinterpret_cast<char*>(exifApp1Info->gpsLatitudeRef), "N",
              sizeof(exifApp1Info->gpsLatitudeRef) / sizeof(char));
    } else {
      strncpy(reinterpret_cast<char*>(exifApp1Info->gpsLatitudeRef), "S",
              sizeof(exifApp1Info->gpsLatitudeRef) / sizeof(char));
      latitude *= -1;  // make it positive
    }
    if (longitude >= 0) {
      strncpy(reinterpret_cast<char*>(exifApp1Info->gpsLongitudeRef), "E",
              sizeof(exifApp1Info->gpsLongitudeRef) / sizeof(char));
    } else {
      strncpy(reinterpret_cast<char*>(exifApp1Info->gpsLongitudeRef), "W",
              sizeof(exifApp1Info->gpsLongitudeRef) / sizeof(char));
      longitude *= -1;  // make it positive
    }
    exifApp1Info->gpsIsOn = 1;
    // Altitude
    exifApp1Info->gpsAltitude[0] = mExifParam.u4GPSAltitude;
    exifApp1Info->gpsAltitude[1] = 1;
    // Latitude
    exifApp1Info->gpsLatitude[0] = static_cast<int>(latitude);
    exifApp1Info->gpsLatitude[1] = 1;
    latitude -= exifApp1Info->gpsLatitude[0];
    latitude *= 60;
    exifApp1Info->gpsLatitude[2] = static_cast<int>(latitude);
    exifApp1Info->gpsLatitude[3] = 1;
    latitude -= exifApp1Info->gpsLatitude[2];
    latitude *= 60;
    latitude *= 10000;
    exifApp1Info->gpsLatitude[4] = static_cast<int>(latitude);
    exifApp1Info->gpsLatitude[5] = 10000;
    // Longtitude
    exifApp1Info->gpsLongitude[0] = static_cast<int>(longitude);
    exifApp1Info->gpsLongitude[1] = 1;
    longitude -= exifApp1Info->gpsLongitude[0];
    longitude *= 60;
    exifApp1Info->gpsLongitude[2] = static_cast<int>(longitude);
    exifApp1Info->gpsLongitude[3] = 1;
    longitude -= exifApp1Info->gpsLongitude[2];
    longitude *= 60;
    longitude *= 10000;
    exifApp1Info->gpsLongitude[4] = static_cast<int>(longitude);
    exifApp1Info->gpsLongitude[5] = 10000;

    // Timestamp
    if (timestamp >= 0) {
      time_t tim = (time_t)timestamp;
      struct tm gps_tm;
      struct tm* ptime = gmtime_r(&tim, &gps_tm);
      if (ptime != NULL) {
        exifApp1Info->gpsTimeStamp[0] = gps_tm.tm_hour;
        exifApp1Info->gpsTimeStamp[1] = 1;
        exifApp1Info->gpsTimeStamp[2] = gps_tm.tm_min;
        exifApp1Info->gpsTimeStamp[3] = 1;
        exifApp1Info->gpsTimeStamp[4] = gps_tm.tm_sec;
        exifApp1Info->gpsTimeStamp[5] = 1;
        if (0 > snprintf(reinterpret_cast<char*>(exifApp1Info->gpsDateStamp),
                         sizeof(exifApp1Info->gpsDateStamp), "%04d:%02d:%02d",
                         gps_tm.tm_year + 1900, gps_tm.tm_mon + 1,
                         gps_tm.tm_mday)) {
          MY_LOGW("snprintf failed");
        }
      } else {
        MY_LOGD("gmtime might not be implemented");
      }
    } else {
      MY_LOGE("wrong timestamp(%lld)", timestamp);
    }
    // ProcessingMethod
    const char exifAsciiPrefix[] = {0x41, 0x53, 0x43, 0x49,
                                    0x49, 0x0,  0x0,  0x0};  // ASCII
    int len1, len2, maxLen;
    len1 = sizeof(exifAsciiPrefix);
    memcpy(exifApp1Info->gpsProcessingMethod, exifAsciiPrefix, len1);
    maxLen = sizeof(exifApp1Info->gpsProcessingMethod) - len1;
    len2 = strlen(pgpsProcessingMethod);
    if (len2 > maxLen) {
      len2 = maxLen;
    }
    memcpy(&exifApp1Info->gpsProcessingMethod[len1], pgpsProcessingMethod,
           len2);
  }

  /*********************************************************************************
                                         common
  **********************************************************************************/
  // software information
  memset(exifApp1Info->strSoftware, 0, 32);
  char _strSoftware[] = "MediaTek Camera Application";
  strncpy(reinterpret_cast<char*>(exifApp1Info->strSoftware),
          "MediaTek Camera Application", sizeof(_strSoftware) / sizeof(char));

  // get datetime
  // [SubsecTime]
  // convert microsecond to second
  // if microsecond is not full 6 digits, it will be filled with "0" from head
  struct tm tm;
  struct timeval tv;
  gettimeofday(&tv, NULL);
  auto err = localtime_r(&tv.tv_sec, &tm);
  if (err != NULL) {
    size_t stret = strftime(reinterpret_cast<char*>(exifApp1Info->strDateTime),
             sizeof(exifApp1Info->strDateTime), "%Y:%m:%d %H:%M:%S", &tm);
    if (stret == 0) {
      MY_LOGE("strftime failed!");
    }
    int snpret = 0;
    snpret = snprintf(reinterpret_cast<char*>(exifApp1Info->strSubSecTime),
             sizeof(exifApp1Info->strSubSecTime), "%06ld\n", tv.tv_usec);
    if (snpret < 0) {
      MY_LOGE("snprintf failed!");
    }
    MY_LOGI("strDateTime(%s), strSubSecTime(%s)", exifApp1Info->strDateTime,
            exifApp1Info->strSubSecTime);
  }

  // [digital zoom ratio]
  exifApp1Info->digitalZoomRatio[0] = (unsigned int)mExifParam.u4ZoomRatio;
  exifApp1Info->digitalZoomRatio[1] = 100;
  // [orientation]
  exifApp1Info->orientation = (MUINT16)determineExifOrientation(
      mExifParam.u4Orientation, mExifParam.u4Facing);

  /*********************************************************************************
                                         3A
  **********************************************************************************/
  // [f number]
  exifApp1Info->fnumber[0] = (unsigned int)mExifParam.u4FNumber;
  exifApp1Info->fnumber[1] = FNUMBER_PRECISION;

  // [max aperture value]
  // max aperture value = 2 log2(f number)
  double apertureValue =
      2.0 * log(mExifParam.u4FNumber / FNUMBER_PRECISION) / log(2.0);
  exifApp1Info->maxApertureValue[0] =
      static_cast<unsigned int>(apertureValue * 100);
  exifApp1Info->maxApertureValue[1] = 100;

  // [focal length]
  exifApp1Info->focalLength[0] = (unsigned int)mExifParam.u4FocalLength;
  exifApp1Info->focalLength[1] = 1000;

  // [35mm focal length]
  exifApp1Info->focalLength35mm = (MUINT16)mExifParam.u4FocalLength35mm;

  // [iso speed]
  // For super high ISO case(>65535), the isoSpeedRatings will be equal to
  // 65535 due to its SHORT type. Therefore, we record real ISO value in
  // another variable isoSpeed, which is also EXIF_TAG_RECOMMENDEDEXPOSUREINDEX
  // isoType indicates the tag we use for recording real ISO value, and we use
  // EXIF_TAG_RECOMMENDEDEXPOSUREINDEX here which isoType = 2
  // isoType: 1 = StandardOutputSensitivity, 2 = RecommendedExposureIndex,
  // 3 = ISOSpeed
  if (mExifParam.u4AEISOSpeed > 65535) {
    exifApp1Info->isoSpeedRatings = 65535;
    exifApp1Info->isoType = 2;
    exifApp1Info->isoSpeed = (unsigned int)mExifParam.u4AEISOSpeed;
  } else {
    exifApp1Info->isoSpeedRatings = (MUINT16)mExifParam.u4AEISOSpeed;
    exifApp1Info->isoType = 3;
  }

  // [exposure time]
  // [shutter speed value]
  // shutterspeedvalue = -log2(exp time(s))
  if (mExifParam.u4CapExposureTime == 0) {
    // YUV sensor
    exifApp1Info->exposureTime[0] = 0;
    exifApp1Info->exposureTime[1] = 0;
    exifApp1Info->shutterSpeed[0] = 0;
    exifApp1Info->shutterSpeed[1] = 0;
  } else {
    // RAW sensor
    int i = 0;
    while (mExifParam.u4CapExposureTime >
           std::numeric_limits<unsigned int>::max()) {
      mExifParam.u4CapExposureTime /= 10;
      i++;
    }
    exifApp1Info->exposureTime[0] = mExifParam.u4CapExposureTime;
    exifApp1Info->exposureTime[1] = (1000000000 / pow(10, i));
    //
    double shutterSpeedValue =
        log((1000000000 / pow(10, i)) / mExifParam.u4CapExposureTime) / log(2);
    exifApp1Info->shutterSpeed[0] =
        static_cast<unsigned int>(shutterSpeedValue * 1000);
    exifApp1Info->shutterSpeed[1] = 1000;
  }

  // [flashlight]
  // bit coding of the exif flash tag
  //         |6|5|4|3|2|1|0|
  //
  // use 0~6 bit determine the flash value
  // 0: indicates the flash firing status(on, off)
  // 1,2: indicates the flash return status
  // 3,4: indicates the flash mode(auto, compulsory)
  // 5: indicates the flash function
  // 6: indicates the red eye mode
  exifApp1Info->flash =
     (mExifParam.u4FlashFiringStatus << FLASH_FIRING_STATUS_SHIFT |
      mExifParam.u4FlashReturnDetect << FLASH_RETURN_DETECT_SHIFT |
      mExifParam.u4FlashMode << FLASH_MODE_SHIFT |
      mExifParam.u4FlashFunction << FLASH_SUPPORT_SHIFT |
      mExifParam.u4FlashRedEye << FLASH_REDEYE_SHIFT);

  // [white balance mode]
  exifApp1Info->whiteBalanceMode = mExifParam.u4AWBMode;

  // [light source]
  exifApp1Info->lightSource = mExifParam.u4LightSource;

  // [metering mode]
  exifApp1Info->meteringMode = mExifParam.u4AEMeterMode;

  // [exposure program] , [scene mode]
  exifApp1Info->exposureProgram = mExifParam.u4ExpProgram;
  exifApp1Info->sceneCaptureType = mExifParam.u4SceneCapType;

  // [Ev offset]
  exifApp1Info->exposureBiasValue[0] = mExifParam.i4AEExpBias;
  exifApp1Info->exposureBiasValue[1] = 100;

  // [ColorSpace]
  // only 2 defination, 1: sRGB 0xffff: Uncalibrated
  exifApp1Info->colorSpace =
      mExifParam.u4ICCIdx == EXIF_ICC_PROFILE_SRGB ? 1 : 0xffff;

  // [Brightness value]
  exifApp1Info->brightness[0] = mExifParam.i4Brightness;
  exifApp1Info->brightness[1] = 10;

  /*********************************************************************************
                                         update customized exif
  **********************************************************************************/
  {
    char make[PROPERTY_VALUE_MAX] = {'\0'};
    char model[PROPERTY_VALUE_MAX] = {'\0'};
    NSCam::Utils::Properties::property_get("ro.product.manufacturer", make,
                                           "0");
    if (!NSCam::Utils::Properties::property_get("persist.oem.product.model",
                                           model, NULL)) {
      NSCam::Utils::Properties::property_get("ro.product.model", model, "0");
    }
    MY_LOGI("property: make(%s), model(%s)", make, model);
    // [Make]
    if (::strcmp(make, "0") != 0) {
      ::memset(exifApp1Info->strMake, 0, 32);
      ::strncpy(reinterpret_cast<char*>(exifApp1Info->strMake),
                (const char*)make, 31);
    }
    // [Model]
    if (::strcmp(model, "0") != 0) {
      ::memset(exifApp1Info->strModel, 0, 32);
      ::strncpy(reinterpret_cast<char*>(exifApp1Info->strModel),
                (const char*)model, 31);
    }
  }

  /*********************************************************************************
                                         MISC
  **********************************************************************************/
  // [flashPixVer]
  memcpy(exifApp1Info->strFlashPixVer, "0100 ", 5);
  // [exposure mode]
  exifApp1Info->exposureMode = 0;  // 0 means Auto exposure
}

/*******************************************************************************
 *
 ********************************************************************************/
void StdExif::updateDbgExif() {
  MUINT32 u4AppnCAM = 5;
  MUINT32 u4AppnAAA = 6;
  MUINT32 u4AppnISP = 7;
  MUINT32 u4AppnSHAD_TBL = 8;
  MUINT8* pDst = reinterpret_cast<MUINT8*>(getBufAddr()) + getAPP2Size() +
                 getStdExifSize() + getThumbnailSize();

  //// CAM debug info
  appendCamDebugInfo(u4AppnCAM, &pDst);

  //// AAA debug info
  appendDebugInfo(ID_AAA, u4AppnAAA, &pDst);

  //// ISP debug info
  appendDebugInfo(ID_ISP, u4AppnISP, &pDst);

  //// SHAD_ARRAY debug info
  appendDebugInfo(ID_SHAD_TABLE, u4AppnSHAD_TBL, &pDst);
}

/*******************************************************************************
 *
 ********************************************************************************/
StdExif::Status StdExif::make(MUINTPTR const outputExifBuf,
                              size_t& rOutputExifSize,
                              MBOOL enableSOI) {
  int ret = EXIF_NO_ERROR;
  mpOutputExifBuf = outputExifBuf;
  // set 0 first for error return
  rOutputExifSize = 0;
  MY_LOGI("out buffer(%#" PRIxPTR ")", getBufAddr());

  unsigned int u4OutputExifSize = 0;
  exifAPP1Info_s exifApp1Info;
  exifImageInfo_s exifImgInfo;

  //  (1) Fill exifApp1Info
  updateStdExif(&exifApp1Info);

  //  (2) Fill exifImgInfo
  ::memset(&exifImgInfo, 0, sizeof(exifImageInfo_t));
  exifImgInfo.bufAddr = getBufAddr();
  exifImgInfo.mainWidth = mExifParam.u4ImageWidth;
  exifImgInfo.mainHeight = mExifParam.u4ImageHeight;
  exifImgInfo.thumbSize = getThumbnailSize();

  ret = mpBaseExif->exifApp1Make(&exifImgInfo, &exifApp1Info, &u4OutputExifSize,
                                 enableSOI);
  rOutputExifSize = (size_t)u4OutputExifSize;

  //  (4) Append App2
  int app2 = 2;
  unsigned int app2ReturnSize = 0;
  int size = mICCSize;  // Data(n bytes)
  unsigned char* pAddr =
      (unsigned char*)getBufAddr() + getStdExifSize() + getThumbnailSize();
  MY_LOGD_IF(mLogLevel, "offset %zu buf %p ",
             getStdExifSize() + getThumbnailSize(), static_cast<void*>(pAddr));
  if (mICCIdx == EXIF_ICC_PROFILE_SRGB) {
    ret = mpBaseExif->exifAppnMake(
        app2, pAddr, (unsigned char*)&NSCam::Exif::icc_profile_srgb, size,
        &app2ReturnSize, 0);
  } else if (mICCIdx == EXIF_ICC_PROFILE_DCI_P3) {
    ret = mpBaseExif->exifAppnMake(
        app2, pAddr, (unsigned char*)&NSCam::Exif::icc_profile_display_p3, size,
        &app2ReturnSize, 0);
  } else {
    MY_LOGE("not support ICC profile %d", mICCIdx);
  }
  // return app2ReturnSize is mICCSize + 2 +2 (Data(n bytes) + Data size(2
  // bytes) + Data tag(2 bytes)) (3) Append debug exif
  if (isEnableDbgExif()) {
    updateDbgExif();
  }

  if (ret != EXIF_NO_ERROR) {
    return Status::UNKNOWN_ERROR;
  }
  return Status::OK;
}

/*******************************************************************************
 *
 ********************************************************************************/
MINT32
StdExif::determineExifOrientation(MUINT32 const u4DeviceOrientation,
                                  MBOOL const bIsFacing,
                                  MBOOL const bIsFacingFlip) {
  MINT32 result = -1;

  if (bIsFacing && bIsFacingFlip) {
    //  Front Camera with Flip
    switch (u4DeviceOrientation) {
      case 0:
        result = 1;
        break;
      case 90:
        result = 8;
        break;
      case 180:
        result = 3;
        break;
      case 270:
        result = 6;
        break;
      default:
        result = 0;
        break;
    }
  } else {  //  Rear Camera or Front Camera without Flip
    switch (u4DeviceOrientation) {
      case 0:
        result = 1;
        break;
      case 90:
        result = 6;
        break;
      case 180:
        result = 3;
        break;
      case 270:
        result = 8;
        break;
      default:
        result = 0;
        break;
    }
  }

  return result;
}

/******************************************************************************
 *
 ******************************************************************************/
static inline void setDebugTag(void* buffer,
                               MUINT32 module_id,
                               MINT32 fieldID,
                               MINT32 fieldValue) {
  debug_exif_field* tag = reinterpret_cast<debug_exif_field*>(buffer);
  tag[fieldID].u4FieldID = DBGEXIF_TAG(module_id, fieldID, 0);
  tag[fieldID].u4FieldValue = fieldValue;
}

/******************************************************************************
 *
 ******************************************************************************/
void StdExif::setCamCommonDebugInfo() {
  auto it = getBufInfo_cam()->body_layout.find(DEBUG_EXIF_MID_CAM_CMN);
  if (it == getBufInfo_cam()->body_layout.end()) {
    MY_LOGE("cannot find the layout: DEBUG_EXIF_MID_CAM_CMN");
    return;
  }
  auto const& info = it->second;
  //
  std::vector<MUINT8> buffer(info.size, 0);
  MUINT32 u4ID = 0;
  MBOOL ret = MTRUE;

  switch (info.version) {
    case 0: {
      // Cam Debug Version
      setDebugTag(buffer.data(), info.module_id,
                  dbg_cam_common_param_0::CMN_TAG_VERSION, info.version);

      // Shot mode
      //        setDebugTag(buffer.data(), info.module_id,
      //        dbg_cam_common_param_0::CMN_TAG_SHOT_MODE,
      //        mCamDbgParam.u4ShotMode);

      // Camera mode: Normal, Engineer
      //        setDebugTag(buffer.data(), info.module_id,
      //        dbg_cam_common_param_0::CMN_TAG_CAM_MODE,
      //        mCamDbgParam.u4CamMode);
    } break;

    default: {
      MY_LOGE("unsupported camera common version:%d", info.version);
    } break;
  }

  ret = sendCommand(CMD_REGISTER, DEBUG_EXIF_MID_CAM_CMN,
                    reinterpret_cast<MUINTPTR>(&u4ID));
  if (!ret) {
    MY_LOGE("ERROR: CMD_REGISTER");
  }

  ret = sendCommand(CMD_SET_DBG_EXIF, u4ID, (MUINTPTR)buffer.data(),
                    buffer.size());
  if (!ret) {
    MY_LOGE("ERROR: ID_CMN");
  }
}

/*******************************************************************************
 *
 ********************************************************************************/
MBOOL
StdExif::getCamDebugInfo(MUINT8* const pDbgInfo,
                         MUINT32 const rDbgSize,
                         MINT32 const dbgModuleID) {
  MUINT8* pDbgModuleInfo = NULL;
  MUINT32 dbgModuleSize = 0;
  if (mi4DbgModuleType & dbgModuleID) {
    MUINT32 moduleIndex = mMapModuleID.at(dbgModuleID);
    //
    MY_LOGD_IF(mLogLevel, "Get: ID_%s(0x%04x), Size(%d), Addr(%p)",
               mpDebugIdMap->stringFor(dbgModuleID).c_str(), dbgModuleID,
               mDbgInfo[moduleIndex].u4BufSize, mDbgInfo[moduleIndex].puDbgBuf);
    //
    pDbgModuleInfo = mDbgInfo[moduleIndex].puDbgBuf;
    dbgModuleSize = mDbgInfo[moduleIndex].u4BufSize;
    //
  } else {
    //        MY_LOGW("ID_%s(0x%04x) did not exist.",
    //        mpDebugIdMap->stringFor(dbgModuleID).string(), dbgModuleID);
    return MFALSE;
  }
  //
  if (dbgModuleSize > rDbgSize) {
    MY_LOGE("ID_%s(0x%04x) ERROR size! (%d)>(%d)",
            mpDebugIdMap->stringFor(dbgModuleID).c_str(), dbgModuleID,
            dbgModuleSize, rDbgSize);
    return MFALSE;
  } else {
    memcpy(pDbgInfo, pDbgModuleInfo, rDbgSize);
  }
  //
  return MTRUE;
}

/*******************************************************************************
 *
 ********************************************************************************/
MBOOL
StdExif::appendCamDebugInfo(
    MUINT32 const dbgAppn,     //  [I] APPn for CAM module
    MUINT8** const ppuAppnBuf  //  [O] Pointer to APPn Buffer
) {
  MBOOL ret = MFALSE;

  //// CAM debug info: Common, MF, N3D, Sensor, Reserve
  {
    auto pBufInfo = getBufInfo_cam();
    if (pBufInfo == NULL) {
      MY_LOGE("Cannot get debug info!");
      return ret;
    }
    std::vector<MUINT8> aBuffer_cam(pBufInfo->header_size + pBufInfo->body_size,
                                    0);
    if (pBufInfo->header_context) {
      ::memcpy(aBuffer_cam.data(), pBufInfo->header_context,
               pBufInfo->header_size);
    } else {
      MY_LOGE("bad header_context: DEBUG_EXIF_KEYID_CAM");
      return MFALSE;
    }

    for (auto const& i : pBufInfo->body_layout) {
      auto const& v = i.second;
      getCamDebugInfo((aBuffer_cam.data() + v.offset), v.size,
                      mapMID(v.module_id));
    }
    //
    MUINT32 app5ReturnSize = 0;
    MUINT8* pDbgCamInfo = reinterpret_cast<MUINT8*>(aBuffer_cam.data());
    MUINT32 dbgCamSize = aBuffer_cam.size();
    //
    if (pDbgCamInfo && ((dbgCamSize >= 0) && (dbgCamSize <= DEFAULT_SIZE))) {
      mpBaseExif->exifAppnMake(dbgAppn, *ppuAppnBuf, pDbgCamInfo, dbgCamSize,
                               &app5ReturnSize, DEFAULT_SIZE);
      MY_LOGD_IF(mLogLevel > 1,
                 "addr: %p dbgCamSize: %d app5ReturnSize: %d DEFAULT_SIZE: %d",
                 *ppuAppnBuf, dbgCamSize, app5ReturnSize, DEFAULT_SIZE);
      //
      *ppuAppnBuf += app5ReturnSize;
    } else {
      MY_LOGE("dbgCamSize(%d) < 0", dbgCamSize);
      goto lbExit;
    }
  }

  ret = MTRUE;

lbExit:
  return ret;
}

/*******************************************************************************
 *
 ********************************************************************************/
MBOOL
StdExif::appendDebugInfo(
    MINT32 const dbgModuleID,  //  [I] debug module ID
    MINT32 const dbgAppn,      //  [I] APPn
    MUINT8** const ppuAppnBuf  //  [O] Pointer to APPn Buffer
) {
  MBOOL ret = MTRUE;
  MUINT32 appnReturnSize = 0;

  if (mi4DbgModuleType & dbgModuleID) {
    MUINT32 dbgModuleIndex = mMapModuleID.at(dbgModuleID);
    //
    MY_LOGD_IF(mLogLevel > 1,
               "Get: ID_%s(0x%04x), Index(%d), Size(%d), Addr(%p), APP%d",
               mpDebugIdMap->stringFor(dbgModuleID).c_str(), dbgModuleID,
               dbgModuleIndex, mDbgInfo[dbgModuleIndex].u4BufSize,
               mDbgInfo[dbgModuleIndex].puDbgBuf, dbgAppn);
    //
    MUINT8* pDbgModuleInfo = mDbgInfo[dbgModuleIndex].puDbgBuf;
    MUINT32 dbgModuleSize = mDbgInfo[dbgModuleIndex].u4BufSize;
    //
    if ((dbgModuleSize >= 0) && (dbgModuleSize <= DEFAULT_SIZE)) {
      mpBaseExif->exifAppnMake(dbgAppn, *ppuAppnBuf, pDbgModuleInfo,
                               dbgModuleSize, &appnReturnSize, DEFAULT_SIZE);
      MY_LOGD_IF(mLogLevel > 1,
                 "addr: %p dbgCamSize: %d appnReturnSize: %d DEFAULT_SIZE: %d",
                 *ppuAppnBuf, dbgModuleSize, appnReturnSize, DEFAULT_SIZE);
      //
      *ppuAppnBuf += appnReturnSize;
    } else {
      MY_LOGW("dbgModuleSize(%d)", dbgModuleSize);
      ret = MFALSE;
    }
  } else {
    //        MY_LOGW("ID_%s(0x%04x) did not exist",
    //        mpDebugIdMap->stringFor(dbgModuleID).string(), dbgModuleID);
    MUINT8* pDbgModuleInfo = new MUINT8[DEFAULT_DATA];
    ::memset(pDbgModuleInfo, 1, sizeof(MUINT8) * DEFAULT_DATA);
    mpBaseExif->exifAppnMake(dbgAppn, *ppuAppnBuf, pDbgModuleInfo, DEFAULT_DATA,
                             &appnReturnSize, DEFAULT_SIZE);
    *ppuAppnBuf += appnReturnSize;
    delete[] pDbgModuleInfo;
    ret = MFALSE;
  }

  return ret;
}

/*******************************************************************************
 *
 ********************************************************************************/
MBOOL
StdExif::sendCommand(MINT32 cmd, MINT32 parg1, MUINTPTR parg2, MINT32 parg3) {
  MBOOL ret = MTRUE;

  // 1.Special command
  // MY_LOGI("[sendCommand] cmd: 0x%x \n", cmd);
  switch (cmd) {
    case CMD_REGISTER: {
      MUINT32 registerName = (MUINT32)parg1;
      //
      //  Is module ID (MID) ?
      auto mid = mapMID(registerName);
      if (ID_ERROR != mid) {
        *reinterpret_cast<MINT32*>(parg2) = mid;
        return MTRUE;
      }
      //
      //  Is key ID (KID) ?
      switch (registerName) {
        case DEBUG_EXIF_KEYID_ISP:
          *reinterpret_cast<MINT32*>(parg2) = ID_ISP;
          return MTRUE;
        case DEBUG_EXIF_KEYID_SHAD_TABLE:
          *reinterpret_cast<MINT32*>(parg2) = ID_SHAD_TABLE;
          return MTRUE;
        default:
          break;
      }
      switch (0xFFFFFF00 & registerName) {
        case (0xFFFFFF00 & DEBUG_EXIF_KEYID_AAA):
          *reinterpret_cast<MINT32*>(parg2) = ID_AAA;
          return MTRUE;
        default:
          break;
      }
      //
      *reinterpret_cast<MINT32*>(parg2) = ID_ERROR;
      MY_LOGE("registerID: 0x%x", registerName);
      ret = MFALSE;
    } break;
    case CMD_SET_DBG_EXIF: {
      MUINT32 u4ID = (MUINT32)parg1;
      MUINTPTR u4Addr = (MUINTPTR)parg2;
      MUINT32 u4Size = (MUINT32)parg3;
      //
      if (mi4DbgModuleType & u4ID) {
        MY_LOGW("ID_%s(0x%04x) already exists",
                mpDebugIdMap->stringFor(u4ID).c_str(), u4ID);
        ret = MFALSE;
      } else {
        if (u4ID != ID_ERROR) {
          //
          DbgInfo tmpDbgInfo;
          tmpDbgInfo.u4BufSize = u4Size;
          tmpDbgInfo.puDbgBuf = new MUINT8[u4Size];
          if (tmpDbgInfo.puDbgBuf != nullptr) {
            memset(tmpDbgInfo.puDbgBuf, 0, u4Size);
            memcpy(tmpDbgInfo.puDbgBuf, reinterpret_cast<void*>(u4Addr),
                   u4Size);
            //
            mMapModuleID.emplace(u4ID, mDbgInfo.size());
            mDbgInfo.push_back(tmpDbgInfo);
            mi4DbgModuleType |= u4ID;
            //
            MY_LOGI("Set: ID_%s(0x%04x), Size(%d), Addr(%p)",
                    mpDebugIdMap->stringFor(u4ID).c_str(), u4ID,
                    tmpDbgInfo.u4BufSize, tmpDbgInfo.puDbgBuf);
          } else {
            MY_LOGE("Allocate DbgBuf failed");
          }
        } else {
          MY_LOGE("ID_ERROR");
          ret = MFALSE;
        }
      }
    } break;
    default:
      MY_LOGE("unsupport cmd: 0x%x", cmd);
      ret = MFALSE;
      break;
  }
  //
  return ret;
}
