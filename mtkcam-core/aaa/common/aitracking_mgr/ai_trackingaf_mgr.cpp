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

#include <include/ai_trackingaf_mgr.h>

#include <sys/system_properties.h>
#include <android/log.h>
#include <utils/Trace.h>
#include <algorithm>

#include "parameters/param_selector.h"

#define OTMGR_VERSION 22253001
#define TOSTRING_(str) #str
#define TOSTRING(str) TOSTRING_(str)

#define LOG_TAG "OTMgr"
#include "./ai_trackingaf_log.h"

std::mutex g_mutexOThal;
char g_debugInputRawPath[PROP_VALUE_MAX] = {};
int g_debugInputRawRot = -1;

bool readRaw(const char* path,
  uint8_t *pBuf, int nLen) {
  if (path == nullptr)
    return false;
  FILE *pFile = nullptr;
  do {
    pFile = fopen(path, "rb");
    if (pFile == nullptr) {
      LOGE("Can not read file [%s]", path);
      break;
    }

    if (fseek(pFile, 0L, SEEK_END) != 0) {
      LOGE("Can not seek file");
      break;
    }
    int32_t size = static_cast<int32_t>(ftell(pFile));
    if (size != nLen) {
      LOGE("size is not matched %d != %d",
        size, nLen);
      break;
    }
    rewind(pFile);

    bool res = true;
    if (nLen && pBuf != nullptr) {
      res &= fread(pBuf, sizeof(uint8_t), nLen, pFile) == nLen;
    }

    if (fclose(pFile) != 0) {
      LOGE("fclose failed. (0)");
      pFile = nullptr;
      break;
    }
    pFile = nullptr;

    return res;
  } while (false);

  if (pFile != nullptr) {
    if (fclose(pFile) != 0) {
      LOGE("fclose failed. (1)");
    }
    pFile = nullptr;
  }
  return false;
}

TrackingAFMgr::TrackingAFMgr() {
  char value[PROP_VALUE_MAX];
  if (__system_property_get(
    "vendor.debug.camera.aitrackingaf.mgr.debug", value) > 0) {
    mDebugLog = atoi(value) != 0;
    LOGD("set (mDebugLog %d)", mDebugLog);
  }

  gResultInfod.i4AvailableNum = 0;
  gResultInfod.u8image_timestamp = 0;
  memset(&gResultInfod.sTargetBBox, 0, sizeof(gResultInfod.sTargetBBox));
  memset(&gResultInfod.sCandiBBox, 0, sizeof(gResultInfod.sCandiBBox));
  memset(&gResultInfo, 0, sizeof(gResultInfo));
}

TrackingAFMgr::~TrackingAFMgr() {
  if (mpAIOTProc) {
    LOGD("TrackingAFMgr deconstruct +");
    g_mutexOThal.lock();

    mpAIOTProc->ObjectTrackingReset();
    OThal::destroyInstance(mpAIOTProc);

    mpAIOTProc = nullptr;
    g_mutexOThal.unlock();
    LOGD("TrackingAFMgr deconstruct -");
  }
  if (mKeptImageBuffer) {
      delete []mKeptImageBuffer;
      mKeptImageBuffer = nullptr;
  }
  mStartTracking = false;
  mTouchTriggerHint = false;
  mAFTrigger = false;
}

bool TrackingAFMgr::process(const TrackingAFImage& trackingImage,
                             TrackingAFResult& result) {
  LOGD_IF(mDebugLog, "TrackingAFMgr process +");
  bool ret = true;
  TrackingAFImage tImage = trackingImage;
  DetectResult detectResult;

  init(tImage);

  if (g_debugInputRawPath[0] != 0) {
    tImage.mAddr[0] = mKeptImage.mAddr[0];
    tImage.mAddr[1] = mKeptImage.mAddr[1];
    tImage.mAddr[2] = mKeptImage.mAddr[2];
    if (g_debugInputRawRot == 0 || g_debugInputRawRot == 90 ||
        g_debugInputRawRot == 180 || g_debugInputRawRot == 270)
      tImage.mSensorRotate = g_debugInputRawRot;
  }

  ret = processObjectDetection(tImage, detectResult);
  if (detectResult.mNeedKeepImg) {
    keepTrackingImage(tImage);
  } else if (detectResult.mNeedReplaceImg && mKeptImage.mAddr[0] != nullptr) {
    tImage = mKeptImage;
  }

  if (detectResult.mErrorCode == S_AIOD_UNIFORM_AREA)
    result.mErrCode = ErrCode::EXPECTED_ERR;

  if (ret)
    ret = processTracking(tImage, detectResult, result);

  if (mStartTracking)
    ret = fillResult(trackingImage, detectResult, result);

  LOGD_IF(mDebugLog, "TrackingAFMgr process -");
  return ret;
}

void TrackingAFMgr::init(const TrackingAFImage& trackingImage) {
  if ( mpAIOTProc == nullptr ) {
    g_mutexOThal.lock();
    mpAIOTProc = OThal::createInstance("TrackingNode",
                                       trackingImage.mCamFeatures,
                                       trackingImage.mSensorID);
    int i4DesiredFPS = mpAIOTProc->GetTuningInfo()->u4TrackFPS;
    if (i4DesiredFPS < 1) i4DesiredFPS = 1;
    int i4Interval = (trackingImage.mFps+i4DesiredFPS-1)/i4DesiredFPS;
    mProcssMS = 1000/trackingImage.mFps;
    // tracking
    gInitInfo.image_info.i4image_width = trackingImage.mWidth;
    gInitInfo.image_info.i4image_height = trackingImage.mHeight;
    if (i4Interval <= 1) {
      gInitInfo.u4SkipInterval = 1;
    } else {
      gInitInfo.u4SkipInterval = i4Interval;
    }
    gInitInfo.bBlockingMode =
      mpAIOTProc->GetTuningInfo()->u2TrackBlockingMode != 0;

    char value[PROP_VALUE_MAX];
    if (__system_property_get(
      "vendor.debug.camera.aitrackingaf.mgr.track.block", value) > 0) {
      gInitInfo.bBlockingMode = atoi(value) != 0;
      LOGD("set (gInitInfo.bBlockingMode %d)", gInitInfo.bBlockingMode);
    }

    gInitInfo.eimage_type  = trackingImage.mImgPlanes == 1?
                             AIOT_IMG_TYPE_YUYV : AIOT_IMG_TYPE_NV12;
    // object detection
    gInitInfoD.image_info.i4image_width = trackingImage.mWidth;
    gInitInfoD.image_info.i4image_height = trackingImage.mHeight;
    gInitInfoD.eimage_type = trackingImage.mImgPlanes == 1?
                             AIOD_IMG_TYPE_YUYV : AIOD_IMG_TYPE_NV12;

    mpAIOTProc->ObjectTrackingInit(&gInitInfo, 0);
    mpAIOTProc->ObjectDetectionInit(&gInitInfoD);
    g_mutexOThal.unlock();
    LOGD("OThal::createInstance() - blockingMode:%d skip:%d +"
            "Fps:%d/%d interval:%d ProcssMs:%d ver:" TOSTRING(OTMGR_VERSION),
            gInitInfo.bBlockingMode, gInitInfo.u4SkipInterval,
            trackingImage.mFps, i4DesiredFPS, i4Interval, mProcssMS);
  }
  if (mKeptImageBuffer == nullptr) {
    int32_t imageSize = trackingImage.mWidth * trackingImage.mWidth;

    if (trackingImage.mImgPlanes == 1) {
      mKeptImageBuffer = new MUINT8[imageSize * 2];
      mKeptImage.mAddr[0] = mKeptImageBuffer;
      mKeptImage.mAddr[1] = nullptr;
      mKeptImage.mAddr[2] = nullptr;
    } else {
      mKeptImageBuffer = new MUINT8[imageSize * 3/2];
      mKeptImage.mAddr[0] = mKeptImageBuffer;
      mKeptImage.mAddr[1] = mKeptImageBuffer + imageSize;
      mKeptImage.mAddr[2] = nullptr;
    }

    char value[PROP_VALUE_MAX] = {};
    if (__system_property_get(
      "vendor.debug.camera.aitrackingaf.mgr.rawrot", value) > 0) {
      g_debugInputRawRot = atoi(value);
      LOGD("got rawrot [%d]", g_debugInputRawRot);
    } else {
      g_debugInputRawRot = -1;
    }

    if (__system_property_get(
      "vendor.debug.camera.aitrackingaf.mgr.rawpath",
        g_debugInputRawPath) > 0) {
      LOGD("got rawpath [%s].", g_debugInputRawPath);
    } else {
      g_debugInputRawPath[0] = 0;
      g_debugInputRawRot = -1;
    }

    if (g_debugInputRawPath[0] != 0) {
      bool res;
      if (trackingImage.mImgPlanes == 1) {
       res = readRaw(g_debugInputRawPath,
        mKeptImageBuffer, imageSize * 2);
      } else {
       res = readRaw(g_debugInputRawPath,
        mKeptImageBuffer, imageSize * 3/2);
      }
      if (!res) {
        g_debugInputRawPath[0] = 0;
        g_debugInputRawRot = -1;
      }
    }
  }
}

bool TrackingAFMgr::processTracking(const TrackingAFImage& trackingImage,
                                     const DetectResult& detectResult,
                                     TrackingAFResult& result) {
  bool ret = true;
  if (!this->prepareTrackingInput(trackingImage, detectResult)) {
    LOGE("preapreInput fail");
    return false;
  }
  const float* initROI = detectResult.mInitROI;
  LOGD_IF(mDebugLog, "initROI: %f, %f, %fx%f", initROI[0], initROI[1],
                                                        initROI[2], initROI[3]);

  // reset Tracking data
  int stopReqMs = mpAIOTProc->GetTuningInfo()->u4TrackStopReqMs;
  if (trackingImage.mCancelTracking || mLostingMS > stopReqMs) {
    LOGD_IF(mDebugLog, "reset Tracking, (%d, %d)\n", mLostingMS,
                           stopReqMs);
    mStartTracking = false;
    mAFTrigger = false;
    mLostingMS = 0;
    gResultInfo.sOutSmoothBBox.fcx = gInitInfo.image_info.i4image_width / 2.0;
    gResultInfo.sOutSmoothBBox.fwidth = gInitInfo.image_info.i4image_width;
    gResultInfo.sOutSmoothBBox.fcy = gInitInfo.image_info.i4image_height / 2.0;
    gResultInfo.sOutSmoothBBox.fheight = gInitInfo.image_info.i4image_height;
  }

  if (mAFTrigger) {
    mAFTrigger = false;
    gProcIn.i4ObjType = detectResult.mTargetObjectType;
    gProcIn.sObjBox.fcx = initROI[0] + initROI[2] / 2.0;
    gProcIn.sObjBox.fcy = initROI[1] + initROI[3] / 2.0;
    gProcIn.sObjBox.fwidth = initROI[2];
    gProcIn.sObjBox.fheight = initROI[3];
    if (!verifyBBox(gProcIn.sObjBox.fcx, gProcIn.sObjBox.fcy,
      gProcIn.sObjBox.fwidth, gProcIn.sObjBox.fheight,
      trackingImage.mWidth, trackingImage.mHeight, 4, 4)) {
      LOGE("Unexpected input box: %.2f %.2f %.2f %.2f img(%d %d)",
        gProcIn.sObjBox.fcx, gProcIn.sObjBox.fcy,
        gProcIn.sObjBox.fwidth, gProcIn.sObjBox.fheight,
        trackingImage.mWidth, trackingImage.mHeight);
      return false;
    }
    if ( !setTrackingTarget() ) return false;
    mStartTracking = true;
    mLostingMS = 0;
  } else if (mStartTracking) {
    int result = mpAIOTProc->DoObjectTracking(&gProcIn, &gResultInfo);
    gProcIn.image_info.pimage_input[0] = nullptr;
    gProcIn.image_info.pimage_input[1] = nullptr;
    gProcIn.image_info.pimage_input[2] = nullptr;

    if (result != S_AIOT_DOING && result != S_AIOT_OK) {
      ret = false;
      mStartTracking = false;
      LOGE("DoObjectTracking failed 0x%X. Stop tracking.", result);
    } else {
      ret = true;
    }

    if (gResultInfo.fTrustValue == 0) {
      mLostingMS += mProcssMS;
    } else {
      mLostingMS = 0;
    }
  }

  return ret;
}

bool TrackingAFMgr::setTrackingTarget() {
  bool ret = false;
  if (gProcIn.image_info.pimage_input[0] != nullptr) {
    int setRet = mpAIOTProc->SetObjectTrackingTarget(&gProcIn);
    LOGD_IF(mDebugLog, "SetObjectTrackingTarget result: %X", setRet);
    ret = (setRet == S_AIOT_OK);
    if (!ret)   return false;
    gProcIn.sObjBox.fcx     = 0;
    gProcIn.sObjBox.fcy     = 0;
    gProcIn.sObjBox.fwidth  = 0;
    gProcIn.sObjBox.fheight = 0;
  } else {
    LOGW_IF(mDebugLog, "gProcIn.pimage_input[0] nullptr!");
  }
  return ret;
}

bool TrackingAFMgr::prepareTrackingInput(const TrackingAFImage& trackingImage,
                                          const DetectResult& detectResult) {
  LOGD_IF(mDebugLog, "prepareTrackingInput +");

  if (trackingImage.mAddr[0] == nullptr || mpAIOTProc == nullptr) {
    // LOGE("input image null(%d), mpAIOTProc null (%d)",
    //         trackingImage.mAddr == nullptr, mpAIOTProc == nullptr);
    return false;
  }
  gProcIn.image_info.pimage_input[0] =
                              reinterpret_cast<void*>(trackingImage.mAddr[0]);
  if (trackingImage.mImgPlanes > 1)
    gProcIn.image_info.pimage_input[1] =
                              reinterpret_cast<void*>(trackingImage.mAddr[1]);
  gProcIn.image_info.i4rotate = trackingImage.mSensorRotate;
  gProcIn.image_info.fzoom_ratio = trackingImage.mSensorZoomRatio;
  gProcIn.image_info.u4request_no = trackingImage.mRequestNo;
  gProcIn.image_info.u4camera_features = trackingImage.mCamFeatures;
  gProcIn.image_info.u8image_timestamp = trackingImage.mTimestamp;
  gProcIn.image_info.i4image_width = trackingImage.mWidth;
  gProcIn.image_info.i4image_height = trackingImage.mHeight;
  gProcIn.pvFd = reinterpret_cast<void*>(trackingImage.mvFaceMetaPtr);

  LOGD_IF(mDebugLog, "prepareTrackingInput -");
  return true;
}

bool TrackingAFMgr::fillResult(const TrackingAFImage& trackingImage,
                                const DetectResult& detectResult,
                                TrackingAFResult& result) {
  // validResult: [x_min, y_min, width, height]
  float validResult[4], validSmoothResult[4];
  if (!isValidOut(validResult, validSmoothResult,
      trackingImage.mWidth, trackingImage.mHeight))
    return false;
  for (int i = 0; i < 4; i++) {
    result.mTrackingROI[i] = validResult[i];
    result.mTrackingSmoothROI[i] = validSmoothResult[i];
  }
  result.mTrustValue = gResultInfo.fTrustValue;
  result.mObjType = gResultInfo.i4ObjType;
  result.mTimestamp = gResultInfo.u8image_timestamp;
  for (int i = 0; i < 4; i++)
    result.mInitROI[i] = detectResult.mInitROI[i];
  return true;
}

bool TrackingAFMgr::isValidOut(float* validResult,
                               float* validSmoothResult,
                               int imgWidth, int imgHeight) {
  bool ret = true;
  sBBox& bBox = gResultInfo.sOutBBox;
  sBBox& bSmoothBox = gResultInfo.sOutSmoothBBox;

  // tempResult: [x_min, x_max, y_min, y_max]
  float tempResult[4];

  if (gResultInfo.fTrustValue <= 0) {
    validResult[0] = 0.0;  validResult[1] = 0.0;
    validResult[2] = 0.0;  validResult[3] = 0.0;
    validSmoothResult[0] = 0.0;  validSmoothResult[1] = 0.0;
    validSmoothResult[2] = 0.0;  validSmoothResult[3] = 0.0;

    return true;
  }

  tempResult[0] = std::max(static_cast<float>(bBox.fcx - bBox.fwidth/2.0),
                           static_cast<float>(0));
  tempResult[1] = std::min(static_cast<float>(bBox.fcx + bBox.fwidth/2.0),
                           static_cast<float>(imgWidth));
  tempResult[2] = std::max(static_cast<float>(bBox.fcy - bBox.fheight/2.0),
                           static_cast<float>(0));
  tempResult[3] = std::min(static_cast<float>(bBox.fcy + bBox.fheight/2.0),
                           static_cast<float>(imgHeight));

  validResult[0] = tempResult[0];
  validResult[1] = tempResult[2];
  validResult[2] = tempResult[1] - tempResult[0];
  validResult[3] = tempResult[3] - tempResult[2];

  if (validResult[2] < 0 || validResult[3] < 0) {
      LOGE("Error: Bbox (%f, %f, %f, %f)",
              bBox.fcx, bBox.fcy, bBox.fwidth, bBox.fheight);
      ret = false;
  }

  tempResult[0] =
    std::max(static_cast<float>(bSmoothBox.fcx - bSmoothBox.fwidth/2.0),
             static_cast<float>(0));
  tempResult[1] =
    std::min(static_cast<float>(bSmoothBox.fcx + bSmoothBox.fwidth/2.0),
             static_cast<float>(imgWidth));
  tempResult[2] =
    std::max(static_cast<float>(bSmoothBox.fcy - bSmoothBox.fheight/2.0),
             static_cast<float>(0));
  tempResult[3] =
    std::min(static_cast<float>(bSmoothBox.fcy + bSmoothBox.fheight/2.0),
             static_cast<float>(imgHeight));

  validSmoothResult[0] = tempResult[0];
  validSmoothResult[1] = tempResult[2];
  validSmoothResult[2] = tempResult[1] - tempResult[0];
  validSmoothResult[3] = tempResult[3] - tempResult[2];

  if (validSmoothResult[2] < 0 || validSmoothResult[3] < 0) {
      LOGE("Error: Smooth Bbox (%f, %f, %f, %f)",
              bBox.fcx, bBox.fcy, bBox.fwidth, bBox.fheight);
      ret = false;
  }

  return ret;
}

bool TrackingAFMgr::processObjectDetection(const TrackingAFImage& trackingImage,
                                            DetectResult& detectResult) {
  if (trackingImage.mAddr[0] == nullptr || mpAIOTProc == nullptr) {
    LOGE("input image null(%d), mpAIOTProc null (%d)",
            trackingImage.mAddr[0] == nullptr, mpAIOTProc == nullptr);
    return false;
  }
  const float* touchROI = trackingImage.mTouchInfo;
  float* initROI = detectResult.mInitROI;
  if ((touchROI[2] > 0 && touchROI[3] > 0) || mTouchTriggerHint) {
    bool isTrigger = (touchROI[2] > 0 && touchROI[3] > 0);
    if (isTrigger) {
      mTouchTriggerHint = true;
      gProcInD.image_info.pimage_input[0] =
                              reinterpret_cast<void*> (trackingImage.mAddr[0]);
      if (trackingImage.mImgPlanes > 1) {
        gProcInD.image_info.pimage_input[1] =
                               reinterpret_cast<void*>(trackingImage.mAddr[1]);
      }
      gProcInD.touch_info.ftouch_x = touchROI[0] + touchROI[2] / 2.0;
      gProcInD.touch_info.ftouch_y = touchROI[1] + touchROI[3] / 2.0;
      gResultInfod.vCandiBBox.clear();
      detectResult.mNeedKeepImg = true;
    }

    if ( mTouchTriggerHint ) {
      mStartTracking = false;
      gProcInD.image_info.i4image_width = trackingImage.mWidth;
      gProcInD.image_info.i4image_height = trackingImage.mHeight;
      gProcInD.image_info.i4rotate = trackingImage.mSensorRotate;
      gProcInD.image_info.fzoom_ratio = trackingImage.mSensorZoomRatio;
      gProcInD.image_info.u4request_no = trackingImage.mRequestNo;
      gProcInD.image_info.u4camera_features = trackingImage.mCamFeatures;
      gProcInD.image_info.u8image_timestamp = trackingImage.mTimestamp;
      detectResult.mErrorCode = (mpAIOTProc->DoObjectDetection(&gProcInD,
                                               &gResultInfod, AIOD_TOUCH_PROC));
      LOGD_IF(mDebugLog, "object detection result: %d",
                                                       detectResult.mErrorCode);

      // if no object, stop doing object detection for this touch hint
      if (detectResult.mErrorCode == S_AIOD_UNIFORM_AREA) {
        mTouchTriggerHint = false;
        LOGD_IF(mDebugLog, "AIOD touchROI, use APP init: %f, %f, %fx%f",
                   touchROI[0], touchROI[1], touchROI[2], touchROI[3]);
      }

      if (detectResult.mErrorCode != S_AIOD_OK)   return false;

      // -----------------  Detection finished -------------------------------//
      int targetObjectType = -1;
      // use touch target selected by AIObject Detection
      sObjBox& objBox = gResultInfod.sTargetBBox;
      initROI[0] = objBox.fcx - objBox.fwidth/2.0;
      initROI[1] = objBox.fcy - objBox.fheight/2.0;
      initROI[2] = objBox.fwidth;
      initROI[3] = objBox.fheight;
      targetObjectType = objBox.i4TargetType;
      gResultInfod.vCandiBBox.clear();

      if (!(initROI[2] > 0 && initROI[3] > 0)) {
        LOGE("something wrong for object detection!: %f, %f, %f, %f",
                initROI[0], initROI[1], initROI[2], initROI[3]);
        //  return false;
      }
      detectResult.mTargetObjectType = targetObjectType;

      mAFTrigger = true;
    }
    mTouchTriggerHint = false;
    detectResult.mNeedReplaceImg = true;
    LOGD_IF(mDebugLog, "AIOD initROI: %f, %f, %fx%f, targetType: %d",
               initROI[0], initROI[1], initROI[2], initROI[3],
               detectResult.mTargetObjectType);
  }
  return true;
}

bool TrackingAFMgr::keepTrackingImage(const TrackingAFImage& img) {
  if ( img.mAddr[0] == nullptr ) {
    LOGE("NULL Buffer");
    return false;
  }
  if (img.mImgPlanes == 0) {
    memcpy(mKeptImage.mAddr[0], img.mAddr[0], img.mWidth * img.mHeight * 2);
  } else {
    memcpy(mKeptImage.mAddr[0], img.mAddr[0], img.mWidth * img.mHeight);
    memcpy(mKeptImage.mAddr[1], img.mAddr[1], img.mWidth * img.mHeight/2);
  }
  mKeptImage.mWidth        = img.mWidth;
  mKeptImage.mHeight       = img.mHeight;
  mKeptImage.mImgFormat    = img.mImgFormat;
  mKeptImage.mImgPlanes    = img.mImgPlanes;
  mKeptImage.mTimestamp    = img.mTimestamp;
  mKeptImage.mSensorRotate = img.mSensorRotate;

  return true;
}

bool TrackingAFMgr::verifyBBox(float fcx, float fcy,
  float fwidth, float fheight,
  int img_width, int img_height,
  int min_width, int min_height) {
  if (!finitef(fcx)) return false;
  if (!finitef(fcy)) return false;
  if (!finitef(fwidth)) return false;
  if (!finitef(fheight)) return false;

  if (!(fwidth >= min_width)) return false;
  if (!(fheight >= min_height)) return false;

  if (!(img_width >= min_width)) return false;
  if (!(img_height >= min_height)) return false;

  if (!(fwidth <= img_width)) return false;
  if (!(fheight <= img_height)) return false;

  float posL, posT, posR, posB, interW, interH;
  posL = fcx - fwidth / 2;
  posR = fcx + fwidth / 2;
  posT = fcy - fheight / 2;
  posB = fcy + fheight / 2;

  // Check the size of intersection between box and image
  if (posL < 0) posL = 0;
  if (posR >= img_width) posR = img_width - 1;
  if (posT < 0) posT = 0;
  if (posB >= img_height) posB = img_height - 1;

  interW = posR - posL;
  interH = posB - posT;

  if (!(interW >= min_width)) return false;
  if (!(interH >= min_height)) return false;

  return true;
}

