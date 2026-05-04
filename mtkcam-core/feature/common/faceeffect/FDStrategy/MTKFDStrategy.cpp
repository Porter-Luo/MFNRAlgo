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
/* MediaTek Inc. (C) 2021. All rights reserved.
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

#define LOG_TAG "MtkCam/FdProcessor"
//
#include "feature/common/faceeffect/FDStrategy/MTKFDStrategy.h"

#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>


#define MHAL_NO_ERROR 0
#define MHAL_INPUT_SIZE_ERROR 1
#define MHAL_UNINIT_ERROR 2
#define MHAL_RESET_ERROR 3
#define MHAL_INIT_ERROR 4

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

CAM_ULOG_DECLARE_MODULE_ID(MOD_FD_NODE);

/******************************************************************************
 *
 ******************************************************************************/

MTKFDStrategy::MTKFDStrategy() {
  char cLogLevel[32];
  NSCam::Utils::Properties::property_get("vendor.debug.camera.log", cLogLevel,
                                         "0");
  mLogLevel = atoi(cLogLevel);
  if (mLogLevel == 0) {
    NSCam::Utils::Properties::property_get("vendor.debug.camera.log.FDNode",
                                           cLogLevel, "0");
    mLogLevel = atoi(cLogLevel);
  }

  // create MTK FD
  mpFDHalObj = halFDBase::createInstance(HAL_FD_OBJ_FDFT_SW);
}

int MTKFDStrategy::init(const struct StrategyInitParam* in) {
  misP1DirectYuv = in->isP1FD;
  mFdDoFrameCount = 0;
  if (mpFDHalObj != nullptr) {
    halFDBase::HalFDInitParam initParam {
      .srcWidth = in->srcWidth,
      .srcHeight = in->srcHeight,
      .srcStride = in->srcStride,
      .workingBuffer = in->workingBuffer,
      .workBufSize = in->workBufSize,
      .isP1FD = in->isP1FD,
      .currentMode = in->currentMode,
      .fldNum = in->fldNum,
      .isNormalWorld = in->isNormalWorld,
      .camFov = in->camFov,
      .camId = in->camId,
    };
    return mpFDHalObj->halFDInit(initParam);
  } else {
    MY_LOGE("FDHal is nullptr");
    return MHAL_INIT_ERROR;
  }
}


void MTKFDStrategy::uninit() {
  if (mpFDHalObj != nullptr) {
    mpFDHalObj->halFDUninit();
    mpFDHalObj->destroyInstance();
    mpFDHalObj = nullptr;
    MY_LOGD("FDHal uninit done");
  } else {
    MY_LOGE("FDHal is nullptr");
  }
}

int MTKFDStrategy::reset(const struct StrategyInitParam* in) {
  misP1DirectYuv = in->isP1FD;
  if (mpFDHalObj != nullptr) {
    mpFDHalObj->halFDUninit();
    halFDBase::HalFDInitParam initParam {
      .srcWidth = in->srcWidth,
      .srcHeight = in->srcHeight,
      .srcStride = in->srcStride,
      .workingBuffer = in->workingBuffer,
      .workBufSize = in->workBufSize,
      .isP1FD = in->isP1FD,
      .currentMode = in->currentMode,
      .fldNum = in->fldNum,
      .isNormalWorld = in->isNormalWorld,
      .camFov = in->camFov,
      .camId = in->camId,
    };
    return mpFDHalObj->halFDInit(initParam);
  } else {
    MY_LOGE("FDHal is nullptr");
    return MHAL_RESET_ERROR;
  }
}

bool MTKFDStrategy::runFDByStrategy(const struct StrategyInputParam* in) {
  // check output result is not null
  if (in->pFaceResult == nullptr) {
    MY_LOGE("UI FaceResult should not be null");
    return false;
  }
  if (in->p3AFaceResult == nullptr) {
    MY_LOGE("3A FaceResult should not be null");
    return false;
  }
  // Do FD
  struct FD_Frame_Parameters Param;
  Param.pScaleImages = NULL;
  Param.pRGB565Image = in->AddrY;
  // Param.pPureYImage = pDstY;
  Param.pImageBufferVirtual =
    misSecure ?
    reinterpret_cast<MUINT8*>(in->SecureHandle) :
    reinterpret_cast<MUINT8*>(in->AddrY);
  Param.pImageBufferPhyP0 =
    misSecure ?
    reinterpret_cast<MUINT8*>(in->SecureHandle) :
    NULL;
  Param.pImageBufferPhyP1 = NULL;
  Param.pImageBufferPhyP2 = NULL;
  Param.pImageBufferY = reinterpret_cast<MUINT8*>(in->AddrY);
  Param.pImageBufferUV20 = reinterpret_cast<MUINT8*>(in->AddrUV);
  Param.Rotation_Info = in->RotateInfo;
  Param.SDEnable = false;
  Param.AEStable = in->AEStable;
  Param.padding_w = 0;
  Param.padding_h = 0;
  Param.gammaType = in->gammaType;
  Param.LvValue = in->lvdata;
  Param.FD_Y = in->FD_Y;
  Param.FD_UV = in->FD_UV;
  Param.sensorSize = in->sensorSize;
  Param.tgCrop = in->tgCrop;
  Param.fovRatio_W = in->fovRatio_W;
  Param.fovRatio_H = in->fovRatio_H;
  Param.temporalFOVChange = in->temporalFOVChange;
  Param.fdStatus = in->fdStatus;
  Param.sensorStreamingNum = in->sensorStreamingNum;

  int FDRet = mpFDHalObj->halFDDo(Param);
  if (FDRet) {
    MY_LOGW("halFDDo Failed!! FD status : %d", FDRet);
    return false;
  } else { mFdDoFrameCount += 1; }  // Align SW algo frame count.

  // std::unique_lock<std::mutex> _l(mResultLock);
  // reset face number
  in->pFaceResult->number_of_faces = 0;
  int numFace = mpFDHalObj->halFDGetFaceResult(in->pFaceResult, 1);
  MY_LOGD_IF(mLogLevel, "FrameCount: %d, NumFace = %d",
                        mFdDoFrameCount, numFace);

  in->p3AFaceResult->number_of_faces = 0;
  numFace = mpFDHalObj->halFDGetFaceResult(in->p3AFaceResult, 0);
  MY_LOGI_IF(mLogLevel, "FrameCount: %d, 3A NumFace = %d",
                        mFdDoFrameCount, numFace);

  return true;
}

bool MTKFDStrategy::isAsyncMode() const { return false; }
