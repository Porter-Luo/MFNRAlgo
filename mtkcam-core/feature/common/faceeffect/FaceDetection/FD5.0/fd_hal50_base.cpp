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

#define LOG_TAG "mHalFDVT"

#define FDVT_DDP_SUPPORT

#include "feature/common/faceeffect/FaceDetection/FD5.0/fd_hal50_base.h"

#include <stdio.h>
#include <faces.h>
#include <camera_custom_fd.h>
#include <mtkcam-core/feature/FaceDetection/FDMainCamInfo.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/utils/std/ULogClass.h>

#include <mtkcam-interfaces/def/PriorityDefs.h>
#include <sys/prctl.h>
#include <sys/time.h>
#include <sys/resource.h>

CAM_ULOG_DECLARE_MODULE_ID(MOD_FD_HAL);

//****************************//
//-------------------------------------------//
//  Global face detection related parameter  //
//-------------------------------------------//

#define USE_SW_FD_TO_DEBUG (0)
#if (MTKCAM_FDFT_USE_HW == '1') && (USE_SW_FD_TO_DEBUG == 0)
#define USE_HW_FD (1)

#define USE_HW_FD (0)
#endif

#undef MAX_FACE_NUM
#define MAX_FACE_NUM 15

// FD algo parameter predefine
#define MHAL_FDVT_FDBUF_W (400)
#define FD_DRIVER_MAX_WIDTH (640)
#define FD_DRIVER_MAX_HEIGHT (640)

#define DLFD_SMOOTH_PARAM (2)
#define DLFD_SMOOTH_PARAM_BASE (2816)

#ifndef PROPERTY_VALUE_MAX
#define PROPERTY_VALUE_MAX 92
#endif

// snprintf return checking
#define MAX_CMD_LEN (256)
#define SNPRINTF_RETURN_CHECK(ret, maxlen) \
  do { \
    if (ret >= maxlen) { \
      MY_LOGW("Snprintf input exceeds the MAX_CMD_LEN (%d/%d)", ret, maxlen); \
    }  else if (ret < 0) { MY_LOGW("Snprintf input error!"); } \
  } while (0) \

// static MUINT32 __unused image_width_array[FD_SCALES]  = {400, 320, 258, 214,
// 180, 150, 126, 104, 88, 74, 62, 52, 42, 34}; static MUINT32 __unused
// image_height_array[FD_SCALES] = {300, 240, 194, 162, 136, 114, 96, 78, 66,
// 56, 48, 40, 32, 26};

static std::mutex gInitLock;
static int gGenderDebug = 0;
//****************************//

using NSCam::Utils::ULog::ULogger;
using NSCam::Utils::ULog::MOD_FD_NODE;
using NSCam::Utils::ULog::DETAILS_DEBUG;

/******************************************************************************
 *
 *******************************************************************************/
#define MY_LOGV(fmt, arg...) \
  CAM_ULOGMV("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) \
  CAM_ULOGMD("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) \
  CAM_ULOGMI("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) \
  CAM_ULOGM_FATAL("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) \
  CAM_ULOGM_FATAL("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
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

/*******************************************************************************
 * Public API
 ********************************************************************************/
MINT32
halFDVT50Base::halFDInit(const HalFDInitParam& initParam) {
  std::lock_guard<std::mutex> initLock(gInitLock);
  MINT32 err = MHAL_NO_ERROR;
  MTKFDFTInitInfo FDFTInitInfo;
  FD_Customize_PARA FDCustomData;
  // +++ Difference between FD version (tuning_para)
  struct tuning_para* pParams = getTuningParaByVersion();
  if (pParams == nullptr) {
    MY_LOGE("Get tuning parameters fail!");
    return MHAL_INIT_ERROR;
  }
  // --- Difference between FD version (tuning_para)

  if (mInited) {
    MY_LOGW("Warning!!! FDVT HAL OBJ is already inited!!!!");
    MY_LOGW("Old Width/Height : %d/%d, Parameter Width/Height : %d/%d", mFDW,
            mFDH, initParam.srcWidth, initParam.srcHeight);
    return MHAL_REINIT_ERROR;
  }
  mpFDAdapter = FDAdapterBase::createInstance();
  if (mpFDAdapter == nullptr) {
    MY_LOGE("Create FDAdapter fail!");
    return MHAL_INIT_ERROR;
  }
  {
    char cLogLevel[PROPERTY_VALUE_MAX] = {"0"};
    NSCam::Utils::Properties::property_get("vendor.debug.camera.fd.dumpimage",
                                           cLogLevel, "0");
    mDoDumpImage = atoi(cLogLevel);

    NSCam::Utils::Properties::property_get("vendor.debug.camera.log.FDNode",
                                           cLogLevel, "0");
    mLogLevel = atoi(cLogLevel);

    mTraceLevel = NSCam::Utils::Properties::property_get_int32(
      "vendor.systrace.camera.FDTrace", 0);
  }
  // Start initial FD

  mCurrentMode = initParam.currentMode;

  MY_LOGD("[mHalFDInit] Current_mode:%d, SrcW:%d, SrcH:%d, ",
          mCurrentMode, initParam.srcWidth, initParam.srcHeight);

  get_fd_CustomizeData(&FDCustomData);

  // Set FD/FT buffer resolution
  mFDW = initParam.srcWidth;
  mFDH = initParam.srcHeight;
  mFDStride = initParam.srcStride;
  mFTWidth = initParam.srcWidth;
  mFTHeight = initParam.srcHeight;

  mFDhw_W = FDFTInitInfo.FDBufWidth = mFDW;
  mFDhw_H = FDFTInitInfo.FDBufHeight = mFDH;
  FDFTInitInfo.FDTBufWidth = mFTWidth;
  FDFTInitInfo.FDTBufHeight = mFTHeight;
  FDFTInitInfo.FDSrcWidth = mFDW;
  FDFTInitInfo.FDSrcHeight = mFDH;

  // Set FD/FT initial parameters
  // algo tuning
  FDFTInitInfo.FDThreshold = pParams->FDThreshold;
  FDFTInitInfo.MajorFaceDecision = pParams->MajorFaceDecision;
  FDFTInitInfo.DelayThreshold = pParams->DelayThreshold;
  FDFTInitInfo.DelayCount = pParams->DelayCount;
  FDFTInitInfo.DisLimit = pParams->DisLimit;
  FDFTInitInfo.DecreaseStep = pParams->DecreaseStep;
  FDFTInitInfo.FDMINSZ = pParams->FDMINSZ;
  FDFTInitInfo.OTBndOverlap = pParams->OTBndOverlap;
  FDFTInitInfo.OTRatio = pParams->OTRatio;
  FDFTInitInfo.OTds = pParams->OTds;
  FDFTInitInfo.OTtype = pParams->OTtype;
  FDFTInitInfo.SmoothLevel = pParams->SmoothLevel;
  FDFTInitInfo.Momentum = pParams->Momentum;
  FDFTInitInfo.SmoothLevelUI = pParams->SmoothLevelUI;
  FDFTInitInfo.MomentumUI = pParams->MomentumUI;
  FDFTInitInfo.MaxTrackCount = pParams->MaxTrackCount;
  FDFTInitInfo.SilentModeFDSkipNum =
      NSCam::Utils::Properties::property_get_int32(
          "vendor.debug.camera.fdskipnum", pParams->SilentModeFDSkipNum);
  FDFTInitInfo.HistUpdateSkipNum = pParams->HistUpdateSkipNum;
  FDFTInitInfo.FDSkipStep = pParams->FDSkipStep;
  FDFTInitInfo.FDRectify = pParams->FDRectify;
  mFDRefresh = FDFTInitInfo.FDRefresh = pParams->FDRefresh;

  // MW control tuning
  mFDFilterRatio = FDCustomData.FDSizeRatio;
  FDFTInitInfo.WorkingBufAddr = initParam.workingBuffer;
  FDFTInitInfo.WorkingBufSize = initParam.workBufSize;
  FDFTInitInfo.FDThreadNum = FDCustomData.FDThreadNum;
  FDFTInitInfo.OTFlow = initParam.isP1FD ? HWPIPE_FLOW_P1 : HWPIPE_FLOW_P2;
  FDFTInitInfo.FDImageArrayNum = 0;
  FDFTInitInfo.FDImageWidthArray = NULL;
  FDFTInitInfo.FDImageHeightArray = NULL;
  FDFTInitInfo.FDCurrent_mode = mCurrentMode;
  FDFTInitInfo.FDModel = FDCustomData.FDModel;
  FDFTInitInfo.FDMinFaceLevel = 0;
  FDFTInitInfo.FDMaxFaceLevel = 13;
  FDFTInitInfo.FDImgFmtCH1 = FACEDETECT_IMG_Y_SINGLE;
  FDFTInitInfo.FDImgFmtCH2 = FACEDETECT_IMG_RGB565;
  FDFTInitInfo.SDImgFmtCH1 = FACEDETECT_IMG_Y_SCALES;
  FDFTInitInfo.SDImgFmtCH2 = FACEDETECT_IMG_Y_SINGLE;
  FDFTInitInfo.SDThreshold = FDCustomData.SDThreshold;
  FDFTInitInfo.SDMainFaceMust = FDCustomData.SDMainFaceMust;
  FDFTInitInfo.GSensor = FDCustomData.GSensor;
  FDFTInitInfo.GenScaleImageBySw = 1;
  FDFTInitInfo.ParallelRGB565Conversion = false;
  FDFTInitInfo.LockOtBufferFunc = nullptr;
  FDFTInitInfo.UnlockOtBufferFunc = nullptr;
  FDFTInitInfo.lockAgent = nullptr;
  FDFTInitInfo.CameraFOV = initParam.camFov;
  FDFTInitInfo.CamID = initParam.camId;
  FDFTInitInfo.FDManualMode = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.FDManualMode", 13);
  MY_LOGD("FDManualMode = %d", FDFTInitInfo.FDManualMode);

  misSecureFD = FDFTInitInfo.isSecureFD = !initParam.isNormalWorld;
  mTruncFLDNum = FDFTInitInfo.LandmarkEnableCnt =
      misSecureFD ? 0
                  : NSCam::Utils::Properties::property_get_int32(
                        "vendor.debug.camera.fld.count", initParam.fldNum);
  FDFTInitInfo.FLDAttribConfig = 0;  // enable gender detection
  mTruncGenderNum = FDFTInitInfo.GenderEnableCnt =
      misSecureFD ? 0
                  : NSCam::Utils::Properties::property_get_int32(
                        "vendor.debug.camera.gender.count", 5);
  mTruncPoseNum = FDFTInitInfo.PoseEnableCnt =
      misSecureFD ? 0
                  : NSCam::Utils::Properties::property_get_int32(
                        "vendor.debug.camera.pose.count", 5);
  // FDFTInitInfo.gender_status_mutexAddr = &mattribureMutex;
  FDFTInitInfo.FDVersion = getFDVersionForInit();

  gGenderDebug = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.fd.genderdebug", 0);

  // +++ Difference between FD version (workBufList)
  if (allocateWorkingBuffer() == MFALSE) {
    return MFALSE;
  }
  // --- Difference between FD version (workBufList)

  mBGBusy = false;
  mBGStop = 0;
  sem_init(&mSemBGExec, 0, 0);
  sem_init(&mSemBGIdle, 0, 0);

  // +++ Difference between FD version (BGThreadLoop)
  // createBGThread();
  // --- Difference between FD version (BGThreadLoop)

  // +++ Difference between FD version (init driver)
  FDFTInitInfo.ModelVersion = initFDDriver(mFDW);
  // --- Difference between FD version (init driver)

  // dump initial info
  dumpFDParam(FDFTInitInfo);
  // Set initial info to FD algo
  mpFDAdapter->FDVTInit(&FDFTInitInfo);

  MY_LOGD("[%s] End", __FUNCTION__);
  mFrameCount = 0;
  mDetectedFaceNum = 0;

  mInited = 1;
  return err;
}

MINT32
halFDVT50Base::halFDDo(struct FD_Frame_Parameters& Param) {
  std::lock_guard<std::mutex> initLock(gInitLock);
  FdOptions& FDOps = mFDOption;
  MBOOL SDEnable;
  MINT32 StartPos = 0;
  MINT32 result = MHAL_NO_ERROR;
  fd_cal_struct* pfd_cal_data;

  SDEnable = Param.SDEnable && (mCurrentMode == HAL_FD_MODE_SD);

  if (!mInited) {
    return MHAL_UNINIT_ERROR;
  }

  FACEDETECT_GSENSOR_DIRECTION direction;
  if (Param.Rotation_Info == 0)
    direction = FACEDETECT_GSENSOR_DIRECTION_0;
  else if (Param.Rotation_Info == 90)
    direction = FACEDETECT_GSENSOR_DIRECTION_270;
  else if (Param.Rotation_Info == 270)
    direction = FACEDETECT_GSENSOR_DIRECTION_90;
  else if (Param.Rotation_Info == 180)
    direction = FACEDETECT_GSENSOR_DIRECTION_180;
  else
    direction = FACEDETECT_GSENSOR_DIRECTION_NO_SENSOR;

  // Set FD operation
  FDOps.fd_state = FDVT_GFD_MODE;
  FDOps.direction = direction;
  FDOps.fd_scale_start_position = StartPos;
  FDOps.gfd_fast_mode = 0;
  FDOps.ae_stable = Param.AEStable;
  FDOps.ForceFDMode = FDVT_GFD_MODE;
  // replace usage to indicates how many sensors
  // are streaming concurrently
  FDOps.inputPlaneCount = Param.sensorStreamingNum;
  MY_LOGD_IF(mLogLevel,
    "sensorStreamingNum: %d", FDOps.inputPlaneCount);

  FDOps.ImageBufferPhyPlane1 = Param.pImageBufferPhyP0;
  FDOps.ImageBufferPhyPlane2 = Param.pImageBufferPhyP1;
  FDOps.ImageBufferPhyPlane3 = Param.pImageBufferPhyP2;
  FDOps.ImageBufferY = Param.pImageBufferY;
  FDOps.ImageBufferUV20 = Param.pImageBufferUV20;
  FDOps.ImageBufferRGB565 = Param.pRGB565Image;
  FDOps.ImageBufferSrcVirtual =
      reinterpret_cast<MUINT8*>(Param.pImageBufferVirtual);
  FDOps.startW = 0;
  FDOps.startH = 0;
  FDOps.model_version = 0;
  FDOps.curr_gtype = Param.gammaType;
  FDOps.LV = Param.LvValue;
  FDOps.DynamicLandmarkCnt = 0;
  // for skin map
  FDOps.TGWidthHeight[0] = Param.sensorSize.w;
  FDOps.TGWidthHeight[1] = Param.sensorSize.h;
  FDOps.TGCropOffsetXY[0] = Param.tgCrop.p.x;
  FDOps.TGCropOffsetXY[1] = Param.tgCrop.p.y;
  FDOps.TGCropWidthHeight[0] = Param.tgCrop.s.w;
  FDOps.TGCropWidthHeight[1] = Param.tgCrop.s.h;
  // for multicam
  FD_MainCamInfo* fdMainCamInfo = FD_MainCamInfo::getInstance();
  fdMainCamInfo->getCamInfo(FDOps.MainCamID, FDOps.MainCamFov,
    FDOps.MainCamFaceSize, FDOps.MainCamFOVRatio);
  FDOps.ThisCamFOVRatio[0] = Param.fovRatio_W;
  FDOps.ThisCamFOVRatio[1] = Param.fovRatio_H;
  FDOps.TemporalFOVChange = Param.temporalFOVChange;
  // v4l2
  mFD_Y = Param.FD_Y;
  mFD_UV = Param.FD_UV;
  mFDStatus = Param.fdStatus;
  {
    if (mpFDAdapter == nullptr) {
      MY_LOGE("mpFDAdapter is nullptr!!!");
      return MHAL_INIT_ERROR;
    }
    pfd_cal_data = mpFDAdapter->preHW(&FDOps);
    if (pfd_cal_data == nullptr) {
      MY_LOGE("fd_cal_data is null!");
      return MHAL_NULL_ERROR;
    }
    if (!misSecureFD && FDOps.pyramid_num == 0) {
      mIsNeedHWFD = false;
    } else { mIsNeedHWFD = true; }

    if (FDOps.doPhase2) {
      for (int i = 0; i < MAX_FACE_SEL_NUM; i++) {
        pfd_cal_data->display_flag[i] = (kal_bool)0;
      }
      {
        if (mFDStatus != HalFDStatus::OT && mIsNeedHWFD == true) {
          MY_LOGD_IF(mLogLevel,
            "Before HW Face: doROI(%d), pyramid_num: %d, pyramid_size: %d",
            FDOps.doROIFD, FDOps.pyramid_num, FDOps.pyramid_size);
          CAM_TRACE_NAME("doHWFaceDetection");
          result = doHWFaceDetection(pfd_cal_data, &FDOps);
          if (result != MHAL_NO_ERROR) {
            return result;
          }
        }
      }
      // Difference between FD version (The process flow after
      result = halFDDoByVersion(pfd_cal_data, &FDOps);
    }
  }
  mFrameCount++;
  return result;
}

MINT32
halFDVT50Base::halFDUninit() {
  // MHAL_LOG("[halFDUninit] IN \n");
  std::lock_guard<std::mutex> uninitLock(gInitLock);

  if (!mInited) {
    MY_LOGW("FD HAL Object is already uninited...");
    return MHAL_NO_ERROR;
  }

  mInited = 0;
  mBGStop = 1;
  ::sem_post(&mSemBGExec);
  // +++ Difference between FD version (BGThreadLoop)
  // pthread_join(mBGThread, NULL);
  // --- Difference between FD version (BGThreadLoop)
  sem_destroy(&mSemBGExec);
  sem_destroy(&mSemBGIdle);

  mpFDAdapter->FDVTReset();
  mpFDAdapter = nullptr;

  uninitFDDriver();

  // +++ Difference between FD version (workBufList)
  deallocateWorkingBuffer();
  // --- Difference between FD version (workBufList)

  return MHAL_NO_ERROR;
}

MINT32
halFDVT50Base::halGetGammaSetting(MINT32*& gammaCtrl) {
  gammaCtrl = mGammaCtrl;
  return 0;
}

MINT32
halFDVT50Base::halFDGetFaceInfo(MtkCameraFaceMetadata* fd_info_result) {
  MUINT8 i;
  MY_LOGD("[Base_GetFaceInfo] NUM_Face:%d,", mFdResult_Num);

  if ((mFdResult_Num < 0) || (mFdResult_Num > 15))
    mFdResult_Num = 0;

  fd_info_result->number_of_faces = mFdResult_Num;

  for (i = 0; i < mFdResult_Num; i++) {
    fd_info_result->faces[i].rect[0] = mFdResult[i].rect[0];
    fd_info_result->faces[i].rect[1] = mFdResult[i].rect[1];
    fd_info_result->faces[i].rect[2] = mFdResult[i].rect[2];
    fd_info_result->faces[i].rect[3] = mFdResult[i].rect[3];
    fd_info_result->faces[i].score = mFdResult[i].score;
    fd_info_result->posInfo[i].rop_dir = mFdResult[i].rop_dir;
    fd_info_result->posInfo[i].rip_dir = mFdResult[i].rip_dir;
  }

  return MHAL_NO_ERROR;
}

MINT32
halFDVT50Base::halFDGetFaceResult(MtkCameraFaceMetadata* fd_result,
                                  MINT32 ResultMode) {
  result pbuf[MAX_FACE_NUM];
  MUINT8 i;
  MINT8 DrawMode = 0;
  MINT32 PrevFaceNum = mDetectedFaceNum;

  if (ResultMode == 1) {
    // for UI
    mpFDAdapter->FDVTGetICSResult(reinterpret_cast<MUINT8*>(fd_result),
                                   reinterpret_cast<MUINT8*>(pbuf), mFDhw_W,
                                   mFDhw_H, 0, 0, 0, 5);
  } else {
    // for 3A
    mpFDAdapter->FDVTGetICSResult(reinterpret_cast<MUINT8*>(fd_result),
                                   reinterpret_cast<MUINT8*>(pbuf), mFDhw_W,
                                   mFDhw_H, 0, 0, 0, 1);
  }

  MY_LOGD_IF(mLogLevel, "index[0] ICSresult : (%d, %d), (%d, %d)",
             fd_result->faces[0].rect[0], fd_result->faces[0].rect[1],
             fd_result->faces[0].rect[2], fd_result->faces[0].rect[3]);
  MY_LOGD_IF(
      mLogLevel, "index[0] fld rip(%d)/rop(%d), GenderLabel(%d)",
      fd_result->fld_rip[0], fd_result->fld_rop[0], fd_result->GenderLabel[0]);

  mDetectedFaceNum = mFdResult_Num = fd_result->number_of_faces;

  fd_result->CNNFaces.PortEnable = 0;
  fd_result->CNNFaces.IsTrueFace = 0;
  //
  fd_result->landmarkNum =
    (mDetectedFaceNum > mTruncFLDNum) ? mTruncFLDNum : mDetectedFaceNum;
  fd_result->genderNum =
    (mDetectedFaceNum > mTruncGenderNum) ? mTruncGenderNum : mDetectedFaceNum;
  fd_result->poseNum = 0;  // not support pose anymore
  MY_LOGD_IF(mLogLevel, "FLDNum: %d, GenderNum: %d",
    fd_result->landmarkNum, fd_result->genderNum);

  fd_result->tcy_index = mGammaCtrl[0];
  for (int i = 0; i < 32; i++) {
    fd_result->tcy_y_curve[i] = mGammaCtrl[i+1];
  }
  fd_result->tcy_uv_gain = mGammaCtrl[33];

  // Facial Size Filter
  for (i = 0; i < mFdResult_Num; i++) {
    int diff = fd_result->faces[i].rect[3] - fd_result->faces[i].rect[1];
    float ratio = static_cast<float>(diff) / 2000.0;
    if (ratio < mFDFilterRatio) {
      int j;
      for (j = i; j < (mFdResult_Num - 1); j++) {
        fd_result->faces[j].rect[0] = fd_result->faces[j + 1].rect[0];
        fd_result->faces[j].rect[1] = fd_result->faces[j + 1].rect[1];
        fd_result->faces[j].rect[2] = fd_result->faces[j + 1].rect[2];
        fd_result->faces[j].rect[3] = fd_result->faces[j + 1].rect[3];
        fd_result->faces[j].score = fd_result->faces[j + 1].score;
        fd_result->faces[j].id = fd_result->faces[j + 1].id;
        fd_result->posInfo[j].rop_dir = fd_result->posInfo[j + 1].rop_dir;
        fd_result->posInfo[j].rip_dir = fd_result->posInfo[j + 1].rip_dir;
        fd_result->faces_type[j] = fd_result->faces_type[j + 1];
      }
      fd_result->faces[j].rect[0] = 0;
      fd_result->faces[j].rect[1] = 0;
      fd_result->faces[j].rect[2] = 0;
      fd_result->faces[j].rect[3] = 0;
      fd_result->faces[j].score = 0;
      fd_result->posInfo[j].rop_dir = 0;
      fd_result->posInfo[j].rip_dir = 0;
      fd_result->number_of_faces--;
      mFdResult_Num--;
      i--;
    }
  }

  for (i = 0; i < mFdResult_Num; i++) {
    mFdResult[i].rect[0] = fd_result->faces[i].rect[0];
    mFdResult[i].rect[1] = fd_result->faces[i].rect[1];
    mFdResult[i].rect[2] = fd_result->faces[i].rect[2];
    mFdResult[i].rect[3] = fd_result->faces[i].rect[3];
    mFdResult[i].score = fd_result->faces[i].score;
    mFdResult[i].rop_dir = fd_result->posInfo[i].rop_dir;
    mFdResult[i].rip_dir = fd_result->posInfo[i].rip_dir;
  }
  for (i = mFdResult_Num; i < MAX_FACE_NUM; i++) {
    mFdResult[i].rect[0] = 0;
    mFdResult[i].rect[1] = 0;
    mFdResult[i].rect[2] = 0;
    mFdResult[i].rect[3] = 0;
    mFdResult[i].score = 0;
    mFdResult[i].rop_dir = 0;
    mFdResult[i].rip_dir = 0;
  }

  return mFdResult_Num;
}

void halFDVT50Base::dumpFDImages(MUINT8* pFDImgBuffer, MUINT8* pFTImgBuffer) {
  char szFileName[100] = {'\0'};
  char szFileName1[100] = {'\0'};
  FILE* pRawFp;
  FILE* pRawFp1;
  int i4WriteCnt;
  static int count = 0;
  int ret = 0;

  if (mDoDumpImage > 1) {
    ret = snprintf(szFileName1, sizeof(szFileName1),
             "/sdcard/FDTest/src_%04dx%04d_%04d_YUV.raw",
             mFDW, mFDH, count);
    SNPRINTF_RETURN_CHECK(ret, MAX_CMD_LEN);
    ret = snprintf(szFileName, sizeof(szFileName),
             "/sdcard/FDTest/dst_%04dx%04d_%04d_RGB.raw",
             mFTWidth, mFTHeight, count);
    SNPRINTF_RETURN_CHECK(ret, MAX_CMD_LEN);
    count++;
  } else {
    ret = snprintf(szFileName1, sizeof(szFileName1),
             "/sdcard/src_%04d_%04d_YUV.raw",
             mFDW, mFDH);
    SNPRINTF_RETURN_CHECK(ret, MAX_CMD_LEN);
    ret = snprintf(szFileName, sizeof(szFileName),
             "/sdcard/dst_%04d_%04d_RGB.raw",
             mFTWidth, mFTHeight);
    SNPRINTF_RETURN_CHECK(ret, MAX_CMD_LEN);
  }
  pRawFp1 = fopen(szFileName1, "wb");
  if (NULL == pRawFp1) {
    MY_LOGD("Can't open file to save RAW Image\n");
    return;
  }
  i4WriteCnt = fwrite(reinterpret_cast<void*>(pFDImgBuffer), 1,
                      (mFDW * mFDH * 2), pRawFp1);
  fflush(pRawFp1);
  fclose(pRawFp1);

  pRawFp = fopen(szFileName, "wb");
  if (NULL == pRawFp) {
    MY_LOGD("Can't open file to save RAW Image\n");
    return;
  }
  i4WriteCnt = fwrite(reinterpret_cast<void*>(pFTImgBuffer), 1,
                      (mFTWidth * mFTHeight * 2), pRawFp);
  fflush(pRawFp);
  fclose(pRawFp);
}

// Dump FD information
void halFDVT50Base::dumpFDParam(MTKFDFTInitInfo& FDFTInitInfo) {
  MY_LOGD("CamId = %d", FDFTInitInfo.CamID);
  MY_LOGD("CameraFOV = %d", FDFTInitInfo.CameraFOV);
  MY_LOGD("FDThreshold = %d", FDFTInitInfo.FDThreshold);
  MY_LOGD("MajorFaceDecision = %d", FDFTInitInfo.MajorFaceDecision);
  MY_LOGD("FDTBufW/H = %d/%d", FDFTInitInfo.FDTBufWidth,
          FDFTInitInfo.FDTBufHeight);

  MY_LOGD("GSensor = %d", FDFTInitInfo.GSensor);
#if (USE_HW_FD) && (HW_FD_SUBVERSION == 2)
  MY_LOGD("FDMINSZ = %d", FDFTInitInfo.FDMINSZ);
#endif
  MY_LOGD("FDVersion = %d, Version = %d", FDFTInitInfo.FDVersion,
          halFDGetVersion());
  MY_LOGD("ModelVersion = %d", FDFTInitInfo.ModelVersion);
}
