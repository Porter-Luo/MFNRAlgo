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

#include "feature/common/faceeffect/FaceDetection/FD5.0/fdvt_hal531.h"
#include <faces.h>
#include <camera_custom_fd.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/utils/std/Aee.h>
#include <mtkcam-interfaces/def/PriorityDefs.h>
#include <sys/prctl.h>
#include <sys/time.h>
#include <sys/resource.h>

CAM_ULOG_DECLARE_MODULE_ID(MOD_FD_HAL);

//****************************//
//-------------------------------------------//
//  Global face detection related parameter  //
//-------------------------------------------//

#define ENABLE_FD_DEBUG_LOG (1)
#define USE_SW_FD_TO_DEBUG (0)
#if (MTKCAM_FDFT_USE_HW == '1') && (USE_SW_FD_TO_DEBUG == 0)
#define USE_HW_FD (1)

#define USE_HW_FD (0)
#endif

#define MHAL_NO_ERROR 0
#define MHAL_INPUT_SIZE_ERROR 1
#define MHAL_UNINIT_ERROR 2
#define MHAL_REINIT_ERROR 3
#define MHAL_UNEXPECTED_ERROR 4

// FD algo parameter predefine
#define MHAL_FDVT_FDBUF_W (400)
#define FD_DRIVER_MAX_WIDTH (640)
#define FD_DRIVER_MAX_HEIGHT (640)

#define DLFD_SMOOTH_PARAM (2)
#define DLFD_SMOOTH_PARAM_BASE (2816)

using NSCam::NSIoPipe::NORMAL;
using NSCam::NSIoPipe::RIGHT;
using NSCam::NSIoPipe::LEFT;
using NSCam::NSIoPipe::FLD_0;
using NSCam::NSIoPipe::FLD_1;
using NSCam::NSIoPipe::FLD_2;
using NSCam::NSIoPipe::FLD_3;
using NSCam::NSIoPipe::FLD_4;
using NSCam::NSIoPipe::FLD_5;
using NSCam::NSIoPipe::FLD_6;
using NSCam::NSIoPipe::FLD_7;
using NSCam::NSIoPipe::FLD_8;
using NSCam::NSIoPipe::FLD_9;
using NSCam::NSIoPipe::FLD_10;
using NSCam::NSIoPipe::FLD_11;

static std::mutex gLock;
static int gGenderDebug = 0;
//****************************//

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
#define MY_SYSDUMP(fmt, arg...) \
  NSCam::Utils::Aee::triggerAeeWarning(LOG_TAG, NULL, fmt, ##arg);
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
 * static function
 ********************************************************************************/
void* halFDVT531::onBGThreadLoop(void* arg) {
  halFDVT531* _this = reinterpret_cast<halFDVT531*>(arg);
  while (1) {
    ::sem_wait(&(_this->mSemBGExec));
    {
      if (_this->mBGStop) {
        ::sem_post(&(_this->mSemBGIdle));
        break;
      }
      std::lock_guard<std::mutex> _l(_this->mThreadSyncMutex);
      _this->mpFDAdapter->FDVTMainPostPhase();
      _this->mBGBusy = false;
      ::sem_post(&(_this->mSemBGIdle));
    }
  }
  return NULL;
}

/*******************************************************************************
 * callback
 ********************************************************************************/
void FDVTCallback531(EGNParams<FDVTConfig>& rParams) {
  halFDVT531* pFDHal = reinterpret_cast<halFDVT531*>(rParams.mpCookie);
  pFDHal->handleFDCallback(rParams);
  return;
}

// internal function
bool halFDVT531::handleFDCallback(EGNParams<FDVTConfig>& rParams) {
  std::lock_guard<std::mutex> lock(mDriverLock);
  if (rParams.mEGNConfigVec.size() > 0 && !isTimeout) {
    // HW face detection callback
    if (rParams.mEGNConfigVec[0].FD_MODE == NSCam::NSIoPipe::FDMODE) {
      handleHWFaceResult(rParams.mEGNConfigVec[0]);
      prepareHWAttribute();
      if (isHWAttributeNeeded()) {
        mFldDir = mAttDir = mFDDir;
        if (doHWAttribute() != MHAL_NO_ERROR) {
          MY_LOGE("HW attribute enque fail!");
          callbackNotify();
        }
      } else {
        // no need to do hw attribute, continue to doing FLD
        prepareHWLandmark();
        if (fldNum > 0) {
          if (doHWFaceLandmark() != MHAL_NO_ERROR) {
            MY_LOGE("HW landmark enque fail!");
            callbackNotify();
          }
        } else {
          // no need to do hw landmark, notify fd thread
          callbackNotify();
        }
      }
    // HW face landmark callback
    } else if (rParams.mEGNConfigVec[0].FD_MODE == NSCam::NSIoPipe::FLDMODE) {
      handleHWLandmarkResult(rParams.mEGNConfigVec[0]);
      mpFDAdapter->FDVTMainJoinHWFLD(mFLDResultbuf, fldNum);
      callbackNotify();
    // HW face attribute callback
    } else {
      handleHWAttributeResult(rParams.mEGNConfigVec[0], attributeTask);
      attributeTask++;
      if (attributeTask < mAIEAttrTask[AIE_ATTR_TYPE_GENDER]) {
        if (doHWAttribute() != MHAL_NO_ERROR) {
          MY_LOGE("HW attribute enque fail!");
          callbackNotify();
        }
      } else {
        // reset task
        attributeTask = 0;
        mpFDAdapter->FDVTMainJoinPhase(mbufStatus[AIE_ATTR_TYPE_GENDER],
                                       mgender_FM, 4);
        prepareHWLandmark();
        if (fldNum > 0) {
          if (doHWFaceLandmark() != MHAL_NO_ERROR) {
            MY_LOGE("HW landmark enque fail!");
            callbackNotify();
          }
        } else {
          // no need to do hw landmark, notify fd thread
          callbackNotify();
        }
      }
    }
  } else {
    MY_LOGW("FD HW timeout and reset, deprecate this callback");
    MY_SYSDUMP("FD HW timeout and reset");
  }
  // reset timeout flag
  isTimeout = false;
  return true;
}
//

/*******************************************************************************
 * Public API
 ********************************************************************************/
halFDBase* halFDVT531::getInstance() {
  MY_LOGD("[getInstance()] halFDVT531");
  std::lock_guard<std::mutex> _l(gLock);
  halFDBase* pHalFD;

  pHalFD = new halFDVT531();

  return pHalFD;
}

void halFDVT531::destroyInstance() {
  std::lock_guard<std::mutex> _l(gLock);
  delete this;
}

halFDVT531::halFDVT531() {
  mpMTKFDVTObj = NULL;

  mFDW = 0;
  mFDH = 0;
  mInited = 0;
  mDoDumpImage = 0;
  mFDRefresh = 3;
  mBGStop = 0;
  mFldDir = NSCam::NSIoPipe::DEGREE_0;
  mAttDir = NSCam::NSIoPipe::DEGREE_0;
  mFDDir = NSCam::NSIoPipe::DEGREE_0;
  mpFDStream = nullptr;
  mworkbufList = nullptr;
  pfd_cal_data = nullptr;
  pFDOption = nullptr;
}

halFDVT531::~halFDVT531() {
  mFDW = 0;
  mFDH = 0;

  mpMTKFDVTObj = NULL;
}

MINT32
halFDVT531::halFDGetVersion() {
  return HAL_FD_VER_HW531;
}

void halFDVT531::prepareHWLandmark() {
  fldNum = 0;
  mpFDAdapter->FDVTMainROIforHWFLD(mFLDWorkbuf, &fldNum);
}

MINT32 halFDVT531::doHWFaceLandmark() {
  mFdvtParams_fld.mpEngineID = NSCam::NSIoPipe::eFDVT;
  mFdvtParams_fld.mpfnCallback = FDVTCallback531;
  mFdvtParams_fld.mpCookie = this;

  mFdvtParams_fld.mEGNConfigVec.at(0).FD_MODE = NSCam::NSIoPipe::FLDMODE;
  mFdvtParams_fld.mEGNConfigVec.at(0).SRC_IMG_WIDTH = mFDW;
  mFdvtParams_fld.mEGNConfigVec.at(0).SRC_IMG_HEIGHT = mFDH;
  mFdvtParams_fld.mEGNConfigVec.at(0).SRC_IMG_STRIDE = mFDStride;
  mFdvtParams_fld.mEGNConfigVec.at(0).FD_Y = mFD_Y;
  mFdvtParams_fld.mEGNConfigVec.at(0).fld_num_face = fldNum;
  mFdvtParams_fld.mEGNConfigVec.at(0).SRC_IMG_FMT =
    NSCam::NSIoPipe::FMT_YUV420_1P;

  if (fldNum > mMaxFLDNum) {
    MY_LOGE("fldNum(%d) > mMaxFLDNum(%d)", fldNum, mMaxFLDNum);
    mFdvtParams_fld.mEGNConfigVec.at(0).fld_num_face = mMaxFLDNum;
    fldNum = mMaxFLDNum;
  }

  for (int i = 0; i < fldNum; ++i) {
    NSCam::NSIoPipe::FDVTROI roi;
    roi.x1 = mFLDWorkbuf[i][0];
    roi.y1 = mFLDWorkbuf[i][1];
    roi.x2 = mFLDWorkbuf[i][2];
    roi.y2 = mFLDWorkbuf[i][3];
    mFdvtParams_fld.mEGNConfigVec.at(0).fld_input[i].fld_in_crop = roi;
    auto& fld_in_rip =
      mFdvtParams_fld.mEGNConfigVec.at(0).fld_input[i].fld_in_rip;
    auto& fld_in_rop =
      mFdvtParams_fld.mEGNConfigVec.at(0).fld_input[i].fld_in_rop;
    switch (mFLDWorkbuf[i][4]) {
      case 0:
        fld_in_rip = FLD_0;
        break;
      case 1:
        fld_in_rip = FLD_1;
        break;
      case 2:
        fld_in_rip = FLD_2;
        break;
      case 3:
        fld_in_rip = FLD_3;
        break;
      case 4:
        fld_in_rip = FLD_4;
        break;
      case 5:
        fld_in_rip = FLD_5;
        break;
      case 6:
        fld_in_rip = FLD_6;
        break;
      case 7:
        fld_in_rip = FLD_7;
        break;
      case 8:
        fld_in_rip = FLD_8;
        break;
      case 9:
        fld_in_rip = FLD_9;
        break;
      case 10:
        fld_in_rip = FLD_10;
        break;
      case 11:
        fld_in_rip = FLD_11;
        break;
      default:
        fld_in_rip = FLD_0;
        break;
    }
    switch (mFLDWorkbuf[i][5]) {
      case 0:
        fld_in_rop = NORMAL;
        break;
      case 1:
        fld_in_rop = RIGHT;
        break;
      case 2:
        fld_in_rop = LEFT;
        break;
      default:
        fld_in_rop = NORMAL;
        break;
    }
  }

  bool ret = mpFDStream->EGNenque(mFdvtParams_fld);
  if (!ret) {
    MY_LOGE("HW Landmark enque fail!");
    return MHAL_DRIVER_ERROR;
  }
  return MHAL_NO_ERROR;
}

void halFDVT531::handleHWLandmarkResult(const FDVTConfig& fldResult) {
  // convert driver output to algo input
  for (int i = 0; i < fldNum; ++i) {
    mFLDResultbuf[i][0] =
      fldResult.fld_result[i].fld_landmark[0].x;
    mFLDResultbuf[i][1] =
      fldResult.fld_result[i].fld_landmark[0].y;
    mFLDResultbuf[i][2] =
      fldResult.fld_result[i].fld_landmark[1].x;
    mFLDResultbuf[i][3] =
      fldResult.fld_result[i].fld_landmark[1].y;
    mFLDResultbuf[i][4] =
      fldResult.fld_result[i].fld_landmark[2].x;
    mFLDResultbuf[i][5] =
      fldResult.fld_result[i].fld_landmark[2].y;
    mFLDResultbuf[i][6] =
      fldResult.fld_result[i].fld_landmark[3].x;
    mFLDResultbuf[i][7] =
      fldResult.fld_result[i].fld_landmark[3].y;
    mFLDResultbuf[i][8] =
      fldResult.fld_result[i].fld_landmark[4].x;
    mFLDResultbuf[i][9] =
      fldResult.fld_result[i].fld_landmark[4].y;
    mFLDResultbuf[i][10] =
      fldResult.fld_result[i].fld_landmark[5].x;
    mFLDResultbuf[i][11] =
      fldResult.fld_result[i].fld_landmark[5].y;
    mFLDResultbuf[i][12] =
      fldResult.fld_result[i].fld_landmark[6].x;
    mFLDResultbuf[i][13] =
      fldResult.fld_result[i].fld_landmark[6].y;
    mFLDResultbuf[i][14] =
      fldResult.fld_result[i].fld_landmark[7].x;
    mFLDResultbuf[i][15] =
      fldResult.fld_result[i].fld_landmark[7].y;
    mFLDResultbuf[i][16] =
      fldResult.fld_result[i].fld_landmark[8].x;
    mFLDResultbuf[i][17] =
      fldResult.fld_result[i].fld_landmark[8].y;
    mFLDResultbuf[i][18] =
      fldResult.fld_result[i].fld_landmark[9].x;
    mFLDResultbuf[i][19] =
      fldResult.fld_result[i].fld_landmark[9].y;
    mFLDResultbuf[i][20] =
      fldResult.fld_result[i].fld_landmark[10].x;
    mFLDResultbuf[i][21] =
      fldResult.fld_result[i].fld_landmark[10].y;
    mFLDResultbuf[i][22] =
      fldResult.fld_result[i].fld_out_rop;
    mFLDResultbuf[i][23] =
      fldResult.fld_result[i].fld_out_rip;
    mFLDResultbuf[i][24] =
      fldResult.fld_result[i].confidence;
    mFLDResultbuf[i][25] =
      fldResult.fld_result[i].blinkscore;
  }
}

bool halFDVT531::isHWAttributeNeeded() {
  if (!pFDOption) {
    return false;
  }
  return (pFDOption->doGender || pFDOption->doPose) && !misSecureFD
        && mAIEAttrTask[AIE_ATTR_TYPE_GENDER] > 0
        && mFDStatus == HalFDStatus::FULL;
}

void halFDVT531::prepareHWAttribute() {
  if (!pFDOption) {
    return;
  }
  PreAttr_param param;
  param.FDOps = pFDOption;
  param.fd_cal_data = pfd_cal_data;
  param.isSecureFD = misSecureFD;
  param.gammaCtrl = mGammaCtrl;
  param.workbufList = mworkbufList;
  param.patchSize = mpatchSize;
  param.AIEAttrTask = mAIEAttrTask;
  if (mpFDAdapter != nullptr) {
    mpFDAdapter->preAttr(&param, mtodoList, mbufStatus);
  } else {
    MY_LOGE("mpFDAdapter is nullptr!!!");
  }
  if (mAIEAttrTask[AIE_ATTR_TYPE_GENDER] >= MAX_CROP_NUM) {
    MY_LOGF("mAIEAttrTask[AIE_ATTR_TYPE_GENDER] >= MAX_CROP_NUM(%d)",
            MAX_CROP_NUM);
  }
}

MINT32 halFDVT531::doHWAttribute() {
  int attr = AIE_ATTR_TYPE_GENDER;
  int task = attributeTask;
  if (mtodoList[attr][task] < MAX_CROP_NUM) {
    int psz = mpatchSize[mtodoList[attr][task]];
    if (psz == 0) {
      callbackNotify();
      return MHAL_NO_ERROR;
    }
    if (mtodoList[attr][task] >= MAX_CROP_NUM) {
      MY_LOGF("mtodoList[attr][task] = %u is bigger than MAX_CROP_NUM, "
        "need ALGO check", mtodoList[attr][task]);
    }
    {
      mFdvtParams_attr.mpEngineID = NSCam::NSIoPipe::eFDVT;
      mFdvtParams_attr.mpfnCallback = FDVTCallback531;
      mFdvtParams_attr.mpCookie = this;

      mFdvtParams_attr.mEGNConfigVec.at(0).FD_MODE =
                               NSCam::NSIoPipe::ATTRIBUTEMODE;
      mFdvtParams_attr.mEGNConfigVec.at(0).SRC_IMG_FMT =
        NSCam::NSIoPipe::FMT_YUV420_1P;

      mFdvtParams_attr.mEGNConfigVec.at(0).SRC_IMG_WIDTH = mFDW;
      mFdvtParams_attr.mEGNConfigVec.at(0).SRC_IMG_STRIDE = mFDStride;
      mFdvtParams_attr.mEGNConfigVec.at(0).SRC_IMG_HEIGHT = mFDH;
      mFdvtParams_attr.mEGNConfigVec.at(0).INPUT_ROTATE_DEGREE = mAttDir;
      mFdvtParams_attr.mEGNConfigVec.at(0).enROI = true;
      mFdvtParams_attr.mEGNConfigVec.at(0).src_roi.x1 =
        mworkbufList[mtodoList[attr][task]][0];
      mFdvtParams_attr.mEGNConfigVec.at(0).src_roi.y1 =
        mworkbufList[mtodoList[attr][task]][1];
      mFdvtParams_attr.mEGNConfigVec.at(0).src_roi.x2 =
        mworkbufList[mtodoList[attr][task]][2];
      mFdvtParams_attr.mEGNConfigVec.at(0).src_roi.y2 =
        mworkbufList[mtodoList[attr][task]][3];
      mFdvtParams_attr.mEGNConfigVec.at(0).enPadding = true;
      mFdvtParams_attr.mEGNConfigVec.at(0).src_padding.left =
        mworkbufList[mtodoList[attr][task]][4];
      mFdvtParams_attr.mEGNConfigVec.at(0).src_padding.up =
        mworkbufList[mtodoList[attr][task]][5];
      mFdvtParams_attr.mEGNConfigVec.at(0).src_padding.right =
        mworkbufList[mtodoList[attr][task]][6];
      mFdvtParams_attr.mEGNConfigVec.at(0).src_padding.down =
        mworkbufList[mtodoList[attr][task]][7];
      mFdvtParams_attr.mEGNConfigVec.at(0).FD_Y = mFD_Y;
      mFdvtParams_attr.mEGNConfigVec.at(0).FD_UV = mFD_UV;

      bool ret = mpFDStream->EGNenque(mFdvtParams_attr);
      if (!ret) {
        MY_LOGE("HW attribute enque fail!");
        return MHAL_DRIVER_ERROR;
      }
    }
  } else {
    MY_LOGF("mtodoList[attr][task] >= MAX_CROP_NUM(%d)", MAX_CROP_NUM);
  }
  return MHAL_NO_ERROR;
}

void halFDVT531::handleHWAttributeResult(
  const FDVTConfig& attrResult,
  const int task
) {
  int attr = AIE_ATTR_TYPE_GENDER;

  mgender_FM[mtodoList[attr][task]][0] =
    attrResult.pATTRIBUTEOUTPUT->MERGED_GENDER_RESULT.RESULT[0];
  mgender_FM[mtodoList[attr][task]][1] =
    attrResult.pATTRIBUTEOUTPUT->MERGED_GENDER_RESULT.RESULT[1];
  mgender_FM[mtodoList[attr][task]][2] =
    attrResult.pATTRIBUTEOUTPUT->MERGED_RACE_RESULT.RESULT[0];
  mgender_FM[mtodoList[attr][task]][3] =
    attrResult.pATTRIBUTEOUTPUT->MERGED_RACE_RESULT.RESULT[1];
  mgender_FM[mtodoList[attr][task]][4] =
    attrResult.pATTRIBUTEOUTPUT->MERGED_RACE_RESULT.RESULT[2];
  mgender_FM[mtodoList[attr][task]][5] =
    attrResult.pATTRIBUTEOUTPUT->MERGED_IS_INDIAN_RESULT.RESULT[0];
  mgender_FM[mtodoList[attr][task]][6] =
    attrResult.pATTRIBUTEOUTPUT->MERGED_IS_INDIAN_RESULT.RESULT[1];
  mgender_FM[mtodoList[attr][task]][7] =
    attrResult.pATTRIBUTEOUTPUT->MERGED_AGE_RESULT.RESULT[0];
  mbufStatus[attr][mtodoList[attr][task]] = 2;
}

MINT32 halFDVT531::doHWFaceDetection(void* pCal_Data, void* pOption) {
  pfd_cal_data = reinterpret_cast<fd_cal_struct*>(pCal_Data);
  pFDOption = reinterpret_cast<FdOptions*>(pOption);

  mFdvtParams_face.mpEngineID = NSCam::NSIoPipe::eFDVT;
  mFdvtParams_face.mpfnCallback = FDVTCallback531;
  mFdvtParams_face.mpCookie = this;

  mFdvtParams_face.mEGNConfigVec.at(0).FD_MODE = NSCam::NSIoPipe::FDMODE;
  mFdvtParams_face.mEGNConfigVec.at(0).SRC_IMG_WIDTH = mFDW;
  mFdvtParams_face.mEGNConfigVec.at(0).SRC_IMG_STRIDE = mFDStride;
  mFdvtParams_face.mEGNConfigVec.at(0).SRC_IMG_HEIGHT = mFDH;
  mFdvtParams_face.mEGNConfigVec.at(0).SRC_IMG_FMT =
    NSCam::NSIoPipe::FMT_YUV420_1P;
  mFdvtParams_face.mEGNConfigVec.at(0).FD_Y = mFD_Y;
  mFdvtParams_face.mEGNConfigVec.at(0).FD_UV = mFD_UV;
  // dynamic pyramid
  mFdvtParams_face.mEGNConfigVec.at(0).pyramid_base_width =
    (misSecureFD)? 480 : pFDOption->pyramid_size;
  mFdvtParams_face.mEGNConfigVec.at(0).pyramid_base_height =
    mFdvtParams_face.mEGNConfigVec.at(0).pyramid_base_width * mFDH / mFDW;
  mFdvtParams_face.mEGNConfigVec.at(0).number_of_pyramid =
    (misSecureFD)? 3 : pFDOption->pyramid_num;

  if (pFDOption->doROIFD) {
    mFdvtParams_face.mEGNConfigVec.at(0).enROI = true;
    mFdvtParams_face.mEGNConfigVec.at(0).src_roi.x1 = pFDOption->ROIFDinfo[0];
    mFdvtParams_face.mEGNConfigVec.at(0).src_roi.y1 = pFDOption->ROIFDinfo[1];
    mFdvtParams_face.mEGNConfigVec.at(0).src_roi.x2 = pFDOption->ROIFDinfo[2];
    mFdvtParams_face.mEGNConfigVec.at(0).src_roi.y2 = pFDOption->ROIFDinfo[3];
    mFdvtParams_face.mEGNConfigVec.at(0).enPadding = false;
    mFdvtParams_face.mEGNConfigVec.at(0).src_padding.left = 0;
    mFdvtParams_face.mEGNConfigVec.at(0).src_padding.up = 0;
    mFdvtParams_face.mEGNConfigVec.at(0).src_padding.right = 0;
    mFdvtParams_face.mEGNConfigVec.at(0).src_padding.down = 0;
  } else {
    mFdvtParams_face.mEGNConfigVec.at(0).enROI = false;
    mFdvtParams_face.mEGNConfigVec.at(0).src_roi.x1 = 0;
    mFdvtParams_face.mEGNConfigVec.at(0).src_roi.y1 = 0;
    mFdvtParams_face.mEGNConfigVec.at(0).src_roi.x2 = 0;
    mFdvtParams_face.mEGNConfigVec.at(0).src_roi.y2 = 0;
    mFdvtParams_face.mEGNConfigVec.at(0).enPadding = false;
    mFdvtParams_face.mEGNConfigVec.at(0).src_padding.left = 0;
    mFdvtParams_face.mEGNConfigVec.at(0).src_padding.up = 0;
    mFdvtParams_face.mEGNConfigVec.at(0).src_padding.right = 0;
    mFdvtParams_face.mEGNConfigVec.at(0).src_padding.down = 0;
  }

  switch (pfd_cal_data->current_feature_index) {
    case 1:
    case 2:
    case 3:
      mFDDir = mFdvtParams_face.mEGNConfigVec.at(0).INPUT_ROTATE_DEGREE =
        NSCam::NSIoPipe::DEGREE_0;
      break;
    case 4:
    case 6:
    case 8:
      mFDDir = mFdvtParams_face.mEGNConfigVec.at(0).INPUT_ROTATE_DEGREE =
        NSCam::NSIoPipe::DEGREE_90;
      break;
    case 5:
    case 7:
    case 9:
      mFDDir = mFdvtParams_face.mEGNConfigVec.at(0).INPUT_ROTATE_DEGREE =
        NSCam::NSIoPipe::DEGREE_270;
      break;
    case 10:
    case 11:
    case 12:
      mFDDir = mFdvtParams_face.mEGNConfigVec.at(0).INPUT_ROTATE_DEGREE =
        NSCam::NSIoPipe::DEGREE_180;
      break;
    default:
      MY_LOGW("error fd direction : %d", pfd_cal_data->current_feature_index);
      mFDDir = mFdvtParams_face.mEGNConfigVec.at(0).INPUT_ROTATE_DEGREE =
        NSCam::NSIoPipe::DEGREE_0;
      break;
  }
  mFdvtParams_face.mEGNConfigVec.at(0).
    pFDOUTPUT->PYRAMID0_RESULT.fd_partial_result = 0;
  mFdvtParams_face.mEGNConfigVec.at(0).
    pFDOUTPUT->PYRAMID1_RESULT.fd_partial_result = 0;
  mFdvtParams_face.mEGNConfigVec.at(0).
    pFDOUTPUT->PYRAMID2_RESULT.fd_partial_result = 0;

  bool ret = mpFDStream->EGNenque(mFdvtParams_face);
  if (!ret) {
    MY_LOGE("HW face detection enque fail!");
    return MHAL_DRIVER_ERROR;
  }
  return MHAL_NO_ERROR;
}

void halFDVT531::handleHWFaceResult(const FDVTConfig& faceResult) {
  auto handleFDResult = [&](NSCam::NSIoPipe::FDRESULT& DrvResult,
                            int Idx) -> int {
    MUINT32 i = 0, j = 0;
    for (i = Idx; i < (DrvResult.fd_partial_result + Idx); i++, j++) {
#define CLIP(_x, min, max) _x<min ? min : _x> max ? max : _x
      pfd_cal_data->face_candi_pos_x0[i] = DrvResult.anchor_x0[j];
      pfd_cal_data->face_candi_pos_y0[i] = DrvResult.anchor_y0[j];
      pfd_cal_data->face_candi_pos_x1[i] = DrvResult.anchor_x1[j];
      pfd_cal_data->face_candi_pos_y1[i] = DrvResult.anchor_y1[j];

      pfd_cal_data->fld_leye_x0[i] = DrvResult.rip_landmark_score0[j];
      pfd_cal_data->fld_leye_y0[i] = DrvResult.rip_landmark_score1[j];
      pfd_cal_data->fld_leye_x1[i] = DrvResult.rip_landmark_score2[j];
      pfd_cal_data->fld_leye_y1[i] = DrvResult.rip_landmark_score3[j];
      pfd_cal_data->fld_reye_x0[i] = DrvResult.rip_landmark_score4[j];
      pfd_cal_data->fld_reye_y0[i] = DrvResult.rip_landmark_score5[j];
      pfd_cal_data->fld_reye_x1[i] = DrvResult.rip_landmark_score6[j];
      pfd_cal_data->fld_reye_y1[i] = DrvResult.rop_landmark_score0[j];
      pfd_cal_data->fld_nose_x[i] = DrvResult.rop_landmark_score1[j];
      pfd_cal_data->fld_nose_y[i] = DrvResult.rop_landmark_score2[j];

      //
      pfd_cal_data->face_reliabiliy_value[i] = DrvResult.anchor_score[j] + 3600;
      pfd_cal_data->display_flag[i] = (kal_bool)1;
      pfd_cal_data->face_feature_set_index[i] =
          pfd_cal_data->current_feature_index;
      pfd_cal_data->rip_dir[i] = pfd_cal_data->current_feature_index;
      pfd_cal_data->rop_dir[i] = 0;
      pfd_cal_data->result_type[i] = GFD_RST_TYPE;
    }
    return i;
  };
  int FaceNum = 0;
  FaceNum = handleFDResult(faceResult.pFDOUTPUT->PYRAMID0_RESULT, FaceNum);
  FaceNum = handleFDResult(faceResult.pFDOUTPUT->PYRAMID1_RESULT, FaceNum);
  FaceNum = handleFDResult(faceResult.pFDOUTPUT->PYRAMID2_RESULT, FaceNum);
  if (FaceNum != faceResult.pFDOUTPUT->FD_TOTAL_NUM) {
    MY_LOGW("please check face pyramid total num(%d) != FD_TOTAL_NUM(%d)",
            FaceNum, faceResult.pFDOUTPUT->FD_TOTAL_NUM);
    MY_LOGW("Pyramid0 : %d, Pyramid1 : %d, Pyramid2 : %d",
            faceResult.pFDOUTPUT->PYRAMID0_RESULT.fd_partial_result,
            faceResult.pFDOUTPUT->PYRAMID1_RESULT.fd_partial_result,
            faceResult.pFDOUTPUT->PYRAMID2_RESULT.fd_partial_result);
  }
}

MINT32 halFDVT531::halFDDoByVersion(
  void* pCal_Data,
  void* pOption
) {
  if (mpFDAdapter == nullptr) {
    MY_LOGE("mpFDAdapter is nullptr!!!");
    return MHAL_INIT_ERROR;
  }
  if (mFDStatus != HalFDStatus::OT && mIsNeedHWFD == true) {
    auto err = waitCallback();
    if (err != MHAL_NO_ERROR) {
      return err;
    }
  } else {
    // OT flow, skip all HW operation, only do algo part
    // maybe multi-cam OT mode, or pyramid_num = 0 (no need to do HWFD)
    pfd_cal_data = reinterpret_cast<fd_cal_struct*>(pCal_Data);
    pFDOption = reinterpret_cast<FdOptions*>(pOption);

    if (!pfd_cal_data || !pFDOption) {
      MY_LOGE("Unexpected nullptr! (pfd_cal_data、pFDOption)");
      return MHAL_UNEXPECTED_ERROR;
    }

    prepareHWAttribute();
    if (isHWAttributeNeeded()) {
      doHWAttribute();
    } else {
      prepareHWLandmark();
      if (fldNum > 0) {
        doHWFaceLandmark();
      } else {
        // no need to do FLD, notify callback directly
        callbackNotify();
      }
    }

    auto err = waitCallback();
    if (err != MHAL_NO_ERROR) {
      return err;
    }
  }
  // Calcualte statistics & skin map
  mpFDAdapter->FDVTMainPostPhase();
  // Join fd result
  mpFDAdapter->FDVTMainJoinPhase(mbufStatus[AIE_ATTR_TYPE_POSE], mgender_FM,
                                    -1);
  // reset pointer
  pfd_cal_data = nullptr;
  pFDOption = nullptr;

  return MHAL_NO_ERROR;
}

MINT32
halFDVT531::allocateWorkingBuffer() {
  // HW attribute working buffer
  mworkbufList =
    reinterpret_cast<uint16_t**>(malloc(sizeof(uint16_t*) * MAX_CROP_NUM));
  if (mworkbufList == nullptr) {
    MY_LOGE("Allocate working buffer failed!");
    return MFALSE;
  }
  // crx0 cry0 crx1 cry1 padL padT padR padB
  for (int i = 0; i < MAX_CROP_NUM; i++)
    mworkbufList[i] =
      reinterpret_cast<uint16_t*>(malloc(sizeof(uint16_t) * 8));
  return MTRUE;
}

void halFDVT531::deallocateWorkingBuffer() {
  if (mworkbufList) {
    for (int i = 0; i < MAX_CROP_NUM; i++)
      free(mworkbufList[i]);
    free(mworkbufList);
    mworkbufList = nullptr;
  }
}

MUINT32
halFDVT531::initFDDriver(MUINT32 fdW) {
  mpFDStream =
      NSCam::NSIoPipe::NSEgn::IEgnStream<FDVTConfig>::createInstance(LOG_TAG);

  if (mpFDStream == nullptr) {
    MY_LOGF("Create FD Driver instance failed!");
    return 0;
  }

  INITParams<FDVTConfig> InitParams;
  InitParams.srcImg_maxWidth = fdW;
  InitParams.srcImg_maxHeight = fdW * 1.5;
  InitParams.feature_threshold = (-64);
  InitParams.pyramid_width = 640;
  InitParams.pyramid_height = 640;
  InitParams.isFdvtSecure = misSecureFD;
  mpFDStream->init(InitParams);

  // initialize hw face config & result
  mFdvtParams_face.mEGNConfigVec.resize(1);
  mFdvtParams_face.mEGNConfigVec.at(0).pFDOUTPUT =
    new NSCam::NSIoPipe::FD_RESULT;
  mFdvtParams_face.mEGNConfigVec.at(0).pATTRIBUTEOUTPUT =
    new NSCam::NSIoPipe::ATTRIBUTE_RESULT;
  mFdvtParams_face.mEGNConfigVec.at(0).pPOSEOUTPUT =
    new NSCam::NSIoPipe::POSE_RESULT;
  // initialize hw attribute config & result
  mFdvtParams_attr.mEGNConfigVec.resize(1);
  mFdvtParams_attr.mEGNConfigVec.at(0).pFDOUTPUT =
    new NSCam::NSIoPipe::FD_RESULT;
  mFdvtParams_attr.mEGNConfigVec.at(0).pATTRIBUTEOUTPUT =
    new NSCam::NSIoPipe::ATTRIBUTE_RESULT;
  mFdvtParams_attr.mEGNConfigVec.at(0).pPOSEOUTPUT =
    new NSCam::NSIoPipe::POSE_RESULT;
  // initialize hw face landmark config & result
  mFdvtParams_fld.mEGNConfigVec.resize(1);
  mFdvtParams_fld.mEGNConfigVec.at(0).fld_input =
    new NSCam::NSIoPipe::FLD_CROP_RIP_ROP[InitParams.landmark_count];
  mFdvtParams_fld.mEGNConfigVec.at(0).fld_result =
    new NSCam::NSIoPipe::FLD_RESULT[InitParams.landmark_count];

  for (int i = 0; i < InitParams.landmark_count; ++i) {
     mFdvtParams_fld.mEGNConfigVec.at(0).fld_result[i].fld_landmark =
       new struct NSCam::NSIoPipe::FLD_LANDMARK[11];  // 11 landmark points
  }
  mMaxFLDNum = InitParams.landmark_count;
  MY_LOGD("Max FLD Num: %d", mMaxFLDNum);

  return InitParams.fd_version;
}

struct tuning_para* halFDVT531::getTuningParaByVersion() {
  return &tuning_531;
}

void halFDVT531::createBGThread() {
  pthread_create(&mBGThread, NULL, onBGThreadLoop, this);
  pthread_setname_np(mBGThread, "FDV53_BGThread");
}

void halFDVT531::uninitFDDriver() {
  mpFDStream->uninit();
  mpFDStream->destroyInstance(LOG_TAG);
  delete mFdvtParams_face.mEGNConfigVec.at(0).pFDOUTPUT;
  delete mFdvtParams_face.mEGNConfigVec.at(0).pATTRIBUTEOUTPUT;
  delete mFdvtParams_face.mEGNConfigVec.at(0).pPOSEOUTPUT;

  delete mFdvtParams_attr.mEGNConfigVec.at(0).pFDOUTPUT;
  delete mFdvtParams_attr.mEGNConfigVec.at(0).pATTRIBUTEOUTPUT;
  delete mFdvtParams_attr.mEGNConfigVec.at(0).pPOSEOUTPUT;

  delete[] mFdvtParams_fld.mEGNConfigVec.at(0).fld_input;
  for (int i = 0; i < mMaxFLDNum; ++i) {
    delete[] mFdvtParams_fld.mEGNConfigVec.at(0).fld_result[i].fld_landmark;
  }
  delete[] mFdvtParams_fld.mEGNConfigVec.at(0).fld_result;
}

MUINT32
halFDVT531::getFDVersionForInit() {
  return MTKCAM_HWFD_MAIN_VERSION * 10 + 32;
}

void
halFDVT531::callbackNotify() {
  // lock is acquired at handleFDCallback
  semaphoreCount++;
  MY_LOGD_IF(mLogLevel, "Driver callback, notify FD thread.");
  mFDCond.notify_one();
}

MINT32
halFDVT531::waitCallback() {
  std::unique_lock<std::mutex> lock(mDriverLock);
  // reset timeout flag
  isTimeout = false;
  while (semaphoreCount == 0) {
    MY_LOGD_IF(mLogLevel, "FD thread wait for notification...");
    std::cv_status err = mFDCond.wait_for(lock,
                         std::chrono::seconds(2));  // wait 2 sec if time out
    if (std::cv_status::no_timeout != err) {
      // error handling
      MY_LOGE("FD HW face detection timeout...please check...");
      isTimeout = true;
      return MHAL_DRIVER_ERROR;
    }
  }
  semaphoreCount--;
  MY_LOGD_IF(mLogLevel, "FD thread get notification, keep executing...");
  return MHAL_NO_ERROR;
}
