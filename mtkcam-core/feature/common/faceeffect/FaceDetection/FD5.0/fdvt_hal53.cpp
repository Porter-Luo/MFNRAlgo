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

#include "feature/common/faceeffect/FaceDetection/FD5.0/fdvt_hal53.h"
#include <faces.h>
#include <camera_custom_fd.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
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

#undef MAX_FACE_NUM
#define MAX_FACE_NUM 15

// FD algo parameter predefine
#define MHAL_FDVT_FDBUF_W (400)
#define FD_DRIVER_MAX_WIDTH (640)
#define FD_DRIVER_MAX_HEIGHT (640)

#define DLFD_SMOOTH_PARAM (2)
#define DLFD_SMOOTH_PARAM_BASE (2816)

// static MUINT32 __unused image_width_array[FD_SCALES]  = {400, 320, 258, 214,
// 180, 150, 126, 104, 88, 74, 62, 52, 42, 34}; static MUINT32 __unused
// image_height_array[FD_SCALES] = {300, 240, 194, 162, 136, 114, 96, 78, 66,
// 56, 48, 40, 32, 26};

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

/*******************************************************************************
 * static function
 ********************************************************************************/
void* halFDVT53::onBGThreadLoop(void* arg) {
  halFDVT53* _this = reinterpret_cast<halFDVT53*>(arg);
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
void FDVTCallback53(EGNParams<FDVTConfig>& rParams) {
  halFDVT53* pFDHal = reinterpret_cast<halFDVT53*>(rParams.mpCookie);
  pFDHal->handleFDCallback(rParams);
  return;
}

// internal function
bool halFDVT53::handleFDCallback(EGNParams<FDVTConfig>& rParams) {
  std::lock_guard<std::mutex> _l(mDriverLock);
  if (rParams.mEGNConfigVec.size() > 0) {
    if (rParams.mEGNConfigVec[0].FD_MODE == NSCam::NSIoPipe::FDMODE) {
      mFdvtDrvResult = rParams.mEGNConfigVec[0];
      mFDCond.notify_one();
    } else {
      mAttDrvResult = rParams.mEGNConfigVec[0];
      mAttrCond.notify_one();
    }
  }

  return true;
}
//

/*******************************************************************************
 * Public API
 ********************************************************************************/
halFDBase* halFDVT53::getInstance() {
  MY_LOGD("[getInstance()] halFDVT53");
  std::lock_guard<std::mutex> _l(gLock);
  halFDBase* pHalFD;

  pHalFD = new halFDVT53();

  return pHalFD;
}

void halFDVT53::destroyInstance() {
  std::lock_guard<std::mutex> _l(gLock);
  delete this;
}

halFDVT53::halFDVT53() {
  mpMTKFDVTObj = NULL;

  mFDW = 0;
  mFDH = 0;
  mInited = 0;
  mDoDumpImage = 0;
  mFDRefresh = 3;
  mBGStop = 0;
  mAttDir = NSCam::NSIoPipe::DEGREE_0;
  mFDDir = NSCam::NSIoPipe::DEGREE_0;
  mpFDStream = nullptr;
  mworkbufList = nullptr;
}

halFDVT53::~halFDVT53() {
  mFDW = 0;
  mFDH = 0;

  mpMTKFDVTObj = NULL;
}

MINT32
halFDVT53::halFDGetVersion() {
  return HAL_FD_VER_HW53;
}

MINT32 halFDVT53::doHWAttribute() {
  std::cv_status err = std::cv_status::no_timeout;

  int attr = AIE_ATTR_TYPE_GENDER;
  {
    for (int task = 0; task < mAIEAttrTask[attr]; task++) {
      int psz = mpatchSize[mtodoList[attr][task]];
      if (psz == 0) {
        break;
      }
      {
        std::lock_guard<std::mutex> __l(mSyncLock);
        std::unique_lock<std::mutex> driverLock(mDriverLock);
        mFdvtParams_attr.mpEngineID = NSCam::NSIoPipe::eFDVT;
        mFdvtParams_attr.mpfnCallback = FDVTCallback53;
        mFdvtParams_attr.mpCookie = this;

        mFdvtParams_attr.mEGNConfigVec.at(0).FD_MODE =
                                 NSCam::NSIoPipe::ATTRIBUTEMODE;
        mFdvtParams_attr.mEGNConfigVec.at(0).SRC_IMG_FMT =
          NSCam::NSIoPipe::FMT_YUV420_1P;

        mFdvtParams_attr.mEGNConfigVec.at(0).SRC_IMG_WIDTH = mFDW;
        mFdvtParams_attr.mEGNConfigVec.at(0).SRC_IMG_STRIDE = mFDW;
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
          MY_LOGE("HW face detection enque fail!");
          return MHAL_DRIVER_ERROR;
        }

        err = mAttrCond.wait_for(
            driverLock, std::chrono::seconds(2));  // wait 2 sec if time out

        if (std::cv_status::no_timeout != err) {
          // error handling
          MY_LOGE("FD HW attribute timeout...please check...");
          return MHAL_DRIVER_ERROR;
        }
      }
      {
        mgender_FM[mtodoList[attr][task]][0] =
            mAttDrvResult.pATTRIBUTEOUTPUT->MERGED_GENDER_RESULT.RESULT[0];
        mgender_FM[mtodoList[attr][task]][1] =
            mAttDrvResult.pATTRIBUTEOUTPUT->MERGED_GENDER_RESULT.RESULT[1];
        mgender_FM[mtodoList[attr][task]][2] =
            mAttDrvResult.pATTRIBUTEOUTPUT->MERGED_RACE_RESULT.RESULT[0];
        mgender_FM[mtodoList[attr][task]][3] =
            mAttDrvResult.pATTRIBUTEOUTPUT->MERGED_RACE_RESULT.RESULT[1];
        mgender_FM[mtodoList[attr][task]][4] =
            mAttDrvResult.pATTRIBUTEOUTPUT->MERGED_RACE_RESULT.RESULT[2];
        mgender_FM[mtodoList[attr][task]][5] =
            mAttDrvResult.pATTRIBUTEOUTPUT->MERGED_IS_INDIAN_RESULT.RESULT[0];
        mgender_FM[mtodoList[attr][task]][6] =
            mAttDrvResult.pATTRIBUTEOUTPUT->MERGED_IS_INDIAN_RESULT.RESULT[1];
        mgender_FM[mtodoList[attr][task]][7] =
            mAttDrvResult.pATTRIBUTEOUTPUT->MERGED_AGE_RESULT.RESULT[0];
        mbufStatus[attr][mtodoList[attr][task]] = 2;
      }
    }
  }

  return MHAL_NO_ERROR;
}

MINT32 halFDVT53::doHWFaceDetection(void* pCal_Data, void* pOption) {
  std::lock_guard<std::mutex> __l(mSyncLock);
  std::unique_lock<std::mutex> driverLock(mDriverLock);
  fd_cal_struct* pfd_cal_data = reinterpret_cast<fd_cal_struct*>(pCal_Data);
  FdOptions* pFDOption = reinterpret_cast<FdOptions*>(pOption);
  std::cv_status err = std::cv_status::no_timeout;

  mFdvtParams_face.mpEngineID = NSCam::NSIoPipe::eFDVT;
  mFdvtParams_face.mpfnCallback = FDVTCallback53;
  mFdvtParams_face.mpCookie = this;

  mFdvtParams_face.mEGNConfigVec.at(0).FD_MODE = NSCam::NSIoPipe::FDMODE;
  mFdvtParams_face.mEGNConfigVec.at(0).SRC_IMG_WIDTH = mFDW;
  mFdvtParams_face.mEGNConfigVec.at(0).SRC_IMG_STRIDE = mFDW;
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
    mFdvtParams_face.mEGNConfigVec.at(0).enPadding = true;
    mFdvtParams_face.mEGNConfigVec.at(0).src_padding.left =
      pFDOption->ROIFDinfo[4];
    mFdvtParams_face.mEGNConfigVec.at(0).src_padding.up =
      pFDOption->ROIFDinfo[5];
    mFdvtParams_face.mEGNConfigVec.at(0).src_padding.right =
      pFDOption->ROIFDinfo[6];
    mFdvtParams_face.mEGNConfigVec.at(0).src_padding.down =
      pFDOption->ROIFDinfo[7];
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

  err = mFDCond.wait_for(driverLock,
                         std::chrono::seconds(2));  // wait 2 sec if time out
  if (std::cv_status::no_timeout != err) {
    // error handling
    MY_LOGE("FD HW face detection timeout...please check...");
    return MHAL_DRIVER_ERROR;
  }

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
  FaceNum = handleFDResult(mFdvtDrvResult.pFDOUTPUT->PYRAMID0_RESULT, FaceNum);
  FaceNum = handleFDResult(mFdvtDrvResult.pFDOUTPUT->PYRAMID1_RESULT, FaceNum);
  FaceNum = handleFDResult(mFdvtDrvResult.pFDOUTPUT->PYRAMID2_RESULT, FaceNum);
  MY_LOGD_IF(ENABLE_FD_DEBUG_LOG, "debug : FaceNum=%d", FaceNum);

  if (FaceNum != mFdvtDrvResult.pFDOUTPUT->FD_TOTAL_NUM) {
    MY_LOGW("please check face pyramid total num(%d) != FD_TOTAL_NUM(%d)",
            FaceNum, mFdvtDrvResult.pFDOUTPUT->FD_TOTAL_NUM);
    MY_LOGW("Pyramid0 : %d, Pyramid1 : %d, Pyramid2 : %d",
            mFdvtDrvResult.pFDOUTPUT->PYRAMID0_RESULT.fd_partial_result,
            mFdvtDrvResult.pFDOUTPUT->PYRAMID1_RESULT.fd_partial_result,
            mFdvtDrvResult.pFDOUTPUT->PYRAMID2_RESULT.fd_partial_result);
  }

  return MHAL_NO_ERROR;
}

MINT32 halFDVT53::halFDDoByVersion(
  void* pCal_Data,
  void* pOption
) {
  fd_cal_struct* pfd_cal_data = reinterpret_cast<fd_cal_struct*>(pCal_Data);
  FdOptions* pFDOption = reinterpret_cast<FdOptions*>(pOption);
  {
    std::lock_guard<std::mutex> _l(mThreadSyncMutex);
    // use BG thread to do mpMTKFDVTObj->FDVTMainPostPhase() for landmark
    // detection
    if (!mBGBusy) {
      mBGBusy = true;
      ::sem_post(&mSemBGExec);
    }
  }

  PreAttr_param param;
  param.FDOps = pFDOption;
  param.fd_cal_data = pfd_cal_data;
  param.isSecureFD = misSecureFD;
  param.gammaCtrl = mGammaCtrl;
  param.workbufList = mworkbufList;
  param.patchSize = mpatchSize;
  param.AIEAttrTask = mAIEAttrTask;
  mpFDAdapter->preAttr(&param, mtodoList, mbufStatus);

  if ((pFDOption->doGender || pFDOption->doPose) && !misSecureFD
       && mFdvtDrvResult.pFDOUTPUT != nullptr) {
    if (mFdvtDrvResult.pFDOUTPUT->FD_TOTAL_NUM > 0
        && mFDStatus == HalFDStatus::FULL) {
      mAttDir = mFDDir;
      doHWAttribute();
      mpFDAdapter->FDVTMainJoinPhase(mbufStatus[AIE_ATTR_TYPE_GENDER],
                                        mgender_FM, 4);
    }
  }

  { ::sem_wait(&mSemBGIdle); }
  {
    MUINT32 wait = 0;

    while (mBGBusy && wait < 50) {
      usleep(1000);
      wait++;
      MY_LOGD("wait 1ms for landmark");
    }
  }
  mpFDAdapter->FDVTMainJoinPhase(mbufStatus[AIE_ATTR_TYPE_POSE], mgender_FM,
                                    -1);
  return MHAL_NO_ERROR;
}

MINT32
halFDVT53::allocateWorkingBuffer() {
  mworkbufList =
    reinterpret_cast<uint16_t**>(malloc(sizeof(uint16_t*) * MAX_CROP_NUM));
  if (mworkbufList == nullptr) {
    MY_LOGE("Malloc working buffer fail!");
    return MFALSE;
  }
  // crx0 cry0 crx1 cry1 padL padT padR padB
  for (int i = 0; i < MAX_CROP_NUM; i++)
    mworkbufList[i] =
      reinterpret_cast<uint16_t*>(malloc(sizeof(uint16_t) * 8));
  return MTRUE;
}

void halFDVT53::deallocateWorkingBuffer() {
  if (mworkbufList) {
    for (int i = 0; i < MAX_CROP_NUM; i++)
      free(mworkbufList[i]);
    free(mworkbufList);
    mworkbufList = nullptr;
  }
}

MUINT32
halFDVT53::initFDDriver(MUINT32 fdW) {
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

  mpFDStream =
      NSCam::NSIoPipe::NSEgn::IEgnStream<FDVTConfig>::createInstance(LOG_TAG);
  if (mpFDStream == nullptr) {
    MY_LOGF("IEgnStream create instance fail!");
    return -1;
  }

  INITParams<FDVTConfig> InitParams;
  InitParams.srcImg_maxWidth = fdW;
  InitParams.srcImg_maxHeight = fdW * 1.5;
  InitParams.feature_threshold = (-64);
  InitParams.pyramid_width = 504;
  InitParams.pyramid_height = 640;
  InitParams.isFdvtSecure = misSecureFD;
  mpFDStream->init(InitParams);

  return InitParams.fd_version;
}

struct tuning_para* halFDVT53::getTuningParaByVersion() {
  return &tuning_53;
}

void halFDVT53::createBGThread() {
  pthread_create(&mBGThread, NULL, onBGThreadLoop, this);
  pthread_setname_np(mBGThread, "FDV53_BGThread");
}

void halFDVT53::uninitFDDriver() {
  mpFDStream->uninit();
  mpFDStream->destroyInstance(LOG_TAG);
  delete(mFdvtParams_face.mEGNConfigVec.at(0).pFDOUTPUT);
  delete(mFdvtParams_face.mEGNConfigVec.at(0).pATTRIBUTEOUTPUT);
  delete(mFdvtParams_face.mEGNConfigVec.at(0).pPOSEOUTPUT);

  delete(mFdvtParams_attr.mEGNConfigVec.at(0).pFDOUTPUT);
  delete(mFdvtParams_attr.mEGNConfigVec.at(0).pATTRIBUTEOUTPUT);
  delete(mFdvtParams_attr.mEGNConfigVec.at(0).pPOSEOUTPUT);
}

MUINT32
halFDVT53::getFDVersionForInit() {
  return MTKCAM_HWFD_MAIN_VERSION + 3;
}
