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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#define LOG_TAG "SimpleFDAdapter"

#include "feature/common/faceeffect/FaceDetection/FDAdapter/DirectCall/SimpleFDAdapter.h"

#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

CAM_ULOG_DECLARE_MODULE_ID(MOD_FD_ADAPTER);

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
 * Public API
 ********************************************************************************/

SimpleFDAdapter::SimpleFDAdapter() {
  mpMTKFDVTObj = MTKDetection::createInstance(DRV_FD_OBJ_HW);
}


SimpleFDAdapter::~SimpleFDAdapter() {
  if (mpMTKFDVTObj) {
    mpMTKFDVTObj->destroyInstance();
  }

  mpMTKFDVTObj = NULL;
}


void
SimpleFDAdapter::FDVTInit(MTKFDFTInitInfo* FDFTInitInfo) {
  mpMTKFDVTObj->FDVTInit(FDFTInitInfo);
}


fd_cal_struct*
SimpleFDAdapter::preHW(
    FdOptions* FDOps
) {
  FDVT_OPERATION_MODE_ENUM mode;
  mpMTKFDVTObj->FDVTGetMode(&mode);

  mpMTKFDVTObj->FDVTMain(FDOps);
  if (FDOps->doPhase2) {
    return mpMTKFDVTObj->FDGetCalData();
  }
  MY_LOGW("skip phase2");
  return nullptr;
}


void
SimpleFDAdapter::preAttr(
  PreAttr_param* param,
  unsigned char todoList[][MAX_CROP_NUM],
  unsigned char bufStatus[][MAX_CROP_NUM]
) {
  if (param == nullptr) {
    MY_LOGE("PreAttr_param is nullptr");
    return;
  }
  if (param->FDOps == nullptr) {
    MY_LOGE("FD Options is nullptr");
    return;
  }
  mpMTKFDVTObj->FDVTMainFastPhase(param->gammaCtrl);
  if ((param->FDOps->doGender || param->FDOps->doPose)
       && !param->isSecureFD) {
    mpMTKFDVTObj->FDVTMainCropPhaseV2(todoList, bufStatus,
                                      param->workbufList,
                                      param->patchSize, param->AIEAttrTask);
  }
}


void
SimpleFDAdapter::FDVTMainROIforHWFLD(
  uint16_t ROIRIP[][6],
  int* fldNum
) {
  mpMTKFDVTObj->FDVTMainROIforHWFLD(ROIRIP, fldNum);
}


void
SimpleFDAdapter::FDVTMainJoinHWFLD(
  int16_t FLDResultbuf[][26],
  int16_t fldNum
) {
  mpMTKFDVTObj->FDVTMainJoinHWFLD(fldNum, FLDResultbuf);
}


void
SimpleFDAdapter::FDVTMainPostPhase() {
  mpMTKFDVTObj->FDVTMainPostPhase();
}


void
SimpleFDAdapter::FDVTMainJoinPhase(
    unsigned char* bufStatus,
    int16_t attrResultbuf[][MAX_AIE2_ATT_LEN],
    int idx_attr
) {
  mpMTKFDVTObj->FDVTMainJoinPhaseV2(bufStatus,
                                    attrResultbuf, idx_attr);
}


void
SimpleFDAdapter::FDVTGetICSResult(
  MUINT8* fd_result,
  MUINT8* pbuf,
  MUINT32 FDhw_W,
  MUINT32 FDhw_H,
  int lcm,
  int sensor,
  int camera_type,
  int draw_type
) {
  mpMTKFDVTObj->FDVTGetICSResult(fd_result, pbuf,
                                 FDhw_W, FDhw_H,
                                 lcm, sensor,
                                 camera_type, draw_type);
}


void
SimpleFDAdapter::FDVTReset() {
  mpMTKFDVTObj->FDVTReset();
}
