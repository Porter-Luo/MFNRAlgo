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
 * MediaTek Inc. (C) 2017. All rights reserved.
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
#include <memory>
#include <vector>

#include "P2_StreamingProcessor.h"

#include "P2_DebugControl.h"
#define P2_CLASS_TAG Streaming_EIS
#define P2_TRACE TRACE_STREAMING_EIS
#include "P2_LogHeader.h"
#include "mtkcam-interfaces/feature/fsc/fsc_defs.h"
#include "mtkcam-interfaces/feature/eis/eis_type.h"
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/types.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_STR_PROC);

namespace P2 {

using NSCam::NSCamFeature::NSFeaturePipe::MASK_EIS;
using NSCam::NSCamFeature::NSFeaturePipe::MASK_EIS_30;
using NSCam::camsys::camcoordinator::SyncExpBase;
using std::map;
using std::pair;

#define IF_NULL_RETURN_VALUE(input, ret) \
  if (input == NULL) {                   \
    MY_LOGE("NULL value!");              \
    return ret;                          \
  }

MBOOL StreamingProcessor::isAdvEIS() const {
  TRACE_FUNC_ENTER();
  MUINT32 eisMode = mPipeUsageHint.mEISInfo.mode;
  TRACE_FUNC("usagehint eisMode=0x%x", eisMode);
  TRACE_FUNC_EXIT();
  return isAdvEIS(eisMode);
}

MBOOL StreamingProcessor::isAdvEIS(MUINT32 eisMode) const {
  return eisMode && EIS_MODE_IS_EIS_ADVANCED_ENABLED(eisMode);
}

MBOOL StreamingProcessor::prepareEISVar(
    P2Util::SensorIn& input,
    FeaturePipeParam& featureParam) const {
  TRACE_FUNC_ENTER();
  NSCam::MSizeF eisOutRatio(0, 0);
  eisOutRatio.w = mPipeUsageHint.mWarpoutRatio.w;
  eisOutRatio.h = mPipeUsageHint.mWarpoutRatio.h;

  featureParam.setVar<MFLOAT>(SFP_VAR::EIS_WIDTH_RATIO,
    mPipeUsageHint.mWarpoutRatio.w);
  featureParam.setVar<MFLOAT>(SFP_VAR::EIS_HEIGHT_RATIO,
    mPipeUsageHint.mWarpoutRatio.h);
  input.addCropRatio("eis", eisOutRatio.w, eisOutRatio.h);

  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL StreamingProcessor::prepareEISMask(FeaturePipeParam& featureParam) const {
  TRACE_FUNC_ENTER();
  MINT32 eisMode = mPipeUsageHint.mEISInfo.mode;

  if (EIS_MODE_IS_EIS_30_ENABLED(eisMode)) {
    featureParam.setFeatureMask(MASK_EIS, MTRUE);
    featureParam.setFeatureMask(MASK_EIS_30, MTRUE);
  }

  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL StreamingProcessor::prepareEIS(FeaturePipeParam& featureParam,
                                     P2Util::SensorIn& input,
                                     const GenOut& out,
                                     const ILog& log) const {
  TRACE_S_FUNC_ENTER(log);

  if (EIS_MODE_IS_EIS_30_ENABLED(mPipeUsageHint.mEISInfo.mode) &&
      (mpGISCalibration != NULL)) {
    mpGISCalibration->configCalibration(input.mME0.getSize());
    LMV_HAL_CONFIG_DATA tmpLMVConfig;
    MINT64 tmpTimeStamp = 0;
    MINT64 tmpExpTime = 0;
    GISData gisData;
    gisData.meBuffer = input.mME0.mBuf->getIImageBufferPtr();

    mpGISCalibration->doCalibration(&tmpLMVConfig, tmpTimeStamp,
      tmpExpTime, gisData);
  }

  const auto& frameData = input.mP2Pack.getFrameData();
  bool isAppEIS = input.mP2Pack.getFrameData().mAppEISOn;

  if (isAdvEIS()) {
    TRACE_FUNC("AdvEIS, app_on(%d), recording(%d), previewEIS(%d)",
        frameData.mAppEISOn, frameData.mIsRecording,
        mPipeUsageHint.mEISInfo.previewEIS);
    if ((frameData.mAppEISOn && frameData.mIsRecording) ||
        mPipeUsageHint.mEISInfo.previewEIS) {
      prepareEISVar(input, featureParam);
      prepareEISMask(featureParam);
    }
  }

  TRACE_S_FUNC_EXIT(log);
  return MTRUE;
}

MVOID StreamingProcessor::initGisCali() {
  if (EIS_MODE_IS_CALIBRATION_ENABLED(mPipeUsageHint.mEISInfo.mode)) {
    mpGISCalibration =
      GisCalibration::createInstance(mP2Info.getSensorInfo().mSensorID,
                                     mPipeUsageHint.mEISInfo.factor);
    if (mpGISCalibration == NULL) {
      MY_LOGE("GisCalibration::CreateInstance fail");
      return;
    }
    mpGISCalibration->init();
  }
}

MVOID StreamingProcessor::uninitGisCali() {
  if (mpGISCalibration != NULL) {
    mpGISCalibration->unInit();
    mpGISCalibration->destroyInstance();
    mpGISCalibration = NULL;
  }
}

};  // namespace P2
