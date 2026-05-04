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
 * MediaTek Inc. (C) 2020. All rights reserved.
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

#include <vector>

#include "featurePipe/capture/nodes/isp7s/AIColorHelper.h"
#include "mtkcam-interfaces/isphal/IspTuningMeta.h"
#include "mtkcam-interfaces/utils/odt/IOnDeviceTuning.h"

#define PIPE_CLASS_TAG "P2ANode"
#define PIPE_TRACE TRACE_P2A_NODE
#include "featurePipe/core/include/PipeLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_FPIPE);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSCapture {

AIColorHelper::AIColorHelper(const InitParam &initParam) {
  mCaptureAIColor = createCaptureAIColor(initParam.halMeta, initParam.appMeta,
      initParam.sensorId, initParam.aIColorKey);
  ICaptureAIColor::ProposeOutParam proposeOutParam =
      proposeAiColor(initParam.sensorId, initParam.f1YuvSize);
  mAIColorFlow = decideFlow(proposeOutParam, initParam.capYuvSize);
}

std::shared_ptr<ICaptureAIColor> AIColorHelper::createCaptureAIColor(
    IMetadata* halMeta, IMetadata* appMeta, MINT32 sensorId,
    MINT32 aIColorKey) {
  std::shared_ptr<ICaptureAIColor> ret = nullptr;
  if (aIColorKey != -1) {
    ICaptureAIColorContainer::pop(aIColorKey, ret);
  }

  // create CaptureAIColor
  if (ret == nullptr) {
    auto initParam = ICaptureAIColor::InitParam{
      .halMetadata = halMeta,
      .appMetadata = appMeta,
      .sensorID = sensorId,
    };
    ret = ICaptureAIColor::createInstance(initParam);
  }

  return ret;
}

ICaptureAIColor::ProposeOutParam AIColorHelper::proposeAiColor(MINT32 sensorId,
  const MSize &f1YuvSize) {
  auto isDoAIColorByOdt = [](
      const std::shared_ptr<NSCam::TuningUtils::IOdtUtils>& odt) -> MBOOL {
    eModule moduleId = eModule::kCSMCSI;
    std::vector<NSIspTuning::EStage_T> stages {
      NSIspTuning::EStage_P2_MS_F1_CSMC,
      NSIspTuning::EStage_P2_MS_F1L_CSMC,
      NSIspTuning::EStage_P2_MS_F1L_H_CSMC,
      NSIspTuning::EStage_P2_MS_F1_H_CSMC,
      NSIspTuning::EStage_P2_MS_F1_CSMC_Y,
      NSIspTuning::EStage_P2_MS_F1L_CSMC_Y,
      NSIspTuning::EStage_P2_MS_F1L_H_CSMC_Y,
      NSIspTuning::EStage_P2_MS_F1_H_CSMC_Y,
      NSIspTuning::EStage_P2_MS_F1_CSMC_G,
      NSIspTuning::EStage_P2_MS_F1L_CSMC_G,
      NSIspTuning::EStage_P2_MS_F1L_H_CSMC_G,
      NSIspTuning::EStage_P2_MS_F1_H_CSMC_G,
    };

    for (auto& stage : stages) {
      if (odt->is_enable(moduleId, stage)) {
        return MTRUE;
      }
    }

    return MFALSE;
  };

  auto proposeOutParam = ICaptureAIColor::ProposeOutParam {
    .enable = false,
    .limit_yuv_height = 0,
    .limit_yuv_width = 0,
  };
  auto odt = NSCam::TuningUtils::IOdtUtils::getInstance(sensorId);

  if (mCaptureAIColor == nullptr) {
    MY_LOGD("capture ai color is null");
    return proposeOutParam;
  }

  if (odt && odt->is_enable()) {
    if (isDoAIColorByOdt(odt)) {
      MY_LOGD("Force to do AIColor because CSMCSI exists");
      mCaptureAIColor->propose();
      proposeOutParam.enable = true;
    } else {
      MY_LOGD("Force not to do AIColor because CSMCSI not exists");
      proposeOutParam.enable = false;
    }
    return proposeOutParam;
  }

  proposeOutParam = mCaptureAIColor->propose();
  MSize limitSize =
      MSize(proposeOutParam.limit_yuv_width, proposeOutParam.limit_yuv_height);
  if (f1YuvSize.w < limitSize.w || f1YuvSize.h < limitSize.h) {
    MY_LOGD("input yuv size (%d x %d) is not supported, AI-color disable. "
        "limit size (%d x %d)", f1YuvSize.w, f1YuvSize.h, limitSize.w,
        limitSize.h);
    proposeOutParam.enable = false;
  }

  return proposeOutParam;
}

AIColorHelper::LPNR_AICOLOR_FLOW AIColorHelper::decideFlow(
    ICaptureAIColor::ProposeOutParam proposeOutParam, const MSize &capYuvSize) {
  LPNR_AICOLOR_FLOW aiColorFlow = LPNR_AICOLOR_FLOW_NONE;
  MSize limitSize = MSize(proposeOutParam.limit_yuv_width,
      proposeOutParam.limit_yuv_height);
  if (proposeOutParam.enable) {
    MBOOL isAIColorProcessed = mCaptureAIColor->isProcessed();
    if (isAIColorProcessed != ICaptureAIColor::kNotCalled) {
      MY_LOGD("ai color with ai capture");
      aiColorFlow = LPNR_AICOLOR_FLOW_AI_CAPTURE;
    } else if (capYuvSize.w > limitSize.w && capYuvSize.h > limitSize.h) {
      MY_LOGD("ai color with cap yuv");
      aiColorFlow = LPNR_AICOLOR_FLOW_CAP_YUV;
    } else {
      MY_LOGD("ai color with f1 yuv");
      aiColorFlow = LPNR_AICOLOR_FLOW_TRAW_F1;
    }
  } else {
    MY_LOGD("ai color is off due to result of propose");
    aiColorFlow = LPNR_AICOLOR_FLOW_NONE;
  }

  MINT32 isForceTrawF1 = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.LPNR.force.AIColor.TrawF1", 0);
  if (isForceTrawF1) {
    MY_LOGD("Force to do ai color with f1 yuv");
    aiColorFlow = LPNR_AICOLOR_FLOW_TRAW_F1;
  }

  return aiColorFlow;
}

std::shared_ptr<ICaptureAIColor> AIColorHelper::getCaptureAIColor() {
  return mCaptureAIColor;
}

AIColorHelper::LPNR_AICOLOR_FLOW AIColorHelper::queryFlow() {
  return mAIColorFlow;
}


}  // namespace NSCapture
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
