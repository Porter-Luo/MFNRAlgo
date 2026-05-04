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

#include "featurePipe/capture/nodes/isp7sp/AiSegHelper.h"
#include "mtkcam-interfaces/isphal/IspTuningMeta.h"
#include "mtkcam-interfaces/utils/odt/IOnDeviceTuning.h"
#include "mtkcam-core/feature/featurePipe/CaptureNddProvider.h"

#define PIPE_CLASS_TAG "P2ANode"
#define PIPE_TRACE TRACE_P2A_NODE
#include "featurePipe/core/include/PipeLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_FPIPE);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSCapture {

AiSegHelper::AiSegHelper(const InitParam &initParam) {
  mCaptureAiSeg = createCaptureAiSeg(initParam.halMeta, initParam.appMeta,
      initParam.sensorId, initParam.aiSegKey);
  ICaptureAIColor::ProposeOutParam proposeOutParam =
      proposeAiSeg(initParam.sensorId, initParam.halMeta);

  mAIColorEnable = proposeOutParam.enable;
  mNrEnable = proposeOutParam.enable_nr;
  mEeEnable = proposeOutParam.enable_ee;

  if (mAIColorEnable || mNrEnable || mEeEnable || initParam.isCallbackAiSeg) {
    mAiSegFlow = initAiSegAndDecideFlow(proposeOutParam, initParam.capYuvSize,
        initParam.f1YuvSize, initParam.f0YuvSize);
  } else {
    mAiSegFlow = LPNR_AISEG_FLOW_NONE;
  }
  MY_LOGD("isAIColorEnable: %d, isNrEnable: %d, isEeEnable: %d, "
      "isCallbackAiSeg: %d, aiSegFlow: %d", mAIColorEnable, mNrEnable,
      mEeEnable, initParam.isCallbackAiSeg, mAiSegFlow);
}

std::shared_ptr<ICaptureAIColor> AiSegHelper::createCaptureAiSeg(
    IMetadata* halMeta, IMetadata* appMeta, MINT32 sensorId,
    MINT32 aiSegKey) {
  std::shared_ptr<ICaptureAIColor> captureAiSeg = nullptr;
  if (aiSegKey != -1) {
    ICaptureAIColorContainer::pop(aiSegKey, captureAiSeg);
  }

  // create CaptureAIColor
  if (captureAiSeg == nullptr) {
    auto initParam = ICaptureAIColor::InitParam{
      .halMetadata = halMeta,
      .appMetadata = appMeta,
      .sensorID = sensorId,
    };
    captureAiSeg = ICaptureAIColor::createInstance(initParam);
  }

  return captureAiSeg;
}

ICaptureAIColor::ProposeOutParam AiSegHelper::proposeAiSeg(
    const MINT32 sensorId, const IMetadata* halMeta) {
  auto proposeOutParam = ICaptureAIColor::ProposeOutParam {
    .enable = false,
    .enable_nr = false,
    .enable_ee = false,
    .limit_yuv_height = 0,
    .limit_yuv_width = 0,
  };
  if (mCaptureAiSeg == nullptr) {
    MY_LOGD("capture ai color is null");
    return proposeOutParam;
  }

  auto odt = NSCam::TuningUtils::IOdtUtils::getInstance(sensorId);
  if (odt && odt->is_enable()) {
    std::vector<NSIspTuning::EStage_T> stages {
      NSIspTuning::EStage_P2_PQ_DIP_MS_F0,
      NSIspTuning::EStage_P2_PQ_DIP_MS_F0_Y,
      NSIspTuning::EStage_P2_PQ_DIP_MS_F0_G,
      NSIspTuning::EStage_P2_MS_F0_H,
      NSIspTuning::EStage_P2_MS_F0_H_Y,
      NSIspTuning::EStage_P2_MS_F0_H_G,
    };

    for (const auto& stage : stages) {
      CAPTURE_SW_DUMP_DATA swDataODT = CaptureNddProvider::readSwData(sensorId,
          stage, halMeta);
      if (swDataODT.isReadSuccess) {
        proposeOutParam = mCaptureAiSeg->propose();
        proposeOutParam.enable = swDataODT.isAIColorEnable;
        proposeOutParam.enable_nr = swDataODT.isCsNrEnable;
        proposeOutParam.enable_ee = swDataODT.isCsEeEnable;
        MY_LOGD("ODT get sw data. isAIColorEnable(%d), isNrEnable(%d), "
            "isEeEnable(%d)", proposeOutParam.enable, proposeOutParam.enable_nr,
            proposeOutParam.enable_ee);
        return proposeOutParam;
      }
    }
  }

  proposeOutParam = mCaptureAiSeg->propose();
  return proposeOutParam;
}

AiSegHelper::LPNR_AISEG_FLOW AiSegHelper::initAiSegAndDecideFlow(
    ICaptureAIColor::ProposeOutParam proposeOutParam, const MSize &capYuvSize,
    const MSize &f1YuvSize, const MSize &f0YuvSize) {
  bool isAiSegInit = mCaptureAiSeg->init();
  if (!isAiSegInit) {
    MY_LOGD("aiSeg is off due to init failure");
    return LPNR_AISEG_FLOW_NONE;
  }

  MY_LOGD("Limit size(%dx%d), capYuvSize(%dx%d), f1YuvSize(%dx%d), "
      "f0YuvSize(%dx%d)",
      proposeOutParam.limit_yuv_width, proposeOutParam.limit_yuv_height,
      capYuvSize.w, capYuvSize.h, f1YuvSize.w, f1YuvSize.h,
      f0YuvSize.w, f0YuvSize.h);

  // 1-> use Traw F1; 0-> use Traw F0
  MINT32 isForceTrawFx = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.LPNR.force.AiSeg.TrawFx", -1);
  if (isForceTrawFx == 1) {
    MY_LOGD("Force to do aiSeg with f1 yuv");
    return LPNR_AISEG_FLOW_TRAW_F1;
  } else if (isForceTrawFx == 0) {
    MY_LOGD("Force to do aiSeg with f0 yuv");
    return LPNR_AISEG_FLOW_TRAW_F0;
  }

  LPNR_AISEG_FLOW aiSegFlow = LPNR_AISEG_FLOW_NONE;
  MBOOL isAiSegProcessed = mCaptureAiSeg->isProcessed();
  MSize limitSize = MSize(proposeOutParam.limit_yuv_width,
    proposeOutParam.limit_yuv_height);
  if (isAiSegProcessed != ICaptureAIColor::kNotCalled) {
    MY_LOGD("aiSeg with ai capture");
    aiSegFlow = LPNR_AISEG_FLOW_AI_CAPTURE;
  } else if (capYuvSize.w > limitSize.w && capYuvSize.h > limitSize.h) {
    MY_LOGD("aiSeg with cap yuv");
    aiSegFlow = LPNR_AISEG_FLOW_CAP_YUV;
  } else if (f1YuvSize.w > limitSize.w && f1YuvSize.h > limitSize.h) {
    MY_LOGD("aiSeg with f1 yuv");
    aiSegFlow = LPNR_AISEG_FLOW_TRAW_F1;
  } else if (f0YuvSize.w > limitSize.w && f0YuvSize.h > limitSize.h) {
    MY_LOGD("aiSeg with f0 yuv");
    aiSegFlow = LPNR_AISEG_FLOW_TRAW_F0;
  }

  return aiSegFlow;
}

std::shared_ptr<ICaptureAIColor> AiSegHelper::getCaptureAiSeg() {
  return mCaptureAiSeg;
}

bool AiSegHelper::queryAIColorEnable() {
  return mAIColorEnable && mAiSegFlow != LPNR_AISEG_FLOW_NONE;
}

bool AiSegHelper::queryNrEnable() {
  return mNrEnable && mAiSegFlow != LPNR_AISEG_FLOW_NONE;
}

bool AiSegHelper::queryEeEnable() {
  return mEeEnable && mAiSegFlow != LPNR_AISEG_FLOW_NONE;
}

AiSegHelper::LPNR_AISEG_FLOW AiSegHelper::queryFlow() {
  return mAiSegFlow;
}

}  // namespace NSCapture
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
