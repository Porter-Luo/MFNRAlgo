/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2020. All rights reserved.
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

#include "../inc/utils/RecorderUtil.h"

#include <camera_custom_isp_profile_mapping.h>
#include <MappinginfoConverter/MappinginfoConverter.h>

#include "mtkcam-core/feature/vrp/features/yuvmcnr/v1/FeatureYuvMcnr.h"
#include "mtkcam-interfaces/utils/ScenarioRecorder/IScenarioRecorder.h"
#include "mtkcam-interfaces/utils/ScenarioRecorder/ScenarioRecorderDef.h"
#include "mtkcam-interfaces/utils/std/ULogDef.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"

#define LOG_TAG "RECORDER_UTIL"
#include "../inc/utils/VrpLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_VRP_P2A);

namespace NSCam {
namespace Vrp {

void RecorderUtil::writeScenarioRecorderResult(
    const PerframeYuvMcnr* req, const char* action) {
  TuningUtils::scenariorecorder::ExecResultInput resultParam = {};
  resultParam.stageId = eStage_Feature_Trigger;
  resultParam.staticInfo.moduleId = Utils::ULog::MOD_VRP_P2A;
  resultParam.staticInfo.sensorId = req->sensorId;
  resultParam.decisionType =
    NSCam::TuningUtils::scenariorecorder::DECISION_FEATURE;
  resultParam.writeToHeadline = true;
  resultParam.isCapture = (req->tuningAction == NSIspTuning::EAction_Capture);

  MINT64 streamingFeature = 0;
  IMetadata::getEntry<MINT64>(req->inputHalMeta.get(),
                              MTK_TUNING_FEATURE_STREAMING_HINT,
                              streamingFeature);

  auto converter = MappinginfoConverter::createInstance();
  const char* tuningFeatureName =
       converter->factorToString(NSIspTuning::EDim_Feature, streamingFeature);

  WRITE_EXECUTION_LOG_INTO_FILE(req->inputHalMeta.get(), resultParam,
                                "trigger feature:%s,camera_act:%s",
                                tuningFeatureName, action);

  LOGD("streamingFeature: 0x%" PRIx64 ", trigger feature:%s,camera_act:%s",
       streamingFeature, tuningFeatureName, action)
}

};  // namespace Vrp
};  // namespace NSCam

