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

// mtkcam custom header file
#define LOG_TAG "ConvertToString"

#include <ScenarioRecorder/ConvertToStringTable.h>
#include <camera_custom_isp_profile_mapping.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/utils/std/ULogDef.h>
#include <EStage_string.h>
#include <tuning_mapping/cam_idx_struct_ext.h>
#include <MappinginfoConverter/MappinginfoConverter.h>
#include <string>
#include <unordered_map>

CAM_ULOG_DECLARE_MODULE_ID(MOD_UTILITY_SCENARIORECORDER);

#define REGISTER_DECISION_TABLE_BEGIN() \
  static std::unordered_map<DecisionType, std::string> gDecisionTable = {
#define REGISTER_STAGE_TABLE_BEGIN() \
  static std::unordered_map<int32_t, std::string> gStageTable = {
#define REGISTER_FEATURE_TABLE_BEGIN() \
  static std::unordered_map<int32_t, std::string> gFeatureTable = {
#define REGISTER_TABLE_END() \
  };

#define REGISTER_ITEM_TABLE(ITEM_ID, STRING) \
  { ITEM_ID, STRING }

namespace NSCam {
namespace TuningUtils {
namespace scenariorecorder {

REGISTER_DECISION_TABLE_BEGIN()
  REGISTER_ITEM_TABLE(DECISION_ATMS, "ATMS_MAPPING"),
  REGISTER_ITEM_TABLE(DECISION_TOP_CONTROL, "TOP_CONTROL"),
  REGISTER_ITEM_TABLE(DECISION_NORMAL_DATA_DUMP, "NORMAL_DATA_DUMP"),
  REGISTER_ITEM_TABLE(DECISION_AE_EXPOSURE_PARAM, "AE_EXPOSURE_PARAM"),
  REGISTER_ITEM_TABLE(DECISION_FEATURE, "TRIGGER_FEATURE"),
  REGISTER_ITEM_TABLE(DECISION_ISP_FLOW, "ISP_FLOW"),
REGISTER_TABLE_END()

ConvertToString& ConvertToString::getInstance() {
  static ConvertToString instance;
  return instance;
}

const char* ConvertToString::getModuleName(int32_t moduleId) {
  auto getP2ModuleName = [] (int32_t id) -> const char* {
    switch (id) {
      // P2 Streaming
      case Utils::ULog::MOD_VRP:
      case Utils::ULog::MOD_VRP_P2A:
      case Utils::ULog::MOD_VRP_YUVMCNR:
      case Utils::ULog::MOD_VRP_YUVMCNR_LT:
      case Utils::ULog::MOD_P2_STR_NODE:
      case Utils::ULog::MOD_P2N_COMMON:
      case Utils::ULog::MOD_P2_STR_PROC:
      case Utils::ULog::MOD_FPIPE_STREAMING:
      case Utils::ULog::MOD_P2_PROC_COMMON:
      case Utils::ULog::MOD_FPIPE_COMMON:
      case Utils::ULog::MOD_STREAMING_ROOT:
      case Utils::ULog::MOD_STREAMING_P2A:
      case Utils::ULog::MOD_STREAMING_DS:
      case Utils::ULog::MOD_STREAMING_DIP:
      case Utils::ULog::MOD_STREAMING_P2SM:
      case Utils::ULog::MOD_STREAMING_P2A_MDP:
      case Utils::ULog::MOD_STREAMING_DEPTH:
      case Utils::ULog::MOD_STREAMING_DEPTH_POST:
      case Utils::ULog::MOD_STREAMING_BOKEH:
      case Utils::ULog::MOD_STREAMING_VENDOR_MDP:
      case Utils::ULog::MOD_STREAMING_TPI:
      case Utils::ULog::MOD_STREAMING_TPI_DISP:
      case Utils::ULog::MOD_STREAMING_TPI_ASYNC:
      case Utils::ULog::MOD_STREAMING_TPI_PLUGIN:
      case Utils::ULog::MOD_STREAMING_TPI_APP:
      case Utils::ULog::MOD_P2G_COMMON:
      case Utils::ULog::MOD_P2G_P2GMGR:
      case Utils::ULog::MOD_P2G_ME_PROVIDER:
      case Utils::ULog::MOD_P2G_STT_PROVIDER:
      case Utils::ULog::MOD_FPNODE_UNKNOWN:
      case Utils::ULog::MOD_VHDR_HAL:
      case Utils::ULog::MOD_FWMVP:
      case Utils::ULog::MOD_MCNR:
      case Utils::ULog::MOD_THIRDPARTY_CORE:
      case Utils::ULog::MOD_P2_STREAMING_HDR10:
      case Utils::ULog::MOD_P2_STREAMING_TPI_APP:
      case Utils::ULog::MOD_P2_STREAMING_TPI_APP_DISP:
      case Utils::ULog::MOD_P2_STREAMING_TPI_APP_REC:
      case Utils::ULog::MOD_P2_STREAMING_TRACKING_RESULT:
        return "P2Streaming";
      case Utils::ULog::MOD_STREAMING_EIS:
      case Utils::ULog::MOD_STREAMING_EIS_WARP:
      case Utils::ULog::MOD_EIS_HAL:
        return "EIS";
      case Utils::ULog::MOD_3DNR_HAL:
        return "3DNR";
      // P2 Capture
      case Utils::ULog::MOD_P2_CAPTURE_FPIPE:
      case Utils::ULog::MOD_P2_CAPTURE_LIB_FB:
      case Utils::ULog::MOD_P2_CAPTURE_LIB_CSHOT:
      case Utils::ULog::MOD_P2_CAPTURE_LIB_AICAPTURE:
      case Utils::ULog::MOD_P2_CAPTURE_LIB_FR:
      case Utils::ULog::MOD_P2_CAPTURE_LIB_BSS:
      case Utils::ULog::MOD_P2_CAPTURE_UTILS:
      case Utils::ULog::MOD_P2_CAPTURE_LIB_AICOLOR:
        return "P2Capture";
      case Utils::ULog::MOD_P2_CAPTURE_LIB_HDR:
        return "CHDR_HAL";
      case Utils::ULog::MOD_P2_CAPTURE_LIB_LPNR:
        return "LPNR";
      case Utils::ULog::MOD_P2_CAPTURE_LIB_MFNR:
        return "MFNR";
      case Utils::ULog::MOD_P2_CAPTURE_LIB_FUSION:
        return "FUSION";
      case Utils::ULog::MOD_P2_CAPTURE_LIB_ZSDHDR:
        return "ZSDHDR";
      default:
        return "noModuleName";
    }
  };

  if (moduleId >= Utils::ULog::_MOD_CAMHAL_BASIC &&
      moduleId < Utils::ULog::_MOD_P1_BASIC) {
    return "CameraMiddleware";
  } else if (moduleId >= Utils::ULog::_MOD_P1_BASIC &&
             moduleId < Utils::ULog::_MOD_PROPHAL_BASIC) {
    return "P1_NODE";
  } else if (moduleId >= Utils::ULog::_MOD_PROPHAL_BASIC &&
             moduleId < Utils::ULog::_MOD_UTILITY_BASIC) {
    return "3A/IspTuning";
  } else if (moduleId >= Utils::ULog::_MOD_UTILITY_BASIC &&
             moduleId < Utils::ULog::_MOD_FD_BASIC) {
    return "Utils";
  } else if (moduleId >= Utils::ULog::_MOD_FD_BASIC &&
             moduleId < Utils::ULog::_MOD_P2_BASIC) {
    return "FaceDetection";
  } else if (moduleId >= Utils::ULog::_MOD_P2_BASIC &&
             moduleId < Utils::ULog::_MOD_P2DRV_BASIC) {
    return getP2ModuleName(moduleId);
  } else if (moduleId >= Utils::ULog::_MOD_P2DRV_BASIC &&
             moduleId < Utils::ULog::MOD_END) {
    return "P2Driver";
  } else {
    return "noModuleName";
  }
}

const char* ConvertToString::getDecisionName(DecisionType decisionId) {
  auto find = gDecisionTable.find(decisionId);
  if (find != gDecisionTable.end()) {
    return find->second.c_str();
  } else {
    return "noDecisionName";
  }
}

const char* ConvertToString::getStageName(int32_t stageId) {
  // TODO(MTK): ATMS 2.0 owner will provide API to query stage name
  if (stageId >= 0 && stageId < NSIspTuning::EStage_NUM) {
    auto converter = MappinginfoConverter::createInstance();
    return converter->factorToString(NSIspTuning::EDim_Stage, stageId);
  }

  return "INVALID_STAGE";
}

}  // namespace scenariorecorder
}  // namespace TuningUtils
}  // namespace NSCam
