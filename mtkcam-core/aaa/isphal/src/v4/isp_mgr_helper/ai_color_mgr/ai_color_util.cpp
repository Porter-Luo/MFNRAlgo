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
/* MediaTek Inc. (C) 2010. All rights reserved.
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

/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
"AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE
ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
PRINCIPLES.
 ************************************************************************************************/
#define LOG_TAG "ai_color_util"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

#include <BasicModule/auto/isp/isp_db_Type.h>
#include <ai_color_mgr/ai_color_mgr.h>
#include <ai_color_mgr/ai_color_video_test_data.h>
#include <fw_aicolor/fw_aicolor.h>
#include <fw_aics/fw_aics.h>
#include <tuning/TuningDataProviderAuxStruct.h>

// utils
#include <aaa_types.h>
#include <isphal/utils/InstanceTemplate.h>
#include <isphalimp/utils/Properties.h>     // mtk::isphal::GET_PROP
#include <isphalimp/utils/ExifSwTag.h>
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOG
#include <Log_util.h>
#include <mtkcam-interfaces/utils/ndd/INdd.h>
#include <mtkcam-interfaces/utils/odt/IOnDeviceTuning.h>
#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>

// custom
#include <camera_custom_nvram.h>
#include <isp_tuning.h>

#include <array>
#include <memory>
#include <unordered_map>
#include <utility>

namespace NSIspTuning {

#if EN_CSMCS_D1
void AiColorMgr::logAicsInput(const AICS_IN_STRUCT& aics_in) {
  HAL_LLD2_IF(m_debug_log, "aics_in AI_ASSISTED_COLOR_FLAG(%d), "
    "IS_CAPTURE(%d), IS_SIMPLE_CAPTURE(%d), UPPER_CT(%d), LOWER_CT(%d), "
    "UPPER_LV(%d), LOWER_LV(%d) aiseg_info AISEG_FRAME_ID(%d), "
    "AISEG_SIZE_W(%d), AISEG_SIZE_H(%d), AISEG_FLAG(%d), AISEG_MAP(%p), "
    "AICFD_MAP(%p), BUF_SIZE(%d) aics_info FRAME_ID(%d), RealLV(%d), "
    "NoPrefCCT(%d), RRZ_IN_W(%d), RRZ_IN_H(%d) aics_db_index "
    "INDEX_FWAICS_LV_LO_CT_LO(%d), INDEX_FWAICS_LV_LO_CT_UP(%d), "
    "INDEX_FWAICS_LV_UP_CT_LO(%d), INDEX_FWAICS_LV_UP_CT_UP(%d), "
    "INDEX_CSMCS(%d), INDEX_AICS_PARAM(%d), INDEX_AICOLOR_PARAM(%d)",
    aics_in.AI_ASSISTED_COLOR_FLAG, aics_in.IS_CAPTURE,
    aics_in.IS_SIMPLE_CAPTURE, aics_in.UPPER_CT, aics_in.LOWER_CT,
    aics_in.UPPER_LV, aics_in.LOWER_LV, aics_in.aiseg_info.AISEG_FRAME_ID,
    aics_in.aiseg_info.AISEG_SIZE_W, aics_in.aiseg_info.AISEG_SIZE_H,
    aics_in.aiseg_info.AISEG_FLAG, aics_in.aiseg_info.AISEG_MAP,
    aics_in.aiseg_info.AICFD_MAP, aics_in.aiseg_info.BUF_SIZE,
    aics_in.aics_info.FRAME_ID, aics_in.aics_info.RealLV,
    aics_in.aics_info.NoPrefCCT, aics_in.RRZ_IN_W, aics_in.RRZ_IN_H,
    aics_in.aics_db_index.INDEX_FWAICS_LV_LO_CT_LO,
    aics_in.aics_db_index.INDEX_FWAICS_LV_LO_CT_UP,
    aics_in.aics_db_index.INDEX_FWAICS_LV_UP_CT_LO,
    aics_in.aics_db_index.INDEX_FWAICS_LV_UP_CT_UP,
    aics_in.aics_db_index.INDEX_CSMCS,
    aics_in.aics_db_index.INDEX_AICS_PARAM,
    aics_in.aics_db_index.INDEX_AICOLOR_PARAM);
}

void AiColorMgr::logVaicsWeight(const VAICS_OBJ_WEI_INFO& vaicsWeight) {
  HAL_LLD2_IF(m_debug_log, "vaicsWeight: WEI_OBJ_SKY(%d, %d, %d), "
    "WEI_OBJ_PLANT(%d, %d, %d), WEI_OBJ_PERSON(%d, %d, %d), CONF_OBJ_SKY(%d), "
    "CONF_OBJ_PLANT(%d), CONF_OBJ_PERSON(%d)", vaicsWeight.WEI_OBJ_SKY[0],
    vaicsWeight.WEI_OBJ_SKY[1], vaicsWeight.WEI_OBJ_SKY[2],
    vaicsWeight.WEI_OBJ_PLANT[0], vaicsWeight.WEI_OBJ_PLANT[1],
    vaicsWeight.WEI_OBJ_PLANT[2], vaicsWeight.WEI_OBJ_PERSON[0],
    vaicsWeight.WEI_OBJ_PERSON[1], vaicsWeight.WEI_OBJ_PERSON[2],
    vaicsWeight.CONF_OBJ_SKY, vaicsWeight.CONF_OBJ_PLANT,
    vaicsWeight.CONF_OBJ_PERSON);
}

bool AiColorMgr::isCsmcsDbNull(const CSMCS_DB_PARAM_T& db_data) {
  if (!db_data.fwaics_Param_LL || !db_data.fwaics_Param_LU ||
      !db_data.fwaics_Param_UL || !db_data.fwaics_Param_UU ||
      !db_data.csmcs_Param_Current || !db_data.aicsparam_Param_Current ||
      !db_data.aicolorparam_Param_Current) {
    HAL_LLE0("Null DB: fwaics_Param_LL(%p), fwaics_Param_LU(%p), "
             "fwaics_Param_UL(%p), fwaics_Param_UU(%p), "
             "csmcs_Param_Current(%p), aicsparam_Param_Current(%p), "
             "aicolorparam_Param_Current(%p)",
             db_data.fwaics_Param_LL, db_data.fwaics_Param_LU,
             db_data.fwaics_Param_UL, db_data.fwaics_Param_UU,
             db_data.csmcs_Param_Current, db_data.aicsparam_Param_Current,
             db_data.aicolorparam_Param_Current);
    return true;
  }
  return false;
}

void AiColorMgr::NDD_AICS(mtk::isphal::v1_0::IspBlockControl* ctrl) {
  INdd* ndd = INdd::getInstance();
  if (ndd && ndd->is_enable_ndd()) {
    HAL_LLSD2_IF(m_debug_log, "NDD category(%d), stage(%d), sensorId(%d)",
      ctrl->base_imgsys->rNdd_info.ndd_category,
      ctrl->base_imgsys->rNdd_info.ndd_data.stage,
      ctrl->base_imgsys->rNdd_info.ndd_data.sensorId);

    NddData ndd_data = ctrl->base_imgsys->rNdd_info.ndd_data;
    void* buffer = 0;
    int size = 0;
    ndd_data.stage =
      ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eStage;
    ndd_data.sensorId = static_cast<NSCam::TuningUtils::eSensorId>(
      ctrl->base_imgsys->sr_para.decision_param.staticInfo.sensorId);
    HAL_LLSD2_IF(m_debug_log, "update stage(%d), sensorId(%d)",
      ndd_data.stage, ndd_data.sensorId);

    if (m_useAisegTestData) {
      buffer = reinterpret_cast<void*>(const_cast<uint8_t*>(test_CSMCI));
    } else {
      buffer = reinterpret_cast<void*>(ctrl->out_csmci);
    }
    if (buffer != NULL) {
      // size of CSMCI: 400 * 400 * 3 bytes
      ndd_data.width = 400;
      ndd_data.height = 400;
      size = ndd_data.width * ndd_data.height * 3;
      ndd->submit_request(ctrl->base_imgsys->rNdd_info.ndd_category,
                          eModule::kCSMCI,
                          ndd_data, buffer, size);
    }
    if (ctrl->in_ai_capture_info != NULL) {
      if (ctrl->in_ai_capture_info->mapAddress != NULL) {
        buffer = reinterpret_cast<void*>(
          ctrl->in_ai_capture_info->mapAddress
            + ctrl->in_ai_capture_info->cvmapOffset);
        // size of CV MAP: 400 * 400 bytes
        ndd_data.width = 400;
        ndd_data.height = 1600;
        ndd_data.bitResultion = 8;
        ndd_data.signedness = 0;
        size = ndd_data.width * ndd_data.height;
        ndd->submit_request(ctrl->base_imgsys->rNdd_info.ndd_category,
                            eModule::kFWAICS_CV,
                            ndd_data, buffer, size);
      }
    } else if (ctrl->in_ai_streaming_info != NULL) {
      if (ctrl->in_ai_streaming_info->mapAddress != NULL) {
        buffer = reinterpret_cast<void*>(
          ctrl->in_ai_streaming_info->mapAddress
            + ctrl->in_ai_streaming_info->cvmapOffset);
        // size of CV MAP: 128 * 128 bytes
        ndd_data.width = 128;
        ndd_data.height = 128;
        ndd_data.bitResultion = 8;
        ndd_data.signedness = 0;
        size = ndd_data.width * ndd_data.height;
        ndd->submit_request(ctrl->base_imgsys->rNdd_info.ndd_category,
                            eModule::kFWAICS_CV,
                            ndd_data, buffer, size);
        buffer = reinterpret_cast<void*>(
          ctrl->in_ai_streaming_info->mapAddress
            + ctrl->in_ai_streaming_info->labelmapOffset);
        // size of label map is same as CV MAP
        ndd->submit_request(ctrl->base_imgsys->rNdd_info.ndd_category,
                            eModule::kFWAICS_LABEL,
                            ndd_data, buffer, size);
      }
    }
  }
  return;
}

void AiColorMgr::ODT_AICS(mtk::isphal::v1_0::IspBlockControl* pCtrl) {
  std::shared_ptr<NSCam::TuningUtils::IOdtUtils> odt =
    NSCam::TuningUtils::IOdtUtils::getInstance(m_sensor_index);

  if (odt && odt->is_enable()) {
    // input
    int32_t stage =
      pCtrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eStage;
    int32_t index = pCtrl->base->multi_frame_bss_index;
    int32_t layer = pCtrl->base_imgsys->rNdd_info.ndd_data.layer;
    uint32_t action =
      pCtrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eAction;

    NSCam::TuningUtils::mtk_tuning_cfg_info csmciFileCfg = {};
    NSCam::TuningUtils::eModule e_dump_module = eModule::kCSMCI;
    csmciFileCfg =
      odt->get_cfg_info(e_dump_module, stage, index, layer, action);

    const uint32_t width = 400;
    const uint32_t height = 400;
    const uint32_t size = width * height * 3;

    HAL_LLSD2_IF(true, "AICS ODT: e_dump_module(%d), stage(%d), index(%d), "
      "layer(%d), action(%d), size(%d), out_csmci(%p)",
      e_dump_module, stage, index, layer, action, size, pCtrl->out_csmci);
    if (pCtrl->out_csmci) {
      readODT(csmciFileCfg, size, static_cast<void*>(pCtrl->out_csmci));
    }
  }
  return;
}

void AiColorMgr::readODT(const NSCam::TuningUtils::mtk_tuning_cfg_info& fileCfg,
                         uint32_t size, void* buffer) {
  if (fileCfg.error == NSCam::TuningUtils::MtkTuningError::kOK) {
    const char *outName2 = fileCfg.file_path.c_str();
    FILE* pFile2 = nullptr;
    pFile2 = fopen(outName2, "r");
    if (pFile2 != NULL) {
      int fread_ret = fread(buffer, sizeof(uint8_t), size, pFile2);
      if (fread_ret != size) {
        HAL_LLSE1("fread fail: fread_ret(%d), size(%d)", fread_ret, size);
      }
      if (fclose(pFile2) < 0) {
        HAL_LLSE1("fclose return negative result.");
      }
    } else {
      HAL_LLSE1("can not fopen %s for ODT (read)", outName2);
    }
  } else {
    HAL_LLSE1("ODT Config Fail(%d)", fileCfg.error);
  }
  return;
}

AICS_INFO AiColorMgr::queryAicsInfo(mtk::isphal::v1_0::IspBlockControl* ctrl) {
  AICS_INFO aics_info = {
    .FRAME_ID = static_cast<uint32_t>(ctrl->base->u8Id),
    .RealLV = ctrl->base->ae_info.isp_data.i4RealLightValue_x10,
    .NoPrefCCT = static_cast<uint32_t>(ctrl->base->awb_info.cct),
  };
  return aics_info;
}

AISEG_INFO AiColorMgr::queryAisegInfo(
    mtk::isphal::v1_0::IspBlockControl* ctrl) {
  // init with test data
  AISEG_INFO aiseg_info = {
    .AISEG_FRAME_ID = test_AISEG_FRAME_ID,
    .AISEG_SIZE_W = test_AISEG_SIZE_W,
    .AISEG_SIZE_H = test_AISEG_SIZE_H,
    .AISEG_FLAG = test_AISEG_FLAG,
    .AISEG_MAP = const_cast<uint8_t*>(test_AISEG_MAP),
    .AICFD_MAP = const_cast<uint8_t*>(test_AICFD_MAP),
    .BUF_SIZE = test_BUF_SIZE
  };

  if (ctrl->base_imgsys->is_capture) {
    if (ctrl->in_ai_capture_info != nullptr) {
      aiseg_info.AISEG_FRAME_ID = ctrl->in_ai_capture_info->frameId;
      aiseg_info.AISEG_SIZE_W = ctrl->in_ai_capture_info->width;
      aiseg_info.AISEG_SIZE_H = ctrl->in_ai_capture_info->height;
      aiseg_info.AISEG_FLAG = ctrl->in_ai_capture_info->isAiSegMapValid;
      aiseg_info.AISEG_MAP = ctrl->in_ai_capture_info->mapAddress
                           + ctrl->in_ai_capture_info->labelmapOffset;
      aiseg_info.AICFD_MAP = ctrl->in_ai_capture_info->mapAddress
                           + ctrl->in_ai_capture_info->cvmapOffset;
      aiseg_info.MAP_SIZE = ctrl->in_ai_capture_info->mapSize;
    } else {
      HAL_LLE0("in_ai_capture_info is nullptr, use default test data");
    }
  } else {
    if (ctrl->in_ai_streaming_info != nullptr) {
      aiseg_info.AISEG_FRAME_ID = ctrl->in_ai_streaming_info->frameId;
      aiseg_info.AISEG_SIZE_W = ctrl->in_ai_streaming_info->width;
      aiseg_info.AISEG_SIZE_H = ctrl->in_ai_streaming_info->height;
      aiseg_info.AISEG_FLAG = ctrl->in_ai_streaming_info->isAiSegMapValid;
      aiseg_info.AISEG_MAP = ctrl->in_ai_streaming_info->mapAddress
                           + ctrl->in_ai_streaming_info->labelmapOffset;
      aiseg_info.AICFD_MAP = ctrl->in_ai_streaming_info->mapAddress
                           + ctrl->in_ai_streaming_info->cvmapOffset;
    } else {
      aiseg_info.AISEG_FRAME_ID = test_streaming_AISEG_FRAME_ID;
      aiseg_info.AISEG_SIZE_W = test_streaming_AISEG_SIZE_W;
      aiseg_info.AISEG_SIZE_H = test_streaming_AISEG_SIZE_H;
      aiseg_info.AISEG_FLAG = test_streaming_AISEG_FLAG;
      aiseg_info.AISEG_MAP = test_streaming_AISEG_MAP;
      aiseg_info.AICFD_MAP = test_streaming_AICFD_MAP;
      HAL_LLE0("in_ai_streaming_info is nullptr, use default test data");
    }
  }
  return aiseg_info;
}

AICS_ISP_DB_INDEX AiColorMgr::queryAicsDbIndex(CSMCS_DB_PARAM_T& db_data) {
  AICS_ISP_DB_INDEX aics_db_index = {
    .INDEX_FWAICS_LV_LO_CT_LO = db_data.INDEX_FWAICS_LV_LO_CT_LO,
    .INDEX_FWAICS_LV_LO_CT_UP = db_data.INDEX_FWAICS_LV_LO_CT_UP,
    .INDEX_FWAICS_LV_UP_CT_LO = db_data.INDEX_FWAICS_LV_UP_CT_LO,
    .INDEX_FWAICS_LV_UP_CT_UP = db_data.INDEX_FWAICS_LV_UP_CT_UP,
    .INDEX_CSMCS = db_data.INDEX_CSMCS,
    .INDEX_AICS_PARAM = db_data.INDEX_AICS_PARAM,
    .INDEX_AICOLOR_PARAM = db_data.INDEX_AICOLOR_PARAM,
  };
  return aics_db_index;
}

uint8_t* AiColorMgr::queryCsmci(mtk::isphal::v1_0::IspBlockControl* ctrl) {
  if (m_useAisegTestData) {
    return const_cast<uint8_t*>(test_CSMCI);
  } else {
    return ctrl->out_csmci;
  }
}
#endif  // EN_CSMCS_D1

bool AiColorMgr::isCsmcDbNull(const CSMC_DB_PARAM_T& db_data) {
  if (!db_data.fwaicolor_Param_LL || !db_data.fwaicolor_Param_LU ||
      !db_data.fwaicolor_Param_UL || !db_data.fwaicolor_Param_UU ||
      !db_data.aicolorparam_Param_Current) {
    HAL_LLE0("Null DB: fwaicolor_Param_LL(%p), fwaicolor_Param_LU(%p), "
             "fwaicolor_Param_UL(%p), fwaicolor_Param_UU(%p), "
             "aicolorparam_Param_Current(%p)",
             db_data.fwaicolor_Param_LL, db_data.fwaicolor_Param_LU,
             db_data.fwaicolor_Param_UL, db_data.fwaicolor_Param_UU,
             db_data.aicolorparam_Param_Current);
    return true;
  }
  return false;
}

VAICOLOR_WEI_INFO AiColorMgr::getWeightInfo(
    mtk::isphal::v1_0::IspBlockControl* ctrl) {
#if EN_CSMCS_D1
  if (ctrl->base_imgsys->tnr_fw_config.frameIndex == 0) {
    memset(&m_vaicsWeightHistory, 0, sizeof(m_vaicsWeightHistory));
    HAL_LLD2_IF(m_debug_log, "TNR frame == 0, reset vaics weight history");
  }
  VAICOLOR_WEI_INFO vaicolor_wei_info = {
    .WEI_OBJ_SKY = m_vaicsWeightHistory.WEI_OBJ_SKY[CURRENT_WEIGHT_IDX],
    .WEI_OBJ_PLANT = m_vaicsWeightHistory.WEI_OBJ_PLANT[CURRENT_WEIGHT_IDX],
    .WEI_OBJ_PERSON = m_vaicsWeightHistory.WEI_OBJ_PERSON[CURRENT_WEIGHT_IDX],
  };
  HAL_LLD2_IF(m_debug_log, "vaicolor_wei_info: CURRENT_WEIGHT_IDX(%d), "
    "WEI_OBJ_SKY(%d), WEI_OBJ_PLANT(%d), WEI_OBJ_PERSON(%d), frameIndex(%d)",
    CURRENT_WEIGHT_IDX, vaicolor_wei_info.WEI_OBJ_SKY,
    vaicolor_wei_info.WEI_OBJ_PLANT, vaicolor_wei_info.WEI_OBJ_PERSON,
    ctrl->base_imgsys->tnr_fw_config.frameIndex);
#else
  VAICOLOR_WEI_INFO vaicolor_wei_info = {};
#endif
  return vaicolor_wei_info;
}

VAICOLOR_FD_INFO AiColorMgr::getFDInfo(
    mtk::isphal::v1_0::IspBlockControl* ctrl) {
#if EN_CSMCS_D1
  if (ctrl->base_imgsys->tnr_fw_config.frameIndex == 0) {
    memset(&m_vaicsFDHistory, 0, sizeof(m_vaicsFDHistory));
    HAL_LLD2_IF(m_debug_log, "TNR frame == 0, reset vaics FD history");
  }
  VAICOLOR_FD_INFO vaicolor_fd_info = {
    .FD_ID = m_vaicsFDHistory.FD_ID,
    .RACE_LABEL = m_vaicsFDHistory.RACE_LABEL,
    .FD_W = m_vaicsFDHistory.FD_W,
    .FD_H = m_vaicsFDHistory.FD_H,
    .CSMCS_PIXEL_NUM = m_vaicsFDHistory.CSMCS_PIXEL_NUM,
  };
  HAL_LLD2_IF(m_debug_log, "vaicolor_fd_info: CURRENT_WEIGHT_IDX(%d), "
    "FD_ID(%d), RACE_LABEL(%d), frameIndex(%d)",
    CURRENT_WEIGHT_IDX, vaicolor_fd_info.FD_ID, vaicolor_fd_info.RACE_LABEL,
    ctrl->base_imgsys->tnr_fw_config.frameIndex);
#else
  VAICOLOR_FD_INFO vaicolor_fd_info = {};
#endif
  return vaicolor_fd_info;
}

uint32_t* AiColorMgr::queryCsmcso(mtk::isphal::v1_0::IspBlockControl* ctrl) {
  uint32_t* csmcso = nullptr;
  if (m_useAisegTestData) {
    if (ctrl->base_imgsys->is_capture) {
      csmcso = const_cast<uint32_t*>(test_CSMCSO);
    } else {
      csmcso = const_cast<uint32_t*>(test_streaming_CSMCSO);
    }
  } else {
    if (ctrl->base_imgsys->is_capture && ctrl->csmc_stat_capture_info.valid) {
      csmcso = reinterpret_cast<uint32_t*>(
                ctrl->csmc_stat_capture_info.in_csmcso.getVa());
    } else if (!ctrl->base_imgsys->is_capture &&
               ctrl->csmc_stat_streaming_info.valid) {
      csmcso = reinterpret_cast<uint32_t*>(
                ctrl->csmc_stat_streaming_info.in_csmcso.getVa());
    }
  }
  return csmcso;
}

AICOLOR_ISP_DB_INDEX AiColorMgr::queryAicolorDbIndex(CSMC_DB_PARAM_T& db_data) {
  AICOLOR_ISP_DB_INDEX aicolor_db_index = {
    .INDEX_FWAICOLOR_LV_LO_CT_LO = db_data.INDEX_FWAICOLOR_LV_LO_CT_LO,
    .INDEX_FWAICOLOR_LV_LO_CT_UP = db_data.INDEX_FWAICOLOR_LV_LO_CT_UP,
    .INDEX_FWAICOLOR_LV_UP_CT_LO = db_data.INDEX_FWAICOLOR_LV_UP_CT_LO,
    .INDEX_FWAICOLOR_LV_UP_CT_UP = db_data.INDEX_FWAICOLOR_LV_UP_CT_UP,
    .INDEX_AICOLOR_PARAM = db_data.INDEX_AICOLOR_PARAM,
  };
  return aicolor_db_index;
}

void AiColorMgr::logAiColorInput(const AICOLOR_IN_STRUCT& aicolor_in) {
  HAL_LLD2_IF(m_debug_log, "aicolor_in AI_ASSISTED_COLOR_FLAG(%d), "
    "AISEG_FLAG(%d), CSMCSO(%p), IS_CAPTURE(%d), IS_SIMPLE_CAPTURE(%d), "
    "UPPER_CT(%d), LOWER_CT(%d), UPPER_LV(%d), LOWER_LV(%d) "
    "aicolor_info FRAME_ID(%d), RealLV(%d), "
    "NoPrefCCT(%d) aicolor_db_index INDEX_FWAICOLOR_LV_LO_CT_LO(%d), "
    "INDEX_FWAICOLOR_LV_LO_CT_UP(%d), INDEX_FWAICOLOR_LV_UP_CT_LO(%d), "
    "INDEX_FWAICOLOR_LV_UP_CT_UP(%d), INDEX_AICOLOR_PARAM(%d)",
    aicolor_in.AI_ASSISTED_COLOR_FLAG, aicolor_in.AISEG_FLAG,
    aicolor_in.CSMCSO, aicolor_in.IS_CAPTURE, aicolor_in.IS_SIMPLE_CAPTURE,
    aicolor_in.UPPER_CT, aicolor_in.LOWER_CT, aicolor_in.UPPER_LV,
    aicolor_in.LOWER_LV, aicolor_in.aicolor_info.FRAME_ID,
    aicolor_in.aicolor_info.RealLV, aicolor_in.aicolor_info.NoPrefCCT,
    aicolor_in.aicolor_db_index.INDEX_FWAICOLOR_LV_LO_CT_LO,
    aicolor_in.aicolor_db_index.INDEX_FWAICOLOR_LV_LO_CT_UP,
    aicolor_in.aicolor_db_index.INDEX_FWAICOLOR_LV_UP_CT_LO,
    aicolor_in.aicolor_db_index.INDEX_FWAICOLOR_LV_UP_CT_UP,
    aicolor_in.aicolor_db_index.INDEX_AICOLOR_PARAM);
}

void AiColorMgr::NDD_AICOLOR(mtk::isphal::v1_0::IspBlockControl* ctrl) {
  INdd* ndd = INdd::getInstance();
  if (ndd && ndd->is_enable_ndd()) {
    HAL_LLSD2_IF(m_debug_log, "NDD category(%d), stage(%d), sensorId(%d)",
      ctrl->base_imgsys->rNdd_info.ndd_category,
      ctrl->base_imgsys->rNdd_info.ndd_data.stage,
      ctrl->base_imgsys->rNdd_info.ndd_data.sensorId);

    NddData ndd_data = ctrl->base_imgsys->rNdd_info.ndd_data;
    void* buffer = 0;
    int size = 0;
    ndd_data.stage =
      ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eStage;
    ndd_data.sensorId = static_cast<NSCam::TuningUtils::eSensorId>(
      ctrl->base_imgsys->sr_para.decision_param.staticInfo.sensorId);

    // size of CSMCSO: 18 x 1 bytes
    ndd_data.width = 18;
    ndd_data.height = 1;
    size = ndd_data.width * ndd_data.height * sizeof(int32_t);

    HAL_LLSD2_IF(m_debug_log, "update stage(%d), sensorId(%d), width(%d), "
      "height(%d), size(%d), capture.valid(%d), streaming.valid(%d)",
      ndd_data.stage, ndd_data.sensorId, ndd_data.width, ndd_data.height, size,
      ctrl->csmc_stat_capture_info.valid, ctrl->csmc_stat_streaming_info.valid);

    if (ctrl->csmc_stat_capture_info.valid &&
        ctrl->csmc_stat_capture_info.in_csmcso.getVa() != NULL) {
      buffer = reinterpret_cast<void*>(
        ctrl->csmc_stat_capture_info.in_csmcso.getVa());
      ndd->submit_request(ctrl->base_imgsys->rNdd_info.ndd_category,
                          eModule::kCSMCSO,
                          ndd_data, buffer, size);
    } else if (ctrl->csmc_stat_streaming_info.valid &&
               ctrl->csmc_stat_streaming_info.in_csmcso.getVa() != NULL) {
      buffer = reinterpret_cast<void*>(
        ctrl->csmc_stat_streaming_info.in_csmcso.getVa());
      ndd->submit_request(ctrl->base_imgsys->rNdd_info.ndd_category,
                          eModule::kCSMCSO,
                          ndd_data, buffer, size);
    }
  }
  return;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
};  // namespace NSIspTuning
