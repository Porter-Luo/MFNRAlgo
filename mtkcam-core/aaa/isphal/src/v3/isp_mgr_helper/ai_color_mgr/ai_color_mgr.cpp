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
#define LOG_TAG "ai_color_mgr"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

#include <BasicModule/auto/isp/isp_db_Type.h>
#include <ai_color_mgr/ai_color_mgr.h>
#include <ai_color_mgr/ai_color_test_data.h>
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
#include <isp_tuning_custom.h>

#include <array>
#include <memory>
#include <unordered_map>
#include <utility>

// using namespace NSIspTuning;
#define MY_INST std::weak_ptr<AiColorMgr>
typedef std::pair<size_t, uint64_t> myIns;
struct my_hash {
  std::size_t operator()(const myIns& ins) const {
    return ins.first ^ ins.second;
  }
};
static std::unordered_map<myIns, MY_INST, my_hash> gMultitonAiColorMgr;
static std::mutex g_multiton_lock;

namespace NSIspTuning {

std::shared_ptr<AiColorMgr>
AiColorMgr::createInstance(uint32_t const sensor_idx,
                           uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  std::shared_ptr<AiColorMgr> rSingleton =
  gMultitonAiColorMgr[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() == nullptr) {
    rSingleton = std::make_shared<AiColorMgr>(sensor_idx, user_id);

    gMultitonAiColorMgr[std::make_pair(sensor_idx, user_id)] = rSingleton;

    HAL_LLD0("allocate instance for idx %d, user id %llu, addr (%p)",
             sensor_idx, user_id, rSingleton.get());
  }

  return rSingleton;
}

std::shared_ptr<AiColorMgr>
AiColorMgr::getInstance(uint32_t const sensor_idx, uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  std::shared_ptr<AiColorMgr> rSingleton =
    gMultitonAiColorMgr[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() != nullptr) {
    return rSingleton;
  } else {
    HAL_LLE0("You must create instance before get !!! (%d, %lu)",
             sensor_idx, user_id);

    return nullptr;
  }
}

AiColorMgr::AiColorMgr(uint32_t const sensor_idx, uint64_t const user_id)
    : m_sensor_index(sensor_idx)
    , m_user_id(user_id)
    , m_csmsRegHistory {}
#if EN_CSMCS_D1
    , m_csmcsRegHistory {}
#endif
    , m_isAicsFirstTime(true)
    , m_isAicolorFirstTime(true) {
  m_debug_log = mtk::isphal::GET_PROP("vendor.debug.ai_color.log", 0);
  m_useAisegTestData =
    mtk::isphal::GET_PROP("vendor.debug.ai_color.test_data", 0);
}

#if EN_CSMCS_D1
void AiColorMgr::fwAlgocalculateAICS(mtk::isphal::v1_0::IspBlockControl* ctrl,
                                     CSMCS_DB_PARAM_T db_data,
                                     mtk_img_uapi_regmap_raw_csmcs* p_regs) {
  HAL_LLD2_IF(m_debug_log, "+");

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
    return;
  }

  AICS_INFO aics_info = {
    .FRAME_ID = static_cast<uint32_t>(ctrl->base->u8Id),
    .RealLV = ctrl->base->ae_info.isp_data.i4RealLightValue_x10,
    .NoPrefCCT = static_cast<uint32_t>(ctrl->base->awb_info.cct),
  };
  mtk::isphal::CAMERA_TUNING_FD_INFO_T fd_info =
    ctrl->base_imgsys->rFdInfo_p2Domain;

  HAL_LLD2_IF(m_debug_log, "queryAisegInfo");
  uint32_t frameId = 0;
  uint32_t width = 0;
  uint32_t height = 0;
  uint8_t* labelMap = nullptr;
  uint8_t* cvMap = nullptr;
  uint32_t bufferSize = 0;
  bool valid = false;
  AISEG_INFO aiseg_info = {
    .AISEG_FRAME_ID = frameId,
    .AISEG_SIZE_W = width,
    .AISEG_SIZE_H = height,
    .AISEG_FLAG = valid,
    .AISEG_MAP = labelMap,
    .AICFD_MAP = cvMap,
    .BUF_SIZE = bufferSize,
  };
  queryAisegInfo(ctrl, &aiseg_info);

  bufferSize = FW_AICS_BUFSIZE_QUERY(aiseg_info);
  aiseg_info.BUF_SIZE = bufferSize;
  HAL_LLD2_IF(m_debug_log, "FW_AICS_BUFSIZE_QUERY BUF_SIZE(%d)",
    aiseg_info.BUF_SIZE);

  std::unique_ptr<uint8_t[]> workingBuffer;
  workingBuffer = std::make_unique<uint8_t[]>(aiseg_info.BUF_SIZE);

  AICS_ISP_DB_INDEX aics_db_index = {
    .INDEX_FWAICS_LV_LO_CT_LO = db_data.INDEX_FWAICS_LV_LO_CT_LO,
    .INDEX_FWAICS_LV_LO_CT_UP = db_data.INDEX_FWAICS_LV_LO_CT_UP,
    .INDEX_FWAICS_LV_UP_CT_LO = db_data.INDEX_FWAICS_LV_UP_CT_LO,
    .INDEX_FWAICS_LV_UP_CT_UP = db_data.INDEX_FWAICS_LV_UP_CT_UP,
    .INDEX_CSMCS = db_data.INDEX_CSMCS,
    .INDEX_AICS_PARAM = db_data.INDEX_AICS_PARAM,
    .INDEX_AICOLOR_PARAM = db_data.INDEX_AICOLOR_PARAM,
  };

  int enable = mtk::isphal::GET_PROP("vendor.debug.fw_aics.enable", 1);
  const bool isSimpleCapture = false;  // reserved option
  uint32_t RRZ_IN_W = ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.width();
  uint32_t RRZ_IN_H = ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.height();
  AICS_IN_STRUCT aics_in = {
    .AI_ASSISTED_COLOR_FLAG = enable,
    .IS_CAPTURE = ctrl->base_imgsys->is_capture,
    .IS_SIMPLE_CAPTURE = isSimpleCapture,
    .UPPER_CT = db_data.UPPER_CT,
    .LOWER_CT = db_data.LOWER_CT,
    .UPPER_LV = db_data.UPPER_LV,
    .LOWER_LV = db_data.LOWER_LV,
    .aiseg_info = aiseg_info,
    .aics_info = aics_info,
    .fd_info = fd_info,
    .RRZ_IN_W = RRZ_IN_W,
    .RRZ_IN_H = RRZ_IN_H,
    .aics_db_index = aics_db_index,
    .db_fwaics_lv_lo_ct_lo = *(db_data.fwaics_Param_LL),
    .db_fwaics_lv_lo_ct_up = *(db_data.fwaics_Param_LU),
    .db_fwaics_lv_up_ct_lo = *(db_data.fwaics_Param_UL),
    .db_fwaics_lv_up_ct_up = *(db_data.fwaics_Param_UU),
    .db_csmcs = *(db_data.csmcs_Param_Current),
    .db_aics_param = *(db_data.aicsparam_Param_Current),
    .db_aicolor_param = *(db_data.aicolorparam_Param_Current),
  };

  HAL_LLD2_IF(m_debug_log, "GET_SW_TAG_POINTER");
  void* p_exif =
    GET_SW_TAG_POINTER(AICS, sizeof(AICS_EXIF_INFO), ctrl->pIspSwTags);

  uint8_t* CSMCI = nullptr;
  if (m_useAisegTestData) {
    CSMCI = test_CSMCI;
  } else {
    CSMCI = ctrl->out_csmci;
  }

  AICS_OUT_STRUCT aics_out = {
    .aics_tbl = p_regs,
    .AI_WEIGHT_MAP = CSMCI,
    .exif_info = reinterpret_cast<AICS_EXIF_INFO*>(p_exif),
  };
  AICS_INOUT_STRUCT aics_inout = {
    .aics_prv = &m_csmcsRegHistory,
    .IS_FIRST_TIME = m_isAicsFirstTime,
    .BUFADDR = workingBuffer.get(),
  };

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

  CAT_LOGD("[CAT][ISP] AICS_ReqID:%lu AICS_FRAME_ID:%d AICS_NEED_EXIF:%d",
           ctrl->base->u8Id, aics_in.aics_info.FRAME_ID,
           p_exif ? 1 : 0);

  FW_AICS_CALCULATE(aics_in, aics_out, aics_inout);

  ODT_AICS(ctrl);
  NDD_AICS(ctrl);

  HAL_LLD2_IF(m_debug_log, "-");

  return;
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
    ndd_data.stage = ctrl->base_imgsys->rMapping_Info.eStage;
    ndd_data.sensorId = static_cast<NSCam::TuningUtils::eSensorId>(
      ctrl->base_imgsys->sr_para.decision_param.staticInfo.sensorId);
    HAL_LLSD2_IF(m_debug_log, "update stage(%d), sensorId(%d)",
      ndd_data.stage, ndd_data.sensorId);

    if (m_useAisegTestData) {
      buffer = reinterpret_cast<void*>(test_CSMCI);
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
        ndd_data.height = 400;
        ndd_data.bitResultion = 8;
        ndd_data.signedness = 0;
        size = ndd_data.width * ndd_data.height;
        ndd->submit_request(ctrl->base_imgsys->rNdd_info.ndd_category,
                            eModule::kFWAICS_CV,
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
    int32_t stage = pCtrl->base_imgsys->rMapping_Info.eStage;
    int32_t index = pCtrl->base->multi_frame_bss_index;
    int32_t layer = pCtrl->base_imgsys->rNdd_info.ndd_data.layer;
    uint32_t action = pCtrl->base_imgsys->rMapping_Info.eAction;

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

void AiColorMgr::queryAisegInfo(
    mtk::isphal::v1_0::IspBlockControl* ctrl, AISEG_INFO* aiseg_info) {
  if (m_useAisegTestData) {
    aiseg_info->AISEG_FRAME_ID = test_AISEG_FRAME_ID;
    aiseg_info->AISEG_SIZE_W = test_AISEG_SIZE_W;
    aiseg_info->AISEG_SIZE_H = test_AISEG_SIZE_H;
    aiseg_info->AISEG_FLAG = test_AISEG_FLAG;
    aiseg_info->AISEG_MAP = test_AISEG_MAP;
    aiseg_info->AICFD_MAP = test_AICFD_MAP;
  } else if (ctrl->in_ai_capture_info != nullptr) {
    aiseg_info->AISEG_FRAME_ID = ctrl->in_ai_capture_info->frameId;
    aiseg_info->AISEG_SIZE_W = ctrl->in_ai_capture_info->width;
    aiseg_info->AISEG_SIZE_H = ctrl->in_ai_capture_info->height;
    aiseg_info->AISEG_FLAG = ctrl->in_ai_capture_info->isAiSegMapValid;
    aiseg_info->AISEG_MAP = ctrl->in_ai_capture_info->mapAddress
                          + ctrl->in_ai_capture_info->labelmapOffset;
    aiseg_info->AICFD_MAP = ctrl->in_ai_capture_info->mapAddress
                          + ctrl->in_ai_capture_info->cvmapOffset;
  } else {
    HAL_LLE0("in_ai_capture_info is nullptr");
  }

  return;
}
#endif

void AiColorMgr::fwAlgocalculateAICOLOR(
    mtk::isphal::v1_0::IspBlockControl* ctrl, CSMC_DB_PARAM_T db_data,
    mtk_img_uapi_regmap_raw_csmc* p_regs) {
  if (!db_data.fwaicolor_Param_LL || !db_data.fwaicolor_Param_LU ||
      !db_data.fwaicolor_Param_UL || !db_data.fwaicolor_Param_UU ||
      !db_data.aicolorparam_Param_Current) {
    HAL_LLE0("Null DB: fwaicolor_Param_LL(%p), fwaicolor_Param_LU(%p), "
             "fwaicolor_Param_UL(%p), fwaicolor_Param_UU(%p), "
             "aicolorparam_Param_Current(%p)",
             db_data.fwaicolor_Param_LL, db_data.fwaicolor_Param_LU,
             db_data.fwaicolor_Param_UL, db_data.fwaicolor_Param_UU,
             db_data.aicolorparam_Param_Current);
    return;
  }

  AICOLOR_INFO aicolor_info = {
    .FRAME_ID = static_cast<uint32_t>(ctrl->base->u8Id),
    .RealLV = ctrl->base->ae_info.isp_data.i4RealLightValue_x10,
    .NoPrefCCT = static_cast<uint32_t>(ctrl->base->awb_info.cct),
  };
  mtk::isphal::CAMERA_TUNING_FD_INFO_T fd_info =
    ctrl->base_imgsys->rFdInfo_p2Domain;

  AICOLOR_ISP_DB_INDEX aicolor_db_index = {
    .INDEX_FWAICOLOR_LV_LO_CT_LO = db_data.INDEX_FWAICOLOR_LV_LO_CT_LO,
    .INDEX_FWAICOLOR_LV_LO_CT_UP = db_data.INDEX_FWAICOLOR_LV_LO_CT_UP,
    .INDEX_FWAICOLOR_LV_UP_CT_LO = db_data.INDEX_FWAICOLOR_LV_UP_CT_LO,
    .INDEX_FWAICOLOR_LV_UP_CT_UP = db_data.INDEX_FWAICOLOR_LV_UP_CT_UP,
    .INDEX_AICOLOR_PARAM = db_data.INDEX_AICOLOR_PARAM,
  };

  uint32_t* csmcso = nullptr;
  bool valid = false;

  if (m_useAisegTestData) {
    csmcso = test_CSMCSO;
    valid = test_AISEG_FLAG;
  } else {
    if (ctrl->csmc_stat_info.valid) {
      valid = true;
      csmcso =
        reinterpret_cast<uint32_t*>(ctrl->csmc_stat_info.in_csmcso.getVa());
    }
  }

  int enable = mtk::isphal::GET_PROP("vendor.debug.fw_aicolor.enable", 1);
  if (enable == 0) {
    valid = false;
  }

  const bool isSimpleCapture = false;  // reserved option
  AICOLOR_IN_STRUCT aicolor_in = {
    .AI_ASSISTED_COLOR_FLAG = valid,
    .AISEG_FLAG = valid,
    .CSMCSO = csmcso,
    .IS_CAPTURE = ctrl->base_imgsys->is_capture,
    .IS_SIMPLE_CAPTURE = isSimpleCapture,
    .UPPER_CT = db_data.UPPER_CT,
    .LOWER_CT = db_data.LOWER_CT,
    .UPPER_LV = db_data.UPPER_LV,
    .LOWER_LV = db_data.LOWER_LV,
    .aicolor_info = aicolor_info,
    .fd_info = fd_info,
    .aicolor_db_index = aicolor_db_index,
    .db_fwaicolor_lv_lo_ct_lo = *(db_data.fwaicolor_Param_LL),
    .db_fwaicolor_lv_lo_ct_up = *(db_data.fwaicolor_Param_LU),
    .db_fwaicolor_lv_up_ct_lo = *(db_data.fwaicolor_Param_UL),
    .db_fwaicolor_lv_up_ct_up = *(db_data.fwaicolor_Param_UU),
    .db_aicolor_param = *(db_data.aicolorparam_Param_Current),
  };

  void* p_exif =
    GET_SW_TAG_POINTER(AICOLOR, sizeof(AICOLOR_EXIF_INFO), ctrl->pIspSwTags);
  AICOLOR_OUT_STRUCT aicolor_out = {
    .aicolor_tbl = p_regs,
    .exif_info = reinterpret_cast<AICOLOR_EXIF_INFO*>(p_exif),
  };
  AICOLOR_INOUT_STRUCT aicolor_inout = {
    .aicolor_prv = &m_csmsRegHistory,
    .IS_FIRST_TIME = m_isAicolorFirstTime,
  };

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

  CAT_LOGD("[CAT][ISP] AIColor_ReqID:%lu AIColor_NEED_EXIF:%d",
           ctrl->base->u8Id, p_exif ? 1 : 0);

  FW_AICOLOR_CALCULATE(aicolor_in, aicolor_out, aicolor_inout);

  NDD_AICOLOR(ctrl);

  return;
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
    ndd_data.stage = ctrl->base_imgsys->rMapping_Info.eStage;
    ndd_data.sensorId = static_cast<NSCam::TuningUtils::eSensorId>(
      ctrl->base_imgsys->sr_para.decision_param.staticInfo.sensorId);
    HAL_LLSD2_IF(m_debug_log, "update stage(%d), sensorId(%d)",
      ndd_data.stage, ndd_data.sensorId);

    if (ctrl->csmc_stat_info.valid &&
        ctrl->csmc_stat_info.in_csmcso.getVa() != NULL) {
      buffer = reinterpret_cast<void*>(ctrl->csmc_stat_info.in_csmcso.getVa());
      // size of CSMCSO: 18 x 1 bytes
      ndd_data.width = 18;
      ndd_data.height = 1;
      size = ndd_data.width * ndd_data.height * sizeof(int32_t);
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
