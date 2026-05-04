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
#define LOG_TAG "isplsc_mgr_custom"

#include <isplsc_mgr/isplsc_mgr_custom.h>

// utils
#include <aaa_types.h>
#include <isphal/utils/InstanceTemplate.h>
#include <isphalimp/utils/ExifSwTag.h>
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOG

#include <ShadingTblTransform.h>
#include <lsc/ILscTable.h>
#include <mtkcam-core/aaa/lsc_mgr/include/LscMgrApiStruct.h>
#include <mtkcam-core/aaa/lsc_mgr/lsc_util/LscUtil.h>
#include <mtkcam-core/aaa/lsc_mgr/lsc_util/SampleGainTable.h>
#include <mtkcam-core/aaa/lsc_mgr/lsc_util/lsc_tbl/ILscTbl.h>
#include <mtkcam-core/aaa/lsc_mgr/lsc_util/lsc_tbl/TransformTableUtil.h>

#include <memory>
#include <unordered_map>
#include <utility>
#include <vector>

#define MY_INST mtk::isphal::INST_T<IspLscMgrCustom>
typedef std::pair<size_t, uint64_t> myIns;
struct my_hash {
  std::size_t operator()(const myIns& ins) const {
    return ins.first ^ ins.second;
  }
};
static std::unordered_map<myIns, MY_INST, my_hash> gMultitonIspLscMgrCustom;
static std::mutex g_multiton_lock;

namespace NSIspTuning {
IspLscMgrCustom* IspLscMgrCustom::createInstance(uint32_t const sensor_idx,
                                                 uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  if (sensor_idx >= SENSOR_IDX_MAX) {
    MTKISPHAL_LOGE("[%s] Unsupport sensor Index: %d", __FUNCTION__,
                   sensor_idx);
    return nullptr;
  }

  MY_INST& rSingleton =
      gMultitonIspLscMgrCustom[std::make_pair(sensor_idx, user_id)];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance =
        std::make_unique<IspLscMgrCustom>(sensor_idx, user_id);
  });

  return rSingleton.instance.get();
}

IspLscMgrCustom* IspLscMgrCustom::getInstance(uint32_t const sensor_idx,
                                              uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  MY_INST& rSingleton =
      gMultitonIspLscMgrCustom[std::make_pair(sensor_idx, user_id)];

  if (rSingleton.instance) {
    return rSingleton.instance.get();
  } else {
    MTKISPHAL_LOGE("[%s] You must create instance before get !!! (%d)\n",
                   __FUNCTION__, sensor_idx);

    return nullptr;
  }
}
isp_fwra_out IspLscMgrCustom::calculateCustomRA(
    FW_RA_INPUT_INFO_T& fwRaInput,
    mtk::isphal::v1_0::IspBlockControl* ctrl) {
  isp_fwra_out RA_out = {};
  RA_out.sw_ra_val = 32;
  RA_out.hw_ra_val = 32;
  MTKISPHAL_LOGD_IF(m_debug, "[%s] custom mode, use default SWRA(%d)/HWRA(%d)",
                    __FUNCTION__, RA_out.sw_ra_val, RA_out.hw_ra_val);
  return RA_out;
}

void IspLscMgrCustom::calculateCustomShadingTable(
    mtk::isphal::v1_0::IspBlockControl* ctrl,
    isp_tsfparaextbl_Param& db_data,
    uint8_t* output) {
  CALC_CUSTOM_SHADING_TABLE_INPUT_T input = {
      .ctrl = ctrl,
      .db_data = db_data,
      .workingBuffer = m_transformWorkingBuffer,
      .workingBufferIsInit = m_transformWorkingBufferIsInit,
      .sensorIndex = m_sensor_idx,
      .dumpCount = m_dumpCount,
  };
  uint8_t* shading_table = nullptr;
  uint32_t* init_hw_coef = nullptr;
  uint8_t* tsfo_buffer = nullptr;
  ILscTable::Config rCfg = {};
  uint32_t width = 0;
  uint32_t height = 0;
  uint32_t grid_x = 0;
  uint32_t grid_y = 0;
  NSIspTuning::SW_SHADING_CUSTOM_EXIF* p_exif = nullptr;
  PREPARE_DATA_FOR_CUSTOM_SHADING_INOUT_T parepareDataInout = {
      .shading_table = shading_table,
      .init_hw_coef = init_hw_coef,
      .tsfo_buffer = tsfo_buffer,
      .rCfg = rCfg,
      .width = width,
      .height = height,
      .grid_x = grid_x,
      .grid_y = grid_y,
      .p_exif = p_exif,
  };
  prepareDataForCustomShading(input, parepareDataInout);

  std::vector<unsigned int> resultGainTable;
  uint32_t gain_grid_x = 0;
  uint32_t gain_grid_y = 0;
  uint32_t third_party_gain_1x = 0;
  bool cap_enable = false;
  CALCULATE_CUSTOM_SHADING_IMP_INOUT_T calculateImpInout = {
      .resultGainTable = resultGainTable,
      .gain_grid_x = gain_grid_x,
      .gain_grid_y = gain_grid_y,
      .third_party_gain_1x = third_party_gain_1x,
      .width = width,
      .height = height,
      .tsfo_buffer = tsfo_buffer,
      .p_exif = p_exif,
      .cap_enable = cap_enable,
  };
  calculateCustomShadingImp(input, calculateImpInout);

  vector<uint8_t> outputTbl;
  outputTbl.resize(MTK_IMG_LSCI_TABLE_SIZE);
  UNPACKED_GAIN_TO_COEF_INPUT_T transGainToCoefInput = {
      .unpackedGainTable = resultGainTable,
      .raw_wd = width,
      .raw_ht = height,
      .in_grid_x = gain_grid_x,
      .in_grid_y = gain_grid_y,
      .third_party_gain_1x = third_party_gain_1x,
      .log_en = true,
  };
  TRANSFORM_WORKING_BUFFER_AND_TABLE_T transGainToCoefInOut = {
      .workingBufferIsInit = input.workingBufferIsInit,
      .workingBuffer = input.workingBuffer,
      .outputCoefTable = outputTbl,
  };
  transGainToCoef(transGainToCoefInput, transGainToCoefInOut);

  bool isCustomShadingCap =
      mtk::isphal::GET_PROP("vendor.debug.customShadingCap.enable", cap_enable);

  MTKISPHAL_LOGD_IF(
      m_debug,
      "[%s] tableSize(%d), shading_table(%p), "
      "init_hw_coef(%p), tsfo_buffer(%p), width(%d), height(%d), grid_x(%d), "
      "grid_y(%d), cap_enable(%d), isCustomShadingCap(%d), p_exif(%p)",
      __FUNCTION__, MTK_IMG_LSCI_TABLE_SIZE, shading_table, init_hw_coef,
      tsfo_buffer, width, height, grid_x, grid_y, cap_enable,
      isCustomShadingCap, p_exif);

  if (isCustomShadingCap) {
    ::memcpy(output, outputTbl.data(), MTK_IMG_LSCI_TABLE_SIZE);
    DUMP_CUSTOM_SHADING_TABLE_INOUT_T dumpInout = {
        .sensorIndex = input.sensorIndex,
        .magicNumber = input.ctrl->base->ae_info.isp_data.u4MagicNumber,
        .width = width,
        .height = height,
        .dumpCount = input.dumpCount,
        .outputCoefTable = outputTbl,
    };
    int32_t dumpEn =
        mtk::isphal::GET_PROP("vendor.debug.lscmgr.custom.dump", 0);
    if (dumpEn) {
      dumpCustomShadingTable(dumpInout);
    }
  } else {
    ::memcpy(output, init_hw_coef, MTK_IMG_LSCI_TABLE_SIZE);
  }
  return;
}

void IspLscMgrCustom::prepareDataForCustomShading(
    CALC_CUSTOM_SHADING_TABLE_INPUT_T& input,
    PREPARE_DATA_FOR_CUSTOM_SHADING_INOUT_T& inout) {
  inout.shading_table = const_cast<uint8_t*>(input.ctrl->base_shading_table);
  inout.init_hw_coef = reinterpret_cast<uint32_t*>(inout.shading_table +
                                                   sizeof(ILscTable::Config) +
                                                   sizeof(ILscTable::RsvdData));
  inout.tsfo_buffer = const_cast<uint8_t*>(input.ctrl->base_tsfso);
  ::memcpy(&inout.rCfg, inout.shading_table, sizeof(ILscTable::Config));
  inout.width = input.ctrl->base->rCropRzInfo.sTGout.width();
  inout.height = input.ctrl->base->rCropRzInfo.sTGout.height();
  inout.grid_x = inout.rCfg.i4GridX;
  inout.grid_y = inout.rCfg.i4GridY;

  inout.p_exif = reinterpret_cast<NSIspTuning::SW_SHADING_CUSTOM_EXIF*>(
      GET_SW_TAG_POINTER(RA, sizeof(NSIspTuning::SW_SHADING_CUSTOM_EXIF),
                         input.ctrl->pIspSwTags));

  MTKISPHAL_LOGD_IF(
      m_debug,
      "[%s] magicNumber(%d), aeStable(%d), LV(%d), "
      "ISO(%d), Shutter(%lu), CCT(%d), AWB gain(%d, %d, %d), AWB lock(%d), "
      "flash_type(%d), flash_status(%d), buf_flash_status(%d), u4AvgY(%d), "
      "u4LuxValue_x10000(%d), bAELock(%d), focus_range_mac(%d), "
      "focus_range_inf(%d), zoom_range_tele(%d), zoom_range_wide(%d), "
      "focus_position(%d), zoom_position(%d), gyroData(%d, %d, %d), "
      "resultGainTable(%d, %d, %d, %d, %d), "
      "sizeof(NSIspTuning::SW_SHADING_CUSTOM_EXIF)(%zu)",
      __FUNCTION__, input.ctrl->base->ae_info.isp_data.u4MagicNumber,
      input.ctrl->base->ae_info.isp_data.bAEStable,
      input.ctrl->base->ae_info.isp_data.i4LightValue_x10,
      input.ctrl->base->ae_info.exp_table.table[AE_EXP_MODE_NE_T].gainRA_x100,
      input.ctrl->base->ae_info.exp_table.table[AE_EXP_MODE_NE_T].exposure_ns,
      input.ctrl->base->awb_info.cct,
      input.ctrl->base->awb_info.current_awbgain.i4R,
      input.ctrl->base->awb_info.current_awbgain.i4G,
      input.ctrl->base->awb_info.current_awbgain.i4B,
      input.ctrl->base->awb_info.awb_lock,
      input.ctrl->base_3a->lsc_info.flash_type,
      input.ctrl->base_3a->lsc_info.flash_status,
      input.ctrl->base_3a->lsc_info.buf_flash_status,
      input.ctrl->base_3a->lsc_info.u4AvgY,
      input.ctrl->base_3a->lsc_info.u4LuxValue_x10000,
      input.ctrl->base_3a->lsc_info.bAELock,
      input.ctrl->base_3a->lsc_info.focus_range_mac,
      input.ctrl->base_3a->lsc_info.focus_range_inf,
      input.ctrl->base_3a->lsc_info.zoom_range_tele,
      input.ctrl->base_3a->lsc_info.zoom_range_wide,
      input.ctrl->base_3a->lsc_info.focus_position,
      input.ctrl->base_3a->lsc_info.zoom_position,
      input.ctrl->base_3a->lsc_info.gyroData[0],
      input.ctrl->base_3a->lsc_info.gyroData[1],
      input.ctrl->base_3a->lsc_info.gyroData[2],
      input.ctrl->base_3a->lsc_info.resultGainTable[0],
      input.ctrl->base_3a->lsc_info.resultGainTable[1],
      input.ctrl->base_3a->lsc_info.resultGainTable[2],
      input.ctrl->base_3a->lsc_info.resultGainTable[3],
      input.ctrl->base_3a->lsc_info.resultGainTable[4],
      sizeof(NSIspTuning::SW_SHADING_CUSTOM_EXIF));

  return;
}

void IspLscMgrCustom::dumpCustomShadingTable(
    DUMP_CUSTOM_SHADING_TABLE_INOUT_T& inout) {
  ILscTbl currentTbl;
  currentTbl.setConfig(inout.width, inout.height, DEFAULT_GRID_X_SIZE,
                       DEFAULT_GRID_Y_SIZE);
  currentTbl.setData(inout.outputCoefTable.data(), currentTbl.getSize());
  char strFileName[512] = {'\0'};
  LSC_SNPRINTF(strFileName, 512,
               "/data/vendor/camera_dump/shading_custom/"
               "count%06d_sensor%02d_magic%04d_w%dxh%d_x%dxy%d_cap_coef.tbl",
               inout.dumpCount, inout.sensorIndex, inout.magicNumber,
               inout.width, inout.height, DEFAULT_GRID_X_SIZE,
               DEFAULT_GRID_Y_SIZE);
  currentTbl.dump(strFileName);
  inout.dumpCount++;
  return;
}

void IspLscMgrCustom::calculateCustomShadingImp(
    CALC_CUSTOM_SHADING_TABLE_INPUT_T& input,
    CALCULATE_CUSTOM_SHADING_IMP_INOUT_T& inout) {
  MTKISPHAL_LOGD_IF(m_debug,
                    "[%s] width(%d), height(%d), tsfo_buffer(%p), "
                    "p_exif(%p)",
                    __FUNCTION__, inout.width, inout.height, inout.tsfo_buffer,
                    inout.p_exif);

  /* Custom capture flow implementation */
  inout.resultGainTable.resize(SAMPLE_GRID_X * SAMPLE_GRID_Y * 4);
  ::memcpy(inout.resultGainTable.data(),
           input.ctrl->base_3a->lsc_info.resultGainTable,
           inout.resultGainTable.size() * sizeof(unsigned int));
  inout.gain_grid_x = SAMPLE_GRID_X;
  inout.gain_grid_y = SAMPLE_GRID_Y;
  inout.third_party_gain_1x = SAMPLE_GAIN_1X;
  inout.cap_enable = true;

  for (int i = 0; i < 70; i++) {
    inout.p_exif->SW_SHADING_CUSTOM_reserved[i] = i;
  }

  return;
}
};  // namespace NSIspTuning
