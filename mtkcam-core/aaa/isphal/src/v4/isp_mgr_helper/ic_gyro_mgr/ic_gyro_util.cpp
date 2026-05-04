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
/* MediaTek Inc. (C) 2022. All rights reserved.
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
#define LOG_TAG "ic_gyro_mgr"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

#include <BasicModule/auto/isp/isp_db_Type.h>
#include <ic_gyro_mgr/ic_gyro_mgr.h>

// utils
#include <Log_util.h>
#include <aaa_types.h>
#include <isphal/utils/InstanceTemplate.h>
#include <isphalimp/utils/ExifSwTag.h>
#include <isphalimp/utils/HalIspUtil.h>
#include <isphalimp/utils/Log.h>         // MTKISPHAL_LOG
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP
#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>
#include <mtkcam-interfaces/utils/ndd/INdd.h>
#include <mtkcam-interfaces/utils/odt/IOnDeviceTuning.h>

// custom
#include <camera_custom_nvram.h>
#include <isp_tuning.h>

#include <array>
#include <memory>
#include <unordered_map>
#include <utility>

namespace NSIspTuning {

void IcGyroMgr::logIcGyroInfo(mtk::isphal::v1_0::IspBlockControl* ctrl) {
  HAL_LLD2_IF(m_debug_log,
              "eis_wpe_map_x(%" PRIdPTR "), eis_wpe_map_y(%" PRIdPTR
              "), "
              "eis_wpe_map_x_p(%" PRIdPTR "), eis_wpe_map_y_p(%" PRIdPTR
              "), "
              "icgyro_mv(%" PRIdPTR "), icgyro_fst(%" PRIdPTR
              "), "
              "icgyro_mmg_fst(%" PRIdPTR "), icgyro_mil(%" PRIdPTR ")",
              ctrl->ic_gyro_info.eis_wpe_map_x.getVa(),
              ctrl->ic_gyro_info.eis_wpe_map_y.getVa(),
              ctrl->ic_gyro_info.eis_wpe_map_x_p.getVa(),
              ctrl->ic_gyro_info.eis_wpe_map_y_p.getVa(),
              ctrl->ic_gyro_info.icgyro_mv.getVa(),
              ctrl->ic_gyro_info.icgyro_fst.getVa(),
              ctrl->ic_gyro_info.icgyro_mmg_fst.getVa(),
              ctrl->ic_gyro_info.icgyro_mil.getVa());
  return;
}

void IcGyroMgr::init(mtk::isphal::v1_0::IspBlockControl* ctrl) {
  m_InitParam.src_wd = ctrl->base_imgsys->rWarpingInfo.CRT_IN_WD;
  m_InitParam.src_ht = ctrl->base_imgsys->rWarpingInfo.CRT_IN_HT;
  m_InitParam.inline_wd = ctrl->base_imgsys->rWarpingInfo.CRT_CROP_WD;
  m_InitParam.inline_ht = ctrl->base_imgsys->rWarpingInfo.CRT_CROP_HT;
  m_InitParam.wpe_map_wd = ctrl->ic_gyro_info.eis_wpe_map_x.getWidth();
  m_InitParam.wpe_map_ht = ctrl->ic_gyro_info.eis_wpe_map_y.getHeight();
  m_InitParam.gyro_wd = ctrl->ic_gyro_info.icgyro_mv.getWidth();
  m_InitParam.gyro_ht = ctrl->ic_gyro_info.icgyro_mv.getHeight();
  m_InitParam.inline_comp_gyro_wd = ctrl->ic_gyro_info.icgyro_mv.getWidth();
  m_InitParam.inline_comp_gyro_ht = ctrl->ic_gyro_info.icgyro_mv.getHeight();
  m_InitParam.wpe_max_wd =
      ctrl->ic_gyro_info.eis_wpe_map_x.getStride() / sizeof(int32_t);
  m_InitParam.gyro_max_wd =
      ctrl->ic_gyro_info.icgyro_mv.getStride() / sizeof(uint32_t);
  m_InitParam.mil_wd = ctrl->ic_gyro_info.icgyro_mil.getWidth();
  m_InitParam.mil_ht = ctrl->ic_gyro_info.icgyro_mil.getHeight();
  m_InitParam.mil_max_wd = ctrl->ic_gyro_info.icgyro_mil.getStride();
  m_InitParam.mockMode = (m_mockMode ? true : ctrl->base_imgsys->mock_imgsys);

  HAL_LLD2_IF(m_debug_log,
              "Init Param: "
              "src_wd(%u), src_ht(%u), "
              "inline_wd(%u), inline_ht(%u), "
              "wpe_map_wd(%u), wpe_map_ht(%u), "
              "gyro_wd(%u), gyro_ht(%u), "
              "inline_comp_gyro_wd(%u), inline_comp_gyro_ht(%u), "
              "wpe_max_wd(%u), gyro_max_wd(%u), "
              "mil_wd(%u), mil_ht(%u), mil_max_wd(%u), mockMode(%u)",
              m_InitParam.src_wd, m_InitParam.src_ht, m_InitParam.inline_wd,
              m_InitParam.inline_ht, m_InitParam.wpe_map_wd,
              m_InitParam.wpe_map_ht, m_InitParam.gyro_wd, m_InitParam.gyro_ht,
              m_InitParam.inline_comp_gyro_wd, m_InitParam.inline_comp_gyro_ht,
              m_InitParam.wpe_max_wd, m_InitParam.gyro_max_wd,
              m_InitParam.mil_wd, m_InitParam.mil_ht, m_InitParam.mil_max_wd,
              m_InitParam.mockMode);

  MRESULT result = m_ICGyroAlgo->Init(&m_InitParam, nullptr);
  if (result != S_INLINECOMPGYRO_OK) {
    HAL_LLE0("Error: ICGyroInit() failed, result(%d)", result);
  }

  return;
}

void IcGyroMgr::getWorkBufInfo() {
  MRESULT result = m_ICGyroAlgo->FeatureCtrl(
      INLINECOMPGYRO_FEATURE_GET_WORKBUF_INFO, nullptr, &m_GetWorkBufInfo);
  if (result != S_INLINECOMPGYRO_OK) {
    HAL_LLE0(
        "Error: ICGyroFeatureCtrl() with "
        "INLINECOMPGYRO_FEATURE_GET_WORKBUF_INFO failed, result(%d)",
        result);
  } else {
    HAL_LLD2_IF(m_debug_log, "Get Work Buf Info: ext_mem_size(%u)",
                m_GetWorkBufInfo.ext_mem_size);
  }
  return;
}

void IcGyroMgr::setWorkBufInfo() {
  m_WorkBuf.reserve(m_GetWorkBufInfo.ext_mem_size);
  m_SetWorkBufInfo.workbuf_addr = m_WorkBuf.data();
  m_SetWorkBufInfo.buf_size = m_GetWorkBufInfo.ext_mem_size;
  HAL_LLD2_IF(m_debug_log, "Set Work Buf Info: workbuf_addr(%p), buf_size(%u)",
              m_SetWorkBufInfo.workbuf_addr, m_SetWorkBufInfo.buf_size);

  MRESULT result = m_ICGyroAlgo->FeatureCtrl(
      INLINECOMPGYRO_FEATURE_SET_WORKBUF_INFO, &m_SetWorkBufInfo, nullptr);
  if (result != S_INLINECOMPGYRO_OK) {
    HAL_LLE0(
        "Error: ICGyroFeatureCtrl() with "
        "INLINECOMPGYRO_FEATURE_SET_WORKBUF_INFO failed, result(%d)",
        result);
  }
  return;
}

void IcGyroMgr::setProc(mtk::isphal::v1_0::IspBlockControl* ctrl,
                        const isp_fwicgyro_Param& db_data) {
  m_SetProcInfo.Input_EIS_WPE_MAP_x_Curr =
      reinterpret_cast<int*>(ctrl->ic_gyro_info.eis_wpe_map_x.getVa());
  m_SetProcInfo.Input_EIS_WPE_MAP_y_Curr =
      reinterpret_cast<int*>(ctrl->ic_gyro_info.eis_wpe_map_y.getVa());
  m_SetProcInfo.Input_EIS_WPE_MAP_x_Prev =
      reinterpret_cast<int*>(ctrl->ic_gyro_info.eis_wpe_map_x_p.getVa());
  m_SetProcInfo.Input_EIS_WPE_MAP_y_Prev =
      reinterpret_cast<int*>(ctrl->ic_gyro_info.eis_wpe_map_y_p.getVa());
  m_SetProcInfo.Input_gyro_mv =
      reinterpret_cast<unsigned int*>(ctrl->ic_gyro_info.icgyro_mv.getVa());

  m_SetProcInfo.wpe_timestamp = ctrl->base_imgsys->wpeTimeStamp;
  m_SetProcInfo.gyro_timestamp = ctrl->base_imgsys->gyro_timestamp;
  m_SetProcInfo.curr_iso = ctrl->system_info.iso;

  m_SetProcInfo.tuning_param = reinterpret_cast<NVRAM_FW_ICGYRO*>(
      const_cast<isp_fwicgyro_Param*>(&db_data));
  m_SetProcInfo.p_exif = reinterpret_cast<EXIF_FW_ICGYRO*>(
      GET_SW_TAG_POINTER(ICGYRO, sizeof(EXIF_FW_ICGYRO), ctrl->pIspSwTags));

  HAL_LLD2_IF(m_debug_log,
              "Set Proc Info: "
              "i4wpe_curr_x(%p), i4wpe_curr_y(%p), "
              "i4wpe_prev_x(%p), i4wpe_prev_y(%p), ui4Input_gyro_mv(%p), "
              "wpe_timestamp(%" PRIu64 "), gyro_timestamp(%" PRIu64
              "), curr_iso(%u)"
              "tuning_param(%p), p_exif(%p)",
              m_SetProcInfo.Input_EIS_WPE_MAP_x_Curr,
              m_SetProcInfo.Input_EIS_WPE_MAP_y_Curr,
              m_SetProcInfo.Input_EIS_WPE_MAP_x_Prev,
              m_SetProcInfo.Input_EIS_WPE_MAP_y_Prev,
              m_SetProcInfo.Input_gyro_mv, m_SetProcInfo.wpe_timestamp,
              m_SetProcInfo.gyro_timestamp, m_SetProcInfo.curr_iso,
              m_SetProcInfo.tuning_param, m_SetProcInfo.p_exif);
  if (ctrl->base_imgsys->mcnrIspInfo.INLINE_WARP) {
    if (m_SetProcInfo.Input_EIS_WPE_MAP_x_Curr == nullptr ||
        m_SetProcInfo.Input_EIS_WPE_MAP_y_Curr == nullptr ||
        m_SetProcInfo.Input_EIS_WPE_MAP_x_Prev == nullptr ||
        m_SetProcInfo.Input_EIS_WPE_MAP_y_Prev == nullptr ||
        m_SetProcInfo.Input_gyro_mv == nullptr) {
      CAT_LOGD("[CAT][ICGYRO_CHECK] inline_check_failed:1");
    }
  } else {
    if (m_SetProcInfo.Input_EIS_WPE_MAP_x_Curr != nullptr ||
        m_SetProcInfo.Input_EIS_WPE_MAP_y_Curr != nullptr ||
        m_SetProcInfo.Input_EIS_WPE_MAP_x_Prev != nullptr ||
        m_SetProcInfo.Input_EIS_WPE_MAP_y_Prev != nullptr ||
        m_SetProcInfo.Input_gyro_mv == nullptr) {
      CAT_LOGD("[CAT][ICGYRO_CHECK] noninline_check_failed:1");
    }
  }
  MRESULT result = m_ICGyroAlgo->FeatureCtrl(
      INLINECOMPGYRO_FEATURE_SET_PROC_INFO, &m_SetProcInfo, nullptr);
  if (result != S_INLINECOMPGYRO_OK) {
    HAL_LLE0(
        "Error: ICGyroFeatureCtrl() with "
        "INLINECOMPGYRO_FEATURE_SET_PROC_INFO failed, result(%d)",
        result);
  }
  return;
}

void IcGyroMgr::runMain(mtk::isphal::v1_0::IspBlockControl* ctrl) {
  m_ProcOut.ICGyro_MV =
      reinterpret_cast<unsigned int*>(ctrl->ic_gyro_info.icgyro_mv.getVa());
  m_ProcOut.ICGyro_FST =
      reinterpret_cast<unsigned int*>(ctrl->ic_gyro_info.icgyro_fst.getVa());

  m_ProcOut.ICGyro_MMG_FST =
      reinterpret_cast<int32_t*>(ctrl->ic_gyro_info.icgyro_mmg_fst.getVa());
  m_ProcOut.ICGyro_MMG_MIL =
      reinterpret_cast<int8_t*>(ctrl->ic_gyro_info.icgyro_mil.getVa());

  CAT_LOGD(
      "[CAT][MCNR] gyro_mv_stride:%lu icgyro_mmg_fst_stride:%lu "
      "icgyro_mil_stride:%lu",
      ctrl->ic_gyro_info.icgyro_mv.getStride(),
      ctrl->ic_gyro_info.icgyro_mmg_fst.getStride(),
      ctrl->ic_gyro_info.icgyro_mil.getStride());

  HAL_LLD2_IF(m_debug_log, "Proc Out: poinlinegyro VA(%p), ICGyro_FST VA(%p)",
              m_ProcOut.ICGyro_MV, m_ProcOut.ICGyro_FST);

  if (m_ProcOut.ICGyro_FST == nullptr) {
    HAL_LLE0("m_ProcOut.ICGyro_FST == nullptr, force return");
    return;
  }

  MRESULT result = m_ICGyroAlgo->Main(&m_SetProcInfo, &m_ProcOut);
  if (result != S_INLINECOMPGYRO_OK) {
    HAL_LLE0("Error: ICGyroMain() failed, result(%d)", result);
  } else {
    auto pisp_hist =
        reinterpret_cast<ISP_HISTORY_T*>(ctrl->buf_isp_history.getVa());
    pisp_hist->icgyro_hist.icgyro_bypass = m_ProcOut.ICGyro_FST_Bypass;
    pisp_hist->icgyro_hist.icgyro_valid = m_ProcOut.ICGyro_FST_Valid;
    HAL_LLD2_IF(m_debug_log, "Main: done. icgyro val(%d, %d), history ptr(%p)",
                pisp_hist->icgyro_hist.icgyro_bypass,
                pisp_hist->icgyro_hist.icgyro_valid, pisp_hist);
  }
  return;
}

void IcGyroMgr::dumpInputNDD(mtk::isphal::v1_0::IspBlockControl* ctrl) {
  INdd* ndd = INdd::getInstance();
  if (ndd && ndd->is_enable_ndd()) {
    HAL_LLSD2_IF(true, "NDD category(%d), stage(%d), sensorId(%d)",
                 ctrl->base_imgsys->rNdd_info.ndd_category,
                 ctrl->base_imgsys->rNdd_info.ndd_data.stage,
                 ctrl->base_imgsys->rNdd_info.ndd_data.sensorId);
    NddData ndd_data = ctrl->base_imgsys->rNdd_info.ndd_data;
    ndd_data.stage =
        ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eStage;
    ndd_data.sensorId = static_cast<NSCam::TuningUtils::eSensorId>(
        ctrl->base_imgsys->sr_para.decision_param.staticInfo.sensorId);
    HAL_LLSD2_IF(true, "update stage(%d), sensorId(%d)", ndd_data.stage,
                 ndd_data.sensorId);
    void* buffer = 0;
    int size = 0;

    if (m_SetProcInfo.Input_EIS_WPE_MAP_x_Curr != nullptr) {
      buffer = reinterpret_cast<void*>(m_SetProcInfo.Input_EIS_WPE_MAP_x_Curr);
      size = ctrl->ic_gyro_info.eis_wpe_map_x.getBufferSize();
      ndd_data.width = ctrl->ic_gyro_info.eis_wpe_map_x.getWidth();
      ndd_data.height = ctrl->ic_gyro_info.eis_wpe_map_x.getHeight();
      ndd->submit_request(ctrl->base_imgsys->rNdd_info.ndd_category,
                          eModule::kIC_GYRO_WPE_MAP_CURR_X, ndd_data, buffer,
                          size);
    }

    if (m_SetProcInfo.Input_EIS_WPE_MAP_y_Curr != nullptr) {
      buffer = reinterpret_cast<void*>(m_SetProcInfo.Input_EIS_WPE_MAP_y_Curr);
      size = ctrl->ic_gyro_info.eis_wpe_map_y.getBufferSize();
      ndd_data.width = ctrl->ic_gyro_info.eis_wpe_map_y.getWidth();
      ndd_data.height = ctrl->ic_gyro_info.eis_wpe_map_y.getHeight();
      ndd->submit_request(ctrl->base_imgsys->rNdd_info.ndd_category,
                          eModule::kIC_GYRO_WPE_MAP_CURR_Y, ndd_data, buffer,
                          size);
    }

    if (m_SetProcInfo.Input_EIS_WPE_MAP_x_Prev != nullptr) {
      buffer = reinterpret_cast<void*>(m_SetProcInfo.Input_EIS_WPE_MAP_x_Prev);
      size = ctrl->ic_gyro_info.eis_wpe_map_x_p.getBufferSize();
      ndd_data.width = ctrl->ic_gyro_info.eis_wpe_map_x_p.getWidth();
      ndd_data.height = ctrl->ic_gyro_info.eis_wpe_map_x_p.getHeight();
      ndd->submit_request(ctrl->base_imgsys->rNdd_info.ndd_category,
                          eModule::kIC_GYRO_WPE_MAP_PREV_X, ndd_data, buffer,
                          size);
    }

    if (m_SetProcInfo.Input_EIS_WPE_MAP_y_Prev != nullptr) {
      buffer = reinterpret_cast<void*>(m_SetProcInfo.Input_EIS_WPE_MAP_y_Prev);
      size = ctrl->ic_gyro_info.eis_wpe_map_y_p.getBufferSize();
      ndd_data.width = ctrl->ic_gyro_info.eis_wpe_map_y_p.getWidth();
      ndd_data.height = ctrl->ic_gyro_info.eis_wpe_map_y_p.getHeight();
      ndd->submit_request(ctrl->base_imgsys->rNdd_info.ndd_category,
                          eModule::kIC_GYRO_WPE_MAP_PREV_Y, ndd_data, buffer,
                          size);
    }

    if (m_SetProcInfo.Input_gyro_mv != nullptr) {
      size = ctrl->ic_gyro_info.icgyro_mv.getBufferSize();
      buffer = m_SetProcInfo.Input_gyro_mv;
      ndd_data.width = ctrl->ic_gyro_info.icgyro_mv.getWidth();
      ndd_data.height = ctrl->ic_gyro_info.icgyro_mv.getHeight();
      ndd->submit_request(ctrl->base_imgsys->rNdd_info.ndd_category,
                          eModule::kIC_GYRO_MV_IN, ndd_data, buffer, size);
    }

    if (m_SetProcInfo.tuning_param != nullptr) {
      size = sizeof(NVRAM_FW_ICGYRO);
      buffer = m_SetProcInfo.tuning_param;
      ndd_data.width = size;
      ndd_data.height = 1;
      ndd->submit_request(ctrl->base_imgsys->rNdd_info.ndd_category,
                          eModule::kIC_GYRO_TUNING, ndd_data, buffer, size);
    }
  }
  return;
}

void IcGyroMgr::dumpOutputNDD(mtk::isphal::v1_0::IspBlockControl* ctrl) {
  INdd* ndd = INdd::getInstance();
  if (ndd && ndd->is_enable_ndd()) {
    HAL_LLSD2_IF(true, "NDD category(%d), stage(%d), sensorId(%d)",
                 ctrl->base_imgsys->rNdd_info.ndd_category,
                 ctrl->base_imgsys->rNdd_info.ndd_data.stage,
                 ctrl->base_imgsys->rNdd_info.ndd_data.sensorId);
    NddData ndd_data = ctrl->base_imgsys->rNdd_info.ndd_data;
    ndd_data.stage =
        ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eStage;
    ndd_data.sensorId = static_cast<NSCam::TuningUtils::eSensorId>(
        ctrl->base_imgsys->sr_para.decision_param.staticInfo.sensorId);
    HAL_LLSD2_IF(true, "update stage(%d), sensorId(%d)", ndd_data.stage,
                 ndd_data.sensorId);
    void* buffer = 0;
    int size = 0;

    if (m_ProcOut.ICGyro_MV != nullptr) {
      buffer = reinterpret_cast<void*>(m_ProcOut.ICGyro_MV);
      size = ctrl->ic_gyro_info.icgyro_mv.getBufferSize();
      ndd_data.width = ctrl->ic_gyro_info.icgyro_mv.getWidth();
      ndd_data.height = ctrl->ic_gyro_info.icgyro_mv.getHeight();
      ndd->submit_request(ctrl->base_imgsys->rNdd_info.ndd_category,
                          eModule::kIC_GYRO_MV_OUT, ndd_data, buffer, size);
    }

    if (m_ProcOut.ICGyro_FST != nullptr) {
      buffer = reinterpret_cast<void*>(m_ProcOut.ICGyro_FST);
      size = ctrl->ic_gyro_info.icgyro_fst.getBufferSize();
      ndd_data.width = ctrl->ic_gyro_info.icgyro_fst.getWidth();
      ndd_data.height = ctrl->ic_gyro_info.icgyro_fst.getHeight();
      ndd->submit_request(ctrl->base_imgsys->rNdd_info.ndd_category,
                          eModule::kIC_GYRO_FST, ndd_data, buffer, size);
    }
    if (m_ProcOut.ICGyro_MMG_FST) {
      buffer = reinterpret_cast<void*>(m_ProcOut.ICGyro_MMG_FST);
      size = ctrl->ic_gyro_info.icgyro_mmg_fst.getBufferSize();
      ndd_data.width = ctrl->ic_gyro_info.icgyro_mmg_fst.getWidth();
      ndd_data.height = ctrl->ic_gyro_info.icgyro_mmg_fst.getHeight();
      ndd->submit_request(ctrl->base_imgsys->rNdd_info.ndd_category,
                          eModule::kIC_GYRO_MMG_FST, ndd_data, buffer, size);
    }
    if (m_ProcOut.ICGyro_MMG_MIL) {
      buffer = reinterpret_cast<void*>(m_ProcOut.ICGyro_MMG_MIL);
      size = ctrl->ic_gyro_info.icgyro_mil.getBufferSize();
      ndd_data.width = ctrl->ic_gyro_info.icgyro_mil.getWidth();
      ndd_data.height = ctrl->ic_gyro_info.icgyro_mil.getHeight();
      ndd->submit_request(ctrl->base_imgsys->rNdd_info.ndd_category,
                          eModule::kIC_GYRO_MIL, ndd_data, buffer, size);
    }
  }
  return;
}

void IcGyroMgr::outputODT(mtk::isphal::v1_0::IspBlockControl* ctrl) {
  auto odt = NSCam::TuningUtils::IOdtUtils::getInstance(m_sensor_index);
  if (odt && odt->is_enable()) {
    // input
    int32_t stage =
        ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eStage;
    int32_t layer = ctrl->base_imgsys->rNdd_info.ndd_data.layer;
    uint32_t action =
        ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eAction;
    uint64_t request_id = ctrl->base->u8Id;

    // output
    NSCam::TuningUtils::mtk_tuning_cfg_info odtFileCfg = {};
    uint32_t size = 0;
    // ICGyro mil ODT
    if (ctrl->base_imgsys->rNdd_info.ndd_category == eCategory::kSTREAMING) {
      odtFileCfg = odt->get_cfg_info(request_id, eModule::kIC_GYRO_MIL, stage,
                                     layer, action);
    }
    size = ctrl->ic_gyro_info.icgyro_mil.getBufferSize();
    mtk::isphal::readODT(odtFileCfg, size,
                         static_cast<void*>(m_ProcOut.ICGyro_MMG_MIL));

    // ICGyro mmg fst ODT
    if (ctrl->base_imgsys->rNdd_info.ndd_category == eCategory::kSTREAMING) {
      odtFileCfg = odt->get_cfg_info(request_id, eModule::kIC_GYRO_MMG_FST,
                                     stage, layer, action);
    }
    size = ctrl->ic_gyro_info.icgyro_mmg_fst.getBufferSize();
    mtk::isphal::readODT(odtFileCfg, size,
                         static_cast<void*>(m_ProcOut.ICGyro_MMG_FST));

    HAL_LLSD2_IF(true, "odt category(%d), stage(%d), sensorId(%d)",
                 ctrl->base_imgsys->rNdd_info.ndd_category,
                 ctrl->base_imgsys->rNdd_info.ndd_data.stage,
                 ctrl->base_imgsys->rNdd_info.ndd_data.sensorId);
  }
  return;
}

void IcGyroMgr::inputODT(mtk::isphal::v1_0::IspBlockControl* ctrl) {
  auto odt = NSCam::TuningUtils::IOdtUtils::getInstance(m_sensor_index);
  if (odt && odt->is_enable()) {
    // input
    int32_t stage =
        ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eStage;
    int32_t layer = ctrl->base_imgsys->rNdd_info.ndd_data.layer;
    uint32_t action =
        ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eAction;
    uint64_t request_id = ctrl->base->u8Id;
    // output
    NSCam::TuningUtils::mtk_tuning_cfg_info odtFileCfg = {};
    uint32_t size = 0;
    // eix wpe max x curr ODT
    if (m_SetProcInfo.Input_EIS_WPE_MAP_x_Curr != nullptr) {
      odtFileCfg = odt->get_cfg_info(
          request_id, eModule::kIC_GYRO_WPE_MAP_CURR_X, stage, layer, action);
      size = ctrl->ic_gyro_info.eis_wpe_map_x.getBufferSize();
      mtk::isphal::readODT(
          odtFileCfg, size,
          static_cast<void*>(m_SetProcInfo.Input_EIS_WPE_MAP_x_Curr));
    }

    // eix wpe max y curr ODT
    if (m_SetProcInfo.Input_EIS_WPE_MAP_y_Curr != nullptr) {
      odtFileCfg = odt->get_cfg_info(
          request_id, eModule::kIC_GYRO_WPE_MAP_CURR_Y, stage, layer, action);
      size = ctrl->ic_gyro_info.eis_wpe_map_y.getBufferSize();
      mtk::isphal::readODT(
          odtFileCfg, size,
          static_cast<void*>(m_SetProcInfo.Input_EIS_WPE_MAP_y_Curr));
    }

    // eix wpe max x pre ODT
    if (m_SetProcInfo.Input_EIS_WPE_MAP_x_Prev != nullptr) {
      odtFileCfg = odt->get_cfg_info(
          request_id, eModule::kIC_GYRO_WPE_MAP_PREV_X, stage, layer, action);
      size = ctrl->ic_gyro_info.eis_wpe_map_x_p.getBufferSize();
      mtk::isphal::readODT(
          odtFileCfg, size,
          static_cast<void*>(m_SetProcInfo.Input_EIS_WPE_MAP_x_Prev));
    }

    // eix wpe max Y pre ODT
    if (m_SetProcInfo.Input_EIS_WPE_MAP_y_Prev != nullptr) {
      odtFileCfg = odt->get_cfg_info(
          request_id, eModule::kIC_GYRO_WPE_MAP_PREV_Y, stage, layer, action);
      size = ctrl->ic_gyro_info.eis_wpe_map_y_p.getBufferSize();
      mtk::isphal::readODT(
          odtFileCfg, size,
          static_cast<void*>(m_SetProcInfo.Input_EIS_WPE_MAP_y_Prev));
    }

    if (m_SetProcInfo.Input_gyro_mv != nullptr) {
      odtFileCfg = odt->get_cfg_info(request_id, eModule::kIC_GYRO_MV_IN, stage,
                                     layer, action);
      size = ctrl->ic_gyro_info.icgyro_mv.getBufferSize();
      mtk::isphal::readODT(odtFileCfg, size,
                           static_cast<void*>(m_SetProcInfo.Input_gyro_mv));
    }

    if (m_SetProcInfo.tuning_param != nullptr) {
      odtFileCfg = odt->get_cfg_info(request_id, eModule::kIC_GYRO_TUNING,
                                     stage, layer, action);
      size = sizeof(NVRAM_FW_ICGYRO);
      mtk::isphal::readODT(odtFileCfg, size,
                           static_cast<void*>(m_SetProcInfo.tuning_param));
    }

    HAL_LLSD2_IF(true, "odt category(%d), stage(%d), sensorId(%d)",
                 ctrl->base_imgsys->rNdd_info.ndd_category,
                 ctrl->base_imgsys->rNdd_info.ndd_data.stage,
                 ctrl->base_imgsys->rNdd_info.ndd_data.sensorId);
  }
  return;
}

void IcGyroMgr::reset() {
  MRESULT result = m_ICGyroAlgo->Reset();
  if (result != S_INLINECOMPGYRO_OK) {
    HAL_LLE0("Error: ICGyroReset() failed, result(%d)", result);
  } else {
    HAL_LLD2_IF(m_debug_log, "Reset: done");
  }
  return;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
};  // namespace NSIspTuning
