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
#define LOG_TAG "OPN"

#include <af_assist_utils.h>
#include <algo_flow/af_assist_flow_open.h>

#include <string.h>
#include <array>
#include <memory>
#include <mutex>

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
template <typename T>
struct INST_T {
  std::once_flag onceFlag;
  std::unique_ptr<T> instance;
};

#define AF_ASST_SENSOR_IDX_MAX 8
#define MY_INST_AFASST INST_T<AfAssistFlowOpen>
static std::array<MY_INST_AFASST, AF_ASST_SENSOR_IDX_MAX> g_Multiton;

AfAssistFlowOpen* AfAssistFlowOpen::GetInstance(int32_t sensor_index) {
  if (sensor_index >= AF_ASST_SENSOR_IDX_MAX || sensor_index < 0) {
    return NULL;
  }

  MY_INST_AFASST& rSingleton = g_Multiton[sensor_index];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<AfAssistFlowOpen>(sensor_index);
  });

  return rSingleton.instance.get();
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
AfAssistFlowOpen::AfAssistFlowOpen(int32_t sensor_dev) {
  m_sensor_dev = sensor_dev;
  m_cur_pd_area_num = 0;
  m_prv_pd_area_num = 0;
  memset(m_cur_pd_area, 0,
         sizeof(struct pd_roi_info) * MAX_SIZE_OF_AFASSIST_ROI);
  memset(m_prv_pd_area, 0,
         sizeof(struct pd_roi_info) * MAX_SIZE_OF_AFASSIST_ROI);
  m_pAfAsstBufMgrOpen = nullptr;
  memset(&m_config_data_open, 0,
         sizeof(struct NSCamAfAsst::config_data_open_t));
  memset(m_pd_calib_data, 0, sizeof(uint8_t) * PD_CALIB_DATA_SIZE);
  m_pd_calib_data_size = 0;
  memset(&m_result_data, 0, sizeof(struct af_assist_output_result));
  m_image_x_size = 0;
  m_image_y_size = 0;
  m_debug_enable = 0;
  m_debug_pd_dump = 0;
  memset(&m_util_list, 0, sizeof(struct UtilFuncPtr));
  memset(m_log_str, 0, sizeof(char) * 2048);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
AfAssistFlowOpen::~AfAssistFlowOpen() {}

int32_t AfAssistFlowOpen::Config(
    const struct af_assist_flow_config& config_data,
    const struct pd_hw_info& pd_distribution_info,
    const UtilFuncPtr& func_ptr) {
  int32_t ret = 0;
  const struct pd_profile_data& pd_profile = config_data.pd_profile;
  const struct camera_calib_data& calib_data = config_data.calib_data;
  m_util_list = func_ptr;

  AFASST_LOGD("[%s] dev(%d) +", __FUNCTION__, m_sensor_dev);

  m_debug_enable = config_data.debug_enable;
  m_debug_pd_dump = config_data.debug_pd_dump;

  m_cur_pd_area_num = 0;
  m_prv_pd_area_num = 0;
  memset(m_cur_pd_area, 0,
         sizeof(struct pd_roi_info) * MAX_SIZE_OF_AFASSIST_ROI);
  memset(m_prv_pd_area, 0,
         sizeof(struct pd_roi_info) * MAX_SIZE_OF_AFASSIST_ROI);

  memset(&m_config_data_open, 0,
         sizeof(struct NSCamAfAsst::config_data_open_t));

  NSCamAfAsst::SPDProfile_t s_pd_profile;
  memset(&s_pd_profile, 0, sizeof(NSCamAfAsst::SPDProfile_t));
  s_pd_profile.BufType = pd_profile.buffer_type;
  s_pd_profile.uImgXsz = pd_profile.image_x_size;
  s_pd_profile.uImgYsz = pd_profile.image_y_size;
  s_pd_profile.uFullXsz = pd_profile.full_raw_x_size;
  s_pd_profile.uFullYsz = pd_profile.full_raw_y_size;
  s_pd_profile.i4SensorMode = pd_profile.sensor_mode;
  s_pd_profile.i4CurrSensorId = pd_profile.sensor_id;
  s_pd_profile.bSensorModeSupportPD = pd_profile.sensor_mode_support_pd;
  s_pd_profile.i4DebugEnable = m_debug_enable;

  m_image_x_size = pd_profile.image_x_size;
  m_image_y_size = pd_profile.image_y_size;

  if (m_pAfAsstBufMgrOpen == nullptr) {
    m_pAfAsstBufMgrOpen =
        NSCamAfAsst::AfAsstBufMgrOpen::createInstance(s_pd_profile);
    ret = 1;
    if (m_pd_calib_data_size == 0) {
      m_pd_calib_data_size = calib_data.pd_calib_data_size;
      memcpy(m_pd_calib_data, calib_data.pd_calib_data,
             sizeof(uint8_t) * m_pd_calib_data_size);
    }

    // in order to get camsv data, need to set default ROI
    m_cur_pd_area_num = 1;
    m_cur_pd_area[0].type = 0;
    m_cur_pd_area[0].roi.x = m_image_x_size / 2 - m_image_x_size / 20;
    m_cur_pd_area[0].roi.y = m_image_y_size / 2 - m_image_y_size / 20;
    m_cur_pd_area[0].roi.width = m_image_x_size / 10;
    m_cur_pd_area[0].roi.height = m_image_y_size / 10;
    m_cur_pd_area[0].roi.info = 0;
  }

  AFASST_LOGD("[%s] dev(%d) -", __FUNCTION__, m_sensor_dev);

  return ret;
}

int32_t AfAssistFlowOpen::Start() {
  int32_t ret = 0;

  AFASST_LOGD("[%s] dev(%d) +", __FUNCTION__, m_sensor_dev);

  /*
     3rd party PD flow
     1. Get PD addr's register addr's list from AfAsstBufMgrOpen.
     2. According PD register addr's list, read PD register data from
     SensorInterface.
     3. set PD register (addr, data) to AfAsstBufMgrOpen
  */
  if (m_pAfAsstBufMgrOpen) {
    uint32_t arg1 = 0;
    uint16_t* arg2 = nullptr;

    ret = m_pAfAsstBufMgrOpen->SendCommand(
        NSCamAfAsst::PDBUFMGR_OPEN_CMD_GET_REG_SETTING_LIST,
        reinterpret_cast<void*>(&arg1), reinterpret_cast<void*>(&arg2));
    if (ret) {
      AFASST_LOGD("[%s] dev(%d), arg1(%d), arg2(%p)", __FUNCTION__,
                  m_sensor_dev, arg1, arg2);
      for (uint32_t i = 0; i < arg1 / 2; i += 2) {
        AFASST_LOGD("[%s] dev(%d) Addr(0x%x) Data(0x%x)", __FUNCTION__,
                    m_sensor_dev, arg2[i], arg2[i + 1]);
      }
    }

    m_pAfAsstBufMgrOpen->SetCalibrationData(m_pd_calib_data_size,
                                            m_pd_calib_data);
  }

  AFASST_LOGD("[%s] dev(%d) -", __FUNCTION__, m_sensor_dev);

  return ret;
}

int32_t AfAssistFlowOpen::UpdateTuningInfo(
    const struct afassist_tuning_info& tuning_info,
    char* tuning_db_path) {
  int32_t ret = 0;

  return ret;
}

int32_t AfAssistFlowOpen::Calculate(const struct mtk_statistic_pd& pd_data,
                                    struct analysis_data* pAnalysisData) {
  int32_t ret = 0;
  uint32_t pd_config_number = 0;
  uint32_t pd_win_mode;

  if (pAnalysisData == nullptr) {
    return -1;
  }

  struct afasst_af_info& af_info = pAnalysisData->af_info;

  if (0 < af_info.afasst_roi_num &&
      af_info.afasst_roi_num <= MAX_NUMBER_OF_PD_ROIS_FOR_3RD_PARTY_LIB) {
    m_cur_pd_area_num = af_info.afasst_roi_num;
    memcpy(m_cur_pd_area, af_info.afasst_roi_info,
           sizeof(struct pd_roi_info) * af_info.afasst_roi_num);
  }

  if (m_pAfAsstBufMgrOpen) {
    int32_t size = pd_data.pd_stat[0].size;
    uint8_t* pd_raw = new uint8_t[size];
    memcpy(pd_raw, pd_data.pd_stat[0].raw_data, sizeof(uint8_t) * size);
    int32_t res = m_pAfAsstBufMgrOpen->SendCommand(
        NSCamAfAsst::PDBUFMGR_OPEN_CMD_GET_CUR_BUF_SETTING_INFO,
        reinterpret_cast<void*>(&size), reinterpret_cast<void*>(&pd_raw),
        reinterpret_cast<void*>(&pd_config_number),
        reinterpret_cast<void*>(&pd_win_mode));

    /* sensor is configured as fiexible window mode */
    if (res && pd_win_mode == 2) {
      if (m_config_data_open.config_number != pd_config_number) {
        AFASST_LOGW(
            "[%s] #(%d) dev(%d) wait PD ROI to take effect, config(%d/%d)",
            __FUNCTION__, pAnalysisData->magic_number, m_sensor_dev,
            m_config_data_open.config_number, pd_config_number);
        m_result_data.pd_res_pkg[AF_ASSIST_TYPE_CV].updated = MFALSE;
        return 0;
      }
    } else {
      AFASST_LOGW(
          "[%s] #(%d) dev(%d) pd buffer manager for open is not configure as "
          "fiexible mode(mode:%d) or send command fail(res:%d).",
          __FUNCTION__, pAnalysisData->magic_number, m_sensor_dev,
          pd_config_number, res);

      pd_win_mode = 0;
    }

    for (uint32_t i = 0; i < m_config_data_open.roi_number; i++) {
      // pAnalysisData->adpt_comp_pos[i] =
      // pAnalysisData->af_info.afasst_roi_info[i].type =
      // m_config_data_open.roi[i].roi_info.type;
      // pAnalysisData->af_info.afasst_roi_info[i].roi.x =
      // m_config_data_open.roi[i].roi_info.roi.x;
      // pAnalysisData->af_info.afasst_roi_info[i].roi.y =
      // m_config_data_open.roi[i].roi_info.roi.y;
      // pAnalysisData->af_info.afasst_roi_info[i].roi.width =
      // m_config_data_open.roi[i].roi_info.roi.width;
      // pAnalysisData->af_info.afasst_roi_info[i].roi.height =
      // m_config_data_open.roi[i].roi_info.roi.height;
      pAnalysisData->af_info.afasst_roi_info[i].roi.info =
          pd_win_mode ? m_config_data_open.roi[i].config_info : 0xFF;
    }

    m_pAfAsstBufMgrOpen->SetDataBuf(pd_data.pd_stat[0].size, pd_raw,
                                    pAnalysisData->magic_number);

    if (pd_raw) {
      delete[] pd_raw;
      pd_raw = nullptr;
    }

    {
      struct af_assist_output_result* p_result = &m_result_data;

      AFASST_LOGD_IF(m_debug_enable,
                     "#(%d) [%s] mode(0x%x) cfgNum(0x%x) numROIs(%d)",
                     pAnalysisData->magic_number, __FUNCTION__, pd_win_mode,
                     pd_config_number, pAnalysisData->af_info.afasst_roi_num);

      p_result->pd_res_pkg[AF_ASSIST_TYPE_CV].magic_number =
          pAnalysisData->magic_number;
      p_result->pd_res_pkg[AF_ASSIST_TYPE_CV].roi_number =
          pAnalysisData->af_info.afasst_roi_num;
      p_result->pd_res_pkg[AF_ASSIST_TYPE_CV].algo_type =
          0x0100;  // (uint32_t)eAF_ASSIST_CV_CPU;

      NSCamAfAsst::SPDROIInput_T iPDInputData;
      // AF_ASSIST_RESULT_T oPdOutputData;
      NSCamAfAsst::SPDROIResult_T oPdOutputData;

      for (uint32_t i = 0; i < pAnalysisData->af_info.afasst_roi_num; i++) {
        iPDInputData.curLensPos = pAnalysisData->adpt_comp_pos[i];
        iPDInputData.XSizeOfImage = m_image_x_size;
        iPDInputData.YSizeOfImage = m_image_y_size;
        /*
            iPDInputData.ROI.roi.x      =
           pAnalysisData->af_info.afasst_roi_info[i].roi.x;
           iPDInputData.ROI.roi.y =
           pAnalysisData->af_info.afasst_roi_info[i].roi.y;
            iPDInputData.ROI.roi.width  =
           pAnalysisData->af_info.afasst_roi_info[i].roi.width;
            iPDInputData.ROI.roi.height =
           pAnalysisData->af_info.afasst_roi_info[i].roi.height;
            iPDInputData.ROI.type       =
           pAnalysisData->af_info.afasst_roi_info[i].type;
        */
        iPDInputData.ROI.sPDROI.i4X =
            pAnalysisData->af_info.afasst_roi_info[i].roi.x;
        iPDInputData.ROI.sPDROI.i4Y =
            pAnalysisData->af_info.afasst_roi_info[i].roi.y;
        iPDInputData.ROI.sPDROI.i4W =
            pAnalysisData->af_info.afasst_roi_info[i].roi.width;
        iPDInputData.ROI.sPDROI.i4H =
            pAnalysisData->af_info.afasst_roi_info[i].roi.height;
        iPDInputData.ROI.sType =
            /*(eAF_ROI_TYPE_T)*/ pAnalysisData->af_info.afasst_roi_info[i].type;
        iPDInputData.cfgInfo =
            pAnalysisData->af_info.afasst_roi_info[i].roi.info;
        iPDInputData.afegain = pAnalysisData->afe_gain;
        iPDInputData.mode = pd_win_mode;

        // memset(&oPdOutputData, 0, sizeof(AF_ASSIST_RESULT_T));
        memset(&oPdOutputData, 0, sizeof(NSCamAfAsst::SPDROIResult_T));
        m_pAfAsstBufMgrOpen->GetDefocus(iPDInputData, oPdOutputData);

        p_result->pd_res_pkg[AF_ASSIST_TYPE_CV]
            .roi_result[i]
            .cur_focus_pos = iPDInputData.curLensPos;
        p_result->pd_res_pkg[AF_ASSIST_TYPE_CV]
            .roi_result[i]
            .targ_focus_pos = oPdOutputData.DesLensPos;
        p_result->pd_res_pkg[AF_ASSIST_TYPE_CV].roi_result[i].confidence =
            oPdOutputData.Confidence;
        p_result->pd_res_pkg[AF_ASSIST_TYPE_CV]
            .roi_result[i]
            .confidence_level = oPdOutputData.ConfidenceLevel;
        p_result->pd_res_pkg[AF_ASSIST_TYPE_CV]
            .roi_result[i]
            .phase_difference = oPdOutputData.PhaseDifference;
        /*      p_result->pd_res_pkg[AF_ASSIST_TYPE_CV].roi_result[i].roi_info.type
           = iPDInputData.ROI.type;
            p_result->pd_res_pkg[AF_ASSIST_TYPE_CV].roi_result[i].roi_info.roi.x
           = iPDInputData.ROI.roi.x;
            p_result->pd_res_pkg[AF_ASSIST_TYPE_CV].roi_result[i].roi_info.roi.y
           = iPDInputData.ROI.roi.y;
            p_result->pd_res_pkg[AF_ASSIST_TYPE_CV].roi_result[i].roi_info.roi.width
           = iPDInputData.ROI.roi.width;
            p_result->pd_res_pkg[AF_ASSIST_TYPE_CV].roi_result[i].roi_info.roi.height
           = iPDInputData.ROI.roi.height;
            p_result->pd_res_pkg[AF_ASSIST_TYPE_CV].roi_result[i].roi_info.roi.info
           = iPDInputData.ROI.roi.info;
        */
        p_result->pd_res_pkg[AF_ASSIST_TYPE_CV].roi_result[i].roi_info.type =
            (int32_t)iPDInputData.ROI.sType;
        p_result->pd_res_pkg[AF_ASSIST_TYPE_CV].roi_result[i].roi_info.roi.x =
            iPDInputData.ROI.sPDROI.i4X;
        p_result->pd_res_pkg[AF_ASSIST_TYPE_CV].roi_result[i].roi_info.roi.y =
            iPDInputData.ROI.sPDROI.i4Y;
        p_result->pd_res_pkg[AF_ASSIST_TYPE_CV]
            .roi_result[i]
            .roi_info.roi.width = iPDInputData.ROI.sPDROI.i4W;
        p_result->pd_res_pkg[AF_ASSIST_TYPE_CV]
            .roi_result[i]
            .roi_info.roi.height = iPDInputData.ROI.sPDROI.i4H;
        p_result->pd_res_pkg[AF_ASSIST_TYPE_CV]
            .roi_result[i]
            .roi_info.roi.info = iPDInputData.ROI.sPDROI.i4Info;
        p_result->pd_res_pkg[AF_ASSIST_TYPE_CV]
            .roi_result[i]
            .saturation_percent = 0;

        AFASST_LOGD_IF(
            m_debug_enable,
            "#(%d) [%s] win#%d(%d/%d/%d/%d/%d) Confidence(%3d) "
            "LensPos(%4d/%4d->%4d) PD value(%7ld) SaturationPercent(%d)",
            pAnalysisData->magic_number, __FUNCTION__, i,
            p_result->pd_res_pkg[AF_ASSIST_TYPE_CV]
                .roi_result[i]
                .roi_info.type,
            p_result->pd_res_pkg[AF_ASSIST_TYPE_CV]
                .roi_result[i]
                .roi_info.roi.x,
            p_result->pd_res_pkg[AF_ASSIST_TYPE_CV]
                .roi_result[i]
                .roi_info.roi.y,
            p_result->pd_res_pkg[AF_ASSIST_TYPE_CV]
                .roi_result[i]
                .roi_info.roi.width,
            p_result->pd_res_pkg[AF_ASSIST_TYPE_CV]
                .roi_result[i]
                .roi_info.roi.height,
            p_result->pd_res_pkg[AF_ASSIST_TYPE_CV].roi_result[i].confidence,
            p_result->pd_res_pkg[AF_ASSIST_TYPE_CV]
                .roi_result[i]
                .cur_focus_pos,
            pAnalysisData->lens_info.focus_pos,
            p_result->pd_res_pkg[AF_ASSIST_TYPE_CV]
                .roi_result[i]
                .targ_focus_pos,
            p_result->pd_res_pkg[AF_ASSIST_TYPE_CV]
                .roi_result[i]
                .phase_difference,
            p_result->pd_res_pkg[AF_ASSIST_TYPE_CV]
                .roi_result[i]
                .saturation_percent);
      }
      p_result->pd_res_pkg[AF_ASSIST_TYPE_CV].updated = MTRUE;
    }
  }
  return ret;
}

int32_t AfAssistFlowOpen::GetResult(
    struct af_assist_output_result* result_data) {
  struct af_assist_output_result* p_result = &m_result_data;
  int32_t ret = 0;

  if (result_data && p_result) {
    memcpy(result_data, p_result, sizeof(struct af_assist_output_result));
    ret = 1;
  }

  return ret;
}

int32_t AfAssistFlowOpen::Stop() {
  if (m_pAfAsstBufMgrOpen) {
    // m_pAfAsstBufMgrOpen->destroyInstance();
    m_pAfAsstBufMgrOpen = nullptr;
  }
  return 0;
}

int32_t AfAssistFlowOpen::GetSensrRegSetting(uint32_t* size,
                                             uint16_t** p_register) {
  int32_t ret = 0;

  if (m_pAfAsstBufMgrOpen) {
    uint32_t arg1 = 0;
    uint16_t* arg2 = nullptr;

    ret = m_pAfAsstBufMgrOpen->SendCommand(
        NSCamAfAsst::PDBUFMGR_OPEN_CMD_GET_REG_SETTING_LIST,
        reinterpret_cast<void*>(&arg1), reinterpret_cast<void*>(&arg2));

    if (ret) {
      *size = arg1;
      *p_register = arg2;
    }
  }

  return ret;
}

int32_t AfAssistFlowOpen::SetSensrRegSetting(uint32_t* size,
                                             uint16_t** p_register) {
  int32_t ret = 0;

  ret = (m_prv_pd_area_num != m_cur_pd_area_num) ? 1 : 0;
  if (ret == 0) {
    for (uint32_t i = 0; i < m_cur_pd_area_num; i++) {
      m_prv_pd_area[i].roi.info = m_cur_pd_area[i].roi.info = 0;
    }
    if ((memcmp(m_prv_pd_area, m_cur_pd_area,
                sizeof(struct pd_roi_info) * m_cur_pd_area_num) != 0)) {
      ret = 1;
    }
  }

  if (ret) {
    m_prv_pd_area_num = m_cur_pd_area_num;
    memcpy(m_prv_pd_area, m_cur_pd_area,
           sizeof(struct pd_roi_info) * m_cur_pd_area_num);

    struct NSCamAfAsst::config_data_open_t config_data_open;

    memset(&config_data_open, 0,
           sizeof(struct NSCamAfAsst::config_data_open_t));
    config_data_open.roi_number = m_cur_pd_area_num;

    for (uint32_t i = 0; i < config_data_open.roi_number; i++) {
      config_data_open.roi[i].roi_info.type = m_cur_pd_area[i].type;
      config_data_open.roi[i].roi_info.pd_roi.x = m_cur_pd_area[i].roi.x;
      config_data_open.roi[i].roi_info.pd_roi.y = m_cur_pd_area[i].roi.y;
      config_data_open.roi[i].roi_info.pd_roi.width =
          m_cur_pd_area[i].roi.width;
      config_data_open.roi[i].roi_info.pd_roi.height =
          m_cur_pd_area[i].roi.height;
      config_data_open.roi[i].roi_info.pd_roi.info = m_cur_pd_area[i].roi.info;
    }

    if (m_pAfAsstBufMgrOpen) {
      uint32_t arg2 = 0;
      uint16_t* arg3 = nullptr;

      ret = m_pAfAsstBufMgrOpen->SendCommand(
          NSCamAfAsst::PDBUFMGR_OPEN_CMD_GET_PD_WIN_REG_SETTING,
          reinterpret_cast<void*>(&config_data_open),
          reinterpret_cast<void*>(&arg2), reinterpret_cast<void*>(&arg3));

      if (ret && arg2 && arg3) {
        *size = arg2;
        *p_register = arg3;

        AFASST_LOGW("[%s] dev(%d) apply sensor setting (%d)", __FUNCTION__,
                    m_sensor_dev, config_data_open.config_number);
        memcpy(&m_config_data_open, &config_data_open,
               sizeof(struct NSCamAfAsst::config_data_open_t));
      }
    }
  }

  return ret;
}
