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
#define LOG_TAG "CUS"

#include <af_assist_utils.h>
#include <algo_flow/af_assist_flow_cus.h>

#include <array>
#include <map>
#include <memory>
#include <string>
#include <utility>

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
template <typename T>
struct INST_T {
  std::once_flag onceFlag;
  std::unique_ptr<T> instance;
};

#define AF_ASST_SENSOR_IDX_MAX 8
#define MY_INST_AFASST INST_T<AfAssistFlowCus>
static std::array<MY_INST_AFASST, AF_ASST_SENSOR_IDX_MAX> g_Multiton;

AfAssistFlowCus* AfAssistFlowCus::GetInstance(int32_t sensor_index) {
  if (sensor_index >= AF_ASST_SENSOR_IDX_MAX || sensor_index < 0) {
    return NULL;
  }

  MY_INST_AFASST& rSingleton = g_Multiton[sensor_index];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<AfAssistFlowCus>(sensor_index);
  });

  return rSingleton.instance.get();
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
AfAssistFlowCus::AfAssistFlowCus(int32_t sensor_dev) {
  m_sensor_dev = sensor_dev;
  memset(&m_pd_res_pkg, 0,
         sizeof(struct pd_result_package) * AF_ASSIST_TYPE_NUM);
  memset(&m_util_list, 0, sizeof(struct UtilFuncPtr));
  memset(m_log_str, 0, sizeof(char) * 2048);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
AfAssistFlowCus::~AfAssistFlowCus() {}

int32_t AfAssistFlowCus::Config(const struct af_assist_flow_config& config_data,
                                const struct pd_hw_info& pd_distribution_info,
                                const UtilFuncPtr& func_ptr) {
  int32_t ret = 0;
  m_util_list = func_ptr;

  AFASST_LOGD("[%s] dev(%d) +", __FUNCTION__, m_sensor_dev);

  AFASST_LOGD("[%s] dev(%d) -", __FUNCTION__, m_sensor_dev);

  return ret;
}

int32_t AfAssistFlowCus::UpdateTuningInfo(
    const struct afassist_tuning_info& tuning_info,
    char* tuning_db_path) {
  int32_t ret = 0;

  return ret;
}

int32_t AfAssistFlowCus::Calculate(const struct mtk_statistic_pd& pd_data,
                                   struct analysis_data* pAnalysisData) {
  int32_t ret = 0;

  // Do CusPD calculation

  {
    std::lock_guard<std::mutex> autoLock(m_lock);
    for (uint32_t j = 0; j < AF_ASSIST_TYPE_NUM; ++j) {
      // set CusPD's result to m_pd_res_pkg.
      m_pd_res_pkg[j].magic_number;
      m_pd_res_pkg[j].data_number;
      m_pd_res_pkg[j].data_valid;
    }
  }

  ret = S_3A_OK;

  return 0;
}

int32_t AfAssistFlowCus::GetResult(
    struct af_assist_output_result* result_data) {
  int32_t ret = 0;

  if (result_data) {
    std::lock_guard<std::mutex> autoLock(m_lock);
    memcpy(result_data->pd_res_pkg, m_pd_res_pkg,
           sizeof(struct pd_result_package) * AF_ASSIST_TYPE_NUM);

    ret = 1;
  }

  return ret;
}

int32_t AfAssistFlowCus::Stop() {
  AFASST_LOGD("[%s] dev(%d) +", __FUNCTION__, m_sensor_dev);

  AFASST_LOGD("[%s] dev(%d) -", __FUNCTION__, m_sensor_dev);

  return 0;
}
