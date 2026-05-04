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
#ifndef AAA_COMMON_AF_ASSIST_MGR_ISP71_ALGO_FLOW_AF_ASSIST_FLOW_H_
#define AAA_COMMON_AF_ASSIST_MGR_ISP71_ALGO_FLOW_AF_ASSIST_FLOW_H_

#include <algo_flow/af_assist_flow_if.h>
#include <af_assist_flow_custom.h>
#include <af_assist_if.h>
#include <stdint.h>
#include <mutex>

/* custom control */
namespace NSCamAfAsst {
class AfAsstBufMgr;
};

class AfAssistFlow : public IAfAssitFlow {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //                                 Ctor/Dtor.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  /*  Copy constructor is disallowed. */
  AfAssistFlow(AfAssistFlow const&);

  /*  Copy-assignment operator is disallowed. */
  AfAssistFlow& operator=(AfAssistFlow const&);

 public:
  explicit AfAssistFlow(int eSensorDev);
  virtual ~AfAssistFlow();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //                                  Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  static AfAssistFlow* GetInstance(int32_t sensorDev);

  int32_t Config(const struct af_assist_flow_config& config_data,
                 const struct pd_hw_info& pd_distribution_info,
                 const UtilFuncPtr& func_ptr);

  int32_t Start() { return 1; }

  int32_t UpdateTuningInfo(const struct afassist_tuning_info& tuning_info,
                           char* tuning_db_path);

  int32_t Calculate(const struct mtk_statistic_pd& pd_data,
                    struct analysis_data* pAnalysisData);

  int32_t GetResult(struct af_assist_output_result* result_data);

  int32_t Stop();

  int32_t GetSensrRegSetting(uint32_t* size, uint16_t** p_register) {
    return 0;
  }

  int32_t SetSensrRegSetting(uint32_t* size, uint16_t** p_register) {
    return 0;
  }

 private:
  int32_t SetPDInfo(const struct pd_hw_info& pd_distribution_info);

  uint16_t* ConvPDPixels(uint32_t stat_type,
                         uint32_t vc_buf_size,
                         uint32_t vc_buf_stride,
                         const uint8_t* vc_buf_ptr,
                         uint32_t vc_buf_feat);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data member
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  int32_t m_sensor_dev;

  /* algorithm control */
  NS3A::IAfAssist* m_pAFAssistAlgo;
  struct pd_result_package m_pd_res_pkg[AF_ASSIST_TYPE_NUM];
  std::mutex m_lock;

  PD_CONFIG_T m_sPDBlockInfoCali;
  AF_ASSIST_CAPACITY_T m_algoCapacity;

  /* custom control */
  NSCamAfAsst::AfAsstBufMgr* m_pAfAsstBufMgr;
  int32_t m_flow_tuning_param[AF_ASSIST_TUNING_SIZE];
  int32_t m_run_pd_count;
  int32_t m_run_pd_by_subsampling;
  int32_t m_run_ai_by_preview_cam;

  int32_t m_debug_enable;
  int32_t m_debug_pd_dump;
  int32_t m_cat_enable;
  int32_t m_auto_test_error;
  int32_t m_sensor_id;

  struct pd_hw_info m_pw_hw_info;

  // PD pixels converter
  uint32_t m_pd_buf_xsz;
  uint32_t m_pd_buf_ysz;
  uint32_t m_pd_buf_sz;
  uint32_t m_pd_buf_vc[4];
  uint16_t* m_pd_buf_ptr[4];

  UtilFuncPtr m_util_list;
  char m_log_str[2048];
};

#endif  // AAA_COMMON_AF_ASSIST_MGR_ISP71_ALGO_FLOW_AF_ASSIST_FLOW_H_
