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
#ifndef AAA_COMMON_MGR_3A_ADAPTER_AFMGRADAPT_H_
#define AAA_COMMON_MGR_3A_ADAPTER_AFMGRADAPT_H_

#include <aaa_trace.h>
#include "mtkcam-core/aaa/aaahal/include/Mgr3AParam.h"

using mtk::hal3a::mgr3a::AfInfo;
using mtk::hal3a::mgr3a::Mgr3AParam;
using mtk::hal3a::mgr3a::MgrAFParam;
using mtk::hal3a::v1_0::mtk_3a_config;
using mtk::hal3a::v1_0::mtk_3a_init;
using mtk::hal3a::v1_0::mtk_3a_param;
using mtk::hal3a::v1_0::mtk_3a_request;
using mtk::hal3a::v1_0::mtk_3a_start;
using mtk::hal3a::v1_0::mtk_3a_stop;
using mtk::hal3a::v1_0::mtk_3a_uninit;
using mtk::hal3a::v1_0::mtk_af_request;
using mtk::hal3a::v1_0::mtk_result_event;

typedef struct af_stat_buf {
  uint64_t cmd_request_num;
  bool is_seamless_flag;
  bool is_notify_timeout;
  uint8_t sys_is_capture_intent;
  uint8_t cmd_af_mode;
  bool cmd_pause_af;
  uint8_t cmd_autofocus;
  uint8_t cmd_precapture;
  bool is_notify_capture_done;
  int32_t sensor_mode;
  int32_t tg_width;
  int32_t tg_height;
};

class AfMgrAdapt {
 public:
  AfMgrAdapt() {}
  ~AfMgrAdapt() {}

  static int32_t GetStaticInfo(const uint32_t idx, af_static_info& static_info);
  static int32_t Init(const mtk_3a_init& init,
                      const MgrAFParam& mgr_param,
                      AfInfo* const info_out);
  static int32_t Config(const mtk_3a_config& config,
                        const MgrAFParam& mgr_param,
                        AfInfo* const info_out);
  static int32_t LightWeightReConfig(const mtk_3a_config& config,
                                     const MgrAFParam& mgr_param,
                                     AfInfo* const info_out);
  static int32_t FastSwitchTransform(const mtk_3a_param& param,
                                     const MgrAFParam& mgr_param,
                                     AfInfo* const info_out,
                                     af_output_ctrl* const out);
  static int32_t Pause(const MgrAFParam& mgr_param);
  static int32_t Resume(const MgrAFParam& mgr_param);
  static int32_t Start(const mtk_3a_start& start,
                       const MgrAFParam& mgr_param,
                       AfInfo* const info_out);
  static int32_t SetParams(const mtk_3a_param& param,
                           const MgrAFParam& mgr_param,
                           AfInfo* const info_out);
  static int32_t Calculate(const mtk_af_request& request,
                           const MgrAFParam& mgr_param,
                           AfInfo* const info_out);
  static int32_t GetInfo(const MgrAFParam& mgr_param,
                         const mtk_result_event& mgr_event,
                         af_output_ctrl* const out);
  static int32_t Stop(const mtk_3a_stop& stop,
                      const MgrAFParam& mgr_param,
                      AfInfo* const info_out);
  static int32_t Uninit(const mtk_3a_uninit& uninit,
                        const MgrAFParam& mgr_param,
                        AfInfo* const info_out);
  static int32_t NotifyDueAfTrigger(const uint8_t sensor_idx,
                                    const uint8_t af_mode,
                                    const uint8_t af_trigger,
                                    uint8_t& update_af_state);
  static int32_t GetLatestInfo(const mtk_3a_param& param,
                                    const MgrAFParam& mgr_param,
                                    af_output_ctrl* const out);
  static int32_t NotifyAFTimeout(const uint8_t sensor_idx);

 protected:
  static void LogPrint(int32_t level, const char* tag, const char* str);
};

#endif  // AAA_COMMON_MGR_3A_ADAPTER_AFMGRADAPT_H_
