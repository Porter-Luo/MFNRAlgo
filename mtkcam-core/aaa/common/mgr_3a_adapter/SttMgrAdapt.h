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
#ifndef AAA_COMMON_MGR_3A_ADAPTER_STTMGRADAPT_H_
#define AAA_COMMON_MGR_3A_ADAPTER_STTMGRADAPT_H_

#include "mtkcam-core/aaa/aaahal/include/Mgr3AParam.h"

using mtk::hal3a::mgr3a::SttInfo;
using mtk::hal3a::mgr3a::Mgr3AParam;
using mtk::hal3a::mgr3a::MgrAFParam;
using mtk::hal3a::v1_0::mtk_3a_init;
using mtk::hal3a::v1_0::mtk_3a_uninit;
using mtk::hal3a::v1_0::mtk_3a_config;
using mtk::hal3a::v1_0::mtk_3a_param;
using mtk::hal3a::v1_0::mtk_3a_request;
using mtk::hal3a::v1_0::mtk_3a_start;
using mtk::hal3a::v1_0::mtk_3a_stop;

class SttMgrAdapt {
 public:
  SttMgrAdapt() {}
  ~SttMgrAdapt() {}

  static int32_t Init(const mtk_3a_init& init,
                      const Mgr3AParam& mgr_param,
                      SttInfo* const info_out);
  static int32_t Config(const mtk_3a_config& config,
                        const Mgr3AParam& mgr_param,
                        SttInfo* const info_out);
  static int32_t LightWeightReConfig(const mtk_3a_config& config,
                        const Mgr3AParam& mgr_param,
                        SttInfo* const info_out);
  static int32_t Start(const mtk_3a_start& start,
                       const Mgr3AParam& mgr_param,
                       SttInfo* const info_out);
  static int32_t SetParams(const mtk_3a_param& param,
                           const Mgr3AParam& mgr_param,
                           SttInfo* const info_out);
  static int32_t Calculate(const mtk_3a_request& request,
                           const Mgr3AParam& mgr_param,
                           SttInfo* const info_out);
  static int32_t GetInfo(const Mgr3AParam& mgr_param,
                         stt_output_ctrl* const out,
                         stt_output_ctrl_v2* const out_v2);
  static int32_t Stop(const mtk_3a_stop& stop,
                      const Mgr3AParam& mgr_param,
                      SttInfo* const info_out);
  static int32_t Uninit(const mtk_3a_uninit& uninit,
                        const Mgr3AParam& mgr_param,
                        SttInfo* const info_out);
  static int32_t GetStatSize();
  static int32_t OfflineStat(offline_stat_info* offline_info);
  static int32_t CustExtendCalculate(const mtk_af_request& request,
                                     const MgrAFParam& mgr_param);
};

#endif  // AAA_COMMON_MGR_3A_ADAPTER_STTMGRADAPT_H_
