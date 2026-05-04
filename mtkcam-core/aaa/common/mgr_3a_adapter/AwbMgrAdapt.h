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
#ifndef AAA_COMMON_MGR_3A_ADAPTER_AWBMGRADAPT_H_
#define AAA_COMMON_MGR_3A_ADAPTER_AWBMGRADAPT_H_

#include <mtkcam-core/aaa/aaahal/source/Hal3A/sync3a_wrapper/ISync3AWrapper.h>
#include <aaa_trace.h>
#include <vector>
#include "AwbSync/AwbSync_mgr.h"
#include "mtkcam-core/aaa/aaahal/include/Mgr3AParam.h"


using mtk::hal3a::mgr3a::AwbInfo;
using mtk::hal3a::mgr3a::Mgr3AParam;
using mtk::hal3a::v1_0::mtk_3a_init;
using mtk::hal3a::v1_0::mtk_3a_uninit;
using mtk::hal3a::v1_0::mtk_3a_config;
using mtk::hal3a::v1_0::mtk_3a_param;
using mtk::hal3a::v1_0::mtk_3a_request;
using mtk::hal3a::v1_0::mtk_3a_start;
using mtk::hal3a::v1_0::mtk_3a_stop;
using mtk::hal3a::v1_0::mtk_result_event;

typedef struct Awb_map_struct {
    int32_t is_skipAWB;
    int32_t is_subsample;
    int32_t mock_mode;
    int32_t db_mock_mode;
    int32_t lock_in_sttnum;
    int32_t lock_out_sttnum;
    int32_t awb_thrd_status;
    bool is_skipFlashCalc;
} Awb_map_struct;

class AwbMgrAdapt {
 public:
  AwbMgrAdapt() {}
  ~AwbMgrAdapt() {}

  static int32_t GetStaticInfo(const uint32_t idx,
                               awb_static_info& static_info);
  static int32_t Init(const mtk_3a_init& init,
                      const Mgr3AParam& mgr_param,
                      AwbInfo* const info_out);
  static int32_t PrepareConfigInfo(const mtk_3a_config& config,
                                   const Mgr3AParam& mgr_param,
                                   AwbInfo* const info_out);
  static int32_t Config(const mtk_3a_config& config,
                        const Mgr3AParam& mgr_param,
                        AwbInfo* const info_out);
  static int32_t PostConfig(const mtk_3a_param& param,
                            const Mgr3AParam& mgr_param,
                            AwbInfo* const info_out);
  static int32_t LightWeightReConfig(const mtk_3a_config& config,
                        const Mgr3AParam& mgr_param,
                        AwbInfo* const info_out);
  static int32_t Start(const mtk_3a_start& start,
                       const Mgr3AParam& mgr_param,
                       AwbInfo* const info_out);
  static int32_t SetParams(const mtk_3a_param& param,
                           const Mgr3AParam& mgr_param,
                           AwbInfo* const info_out);
  static int32_t Calculate(const mtk_3a_request& request,
                           const Mgr3AParam& mgr_param,
                           AwbInfo* const info_out);
  static int32_t PostCalculate(const mtk_3a_request& request,
                           const Mgr3AParam& mgr_param,
                           AwbInfo* const info_out);
  static int32_t GetInfo(const Mgr3AParam& mgr_param,
                         const mtk_result_event& mgr_event,
                         awb_output_ctrl* const out);
  static int32_t Stop(const mtk_3a_stop& stop,
                      const Mgr3AParam& mgr_param,
                      AwbInfo* const info_out);
  static int32_t Uninit(const mtk_3a_uninit& uninit,
                        const Mgr3AParam& mgr_param,
                        AwbInfo* const info_out);
  static int32_t GetMockModeResult(std::vector<uint8_t>* const output);
  static int32_t Pause(const Mgr3AParam& mgr_param,
                       AwbInfo* const info_out);
  static int32_t Resume(const Mgr3AParam& mgr_param,
                        AwbInfo* const info_out);

  static int32_t FastSwitchTransform(const mtk_3a_param& param,
                                     const Mgr3AParam& mgr_param,
                                     AwbInfo* const info_out,
                                     awb_output_ctrl* const out);
  static int32_t GetAI3AOutput(const Mgr3AParam& mgr_param,
                               awb_calc_info_t& info_out);
  static int32_t GetMultiWB_Remap_Out(const multiwb_remap_in_t* in,
                                      multiwb_remap_out_t* out);
  static int32_t SetColorSensorInfo(const sensor_color_info& color_sensor,
                                    awb_color_sensor_info& awb_color_sensor);
  static int32_t OfflineAWB(const offline_awb_in_t& in, offline_awb_out_t* out);
  static int32_t OffGetAI3AOutput(const offline_awb_in_t& in,
                               awb_calc_info_t& info_out);
  static bool OfflineSyncAwbMain(uint32_t idx, const uint32_t& request_number,
                          mtk::hal3a::mtk_sync_mgr_awb_data& r_sync3a_awb_data);

 private:
  static int32_t m_i4FlashOffMagNum;
  static int32_t aiseg_en;
};

#endif  // AAA_COMMON_MGR_3A_ADAPTER_AWBMGRADAPT_H_
