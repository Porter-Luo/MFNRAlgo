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
#define LOG_TAG "ResultConvert"

#include <common/include/3a_hal_log.h>
#include <string>

#include "aaa_hal_guard/Hal3AGuard.h"
#include "mtkcam-core/aaa/aaahal/source/Hal3A/Hal3AImp.h"
#include "mtkcam-core/aaa/aaahal/source/Hal3A/utils/property_utils.h"
#include "mtkcam-interfaces/def/PriorityDefs.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"

/******************************************************************************
 *
 ******************************************************************************/
using mtk::hal3a::Hal3AImp;

int32_t Hal3AImp::ConvertToResult_W_Part(const Handler3AInfo& handler,
                                      const mtk_3a_param& param,
                                      mtk_hal3a_setting& hal3a_setting) const {
  const ae_output_ctrl::type* const ae_info = handler.ae_info;
  const awb_output_ctrl::type* const awb_info = handler.awb_info;
  const af_output_ctrl::type* const af_info = handler.af_info;
  const lsc_output_ctrl::type* const lsc_info = handler.lsc_info;
  const tone_output_ctrl::type* const tone_info = handler.tone_info;
  const flicker_output_ctrl::type* const flicker_info = handler.flicker_info;

  CAM_ULOGM_ASSERT(hal3a_setting.raw_meta_va,
      "[%s] raw_meta_va is null!", __FUNCTION__);

#if (CAM3_RGBW_DISABLE != 1)
  mtk_cam_uapi_meta_raw_stats_w_cfg& raw_meta_w =
      *(reinterpret_cast<mtk_cam_uapi_meta_raw_stats_w_cfg*>(
          reinterpret_cast<uint8_t*>(hal3a_setting.raw_meta_va) +
                           sizeof(mtk_cam_uapi_meta_raw_stats_cfg)));
  //
  raw_meta_w.ae_awb_enable =
      (awb_info->awb_enable || ae_info->ae_enable);
  raw_meta_w.af_enable = af_info->s_is_afhw_enable_p1;
  raw_meta_w.flk_enable = flicker_info->flickerEnable_w;
  memcpy(&(raw_meta_w.ae_param), &(ae_info->ae_stat_config_w),
         sizeof(raw_meta_w.ae_param));
  memcpy(&(raw_meta_w.flk_param), &(flicker_info->flk_stat_config),
         sizeof(raw_meta_w.flk_param));
  raw_meta_w.awb_param = awb_info->awb_stat_config_w;
  raw_meta_w.af_param = af_info->af_stat_config_w;
  raw_meta_w.prot.awb_param.rot_cos = awb_info->rot_setting[0];
  raw_meta_w.prot.awb_param.rot_sin = awb_info->rot_setting[1];

  raw_meta_w.prot.lsc_param = lsc_info->lsc_param_w;
  raw_meta_w.prot.lsc_enable = lsc_info->fgLscOnOff;
  raw_meta_w.prot.slk_param = lsc_info->slk_param;
  // w path tsf setting
  raw_meta_w.tsf_param = lsc_info->tsf_stat_config;
  raw_meta_w.tsf_enable = 1;
  raw_meta_w.prot.tsfs_r1 = lsc_info->tsfs_r1;

  // LTMS & LTM Meta
  raw_meta_w.prot.ltms_param = tone_info->ltms_param_w;
  raw_meta_w.prot.ltms_r1 = tone_info->ltms_r1_w;
  raw_meta_w.prot.ltm_r1 = tone_info->ltm_r1_w;

  HAL_LLSD1(
      "req(#%#lx) lsc(%d/%d/%d/%d/%d), "
      "raw_meta_w: ae(%u/%u/%u/%u/%d)",
      param.request_id,
      lsc_info->lsc_param_w.x_blk_num,
      lsc_info->lsc_param_w.y_blk_num, lsc_info->lsc_param_w.x_size,
      lsc_info->lsc_param_w.y_size, lsc_info->lsc_param_w.stride,
      raw_meta_w.ae_param.pixel_hist_win_cfg_le[0].hist_x_hi,
      raw_meta_w.ae_param.pixel_hist_win_cfg_le[0].hist_x_low,
      raw_meta_w.ae_param.pixel_hist_win_cfg_le[0].hist_y_hi,
      raw_meta_w.ae_param.pixel_hist_win_cfg_le[0].hist_y_low,
      raw_meta_w.ae_param.hdr_ratio);
#endif

  return 0;
}
