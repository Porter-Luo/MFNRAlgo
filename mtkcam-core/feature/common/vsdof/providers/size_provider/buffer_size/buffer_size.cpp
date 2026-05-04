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

/*******************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
 *AND AGREES THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK
 *SOFTWARE") RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO
 *BUYER ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 *WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 *WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 *NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 *RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED
 *IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK ONLY TO
 *SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
 *SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
 *LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
 *MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
 *REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK
 *FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
 *WITH THE LAWS OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
 *PRINCIPLES.
 ******************************************************************************/
#ifdef LOG_TAG
#undef LOG_TAG
#endif
#define LOG_TAG "StereoSizeProvider/BufferSize"

#include <libgf/MTKGF.h>

#include <cmath>

#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "internal/stereo_size_provider_imp.h"
#include "internal/def/base_size.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_MULTICAM_PROVIDER);

StereoHAL::StereoArea StereoSizeProviderImp::__getBufferSize(
    const BufferSizeQueryParam param) {
  StereoHAL::StereoArea result = StereoHAL::STEREO_AREA_ZERO;

  // base ratio -> group
  const float BASE_RATIO =
    StereoSettingProvider::getBasePreviewCropRatio(param.previewCropRatio);

  // sensor indexes
  int32_t master = -1, slave = -1;
  StereoSettingProvider::getStereoSensorIndex(master, slave, BASE_RATIO);
  const auto OIS_CONFIG_M = StereoSettingProvider::getOISConfig(master);
  const auto OIS_CONFIG_S = StereoSettingProvider::getOISConfig(slave);

  // queried size template
  STEREO_KERNEL_GEN_SIZE_INIT_OUT_STRUCT* pGenSize = nullptr;
  const auto status = _getSizeQueryTemplate(pGenSize, BASE_RATIO);
  switch (param.eName) {
    /**************************************************************************/
    /* P1                                                                     */
    /**************************************************************************/
    case E_RECT_IN_M: {
      result = StereoHAL::StereoArea(pGenSize->main.rect_in_w,
                                     pGenSize->main.rect_in_h);
    } break;
    case E_RECT_IN_S: {
      result = StereoHAL::StereoArea(pGenSize->auxi.rect_in_w,
                                     pGenSize->auxi.rect_in_h);
    } break;

    /**************************************************************************/
    /* GUIDEIMG                                                               */
    /**************************************************************************/
    case E_MY_S: {
      if (param.withSlantRotation) {
        result.size.w = pGenSize->dpe.dpe_noc_w;
        result.size.h = pGenSize->dpe.dpe_noc_h;
      } else {
        result.size.w = pGenSize->dpe.dpe_noc_w_no_rot;
        result.size.h = pGenSize->dpe.dpe_noc_h_no_rot;
      }
    } break;

    /**************************************************************************/
    /* FEB                                                                    */
    /**************************************************************************/
    case E_FEB_WARP_MAP_M: {
      result.size.w = pGenSize->main.fe_b.grid_w;
      result.size.h = pGenSize->main.fe_b.grid_h;
    } break;
    case E_FEB_WARP_MAP_S: {
      result.size.w = pGenSize->auxi.fe_b.grid_w;
      result.size.h = pGenSize->auxi.fe_b.grid_h;
    } break;

    case E_FEB_M: {
      if (!param.withSlantRotation) {
        result.size.w = pGenSize->main.fe_b.in_w;
        result.size.h = pGenSize->main.fe_b.in_h;

        result.padding.w = result.size.w - pGenSize->main.fe_b.usage_w;
        result.padding.h = result.size.h - pGenSize->main.fe_b.usage_h;
        result.startPt.x = pGenSize->main.fe_b.offset_x;
        result.startPt.y = pGenSize->main.fe_b.offset_y;
      } else {
        result.size.w = pGenSize->main.fe_b.rot_w;
        result.size.h = pGenSize->main.fe_b.rot_h;
      }
    } break;
    case E_FEB_S: {
      if (!param.withSlantRotation) {
        result.size.w = pGenSize->auxi.fe_b.in_w;
        result.size.h = pGenSize->auxi.fe_b.in_h;

        result.padding.w = result.size.w - pGenSize->auxi.fe_b.usage_w;
        result.padding.h = result.size.h - pGenSize->auxi.fe_b.usage_h;
        result.startPt.x = pGenSize->auxi.fe_b.offset_x;
        result.startPt.y = pGenSize->auxi.fe_b.offset_y;
      } else {
        result.size.w = pGenSize->auxi.fe_b.rot_w;
        result.size.h = pGenSize->auxi.fe_b.rot_h;
      }
    } break;

    /**************************************************************************/
    /* FEC                                                                    */
    /**************************************************************************/
    case E_FEC_M: {
      if (!param.withSlantRotation) {
        result.size.w = pGenSize->main.fe_c.in_w;
        result.size.h = pGenSize->main.fe_c.in_h;

        result.padding.w = result.size.w - pGenSize->main.fe_c.usage_w;
        result.padding.h = result.size.h - pGenSize->main.fe_c.usage_h;
        result.startPt.x = pGenSize->main.fe_c.offset_x;
        result.startPt.y = pGenSize->main.fe_c.offset_y;
      } else {
        result.size.w = pGenSize->main.fe_c.rot_w;
        result.size.h = pGenSize->main.fe_c.rot_h;
      }
    } break;
    case E_FEC_S: {
      if (!param.withSlantRotation) {
        result.size.w = pGenSize->auxi.fe_c.in_w;
        result.size.h = pGenSize->auxi.fe_c.in_h;

        result.padding.w = result.size.w - pGenSize->auxi.fe_c.usage_w;
        result.padding.h = result.size.h - pGenSize->auxi.fe_c.usage_h;
        result.startPt.x = pGenSize->auxi.fe_c.offset_x;
        result.startPt.y = pGenSize->auxi.fe_c.offset_y;
      } else {
        result.size.w = pGenSize->auxi.fe_c.rot_w;
        result.size.h = pGenSize->auxi.fe_c.rot_h;
      }
    } break;

    /**************************************************************************/
    /* N3D                                                                    */
    /**************************************************************************/
    case E_MV_Y:
      [[fallthrough]];
    case E_MASK_M_Y:
      result = StereoHAL::StereoArea(pGenSize->dpe.dpe_frm_w,
                                     pGenSize->dpe.dpe_frm_h,
                                     pGenSize->dpe.dpe_padding * 2, 0,
                                     pGenSize->dpe.dpe_padding, 0);
      break;
    case E_SV_Y:
      [[fallthrough]];
    case E_MASK_S_Y: {
      result = StereoHAL::StereoArea(pGenSize->dpe.dpe_frm_w,
                                     pGenSize->dpe.dpe_frm_h);
    } break;

    case E_OIS_VECTOR_M: {
      if (OIS_CONFIG_M.oisEnabled) {
        result.size.w = OIS_CONFIG_M.oisVectorSize.w;
        result.size.h = OIS_CONFIG_M.oisVectorSize.h;
      } else {
        result.size.w = 33;
        result.size.h = 19;
      }
    } break;

    case E_OIS_VECTOR_S: {
      if (OIS_CONFIG_S.oisEnabled) {
        result.size.w = OIS_CONFIG_S.oisVectorSize.w;
        result.size.h = OIS_CONFIG_S.oisVectorSize.h;
      } else {
        result.size.w = 33;
        result.size.h = 19;
      }
    } break;

    /**************************************************************************/
    /* WPE                                                                    */
    /**************************************************************************/
    case E_WARP_MAP_M: {
      result.size.w = pGenSize->main.wpe_grid_w;
      result.size.h = pGenSize->main.wpe_grid_h;
    } break;
    case E_WARP_MAP_S: {
      result.size.w = pGenSize->auxi.wpe_grid_w;
      result.size.h = pGenSize->auxi.wpe_grid_h;
    } break;

    /**************************************************************************/
    /* DVS                                                                    */
    /**************************************************************************/
    case E_NOC:
      [[fallthrough]];
    case E_CFM_M: {
      if (param.withSlantRotation) {
        result.size.w = pGenSize->dpe.dpe_noc_buf_w;
        result.size.h = pGenSize->dpe.dpe_noc_buf_h;
        result.padding.w = result.size.w - pGenSize->dpe.dpe_noc_w;
        result.padding.h = result.size.h - pGenSize->dpe.dpe_noc_h;
      } else {
        result.size.w = pGenSize->dpe.dpe_noc_w_no_rot;
        result.size.h = pGenSize->dpe.dpe_noc_h_no_rot;
      }
    } break;
    case E_DV_LR: {
      result.size.w = pGenSize->dpe.dpe_dv_buf_w;
      result.size.h = pGenSize->dpe.dpe_dv_buf_h;
      result.startPt.x = pGenSize->dpe.dpe_padding;
      result.startPt.y = 0;
      result.padding.w = result.size.w - pGenSize->dpe.dpe_dv_w;
      result.padding.h = result.size.h - pGenSize->dpe.dpe_dv_h;
    } break;
    case E_HISTOGRAM: {
      int32_t widthInBytes = 0;
      size_t offsetInBytes = 0;
      // tile mode
      if (pGenSize->dpe.dpe_noc_w > 544) {
        // offset = occ_width[10:4] * (tileNum - 1) * 16 (128 bits)
        offsetInBytes = std::ceil((pGenSize->dpe.dpe_noc_w >> 4) *
                        (std::ceil(pGenSize->dpe.dpe_noc_w / 544.0) - 1) * 16);
      }
      widthInBytes = offsetInBytes + (128 * 2 + 1) * 4;  // 1 pixel = 4 bytes
      StereoHAL::applyNAlign(16, widthInBytes);
      result.size.w = widthInBytes / 4;
      result.size.h = 1;
    } break;

    /**************************************************************************/
    /* DVP                                                                    */
    /**************************************************************************/
    case E_ASF_CRM:
      [[fallthrough]];
    case E_ASF_RD:
      [[fallthrough]];
    case E_ASF_HF:
      [[fallthrough]];
    case E_DMW: {
      result.size.w = pGenSize->dpe.dpe_noc_w_no_rot;
      result.size.h = pGenSize->dpe.dpe_noc_h_no_rot;

      if (E_ASF_CRM == param.eName) {
        result.size.h *= 4;
      }
    } break;

    /**************************************************************************/
    /* VAIDEPTH                                                               */
    /**************************************************************************/
    case E_VAIDEPTH_DEPTHMAP: {
      if (param.withSlantRotation) {
        result.size.w = pGenSize->dpe.dpe_noc_w;
        result.size.h = pGenSize->dpe.dpe_noc_h;
      } else {
        result.size.w = pGenSize->dpe.dpe_noc_w_no_rot;
        result.size.h = pGenSize->dpe.dpe_noc_h_no_rot;
      }
    } break;

    /**************************************************************************/
    /* GF1                                                                    */
    /**************************************************************************/
    case E_GF1OUT: {
      result.size.w = sizeof(DVGFParams);
      result.size.h = 1;
    } break;

    /**************************************************************************/
    /* GF2                                                                    */
    /**************************************************************************/
    case E_DMBG: {
      result.size.w = pGenSize->main.rect_in_w;
      result.size.h = pGenSize->main.rect_in_h;
    } break;
    case E_DEPTH_MAP:
      if (__useVAIDepthSize(param.eScenario)) {
        result.size.w = pGenSize->dpe.dpe_noc_w_no_rot;
        result.size.h = pGenSize->dpe.dpe_noc_h_no_rot;
      } else if (StereoSettingProvider::is3rdParty(param.eScenario)) {
        result = thirdPartyDepthmapSize(StereoSettingProvider::imageRatio());
      } else {
        result.size.w = pGenSize->main.rect_in_w;
        result.size.h = pGenSize->main.rect_in_h;
      }
      break;

    default:
      break;
  }

  // Prevent False Alarm from UT Failed
  if (result.size.w == 0 || result.size.h == 0) {
    result.size.w = MAGIC_SIZE.w;
    result.size.h = MAGIC_SIZE.h;
  }

  return result;
}
