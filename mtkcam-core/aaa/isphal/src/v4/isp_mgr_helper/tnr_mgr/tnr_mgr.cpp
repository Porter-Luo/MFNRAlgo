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
#define LOG_TAG "tnr_mgr"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

#include <BasicModule/auto/isp/isp_db_Type.h>
#include <tnr_mgr/tnr_mgr.h>

// utils
#include <Log_util.h>
#include <aaa_types.h>
#include <isphal/utils/InstanceTemplate.h>
#include <isphalimp/utils/ExifSwTag.h>
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOG

// custom
#include <camera_custom_nvram.h>
#include <isp_tuning.h>
#include <isp_tuning_custom.h>

// algorithm
#include <fw_me/isp7_fw_me_dll.h>
#include <fw_tnr/isp_tnc2tcy.h>
#include <fw_tnr/isp_tnrfw.h>
#include <array>
#include <memory>
#include <unordered_map>
#include <utility>

// using namespace NSIspTuning;
#define MY_INST std::weak_ptr<TnrMgr>
typedef std::pair<size_t, uint64_t> myIns;
struct my_hash {
  std::size_t operator()(const myIns& ins) const {
    return ins.first ^ ins.second;
  }
};
static std::unordered_map<myIns, MY_INST, my_hash> gMultitonTnrMgr;
static std::mutex g_multiton_lock;

namespace NSIspTuning {

std::shared_ptr<TnrMgr> TnrMgr::createInstance(uint32_t const sensor_idx,
                                               uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  std::shared_ptr<TnrMgr> rSingleton =
      gMultitonTnrMgr[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() == nullptr) {
    rSingleton = std::make_shared<TnrMgr>(sensor_idx, user_id);

    gMultitonTnrMgr[std::make_pair(sensor_idx, user_id)] = rSingleton;

    HAL_LLD0("allocate instance for idx %d, user id %lu, addr (%p)",
             sensor_idx, user_id, rSingleton.get());
  }

  return rSingleton;
}

std::shared_ptr<TnrMgr> TnrMgr::getInstance(uint32_t const sensor_idx,
                                            uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  std::shared_ptr<TnrMgr> rSingleton =
      gMultitonTnrMgr[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() != nullptr) {
    return rSingleton;
  } else {
    HAL_LLE0("You must create instance before get !!! (%d, %lu)", sensor_idx,
             user_id);

    return nullptr;
  }
}

void TnrMgr::fwAlgocalculateTNR(mtk::isphal::v1_0::IspBlockControl* ctrl,
                                isp_swtnr_Param& swtnr,
                                mtk_img_uapi_regmap_raw_tnr& hwtnr) {
  const bool tnc2tcy_en =
      ctrl->base_imgsys->mcnrIspInfo.IDI_OFF
          ? (ctrl->base_imgsys->tnr_fw_config.scaleIndex ==
             ctrl->base_imgsys->tnr_fw_config.totalScaleNo - 2)
          : (ctrl->base_imgsys->tnr_fw_config.scaleIndex ==
             ctrl->base_imgsys->tnr_fw_config.totalScaleNo - 1);
  if (tnc2tcy_en) {
    if (!ctrl->base->tnc_info.isTNCValid) {
      int32_t iTncGtmCurve[] = {0,    256,  512,  768,  1024, 1280,
                                1536, 1792, 2048, 2304, 2560, 2816,
                                3072, 3328, 3584, 3840, 4095};
      HAL_LLSUD1("no tnc info, use default gtm curve");
      m_tnc2tcy.tnc2tcy_interface(
          1, ctrl->base->ggm_info.ggm_lut, ctrl->base->ggm_info.COUNT,
          ctrl->base->ggm_info.iggm_lut, ctrl->base->ggm_info.COUNT,
          iTncGtmCurve, m_tcycurve.data());
    } else {
      m_tnc2tcy.tnc2tcy_interface(
          1, ctrl->base->ggm_info.ggm_lut, ctrl->base->ggm_info.COUNT,
          ctrl->base->ggm_info.iggm_lut, ctrl->base->ggm_info.COUNT,
          ctrl->base->tnc_info.gtm_curve, m_tcycurve.data());
    }
  }
  if (ctrl->in_fw_me_fst == nullptr) {
    HAL_LLSUW1("Cannot read fallback rate from ME output");
  }

  TNR_SW_EXIF* p_exif = reinterpret_cast<TNR_SW_EXIF*>(
      GET_SW_TAG_POINTER(TNR, sizeof(TNR_SW_EXIF), ctrl->pIspSwTags));
  m_tnrfw.TNR_SW2HW(swtnr, hwtnr, ctrl->base_imgsys->tnr_fw_config.totalScaleNo,
                    ctrl->base_imgsys->tnr_fw_config.scaleIndex,
                    ctrl->base_imgsys->tnr_fw_config.frameIndex,
                    reinterpret_cast<FW_ME_FST*>(ctrl->in_fw_me_fst),
                    m_tcycurve.data(), p_exif, ctrl->base_imgsys->ds_mode);

  ctrl->base_imgsys->tnr_tcy_curve = m_tcycurve;
}

void TnrMgr::fwAlgocalculateTNR_mock(mtk::isphal::v1_0::IspBlockControl* ctrl,
                                     isp_swtnr_Param& swtnr,
                                     mtk_img_uapi_regmap_raw_tnr& hwtnr) {
  int32_t mockTcyCurve[] = {
      0,   3,   8,   11,  16,  20,  23,  27,  31,  35,  39,  43,  47,
      51,  55,  59,  63,  67,  71,  75,  79,  83,  87,  91,  95,  99,
      103, 107, 111, 115, 119, 123, 127, 131, 135, 139, 143, 147, 151,
      155, 159, 163, 167, 171, 175, 179, 183, 187, 191, 195, 199, 203,
      207, 211, 215, 219, 223, 227, 231, 235, 239, 243, 247, 251};

  TNR_SW_EXIF* p_exif = reinterpret_cast<TNR_SW_EXIF*>(
      GET_SW_TAG_POINTER(TNR, sizeof(TNR_SW_EXIF), ctrl->pIspSwTags));
  m_tnrfw.TNR_SW2HW(swtnr, hwtnr, ctrl->base_imgsys->tnr_fw_config.totalScaleNo,
                    ctrl->base_imgsys->tnr_fw_config.scaleIndex,
                    ctrl->base_imgsys->tnr_fw_config.frameIndex, nullptr,
                    mockTcyCurve, p_exif, ctrl->base_imgsys->ds_mode);
  // frame related reigster setting
  hwtnr.TNR_TOP_CTRL2.bits.TNR_FRAME_IDX =
      ctrl->base_imgsys->tnr_fw_config.frameIndex;
  hwtnr.TNR_TOP_CTRL2.bits.TNR_FRAME_TOTAL =
      ctrl->base_imgsys->tnr_fw_config.frameTotal;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
};  // namespace NSIspTuning
