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
#define LOG_TAG "cac_mgr"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

#include <cac_mgr/cac_mgr.h>

// utils
#if EN_CAC_R1 || EN_CAC_T1
#include <CAC_Interpolation.h>
#endif
#include <Log_util.h>
#include <aaa_types.h>
#include <isphal/utils/InstanceTemplate.h>
#include <isphalimp/utils/ExifSwTag.h>
#include <isphalimp/utils/HalIspUtil.h>
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOG

#include <array>
#include <memory>
#include <unordered_map>
#include <utility>

// using namespace NSIspTuning;
#define MY_INST std::weak_ptr<CacMgr>
typedef std::pair<size_t, uint64_t> myIns;
struct my_hash {
  std::size_t operator()(const myIns& ins) const {
    return ins.first ^ ins.second;
  }
};
static std::unordered_map<myIns, MY_INST, my_hash> gMultitonCacMgr;
static std::mutex g_multiton_lock;

namespace NSIspTuning {

std::shared_ptr<CacMgr> CacMgr::createInstance(uint32_t const sensor_idx,
                                               uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  std::shared_ptr<CacMgr> rSingleton =
      gMultitonCacMgr[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() == nullptr) {
    rSingleton = std::make_shared<CacMgr>(sensor_idx, user_id);

    gMultitonCacMgr[std::make_pair(sensor_idx, user_id)] = rSingleton;

    HAL_LLD0("allocate instance for idx %d, user id %lu, addr (%p)", sensor_idx,
             user_id, rSingleton.get());
  }

  return rSingleton;
}

std::shared_ptr<CacMgr> CacMgr::getInstance(uint32_t const sensor_idx,
                                            uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  std::shared_ptr<CacMgr> rSingleton =
      gMultitonCacMgr[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() != nullptr) {
    return rSingleton;
  } else {
    HAL_LLE0("You must create instance before get !!! (%d, %lu)", sensor_idx,
             user_id);

    return nullptr;
  }
}

CacMgr::CacMgr(uint32_t const sensor_idx, uint64_t const user_id)
    : m_sensor_index(sensor_idx),
      m_user_id(user_id),
      m_logen(false),
      m_eSensorMode(-1) {
  m_logen = mtk::isphal::GET_PROP("vendor.debug.cac_mgr.log_en", 0);
#if EN_CAC_R1 || EN_CAC_T1
  static_assert(
      sizeof(ISP_NVRAM_FW_CAC_STRUCT) == sizeof(isp_cac_Param),
      "algo struct not sync: ISP_NVRAM_FW_CAC_STRUCT v.s. isp_cac_Param");
#endif
}

void CacMgr::fwAlgocalculateCAC(mtk::isphal::v1_0::IspBlockControl* ctrl,
                                isp_cac_Param& db_data,
                                void* cac_reg,
                                void* cac_param,
                                IDXCACHE_STAGE e_stage) {
#if EN_CAC_R1 || EN_CAC_T1
  // Calculate Trans Info
  ISP_CAC_INPUT_T CAC_ALG_input;
  ISP_CAC_OUTPUT_T CAC_ALG_output = {};
  ISP_CAC_TRANS_INFO_T& trans_info = CAC_ALG_input.cac_info.trans_info;
  ISP_CAC_INFO_T& cac_info = CAC_ALG_input.cac_info;
  cac_info.awb_gain.i4B = ctrl->base->awb_info.awbgain_nopref.i4B;
  cac_info.awb_gain.i4G = ctrl->base->awb_info.awbgain_nopref.i4G;
  cac_info.awb_gain.i4R = ctrl->base->awb_info.awbgain_nopref.i4R;
  cac_info.motor_info.current_pos = ctrl->base_3a->lsc_info.focus_position;
  cac_info.motor_info.macro_pos = ctrl->base_3a->lsc_info.focus_range_mac;
  cac_info.motor_info.inf_pos = ctrl->base_3a->lsc_info.focus_range_inf;
  ISP_CAC_IN_SIZE& in_size = CAC_ALG_input.cac_info.in_size;
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    in_size.HSIZE = ctrl->base->rCropRzInfo.cac_in_size.width()
                        ? ctrl->base->rCropRzInfo.cac_in_size.width()
                        : ctrl->base->rCropRzInfo.sTGout.width();
    in_size.VSIZE = ctrl->base->rCropRzInfo.cac_in_size.height()
                        ? ctrl->base->rCropRzInfo.cac_in_size.height()
                        : ctrl->base->rCropRzInfo.sTGout.height();
    trans_info.w1r = in_size.HSIZE;
    trans_info.h1r = in_size.VSIZE;
    auto pOut = reinterpret_cast<mtk_cam_uapi_cac_param*>(cac_param);
    in_size.TBL_SIZE = pOut->caci_buf.size;
    auto pTable =
        reinterpret_cast<uint8_t*>(ctrl->meta_va) + pOut->caci_buf.offset;
    CAC_ALG_output.cac_out_tbl.table = pTable;
  } else {
    in_size.HSIZE = ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.width();
    in_size.VSIZE = ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.height();
    trans_info.w1r = in_size.HSIZE;
    trans_info.h1r = in_size.VSIZE;
    auto pOut = reinterpret_cast<mtk_img_uapi_cac_param*>(cac_param);
    in_size.TBL_SIZE = pOut->caci_buf.size;
    auto pTable =
        reinterpret_cast<uint8_t*>(ctrl->meta_va) + pOut->caci_buf.offset;
    CAC_ALG_output.cac_out_tbl.table = pTable;
  }
  memcpy(&CAC_ALG_input.cac_fw_nvram, &db_data, sizeof(isp_cac_Param));

  auto p_exif = reinterpret_cast<ISP_CAC_EXIF_TAG_T*>(
      GET_SW_TAG_POINTER(CAC, sizeof(ISP_CAC_EXIF_TAG_T), ctrl->pIspSwTags));
  HAL_LLSUD2_IF(m_logen,
                "[SIZE]w1(%d) w1r(%d) "
                "ofst_x0(%d) ofst_x1(%d) "
                "h1(%d) h1r(%d) ofst_y0(%d) ofst_y1(%d)"
                "AWB GAIN(B:%d, G:%d, R:%d) "
                "FOCAL(Curr:%d, Macro:%d, Inf:%d)"
                "HSIZE(%d) VSIZE(%d) TBL_SIZE(%d), pTable(%p), exif(%p)",
                trans_info.w1, trans_info.w1r, trans_info.ofst_x0,
                trans_info.ofst_x1, trans_info.h1, trans_info.h1r,
                trans_info.ofst_y0, trans_info.ofst_y1, cac_info.awb_gain.i4B,
                cac_info.awb_gain.i4G, cac_info.awb_gain.i4R,
                cac_info.motor_info.current_pos, cac_info.motor_info.macro_pos,
                cac_info.motor_info.inf_pos, in_size.HSIZE, in_size.VSIZE,
                in_size.TBL_SIZE, CAC_ALG_output.cac_out_tbl.table, p_exif);
  CAC_Interpolation(CAC_ALG_input, &CAC_ALG_output, p_exif);
  memcpy(cac_reg, &CAC_ALG_output.cac_out_config,
         sizeof(CAC_ALG_output.cac_out_config));
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    auto pOut = reinterpret_cast<mtk_cam_uapi_cac_param*>(cac_param);
    HAL_LLSUD2_IF(m_logen, "metabuffer: size(%d) offset(%d), size from mgr(%d)",
                  pOut->caci_buf.size, pOut->caci_buf.offset,
                  CAC_TABLE_SIZE(in_size.HSIZE, in_size.VSIZE));
    HALISP_ASSERT(
        (pOut->caci_buf.size >= CAC_TABLE_SIZE(in_size.HSIZE, in_size.VSIZE)),
        "cac size mismatch (%d, %d)", pOut->caci_buf.size,
        CAC_TABLE_SIZE(in_size.HSIZE, in_size.VSIZE));
    pOut->x_size = CAC_ALG_output.cac_out_tbl.x_size;
    pOut->y_size = CAC_ALG_output.cac_out_tbl.y_size;
    pOut->stride = CAC_ALG_output.cac_out_tbl.stride;
  } else {
    auto pOut = reinterpret_cast<mtk_img_uapi_cac_param*>(cac_param);

    HAL_LLSUD2_IF(m_logen, "metabuffer: size(%d) offset(%d), size from mgr(%d)",
                  pOut->caci_buf.size, pOut->caci_buf.offset,
                  CAC_TABLE_SIZE(in_size.HSIZE, in_size.VSIZE));
    HALISP_ASSERT(
        (pOut->caci_buf.size >= CAC_TABLE_SIZE(in_size.HSIZE, in_size.VSIZE)),
        "cac size mismatch (%d, %d)", pOut->caci_buf.size,
        CAC_TABLE_SIZE(in_size.HSIZE, in_size.VSIZE));
    pOut->x_size = CAC_ALG_output.cac_out_tbl.x_size;
    pOut->y_size = CAC_ALG_output.cac_out_tbl.y_size;
    pOut->stride = CAC_ALG_output.cac_out_tbl.stride;
  }
  HAL_LLSUD2_IF(
      m_logen,
      "[CAC_ALG_OUT] SIZE(0x%08x) FULL_SIZE(0x%08x) "
      "TBL_SIZE(0x%08x) FULL_TBL_SIZE(0x%08x) OFFSET(0x%08x) "
      "ATPG(0x%08x) TILE(0x%08x) HW_CONFIG(0x%08x) "
      "x_size(%u) y_size(%u) stride(%u) table[0](%u)",
      CAC_ALG_output.cac_out_config.SIZE,
      CAC_ALG_output.cac_out_config.FULL_SIZE,
      CAC_ALG_output.cac_out_config.TBL_SIZE,
      CAC_ALG_output.cac_out_config.FULL_TBL_SIZE,
      CAC_ALG_output.cac_out_config.OFFSET, CAC_ALG_output.cac_out_config.ATPG,
      CAC_ALG_output.cac_out_config.TILE,
      CAC_ALG_output.cac_out_config.HW_CONFIG,
      CAC_ALG_output.cac_out_tbl.x_size, CAC_ALG_output.cac_out_tbl.y_size,
      CAC_ALG_output.cac_out_tbl.stride, CAC_ALG_output.cac_out_tbl.table[0]);
  HAL_LLSUD2_IF(m_logen && p_exif,
                "[CAC_ALG_EXIF]"
                "R_CenterX(%d) R_CenterY(%d) R_Param0(%d) R_Param1(%d) "
                "B_CenterX(%d) B_CenterY(%d) B_Param0(%d) B_Param1(%d) "
                "AWBGain_B(%d) AWBGain_G(%d) AWBGain_R(%d) "
                "MOTOR_curr_pos(%u) MOTOR_macro_pos(%u) MOTOR_inf_pos(%u) "
                "f_pos(%d) ct_pos(%d) "
                "RSV1(%d) RSV2(%d) RSV3(%d) RSV4(%d)",
                p_exif->R_CenterX, p_exif->R_CenterY, p_exif->R_Param0,
                p_exif->R_Param1, p_exif->B_CenterX, p_exif->B_CenterY,
                p_exif->B_Param0, p_exif->B_Param1, p_exif->AWBGain_B,
                p_exif->AWBGain_G, p_exif->AWBGain_R,
                p_exif->MOTOR_INFO_curr_pos, p_exif->MOTOR_INFO_macro_pos,
                p_exif->MOTOR_INFO_inf_pos, p_exif->f_pos, p_exif->ct_pos,
                p_exif->EXIF_CAC_RSV1, p_exif->EXIF_CAC_RSV2,
                p_exif->EXIF_CAC_RSV3, p_exif->EXIF_CAC_RSV4);
#endif
}

CacMgr::~CacMgr() {
  m_eSensorMode = -1;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
};  // namespace NSIspTuning
