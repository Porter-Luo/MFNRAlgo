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
/* MediaTek Inc. (C) 2020. All rights reserved.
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
#define LOG_TAG "ispltm_mgr"

#include <ispltm_mgr/ispltm_mgr.h>

// Dynamic Algo Header
#include <cpu_ltm_algo_ctrl.h>

// utils
#include <isphal/utils/InstanceTemplate.h>  // mtk::isphal::INST_T
#include <isphalimp/utils/Log.h>            // MTKISPHAL_LOG
#include <Log_util.h>
#include <isphalimp/utils/Properties.h>     // mtk::isphal::GET_PROP
#include <mtkcam-interfaces/isphal/IspTuningMeta.h>  // UserSettingLtm
#include <ltm_interpreter.h>

#include <unordered_map>
#include <memory>
#include <utility>

#include "mtkcam-impl/utils/std/TracePlatform.h"  // CAM_TRACE_NAME

#define MY_INST std::weak_ptr<IspLtmMgr>
typedef std::pair<size_t, uint64_t> myIns;
struct my_hash {
  std::size_t operator()(const myIns& ins) const {
    return ins.first ^ ins.second;
  }
};
static std::unordered_map<myIns, MY_INST, my_hash> gMultitonIspLtmMgr;
static std::mutex g_multiton_lock;

namespace NSIspTuning {

std::shared_ptr<IspLtmMgr>
IspLtmMgr::createInstance(uint32_t const sensor_idx,
                          uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  std::shared_ptr<IspLtmMgr> rSingleton =
  gMultitonIspLtmMgr[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() == nullptr) {
    rSingleton = std::make_shared<IspLtmMgr>(sensor_idx, user_id);

    gMultitonIspLtmMgr[std::make_pair(sensor_idx, user_id)] = rSingleton;

    HAL_LLD0("allocate instance for idx %u, user id %llu, addr (%p)",
             sensor_idx, user_id, rSingleton.get());
  }

  return rSingleton;
}

std::shared_ptr<IspLtmMgr>
IspLtmMgr::getInstance(uint32_t const sensor_idx,
                       uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  std::shared_ptr<IspLtmMgr> rSingleton =
    gMultitonIspLtmMgr[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() != nullptr) {
    return rSingleton;
  } else {
    HAL_LLE0("You must create instance before get !!! (%u, %llu)\n",
             sensor_idx, user_id);

    return nullptr;
  }
}

IspLtmMgr::IspLtmMgr(uint32_t const sensor_idx, uint64_t const user_id)
    : m_sensor_index(sensor_idx), m_user_id(user_id), m_debug_log(0) {
  m_debug_log = mtk::isphal::GET_PROP("vendor.debug.isp.ltm_mgr.log", 0);
}

IspLtmMgr::~IspLtmMgr() {}

void IspLtmMgr::fwAlgoCalculateLtmRefineCtByGain(int32_t gain,
                                                 uint32_t* ct_base,
                                                 uint32_t* ct_base_shift,
                                                 uint32_t* ct) {
  CAM_TRACE_NAME("ltm_refine_ct_gain");
  ltm_refine_ct_gain(gain, ct_base, ct_base_shift, ct);
}

int32_t IspLtmMgr::refineCTbyGain(
    const mtk::isphal::v1_0::IspBlockControl* pCtrl,
    mtk_img_uapi_regmap_raw_ltm* pLtmReg) {
  CAM_TRACE_NAME("refineCTbyGain");
  int32_t gain = 1 << (pCtrl->bit_info.ltm_bit - 12);
  uint32_t ct_base = pLtmReg->LTM_MAX_DIV.bits.LTM_CLIP_TH_ALPHA_BASE;
  uint32_t ct_base_shift =
    pLtmReg->LTM_MAX_DIV.bits.LTM_CLIP_TH_ALPHA_BASE_SHIFT_BIT;
  uint32_t ct = pLtmReg->LTM_CLIP_TH.bits.LTM_CLIP_TH;

  fwAlgoCalculateLtmRefineCtByGain(gain, &ct_base, &ct_base_shift, &ct);

  // set LTM_GAIN_TH by bit. Mapping table is provided from ALG.
  uint32_t target_gain_th = pLtmReg->LTM_CLIP.bits.LTM_GAIN_TH;
  if (pCtrl->bit_info.ltm_bit == 13) {
    target_gain_th = 4;
  } else if (pCtrl->bit_info.ltm_bit == 14) {
    target_gain_th = 2;
  } else if (pCtrl->bit_info.ltm_bit == 15) {
    target_gain_th = 63;
  } else if (pCtrl->bit_info.ltm_bit == 16) {
    target_gain_th = 1;
  }

  HAL_LLSUD2_IF(m_debug_log, "bit(%d) gain(%d) "
    "ct_base(%d => %d) ct_base_shift(%d => %d) ct(%d => %d) gain_th(%d => %d)",
    pCtrl->bit_info.ltm_bit, gain,
    pLtmReg->LTM_MAX_DIV.bits.LTM_CLIP_TH_ALPHA_BASE, ct_base,
    pLtmReg->LTM_MAX_DIV.bits.LTM_CLIP_TH_ALPHA_BASE_SHIFT_BIT, ct_base_shift,
    pLtmReg->LTM_CLIP_TH.bits.LTM_CLIP_TH, ct,
    pLtmReg->LTM_CLIP.bits.LTM_GAIN_TH, target_gain_th);

  pLtmReg->LTM_MAX_DIV.bits.LTM_CLIP_TH_ALPHA_BASE = ct_base;
  pLtmReg->LTM_MAX_DIV.bits.LTM_CLIP_TH_ALPHA_BASE_SHIFT_BIT = ct_base_shift;
  pLtmReg->LTM_CLIP_TH.bits.LTM_CLIP_TH = ct;
  pLtmReg->LTM_CLIP.bits.LTM_GAIN_TH = target_gain_th;
  return 0;
}

int32_t IspLtmMgr::UserSetting(
    const mtk::isphal::v1_0::IspBlockControl* pCtrl,
    mtk_img_uapi_regmap_raw_ltm* pLtmReg) {
  CAM_TRACE_NAME("UserSetting");
  mtk::isphal::UserSettingLtm* pUserLtm =
    reinterpret_cast<mtk::isphal::UserSettingLtm*>(pCtrl->userSettingLtm);

  // Curve
  pLtmReg->LTM_CTRL.bits.LTM_CURVE_CP_MODE = 0;  // isp6s format
  memcpy(pLtmReg->LTMTC_CURVE, pUserLtm->LTMCurve, sizeof(pUserLtm->LTMCurve));
  memcpy(pLtmReg->LTMTC_CLP, pUserLtm->LTMClp, sizeof(pUserLtm->LTMClp));

  // LTM_CLIP_TH_SW
  uint32_t CLIP_TH_ALPHA_BASE = 0;
  uint32_t CLIP_TH_ALPHA_BASE_SHIFT_BIT = 0;
  mtk::isphal::v1_0::transformAlgo2MAXDiv(pUserLtm->LTM_CLIP_TH_SW,
                                          CLIP_TH_ALPHA_BASE,
                                          CLIP_TH_ALPHA_BASE_SHIFT_BIT);
  pLtmReg->LTM_MAX_DIV.bits.LTM_CLIP_TH_ALPHA_BASE = CLIP_TH_ALPHA_BASE;
  pLtmReg->LTM_MAX_DIV.bits.LTM_CLIP_TH_ALPHA_BASE_SHIFT_BIT =
    CLIP_TH_ALPHA_BASE_SHIFT_BIT;

  // Others
  pLtmReg->LTM_CLIP_TH.bits.LTM_CLIP_TH = pUserLtm->LTM_CLIP_TH_HW;
  pLtmReg->LTM_GAIN_MAP.bits.LTM_MAP_LOG_EN = pUserLtm->LTM_MAP_LOG_EN;
  pLtmReg->LTM_GAIN_MAP.bits.LTM_WGT_LOG_EN = pUserLtm->LTM_WGT_LOG_EN;
  pLtmReg->LTM_GAIN_MAP.bits.LTM_NONTRAN_MAP_TYPE =
    pUserLtm->LTM_NONTRAN_MAP_TYPE;
  pLtmReg->LTM_GAIN_MAP.bits.LTM_TRAN_MAP_TYPE = pUserLtm->LTM_TRAN_MAP_TYPE;
  pLtmReg->LTM_GAIN_MAP.bits.LTM_TRAN_WGT_TYPE = pUserLtm->LTM_TRAN_WGT_TYPE;
  pLtmReg->LTM_GAIN_MAP.bits.LTM_TRAN_WGT = pUserLtm->LTM_TRAN_WGT;
  pLtmReg->LTM_GAIN_MAP.bits.LTM_RANGE_SCL = pUserLtm->LTM_RANGE_SCL;
  pLtmReg->LTM_CLIP.bits.LTM_GAIN_TH = pUserLtm->LTM_GAIN_TH;
  pLtmReg->LTM_BLK_NUM.bits.LTM_BLK_X_NUM = pUserLtm->LTM_BLK_X_NUM;
  pLtmReg->LTM_BLK_NUM.bits.LTM_BLK_Y_NUM = pUserLtm->LTM_BLK_Y_NUM;

  HAL_LLSUD2_IF(m_debug_log, "[LTM_USER_REG] "
    "LTM_CLIP_TH_ALPHA_BASE(%d) LTM_CLIP_TH_ALPHA_BASE_SHIFT_BIT(%d) "
    "LTM_CLIP_TH(%d) LTM_MAP_LOG_EN(%d) LTM_WGT_LOG_EN(%d) "
    "LTM_NONTRAN_MAP_TYPE(%d) LTM_TRAN_MAP_TYPE(%d) LTM_TRAN_WGT_TYPE(%d) "
    "LTM_TRAN_WGT(%d) LTM_RANGE_SCL(%d) LTM_GAIN_TH(%d) "
    "LTM_BLK_X_NUM(%d) LTM_BLK_Y_NUM(%d)",
    pLtmReg->LTM_MAX_DIV.bits.LTM_CLIP_TH_ALPHA_BASE,
    pLtmReg->LTM_MAX_DIV.bits.LTM_CLIP_TH_ALPHA_BASE_SHIFT_BIT,
    pLtmReg->LTM_CLIP_TH.bits.LTM_CLIP_TH,
    pLtmReg->LTM_GAIN_MAP.bits.LTM_MAP_LOG_EN,
    pLtmReg->LTM_GAIN_MAP.bits.LTM_WGT_LOG_EN,
    pLtmReg->LTM_GAIN_MAP.bits.LTM_NONTRAN_MAP_TYPE,
    pLtmReg->LTM_GAIN_MAP.bits.LTM_TRAN_MAP_TYPE,
    pLtmReg->LTM_GAIN_MAP.bits.LTM_TRAN_WGT_TYPE,
    pLtmReg->LTM_GAIN_MAP.bits.LTM_TRAN_WGT,
    pLtmReg->LTM_GAIN_MAP.bits.LTM_RANGE_SCL,
    pLtmReg->LTM_CLIP.bits.LTM_GAIN_TH,
    pLtmReg->LTM_BLK_NUM.bits.LTM_BLK_X_NUM,
    pLtmReg->LTM_BLK_NUM.bits.LTM_BLK_Y_NUM);
  return 0;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
};  // namespace NSIspTuning
