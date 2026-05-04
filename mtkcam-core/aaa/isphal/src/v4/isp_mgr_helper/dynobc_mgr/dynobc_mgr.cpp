/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly prohibited.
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
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek Software")
 * have been modified by MediaTek Inc. All revisions are subject to any receiver's
 * applicable license agreements with MediaTek Inc.
 */

/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE") RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN "AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY, FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT MEDIATEK'S OPTION,
TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS PRINCIPLES.
 ************************************************************************************************/
#define LOG_TAG "dynobc_mgr"

#ifndef ENABLE_MY_LOG
    #define ENABLE_MY_LOG       (1)
#endif

#include <dynobc_mgr/dynobc_mgr.h>

// utils
#include <aaahal/source/Hal3A/utils/property_utils.h>
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOG
#include <Log_util.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP
#include <isphalimp/utils/ExifSwTag.h>   // mtk::isphal::setExifSwTag

#include <memory>
#include <unordered_map>
#include <utility>

#define MY_INST std::weak_ptr<DynObcMgr>

typedef std::pair<size_t, uint64_t> myIns;
struct my_hash {
    std::size_t operator() (const myIns &ins) const {
        return ins.first ^ ins.second;
    }
};

static std::unordered_map<myIns, MY_INST, my_hash> gMultiton;
static std::mutex g_multiton_lock;

namespace NSIspTuning {

std::shared_ptr<DynObcMgr>
DynObcMgr::
createInstance(MUINT32 const sensor_idx, uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  std::shared_ptr<DynObcMgr> rSingleton =
  gMultiton[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() == nullptr) {
    rSingleton = std::make_shared<DynObcMgr>(sensor_idx, user_id);

    gMultiton[std::make_pair(sensor_idx, user_id)] = rSingleton;

    HAL_LLD0("allocate instance for idx %d, user id %lu, addr (%p)",
             sensor_idx, user_id, rSingleton.get());
  }

  return rSingleton;
}

std::shared_ptr<DynObcMgr>
DynObcMgr::
getInstance(MUINT32 const sensor_idx, uint64_t const user_id) {
  std::shared_ptr<DynObcMgr> rSingleton =
    gMultiton[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() != nullptr) {
    return rSingleton;
  } else {
    HAL_LLE0("You must create instance before get !!! (%d, %lu)",
             sensor_idx, user_id);

    return nullptr;
  }
}

DynObcMgr::DynObcMgr(MUINT32 const sensor_idx, uint64_t const user_id)
    : m_sensor_index(sensor_idx)
    , m_user_id(user_id)
    , mLogEn(0)
    , m_pFwObcAlgo() {
    getPropInt("vendor.debug.dynamic_obc.log", &mLogEn, 0);

    HAL_LLSD0("sensor_idx(%d) user id(%lu)",
              m_sensor_index, m_user_id);
}


DynObcMgr::~DynObcMgr() {
    HAL_LLSD0("destroyInstance (%d, %lu)", m_sensor_index, m_user_id);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

MVOID
DynObcMgr::
fwAlgoCalculate_DynOBC(mtk::isphal::v1_0::IspBlockControl* pCtrl,
                       isp_fwobc_Param* fwobc_param,
                       isp_fwobcpn1_Param* fwobcpn_param,
                       isp_obc_Param* obc_param,
                       size_t group_idx) {
  FW_OBC_INPUT_INFO_T dyn_obc_input = {};
  ae_isp_info_t& rAEInfo = pCtrl->base->ae_info;
  mtk::isphal::v1_0::IspBlockControl::VHDR_SETTING& instance_info =
      pCtrl->vhdr_instance_info[group_idx];
  EExposure_T exp_mode =
    pCtrl->vhdr_instance_info[group_idx].operator_info.exp_mode;

  dyn_obc_input.ispFwobcParam = fwobc_param;
  dyn_obc_input.ispFwobcPn1Param = fwobcpn_param;
  dyn_obc_input.bit_o = instance_info.operator_info.operator_bit;
  dyn_obc_input.fwobcExif = pCtrl->base->RgbwModeInfo.fgWpath?
      GET_SW_TAG_POINTER(OBC, sizeof(SW_OBC_EXIF), pCtrl->pIspSwTagsWpath) :
      GET_SW_TAG_POINTER(OBC, sizeof(SW_OBC_EXIF), pCtrl->pIspSwTags);

  if (exp_mode == EExposure_T::EExposure_NE) {
    dyn_obc_input.frame_num = 0;
    dyn_obc_input.shutter_time =
      rAEInfo.exp_table.table[AE_EXP_MODE_NE_T].exposure_ns;
    dyn_obc_input.sensor_gain =
      rAEInfo.exp_table.table[AE_EXP_MODE_NE_T].afe_gain;
  } else if (exp_mode == EExposure_T::EExposure_ME) {
    dyn_obc_input.frame_num = 1;
    dyn_obc_input.shutter_time =
      rAEInfo.exp_table.table[AE_EXP_MODE_ME_T].exposure_ns;
    dyn_obc_input.sensor_gain =
      rAEInfo.exp_table.table[AE_EXP_MODE_ME_T].afe_gain;
  } else if (exp_mode == EExposure_T::EExposure_SE) {
    if (pCtrl->base->hwhdr_info.i4fus_num == 2) {
      dyn_obc_input.frame_num = 1;
    } else {
      dyn_obc_input.frame_num = 2;
    }
    dyn_obc_input.shutter_time =
      rAEInfo.exp_table.table[AE_EXP_MODE_SE_T].exposure_ns;
    dyn_obc_input.sensor_gain =
      rAEInfo.exp_table.table[AE_EXP_MODE_SE_T].afe_gain;
  }

  m_pFwObcAlgo->fwobc_core(&dyn_obc_input, obc_param);
}

}  // namespace NSIspTuning
