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
#define LOG_TAG "ispme_tcy_mgr"

#include <ispme_tcy_mgr/ispme_tcy_mgr.h>

// utils
#include <isphal/utils/InstanceTemplate.h>  // mtk::isphal::INST_T
#include <isphalimp/utils/Log.h>            // MTKISPHAL_LOG
#include <isphalimp/utils/Properties.h>     // mtk::isphal::GET_PROP
#include <isphalimp/utils/ExifSwTag.h>   // mtk::isphal::setExifSwTag
#include <mtkcam-interfaces/isphal/IspTuningMeta.h>  // UserSettingLtm
#include <ltm_interpreter.h>

#include <unordered_map>
#include <memory>
#include <string>
#include <utility>

#include "mtkcam-impl/utils/std/TracePlatform.h"  // CAM_TRACE_NAME

#define MY_INST std::weak_ptr<IspMeTcyMgr>
typedef std::pair<size_t, uint64_t> myIns;
struct my_hash {
  std::size_t operator()(const myIns& ins) const {
    return ins.first ^ ins.second;
  }
};
static std::unordered_map<myIns, MY_INST, my_hash> gMultitonIspMeTcyMgr;
static std::mutex g_multiton_lock;

namespace NSIspTuning {
std::shared_ptr<IspMeTcyMgr>
IspMeTcyMgr::createInstance(uint32_t const sensor_idx,
                            uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  if (sensor_idx >= SENSOR_IDX_MAX) {
    MTKISPHAL_LOGE("[%s] Unsupport sensor Index: %u\n", __FUNCTION__,
                   sensor_idx);
    return nullptr;
  }

  std::shared_ptr<IspMeTcyMgr> rSingleton =
  gMultitonIspMeTcyMgr[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() == nullptr) {
    rSingleton = std::make_shared<IspMeTcyMgr>(sensor_idx, user_id);

    gMultitonIspMeTcyMgr[std::make_pair(sensor_idx, user_id)] = rSingleton;

    MTKISPHAL_LOGD(
        "[%s] allocate instance for idx %u, "
        "user id %llu, addr (%p)",
        __FUNCTION__, sensor_idx, user_id, rSingleton.get());
  }

  return rSingleton;
}

std::shared_ptr<IspMeTcyMgr>
IspMeTcyMgr::getInstance(uint32_t const sensor_idx,
                         uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  std::shared_ptr<IspMeTcyMgr> rSingleton =
    gMultitonIspMeTcyMgr[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() != nullptr) {
    return rSingleton;
  } else {
    MTKISPHAL_LOGE("[%s] You must create instance before get !!! (%u, %llu)\n",
                   __FUNCTION__, sensor_idx, user_id);

    return nullptr;
  }
}

IspMeTcyMgr::IspMeTcyMgr(uint32_t const sensor_idx, uint64_t const user_id)
    : m_sensor_idx(sensor_idx), m_user_id(user_id), m_debug_log(0) {
  memset(&m_MeTcyWorkingbuf, 0, sizeof(m_MeTcyWorkingbuf));
  memset(&m_MeTcyFst, 0, sizeof(m_MeTcyFst));
  m_debug_log = mtk::isphal::GET_PROP("vendor.debug.fw_me_tcy.log", 0);
}

IspMeTcyMgr::~IspMeTcyMgr() {}

int32_t IspMeTcyMgr::fwAlgoCalculateMeTcy(
    const mtk::isphal::v1_0::IspBlockControl* pCtrl,
    const isp_fwmetcy_Param* db_data) {
  int* tncsy_stt = reinterpret_cast<int*>(
      pCtrl->tnc_static_info.buf_tncsyo.getVa());
  void* p_exif = GET_SW_TAG_POINTER(ME_TCY,
                                    sizeof(isp_fwmetcy_Param),
                                    pCtrl->pIspSwTags);
  isp_fwmetcy_Param* pAlgoExif = reinterpret_cast<isp_fwmetcy_Param*>(p_exif);

  MTKISPHAL_LOGD_IF(m_debug_log, "[%s][ALG_IN][SenIdx:%u][Frm:%lu] "
    "db_data(%p) tncsy_stt(%p) pAlgoExif(%p)",
    __FUNCTION__, m_sensor_idx, pCtrl->base->u8Id,
    db_data, tncsy_stt, pAlgoExif);

  {
    CAM_TRACE_NAME("METCY_ALG_Core");
    fw_me_tcy_core(db_data, tncsy_stt, m_MeTcyWorkingbuf,
                   &m_MeTcyFst, pAlgoExif);
  }

  TCY_CURVE_T& fw_curve = m_MeTcyFst.output_tcy_curve.curve;
  MTKISPHAL_LOGD_IF(m_debug_log,
    "[%s][ALG_OUT][TCY_CURVE][SenIdx:%u][Frm:%lu] "
    "G1(%#x) G2(%#x) G3(%#x) G4(%#x) G5(%#x) G6(%#x) G7(%#x) G8(%#x) G9(%#x) "
    "G10(%#x) G11(%#x) G12(%#x) G13(%#x) G14(%#x) G15(%#x) G16(%#x) G17(%#x) "
    "G18(%#x) G19(%#x) G20(%#x) G21(%#x) G22(%#x) G23(%#x) G24(%#x) G25(%#x) "
    "G26(%#x) G27(%#x) G28(%#x) G29(%#x) G30(%#x) G31(%#x) G32(%#x) GAIN(%#x) ",
    __FUNCTION__, m_sensor_idx, pCtrl->base->u8Id,
    fw_curve.TCY_TC_G1.val, fw_curve.TCY_TC_G2.val, fw_curve.TCY_TC_G3.val,
    fw_curve.TCY_TC_G4.val, fw_curve.TCY_TC_G5.val, fw_curve.TCY_TC_G6.val,
    fw_curve.TCY_TC_G7.val, fw_curve.TCY_TC_G8.val, fw_curve.TCY_TC_G9.val,
    fw_curve.TCY_TC_G10.val, fw_curve.TCY_TC_G11.val, fw_curve.TCY_TC_G12.val,
    fw_curve.TCY_TC_G13.val, fw_curve.TCY_TC_G14.val, fw_curve.TCY_TC_G15.val,
    fw_curve.TCY_TC_G16.val, fw_curve.TCY_TC_G17.val, fw_curve.TCY_TC_G18.val,
    fw_curve.TCY_TC_G19.val, fw_curve.TCY_TC_G20.val, fw_curve.TCY_TC_G21.val,
    fw_curve.TCY_TC_G22.val, fw_curve.TCY_TC_G23.val, fw_curve.TCY_TC_G24.val,
    fw_curve.TCY_TC_G25.val, fw_curve.TCY_TC_G26.val, fw_curve.TCY_TC_G27.val,
    fw_curve.TCY_TC_G28.val, fw_curve.TCY_TC_G29.val, fw_curve.TCY_TC_G30.val,
    fw_curve.TCY_TC_G31.val, fw_curve.TCY_TC_G32.val, fw_curve.TCY_GAIN.val);

  TO_FW_ME_TCY_CRUVE_SLOPE_T& fw_slope = m_MeTcyFst.output_tcy_slope;
  MTKISPHAL_LOGD_IF(m_debug_log,
    "[%s][ALG_OUT][TCY_SLOPE][SenIdx:%u][Frm:%lu] "
    "TCY_SLOPE_0(%#x) TCY_SLOPE_4(%#x) TCY_SLOPE_8(%#x) TCY_SLOPE_C(%#x)",
    __FUNCTION__, m_sensor_idx, pCtrl->base->u8Id,
    fw_slope.val[0], fw_slope.val[1], fw_slope.val[2], fw_slope.val[3]);

  TO_FW_ME_TCY_STRENGTH_T& fw_strength = m_MeTcyFst.output_tcy_str;
  MTKISPHAL_LOGD_IF(m_debug_log, "[%s][ALG_OUT][TCY_STR][SenIdx:%u][Frm:%lu] "
    "TCY_STRENGTH(%#x)",
    __FUNCTION__, m_sensor_idx, pCtrl->base->u8Id, fw_strength.val);

  memcpy(pCtrl->base->fw_me_tcy_info.fw_tcy_fst, &m_MeTcyFst,
         sizeof(FW_ME_TCY_FST_T));
  return 0;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
};  // namespace NSIspTuning
