/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2010. All rights reserved.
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
 ************************************************************************************************/
#define LOG_TAG "TsfTPSM"
#include <ispblocks/HwBlockLSC.h>

#include <ispblocks/HwBlockLSCDefault.h>
#include <isplsc_mgr/isplsc_mgr.h>

#include <TransformTableUtil.h>
#include <lsc/ILscTable.h>
#include <ILscMgr.h>

#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <isphal/utils/PropertyStrings.h>
#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY

#include <isphalimp/utils/ExifSwTag.h>
#include <mtkcam-interfaces/utils/ndd/INdd.h>

#include <isphalimp/utils/HalIspUtil.h>
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

#include <errno.h>  // EINVAL, ENOTSUP
#include <memory>
#include <string>
#include <vector>

#include "include/LscMgrApiStruct.h"
#include "fw_gyromv_integrator/fw_gyromv_integrator.h"
#include "ispblocks/TsfTemporalSmooth.h"

#define MY_INST_T std::map<uint32_t, \
  std::unique_ptr<mtk::isphal::v1_0::TsfTPSM>>
static MY_INST_T g_multiton;
static std::mutex g_multiton_lock = {};

mtk::isphal::v1_0::TsfTPSM*
mtk::isphal::v1_0::TsfTPSM::GetInstance(const uint32_t idx) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);
  auto iter = g_multiton.find(idx);
  if (iter != g_multiton.end()) {
    return iter->second.get();
  } else {
    g_multiton[idx] = std::make_unique<mtk::isphal::v1_0::TsfTPSM>(idx);
    return g_multiton[idx].get();
  }
}

namespace mtk {
namespace isphal {
namespace v1_0 {

void TsfTPSM::IntegrateGyroMV(const GyroMVInput& in) {
  std::lock_guard<std::mutex> autoLock(m_lock);
  if (!in.is_valid) {
    return;
  }

  if (!m_mv_info.is_valid) {
    HAL_LLI1("First time to calculate mv info");
  } else if (m_mv_info.mv_w != in.mv_w ||
             m_mv_info.mv_h != in.mv_h ||
             m_mv_info.img_w != in.img_w ||
             m_mv_info.img_h != in.img_h) {
    HAL_LLI1("Reset data due to size change, mv_w(%d->%d) mv_h(%d->%d) "
        "img_w(%d->%d) img_h(%d->%d)",
        m_mv_info.mv_w, in.mv_w,
        m_mv_info.mv_h, in.mv_h,
        m_mv_info.img_w, in.img_w,
        m_mv_info.img_h, in.img_h);
    _Reset();
  }

  m_mv_info.mv_w = in.mv_w;
  m_mv_info.mv_h = in.mv_h;
  m_mv_info.img_w = in.img_w;
  m_mv_info.img_h = in.img_h;
  m_mv_info.is_valid = true;

  if (m_mv_info.frm_cnt > TsfTPSM::kFrameCntMax) {
    m_mv_info.is_mv_sum_maximun = true;
    return;
  }

  FwTsf::IntegrateGyroMV(in.va, in.mv_w, in.mv_h,
                         m_mv_info.m_mv_sum_x, m_mv_info.m_mv_sum_y);
  m_mv_info.frm_cnt++;
}


const mtk::isphal::v1_0::TemporalSmoothInfo
TsfTPSM::GetTempSmoothInfoAndReset() {
  std::lock_guard<std::mutex> autoLock(m_lock);
  mtk::isphal::v1_0::TemporalSmoothInfo out;
  out.is_valid = (m_mv_info.is_valid && !m_mv_info.is_mv_sum_maximun &&
                  m_last_cap_info.is_valid);

  out.p_last_shading_table = m_last_cap_info.shading_table.data();
  out.p_last_tsfso = m_last_cap_info.tsfso.data();
  out.last_frame_num = m_last_cap_info.frame_num;

  FwTsf::NormalizeMV(m_mv_info.m_mv_sum_x, m_mv_info.m_mv_sum_y,
                     m_mv_info.img_w, m_mv_info.img_h,
                     out.mv_sum_x, out.mv_sum_y);

  HAL_LLI1("is_valid(%d mv:%d cap:%d sum_max:%d) mv_sum(x:%f, y:%f) frm(%d)",
      out.is_valid, m_mv_info.is_valid, m_last_cap_info.is_valid,
      m_mv_info.is_mv_sum_maximun, out.mv_sum_x, out.mv_sum_y,
      out.last_frame_num);

  _Reset();

  return out;
}

void TsfTPSM::SetCapInfo(const CapInfoInput& in) {
  std::lock_guard<std::mutex> autoLock(m_lock);
  HALISP_ASSERT(in.tsfso_size == m_last_cap_info.tsfso.size(),
      "tsfso size mismatch, real(%d) expect(%zu)",
      in.tsfso_size, m_last_cap_info.tsfso.size());

  memcpy(m_last_cap_info.shading_table.data(), in.p_shading_table,
         m_last_cap_info.shading_table.size());
  memcpy(m_last_cap_info.tsfso.data(), in.p_tsfso,
         m_last_cap_info.tsfso.size());
  m_last_cap_info.frame_num = in.frame_num;
  m_last_cap_info.is_valid = true;
}

void TsfTPSM::GetNmlMvSum(float& sum_x_out, float& sum_y_out) const {
  std::lock_guard<std::mutex> autoLock(m_lock);
  FwTsf::NormalizeMV(m_mv_info.m_mv_sum_x, m_mv_info.m_mv_sum_y,
                     m_mv_info.img_w, m_mv_info.img_h,
                     sum_x_out, sum_y_out);
}

void TsfTPSM::_NormalizeMV(const GyroMvInfo& in  __unused,
                           float& mv_x_out, float& mv_y_out) const {
  // compare integrate mvx/mvy to xy offset threshold
  int p1_ref_wd = 1440, p1_ref_ht = 1080;
  float itg_glb_mvx_nml = 0; float itg_glb_mvy_nml = 0;

  // divide by orignal 7 bits fractional part
  itg_glb_mvx_nml = m_mv_info.m_mv_sum_x/(1<<7);
  itg_glb_mvy_nml = m_mv_info.m_mv_sum_y/(1<<7);

  // normalize to 1440x1080 resolution
  itg_glb_mvx_nml = itg_glb_mvx_nml*static_cast<float>(p1_ref_wd)/
      static_cast<float>(m_mv_info.img_w);
  itg_glb_mvy_nml = itg_glb_mvy_nml*static_cast<float>(p1_ref_ht)/
      static_cast<float>(m_mv_info.img_h);

  mv_x_out = itg_glb_mvx_nml;
  mv_y_out = itg_glb_mvy_nml;
}

void TsfTPSM::Reset() {
  std::lock_guard<std::mutex> autoLock(m_lock);
  HAL_LLI1("Reset data by user");
  _Reset();
}

void TsfTPSM::_Reset() {
  m_mv_info.is_valid = false;
  m_mv_info.is_mv_sum_maximun = false;
  m_mv_info.frm_cnt = 0;
  m_mv_info.m_mv_sum_x = 0;
  m_mv_info.m_mv_sum_y = 0;
  m_last_cap_info.is_valid = false;
}

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
