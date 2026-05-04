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
 * ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL
 * PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR
 * ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A
 * PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software")
 * have been modified by MediaTek Inc. All revisions are subject to any
 * receiver's
 * applicable license agreements with MediaTek Inc.
 */

/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
 *AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 *RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
 *"AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
 *IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
 *FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE
 *ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
 *USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
 *TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
 *MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
 *SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
 *LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
 *MEDIATEK'S OPTION,
 *     TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY
 *SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
 *SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
 *WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
 *PRINCIPLES.
 ************************************************************************************************/
#include <ispblocks/HwBlockTNR.h>

// Dynamic Algo Manager
#include <tnr_mgr/tnr_mgr.h>

#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <isphal/utils/PropertyStrings.h>
#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY

#define LOG_TAG "HwBlockTNR"
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

// For systrace
#include <aaa_trace.h>
#include <mtkcam-interfaces/utils/std/Trace.h>

#include <errno.h>  // EINVAL, ENOTSUP
#include <memory>
#include <string>
#include <vector>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockTNR<T>::HwBlockTNR(
    const struct mtk::isphal::v1::constructHwBlock& config)
    : BaseClass(config, getSubGroupId()) {
  BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_TNR);

  auto tuning_cache_mgr = TuningCacheMgr::getInstance(BaseClass::getSensorIdx(),
                                                      BaseClass::getUserId());

  ModuleInfo module_info = {};
  m_module_enum = module_info.module = kTuningCache_Module_tnr_smooth_result;
  module_info.dataSize = sizeof(DBType);
  tuning_cache_mgr->config(module_info);
  cache_keys.clear();
  cache_info.modules_for_read.reset();
  cache_info.modules_for_write.reset();
  cache_info.cache_buffer_for_read[m_module_enum] = nullptr;
  cache_info.cache_buffer_for_write[m_module_enum] = nullptr;

  m_verify_mode =
      mtk::isphal::GET_PROP("vendor.isphal.tuningcf.verify.mode", 0);
}

template <class T>
int HwBlockTNR<T>::decision(TuningBuffer* tuning_buf,
                            v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  const std::string& myName = BaseClass::getBlockName();
  uint32_t myNameIdx = BaseClass::getBlockNameIdx();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s", myName.c_str());

  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  // decide sub group ID
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

  const bool is_enable_profile =
      ctrl->function_control.test(F_TOP_DB_MODULE_NR3D_TNR_D1);

  // decistion p2 TNR
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_D1) {
      // TNR D1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bTNR_D1;

      if (is_enable_dbg || !is_enable_profile) {
        BaseClass::setEnable(ctrl, false);
      } else {
        BaseClass::setEnable(ctrl, true);
        if ((ctrl->base_imgsys->tnr_fw_config.scaleIndex ==
             ctrl->base_imgsys->tnr_fw_config.totalScaleNo - 1) &&
            (ctrl->base_imgsys->rMapping_Info.eAction != EAction_Capture) &&
            (ctrl->base_imgsys->rMapping_Info.eCustomFeature !=
             ECustomFeature_Streaming_moon_cat)) {
          ctrl->isTnrNeedGtm = true;
        }
        HAL_LLD2_IF(debug_flag, "isTnrNeedGtm(%d)", ctrl->isTnrNeedGtm);
      }

      ctrl->module_nvram_group[myNameIdx] = EModuleDB_SW_TNR;

      IMG_TOP_CONTROL_LOG("TNR_D1", "adb(%d) profile(%d)", !is_enable_dbg,
                          is_enable_profile);
    }
  }

  return 0;
}

template <class T>
int HwBlockTNR<T>::decisionMulti(
    std::vector<mtk::isphal::TuningBuffer>& tuning_buf_list,
    std::vector<mtk::isphal::v1_0::IspBlockControl*>& ctrl_list) {
  bool debug_flag = BaseClass::getDebugFlag();
  HAL_LLD2_IF(debug_flag, "decisionMulti");
  uint32_t batch_size = tuning_buf_list.size();
  for (uint32_t batch_index = 0; batch_index < batch_size; batch_index++) {
    decision(&tuning_buf_list[batch_index], ctrl_list[batch_index]);
  }
  return 0;
}

template <class T>
bool HwBlockTNR<T>::writeCtrl(TuningBuffer* tuning_buf,
                              v1_0::IspBlockControl* ctrl,
                              void* param_ptr) {
  bool debug_flag = BaseClass::getDebugFlag();
  const std::string& myName = BaseClass::getBlockName();
  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s", myName.c_str());

  ParamType* p_param = BaseClass::getParam(tuning_buf);
  ctrl->base_imgsys->tnr_fw_config.me_srch_rng_zoom_crop_en =
      p_param->me_srch_rng_zoom_crop_en;
  ctrl->base_imgsys->tnr_fw_config.mcnr_me_srch_rng_h =
      p_param->mcnr_me_srch_rng_h;
  ctrl->base_imgsys->tnr_fw_config.mcnr_me_srch_rng_v =
      p_param->mcnr_me_srch_rng_v;
  return true;
}

template <class T>
bool HwBlockTNR<T>::searchSmoothResult(v1_0::IspBlockControl* ctrl) {
  auto tuning_cache_mgr = TuningCacheMgr::getInstance(BaseClass::getSensorIdx(),
                                                      BaseClass::getUserId());

  const std::shared_ptr<AllModuleQueryResult>& allresult =
    ctrl->all_result[IDXCACHE_VALTYPE_CURRENT];

  const bool notTempSmoothStore =
      (ctrl->base->tripodOutput.storeMeta_flag == 0);

  if (notTempSmoothStore) {
    TUNING_CACHE_KEY_T key_for_smooth_result;

    // prepare key
    cache_keys.clear();
    key_for_smooth_result.module = m_module_enum;
    key_for_smooth_result.module_enable = true;
    key_for_smooth_result.nvram_index = allresult->idxBase[EModuleDB_SW_TNR];
    cache_keys.push_back(key_for_smooth_result);
  }
  cache_info.modules_for_read.reset();
  cache_info.modules_for_write.reset();
  cache_info.cache_buffer_for_read[m_module_enum] = nullptr;
  cache_info.cache_buffer_for_write[m_module_enum] = nullptr;

  // search cache
  tuning_cache_mgr->searchCacheForRead(cache_keys, &(ctrl->system_info),
                                       &cache_info);

  void* addr = cache_info.cache_buffer_for_read[m_module_enum];
  bool cache_hit =
      (addr != NULL) && cache_info.modules_for_read.test(m_module_enum);

  return cache_hit;
}

template <class T>
int HwBlockTNR<T>::getNvram(TuningBuffer* tuning_buf,
                            v1::ITuningDataProvider* provider,
                            v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  const std::string& myName = BaseClass::getBlockName();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s", myName.c_str());

  const auto ver = provider->getVersion();
  if (v1::ITuningDataProvider::V0 != ver) {
    HAL_LLE1("TuningDataProvider version is unexpected (v1.%d)", ver);
    return -ENOTSUP;
  }
  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  // decide sub group ID
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();
  int ret = -1;
  // get Nvram TNR
  if (BaseClass::isEnable(ctrl)) {
    // cast to version based tuning data provider
    auto _provider = static_cast<TuningProviderType*>(provider);

    // fetch NVRAM data
    DBType db_data = {};
    if (searchSmoothResult(ctrl)) {
      void* addr = cache_info.cache_buffer_for_read[m_module_enum];
      if (addr != NULL) {
        if (m_verify_mode) {
          auto err = _provider->readData<GroupType, DBType>(&db_data, e_stage,
                                                            sub_gid, ctrl);
          int verify_ret = memcmp(&db_data, addr, sizeof(DBType));

          HAL_LLD1("%s smooth cache hit, verify result (%d)", myName.c_str(),
                   (verify_ret == 0));
        }

        memcpy(reinterpret_cast<void*>(&db_data), addr, sizeof(db_data));
      }
    } else {
      auto err = _provider->readData<GroupType, DBType>(&db_data, e_stage,
                                                        sub_gid, ctrl);
      void* addr = cache_info.cache_buffer_for_write[m_module_enum];
      if (addr != NULL)
        memcpy(addr, reinterpret_cast<void*>(&db_data), sizeof(db_data));
    }

    // calculate with tnr mgr
    RegType* p_regs = BaseClass::getRegisters(tuning_buf);
    auto pTnrMgr =
        TnrMgr::getInstance(BaseClass::getSensorIdx(), BaseClass::getUserId());

    {
      CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                                 "fwAlgocalculateTNR", 1000, 2000,
                                 "HalISP_TNR");
      if (ctrl->base_imgsys->mock_imgsys) {
        pTnrMgr->fwAlgocalculateTNR_mock(ctrl, db_data, *p_regs);
      } else {
        pTnrMgr->fwAlgocalculateTNR(ctrl, db_data, *p_regs);
      }
    }
    // set MV search range via isp_swmcnr_param
    ParamType* p_param = BaseClass::getParam(tuning_buf);
    isp_swmcnr_Param db_swmcnr;
    auto err = _provider->readData<IspGroupType_SWMCNR, isp_swmcnr_Param>(
        &db_swmcnr, e_stage, sub_gid, ctrl);
    p_param->mcnr_me_srch_rng_v = db_swmcnr.MCNR_ME_SRCH_RNG_V;
    p_param->mcnr_me_srch_rng_h = db_swmcnr.MCNR_ME_SRCH_RNG_H;
    p_param->me_srch_rng_zoom_crop_en = db_swmcnr.ME_SRCH_RNG_ZOOM_CROP_EN;
    p_param->ink_mode_enable = ctrl->base_imgsys->tnr_fw_config.bInkMode;
    p_param->tnr_frame_idx = ctrl->base_imgsys->tnr_fw_config.frameIndex;
    p_param->tnr_frame_total = 2;

    // set TNR param by reg value
    p_param->tnr_fus_ss_en = p_regs->TNR_TOP_CTRL.bits.TNR_FUS_SS_EN;
    p_param->tnr_fus_mode = p_regs->TNR_TOP_CTRL.bits.TNR_FUS_MODE;
    p_param->tnr_gf_en = p_regs->TNR_TEMPORAL.bits.TNR_GF_EN;
    p_param->tnr_ds_en = p_regs->TNR_TEMPORAL.bits.TNR_DS_EN;
    p_param->tnr_lc_en = p_regs->TNR_TEMPORAL.bits.TNR_LC_EN;
    p_param->tnr_ab_en = p_regs->TNR_TEMPORAL.bits.TNR_AB_EN;
    p_param->tnr_ra_en = p_regs->TNR_TEMPORAL.bits.TNR_RA_EN;
    p_param->tnr_aimp_mode = p_regs->TNR_AI_MP.bits.TNR_AIMP_MODE;
    p_param->tnr_upnr_img_y_bld = p_regs->TNR_UPNR.bits.TNR_UPNR_IMG_Y_BLD;
    p_param->tnr_upnr_img_c_bld = p_regs->TNR_UPNR.bits.TNR_UPNR_IMG_C_BLD;
    HAL_LLD2_IF(
        debug_flag,
        "tnr_param: MCNR_ME_SRCH_RNG_V(%d), "
        "MCNR_ME_SRCH_RNG_H(%d), ME_SRCH_RNG_ZOOM_CROP_EN(%d), "
        "frame_idx(%d), frame_total(%d), tnr_fus_ss_en(%d), tnr_fus_mode(%d), "
        "tnr_gf_en(%d), tnr_ds_en(%d), tnr_lc_en(%d), tnr_ab_en(%d), "
        "tnr_ra_en(%d), tnr_aimp_mode(%d), tnr_upnr_img_y_bld(%d), "
        "tnr_upnr_img_c_bld(%d), ink_mode_enable(%d)",
        p_param->mcnr_me_srch_rng_v, p_param->mcnr_me_srch_rng_h,
        p_param->me_srch_rng_zoom_crop_en, p_param->tnr_frame_idx,
        p_param->tnr_frame_total, p_param->tnr_fus_ss_en, p_param->tnr_fus_mode,
        p_param->tnr_gf_en, p_param->tnr_ds_en, p_param->tnr_lc_en,
        p_param->tnr_ab_en, p_param->tnr_ra_en, p_param->tnr_aimp_mode,
        p_param->tnr_upnr_img_y_bld, p_param->tnr_upnr_img_c_bld,
        p_param->ink_mode_enable);

    writeCtrl(tuning_buf, ctrl, reinterpret_cast<void*>(&db_data));
  }
  return 0;
}

template <class T>
int HwBlockTNR<T>::getNvramMulti(
    std::vector<mtk::isphal::TuningBuffer>& tuning_buf_list,
    mtk::isphal::v1::ITuningDataProvider* provider,
    std::vector<mtk::isphal::v1_0::IspBlockControl*>& ctrl_list) {
  bool debug_flag = BaseClass::getDebugFlag();
  HAL_LLD2_IF(debug_flag, "getNvramMulti");
  uint32_t batch_size = tuning_buf_list.size();
  for (uint32_t batch_index = 0; batch_index < batch_size; batch_index++) {
    getNvram(&tuning_buf_list[batch_index], provider, ctrl_list[batch_index]);
  }

  return 0;
}

template <class T>
int HwBlockTNR<T>::storeToLocal(TuningBuffer* tuning_buf,
                                const void* nvram_data,
                                const v1_0::IspBlockControl* ctrl,
                                int sub_module_idx) {
  return 0;
}

template <class T>
int HwBlockTNR<T>::apply(TuningBuffer* tuning_buf,
                         v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  const std::string& myName = BaseClass::getBlockName();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s", myName.c_str());

  RegType* p_regs = BaseClass::getRegisters(tuning_buf);
  ParamType* p_param = BaseClass::getParam(tuning_buf);

  // check if the function is customized enable or disable
  const bool is_enable = BaseClass::isEnable(ctrl);

  // set enable
  BaseClass::setTopEnable(is_enable, tuning_buf);

  return BaseClass::apply(tuning_buf, ctrl);
}

template <class T>
int HwBlockTNR<T>::applyMulti(
    std::vector<mtk::isphal::TuningBuffer>& tuning_buf_list,
    std::vector<mtk::isphal::v1_0::IspBlockControl*>& ctrl_list) {
  bool debug_flag = BaseClass::getDebugFlag();
  HAL_LLD2_IF(debug_flag, "applyMulti");
  uint32_t batch_size = tuning_buf_list.size();
  for (uint32_t batch_index = 0; batch_index < batch_size; batch_index++) {
    apply(&tuning_buf_list[batch_index], ctrl_list[batch_index]);
  }
  return 0;
}

// realize implementations
#if EN_TNR_D1
template class HwBlockTNR<img_tnr_d1>;
#endif

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
