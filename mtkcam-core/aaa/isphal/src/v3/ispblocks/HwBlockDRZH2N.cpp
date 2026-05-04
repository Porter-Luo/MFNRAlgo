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
#include <ispblocks/HwBlockDRZH2N.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <isphal/utils/PropertyStrings.h>
#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY

#define LOG_TAG "HwBlockDRZH2N"
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

#include <errno.h>  // EINVAL, ENOTSUP
#include <memory>
#include <string>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockDRZH2N<T>::HwBlockDRZH2N(
    const struct mtk::isphal::v1::constructHwBlock& config)
    : BaseClass(config, getSubGroupId()) {
  BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_DRZH2N);
}

template <class T>
int HwBlockDRZH2N<T>::decision(TuningBuffer* tuning_buf,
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

  const bool is_enable_profile = true;

  int32_t forceEnable =
      mtk::isphal::GET_PROP("vendor.debug.isp.drzh2n_force_enable", 0);

  if (forceEnable) {
    BaseClass::setEnable(ctrl, true);
    return 0;
  }

  // decistion p1 DRZH2N
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    if (sub_gid == GroupType::SubGroupId_R1) {
      // DRZH2N R1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bDRZH2N_R1;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      CAM_TOP_CONTROL_LOG("DRZH2N_R1", "adb(%d) profile(%d)", !is_enable_dbg,
                          is_enable_profile);
    }
    if (sub_gid == GroupType::SubGroupId_R2) {
      // DRZH2N R2

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bDRZH2N_R2;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      CAM_TOP_CONTROL_LOG("DRZH2N_R2", "adb(%d) profile(%d)", !is_enable_dbg,
                          is_enable_profile);
    }
    if (sub_gid == GroupType::SubGroupId_R3) {
      // DRZH2N R3

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bDRZH2N_R3;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      CAM_TOP_CONTROL_LOG("DRZH2N_R3", "adb(%d) profile(%d)", !is_enable_dbg,
                          is_enable_profile);
    }
    if (sub_gid == GroupType::SubGroupId_R4) {
      // DRZH2N R4

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bDRZH2N_R4;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      CAM_TOP_CONTROL_LOG("DRZH2N_R4", "adb(%d) profile(%d)", !is_enable_dbg,
                          is_enable_profile);
    }
    if (sub_gid == GroupType::SubGroupId_R5) {
      // DRZH2N R5

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bDRZH2N_R5;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      CAM_TOP_CONTROL_LOG("DRZH2N_R5", "adb(%d) profile(%d)", !is_enable_dbg,
                          is_enable_profile);
    }
    if (sub_gid == GroupType::SubGroupId_R6) {
      // DRZH2N R6

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bDRZH2N_R6;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      CAM_TOP_CONTROL_LOG("DRZH2N_R6", "adb(%d) profile(%d)", !is_enable_dbg,
                          is_enable_profile);
    }
    if (sub_gid == GroupType::SubGroupId_R7) {
      // DRZH2N R7

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bDRZH2N_R7;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      CAM_TOP_CONTROL_LOG("DRZH2N_R7", "adb(%d) profile(%d)", !is_enable_dbg,
                          is_enable_profile);
    }
    if (sub_gid == GroupType::SubGroupId_R8) {
      // DRZH2N R8

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bDRZH2N_R8;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      CAM_TOP_CONTROL_LOG("DRZH2N_R8", "adb(%d) profile(%d)", !is_enable_dbg,
                          is_enable_profile);
    }
    if (sub_gid == GroupType::SubGroupId_R11) {
      // DRZH2N R11

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bDRZH2N_R11;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      CAM_TOP_CONTROL_LOG("DRZH2N_R11", "adb(%d) profile(%d)", !is_enable_dbg,
                          is_enable_profile);
    }
    if (sub_gid == GroupType::SubGroupId_R12) {
      // DRZH2N R12

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bDRZH2N_R12;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      CAM_TOP_CONTROL_LOG("DRZH2N_R12", "adb(%d) profile(%d)", !is_enable_dbg,
                          is_enable_profile);
    }
  }

  // decistion p2 DRZH2N
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_D1) {
      // DRZH2N D1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bDRZH2N_D1;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG("DRZH2N_D1", "adb(%d) profile(%d)", !is_enable_dbg,
                          is_enable_profile);
    }
    if (sub_gid == GroupType::SubGroupId_D2) {
      // DRZH2N D2

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bDRZH2N_D2;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG("DRZH2N_D2", "adb(%d) profile(%d)", !is_enable_dbg,
                          is_enable_profile);
    }
    if (sub_gid == GroupType::SubGroupId_T1) {
      // DRZH2N T1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bDRZH2N_T1;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG("DRZH2N_T1", "adb(%d) profile(%d)", !is_enable_dbg,
                          is_enable_profile);
    }
    if (sub_gid == GroupType::SubGroupId_T2) {
      // DRZH2N T2

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bDRZH2N_T2;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG("DRZH2N_T2", "adb(%d) profile(%d)", !is_enable_dbg,
                          is_enable_profile);
    }
    if (sub_gid == GroupType::SubGroupId_T3) {
      // DRZH2N T3

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bDRZH2N_T3;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG("DRZH2N_T3", "adb(%d) profile(%d)", !is_enable_dbg,
                          is_enable_profile);
    }
    if (sub_gid == GroupType::SubGroupId_T4) {
      // DRZH2N T4

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bDRZH2N_T4;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG("DRZH2N_T4", "adb(%d) profile(%d)", !is_enable_dbg,
                          is_enable_profile);
    }
    if (sub_gid == GroupType::SubGroupId_T5) {
      // DRZH2N T5

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bDRZH2N_T5;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG("DRZH2N_T5", "adb(%d) profile(%d)", !is_enable_dbg,
                          is_enable_profile);
    }
    if (sub_gid == GroupType::SubGroupId_T6) {
      // DRZH2N T6

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bDRZH2N_T6;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG("DRZH2N_T6", "adb(%d) profile(%d)", !is_enable_dbg,
                          is_enable_profile);
    }
    if (sub_gid == GroupType::SubGroupId_T7) {
      // DRZH2N T7

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bDRZH2N_T7;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG("DRZH2N_T7", "adb(%d) profile(%d)", !is_enable_dbg,
                          is_enable_profile);
    }
    if (sub_gid == GroupType::SubGroupId_T8) {
      // DRZH2N T8

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bDRZH2N_T8;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG("DRZH2N_T8", "adb(%d) profile(%d)", !is_enable_dbg,
                          is_enable_profile);
    }
    if (sub_gid == GroupType::SubGroupId_T9) {
      // DRZH2N T9

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bDRZH2N_T9;

      if (is_enable_dbg || !is_enable_profile)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG("DRZH2N_T9", "adb(%d) profile(%d)", !is_enable_dbg,
                          is_enable_profile);
    }
  }

  ctrl->module_nvram_group[myNameIdx] = EModuleDB_SW_DRZH2N;

  return 0;
}

template <class T>
int HwBlockDRZH2N<T>::getNvram(TuningBuffer* tuning_buf,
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

  // get Nvram DRZH2N
  if (BaseClass::isEnable(ctrl)) {
    bool& tuning_valid =
      isBelongedToPass1() ? ctrl->drzh2n_camsys_tuning_valid
                          : ctrl->drzh2n_imgsys_tuning_valid;
    if (!tuning_valid) {
      // cast to version based tuning data provider
      auto _provider = static_cast<TuningProviderType*>(provider);

      DBType db_data = {};
      auto err = _provider->readData<GroupType, DBType>(&db_data, e_stage,
                                                        sub_gid, ctrl);

      ret = storeToLocal(tuning_buf, &db_data, ctrl);

      tuning_valid = true;
    }
  }

  return ret;
}

template <class T>
int HwBlockDRZH2N<T>::storeToLocal(TuningBuffer* tuning_buf,
                                   const void* db_data,
                                   const v1_0::IspBlockControl* ctrl,
                                   int sub_module_idx) {
  if (db_data == NULL)
    return -1;

  // assign to the internal storage
  RegType* p_regs = BaseClass::getRegisters(tuning_buf);
  ParamType* p_param = BaseClass::getParam(tuning_buf);
  const DBType* _db_data = static_cast<const DBType*>(db_data);

  // decide sub group ID
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

  switch (sub_gid) {
    case IspGroupType_DRZH2N::SubGroupId_R1:
    case IspGroupType_DRZH2N::SubGroupId_R2:
    case IspGroupType_DRZH2N::SubGroupId_R3:
    case IspGroupType_DRZH2N::SubGroupId_R4:
    case IspGroupType_DRZH2N::SubGroupId_R5:
    case IspGroupType_DRZH2N::SubGroupId_R6:
    case IspGroupType_DRZH2N::SubGroupId_R7:
    case IspGroupType_DRZH2N::SubGroupId_R8:
    case IspGroupType_DRZH2N::SubGroupId_R11:
    case IspGroupType_DRZH2N::SubGroupId_R12:
      {
        mtk_cam_uapi_meta_raw_stats_cfg* _p_reg_cam =
          (reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
            reinterpret_cast<uint32_t*>(tuning_buf->getData())));
        if (!ctrl->drzh2n_camsys_tuning_valid) {
          // DRZH2N_R1
#if EN_DRZH2N_R1
          _p_reg_cam->prot.drzh2n_r1_param.drzh2n_vert_tbl_sel =
            _db_data->DRZH2N_SW_R1A_VERT_TBL_SEL;
          _p_reg_cam->prot.drzh2n_r1_param.drzh2n_hori_tbl_sel =
            _db_data->DRZH2N_SW_R1A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_R2
          // DRZH2N_R2
          _p_reg_cam->prot.drzh2n_r2_param.drzh2n_vert_tbl_sel =
            _db_data->DRZH2N_SW_R2A_VERT_TBL_SEL;
          _p_reg_cam->prot.drzh2n_r2_param.drzh2n_hori_tbl_sel =
            _db_data->DRZH2N_SW_R2A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_R3
          // DRZH2N_R3
          _p_reg_cam->prot.drzh2n_r3_param.drzh2n_vert_tbl_sel =
            _db_data->DRZH2N_SW_R3A_VERT_TBL_SEL;
          _p_reg_cam->prot.drzh2n_r3_param.drzh2n_hori_tbl_sel =
            _db_data->DRZH2N_SW_R3A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_R4
          // DRZH2N_R4
          _p_reg_cam->prot.drzh2n_r4_param.drzh2n_vert_tbl_sel =
            _db_data->DRZH2N_SW_R4A_VERT_TBL_SEL;
          _p_reg_cam->prot.drzh2n_r4_param.drzh2n_hori_tbl_sel =
            _db_data->DRZH2N_SW_R4A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_R5
          // DRZH2N_R5
          _p_reg_cam->prot.drzh2n_r5_param.drzh2n_vert_tbl_sel =
            _db_data->DRZH2N_SW_R5A_VERT_TBL_SEL;
          _p_reg_cam->prot.drzh2n_r5_param.drzh2n_hori_tbl_sel =
            _db_data->DRZH2N_SW_R5A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_R6
          // DRZH2N_R6
          _p_reg_cam->prot.drzh2n_r6_param.drzh2n_vert_tbl_sel =
            _db_data->DRZH2N_SW_R6A_VERT_TBL_SEL;
          _p_reg_cam->prot.drzh2n_r6_param.drzh2n_hori_tbl_sel =
            _db_data->DRZH2N_SW_R6A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_R7
          // DRZH2N_R7
          _p_reg_cam->prot.drzh2n_r7_param.drzh2n_vert_tbl_sel =
            _db_data->DRZH2N_SW_R7A_VERT_TBL_SEL;
          _p_reg_cam->prot.drzh2n_r7_param.drzh2n_hori_tbl_sel =
            _db_data->DRZH2N_SW_R7A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_R8
          // DRZH2N_R8
          _p_reg_cam->prot.drzh2n_r8_param.drzh2n_vert_tbl_sel =
            _db_data->DRZH2N_SW_R8A_VERT_TBL_SEL;
          _p_reg_cam->prot.drzh2n_r8_param.drzh2n_hori_tbl_sel =
            _db_data->DRZH2N_SW_R8A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_R11
          // DRZH2N_R11
          _p_reg_cam->prot.drzh2n_r11_param.drzh2n_vert_tbl_sel =
            _db_data->DRZH2N_SW_R11A_VERT_TBL_SEL;
          _p_reg_cam->prot.drzh2n_r11_param.drzh2n_hori_tbl_sel =
            _db_data->DRZH2N_SW_R11A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_R12
          // DRZH2N_R12
          _p_reg_cam->prot.drzh2n_r12_param.drzh2n_vert_tbl_sel =
            _db_data->DRZH2N_SW_R12A_VERT_TBL_SEL;
          _p_reg_cam->prot.drzh2n_r12_param.drzh2n_hori_tbl_sel =
            _db_data->DRZH2N_SW_R12A_HORI_TBL_SEL;
#endif
        }
      }
      break;
    case IspGroupType_DRZH2N::SubGroupId_T1:
    case IspGroupType_DRZH2N::SubGroupId_T2:
    case IspGroupType_DRZH2N::SubGroupId_T3:
    case IspGroupType_DRZH2N::SubGroupId_T4:
    case IspGroupType_DRZH2N::SubGroupId_T5:
    case IspGroupType_DRZH2N::SubGroupId_T6:
    case IspGroupType_DRZH2N::SubGroupId_T7:
    case IspGroupType_DRZH2N::SubGroupId_T8:
    case IspGroupType_DRZH2N::SubGroupId_T9:
    case IspGroupType_DRZH2N::SubGroupId_D1:
    case IspGroupType_DRZH2N::SubGroupId_D2:
      {
        mtk_img_uapi_meta_raw_stats_cfg* _p_reg_img =
          (reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
            reinterpret_cast<uint32_t*>(tuning_buf->getData())));
        if (!ctrl->drzh2n_imgsys_tuning_valid) {
          // DRZH2N_T1
#if EN_DRZH2N_T1
          _p_reg_img->prot.drzh2n_t1_param.drzh2n_vert_tbl_sel =
            _db_data->DRZH2N_SW_T1A_VERT_TBL_SEL;
          _p_reg_img->prot.drzh2n_t1_param.drzh2n_hori_tbl_sel =
            _db_data->DRZH2N_SW_T1A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_T2
          // DRZH2N_T2
          _p_reg_img->prot.drzh2n_t2_param.drzh2n_vert_tbl_sel =
            _db_data->DRZH2N_SW_T2A_VERT_TBL_SEL;
          _p_reg_img->prot.drzh2n_t2_param.drzh2n_hori_tbl_sel =
            _db_data->DRZH2N_SW_T2A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_T3
          // DRZH2N_T3
          _p_reg_img->prot.drzh2n_t3_param.drzh2n_vert_tbl_sel =
            _db_data->DRZH2N_SW_T3A_VERT_TBL_SEL;
          _p_reg_img->prot.drzh2n_t3_param.drzh2n_hori_tbl_sel =
            _db_data->DRZH2N_SW_T3A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_T4
          // DRZH2N_T4
          _p_reg_img->prot.drzh2n_t4_param.drzh2n_vert_tbl_sel =
            _db_data->DRZH2N_SW_T4A_VERT_TBL_SEL;
          _p_reg_img->prot.drzh2n_t4_param.drzh2n_hori_tbl_sel =
            _db_data->DRZH2N_SW_T4A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_T5
          // DRZH2N_T5
          _p_reg_img->prot.drzh2n_t5_param.drzh2n_vert_tbl_sel =
            _db_data->DRZH2N_SW_T5A_VERT_TBL_SEL;
          _p_reg_img->prot.drzh2n_t5_param.drzh2n_hori_tbl_sel =
            _db_data->DRZH2N_SW_T5A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_T6
          // DRZH2N_T6
          _p_reg_img->prot.drzh2n_t6_param.drzh2n_vert_tbl_sel =
            _db_data->DRZH2N_SW_T6A_VERT_TBL_SEL;
          _p_reg_img->prot.drzh2n_t6_param.drzh2n_hori_tbl_sel =
            _db_data->DRZH2N_SW_T6A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_T7
          // DRZH2N_T7
          _p_reg_img->prot.drzh2n_t7_param.drzh2n_vert_tbl_sel =
            _db_data->DRZH2N_SW_T7A_VERT_TBL_SEL;
          _p_reg_img->prot.drzh2n_t7_param.drzh2n_hori_tbl_sel =
            _db_data->DRZH2N_SW_T7A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_T8
          // DRZH2N_T8
          _p_reg_img->prot.drzh2n_t8_param.drzh2n_vert_tbl_sel =
            _db_data->DRZH2N_SW_T8A_VERT_TBL_SEL;
          _p_reg_img->prot.drzh2n_t8_param.drzh2n_hori_tbl_sel =
            _db_data->DRZH2N_SW_T8A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_T9
          // DRZH2N_T9
          _p_reg_img->prot.drzh2n_t9_param.drzh2n_vert_tbl_sel =
            _db_data->DRZH2N_SW_T9A_VERT_TBL_SEL;
          _p_reg_img->prot.drzh2n_t9_param.drzh2n_hori_tbl_sel =
            _db_data->DRZH2N_SW_T9A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_D1
          // DRZH2N_D1
          _p_reg_img->prot.drzh2n_d1_param.drzh2n_vert_tbl_sel =
            _db_data->DRZH2N_SW_D1A_VERT_TBL_SEL;
          _p_reg_img->prot.drzh2n_d1_param.drzh2n_hori_tbl_sel =
            _db_data->DRZH2N_SW_D1A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_D2
          // DRZH2N_D2
          _p_reg_img->prot.drzh2n_d2_param.drzh2n_vert_tbl_sel =
            _db_data->DRZH2N_SW_D2A_VERT_TBL_SEL;
          _p_reg_img->prot.drzh2n_d2_param.drzh2n_hori_tbl_sel =
            _db_data->DRZH2N_SW_D2A_HORI_TBL_SEL;
#endif
        }
      }
      break;
    default:
      HAL_LLD1("[%s] undefined SubGroupId", __FUNCTION__);
      break;
  }

  return 0;
}

template <class T>
int HwBlockDRZH2N<T>::apply(TuningBuffer* tuning_buf,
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

  int32_t logEnable =
      mtk::isphal::GET_PROP("vendor.debug.isp.drzh2n_apply_log", 0);
  if (logEnable) {
    HAL_LLD1(
        "drzh2n_debug is_enable(%d) "
        "drzh2n_vert_tbl_sel(%d) "
        "drzh2n_hori_tbl_sel(%d) ",
        is_enable, p_param->drzh2n_vert_tbl_sel,
        p_param->drzh2n_hori_tbl_sel);
  }

  return BaseClass::apply(tuning_buf, ctrl);
}

// realize implementations
#if EN_DRZH2N_R1
template class HwBlockDRZH2N<cam_drzh2n_r1>;
#endif
#if EN_DRZH2N_R2
template class HwBlockDRZH2N<cam_drzh2n_r2>;
#endif
#if EN_DRZH2N_R3
template class HwBlockDRZH2N<cam_drzh2n_r3>;
#endif
#if EN_DRZH2N_R4
template class HwBlockDRZH2N<cam_drzh2n_r4>;
#endif
#if EN_DRZH2N_R5
template class HwBlockDRZH2N<cam_drzh2n_r5>;
#endif
#if EN_DRZH2N_R6
template class HwBlockDRZH2N<cam_drzh2n_r6>;
#endif
#if EN_DRZH2N_R7
template class HwBlockDRZH2N<cam_drzh2n_r7>;
#endif
#if EN_DRZH2N_R8
template class HwBlockDRZH2N<cam_drzh2n_r8>;
#endif
#if EN_DRZH2N_R11
template class HwBlockDRZH2N<cam_drzh2n_r11>;
#endif
#if EN_DRZH2N_R12
template class HwBlockDRZH2N<cam_drzh2n_r12>;
#endif
#if EN_DRZH2N_D1
template class HwBlockDRZH2N<img_drzh2n_d1>;
#endif
#if EN_DRZH2N_D2
template class HwBlockDRZH2N<img_drzh2n_d2>;
#endif
#if EN_DRZH2N_T1
template class HwBlockDRZH2N<img_drzh2n_t1>;
#endif
#if EN_DRZH2N_T2
template class HwBlockDRZH2N<img_drzh2n_t2>;
#endif
#if EN_DRZH2N_T3
template class HwBlockDRZH2N<img_drzh2n_t3>;
#endif
#if EN_DRZH2N_T4
template class HwBlockDRZH2N<img_drzh2n_t4>;
#endif
#if EN_DRZH2N_T5
template class HwBlockDRZH2N<img_drzh2n_t5>;
#endif
#if EN_DRZH2N_T6
template class HwBlockDRZH2N<img_drzh2n_t6>;
#endif
#if EN_DRZH2N_T7
template class HwBlockDRZH2N<img_drzh2n_t7>;
#endif
#if EN_DRZH2N_T8
template class HwBlockDRZH2N<img_drzh2n_t8>;
#endif
#if EN_DRZH2N_T9
template class HwBlockDRZH2N<img_drzh2n_t9>;
#endif

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
