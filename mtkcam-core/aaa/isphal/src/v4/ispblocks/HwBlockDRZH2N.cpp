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
#define LOG_TAG "HwBlockDRZH2N"
#include <ispblocks/HwBlockDRZH2N.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <isphal/utils/PropertyStrings.h>
#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY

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
}

template <class T>
int HwBlockDRZH2N<T>::decision(TuningBuffer* /* tuning_buf */,
                               v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  uint32_t myNameIdx = BaseClass::getBlockNameIdx();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s",
              BaseClass::getBlockName().c_str());

  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  // decide sub group ID
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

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

      if (is_enable_dbg)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      CAM_TOP_CONTROL_LOG_V4("DRZH2N_R1", "adb(%d)", !is_enable_dbg);
    }
  }

  // decistion p2 DRZH2N
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_D1) {
      // DRZH2N D1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bDRZH2N_D1;

      if (is_enable_dbg)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG_V4("DRZH2N_D1", "adb(%d)", !is_enable_dbg);
    }
    if (sub_gid == GroupType::SubGroupId_T1) {
      // DRZH2N T1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bDRZH2N_T1;

      if (is_enable_dbg)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG_V4("DRZH2N_T1", "adb(%d)", !is_enable_dbg);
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

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s",
              BaseClass::getBlockName().c_str());

  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  // decide sub group ID
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

  int ret = -1;

  // get Nvram DRZH2N
  if (BaseClass::isEnable(ctrl)) {
      // cast to version based tuning data provider
      auto _provider = static_cast<TuningProviderType*>(provider);
      DBType db_data = {};
      auto err = _provider->readData<GroupType, DBType>(&db_data, e_stage,
                                                        sub_gid, ctrl);
      ret = storeToLocal(tuning_buf, &db_data, ctrl);
  }
  return ret;
}

template <class T>
int HwBlockDRZH2N<T>::storeToLocal(TuningBuffer* tuning_buf,
                                   const void* db_data,
                                   const v1_0::IspBlockControl* ctrl,
                                   int /* sub_module_idx */) {
  if (db_data == NULL)
    return -1;
  // assign to the internal storage
  RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
  ParamType* p_param = BaseClass::getParam(tuning_buf, ctrl);
  const DBType* _db_data = static_cast<const DBType*>(db_data);
  // decide sub group ID
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();
  switch (sub_gid) {
    case IspGroupType_DRZH2N::SubGroupId_R1:
      {
        mtk_cam_uapi_meta_raw_stats_cfg* _p_reg_cam =
          (reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
            reinterpret_cast<uint32_t*>(tuning_buf->getData())));
#if EN_DRZH2N_R1
          // DRZH2N_R1
          _p_reg_cam->prot.drzh2n_r1.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_R1A_VERT_TBL_SEL;
          _p_reg_cam->prot.drzh2n_r1.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_R1A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_R2
          // DRZH2N_R2
          _p_reg_cam->prot.drzh2n_r2.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_R2A_VERT_TBL_SEL;
          _p_reg_cam->prot.drzh2n_r2.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_R2A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_R3
          // DRZH2N_R3
          _p_reg_cam->prot.drzh2n_r3.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_R3A_VERT_TBL_SEL;
          _p_reg_cam->prot.drzh2n_r3.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_R3A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_R4
          // DRZH2N_R4
          _p_reg_cam->prot.drzh2n_r4.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_R4A_VERT_TBL_SEL;
          _p_reg_cam->prot.drzh2n_r4.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_R4A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_R5
          // DRZH2N_R5
          _p_reg_cam->prot.drzh2n_r5.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_R5A_VERT_TBL_SEL;
          _p_reg_cam->prot.drzh2n_r5.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_R5A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_R6
          // DRZH2N_R6
          _p_reg_cam->prot.drzh2n_r6.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_R6A_VERT_TBL_SEL;
          _p_reg_cam->prot.drzh2n_r6.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_R6A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_R7
          // DRZH2N_R7
          _p_reg_cam->prot.drzh2n_r7.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_R7A_VERT_TBL_SEL;
          _p_reg_cam->prot.drzh2n_r7.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_R7A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_R8
          // DRZH2N_R8
          _p_reg_cam->prot.drzh2n_r8.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_R8A_VERT_TBL_SEL;
          _p_reg_cam->prot.drzh2n_r8.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_R8A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_O1
          // DRZH2N_O1
          _p_reg_cam->prot.drzh2n_o1.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_R8A_VERT_TBL_SEL;
          _p_reg_cam->prot.drzh2n_o1.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_R8A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_O2
          // DRZH2N_O2
          _p_reg_cam->prot.drzh2n_o2.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_R8A_VERT_TBL_SEL;
          _p_reg_cam->prot.drzh2n_o2.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_R8A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_O3
          // DRZH2N_O3
          _p_reg_cam->prot.drzh2n_o3.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_R8A_VERT_TBL_SEL;
          _p_reg_cam->prot.drzh2n_o3.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_R8A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_O4
          // DRZH2N_O4
          _p_reg_cam->prot.drzh2n_o4.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_R8A_VERT_TBL_SEL;
          _p_reg_cam->prot.drzh2n_o4.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_R8A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_O5
          // DRZH2N_O5
          _p_reg_cam->prot.drzh2n_o5.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_R8A_VERT_TBL_SEL;
          _p_reg_cam->prot.drzh2n_o5.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_R8A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_O6
          // DRZH2N_O6
          _p_reg_cam->prot.drzh2n_o6.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_R8A_VERT_TBL_SEL;
          _p_reg_cam->prot.drzh2n_o6.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_R8A_HORI_TBL_SEL;
#endif
      }
      break;
    case IspGroupType_DRZH2N::SubGroupId_T1:
          {
        mtk_img_uapi_meta_raw_stats_cfg* _p_reg_img =
          (reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
            reinterpret_cast<uint32_t*>(tuning_buf->getData())));
#if EN_DRZH2N_T1
          // DRZH2N_T1
          _p_reg_img->prot.drzh2n_t1.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_T1A_VERT_TBL_SEL;
          _p_reg_img->prot.drzh2n_t1.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_T1A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_T2
          // DRZH2N_T2
          _p_reg_img->prot.drzh2n_t2.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_T2A_VERT_TBL_SEL;
          _p_reg_img->prot.drzh2n_t2.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_T2A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_T3
          // DRZH2N_T3
          _p_reg_img->prot.drzh2n_t3.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_T3A_VERT_TBL_SEL;
          _p_reg_img->prot.drzh2n_t3.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_T3A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_T4
          // DRZH2N_T4
          _p_reg_img->prot.drzh2n_t4.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_T4A_VERT_TBL_SEL;
          _p_reg_img->prot.drzh2n_t4.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_T4A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_T5
          // DRZH2N_T5
          _p_reg_img->prot.drzh2n_t5.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_T5A_VERT_TBL_SEL;
          _p_reg_img->prot.drzh2n_t5.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_T5A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_T6
          // DRZH2N_T6
          _p_reg_img->prot.drzh2n_t6.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_T6A_VERT_TBL_SEL;
          _p_reg_img->prot.drzh2n_t6.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_T6A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_T7
          // DRZH2N_T7
          _p_reg_img->prot.drzh2n_t7.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_T7A_VERT_TBL_SEL;
          _p_reg_img->prot.drzh2n_t7.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_T7A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_T8
          // DRZH2N_T8
          _p_reg_img->prot.drzh2n_t8.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_T8A_VERT_TBL_SEL;
          _p_reg_img->prot.drzh2n_t8.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_T8A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_T9
          // DRZH2N_T9
          _p_reg_img->prot.drzh2n_t9.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_T9A_VERT_TBL_SEL;
          _p_reg_img->prot.drzh2n_t9.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_T9A_HORI_TBL_SEL;
#endif
          }
          break;
    case IspGroupType_DRZH2N::SubGroupId_D1:
      {
        mtk_img_uapi_meta_raw_stats_cfg* _p_reg_img =
          (reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
            reinterpret_cast<uint32_t*>(tuning_buf->getData())));

#if EN_DRZH2N_D1
          // DRZH2N_D1
          _p_reg_img->prot.drzh2n_d1.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_D1A_VERT_TBL_SEL;
          _p_reg_img->prot.drzh2n_d1.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_D1A_HORI_TBL_SEL;
#endif
#if EN_DRZH2N_D2
          // DRZH2N_D2
          _p_reg_img->prot.drzh2n_d2.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_D2A_VERT_TBL_SEL;
          _p_reg_img->prot.drzh2n_d2.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL =
            _db_data->DRZH2N_SW_D2A_HORI_TBL_SEL;
#endif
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

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s",
              BaseClass::getBlockName().c_str());


  // check if the function is customized enable or disable
  const bool is_enable = BaseClass::isEnable(ctrl);

  // set enable
  BaseClass::setTopEnable(is_enable, tuning_buf);

  return BaseClass::apply(tuning_buf, ctrl);
}

// realize implementations
template class HwBlockDRZH2N<cam_drzh2n>;
template class HwBlockDRZH2N<img_drzh2n_dip>;
template class HwBlockDRZH2N<img_drzh2n_traw>;

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
