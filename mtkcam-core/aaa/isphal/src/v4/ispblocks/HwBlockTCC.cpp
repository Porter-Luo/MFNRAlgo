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
#define LOG_TAG "HwBlockTCC"
#include <ispblocks/HwBlockTCC.h>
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
HwBlockTCC<T>::HwBlockTCC(
    const struct mtk::isphal::v1::constructHwBlock& config)
    : BaseClass(config, getSubGroupId()) {
  BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_TCC);
}

template <class T>
int HwBlockTCC<T>::decision(TuningBuffer* /* tuning_buf */,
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

  int32_t forceEnable =
      mtk::isphal::GET_PROP("vendor.debug.isp.tcc_force_enable", 0);

  if (forceEnable) {
    BaseClass::setEnable(ctrl, true);
    return 0;
  }

  // decistion p2 TCC
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_P1A) {
      // TCC P1A

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bTCC_P1A;
      const bool active_tcc = ctrl->all_pq_info.port_info[0].active_tcc;
      const bool info_valid = ctrl->all_pq_info.port_info[0].is_valid;
      const bool standard_enable = ctrl->base->standard_enable;

      if (is_enable_dbg || !active_tcc || !info_valid || !standard_enable)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG_V4(
          "TCC_P1A",
          "adb(%d) active_tcc(%d) info_valid(%d) standard_enable(%d)",
          !is_enable_dbg, active_tcc, info_valid, standard_enable);
    }
    if (sub_gid == GroupType::SubGroupId_P1B) {
      // TCC P1B

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bTCC_P1B;
      const bool active_tcc = ctrl->all_pq_info.port_info[1].active_tcc;
      const bool info_valid = ctrl->all_pq_info.port_info[1].is_valid;
      const bool standard_enable = ctrl->base->standard_enable;

      if (is_enable_dbg || !active_tcc || !info_valid || !standard_enable)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);

      IMG_TOP_CONTROL_LOG_V4(
          "TCC_P1B",
          "adb(%d) active_tcc(%d) info_valid(%d) standard_enable(%d)",
          !is_enable_dbg, active_tcc, info_valid, standard_enable);
    }
  }

  return 0;
}

template <class T>
int HwBlockTCC<T>::getNvram(TuningBuffer* tuning_buf,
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

  // get Nvram TCC
  if (BaseClass::isEnable(ctrl)) {
    if (ctrl->base->ggm_info.is_tcc_en) {
      RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
      memcpy(&(p_regs->TCC_LUT_0), &(ctrl->base->ggm_info.tcc_lut),
             sizeof(ctrl->base->ggm_info.tcc_lut));
      p_regs->TCC_LUT_END.bits.TCC_LUT_END_VAR =
        ctrl->base->ggm_info.tcc_lut_end_var;
    } else {
      // cast to version based tuning data provider
      auto _provider = static_cast<TuningProviderType*>(provider);

      DBType db_data = {};
      auto err = _provider->readData<GroupType, DBType>(&db_data, e_stage,
                                                        sub_gid, ctrl);

      ret = storeToLocal(tuning_buf, &db_data, ctrl);
    }
  }

  return ret;
}

template <class T>
int HwBlockTCC<T>::storeToLocal(TuningBuffer* tuning_buf,
                                const void* db_data,
                                const v1_0::IspBlockControl* ctrl,
                                int /* sub_module_idx */) {
  if (db_data == NULL)
    return -1;

  // assign to the internal storage
  RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
  ParamType* p_param = BaseClass::getParam(tuning_buf, ctrl);
  const DBType* _db_data = static_cast<const DBType*>(db_data);

  SET_REG_FROM_DB_PTR(TCC_LUT_0, _db_data, TCC_LUT_1);
  SET_REG_FROM_DB_PTR(TCC_LUT_1, _db_data, TCC_LUT_2);
  SET_REG_FROM_DB_PTR(TCC_LUT_2, _db_data, TCC_LUT_3);
  SET_REG_FROM_DB_PTR(TCC_LUT_3, _db_data, TCC_LUT_4);
  SET_REG_FROM_DB_PTR(TCC_LUT_4, _db_data, TCC_LUT_5);
  SET_REG_FROM_DB_PTR(TCC_LUT_5, _db_data, TCC_LUT_6);
  SET_REG_FROM_DB_PTR(TCC_LUT_6, _db_data, TCC_LUT_7);
  SET_REG_FROM_DB_PTR(TCC_LUT_7, _db_data, TCC_LUT_8);
  SET_REG_FROM_DB_PTR(TCC_LUT_8, _db_data, TCC_LUT_9);
  SET_REG_FROM_DB_PTR(TCC_LUT_9, _db_data, TCC_LUT_10);
  SET_REG_FROM_DB_PTR(TCC_LUT_10, _db_data, TCC_LUT_11);
  SET_REG_FROM_DB_PTR(TCC_LUT_11, _db_data, TCC_LUT_12);
  SET_REG_FROM_DB_PTR(TCC_LUT_12, _db_data, TCC_LUT_13);
  SET_REG_FROM_DB_PTR(TCC_LUT_13, _db_data, TCC_LUT_14);
  SET_REG_FROM_DB_PTR(TCC_LUT_14, _db_data, TCC_LUT_15);
  SET_REG_FROM_DB_PTR(TCC_LUT_15, _db_data, TCC_LUT_16);
  SET_REG_FROM_DB_PTR(TCC_LUT_16, _db_data, TCC_LUT_17);
  SET_REG_FROM_DB_PTR(TCC_LUT_17, _db_data, TCC_LUT_18);
  SET_REG_FROM_DB_PTR(TCC_LUT_18, _db_data, TCC_LUT_19);
  SET_REG_FROM_DB_PTR(TCC_LUT_19, _db_data, TCC_LUT_20);
  SET_REG_FROM_DB_PTR(TCC_LUT_20, _db_data, TCC_LUT_21);
  SET_REG_FROM_DB_PTR(TCC_LUT_21, _db_data, TCC_LUT_22);
  SET_REG_FROM_DB_PTR(TCC_LUT_22, _db_data, TCC_LUT_23);
  SET_REG_FROM_DB_PTR(TCC_LUT_23, _db_data, TCC_LUT_24);
  SET_REG_FROM_DB_PTR(TCC_LUT_24, _db_data, TCC_LUT_25);
  SET_REG_FROM_DB_PTR(TCC_LUT_25, _db_data, TCC_LUT_26);
  SET_REG_FROM_DB_PTR(TCC_LUT_26, _db_data, TCC_LUT_27);
  SET_REG_FROM_DB_PTR(TCC_LUT_27, _db_data, TCC_LUT_28);
  SET_REG_FROM_DB_PTR(TCC_LUT_28, _db_data, TCC_LUT_29);
  SET_REG_FROM_DB_PTR(TCC_LUT_29, _db_data, TCC_LUT_30);
  SET_REG_FROM_DB_PTR(TCC_LUT_30, _db_data, TCC_LUT_31);
  SET_REG_FROM_DB_PTR(TCC_LUT_31, _db_data, TCC_LUT_32);
  SET_REG_FROM_DB_PTR(TCC_LUT_32, _db_data, TCC_LUT_33);
  SET_REG_FROM_DB_PTR(TCC_LUT_33, _db_data, TCC_LUT_34);
  SET_REG_FROM_DB_PTR(TCC_LUT_34, _db_data, TCC_LUT_35);
  SET_REG_FROM_DB_PTR(TCC_LUT_35, _db_data, TCC_LUT_36);
  SET_REG_FROM_DB_PTR(TCC_LUT_36, _db_data, TCC_LUT_37);
  SET_REG_FROM_DB_PTR(TCC_LUT_37, _db_data, TCC_LUT_38);
  SET_REG_FROM_DB_PTR(TCC_LUT_38, _db_data, TCC_LUT_39);
  SET_REG_FROM_DB_PTR(TCC_LUT_39, _db_data, TCC_LUT_40);
  SET_REG_FROM_DB_PTR(TCC_LUT_40, _db_data, TCC_LUT_41);
  SET_REG_FROM_DB_PTR(TCC_LUT_41, _db_data, TCC_LUT_42);
  SET_REG_FROM_DB_PTR(TCC_LUT_42, _db_data, TCC_LUT_43);
  SET_REG_FROM_DB_PTR(TCC_LUT_43, _db_data, TCC_LUT_44);
  SET_REG_FROM_DB_PTR(TCC_LUT_44, _db_data, TCC_LUT_45);
  SET_REG_FROM_DB_PTR(TCC_LUT_45, _db_data, TCC_LUT_46);
  SET_REG_FROM_DB_PTR(TCC_LUT_46, _db_data, TCC_LUT_47);
  SET_REG_FROM_DB_PTR(TCC_LUT_47, _db_data, TCC_LUT_48);
  SET_REG_FROM_DB_PTR(TCC_LUT_48, _db_data, TCC_LUT_49);
  SET_REG_FROM_DB_PTR(TCC_LUT_49, _db_data, TCC_LUT_50);
  SET_REG_FROM_DB_PTR(TCC_LUT_50, _db_data, TCC_LUT_51);
  SET_REG_FROM_DB_PTR(TCC_LUT_51, _db_data, TCC_LUT_52);
  SET_REG_FROM_DB_PTR(TCC_LUT_52, _db_data, TCC_LUT_53);
  SET_REG_FROM_DB_PTR(TCC_LUT_53, _db_data, TCC_LUT_54);
  SET_REG_FROM_DB_PTR(TCC_LUT_54, _db_data, TCC_LUT_55);
  SET_REG_FROM_DB_PTR(TCC_LUT_55, _db_data, TCC_LUT_56);
  SET_REG_FROM_DB_PTR(TCC_LUT_56, _db_data, TCC_LUT_57);
  SET_REG_FROM_DB_PTR(TCC_LUT_57, _db_data, TCC_LUT_58);
  SET_REG_FROM_DB_PTR(TCC_LUT_58, _db_data, TCC_LUT_59);
  SET_REG_FROM_DB_PTR(TCC_LUT_59, _db_data, TCC_LUT_60);
  SET_REG_FROM_DB_PTR(TCC_LUT_60, _db_data, TCC_LUT_61);
  SET_REG_FROM_DB_PTR(TCC_LUT_61, _db_data, TCC_LUT_62);
  SET_REG_FROM_DB_PTR(TCC_LUT_62, _db_data, TCC_LUT_63);
  SET_REG_FROM_DB_PTR(TCC_LUT_63, _db_data, TCC_LUT_64);
  SET_REG_FROM_DB_PTR(TCC_LUT_64, _db_data, TCC_LUT_65);
  SET_REG_FROM_DB_PTR(TCC_LUT_65, _db_data, TCC_LUT_66);
  SET_REG_FROM_DB_PTR(TCC_LUT_66, _db_data, TCC_LUT_67);
  SET_REG_FROM_DB_PTR(TCC_LUT_67, _db_data, TCC_LUT_68);
  SET_REG_FROM_DB_PTR(TCC_LUT_68, _db_data, TCC_LUT_69);
  SET_REG_FROM_DB_PTR(TCC_LUT_69, _db_data, TCC_LUT_70);
  SET_REG_FROM_DB_PTR(TCC_LUT_70, _db_data, TCC_LUT_71);
  SET_REG_FROM_DB_PTR(TCC_LUT_71, _db_data, TCC_LUT_72);
  SET_REG_FROM_DB_PTR(TCC_LUT_72, _db_data, TCC_LUT_73);
  SET_REG_FROM_DB_PTR(TCC_LUT_73, _db_data, TCC_LUT_74);
  SET_REG_FROM_DB_PTR(TCC_LUT_74, _db_data, TCC_LUT_75);
  SET_REG_FROM_DB_PTR(TCC_LUT_75, _db_data, TCC_LUT_76);
  SET_REG_FROM_DB_PTR(TCC_LUT_76, _db_data, TCC_LUT_77);
  SET_REG_FROM_DB_PTR(TCC_LUT_77, _db_data, TCC_LUT_78);
  SET_REG_FROM_DB_PTR(TCC_LUT_78, _db_data, TCC_LUT_79);
  SET_REG_FROM_DB_PTR(TCC_LUT_79, _db_data, TCC_LUT_80);
  SET_REG_FROM_DB_PTR(TCC_LUT_80, _db_data, TCC_LUT_81);
  SET_REG_FROM_DB_PTR(TCC_LUT_81, _db_data, TCC_LUT_82);
  SET_REG_FROM_DB_PTR(TCC_LUT_82, _db_data, TCC_LUT_83);
  SET_REG_FROM_DB_PTR(TCC_LUT_83, _db_data, TCC_LUT_84);
  SET_REG_FROM_DB_PTR(TCC_LUT_84, _db_data, TCC_LUT_85);
  SET_REG_FROM_DB_PTR(TCC_LUT_85, _db_data, TCC_LUT_86);
  SET_REG_FROM_DB_PTR(TCC_LUT_86, _db_data, TCC_LUT_87);
  SET_REG_FROM_DB_PTR(TCC_LUT_87, _db_data, TCC_LUT_88);
  SET_REG_FROM_DB_PTR(TCC_LUT_88, _db_data, TCC_LUT_89);
  SET_REG_FROM_DB_PTR(TCC_LUT_89, _db_data, TCC_LUT_90);
  SET_REG_FROM_DB_PTR(TCC_LUT_90, _db_data, TCC_LUT_91);
  SET_REG_FROM_DB_PTR(TCC_LUT_91, _db_data, TCC_LUT_92);
  SET_REG_FROM_DB_PTR(TCC_LUT_92, _db_data, TCC_LUT_93);
  SET_REG_FROM_DB_PTR(TCC_LUT_93, _db_data, TCC_LUT_94);
  SET_REG_FROM_DB_PTR(TCC_LUT_94, _db_data, TCC_LUT_95);
  SET_REG_FROM_DB_PTR(TCC_LUT_95, _db_data, TCC_LUT_96);
  SET_REG_FROM_DB_PTR(TCC_LUT_96, _db_data, TCC_LUT_97);
  SET_REG_FROM_DB_PTR(TCC_LUT_97, _db_data, TCC_LUT_98);
  SET_REG_FROM_DB_PTR(TCC_LUT_98, _db_data, TCC_LUT_99);
  SET_REG_FROM_DB_PTR(TCC_LUT_99, _db_data, TCC_LUT_100);
  SET_REG_FROM_DB_PTR(TCC_LUT_100, _db_data, TCC_LUT_101);
  SET_REG_FROM_DB_PTR(TCC_LUT_101, _db_data, TCC_LUT_102);
  SET_REG_FROM_DB_PTR(TCC_LUT_102, _db_data, TCC_LUT_103);
  SET_REG_FROM_DB_PTR(TCC_LUT_103, _db_data, TCC_LUT_104);
  SET_REG_FROM_DB_PTR(TCC_LUT_104, _db_data, TCC_LUT_105);
  SET_REG_FROM_DB_PTR(TCC_LUT_105, _db_data, TCC_LUT_106);
  SET_REG_FROM_DB_PTR(TCC_LUT_106, _db_data, TCC_LUT_107);
  SET_REG_FROM_DB_PTR(TCC_LUT_107, _db_data, TCC_LUT_108);
  SET_REG_FROM_DB_PTR(TCC_LUT_108, _db_data, TCC_LUT_109);
  SET_REG_FROM_DB_PTR(TCC_LUT_109, _db_data, TCC_LUT_110);
  SET_REG_FROM_DB_PTR(TCC_LUT_110, _db_data, TCC_LUT_111);
  SET_REG_FROM_DB_PTR(TCC_LUT_111, _db_data, TCC_LUT_112);
  SET_REG_FROM_DB_PTR(TCC_LUT_112, _db_data, TCC_LUT_113);
  SET_REG_FROM_DB_PTR(TCC_LUT_113, _db_data, TCC_LUT_114);
  SET_REG_FROM_DB_PTR(TCC_LUT_114, _db_data, TCC_LUT_115);
  SET_REG_FROM_DB_PTR(TCC_LUT_115, _db_data, TCC_LUT_116);
  SET_REG_FROM_DB_PTR(TCC_LUT_116, _db_data, TCC_LUT_117);
  SET_REG_FROM_DB_PTR(TCC_LUT_117, _db_data, TCC_LUT_118);
  SET_REG_FROM_DB_PTR(TCC_LUT_118, _db_data, TCC_LUT_119);
  SET_REG_FROM_DB_PTR(TCC_LUT_119, _db_data, TCC_LUT_120);
  SET_REG_FROM_DB_PTR(TCC_LUT_120, _db_data, TCC_LUT_121);
  SET_REG_FROM_DB_PTR(TCC_LUT_121, _db_data, TCC_LUT_122);
  SET_REG_FROM_DB_PTR(TCC_LUT_122, _db_data, TCC_LUT_123);
  SET_REG_FROM_DB_PTR(TCC_LUT_123, _db_data, TCC_LUT_124);
  SET_REG_FROM_DB_PTR(TCC_LUT_124, _db_data, TCC_LUT_125);
  SET_REG_FROM_DB_PTR(TCC_LUT_125, _db_data, TCC_LUT_126);
  SET_REG_FROM_DB_PTR(TCC_LUT_126, _db_data, TCC_LUT_127);
  SET_REG_FROM_DB_PTR(TCC_LUT_127, _db_data, TCC_LUT_128);
  SET_REG_FROM_DB_PTR(TCC_LUT_128, _db_data, TCC_LUT_129);
  SET_REG_FROM_DB_PTR(TCC_LUT_129, _db_data, TCC_LUT_130);
  SET_REG_FROM_DB_PTR(TCC_LUT_130, _db_data, TCC_LUT_131);
  SET_REG_FROM_DB_PTR(TCC_LUT_131, _db_data, TCC_LUT_132);
  SET_REG_FROM_DB_PTR(TCC_LUT_132, _db_data, TCC_LUT_133);
  SET_REG_FROM_DB_PTR(TCC_LUT_133, _db_data, TCC_LUT_134);
  SET_REG_FROM_DB_PTR(TCC_LUT_134, _db_data, TCC_LUT_135);
  SET_REG_FROM_DB_PTR(TCC_LUT_135, _db_data, TCC_LUT_136);
  SET_REG_FROM_DB_PTR(TCC_LUT_136, _db_data, TCC_LUT_137);
  SET_REG_FROM_DB_PTR(TCC_LUT_137, _db_data, TCC_LUT_138);
  SET_REG_FROM_DB_PTR(TCC_LUT_138, _db_data, TCC_LUT_139);
  SET_REG_FROM_DB_PTR(TCC_LUT_139, _db_data, TCC_LUT_140);
  SET_REG_FROM_DB_PTR(TCC_LUT_140, _db_data, TCC_LUT_141);
  SET_REG_FROM_DB_PTR(TCC_LUT_141, _db_data, TCC_LUT_142);
  SET_REG_FROM_DB_PTR(TCC_LUT_142, _db_data, TCC_LUT_143);
  SET_REG_FROM_DB_PTR(TCC_LUT_143, _db_data, TCC_LUT_144);
  SET_REG_FROM_DB_PTR(TCC_LUT_144, _db_data, TCC_LUT_145);
  SET_REG_FROM_DB_PTR(TCC_LUT_145, _db_data, TCC_LUT_146);
  SET_REG_FROM_DB_PTR(TCC_LUT_146, _db_data, TCC_LUT_147);
  SET_REG_FROM_DB_PTR(TCC_LUT_147, _db_data, TCC_LUT_148);
  SET_REG_FROM_DB_PTR(TCC_LUT_148, _db_data, TCC_LUT_149);
  SET_REG_FROM_DB_PTR(TCC_LUT_149, _db_data, TCC_LUT_150);
  SET_REG_FROM_DB_PTR(TCC_LUT_150, _db_data, TCC_LUT_151);
  SET_REG_FROM_DB_PTR(TCC_LUT_151, _db_data, TCC_LUT_152);
  SET_REG_FROM_DB_PTR(TCC_LUT_152, _db_data, TCC_LUT_153);
  SET_REG_FROM_DB_PTR(TCC_LUT_153, _db_data, TCC_LUT_154);
  SET_REG_FROM_DB_PTR(TCC_LUT_154, _db_data, TCC_LUT_155);
  SET_REG_FROM_DB_PTR(TCC_LUT_155, _db_data, TCC_LUT_156);
  SET_REG_FROM_DB_PTR(TCC_LUT_156, _db_data, TCC_LUT_157);
  SET_REG_FROM_DB_PTR(TCC_LUT_157, _db_data, TCC_LUT_158);
  SET_REG_FROM_DB_PTR(TCC_LUT_158, _db_data, TCC_LUT_159);
  SET_REG_FROM_DB_PTR(TCC_LUT_159, _db_data, TCC_LUT_160);
  SET_REG_FROM_DB_PTR(TCC_LUT_160, _db_data, TCC_LUT_161);
  SET_REG_FROM_DB_PTR(TCC_LUT_161, _db_data, TCC_LUT_162);
  SET_REG_FROM_DB_PTR(TCC_LUT_162, _db_data, TCC_LUT_163);
  SET_REG_FROM_DB_PTR(TCC_LUT_163, _db_data, TCC_LUT_164);
  SET_REG_FROM_DB_PTR(TCC_LUT_164, _db_data, TCC_LUT_165);
  SET_REG_FROM_DB_PTR(TCC_LUT_165, _db_data, TCC_LUT_166);
  SET_REG_FROM_DB_PTR(TCC_LUT_166, _db_data, TCC_LUT_167);
  SET_REG_FROM_DB_PTR(TCC_LUT_167, _db_data, TCC_LUT_168);
  SET_REG_FROM_DB_PTR(TCC_LUT_168, _db_data, TCC_LUT_169);
  SET_REG_FROM_DB_PTR(TCC_LUT_169, _db_data, TCC_LUT_170);
  SET_REG_FROM_DB_PTR(TCC_LUT_170, _db_data, TCC_LUT_171);
  SET_REG_FROM_DB_PTR(TCC_LUT_171, _db_data, TCC_LUT_172);
  SET_REG_FROM_DB_PTR(TCC_LUT_172, _db_data, TCC_LUT_173);
  SET_REG_FROM_DB_PTR(TCC_LUT_173, _db_data, TCC_LUT_174);
  SET_REG_FROM_DB_PTR(TCC_LUT_174, _db_data, TCC_LUT_175);
  SET_REG_FROM_DB_PTR(TCC_LUT_175, _db_data, TCC_LUT_176);
  SET_REG_FROM_DB_PTR(TCC_LUT_176, _db_data, TCC_LUT_177);
  SET_REG_FROM_DB_PTR(TCC_LUT_177, _db_data, TCC_LUT_178);
  SET_REG_FROM_DB_PTR(TCC_LUT_178, _db_data, TCC_LUT_179);
  SET_REG_FROM_DB_PTR(TCC_LUT_179, _db_data, TCC_LUT_180);
  SET_REG_FROM_DB_PTR(TCC_LUT_180, _db_data, TCC_LUT_181);
  SET_REG_FROM_DB_PTR(TCC_LUT_181, _db_data, TCC_LUT_182);
  SET_REG_FROM_DB_PTR(TCC_LUT_182, _db_data, TCC_LUT_183);
  SET_REG_FROM_DB_PTR(TCC_LUT_183, _db_data, TCC_LUT_184);
  SET_REG_FROM_DB_PTR(TCC_LUT_184, _db_data, TCC_LUT_185);
  SET_REG_FROM_DB_PTR(TCC_LUT_185, _db_data, TCC_LUT_186);
  SET_REG_FROM_DB_PTR(TCC_LUT_186, _db_data, TCC_LUT_187);
  SET_REG_FROM_DB_PTR(TCC_LUT_187, _db_data, TCC_LUT_188);
  SET_REG_FROM_DB_PTR(TCC_LUT_188, _db_data, TCC_LUT_189);
  SET_REG_FROM_DB_PTR(TCC_LUT_189, _db_data, TCC_LUT_190);
  SET_REG_FROM_DB_PTR(TCC_LUT_190, _db_data, TCC_LUT_191);
  SET_REG_FROM_DB_PTR(TCC_LUT_191, _db_data, TCC_LUT_192);
  SET_REG_FROM_DB_PTR(TCC_LUT_192, _db_data, TCC_LUT_193);
  SET_REG_FROM_DB_PTR(TCC_LUT_193, _db_data, TCC_LUT_194);
  SET_REG_FROM_DB_PTR(TCC_LUT_194, _db_data, TCC_LUT_195);
  SET_REG_FROM_DB_PTR(TCC_LUT_195, _db_data, TCC_LUT_196);
  SET_REG_FROM_DB_PTR(TCC_LUT_196, _db_data, TCC_LUT_197);
  SET_REG_FROM_DB_PTR(TCC_LUT_197, _db_data, TCC_LUT_198);
  SET_REG_FROM_DB_PTR(TCC_LUT_198, _db_data, TCC_LUT_199);
  SET_REG_FROM_DB_PTR(TCC_LUT_199, _db_data, TCC_LUT_200);
  SET_REG_FROM_DB_PTR(TCC_LUT_200, _db_data, TCC_LUT_201);
  SET_REG_FROM_DB_PTR(TCC_LUT_201, _db_data, TCC_LUT_202);
  SET_REG_FROM_DB_PTR(TCC_LUT_202, _db_data, TCC_LUT_203);
  SET_REG_FROM_DB_PTR(TCC_LUT_203, _db_data, TCC_LUT_204);
  SET_REG_FROM_DB_PTR(TCC_LUT_204, _db_data, TCC_LUT_205);
  SET_REG_FROM_DB_PTR(TCC_LUT_205, _db_data, TCC_LUT_206);
  SET_REG_FROM_DB_PTR(TCC_LUT_206, _db_data, TCC_LUT_207);
  SET_REG_FROM_DB_PTR(TCC_LUT_207, _db_data, TCC_LUT_208);
  SET_REG_FROM_DB_PTR(TCC_LUT_208, _db_data, TCC_LUT_209);
  SET_REG_FROM_DB_PTR(TCC_LUT_209, _db_data, TCC_LUT_210);
  SET_REG_FROM_DB_PTR(TCC_LUT_210, _db_data, TCC_LUT_211);
  SET_REG_FROM_DB_PTR(TCC_LUT_211, _db_data, TCC_LUT_212);
  SET_REG_FROM_DB_PTR(TCC_LUT_212, _db_data, TCC_LUT_213);
  SET_REG_FROM_DB_PTR(TCC_LUT_213, _db_data, TCC_LUT_214);
  SET_REG_FROM_DB_PTR(TCC_LUT_214, _db_data, TCC_LUT_215);
  SET_REG_FROM_DB_PTR(TCC_LUT_215, _db_data, TCC_LUT_216);
  SET_REG_FROM_DB_PTR(TCC_LUT_216, _db_data, TCC_LUT_217);
  SET_REG_FROM_DB_PTR(TCC_LUT_217, _db_data, TCC_LUT_218);
  SET_REG_FROM_DB_PTR(TCC_LUT_218, _db_data, TCC_LUT_219);
  SET_REG_FROM_DB_PTR(TCC_LUT_219, _db_data, TCC_LUT_220);
  SET_REG_FROM_DB_PTR(TCC_LUT_220, _db_data, TCC_LUT_221);
  SET_REG_FROM_DB_PTR(TCC_LUT_221, _db_data, TCC_LUT_222);
  SET_REG_FROM_DB_PTR(TCC_LUT_222, _db_data, TCC_LUT_223);
  SET_REG_FROM_DB_PTR(TCC_LUT_223, _db_data, TCC_LUT_224);
  SET_REG_FROM_DB_PTR(TCC_LUT_224, _db_data, TCC_LUT_225);
  SET_REG_FROM_DB_PTR(TCC_LUT_225, _db_data, TCC_LUT_226);
  SET_REG_FROM_DB_PTR(TCC_LUT_226, _db_data, TCC_LUT_227);
  SET_REG_FROM_DB_PTR(TCC_LUT_227, _db_data, TCC_LUT_228);
  SET_REG_FROM_DB_PTR(TCC_LUT_228, _db_data, TCC_LUT_229);
  SET_REG_FROM_DB_PTR(TCC_LUT_229, _db_data, TCC_LUT_230);
  SET_REG_FROM_DB_PTR(TCC_LUT_230, _db_data, TCC_LUT_231);
  SET_REG_FROM_DB_PTR(TCC_LUT_231, _db_data, TCC_LUT_232);
  SET_REG_FROM_DB_PTR(TCC_LUT_232, _db_data, TCC_LUT_233);
  SET_REG_FROM_DB_PTR(TCC_LUT_233, _db_data, TCC_LUT_234);
  SET_REG_FROM_DB_PTR(TCC_LUT_234, _db_data, TCC_LUT_235);
  SET_REG_FROM_DB_PTR(TCC_LUT_235, _db_data, TCC_LUT_236);
  SET_REG_FROM_DB_PTR(TCC_LUT_236, _db_data, TCC_LUT_237);
  SET_REG_FROM_DB_PTR(TCC_LUT_237, _db_data, TCC_LUT_238);
  SET_REG_FROM_DB_PTR(TCC_LUT_238, _db_data, TCC_LUT_239);
  SET_REG_FROM_DB_PTR(TCC_LUT_239, _db_data, TCC_LUT_240);
  SET_REG_FROM_DB_PTR(TCC_LUT_240, _db_data, TCC_LUT_241);
  SET_REG_FROM_DB_PTR(TCC_LUT_241, _db_data, TCC_LUT_242);
  SET_REG_FROM_DB_PTR(TCC_LUT_242, _db_data, TCC_LUT_243);
  SET_REG_FROM_DB_PTR(TCC_LUT_243, _db_data, TCC_LUT_244);
  SET_REG_FROM_DB_PTR(TCC_LUT_244, _db_data, TCC_LUT_245);
  SET_REG_FROM_DB_PTR(TCC_LUT_245, _db_data, TCC_LUT_246);
  SET_REG_FROM_DB_PTR(TCC_LUT_246, _db_data, TCC_LUT_247);
  SET_REG_FROM_DB_PTR(TCC_LUT_247, _db_data, TCC_LUT_248);
  SET_REG_FROM_DB_PTR(TCC_LUT_248, _db_data, TCC_LUT_249);
  SET_REG_FROM_DB_PTR(TCC_LUT_249, _db_data, TCC_LUT_250);
  SET_REG_FROM_DB_PTR(TCC_LUT_250, _db_data, TCC_LUT_251);
  SET_REG_FROM_DB_PTR(TCC_LUT_251, _db_data, TCC_LUT_252);
  SET_REG_FROM_DB_PTR(TCC_LUT_252, _db_data, TCC_LUT_253);
  SET_REG_FROM_DB_PTR(TCC_LUT_253, _db_data, TCC_LUT_254);
  SET_REG_FROM_DB_PTR(TCC_LUT_254, _db_data, TCC_LUT_255);
  SET_REG_FROM_DB_PTR(TCC_LUT_255, _db_data, TCC_LUT_256);
  SET_REG_FROM_DB_PTR(TCC_LUT_END, _db_data, TCC_LUT_END_VAR);

  return 0;
}

template <class T>
int HwBlockTCC<T>::apply(TuningBuffer* tuning_buf,
                         v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s",
              BaseClass::getBlockName().c_str());

  RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
  ParamType* p_param = BaseClass::getParam(tuning_buf, ctrl);

  // check if the function is customized enable or disable
  const bool is_enable = BaseClass::isEnable(ctrl);

  // set enable
  BaseClass::setTopEnable(is_enable, tuning_buf);

  if (is_enable) {
    constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();
    p_regs->TCC_C2G_CNV_0.bits.TCC_C2G_CNV_00 = ISP_STANDARD_C2G_CNV_00;
    p_regs->TCC_C2G_CNV_0.bits.TCC_C2G_CNV_01 = ISP_STANDARD_C2G_CNV_01;
    p_regs->TCC_C2G_CNV_1.bits.TCC_C2G_CNV_02 = ISP_STANDARD_C2G_CNV_02;
    p_regs->TCC_C2G_CNV_1.bits.TCC_C2G_OFST_Y = 0;
    p_regs->TCC_C2G_CNV_2.bits.TCC_C2G_CNV_10 = ISP_STANDARD_C2G_CNV_10;
    p_regs->TCC_C2G_CNV_2.bits.TCC_C2G_CNV_11 = ISP_STANDARD_C2G_CNV_11;
    p_regs->TCC_C2G_CNV_3.bits.TCC_C2G_CNV_12 = ISP_STANDARD_C2G_CNV_12;
    p_regs->TCC_C2G_CNV_3.bits.TCC_C2G_OFST_U = 0;
    p_regs->TCC_C2G_CNV_4.bits.TCC_C2G_CNV_20 = ISP_STANDARD_C2G_CNV_20;
    p_regs->TCC_C2G_CNV_4.bits.TCC_C2G_CNV_21 = ISP_STANDARD_C2G_CNV_21;
    p_regs->TCC_C2G_CNV_5.bits.TCC_C2G_CNV_22 = ISP_STANDARD_C2G_CNV_22;
    p_regs->TCC_C2G_CNV_5.bits.TCC_C2G_OFST_V = 0;
    p_regs->TCC_G2C_CNV_0.bits.TCC_G2C_CNV_00 = ISP_STANDARD_G2C_CNV_00;
    p_regs->TCC_G2C_CNV_0.bits.TCC_G2C_CNV_01 = ISP_STANDARD_G2C_CNV_01;
    p_regs->TCC_G2C_CNV_1.bits.TCC_G2C_CNV_02 = ISP_STANDARD_G2C_CNV_02;
    p_regs->TCC_G2C_CNV_1.bits.TCC_G2C_OFST_Y = 0;
    p_regs->TCC_G2C_CNV_2.bits.TCC_G2C_CNV_10 = ISP_STANDARD_G2C_CNV_10;
    p_regs->TCC_G2C_CNV_2.bits.TCC_G2C_CNV_11 = ISP_STANDARD_G2C_CNV_11;
    p_regs->TCC_G2C_CNV_3.bits.TCC_G2C_CNV_12 = ISP_STANDARD_G2C_CNV_12;
    p_regs->TCC_G2C_CNV_3.bits.TCC_G2C_OFST_U = 0;
    p_regs->TCC_G2C_CNV_4.bits.TCC_G2C_CNV_20 = ISP_STANDARD_G2C_CNV_20;
    p_regs->TCC_G2C_CNV_4.bits.TCC_G2C_CNV_21 = ISP_STANDARD_G2C_CNV_21;
    p_regs->TCC_G2C_CNV_5.bits.TCC_G2C_CNV_22 = ISP_STANDARD_G2C_CNV_22;
    p_regs->TCC_G2C_CNV_5.bits.TCC_G2C_OFST_V = 0;

    if (ctrl->base->standard_enable) {
      p_regs->TCC_C2G_CNV_0.bits.TCC_C2G_CNV_00 = ISP_HDR10P_C2G_CNV_00;
      p_regs->TCC_C2G_CNV_0.bits.TCC_C2G_CNV_01 = ISP_HDR10P_C2G_CNV_01;
      p_regs->TCC_C2G_CNV_1.bits.TCC_C2G_CNV_02 = ISP_HDR10P_C2G_CNV_02;
      p_regs->TCC_C2G_CNV_1.bits.TCC_C2G_OFST_Y = 0;
      p_regs->TCC_C2G_CNV_2.bits.TCC_C2G_CNV_10 = ISP_HDR10P_C2G_CNV_10;
      p_regs->TCC_C2G_CNV_2.bits.TCC_C2G_CNV_11 = ISP_HDR10P_C2G_CNV_11;
      p_regs->TCC_C2G_CNV_3.bits.TCC_C2G_CNV_12 = ISP_HDR10P_C2G_CNV_12;
      p_regs->TCC_C2G_CNV_3.bits.TCC_C2G_OFST_U = 0;
      p_regs->TCC_C2G_CNV_4.bits.TCC_C2G_CNV_20 = ISP_HDR10P_C2G_CNV_20;
      p_regs->TCC_C2G_CNV_4.bits.TCC_C2G_CNV_21 = ISP_HDR10P_C2G_CNV_21;
      p_regs->TCC_C2G_CNV_5.bits.TCC_C2G_CNV_22 = ISP_HDR10P_C2G_CNV_22;
      p_regs->TCC_C2G_CNV_5.bits.TCC_C2G_OFST_V = 0;
      p_regs->TCC_G2C_CNV_0.bits.TCC_G2C_CNV_00 = ISP_HDR10P_G2C_CNV_00;
      p_regs->TCC_G2C_CNV_0.bits.TCC_G2C_CNV_01 = ISP_HDR10P_G2C_CNV_01;
      p_regs->TCC_G2C_CNV_1.bits.TCC_G2C_CNV_02 = ISP_HDR10P_G2C_CNV_02;
      p_regs->TCC_G2C_CNV_1.bits.TCC_G2C_OFST_Y = 0;
      p_regs->TCC_G2C_CNV_2.bits.TCC_G2C_CNV_10 = ISP_HDR10P_G2C_CNV_10;
      p_regs->TCC_G2C_CNV_2.bits.TCC_G2C_CNV_11 = ISP_HDR10P_G2C_CNV_11;
      p_regs->TCC_G2C_CNV_3.bits.TCC_G2C_CNV_12 = ISP_HDR10P_G2C_CNV_12;
      p_regs->TCC_G2C_CNV_3.bits.TCC_G2C_OFST_U = 0;
      p_regs->TCC_G2C_CNV_4.bits.TCC_G2C_CNV_20 = ISP_HDR10P_G2C_CNV_20;
      p_regs->TCC_G2C_CNV_4.bits.TCC_G2C_CNV_21 = ISP_HDR10P_G2C_CNV_21;
      p_regs->TCC_G2C_CNV_5.bits.TCC_G2C_CNV_22 = ISP_HDR10P_G2C_CNV_22;
      p_regs->TCC_G2C_CNV_5.bits.TCC_G2C_OFST_V = 0;
    }
  }

  int32_t logEnable =
      mtk::isphal::GET_PROP("vendor.debug.isp.tcc_apply_log", 0);
  if (logEnable) {
    HAL_LLD1(
        "tcc_debug is_enable(%d) "
        "TCC_LUT_0(0x%08x) "
        "TCC_LUT_1(0x%08x) "
        "TCC_LUT_2(0x%08x) "
        "TCC_LUT_3(0x%08x) "
        "TCC_LUT_4(0x%08x) "
        "TCC_LUT_5(0x%08x) "
        "TCC_LUT_6(0x%08x) "
        "TCC_LUT_7(0x%08x) "
        "TCC_LUT_8(0x%08x) "
        "TCC_LUT_9(0x%08x) "
        "TCC_LUT_10(0x%08x) "
        "TCC_LUT_END(0x%08x) "
        "TCC_C2G_CNV_0(0x%08x) "
        "TCC_C2G_CNV_1(0x%08x) "
        "TCC_C2G_CNV_2(0x%08x) "
        "TCC_C2G_CNV_3(0x%08x) "
        "TCC_C2G_CNV_4(0x%08x) "
        "TCC_C2G_CNV_5(0x%08x) "
        "TCC_G2C_CNV_0(0x%08x) "
        "TCC_G2C_CNV_1(0x%08x) "
        "TCC_G2C_CNV_2(0x%08x) "
        "TCC_G2C_CNV_3(0x%08x) "
        "TCC_G2C_CNV_4(0x%08x) "
        "TCC_G2C_CNV_5(0x%08x)",
        is_enable, p_regs->TCC_LUT_0.val, p_regs->TCC_LUT_1.val,
        p_regs->TCC_LUT_2.val, p_regs->TCC_LUT_3.val, p_regs->TCC_LUT_4.val,
        p_regs->TCC_LUT_5.val, p_regs->TCC_LUT_6.val, p_regs->TCC_LUT_7.val,
        p_regs->TCC_LUT_8.val, p_regs->TCC_LUT_9.val, p_regs->TCC_LUT_10.val,
        p_regs->TCC_LUT_END.val, p_regs->TCC_C2G_CNV_0.val,
        p_regs->TCC_C2G_CNV_1.val, p_regs->TCC_C2G_CNV_2.val,
        p_regs->TCC_C2G_CNV_3.val, p_regs->TCC_C2G_CNV_4.val,
        p_regs->TCC_C2G_CNV_5.val, p_regs->TCC_G2C_CNV_0.val,
        p_regs->TCC_G2C_CNV_1.val, p_regs->TCC_G2C_CNV_2.val,
        p_regs->TCC_G2C_CNV_3.val, p_regs->TCC_G2C_CNV_4.val,
        p_regs->TCC_G2C_CNV_5.val);
  }

  return BaseClass::apply(tuning_buf, ctrl);
}

// realize implementations
#if EN_TCC_P1A
template class HwBlockTCC<img_tcc_p1a>;
#endif
#if EN_TCC_P1B
template class HwBlockTCC<img_tcc_p1b>;
#endif

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
