/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly prohibited.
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
 *     TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS PRINCIPLES.
 ************************************************************************************************/
#ifndef AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V2_0_ISPBLOCKS_HWBLOCKBPC_H_
#define AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V2_0_ISPBLOCKS_HWBLOCKBPC_H_
#include <isphalimp/utils/TuningBuffer.h>  // TuningBuffer

#include <ispblocks/HwBlockTypeHelper.h>  // HwBlockTypeHelper
#include <tuning/TuningDataProvider.h>  // IspGroupType_**
#include <HwBlock.h>                      // HwBlock
#include <IspBlock.h>                     // IspBlockControl

// meta buffer p1 & p2
#include <camsys/mtk_cam_metabuf.h>
#include <imgsys/mtk_img_metabuf.h>

#include <type_traits>  // std::is_same
#include <string>
#include <memory>

namespace mtk {
namespace isphal {
namespace v1_0 {

/* register fields for independent but same modules */
struct cam_bpc_r1;
struct cam_bpc_r2;
#ifndef ISP_HAL_MT6879
struct cam_bpc_r3;
#endif
struct img_bpc_t1;


enum { kSubModuleBPC, kSubModuleCT, kSubModulePDC, kSubModuleCntBPC };

/* declare normal BPC implementations */

MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_bpc_r1,
                              kSubModuleCntBPC,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.bpc_r1.BPC_BPC_FUNC_CON),
                              sizeof(mtk_cam_uapi_regmap_raw_bpc),
                              mtk_cam_uapi_regmap_raw_bpc,
                              0,
                              0,
                              v1::dummy_reg);
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_bpc_r2,
                              kSubModuleCntBPC,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.bpc_r2.BPC_BPC_FUNC_CON),
                              sizeof(mtk_cam_uapi_regmap_raw_bpc),
                              mtk_cam_uapi_regmap_raw_bpc,
                              0,
                              0,
                              v1::dummy_reg);
#ifndef ISP_HAL_MT6879
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_bpc_r3,
                              kSubModuleCntBPC,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.bpc_r3.BPC_BPC_FUNC_CON),
                              sizeof(mtk_cam_uapi_regmap_raw_bpc),
                              mtk_cam_uapi_regmap_raw_bpc,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#ifndef TRAW_WO_RAW_MOD
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_bpc_t1,
                              kSubModuleCntBPC,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.bpc_t1.BPC_BPC_FUNC_CON),
                              sizeof(mtk_img_uapi_regmap_raw_bpc),
                              mtk_img_uapi_regmap_raw_bpc,
                              0,
                              0,
                              v1::dummy_reg);
#endif
template <class T>
class HwBlockBPC : public HwBlockTypeHelper<T>::BaseClass {
 public:  // type aliases
  typedef typename HwBlockTypeHelper<T>::BaseClass
      BaseClass;  // aka HwBlockTypeHelper<T>::BaseClass
  typedef typename HwBlockTypeHelper<T>::BaseType
      BaseType;  // aka cam_reg_t or dip_a_reg_t
  typedef typename HwBlockTypeHelper<T>::StructType
      RegType;  // aka cam_XXX_r1 / cam_XXX_r2 ...
  typedef typename HwBlockTypeHelper<T>::ParamType
      ParamType;
  typedef IspGroupType_BPC GroupType;
  typedef IspGroupType_CT GroupType_CT;
  typedef IspGroupType_PDC GroupType_PDC;
  typedef IspGroupType_BPC::DBType DBType;            // aka ISP_NVRAM_XXX_T
  typedef IspGroupType_CT::DBType DBType_CT;          // aka ISP_NVRAM_XXX_T
  typedef IspGroupType_PDC::DBType DBType_PDC;        // aka ISP_NVRAM_XXX_T
  typedef v1::TuningDataProviderTypeHelper<TuningDataProvider::Ver>::Type
      TuningProviderType;  // aka v1_0::TuningDataProvider

 public:  // constructor / destructor
  explicit HwBlockBPC(const struct mtk::isphal::v1::constructHwBlock &config);
  virtual ~HwBlockBPC() = default;

 public:  // re-implements
  virtual int decision(TuningBuffer* tuning_buf,
                       v1_0::IspBlockControl* ctrl);

  virtual int getNvram(TuningBuffer* tuning_buf,
                           v1::ITuningDataProvider* provider,
                           v1_0::IspBlockControl* ctrl);

  virtual int storeToLocal(TuningBuffer* tuning_buf,
                           const void* nvram_data,
                           const v1_0::IspBlockControl* ctrl,
                           int sub_module_idx = -1);

  virtual int apply(TuningBuffer* tbuf, v1_0::IspBlockControl* ctrl);

  virtual int sendcmd(mtk::isphal::v1_0::IspBlockCmd cmd,
                      intptr_t arg1,
                      intptr_t arg2,
                      size_t arg1_size = sizeof(intptr_t),
                      size_t arg2_size = sizeof(intptr_t));

 public:  // private impl
  /**
   * Compile time generate sub group ID
   */
  constexpr static GroupType::SubGroupId getSubGroupId() {
    if (std::is_same<T, cam_bpc_r1>::value)
      return GroupType::SubGroupId_R1;
    if (std::is_same<T, cam_bpc_r2>::value)
      return GroupType::SubGroupId_R2;
#ifndef ISP_HAL_MT6879
    if (std::is_same<T, cam_bpc_r3>::value)
      return GroupType::SubGroupId_R3;
#endif
    if (std::is_same<T, img_bpc_t1>::value)
      return GroupType::SubGroupId_T1;
    return GroupType::SubGroupId_Undefined;
  }

  /**
   * Compile time to check if the given tparam 'T' belongs to Pass 1 or not.
   */
  constexpr static bool isBelongedToPass1() {
    return std::is_same<BaseType,
                        struct mtk_cam_uapi_meta_raw_stats_cfg>::value;
  }

  /**
   * Compile time to check if the given tparam 'T' belongs to Dip or not.
   */
  constexpr static bool isBelongedtoDip() {
    return std::is_same<BaseType,
                        struct mtk_img_uapi_meta_raw_stats_cfg>::value;
  }

 private:
  constexpr inline static size_t subGroupId2CtrlIdx(GroupType::SubGroupId gid) {
    switch (gid) {
      case GroupType::SubGroupId_R1:
      case GroupType::SubGroupId_R2:
      case GroupType::SubGroupId_R3:
        return gid - 1;
      case GroupType::SubGroupId_T1:
        return gid - 1
          - (GroupType::SubGroupId_R8 - GroupType::SubGroupId_R3);
      default:
        return SIZE_MAX;
    }
  }

  bool m_debug_bpc;
  bool m_debug_ct;
  bool m_debug_pdc;
};

};      // namespace v1_0
};      // namespace isphal
};      // namespace mtk
#endif  // AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V2_0_ISPBLOCKS_HWBLOCKBPC_H_

//
// Notice: this file was generated by HwBlock___.h
//
