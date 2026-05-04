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
#ifndef AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V2_0_ISPBLOCKS_HWBLOCKOBC_H_
#define AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V2_0_ISPBLOCKS_HWBLOCKOBC_H_
#include <isphalimp/utils/TuningBuffer.h>  // TuningBuffer

#include <HwBlock.h>                      // HwBlock
#include <IspBlock.h>                     // IspBlockControl
#include <ispblocks/HwBlockTypeHelper.h>  // HwBlockTypeHelper
#include <tuning/TuningDataProvider.h>    // IspGroupType_**

// meta buffer p1 & p2
#include <camsys/mtk_cam_metabuf.h>
#include <imgsys/mtk_img_metabuf.h>

#include <memory>
#include <string>
#include <type_traits>  // std::is_same

namespace mtk {
namespace isphal {
namespace v1_0 {

/* register fields for independent but same modules */
struct cam_obc_r1;
struct cam_obc_r2;
struct cam_obc_r3;
struct img_obc_t1;

enum { kSubModuleCntOBC_GRAY, kSubModuleCntOBC_OFST, kSubModuleCntOBC };

/* declare normal OBC implementations */

MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_obc_r1,
                              kSubModuleCntOBC,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                       prot.obc_r1.OBC_DBS),
                              sizeof(mtk_cam_uapi_regmap_raw_obc),
                              mtk_cam_uapi_regmap_raw_obc,
                              0,
                              0,
                              v1::dummy_reg);
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_obc_r2,
                              kSubModuleCntOBC,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                       prot.obc_r2.OBC_DBS),
                              sizeof(mtk_cam_uapi_regmap_raw_obc),
                              mtk_cam_uapi_regmap_raw_obc,
                              0,
                              0,
                              v1::dummy_reg);
#ifndef ISP_HAL_MT6879
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_obc_r3,
                              kSubModuleCntOBC,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                       prot.obc_r3.OBC_DBS),
                              sizeof(mtk_cam_uapi_regmap_raw_obc),
                              mtk_cam_uapi_regmap_raw_obc,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#ifndef TRAW_WO_RAW_MOD
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_obc_t1,
                              kSubModuleCntOBC,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                       prot.obc_t1.OBC_CTL),
                              sizeof(mtk_img_uapi_regmap_raw_obc),
                              mtk_img_uapi_regmap_raw_obc,
                              0,
                              0,
                              v1::dummy_reg);
#endif
template <class T>
class HwBlockOBC : public HwBlockTypeHelper<T>::BaseClass {
 public:  // type aliases
  typedef typename HwBlockTypeHelper<T>::BaseClass
      BaseClass;  // aka HwBlockTypeHelper<T>::BaseClass
  typedef typename HwBlockTypeHelper<T>::BaseType
      BaseType;  // aka cam_reg_t or dip_a_reg_t
  typedef typename HwBlockTypeHelper<T>::StructType
      RegType;  // aka cam_XXX_r1 / cam_XXX_r2 ...
  typedef typename HwBlockTypeHelper<T>::ParamType ParamType;
  typedef IspGroupType_OBC GroupType;
  typedef IspGroupType_OBC_OFST GroupType_OFST;
  typedef IspGroupType_OBC::DBType DBType;            // aka ISP_NVRAM_XXX_T
  typedef IspGroupType_OBC_OFST::DBType DBType_OFST;  // aka ISP_NVRAM_XXX_T
  typedef v1::TuningDataProviderTypeHelper<TuningDataProvider::Ver>::Type
      TuningProviderType;  // aka v1_0::TuningDataProvider

 public:  // constructor / destructor
  explicit HwBlockOBC(const struct mtk::isphal::v1::constructHwBlock& config);
  virtual ~HwBlockOBC() = default;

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

  virtual bool writeCtrl(TuningBuffer* tuning_buf,
                         mtk::isphal::v1_0::IspBlockControl* ctrl,
                         void* param_ptr);

 public:  // private impl
  /**
   * Compile time generate sub group ID
   */
  constexpr static GroupType::SubGroupId getSubGroupId() {
    if (std::is_same<T, cam_obc_r1>::value)
      return GroupType::SubGroupId_R1;
    if (std::is_same<T, cam_obc_r2>::value)
      return GroupType::SubGroupId_R2;
#ifndef ISP_HAL_MT6879
    if (std::is_same<T, cam_obc_r3>::value)
      return GroupType::SubGroupId_R3;
#endif
    if (std::is_same<T, img_obc_t1>::value)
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
        return gid - 1 - (GroupType::SubGroupId_R8 - GroupType::SubGroupId_R3);
      default:
        return SIZE_MAX;
    }
  }
#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || defined(ISP_HAL_MT6895)
  uint32_t sw_gray_sync;
#endif
};

};      // namespace v1_0
};      // namespace isphal
};      // namespace mtk
#endif  // AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V2_0_ISPBLOCKS_HWBLOCKOBC_H_

//
// Notice: this file was generated by HwBlock___.h
//
