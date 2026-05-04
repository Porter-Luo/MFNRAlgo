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
#ifndef AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V2_0_ISPBLOCKS_HWBLOCKTDSHP_H_
#define AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V2_0_ISPBLOCKS_HWBLOCKTDSHP_H_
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
struct img_tdshp_p1a;
struct img_tdshp_p1b;


enum { kSubModuleTDSHP, kSubModuleHFG, kSubModuleCntTDSHP };

/* declare normal TDSHP implementations */

MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_tdshp_p1a,
                              kSubModuleCntTDSHP,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.tdshp_p1a.TDSHP_TDSHP_TDSHP_00),
                              sizeof(mtk_img_uapi_regmap_raw_tdshp),
                              mtk_img_uapi_regmap_raw_tdshp,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.tdshp_p1a_param.tdshp_demo_en),
                              sizeof(mtk_img_uapi_tdshp_param_prot),
                              mtk_img_uapi_tdshp_param_prot);
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_tdshp_p1b,
                              kSubModuleCntTDSHP,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.tdshp_p1b.TDSHP_TDSHP_TDSHP_00),
                              sizeof(mtk_img_uapi_regmap_raw_tdshp),
                              mtk_img_uapi_regmap_raw_tdshp,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.tdshp_p1b_param.tdshp_demo_en),
                              sizeof(mtk_img_uapi_tdshp_param_prot),
                              mtk_img_uapi_tdshp_param_prot);

template <class T>
class HwBlockTDSHP : public HwBlockTypeHelper<T>::BaseClass {
 public:  // type aliases
  typedef typename HwBlockTypeHelper<T>::BaseClass
      BaseClass;  // aka HwBlockTypeHelper<T>::BaseClass
  typedef typename HwBlockTypeHelper<T>::BaseType
      BaseType;  // aka cam_reg_t or dip_a_reg_t
  typedef typename HwBlockTypeHelper<T>::StructType
      RegType;  // aka cam_XXX_r1 / cam_XXX_r2 ...
  typedef typename HwBlockTypeHelper<T>::ParamType
      ParamType;
  typedef IspGroupType_TDSHP GroupType;
  typedef IspGroupType_HFG GroupType_HFG;
  typedef IspGroupType_TDSHP::DBType DBType;    // aka ISP_NVRAM_XXX_T
  typedef IspGroupType_HFG::DBType DBType_HFG;  // aka ISP_NVRAM_XXX_T
  typedef v1::TuningDataProviderTypeHelper<TuningDataProvider::Ver>::Type
      TuningProviderType;  // aka v1_0::TuningDataProvider

 public:  // constructor / destructor
  explicit HwBlockTDSHP(const struct mtk::isphal::v1::constructHwBlock &config);
  virtual ~HwBlockTDSHP() = default;

 public:  // re-implements
  virtual bool isEnable(const mtk::isphal::v1_0::IspBlockControl* ctrl,
                        int sub_module_idx = -1) const;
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

 public:  // private impl
  /**
   * Compile time generate sub group ID
   */
  constexpr static GroupType::SubGroupId getSubGroupId() {
    if (std::is_same<T, img_tdshp_p1a>::value)
      return GroupType::SubGroupId_P1A;
    if (std::is_same<T, img_tdshp_p1b>::value)
      return GroupType::SubGroupId_P1B;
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
    virtual bool HFG_FW_calculate(RegType* p_reg);
};

};      // namespace v1_0
};      // namespace isphal
};      // namespace mtk
#endif  // AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V2_0_ISPBLOCKS_HWBLOCKTDSHP_H_

//
// Notice: this file was generated by HwBlock___.h
//
