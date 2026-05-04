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
#ifndef AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V2_0_ISPBLOCKS_HWBLOCKDRZH2N_H_
#define AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V2_0_ISPBLOCKS_HWBLOCKDRZH2N_H_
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
struct cam_drzh2n_r1;
struct cam_drzh2n_r2;
struct cam_drzh2n_r3;
struct cam_drzh2n_r4;
struct cam_drzh2n_r5;
struct cam_drzh2n_r6;
struct cam_drzh2n_r7;
struct cam_drzh2n_r8;
struct img_drzh2n_d1;
struct img_drzh2n_t1;
struct img_drzh2n_t2;
struct img_drzh2n_t3;
struct img_drzh2n_t4;
struct img_drzh2n_t5;
struct img_drzh2n_t6;
#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || defined(ISP_HAL_MT6895)
struct img_drzh2n_t7;
struct img_drzh2n_t8;
struct img_drzh2n_t9;
#endif


enum { kSubModuleDRZH2N, kSubModuleCntDRZH2N };

/* declare normal DRZH2N implementations */

MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_drzh2n_r1,
                              kSubModuleCntDRZH2N,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_r1_param.drzh2n_vert_tbl_sel),
                              sizeof(mtk_cam_uapi_drzh2n_param_prot),
                              mtk_cam_uapi_drzh2n_param_prot);
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_drzh2n_r2,
                              kSubModuleCntDRZH2N,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_r2_param.drzh2n_vert_tbl_sel),
                              sizeof(mtk_cam_uapi_drzh2n_param_prot),
                              mtk_cam_uapi_drzh2n_param_prot);
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_drzh2n_r3,
                              kSubModuleCntDRZH2N,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_r3_param.drzh2n_vert_tbl_sel),
                              sizeof(mtk_cam_uapi_drzh2n_param_prot),
                              mtk_cam_uapi_drzh2n_param_prot);
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_drzh2n_r4,
                              kSubModuleCntDRZH2N,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_r4_param.drzh2n_vert_tbl_sel),
                              sizeof(mtk_cam_uapi_drzh2n_param_prot),
                              mtk_cam_uapi_drzh2n_param_prot);
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_drzh2n_r5,
                              kSubModuleCntDRZH2N,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_r5_param.drzh2n_vert_tbl_sel),
                              sizeof(mtk_cam_uapi_drzh2n_param_prot),
                              mtk_cam_uapi_drzh2n_param_prot);
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_drzh2n_r6,
                              kSubModuleCntDRZH2N,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_r6_param.drzh2n_vert_tbl_sel),
                              sizeof(mtk_cam_uapi_drzh2n_param_prot),
                              mtk_cam_uapi_drzh2n_param_prot);
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_drzh2n_r7,
                              kSubModuleCntDRZH2N,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_r7_param.drzh2n_vert_tbl_sel),
                              sizeof(mtk_cam_uapi_drzh2n_param_prot),
                              mtk_cam_uapi_drzh2n_param_prot);
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_drzh2n_r8,
                              kSubModuleCntDRZH2N,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_r8_param.drzh2n_vert_tbl_sel),
                              sizeof(mtk_cam_uapi_drzh2n_param_prot),
                              mtk_cam_uapi_drzh2n_param_prot);
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_drzh2n_d1,
                              kSubModuleCntDRZH2N,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_d1.DRZH2N_CONTROL),
                              sizeof(mtk_img_uapi_regmap_raw_drzh2n),
                              mtk_img_uapi_regmap_raw_drzh2n,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_d1_param.drzh2n_vert_tbl_sel),
                              sizeof(mtk_img_uapi_drzh2n_param_prot),
                              mtk_img_uapi_drzh2n_param_prot);
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_drzh2n_t1,
                              kSubModuleCntDRZH2N,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_t1.DRZH2N_CONTROL),
                              sizeof(mtk_img_uapi_regmap_raw_drzh2n),
                              mtk_img_uapi_regmap_raw_drzh2n,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_t1_param.drzh2n_vert_tbl_sel),
                              sizeof(mtk_img_uapi_drzh2n_param_prot),
                              mtk_img_uapi_drzh2n_param_prot);
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_drzh2n_t2,
                              kSubModuleCntDRZH2N,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_t2.DRZH2N_CONTROL),
                              sizeof(mtk_img_uapi_regmap_raw_drzh2n),
                              mtk_img_uapi_regmap_raw_drzh2n,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_t2_param.drzh2n_vert_tbl_sel),
                              sizeof(mtk_img_uapi_drzh2n_param_prot),
                              mtk_img_uapi_drzh2n_param_prot);
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_drzh2n_t3,
                              kSubModuleCntDRZH2N,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_t3.DRZH2N_CONTROL),
                              sizeof(mtk_img_uapi_regmap_raw_drzh2n),
                              mtk_img_uapi_regmap_raw_drzh2n,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_t3_param.drzh2n_vert_tbl_sel),
                              sizeof(mtk_img_uapi_drzh2n_param_prot),
                              mtk_img_uapi_drzh2n_param_prot);
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_drzh2n_t4,
                              kSubModuleCntDRZH2N,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_t4.DRZH2N_CONTROL),
                              sizeof(mtk_img_uapi_regmap_raw_drzh2n),
                              mtk_img_uapi_regmap_raw_drzh2n,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_t4_param.drzh2n_vert_tbl_sel),
                              sizeof(mtk_img_uapi_drzh2n_param_prot),
                              mtk_img_uapi_drzh2n_param_prot);
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_drzh2n_t5,
                              kSubModuleCntDRZH2N,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_t5.DRZH2N_CONTROL),
                              sizeof(mtk_img_uapi_regmap_raw_drzh2n),
                              mtk_img_uapi_regmap_raw_drzh2n,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_t5_param.drzh2n_vert_tbl_sel),
                              sizeof(mtk_img_uapi_drzh2n_param_prot),
                              mtk_img_uapi_drzh2n_param_prot);
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_drzh2n_t6,
                              kSubModuleCntDRZH2N,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_t6.DRZH2N_CONTROL),
                              sizeof(mtk_img_uapi_regmap_raw_drzh2n),
                              mtk_img_uapi_regmap_raw_drzh2n,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_t6_param.drzh2n_vert_tbl_sel),
                              sizeof(mtk_img_uapi_drzh2n_param_prot),
                              mtk_img_uapi_drzh2n_param_prot);
#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || defined(ISP_HAL_MT6895)
#if SUPPORT_XTRAW == 1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_drzh2n_t7,
                              kSubModuleCntDRZH2N,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_t7.DRZH2N_CONTROL),
                              sizeof(mtk_img_uapi_regmap_raw_drzh2n),
                              mtk_img_uapi_regmap_raw_drzh2n,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_t7_param.drzh2n_vert_tbl_sel),
                              sizeof(mtk_img_uapi_drzh2n_param_prot),
                              mtk_img_uapi_drzh2n_param_prot);
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_drzh2n_t8,
                              kSubModuleCntDRZH2N,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_t8.DRZH2N_CONTROL),
                              sizeof(mtk_img_uapi_regmap_raw_drzh2n),
                              mtk_img_uapi_regmap_raw_drzh2n,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_t8_param.drzh2n_vert_tbl_sel),
                              sizeof(mtk_img_uapi_drzh2n_param_prot),
                              mtk_img_uapi_drzh2n_param_prot);
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_drzh2n_t9,
                              kSubModuleCntDRZH2N,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_t9.DRZH2N_CONTROL),
                              sizeof(mtk_img_uapi_regmap_raw_drzh2n),
                              mtk_img_uapi_regmap_raw_drzh2n,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_t9_param.drzh2n_vert_tbl_sel),
                              sizeof(mtk_img_uapi_drzh2n_param_prot),
                              mtk_img_uapi_drzh2n_param_prot);
#endif
#endif

template <class T>
class HwBlockDRZH2N : public HwBlockTypeHelper<T>::BaseClass {
 public:  // type aliases
  typedef typename HwBlockTypeHelper<T>::BaseClass
      BaseClass;  // aka HwBlockTypeHelper<T>::BaseClass
  typedef typename HwBlockTypeHelper<T>::BaseType
      BaseType;  // aka cam_reg_t or dip_a_reg_t
  typedef typename HwBlockTypeHelper<T>::StructType
      RegType;  // aka cam_XXX_r1 / cam_XXX_r2 ...
  typedef typename HwBlockTypeHelper<T>::ParamType
      ParamType;
  typedef IspGroupType_DRZH2N GroupType;
  typedef IspGroupType_DRZH2N::DBType DBType;  // aka ISP_NVRAM_XXX_T
  typedef v1::TuningDataProviderTypeHelper<TuningDataProvider::Ver>::Type
      TuningProviderType;  // aka v1_0::TuningDataProvider

 public:  // constructor / destructor
  explicit HwBlockDRZH2N(
    const struct mtk::isphal::v1::constructHwBlock &config);
  virtual ~HwBlockDRZH2N() = default;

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

 public:  // private impl
  /**
   * Compile time generate sub group ID
   */
  constexpr static GroupType::SubGroupId getSubGroupId() {
    if (std::is_same<T, cam_drzh2n_r1>::value)
      return GroupType::SubGroupId_R1;
    if (std::is_same<T, cam_drzh2n_r2>::value)
      return GroupType::SubGroupId_R2;
    if (std::is_same<T, cam_drzh2n_r3>::value)
      return GroupType::SubGroupId_R3;
    if (std::is_same<T, cam_drzh2n_r4>::value)
      return GroupType::SubGroupId_R4;
    if (std::is_same<T, cam_drzh2n_r5>::value)
      return GroupType::SubGroupId_R5;
    if (std::is_same<T, cam_drzh2n_r6>::value)
      return GroupType::SubGroupId_R6;
    if (std::is_same<T, cam_drzh2n_r7>::value)
      return GroupType::SubGroupId_R7;
    if (std::is_same<T, cam_drzh2n_r8>::value)
      return GroupType::SubGroupId_R8;
    if (std::is_same<T, img_drzh2n_d1>::value)
      return GroupType::SubGroupId_D1;
    if (std::is_same<T, img_drzh2n_t1>::value)
      return GroupType::SubGroupId_T1;
    if (std::is_same<T, img_drzh2n_t2>::value)
      return GroupType::SubGroupId_T2;
    if (std::is_same<T, img_drzh2n_t3>::value)
      return GroupType::SubGroupId_T3;
    if (std::is_same<T, img_drzh2n_t4>::value)
      return GroupType::SubGroupId_T4;
    if (std::is_same<T, img_drzh2n_t5>::value)
      return GroupType::SubGroupId_T5;
    if (std::is_same<T, img_drzh2n_t6>::value)
      return GroupType::SubGroupId_T6;
#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || defined(ISP_HAL_MT6895)
    if (std::is_same<T, img_drzh2n_t7>::value)
      return GroupType::SubGroupId_T7;
    if (std::is_same<T, img_drzh2n_t8>::value)
      return GroupType::SubGroupId_T8;
    if (std::is_same<T, img_drzh2n_t9>::value)
      return GroupType::SubGroupId_T9;
#endif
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
};

};      // namespace v1_0
};      // namespace isphal
};      // namespace mtk
#endif  // AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V2_0_ISPBLOCKS_HWBLOCKDRZH2N_H_

//
// Notice: this file was generated by HwBlock___.h
//
