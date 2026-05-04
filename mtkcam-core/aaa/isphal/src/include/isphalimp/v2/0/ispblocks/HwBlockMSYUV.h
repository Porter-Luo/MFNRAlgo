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
#ifndef AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V2_0_ISPBLOCKS_HWBLOCKMSYUV_H_
#define AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V2_0_ISPBLOCKS_HWBLOCKMSYUV_H_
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
struct img_msyuv_d1;

enum { kSubModuleMSYUV, kSubModuleCntMSYUV };

/* declare normal MSYUV implementations */

MTK_ISPHAL_DECLARE_HWBLOCK_V4_WITH_EXIF(img_msyuv_d1,
                              kSubModuleCntMSYUV,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              0,
                              0,
                              v1::dummy_reg,
                              NSIspExifDebug::SW_MSYUV_START,
                              NSIspExifDebug::SW_MSYUV_END -
                              NSIspExifDebug::SW_MSYUV_START-1);

template <class T>
class HwBlockMSYUV : public HwBlockTypeHelper<T>::BaseClass {
 public:  // type aliases
  typedef typename HwBlockTypeHelper<T>::BaseClass
      BaseClass;  // aka HwBlockTypeHelper<T>::BaseClass
  typedef typename HwBlockTypeHelper<T>::BaseType
      BaseType;  // aka cam_reg_t or dip_a_reg_t
  typedef typename HwBlockTypeHelper<T>::StructType
      RegType;  // aka cam_XXX_r1 / cam_XXX_r2 ...
  typedef typename HwBlockTypeHelper<T>::ParamType
      ParamType;
  typedef IspGroupType_MSYUV_MSSNR GroupType_MSYUV_MSSNR;
  typedef IspGroupType_MSYUV_MSSNRS GroupType_MSYUV_MSSNRS;
  typedef IspGroupType_MSYUV_MSCNR GroupType_MSYUV_MSCNR;
  typedef IspGroupType_MSYUV_MSCCR GroupType_MSYUV_MSCCR;
  typedef IspGroupType_MSYUV_MSABF GroupType_MSYUV_MSABF;
  typedef IspGroupType_MSYUV_EE GroupType_MSYUV_EE;
  typedef IspGroupType_MSYUV_MSSNR::DBType DBType_MSYUV_MSSNR;
  typedef IspGroupType_MSYUV_MSSNRS::DBType DBType_MSYUV_MSSNRS;
  typedef IspGroupType_MSYUV_MSCNR::DBType DBType_MSYUV_MSCNR;
  typedef IspGroupType_MSYUV_MSCCR::DBType DBType_MSYUV_MSCCR;
  typedef IspGroupType_MSYUV_MSABF::DBType DBType_MSYUV_MSABF;
  typedef IspGroupType_MSYUV_EE::DBType DBType_MSYUV_EE;

  typedef v1::TuningDataProviderTypeHelper<TuningDataProvider::Ver>::Type
      TuningProviderType;  // aka v1_0::TuningDataProvider

 public:  // constructor / destructor
  explicit HwBlockMSYUV(const struct mtk::isphal::v1::constructHwBlock &config);
  virtual ~HwBlockMSYUV() = default;

 public:  // re-implements
  virtual int decision(TuningBuffer* tuning_buf,
                       v1_0::IspBlockControl* ctrl);

  virtual int getNvram(TuningBuffer* tuning_buf,
                           v1::ITuningDataProvider* provider,
                       v1_0::IspBlockControl* ctrl);

  virtual int apply(TuningBuffer* tbuf, v1_0::IspBlockControl* ctrl);

 public:  // private impl
  /**
   * Compile time generate sub group ID
   */
  constexpr static IspGroupType_MSYUV_MSSNR::SubGroupId getSubGroupId() {
    if (std::is_same<T, img_msyuv_d1>::value)
      return IspGroupType_MSYUV_MSSNR::SubGroupId_D1;
    return IspGroupType_MSYUV_MSSNR::SubGroupId_Undefined;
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
  int HW_REG_TO_SW_REG(isp_cnrcnr_Param* sw_data, void* p_regs);
  int HW_REG_TO_SW_REG(isp_cnrccr_Param* sw_data, void* p_regs);
  int HW_REG_TO_SW_REG(isp_cnrabf_Param* sw_data, void* p_regs);
  int HW_REG_TO_SW_REG(isp_snrs_Param* sw_data, void* p_regs);
  int HW_REG_TO_SW_REG(isp_snr_Param* sw_data, void* p_regs);
  int HW_REG_TO_SW_REG(isp_ee_Param* sw_data, void* p_regs);

  int SW_REG_TO_HW_REG(isp_cnrcnr_Param* sw_data, void* p_hw_struct);
  int SW_REG_TO_HW_REG(isp_cnrccr_Param* sw_data, void* p_hw_struct);
  int SW_REG_TO_HW_REG(isp_cnrabf_Param* sw_data, void* p_hw_struct);
  int SW_REG_TO_HW_REG(isp_snr_Param* sw_data, void* p_hw_struct);
  int SW_REG_TO_HW_REG(isp_snrs_Param* sw_data, void* p_hw_struct);
  int SW_REG_TO_HW_REG(isp_ee_Param* sw_data, void* p_hw_struct);
};

};      // namespace v1_0
};      // namespace isphal
};      // namespace mtk
#endif  // AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V2_0_ISPBLOCKS_HWBLOCKMSYUV_H_

