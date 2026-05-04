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
#ifndef AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V3_ISPBLOCKS_HWBLOCKSNR_H_
#define AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V3_ISPBLOCKS_HWBLOCKSNR_H_
#include <isphalimp/utils/TuningBuffer.h>  // TuningBuffer

#include <HwBlock.h>                    // HwBlock
#include <IspBlock.h>                   // IspBlockControl
#include <tuning/TuningDataProvider.h>  // IspGroupType_**

#include <ispblocks/HwBlockConstructor.h>  // HwBlockConstructor

#include <memory>
#include <string>
#include <type_traits>  // std::is_same

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
class HwBlockSNR : public HwBlockTypeHelper<T>::BaseClass {
 public:  // type aliases
  typedef typename HwBlockTypeHelper<T>::BaseClass
      BaseClass;  // aka HwBlockTypeHelper<T>::BaseClass
  typedef typename HwBlockTypeHelper<T>::BaseType
      BaseType;  // aka cam_reg_t or dip_a_reg_t
  typedef typename HwBlockTypeHelper<T>::StructType
      RegType;  // aka cam_XXX_r1 / cam_XXX_r2 ...
  typedef typename HwBlockTypeHelper<T>::ParamType ParamType;
  typedef IspGroupType_SNR GroupType;
  typedef IspGroupType_SNR::DBType DBType;  // aka ISP_NVRAM_XXX_T
  typedef IspGroupType_SNR_TBL GroupType_TBL;
  typedef IspGroupType_SNR_TBL::DBType DBType_TBL;  // aka ISP_NVRAM_XXX_T
  typedef IspGroupType_SNR_SKIN_LINK GroupType_SKIN_LINK;
  typedef IspGroupType_CNT GroupType_CNT;
  typedef IspGroupType_CNT::DBType DBType_CNT;
  // aka ISP_NVRAM_XXX_T
  typedef IspGroupType_SNR_SKIN_LINK::DBType DBType_SKIN_LINK;
  typedef v1::TuningDataProviderTypeHelper<TuningDataProvider::Ver>::Type
      TuningProviderType;  // aka v1_0::TuningDataProvider

 public:  // constructor / destructor
  explicit HwBlockSNR(const struct mtk::isphal::v1::constructHwBlock& config);
  virtual ~HwBlockSNR() = default;

 public:  // re-implements
  virtual int decision(TuningBuffer* tuning_buf, v1_0::IspBlockControl* ctrl);

  virtual bool isEnable(const mtk::isphal::v1_0::IspBlockControl* ctrl,
                        int sub_module_idx = -1) const;

  virtual int getNvram(TuningBuffer* tuning_buf,
                       v1::ITuningDataProvider* provider,
                       v1_0::IspBlockControl* ctrl);

  virtual int storeToLocal(TuningBuffer* tuning_buf,
                           const void* db_data,
                           const v1_0::IspBlockControl* ctrl,
                           int sub_module_idx = -1);

  virtual int apply(TuningBuffer* tbuf, v1_0::IspBlockControl* ctrl);

  virtual bool readCache(TuningBuffer* tuning_buf, v1_0::IspBlockControl* ctrl);
  virtual bool writeCache(TuningBuffer* tuning_buf,
    v1_0::IspBlockControl* ctrl);
  virtual void cacheConfig();
  virtual bool isCacheHitAndValid(v1_0::IspBlockControl* ctrl, int cache_num);
  int m_cache_enum;
  int m_cache_enum_sw_snr;
  bool m_debug_cnt;
  int m_sw_reg_size;

 public:  // private impl
  /**
   * Compile time generate sub group ID
   */
  constexpr static GroupType::SubGroupId getSubGroupId() {
    if (std::is_same<T, img_snr_d1>::value)
      return GroupType::SubGroupId_D1;
    return GroupType::SubGroupId_Undefined;
  }

  /**
   * Compile time to check if the given tparam 'T' belongs to Pass 1 or not.
   */
  constexpr static bool isBelongedToPass1() {
    return std::is_same<BaseType,
                        struct mtk_cam_uapi_meta_raw_stats_cfg>::value ||
           std::is_same<BaseType,
                        struct mtk_cam_uapi_meta_raw_stats_w_cfg>::value;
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
#endif  // AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V3_ISPBLOCKS_HWBLOCKSNR_H_

//
// Notice: this file was generated by HwBlock___.h
//
