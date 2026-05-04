/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein is
 * confidential and proprietary to MediaTek Inc. and/or its licensors. Without
 * the prior written permission of MediaTek inc. and/or its licensors, any
 * reproduction, modification, use or disclosure of MediaTek Software, and
 * information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2020. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER
 * ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 * WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 * NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 * RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY,
 * INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES
 * TO LOOK ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
 * RECEIVER EXPRESSLY ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO
 * OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK
 * SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE
 * RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE
 * RELEASED HEREUNDER WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE
 * MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE
 * CHARGE PAID BY RECEIVER TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#ifndef AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V4_HALISPIMPBASE_H_
#define AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V4_HALISPIMPBASE_H_

#include <IHalIsp.h>

#include <isphalimp/utils/BaseObject.h>

namespace mtk {
namespace isphal {
namespace v1 {

/**
 * HalIspImpBase realize the interfaces of mtk::isphal::v1::IHalIsp and reuse
 * implementation from mtk::isphal::HalIspImpBase
 */
class HalIspImpBase : public mtk::isphal::v1::IHalIsp,
                      public mtk::isphal::BaseObject {
 public:  // realizations of IHalIsp
  virtual bool get3AResult(size_t sensor_idx,
                           uint64_t magic_num,
                           int32_t subsample_count,
                           v1_0::IspReadOnlyControl* cam_info_3a,
                           v1_0::IspBlockControl* cam_info,
                           int32_t i4DbCheckLogEn);

  virtual int getCamSysMetaTuning(v1_0::TuningParamP1* tuning_param,
                                  v1_0::ReturnParamP1* p_return);

  virtual int getImgSysMetaTuning(v1_0::TuningParamDip* tuning_param,
                                  v1_0::TuningParamStage* tuning_param_stage,
                                  v1_0::ReturnParamDip* p_retrun);

  virtual int sendIspCtrl(v1_0::kISPCtrl_HalIsp_T eISPCtrl,
                          intptr_t iArg1,
                          uint32_t sizeArg1,
                          intptr_t iArg2,
                          uint32_t sizeArg2);

  virtual bool queryISPBufferInfo(mtk_isp_buf_info* bufferInfo,
                                  isphal::size imgSize);

 public:
  HalIspImpBase(size_t sensor_dev, size_t sensor_idx, uint64_t user_id)
      : m_sensor_dev(sensor_dev),
        m_sensor_index(sensor_idx),
        m_user_id(user_id) {}
  virtual ~HalIspImpBase() = default;

 protected:
  size_t m_sensor_dev;
  size_t m_sensor_index;
  uint64_t m_user_id;
};

};      // namespace v1
};      // namespace isphal
};      // namespace mtk
#endif  // AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V4_HALISPIMPBASE_H_
