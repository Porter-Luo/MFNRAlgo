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
#ifndef AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V4_ISPBLOCKS_TSFTEMPORALSMOOTH_H_
#define AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V4_ISPBLOCKS_TSFTEMPORALSMOOTH_H_
#include <isphalimp/utils/TuningBuffer.h>  // TuningBuffer

#include <HwBlock.h>                    // HwBlock
#include <IspBlock.h>                   // IspBlockControl
#include <tuning/TuningDataProvider.h>  // IspGroupType_**

#include <ispblocks/HwBlockConstructor.h>  // HwBlockConstructor

#include <memory>
#include <string>
#include <array>
#include <type_traits>  // std::is_same

#include "lsc_mtk/ILscMgrAsst.h"

namespace mtk {
namespace isphal {
namespace v1_0 {

class TsfTPSM {
 public:
  const uint32_t kFrameCntMax = 900;

  struct GyroMVInput {
    bool is_valid = false;
    uint32_t mv_w = 0;
    uint32_t mv_h = 0;
    uint32_t img_w = 0;
    uint32_t img_h = 0;
    uint32_t* va = nullptr;
  };
  struct CapInfoInput {
    const uint8_t* p_shading_table = nullptr;
    const uint8_t* p_tsfso = nullptr;
    uint32_t tsfso_size = 0;
    int32_t frame_num = 0;
  };

  struct CapInfo {
    bool is_valid = false;
    std::array<uint8_t, MTK_IMG_LSCI_TABLE_SIZE> shading_table;
    std::array<uint8_t, TSFSO_R1_SIZE> tsfso;
    int32_t frame_num = 0;
  };

  struct GyroMvInfo {
    bool is_valid = false;
    uint32_t mv_w = 0;
    uint32_t mv_h = 0;
    uint32_t img_w = 0;
    uint32_t img_h = 0;

    bool is_mv_sum_maximun = false;
    uint32_t frm_cnt = 0;
    float m_mv_sum_x = 0;
    float m_mv_sum_y = 0;
  };

  static TsfTPSM* GetInstance(const uint32_t idx);

 public:
  explicit TsfTPSM(const uint32_t idx) : m_sensor_idx(idx) {}
  ~TsfTPSM() = default;

  void IntegrateGyroMV(const GyroMVInput& in);
  const mtk::isphal::v1_0::TemporalSmoothInfo GetTempSmoothInfoAndReset();
  void SetCapInfo(const CapInfoInput& in);
  /* Normalized MV Sum */
  void GetNmlMvSum(float& sum_x_out, float& sum_y_out) const;
  void Reset();

 private:
  void _IntegrateGyroMV(const GyroMVInput& in,
                        float& sum_x_out, float& sum_y_out) const;
  void _NormalizeMV(const GyroMvInfo& in,
                    float& mv_x_out, float& mv_y_out) const;
  void _Reset();

 private:
  // Last capture info
  CapInfo m_last_cap_info;

  // P2 streaming mv info during two capture
  GyroMvInfo m_mv_info;

  // Others
  uint32_t m_sensor_idx = 0;
  mutable std::mutex m_lock;
};

};      // namespace v1_0
};      // namespace isphal
};      // namespace mtk
#endif  // AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V4_ISPBLOCKS_TSFTEMPORALSMOOTH_H_
