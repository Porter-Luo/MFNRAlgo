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
#ifndef AAA_AAAHAL_INCLUDE_IISP3ADATAPOOL_H_
#define AAA_AAAHAL_INCLUDE_IISP3ADATAPOOL_H_

#include <tone_mgr_struct.h>

#include <cstdint>
#include <memory>

#include "hal/inc/aaa/tuning/awb_flow_custom.h"
#include "include/aaa_mgr_public_if.h"

#include "include/mtkcam-core/feature/aiseg/aiseg_hal.h"

namespace mtk {
namespace hal3a {

enum Isp3ADataType { kData2A = 0, kDataISP, kDataAF, kDataAISEG };

struct data_2a {
  /************     STT   ************/
  stt_isp_info_t stt_isp_info;
  /************     AE   ************/
  ae_isp_info_t ae_isp_info;
  /************    AWB   ************/
  awb_isp_info_t awb_isp_info;
  /************    AI3A  ************/
  ai3a_isp_info_t ai3a_isp_info;
  /************    LSC   ************/
  lsc_isp_info_t lsc_isp_info;
  /************    IR    ************/
  ir_isp_info_t ir_isp_info;
  /************    TONE  ************/
  ltm_isp_info_t ltm_isp_info;
#ifdef MTKCAM_ISP7_DEV
  me_tcy_isp_info_t me_tcy_isp_info;
#endif
  CAM_IDX_QRY_COMB_ISP7 mapping_info;
};

struct data_isp {
  uint64_t magic_num;

  // CCM
  uint32_t ccm[9];

  // TNC
  int32_t tnc_gtm_curve_domain;
  int32_t tnc_gtm_lftc_y[17];

  // LSC RA
  uint32_t lsc_ra;
};
struct data_af {};

class IISP3ADataPool {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Ctor/Dtor.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  virtual ~IISP3ADataPool() {}

 public:
  static IISP3ADataPool* GetInstance(const uint32_t idx);
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Interfaces for 3A HAL / Modules.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  virtual int32_t clearData(Isp3ADataType type) = 0;
  // 2A
  virtual int32_t setData(const uint64_t request_id,
                          const data_2a& data) = 0;
  virtual int32_t getData(const uint64_t request_id, data_2a* const data) = 0;
  virtual int32_t setLastData(const data_2a& data) = 0;
  virtual int32_t getLastData(data_2a* const data) = 0;
  // ISP
  virtual int32_t setData(const uint64_t request_id, const data_isp& data) = 0;
  virtual int32_t getData(const uint64_t request_id, data_isp* const data) = 0;
  virtual int32_t setLastData(const data_isp& data) = 0;
  virtual int32_t getLastData(data_isp* const data) = 0;
  // AF
  virtual int32_t setData(const uint64_t request_id, const data_af& data) = 0;
  virtual int32_t getData(const uint64_t request_id, data_af* const data) = 0;
  virtual int32_t setLastData(const data_af& data) = 0;
  virtual int32_t getLastData(data_af* const data) = 0;
  // AISeg
  virtual int32_t setData(const uint64_t request_id,
                             const data_aiseg& data) = 0;
  virtual int32_t getData(const uint64_t request_id,
                             data_aiseg* const data) = 0;
  virtual int32_t setLastData(const data_aiseg& data) = 0;
  virtual int32_t getLastData(data_aiseg* const data) = 0;
};  // IISP3ADataPool

}  // namespace hal3a
}  // namespace mtk

#endif  // AAA_AAAHAL_INCLUDE_IISP3ADATAPOOL_H_
