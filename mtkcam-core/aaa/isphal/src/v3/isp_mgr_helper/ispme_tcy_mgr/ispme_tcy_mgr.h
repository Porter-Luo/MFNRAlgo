/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2020. All rights reserved.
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
#ifndef AAA_ISPHAL_SRC_V3_ISP_MGR_HELPER_ISPME_TCY_MGR_ISPME_TCY_MGR_H_
#define AAA_ISPHAL_SRC_V3_ISP_MGR_HELPER_ISPME_TCY_MGR_ISPME_TCY_MGR_H_

// Dynamic Algo Header
#include <isp7_fw_me_tcy_dll.h>

#include <ispblocks/IspBlockControls.h>
#include <camera_custom_isp_nvram.h>

#include <memory>

namespace NSIspTuning {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// ISPMETCY Manager
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class IspMeTcyMgr {
 public:
  static std::shared_ptr<IspMeTcyMgr> createInstance(
                                   uint32_t const sensor_idx,
                                   uint64_t const user_id);
  static std::shared_ptr<IspMeTcyMgr> getInstance(
                                   uint32_t const sensor_idx,
                                   uint64_t const user_id);
  virtual MVOID destroyInstance() {}

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Index
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

 private:
  uint32_t m_sensor_index;
  uint64_t m_user_id;
  int32_t  m_debug_log;
  uint8_t m_MeTcyWorkingbuf[FW_ME_TCY_WORKING_BUFFER_SIZE];
  FW_ME_TCY_FST_T m_MeTcyFst;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  ISPMETCY
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  ////
  IspMeTcyMgr(uint32_t const sensor_idx, uint64_t const user_id);

  virtual ~IspMeTcyMgr();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  int32_t fwAlgoCalculateMeTcy(const mtk::isphal::v1_0::IspBlockControl* pCtrl,
                               const isp_fwmetcy_Param* db_data);
};

};  // namespace NSIspTuning

#endif  // AAA_ISPHAL_SRC_V3_ISP_MGR_HELPER_ISPME_TCY_MGR_ISPME_TCY_MGR_H_
