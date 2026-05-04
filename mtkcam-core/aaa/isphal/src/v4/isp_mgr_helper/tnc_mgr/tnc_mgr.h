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
/* MediaTek Inc. (C) 2010. All rights reserved.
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
AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
"AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE
ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
PRINCIPLES.
 ************************************************************************************************/
#ifndef AAA_ISPHAL_SRC_V4_ISP_MGR_HELPER_TNC_MGR_TNC_MGR_H_
#define AAA_ISPHAL_SRC_V4_ISP_MGR_HELPER_TNC_MGR_TNC_MGR_H_

#include <tnc2/tnc2_if.h>
#include <dbg_aaa_common_param.h>  // for MINT32
#include <mtkcam-core/aaahal/ae_mgr/ae_flow_params.h>
#include <isp_tuning_custom.h>

// #include <utils/Mutex.h>

#include <ispblocks/IspBlockControls.h>
#include <camera_custom_isp_nvram.h>
#include <isp_interpolation.h>
#include <ispif_fw_db.h>
#include <MTKC3D.h>
#include <tuning/TuningDataProvider.h>  // IspGroupType_**

#include <memory>

namespace NSIspTuning {
class GmaMgr;
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// TNC Manager
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class TncMgr {
 public:
  static std::shared_ptr<TncMgr> createInstance(
      uint32_t const sensor_idx,
      uint64_t const user_id,
      std::shared_ptr<NSIspTuning::IspTuningCustom> isp_tuning_custom);
  static std::shared_ptr<TncMgr> getInstance(
      uint32_t const sensor_idx,
      uint64_t const user_id);
  virtual void destroyInstance() {}

 public:
  typedef mtk::isphal::v1_0::IspGroupType_TNC GroupType;

 private:
  // common
  uint32_t m_sensor_index;
  uint64_t m_user_id;
  int32_t m_log_en;

  // tnc tone
  tnc2_main_out m_tnc_out;
  tnc2_main_out_cust_gain m_tnc_cust_gain;

  // tone gain
  tnc2_ctrl_out_gain m_tnc_out_gain;
  tone_gain_output m_tone_gain;

  // customize
  bool m_fisheye_support;
  bool m_debugfish_en;
  std::shared_ptr<NSIspTuning::IspTuningCustom> m_ispTuningCustom;

  // color
  uint16_t mColorVer;
  bool m_bSmoothColor_FirstTimeBoot;
  MTKC3D* m_pC3dAlgo;

  // In special menu mode, use different GGM curve for preview/record
  std::shared_ptr<NSIspTuning::GmaMgr> pGmaMgr;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  ////
  TncMgr(uint32_t const sensor_idx, uint64_t const user_id,
         std::shared_ptr<NSIspTuning::IspTuningCustom> isp_tuning_custom);

  virtual ~TncMgr();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  void fwAlgoCalculate_TNCS(mtk::isphal::v1_0::IspBlockControl* pCtrl,
                            bool bRGBbin,
                            mtk_img_uapi_regmap_raw_tncs* pTNCS_Reg,
                            mtk_img_uapi_tncs_param_prot* pTNCS_Param);

  void fwAlgoCalculate_TNC(mtk::isphal::v1_0::IspBlockControl* pCtrl,
                           mtk_img_uapi_regmap_raw_tnc* pTNC_Reg);

  inline tone_gain_output* getLatest_ToneGain() {return &m_tone_gain;}

  inline int32_t getLatest_GtmCurrGain() {return m_tnc_out.gtm_curr_gain;}

  inline tnc2_main_out_cust_gain getLatest_CustTncGain() {
    return m_tnc_cust_gain;
  }

  void getGTM_Curve(int32_t* pGTM_Curve);

  void fwAlgoCalculateCOLOR(mtk::isphal::v1_0::IspBlockControl* pCtrl,
                        uint32_t u4TNC_C3D_EN,    // C3D enable
                        ISP_COLOW_FW_FUNCTION_DB_PARAM_T& color_hw_param,
                        mtk_img_uapi_regmap_raw_tnc* p_reg);  // write to TNC HW

 private:
  void dumpTNC_Statistic(uint32_t u4dump_module,
                         mtk::isphal::v1_0::IspBlockControl* pCtrl);

  void set_tncs_db_key(mtk::isphal::v1_0::IspBlockControl* pCtrl);

  void set_tncs_fd_info(tnc2_tncs_main_in_fd& fd_info,
                        mtk::isphal::v1_0::IspBlockControl* pCtrl);

  void set_tnc_db_key(mtk::isphal::v1_0::IspBlockControl* pCtrl);

  void set_tnc_ae_info(tnc2_main_in_ae& ae_info,
                       mtk::isphal::v1_0::IspBlockControl* pCtrl);

  void set_tnc_fd_info(tnc2_main_in_fd& fd_info,
                       mtk::isphal::v1_0::IspBlockControl* pCtrl);

  void check_tncs_mw_info(mtk::isphal::v1_0::IspBlockControl* pCtrl);

  void check_tnc_mw_info(mtk::isphal::v1_0::IspBlockControl* pCtrl);
};
};      // namespace NSIspTuning
#endif  // AAA_ISPHAL_SRC_V4_ISP_MGR_HELPER_TNC_MGR_TNC_MGR_H_"
