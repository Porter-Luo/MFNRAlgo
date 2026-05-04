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
#ifndef AAA_ISPHAL_SRC_V4_ISP_MGR_HELPER_AI_COLOR_MGR_AI_COLOR_MGR_H_
#define AAA_ISPHAL_SRC_V4_ISP_MGR_HELPER_AI_COLOR_MGR_AI_COLOR_MGR_H_

#include <camera_custom_isp_nvram.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/odt/IOnDeviceTuning.h>
#include <stdint.h>

#include <ispblocks/IspBlockControls.h>
#include <tuning/TuningDataProviderAuxStruct.h>
#include <fw_aics/fw_aics.h>
#include <fw_aicolor/fw_aicolor.h>
#include <ai_color_mgr/ai_color_test_data.h>

#include <memory>

// using namespace NSIspTuning;

namespace NSIspTuning {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// AI Color Manager
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class AiColorMgr {
 public:
  static std::shared_ptr<AiColorMgr> createInstance(
                                uint32_t const sensor_idx,
                                uint64_t const user_id);
  static std::shared_ptr<AiColorMgr> getInstance(
                                uint32_t const sensor_idx,
                                uint64_t const user_id);
  virtual void destroyInstance() {}

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Index
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

 private:
  uint32_t m_sensor_index;
  uint64_t m_user_id;
  int m_fwaicsEnable;
  int m_fwaicolorEnable;
  mtk_img_uapi_regmap_raw_csmc m_csmsRegHistory;
  mtk_img_uapi_regmap_raw_csmc m_vcsmsRegHistory;
  ISP_AICOLOR_PRV_INFO m_vaicolorYhsHistory;
  VAICOLOR_CONF_INFO m_vaicolorConfHistory;
  VAICOLOR_TGT_OFST_INFO m_vaicolorTgtOfstHistory;
#if EN_CSMCS_D1
  mtk_img_uapi_regmap_raw_csmcs m_csmcsRegHistory;
  mtk_img_uapi_regmap_raw_csmcs m_vcsmcsRegHistory;
  VAICS_OBJ_WEI_INFO m_aicsWeightHistory;
  VAICS_OBJ_WEI_INFO m_vaicsWeightHistory;
  VAICS_FD_INFO m_aicsFDHistory;
  VAICS_FD_INFO m_vaicsFDHistory;
#endif
  bool m_isAicsFirstTime;
  bool m_isAicolorFirstTime;
  int32_t m_debug_log;
  int32_t m_useAisegTestData;

 public:
  AiColorMgr(uint32_t const sensor_idx, uint64_t const user_id);

  virtual ~AiColorMgr() {}

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

#if EN_CSMCS_D1

 public:
  void fwAlgocalculateAICS(mtk::isphal::v1_0::IspBlockControl* ctrl,
                           CSMCS_DB_PARAM_T& db_data,
                           mtk_img_uapi_regmap_raw_csmcs* p_regs);
  void fwAlgocalculateVAICS(mtk::isphal::v1_0::IspBlockControl* ctrl,
                           CSMCS_DB_PARAM_T& db_data,
                           mtk_img_uapi_regmap_raw_csmcs* p_regs);

 private:
  bool isCsmcsDbNull(const CSMCS_DB_PARAM_T& db_data);
  void logAicsInput(const AICS_IN_STRUCT& aics_in);
  void logVaicsWeight(const VAICS_OBJ_WEI_INFO& vaicsWeight);
  void NDD_AICS(mtk::isphal::v1_0::IspBlockControl* ctrl);
  void ODT_AICS(mtk::isphal::v1_0::IspBlockControl* ctrl);
  void readODT(const NSCam::TuningUtils::mtk_tuning_cfg_info& fileCfg,
               uint32_t size, void* buffer);
  AICS_INFO queryAicsInfo(mtk::isphal::v1_0::IspBlockControl* ctrl);
  AISEG_INFO queryAisegInfo(mtk::isphal::v1_0::IspBlockControl* ctrl);
  AICS_ISP_DB_INDEX queryAicsDbIndex(CSMCS_DB_PARAM_T& db_data);
  uint8_t* queryCsmci(mtk::isphal::v1_0::IspBlockControl* ctrl);
#endif

 public:
  void fwAlgocalculateAICOLOR(mtk::isphal::v1_0::IspBlockControl* ctrl,
                              CSMC_DB_PARAM_T& db_data,
                              mtk_img_uapi_regmap_raw_csmc* p_regs);

 private:
  bool isCsmcDbNull(const CSMC_DB_PARAM_T& db_data);
  AICOLOR_ISP_DB_INDEX queryAicolorDbIndex(CSMC_DB_PARAM_T& db_data);
  uint32_t* queryCsmcso(mtk::isphal::v1_0::IspBlockControl* ctrl);
  VAICOLOR_WEI_INFO getWeightInfo(mtk::isphal::v1_0::IspBlockControl* ctrl);
  VAICOLOR_FD_INFO getFDInfo(mtk::isphal::v1_0::IspBlockControl* ctrl);
  void logAiColorInput(const AICOLOR_IN_STRUCT& aicolor_in);
  void NDD_AICOLOR(mtk::isphal::v1_0::IspBlockControl* ctrl);
};

};  // namespace NSIspTuning

#endif  // AAA_ISPHAL_SRC_V4_ISP_MGR_HELPER_AI_COLOR_MGR_AI_COLOR_MGR_H_
