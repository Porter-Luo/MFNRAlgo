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
#ifndef AAA_ISPHAL_SRC_V4_ISP_MGR_HELPER_ISPLSC_MGR_ISPLSC_MGR_H_
#define AAA_ISPHAL_SRC_V4_ISP_MGR_HELPER_ISPLSC_MGR_ISPLSC_MGR_H_

#include <stdint.h>

#include <BasicModule/auto/isp/isp_db_Type.h>
#include <Log_util.h>
#include <camsys/mtk_cam_metabuf.h>  // metabuffer
#include <imgsys/mtk_img_metabuf.h>  // metabuffer
#include <ispblocks/IspBlockControls.h>
#include <isphalimp/utils/Log.h>         // MTKISPHAL_LOG
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP
#include <mtkcam-core/utils/mapping_mgr/idx_cache.h>


#include <ShadingTblTransform.h>
#include <fw_ra/fw_ra.h>

#include <isplsc_mgr/isplsc_mgr_custom.h>

#include <memory>

#define DEFAULT_UPDATE_RATE 3

namespace NSIspTuning {

typedef struct {
  mtk::isphal::v1_0::IspBlockControl* ctrl;
  isp_tsfplus_Param& tsfParaExt;
  isp_lscen_Param& lscEn;
  isp_lscpara_Param& lscPara;
  isp_tsfparatbl_Param& tsfPara;
  uint8_t* lscTbl;
  uint32_t xBlockNum;
  uint32_t yBlockNum;
  IDXCACHE_STAGE e_stage;
  int32_t swTopCnsEn;
  uint8_t* tsfso_r1;
  mtk::isphal::v1_0::TemporalSmoothInfo temp_smooth_info;
  uint8_t* tsf_prior2_gain;
} CALC_ISP_SHADING_TABLE_INPUT_T;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// ISP LSC Manager
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class IspLscMgr {
 public:
  static std::shared_ptr<IspLscMgr> createInstance(uint32_t const sensor_idx,
                                                   uint64_t const user_id);
  static std::shared_ptr<IspLscMgr> getInstance(uint32_t const sensor_idx,
                                                uint64_t const user_id);
  virtual void destroyInstance() {}

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Index
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

 private:
  uint32_t m_sensor_index;
  uint64_t m_user_id;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  ISP LSC Manager
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  ////
  explicit IspLscMgr(uint32_t const sensor_idx, uint64_t const user_id)
      : m_sensor_index(sensor_idx),
        m_user_id(user_id),
        m_debug(false),
        m_logEnAlg(mtk::isphal::GET_PROP("vendor.debug.tsf_utility.log", 0)),
        m_eSensorMode(-1),
        m_stepCountOfUpdateRate(DEFAULT_UPDATE_RATE),
        m_curStep(DEFAULT_UPDATE_RATE),
        m_pIspLscMgrCustom(nullptr),
        m_previousTbl{},
        m_shadingData() {
    m_debug = mtk::isphal::GET_PROP("vendor.debug.isp.lsc_mgr.log", 0);
    m_pIspLscMgrCustom = IspLscMgrCustom::createInstance(sensor_idx, user_id);
    HAL_LLSUD1("pIspLscMgrCustom(%p)", m_pIspLscMgrCustom);
    INdd* ndd = INdd::getInstance();
    if (ndd && ndd->is_enable_ndd()) {
      m_out_info = std::make_unique<TSF_PLUS_OUTINFO>();
    }
  }

  virtual ~IspLscMgr() {
    m_eSensorMode = -1;
    m_stepCountOfUpdateRate = DEFAULT_UPDATE_RATE;
    m_curStep = DEFAULT_UPDATE_RATE;
  }

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  isp_fwra_out fwAlgocalculateRA(
      FW_RA_INPUT_INFO_T& fwRaInput,
      mtk::isphal::v1_0::IspBlockControl* ctrl,
      IDXCACHE_STAGE e_stage = NSIspTuning::IDXCACHE_STAGE_P1);
  void updateTable(CALC_ISP_SHADING_TABLE_INPUT_T& input);

 private:
  void calculateTSFPLUSP1(CALC_ISP_SHADING_TABLE_INPUT_T& input);
  void calculateTSFPLUSP2(CALC_ISP_SHADING_TABLE_INPUT_T& input);
  void fwAlgoCalculateTSFPLUS(CALC_ISP_SHADING_TABLE_INPUT_T& input,
                              TSF_PLUS_CONF& tsf_plus_struct);
  void fwAlgoCalculateP2Crop(CALC_ISP_SHADING_TABLE_INPUT_T& input,
                             TSF_PLUS_CONF& tsf_plus_struct);
  bool m_debug;
  bool m_logEnAlg;
  int32_t m_eSensorMode;
  uint32_t m_stepCountOfUpdateRate;
  uint32_t m_curStep;
  IspLscMgrCustom* m_pIspLscMgrCustom;
  std::array<uint8_t, MTK_IMG_LSCI_TABLE_SIZE> m_previousTbl;
  NVRAM_CAMERA_SHADING_STRUCT m_shadingData;
  std::unique_ptr<TSF_PLUS_OUTINFO> m_out_info = nullptr;
};

};  // namespace NSIspTuning

#endif  // AAA_ISPHAL_SRC_V4_ISP_MGR_HELPER_ISPLSC_MGR_ISPLSC_MGR_H_
