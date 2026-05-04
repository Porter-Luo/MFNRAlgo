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

/**
 * @file awb_mgr_if.h
 * @brief AWB manager interface
 */

#ifndef AAA_AWB_MGR_ISP_70_INCLUDE_AWB_MGR_IF_H_
#define AAA_AWB_MGR_ISP_70_INCLUDE_AWB_MGR_IF_H_

// getPropInt
#include <mtkcam-core/aaa/aaahal/source/Hal3A/utils/property_utils.h>
#include <awb_custom_types.h>
#include <camera_custom_awb_nvram.h>
#include <camera_custom_awb_sync_nvram.h>
#include <awb_custom.h>
#include <vector>
// feature db
#include "hardware/libcamera_3a/libcommon_lib/lib3a.feature/aaa_feature/include/feature_ctrl_if.h"

typedef enum {
  AWBCtrl_Init,
  AWBCtrl_Uninit,
  AWBCtrl_Start,
  AWBCtrl_Stop,
  AWBCtrl_PrepareConfigInfo,
  AWBCtrl_Config,
  AWBCtrl_PostConfig,
  AWBCtrl_SetParam,
  AWBCtrl_DoCalculation,
  AWBCtrl_DoPostCalculation,
  AWBCtrl_GetResult,
  AWBCtrl_GetStaticInfo,
  AWBCtrl_CustomStart = 32,
  AWBCtrl_SetCustomParam,
  AWBCtrl_SetCustomCalcInfo,
  AWBCtrl_SetCustomFlashCalcInfo,
  AWBCtrl_DoCustomResume,
  AWBCtrl_GetSkipFlashCalc
} eAWBCtrl;

typedef enum {
  E_AWBCTRL_SET_AWBSTATINFO = 0,
  E_AWBCTRL_GET_AWBSTATINFO,
  E_AWBCTRL_SET_POSTGAINLOCK,
  E_AWBCTRL_GET_AWBOUTPUT,
  E_AWBCTRL_GET_AWBPARENTSTAT,
  E_AWBCTRL_GET_AAOCONFIG,
  E_AWBCTRL_GET_MOCKMODEAAOCONFIG,
  E_AWBCTRL_SET_APPLYAWB,
  E_AWBCTRL_BACKUP,
  E_AWBCTRL_RESTORE,
  E_AWBCTRL_SET_MULTISTAT,
  E_AWBCTRL_DO_MULTIWB,
  E_AWBCTRL_SET_AIAWB,
  E_AWBCTRL_REMAP_MULTIWB,
  E_AWBCTRL_RESET_MULTISTAT,
  E_AWBCTRL_AI_INIT,
  E_AWBCTRL_GET_SYNCINFO,
  E_AWBCTRL_GET_AWBTHREAD_STATUS,
  E_AWBCTRL_GET_AIGAINIT_STATUS,
  E_AWBCTRL_GET_MOCKMODE_STATUS,
  E_AWBCTRL_MAX = 100
} EAWBctrl_enum;

// namespace NS3Av3
// {
/* class IAWBInitPara
{
  int aaoW;
  int aaoH;
}; */

static int32_t m_i4SensorIdx = 0;

class IAwbMgr {
  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Ctor/Dtor.
  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  IAwbMgr(IAwbMgr const&);
  IAwbMgr& operator=(IAwbMgr const&);

 public:
  IAwbMgr() {}
  ~IAwbMgr() {}

  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Operations.
  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  static IAwbMgr& GetInstance();
  int32_t Init(uint32_t sensor_idx,
               const awb_init_info_t& awb_init_info);
  int32_t Uninit(uint32_t sensor_idx,
                 const awb_uninit_info_t& awb_uninit_info);
  int32_t Start(uint32_t sensor_idx,
                const awb_start_info_t& awb_start_info);
  int32_t Stop(uint32_t sensor_idx,
               const awb_stop_info_t& awb_stop_info);
  int32_t PrepareConfigInfo(uint32_t sensor_idx,
                            const awb_config_info_t& awb_config_info,
                            awb_pre_config_info_t* awb_pre_config_info);
  int32_t Config(uint32_t sensor_idx,
                 const awb_config_info_t& awb_config_info);
  int32_t PostConfig(uint32_t sensor_idx,
                     const awb_input_info_t& awb_input_info);
  int32_t SetParam(uint32_t sensor_idx,
                   const awb_input_info_t& awb_input_info);
  int32_t DoCalculation(uint32_t sensor_idx,
                        const awb_calc_info_t& awb_calc_info);
  int32_t DoPostCalculation(uint32_t sensor_idx,
                            const awb_post_calc_info_t& awb_post_calc_info);
  int32_t GetResult(uint32_t sensor_idx, std::vector<uint8_t>* const output);
  int32_t AWBCtrl(uint32_t sensor_idx,
                  EAWBctrl_enum cmd, void* p_in, void* p_out);
  int32_t GetStaticInfo(uint32_t sensor_idx,
                        awb_static_info* static_info);
  int32_t SetCustomParam(uint32_t sensor_idx, void* param);
  int32_t SetCustomExtendParam(uint32_t sensor_idx, void* param);
  int32_t SetCustomFlashCalcParam(uint32_t sensor_idx, void* param);
  int32_t DoCustomResume(uint32_t sensor_idx, void* param);
  int32_t GetSKipFlashCalc(uint32_t sensor_idx, bool* param);
  int32_t SendAWBCtrl(eAWBCtrl ctrl_enum,
                      void* ctrl_in, int size_in,
                      void* ctrl_out, int size_out);

  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  CCT feature
  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  int32_t CCTOPAWBEnable(uint32_t sensor_idx);
  int32_t CCTOPAWBDisable(uint32_t sensor_idx);
  int32_t CCTOPAWBGetEnableInfo(uint32_t sensor_idx,
                                int32_t* a_pEnableAWB,
                                uint32_t* a_pOutLen);
  int32_t CCTOPAWBGetAWBGain(uint32_t sensor_idx,
                             void* a_pAWBGain,
                             uint32_t* a_pOutLen);
  int32_t CCTOPAWBSetAWBGain(uint32_t sensor_idx, void* a_pAWBGain);
  int32_t CCTOPAWBApplyNVRAMParam(
      uint32_t sensor_idx,
      void* a_pAWBNVRAM,
      uint32_t u4CamScenarioMode = 0);
  int32_t CCTOPAWBGetNVRAMParam(uint32_t sensor_idx,
                                void* a_pAWBNVRAM,
                                uint32_t* a_pOutLen);
  int32_t CCTOPAWBGetNVRAMParam(uint32_t sensor_idx,
                                uint32_t scenario_idx,
                                void* a_pAWBNVRAM);
  int32_t CCTOPAWBSaveNVRAMParam(uint32_t sensor_idx);
  int32_t CCTOPAWBSetAWBMode(uint32_t sensor_idx, int32_t a_AWBMode);
  int32_t CCTOPAWBGetAWBMode(uint32_t sensor_idx,
                             int32_t* a_pAWBMode,
                             uint32_t* a_pOutLen);
  int32_t CCTOPAWBGetLightProb(uint32_t sensor_idx,
                               void* a_pAWBLightProb,
                               uint32_t* a_pOutLen);
  int32_t CCTOPAWBBypassCalibration(uint32_t sensor_idx,
                                    bool bBypassCalibration);
  int32_t CCTOPFlashAWBApplyNVRAMParam(uint32_t sensor_idx,
                                       void* a_pFlashAWBNVRAM);
  int32_t CCTOPFlashCalibrationSaveNVRAMParam(uint32_t sensor_idx);
  int32_t CCTOPAWBApplyK71NVRAMParam(uint32_t sensor_idx, void* a_pAWBNVRAM);
};

typedef struct awb_Unit {
    int32_t type;
    void *data;
    int32_t size;
} awb_Unit;

typedef struct awb_Group {
    int32_t number;
    awb_Unit *units;
} awb_Group;
//};  //  namespace NS3Av3
#endif  // AAA_AWB_MGR_ISP_70_INCLUDE_AWB_MGR_IF_H_
