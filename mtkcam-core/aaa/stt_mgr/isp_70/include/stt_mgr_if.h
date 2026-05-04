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
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGMENT.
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
 * @file stt_mgr_if.h
 * @brief STT manager interface
 */

#ifndef AAA_STT_MGR_ISP_70_INCLUDE_STT_MGR_IF_H_
#define AAA_STT_MGR_ISP_70_INCLUDE_STT_MGR_IF_H_

#include <stt_custom.h>
#include <memory>  // for unique_ptr<>
#include <vector>

typedef enum {
  SttCtrl_Init,
  SttCtrl_Uninit,
  SttCtrl_Start,
  SttCtrl_Stop,
  SttCtrl_Config,
  SttCtrl_SetParam,
  SttCtrl_DoCalculation,
  SttCtrl_GetResult,
  SttCtrl_SetStatPtr,
  SttCtrl_OfflineCalculate,
  SttCtrl_LightWeightReConfig,
  SttCtrl_SetCustomCalcInfo = 32,
  SttCtrl_SetCustomExtendStats
} eSttCtrl;

typedef struct {
  void* pHLSAddr;
  const void* pAAOAddr;
  const void* pAAHOAddr1;
  const void* pAAHOAddr2;
  const void* pAAHOAddr3;
  const void* pTSFOAddr;
  const void* pLTMSOAddr;
  bool bIsReliable;
  uint64_t u8HwTimeStamp;
  uint64_t u8DriverFrameId;
  uint32_t u4SttCount;
  uint32_t u4HwMagicNum;
  uint32_t u4FlashState;
  uint32_t u4HLSBufSize;
  uint32_t u4AAOBufSize;
  uint32_t u4AAHOBufSize;
  uint32_t u4TSFOBufSize;
  uint32_t u4LTMSOBufSize;
} STT_STAT_PTR_INPUT;


class ISttMgr {
  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Ctor/Dtor.
  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  ISttMgr(ISttMgr const&);
  ISttMgr& operator=(ISttMgr const&);

 public:
  ISttMgr() {}
  ~ISttMgr() {}

  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Operations.
  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  static ISttMgr& GetInstance();
  int32_t Init(uint32_t sensor_idx,
               const stt_init_info& stt_init_info);
  int32_t Uninit(uint32_t sensor_idx,
                 const stt_uninit_info& stt_uninit_info);
  int32_t Start(uint32_t sensor_idx,
                const stt_start_info& stt_start_info);
  int32_t Stop(uint32_t sensor_idx,
               const stt_stop_info& stt_stop_info);
  int32_t Config(uint32_t sensor_idx,
                 const stt_config_info& stt_config_info);
  int32_t SetParam(uint32_t sensor_idx,
                   const stt_input_info& stt_input_info);
  int32_t DoCalculation(uint32_t sensor_idx,
                        const stt_calc_info& stt_calc_info);
  int32_t GetResult(uint32_t sensor_idx,
                    std::unique_ptr<std::vector<uint8_t>>& output);
  int32_t SetStatPtr(uint32_t sensor_idx,
                     void* pStatBuf);
  int32_t SendSttCtrl(eSttCtrl ctrl_enum,
                      void* ctrl_in, int size_in,
                      void* ctrl_out, int size_out);
  int32_t OfflineCalculate(uint32_t sensor_idx,
                           offline_stat_info& stt_offline_info);
  int32_t LightWeightReConfig(uint32_t sensor_idx,
                 const stt_config_info& stt_config_info);
  int32_t SetCustomExtendParam(uint32_t sensor_idx, void* param);
  int32_t SetCustomExtendStats(uint32_t sensor_idx, void* param);
};

typedef struct stt_Unit {
    int type;
    void *data;
    int size;
} stt_Unit;

typedef struct stt_Group {
    int number;
    stt_Unit *units;
} stt_Group;
#endif  // AAA_STT_MGR_ISP_70_INCLUDE_STT_MGR_IF_H_
