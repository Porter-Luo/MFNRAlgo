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
 * @file af_mgr.h
 * @brief AF manager, do focusing for raw sensor.
 */
#ifndef AAA_COMMON_AF_MGR_ISP71_AF_CXU_AF_CXU_PARAM_H_
#define AAA_COMMON_AF_MGR_ISP71_AF_CXU_AF_CXU_PARAM_H_

#ifdef __cplusplus
extern "C" {
#endif  // #ifdef __cplusplus
#include <af_algo_if.h>
#include <af_param.h>
#ifdef __cplusplus
}  // extern "C" {
#endif  // #ifdef __cplusplus

#include <af_mgr_if.h>

#ifndef MFALSE
#define MFALSE 0
#endif
#ifndef MTRUE
#define MTRUE 1
#endif

typedef uint64_t MUINT64;
typedef unsigned int MUINT32;
typedef uint16_t MUINT16;
typedef unsigned char MUINT8;

typedef int64_t MINT64;
typedef signed int MINT32;
typedef int16_t MINT16;
typedef signed char MINT8;

typedef int MBOOL;
typedef float MFLOAT;
typedef double MDOUBLE;
typedef void MVOID;

// output hw config
typedef struct AFHwCfgOutput_t {
  bool isChanged;
  int32_t newConfigNum;

  int32_t roi_x;
  int32_t roi_y;
  int32_t roi_w;
  int32_t roi_h;
  int32_t blk_num_x;
  int32_t blk_num_y;
  int32_t blk_pixel_x;
  int32_t blk_pixel_y;

  int32_t th_r_sat;
  int32_t th_g_sat;
  int32_t th_b_sat;
  int32_t th_h0_filter;
  int32_t th_h1_filter;
  int32_t th_h2_filter;
  int32_t th_v_filter;

  int32_t sel_fir_type;
  int32_t sel_iir_type;
  int32_t sgg[7];
} AFHwCfgOutput_T;

// DB-flow
typedef struct AFTuningInfo_t {
  int32_t sensorDrvId;
  int32_t sensorMode;
  int32_t custom_00;
  int32_t project;
  int32_t action;
  int32_t app;
  int32_t cam_module;
} AFTuningInfo_T;

typedef struct AFTuningSet_t {
  int32_t isValid;
  af_TuningParam easytuning;
  af_TuningParam common;
  af_TuningParam calitable;
  af_TuningParam hybrid_coefs1;
  af_TuningParam temp_err;
  af_TuningParam zo_effect;
  af_TuningParam dual_af_coefs1;
  af_TuningParam pdaf_coefs;
} AFTuningSet_T;

// structure for afmgr::config()
typedef struct ConfigAFInput_t {
  af_HwInitInputV2 initHWConfigInput;
  af_ConfigV2 initHWConfigData;
} ConfigAFInput_T;
typedef struct ConfigAFOutput_t {
  af_ConfigV2 initHWConfigOutput;
  // AFHwCfgOutput_T resConfig;
} ConfigAFOutput_T;

// structure for afmgr::process()
typedef struct AlgoCommand_t {
  uint32_t requestNum;
  af_AlgoModeEnum afLibMode;
  int32_t mfPos;
  eAFControl eLockAlgo;  // idle/lock/unlock
  bool bTrigger;
  bool bCancel;
  bool bTargetAssistMove;
  int32_t isSkipAf;
} AlgoCommand_T;

#define COMMAND_CLEAR(command)          \
  command.requestNum = -1;              \
  command.afLibMode = AF_ALGO_MODE_NUM; \
  command.mfPos = -1;                   \
  command.eLockAlgo = AfCommand_Idle;   \
  command.bTrigger = MFALSE;            \
  command.bCancel = MFALSE;             \
  command.bTargetAssistMove = MFALSE;   \
  command.isSkipAf = 0;

// structure for afmgr::start()
typedef struct StartAFInput_t {
  AlgoCommand_T initAlgoCommand;
  af_InitInputV2 initAlgoInput;
  af_ConfigV2 initAlgoCfg;
  af_Nvram initAlgoNvram;  // to be removed
} StartAFInput_T;

typedef struct StartAFOutput_t {
  af_InitOutputV2 initAlgoOutput;
} StartAFOutput_T;

typedef struct DoAFInput_t {
  AlgoCommand_T algoCommand;  // algo command
  af_HandleInputV2 afInput;   // algo input
  af_SetupAfoInputV2 afSetupAfoInput;
  af_AssistInfoV2 afPdInfo;
  af_AssistInfoV2 afAiInfo;
  af_AssistMultiDepthInfoV2 afMdInfo;
  MUINT8* awb_buf_addr;
  uint32_t* ot_map_addr;
  af_AiaaaInfo aiSeg;
} DoAFInput_T;

typedef struct DoAFOutput_t {
  af_HandleOutputV2 afOutput;  // algo output
  af_ConfigV2 afHandleCfg;
  // AFHwCfgOutput_T resConfig;
  af_HandleDebugOutputV2 afDebugOutput;

  af_LensInfo curLensInfo;  // vcm output
  uint64_t mvLensTS;        // vcm output
} DoAFOutput_T;

typedef struct GetPdBlockInput_t {
  int32_t inWinBufSz;
  int32_t inAfRoiNum;  // number of inAfRoi
  af_PdBlockRoi inAfRoi[3];
  af_FdInfo inFdInfo;
} GetPdBlockInput_T;

typedef struct GetPdBlockOutput_t {
  int32_t outWinNum;  // number of outWin
  af_PdBlockRoi outWins[36];
} GetPdBlockOutput_T;

#endif  // AAA_COMMON_AF_MGR_ISP71_AF_CXU_AF_CXU_PARAM_H_
