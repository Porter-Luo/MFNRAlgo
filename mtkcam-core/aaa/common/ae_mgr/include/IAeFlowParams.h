/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited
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
#ifndef AAA_COMMON_AE_MGR_INCLUDE_IAEFLOWPARAMS_H_
#define AAA_COMMON_AE_MGR_INCLUDE_IAEFLOWPARAMS_H_

/* AE flow */
#include <ae_mgr/common_types.h>

/* AE algo */
#include <ae_algo_if.h>
#include <ae_pipe_if.h>

/* std */
#include <sys/stat.h>
#include <stdlib.h>
#include <array>
#include <memory>

#if defined(PLATFORM_ISP7S)
  #define AE_ALGO_INFO ae_algo_info_v7_s
#else
  #define AE_ALGO_INFO ae_algo_info_v7_0
#endif
#define AE_ALGO_EXIF ae_algo_exif_v7_0

typedef enum {
  E_AE_ALGO_CPU_DEFAULT = 0,  // [CPU DFT AE algo]
  E_AE_ALGO_CPU_CUSTOM        // [CCU CUS AE algo]
} E_AE_ALGO_TYPE_T;

typedef enum {
  E_AE_FLOW_CPU_TRIGGER_FRAME_INFO_UPDATE = 0,
  E_AE_FLOW_CPU_TRIGGER_ONCH_INFO_UPDATE,
  E_AE_FLOW_CPU_TRIGGER_ALGO_CALCULATE
} E_AE_FLOW_CPU_TRIGER_T;

typedef enum {
  //    E_AE_FLOW_CPU_RESTORE_WAIT = 0,
  //    E_AE_FLOW_CPU_TG_RETURN,
  //    E_AE_FLOW_CPU_TG_VALID,
  //    E_AE_FLOW_CPU_ADB_UPDATE,
  //    E_AE_FLOW_CPU_ADB_LOCK,
  //    E_AE_FLOW_CPU_ADB_EXP,
  //    E_AE_FLOW_CPU_ADB_AFE,
  //    E_AE_FLOW_CPU_ADB_ISP,
  //    E_AE_FLOW_CPU_CYCLECOUNT_VALID
} E_AE_FLOW_CPU_STATUS_T;

// +++ pipe relative

typedef struct {
  ae_pipe_init_common mInitDataCommon;
  ae_pipe_init_ctrl mInitDataCtrl;
  ae_pipe_init_nvram mInitDataNvram;
} AE_FLOW_PIPE_INIT;

typedef struct {
  ae_pipe_pf_common mPfDataCommon;
  // ae_pipe_pf_ctrl mPfDataCtrl;
  ae_pipe_pf_dbg mPfDataDbg;
  // ae_pipe_pf_info mPfDataPipe;
  // ae_pipe_pf_cust mPfDataCust;
} AE_FLOW_PIPE_PER_FRAME;

typedef struct {
  // ae_pipe_rt_common mRtDataCommon;
  // ae_pipe_rt_ctrl mRtDataCtrl;
  ae_pipe_rt_nvram mRtDataNvram;
} AE_FLOW_PIPE_RUN_TIME;

typedef struct {
  ae_pipe_main_in_common mMainInDataCommon;
  ae_pipe_main_in_stat mMainInDataStat;
  ae_pipe_main_in_hqc mMainInDataHqc;
} AE_FLOW_PIPE_MAIN_IN;

typedef struct {
  ae_pipe_main_out_info mMainOutDataInfo;
} AE_FLOW_PIPE_MAIN_OUT;

typedef struct {
  ae_ext_pipe_common mExtPipeCommon;
  ae_ext_pipe_ctrl_in mExtPipeCtrlIn;
  ae_ext_pipe_nvram_in mExtPipeNvramIn;
  ae_ext_pipe_stat_in mExtPipeStatIn;
  // ae_ext_pipe_pf_stat mExtPipePfStat;
  // ae_ext_pipe_face_in mExtPipeFaceIn;
  // ae_ext_pipe_aisa_in mExtPipeAISAIn;
  // ae_ext_pipe_aifa_in mExtPipeAIFAIn;
  // ae_ext_pipe_color_in mExtPipeColorIn;
} AE_FLOW_PIPE_EXT_IN;

typedef struct {
  AE_FLOW_PIPE_INIT mPipeInitData;
  AE_FLOW_PIPE_RUN_TIME mPipeInitRunTimeInfo;
} AE_FLOW_PIPE_INIT_INFO_T;

typedef struct {
  ae_pipe_para_unit PipeInitInfo[AE_PIPE_INIT_ITEM_MAX];
  ae_pipe_para_group PipeInitInfoGroup;
  ae_pipe_para_unit PipeInitRunTimeInfo[AE_PIPE_RUN_TIME_ITEM_MAX];
  ae_pipe_para_group PipeInitRunTimeInfoGroup;
} AE_FLOW_PIPE_INIT_GROUP_T;

typedef struct {
  AE_FLOW_PIPE_PER_FRAME mPipePerframeInfo;
  AE_FLOW_PIPE_RUN_TIME mPipeRunTimeInfo;
  AE_FLOW_PIPE_MAIN_IN mPipeMainIn;
  AE_FLOW_PIPE_EXT_IN mPipeExtIn;
} AE_FLOW_PIPE_CALCULATE_INFO_T;

typedef struct {
  ae_pipe_para_unit PipePerframeInfo[AE_PIPE_PER_FRAME_ITEM_MAX];
  ae_pipe_para_group PipePerframeInfoGroup;
  ae_pipe_para_unit PipeRunTimeInfo[AE_PIPE_RUN_TIME_ITEM_MAX];
  ae_pipe_para_group PipeRunTimeInfoGroup;
  ae_pipe_para_unit PipeMainInInfo[AE_PIPE_MAIN_ITEM_MAX];
  ae_pipe_para_group PipeMainInInfoGroup;
  AE_ALGO_COMMON_INFO PipeExtInInfo[AE_EXT_PIPE_ITEM_MAX];
  AE_ALGO_COMMON_GROUP PipeExtInGroup;
} AE_FLOW_PIPE_CALCULATE_GROUP_T;

typedef struct {
  AE_FLOW_PIPE_MAIN_IN mPipeMainIn;
} AE_FLOW_PIPE_HQC_INFO_T;

typedef struct {
  ae_pipe_para_unit PipeMainInInfo[AE_PIPE_MAIN_ITEM_MAX];
  ae_pipe_para_group PipeMainInInfoGroup;
  ae_pipe_para_unit PipeMainOutInfo[AE_PIPE_MAIN_ITEM_MAX];
  ae_pipe_para_group PipeMainOutInfoGroup;
} AE_FLOW_PIPE_HQC_GROUP_T;

// ---

typedef struct {
  ae_algo_init_common mInitDataCommon;
  ae_algo_init_ctrl mInitDataCtrl;
  ae_algo_init_ext_func mInitDataExtFunc;
  ae_algo_init_nvram mInitDataNvram;
} AE_FLOW_ALGO_INIT;

typedef struct {
  ae_ext_exp_common mExpDataCommon;
  ae_ext_exp_ctrl_in mExpDataCtrl;
  ae_ext_exp_device_in mExpDataDevice;
  ae_ext_exp_flk_in mExpDataFlk;
  ae_ext_exp_pline_in mExpDataPline;
  ae_ext_exp_stagger_in mExpDataStagger;
} AE_FLOW_ALGO_EXT_EXP_IN;

typedef struct {
  ae_ext_mshot_common mMshotDataCommon;
  ae_ext_mshot_nvram_in mMshotDataNvram;
  ae_ext_mshot_device_in mMshotDataDevice;
  ae_ext_mshot_flk_in mMshotDataFlk;
  ae_ext_mshot_face mMshotDataFace;
  ae_ext_mshot_stat_in mMshotDataStat;
  ae_ext_mshot_refer_in mMshotDataRefer;
} AE_FLOW_ALGO_EXT_MSHOT_IN;

typedef struct {
  AE_FLOW_ALGO_EXT_EXP_IN mExtExpInData;
  AE_FLOW_ALGO_EXT_MSHOT_IN mExtMshotInData;
} AE_FLOW_CPU_EXT_INFO_T;

typedef struct {
  AE_ALGO_COMMON_INFO ExtInInfo[AE_EXT_EXP_ITEM_MAX];
  AE_ALGO_COMMON_GROUP ExtInGroup;
  AE_ALGO_COMMON_INFO ExtOutInfo[AE_EXT_EXP_ITEM_MAX];
  AE_ALGO_COMMON_GROUP ExtOutGroup;
} AE_FLOW_CPU_EXT_GROUP_T;

typedef struct {
  AE_ALGO_COMMON_INFO AEExtCfgInInfo[AE_EXT_AAHO_CFG_ITEM_MAX];
  AE_ALGO_COMMON_GROUP AEExtCfgInGroup;
  AE_ALGO_COMMON_INFO AEExtCfgOutInfo[AE_EXT_AAHO_CFG_ITEM_MAX];
  AE_ALGO_COMMON_GROUP AEExtCfgOutGroup;
} AE_FLOW_CPU_EXT_CFG_GROUP_T;

typedef struct {
  AE_ALGO_COMMON_INFO ExtParaInInfo[AE_EXT_PARA_ITEM_MAX];
  AE_ALGO_COMMON_GROUP ExtParaInGroup;
  AE_ALGO_COMMON_INFO ExtParaOutInfo[AE_EXT_PARA_ITEM_MAX];
  AE_ALGO_COMMON_GROUP ExtParaOutGroup;
} AE_FLOW_CPU_EXT_PARA_GROUP_T;

typedef struct {
  AE_ALGO_COMMON_INFO MshotInInfo[AE_EXT_MSHOT_ITEM_MAX];
  AE_ALGO_COMMON_GROUP MshotInGroup;
  AE_ALGO_COMMON_INFO MshotOutInfo[AE_EXT_MSHOT_ITEM_MAX];
  AE_ALGO_COMMON_GROUP MshotOutGroup;
} AE_FLOW_CPU_EXT_MSHOT_GROUP_T;

typedef struct {
  AE_ALGO_COMMON_INFO ResultInInfo[AE_ALGO_RESULT_ITEM_MAX];
  AE_ALGO_COMMON_GROUP ResultInGroup;
} AE_FLOW_CPU_RESULT_GROUP_T;

typedef struct {
  ae_algo_pf_common mPfDataCommon;
  ae_algo_pf_ctrl mPfDataCtrl;
  ae_algo_pf_dbg mPfDataDbg;
  ae_algo_pf_stat mPfDataStat;
  ae_algo_pf_zoom mPfDataZoom;
  ae_algo_pf_touch mPfDataTouch;
  ae_algo_pf_face mPfDataFace;
  ae_algo_pf_flk mPfDataFlk;
  ae_algo_pf_gyro mPfDataGyro;
  ae_algo_pf_iris mPfDataIris;
  ae_algo_pf_aisa mPfDataAISA;
  ae_algo_pf_aifa mPfDataAIFA;
  ae_algo_pf_color mPfDataColor;
} AE_FLOW_ALGO_PER_FRAME;

typedef struct {
  ae_algo_rt_common mRtDataCommon;
  ae_algo_rt_ctrl mRtDataCtrl;
  ae_algo_rt_device mRtDataDevice;
  ae_algo_rt_pline mRtDataPline;
  ae_algo_rt_nvram mRtDataNvram;
  ae_algo_rt_stagger mRtDataStagger;
  ae_algo_rt_ir mRtDataIR;
  ae_algo_rt_cust_ctrl mRtDataCustCtrl;
  ae_algo_rt_seamless mRtDataSeamlessSwitch;
} AE_FLOW_ALGO_RUN_TIME;

typedef struct {
  ae_algo_main_in_common mMainInDataCommon;
  ae_algo_main_in_stat mMainInDataStat;
  ae_algo_main_in_face mMainInDataFace;
  ae_algo_main_in_aisa mMainInDataAisa;
  ae_algo_main_in_aifa mMainInDataAifa;
} AE_FLOW_ALGO_MAIN_IN;

typedef struct {
  ae_algo_main_out_exp mMainOutDataExp;
  ae_algo_main_out_iris mMainOutDataIris;
} AE_FLOW_ALGO_MAIN_OUT;

typedef struct {
  MINT32 i4SensorIdx;
  AE_FLOW_ALGO_INIT mInitData;
} AE_FLOW_CPU_INIT_INFO_T;

typedef struct {
  AE_ALGO_COMMON_INFO InitInfo[AE_ALGO_INIT_ITEM_MAX];
  AE_ALGO_COMMON_GROUP InitInfoGroup;
} AE_FLOW_CPU_INIT_GROUP_T;

typedef struct {
  AE_FLOW_ALGO_EXT_EXP_IN mExtExpInData;
  AE_FLOW_ALGO_INIT mInitData;
} AE_FLOW_CPU_INIT_SET_INFO_T;

typedef struct {
  AE_ALGO_COMMON_INFO ExtInInfo[AE_EXT_EXP_ITEM_MAX];
  AE_ALGO_COMMON_GROUP ExtInGroup;
  AE_ALGO_COMMON_INFO InitInfo[AE_ALGO_INIT_ITEM_MAX];
  AE_ALGO_COMMON_GROUP InitInfoGroup;
} AE_FLOW_CPU_INIT_SET_GROUP_T;

typedef struct {
  AE_FLOW_ALGO_INIT mInitData;
  AE_FLOW_ALGO_RUN_TIME mInitRunTimeInfo;
} AE_FLOW_CPU_START_INFO_T;

typedef struct {
  AE_ALGO_COMMON_INFO InitInfo[AE_ALGO_INIT_ITEM_MAX];
  AE_ALGO_COMMON_GROUP InitInfoGroup;
  AE_ALGO_COMMON_INFO InitRunTimeInfo[AE_ALGO_RUN_TIME_ITEM_MAX];
  AE_ALGO_COMMON_GROUP InitRunTimeInfoGroup;
} AE_FLOW_CPU_START_GROUP_T;

typedef struct {
  AE_FLOW_ALGO_PER_FRAME mPerframeInfo;
  AE_FLOW_ALGO_RUN_TIME mRunTimeInfo;
  AE_FLOW_ALGO_MAIN_IN mAEMainIn;
} AE_FLOW_CPU_CALCULATE_INFO_T;

typedef struct {
  AE_ALGO_COMMON_INFO PerframeInfo[AE_ALGO_PER_FRAME_ITEM_MAX];
  AE_ALGO_COMMON_GROUP PerframeInfoGroup;
  AE_ALGO_COMMON_INFO RuntimeInfo[AE_ALGO_RUN_TIME_ITEM_MAX];
  AE_ALGO_COMMON_GROUP RunTimeInfoGroup;
  AE_ALGO_COMMON_INFO MainInInfo[AE_ALGO_MAIN_ITEM_MAX];
  AE_ALGO_COMMON_GROUP MainInInfoGroup;
} AE_FLOW_CPU_CALCULATE_GROUP_T;

typedef struct {
  AE_ALGO_COMMON_INFO AECtrlDbgInfo[AE_ALGO_DBG_ITEM_MAX];
  AE_ALGO_COMMON_GROUP AECtrlDbgGroup;
} AE_FLOW_ALGO_DBG_GROUP_T;

typedef struct {
  AE_ALGO_COMMON_INFO MainOutInfo[AE_ALGO_MAIN_ITEM_MAX];
  AE_ALGO_COMMON_GROUP MainOutGroup;
  AE_ALGO_COMMON_INFO CtrlAEInfo[AE_ALGO_INFO_ITEM_MAX];
  AE_ALGO_COMMON_GROUP CtrlAEGroup;
  AE_ALGO_COMMON_INFO DebugAEInfo[AE_ALGO_EXIF_ITEM_MAX];
  AE_ALGO_COMMON_GROUP DebugAEGroup;
  AE_ALGO_COMMON_INFO AEExtOutInfo[AE_EXT_EXP_ITEM_MAX];
  AE_ALGO_COMMON_GROUP AEExtOutGroup;
} AE_FLOW_OUT_GROUP_T;

#endif  // AAA_COMMON_AE_MGR_INCLUDE_IAEFLOWPARAMS_H_
