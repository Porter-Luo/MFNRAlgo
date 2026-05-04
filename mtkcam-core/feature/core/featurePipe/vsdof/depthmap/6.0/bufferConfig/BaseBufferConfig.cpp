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
 * MediaTek Inc. (C) 2018. All rights reserved.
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

#define LOG_TAG "DepthMapPipe/BaseBufferConfig"

#include "6.0/bufferConfig/BaseBufferConfig.h"

#include <utility>
#include <vector>

#include "6.0/utils/Log.h"
#include "6.0/bufferPoolMgr/NodeBufferHandler.h"

#include "mtkcam-interfaces/def/common.h"
#include "mtkcam-interfaces/utils/odt/IOnDeviceTuning.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

using TuningUtils::eModule;
using TuningUtils::eSensorId;

/*============================ P1 Out Section =========================*/
BufferID_T bufIDs_TO_DUMP_YUVS[] = {
  BID_ROOT_IN_FE1, BID_ROOT_IN_FE2,
  BID_ROOT_IN_DEPTH1, BID_ROOT_IN_DEPTH1_PRE, BID_ROOT_IN_DEPTH2,
  BID_ROOT_IN_OIS_MAIN1, BID_ROOT_IN_OIS_MAIN2,
  BID_INVALID};

/*============================ ROOT Section ===========================*/
BufferID_T bufIDs_ROOT_FRAME_DONE[] = {
  BID_GF_OUT_DMBG, BID_DVS_OUT_UNPROCESS_DEPTH, BID_INVALID};

BufferID_T bufIDs_REQUEST_DEPTH_NOT_READY[] = {
  BID_GF_OUT_DMBG, BID_DVS_OUT_UNPROCESS_DEPTH, BID_INVALID};

/*============================ FEFM Section ===========================*/
BufferID_T bufIDs_FEFM_TO_N3D_FEOFMO[] = {
  BID_FEFM_FE_DS2_MAIN1, BID_FEFM_FE_DS2_MAIN2,
  BID_FEFM_WARPMAP_MAIN1, BID_FEFM_WARPMAP_MAIN2,
  BID_FEFM_FE1B_INPUT, BID_FEFM_FE2B_INPUT,
  BID_FEFM_FE1C_INPUT,  BID_FEFM_FE2C_INPUT,  BID_FEFM_OUT_FE1BO,
  BID_FEFM_OUT_FE2BO,   BID_FEFM_OUT_FE1CO,   BID_FEFM_OUT_FE2CO,
  BID_FEFM_OUT_FMBO_LR, BID_FEFM_OUT_FMBO_RL, BID_FEFM_OUT_FMCO_LR,
  BID_FEFM_OUT_FMCO_RL, BID_INVALID};

/*============================= N3D Section ============================*/
BufferID_T bufIDs_N3D_TO_WPE_WARPMTX[] = {
  BID_N3D_IN_WARPMAP_MAIN2,
  BID_N3D_OUT_WARPMAP_MAIN2, BID_INVALID};

/*============================= WPE Section ============================*/
BufferID_T bufIDs_WPE_TO_DVS_WARP_IMG[] = {
  BID_WPE_IN_WARPMAP_MAIN1,
  BID_WPE_OUT_MV_Y, BID_WPE_OUT_MASK_M,
  BID_WPE_OUT_SV_Y, BID_WPE_OUT_MASK_S,
  BID_WPE_OUT_MV_Y_PRE, BID_WPE_OUT_SV_Y_PRE, BID_INVALID};

/*============================= ME Section ============================*/
BufferID_T bufIDs_ME_TO_DLDEPTH_WARP_PRE[] = {
  BID_ME_IN_WARPMAP,
  BID_ME_ROT_WARPMAP_MV_Y, BID_ME_ROT_WARPMAP_DLDEPTH_DEPTHMAP,
  BID_WPE_OUT_MV_Y_PRE, BID_DLDEPTH_INTERNAL_DEPTHMAP_PRE,
  BID_ME_OUT_MV_Y_PRE, BID_ME_OUT_DLDEPTH_DEPTHMAP_PRE, BID_INVALID};

/*============================= DVS Section ============================*/
BufferID_T bufIDs_DVS_TO_DVP_NOC_CFM[] = {
  BID_OCC_OUT_CFM_M, BID_OCC_OUT_NOC_M,
  BID_DVS_OUT_DV_L_STATIC, BID_DVS_OUT_DV_R_STATIC,
  BID_ASF_OUT_CRM, BID_ASF_OUT_HF,
  BID_WMF_OUT_RD, BID_WMF_OUT_DMW,
  BID_DVS_OUT_HIST, BID_INVALID};

BufferID_T bufIDs_DVS_TO_DLDEPTH_MVSV_NOC[] = {
  BID_OCC_OUT_CFM_M, BID_OCC_OUT_NOC_M,
  BID_DVS_OUT_DV_L_STATIC, BID_DVS_OUT_DV_R_STATIC,
  BID_DLDEPTH_INTERNAL_DEPTHMAP_PRE,
  BID_DLDEPTH_OUT_CFM_M, BID_DLDEPTH_INTERNAL_DEPTHMAP,
  BID_DVS_OUT_HIST, BID_INVALID};

BufferID_T bufIDs_DVS_TO_SLANT_NOC_CFM[] = {
  BID_OCC_OUT_CFM_M, BID_OCC_OUT_NOC_M,
  BID_DVS_OUT_DV_L_STATIC, BID_DVS_OUT_DV_R_STATIC,
  BID_SLANT_IN_NOC_WARPMAP, BID_SLANT_IN_CFM_WARPMAP,
  BID_SLANT_IN_DLDEPTH_WARPMAP, BID_SLANT_IN_DLCFM_WARPMAP,
  BID_OCC_OUT_NOC_M_NONSLANT, BID_OCC_OUT_CFM_M_NONSLANT,
  BID_DVS_OUT_HIST, BID_INVALID};

BufferID_T bufIDs_DVS_OUT_INTERNAL_DEPTH[] = {
  BID_OCC_OUT_NOC_M,
  BID_DVS_OUT_DV_L_STATIC, BID_DVS_OUT_DV_R_STATIC,
  BID_DVS_OUT_HIST, BID_INVALID};

BufferID_T bufIDs_DVS_OUT_DEPTHMAP[] = {
  BID_OCC_OUT_CFM_M, BID_OCC_OUT_NOC_M,
  BID_DVS_OUT_DV_L_STATIC, BID_DVS_OUT_DV_R_STATIC,
  BID_DVS_OUT_HIST,
  BID_DVS_OUT_UNPROCESS_DEPTH, BID_INVALID};

/*============================= DVP Section ============================*/
BufferID_T bufIDs_DVP_TO_GF_DMW_N_DEPTH[] = {
  BID_ASF_OUT_CRM, BID_ASF_OUT_HF, BID_WMF_OUT_RD,
  BID_WMF_OUT_DMW, BID_OCC_OUT_CFM_M, BID_OCC_OUT_NOC_M, BID_INVALID};

BufferID_T bufIDs_DVP_OUT_INTERNAL_DEPTH[] = {
  BID_ASF_OUT_CRM, BID_ASF_OUT_HF,
  BID_WMF_OUT_RD, BID_WMF_OUT_DMW, BID_INVALID};

BufferID_T bufIDs_DVP_OUT_DEPTHMAP[] = {
  BID_ASF_OUT_CRM, BID_ASF_OUT_HF,
  BID_WMF_OUT_RD, BID_WMF_OUT_DMW,
  BID_DVS_OUT_UNPROCESS_DEPTH, BID_INVALID};

/*=========================== DLDEPTH Section ==========================*/
BufferID_T bufIDs_DLDEPTH_TO_GF_DEPTHMAP[] = {
  BID_WPE_OUT_MV_Y_PRE, BID_DLDEPTH_INTERNAL_DEPTHMAP_PRE,
  BID_DLDEPTH_OUT_CFM_M, BID_DLDEPTH_INTERNAL_DEPTHMAP, BID_INVALID};

BufferID_T bufIDs_DLDEPTH_TO_SLANT_DEPTH[] = {
  BID_WPE_OUT_MV_Y_PRE, BID_DLDEPTH_INTERNAL_DEPTHMAP_PRE,
  BID_DLDEPTH_OUT_CFM_M, BID_DLDEPTH_INTERNAL_DEPTHMAP, BID_INVALID};

BufferID_T bufIDs_DLDEPTH_OUT_INTERNAL_DEPTH[] = {
  BID_WPE_OUT_MV_Y_PRE, BID_DLDEPTH_INTERNAL_DEPTHMAP_PRE,
  BID_DLDEPTH_INTERNAL_DEPTHMAP, BID_INVALID};

BufferID_T bufIDs_DLDEPTH_OUT_DEPTHMAP[] = {
  BID_WPE_OUT_MV_Y_PRE, BID_DLDEPTH_INTERNAL_DEPTHMAP_PRE,
  BID_DLDEPTH_INTERNAL_DEPTHMAP, BID_DVS_OUT_UNPROCESS_DEPTH, BID_INVALID};

/*============================== GF Section =============================*/
BufferID_T bufIDs_GFAF_TO_GF[] = {
  BID_GFAF_OUT_IMG, BID_INVALID};

BufferID_T bufIDs_GF_OUT_DMBG[] = {
  BID_GF_INTERNAL_IIR_STATIC, BID_GF_PREPROC_OUT_IMG, BID_GF_DVGF_OUT_IMG,
  BID_GF_INTERNAL_DMBG, BID_GF_OUT_DMBG, BID_INVALID};

BufferID_T bufIDs_GF_OUT_INTERNAL_DMBG[] = {
  BID_GF_INTERNAL_IIR_STATIC, BID_GF_PREPROC_OUT_IMG, BID_GF_DVGF_OUT_IMG,
  BID_GF_INTERNAL_DMBG, BID_INVALID};

BufferID_T bufIDs_GF_OUT_INTERNAL_DEPTH[] = {
  BID_GF_INTERNAL_IIR_STATIC, BID_GF_PREPROC_OUT_IMG, BID_GF_DVGF_OUT_IMG,
  BID_GF_INTERNAL_DEPTHMAP, BID_INVALID};

BufferID_T bufIDs_GF_OUT_DEPTHMAP[] = {
  BID_GF_INTERNAL_IIR_STATIC, BID_GF_PREPROC_OUT_IMG, BID_GF_DVGF_OUT_IMG,
  BID_GF_INTERNAL_DEPTHMAP, BID_DVS_OUT_UNPROCESS_DEPTH, BID_INVALID};

BufferID_T bufIDs_QUEUED_FLOW_DONE[] = {
  BID_WMF_OUT_DMW, BID_INVALID};

/*============================= SLANT Section ============================*/
BufferID_T bufIDs_SLANT_TO_DVP_NOC_CFM[] = {
    BID_OCC_OUT_NOC_M_NONSLANT, BID_OCC_OUT_CFM_M_NONSLANT,
    BID_SLANT_IN_NOC_WARPMAP, BID_SLANT_IN_CFM_WARPMAP,
    BID_INVALID};

BufferID_T bufIDs_SLANT_TO_GF_DEPTH_CFM[] = {
    BID_DLDEPTH_INTERNAL_DEPTHMAP_NONSLANT, BID_DLDEPTH_OUT_CFM_M_NONSLANT,
    BID_SLANT_IN_DLDEPTH_WARPMAP, BID_SLANT_IN_DLCFM_WARPMAP,
    BID_INVALID};

BufferID_T bufIDs_SLANT_OUT_DEPTHMAP[] = {
  BID_SLANT_IN_NOC_WARPMAP, BID_SLANT_IN_CFM_WARPMAP,
  BID_SLANT_IN_DLDEPTH_WARPMAP, BID_SLANT_IN_DLCFM_WARPMAP,
  BID_OCC_OUT_NOC_M_NONSLANT, BID_OCC_OUT_CFM_M_NONSLANT,
  BID_DVS_OUT_UNPROCESS_DEPTH, BID_INVALID};

/*============================= NDD Section ============================*/
// ROOT NDD dump
NddItem nddData_TO_DUMP_NDD_ROOT[] = {
    // P1_M
    {BID_ROOT_IN_DEPTH1, eModule::kP1_DEPTH, eSensorId::kMAIN,
     NSIspTuning::EStage_P1, false},
    {BID_ROOT_IN_FE1, eModule::kP1_FE, eSensorId::kMAIN,
     NSIspTuning::EStage_P1, false},
    // P1_S
    {BID_ROOT_IN_DEPTH2, eModule::kP1_DEPTH, eSensorId::kSUB,
     NSIspTuning::EStage_P1, false},
    {BID_ROOT_IN_FE2, eModule::kP1_FE, eSensorId::kSUB,
     NSIspTuning::EStage_P1, false},
    // VWMT_IN_VECTOR_M
    {BID_ROOT_IN_OIS_MAIN1, eModule::kVWMT_IN_VECT, eSensorId::kMAIN,
     NSIspTuning::EStage_VWMT, false},
    // VWMT_IN_VECTOR_S
    {BID_ROOT_IN_OIS_MAIN2, eModule::kVWMT_IN_VECT, eSensorId::kMAIN,
     NSIspTuning::EStage_VWMT, false},
    // end with invalid
    {BID_INVALID, eModule::kDEBUGPORT, eSensorId::kINVALID,
     NSIspTuning::EStage_Default, false}};

// FEFM NDD dump
// [Note] BID_XXX_ODT must be defined after BID_XXX!
NddItem nddData_TO_DUMP_NDD_FEFM[] = {
    // Main1 F0 DS2
    {BID_ROOT_IN_FE1, eModule::kIMGI_T1, eSensorId::kMAIN,
     NSIspTuning::EStage_TR_M, true},
    {BID_FEFM_FE_DS2_MAIN1, eModule::kYUVO_T3, eSensorId::kMAIN,
     NSIspTuning::EStage_TR_M, false},

    // Main2 F0 DS2
    {BID_ROOT_IN_FE2, eModule::kIMGI_T1, eSensorId::kSUB,
     NSIspTuning::EStage_TR_S, true},
    {BID_FEFM_FE_DS2_MAIN2, eModule::kYUVO_T3, eSensorId::kSUB,
     NSIspTuning::EStage_TR_S, false},

    // WPE_FE1_M (stage1 Main1)
    {BID_ROOT_IN_FE1, eModule::kWPECI, eSensorId::kMAIN,
     NSIspTuning::EStage_WPE_FE1_M, true},
    {BID_FEFM_WARPMAP_MAIN1, eModule::kWPEC_MAP_X, eSensorId::kMAIN,
     NSIspTuning::EStage_WPE_FE1_M, true},
    {BID_FEFM_FE1B_INPUT, eModule::kWPECO, eSensorId::kMAIN,
     NSIspTuning::EStage_WPE_FE1_M, false},
    {BID_FEFM_FE_DS2_MAIN1, eModule::kWPECI, eSensorId::kMAIN,
     NSIspTuning::EStage_WPE_FE1_M, false},
    {BID_FEFM_FE_DS2_MAIN1_ODT, eModule::kWPECI, eSensorId::kMAIN,
     NSIspTuning::EStage_WPE_FE1_M, true},

    // WPE_FE1_S (stage1 Main2)
    {BID_ROOT_IN_FE2, eModule::kWPECI, eSensorId::kSUB,
     NSIspTuning::EStage_WPE_FE1_S, true},
    {BID_FEFM_WARPMAP_MAIN2, eModule::kWPEC_MAP_X, eSensorId::kSUB,
     NSIspTuning::EStage_WPE_FE1_S, true},
    {BID_FEFM_FE2B_INPUT, eModule::kWPECO, eSensorId::kSUB,
     NSIspTuning::EStage_WPE_FE1_S, false},
    {BID_FEFM_FE_DS2_MAIN2, eModule::kWPECI, eSensorId::kSUB,
     NSIspTuning::EStage_WPE_FE1_S, false},
    {BID_FEFM_FE_DS2_MAIN2_ODT, eModule::kWPECI, eSensorId::kSUB,
     NSIspTuning::EStage_WPE_FE1_S, true},

    // TR_FE1_M (stage2 Main1)
    {BID_FEFM_FE1B_INPUT, eModule::kIMGI_T1, eSensorId::kMAIN,
     NSIspTuning::EStage_TR_FE1_M, false},
    {BID_FEFM_FE1B_INPUT_ODT, eModule::kIMGI_T1, eSensorId::kMAIN,
     NSIspTuning::EStage_TR_FE1_M, true},
    {BID_FEFM_FE1C_INPUT, eModule::kYUVO_T2, eSensorId::kMAIN,
     NSIspTuning::EStage_TR_FE1_M, false},
    {BID_FEFM_OUT_FE1BO, eModule::kYUVO_T5, eSensorId::kMAIN,
     NSIspTuning::EStage_TR_FE1_M, false},
    // TR_FE1_S (stage2 Main2)
    {BID_FEFM_FE2B_INPUT, eModule::kIMGI_T1, eSensorId::kSUB,
     NSIspTuning::EStage_TR_FE1_S, false},
    {BID_FEFM_FE2B_INPUT_ODT, eModule::kIMGI_T1, eSensorId::kSUB,
     NSIspTuning::EStage_TR_FE1_S, true},
    {BID_FEFM_FE2C_INPUT, eModule::kYUVO_T2, eSensorId::kSUB,
     NSIspTuning::EStage_TR_FE1_S, false},
    {BID_FEFM_OUT_FE2BO, eModule::kYUVO_T5, eSensorId::kSUB,
     NSIspTuning::EStage_TR_FE1_S, false},
    // TR_FE2_M (stage3 Main1)
    {BID_FEFM_FE1C_INPUT, eModule::kIMGI_T1, eSensorId::kMAIN,
     NSIspTuning::EStage_TR_FE2_M, false},
    {BID_FEFM_FE1C_INPUT_ODT, eModule::kIMGI_T1, eSensorId::kMAIN,
     NSIspTuning::EStage_TR_FE2_M, true},
    {BID_FEFM_OUT_FE1CO, eModule::kYUVO_T5, eSensorId::kMAIN,
     NSIspTuning::EStage_TR_FE2_M, false},
    // TR_FE2_S (stage3 Main2)
    {BID_FEFM_FE2C_INPUT, eModule::kIMGI_T1, eSensorId::kSUB,
     NSIspTuning::EStage_TR_FE2_S, false},
    {BID_FEFM_FE2C_INPUT_ODT, eModule::kIMGI_T1, eSensorId::kSUB,
     NSIspTuning::EStage_TR_FE2_S, true},
    {BID_FEFM_OUT_FE2CO, eModule::kYUVO_T5, eSensorId::kSUB,
     NSIspTuning::EStage_TR_FE2_S, false},
    // FM
    // P2_FM1_LR
    {BID_FEFM_OUT_FE1BO, eModule::kDEPI, eSensorId::kMAIN,
     NSIspTuning::EStage_P2_FM1_LR, false},
    {BID_FEFM_OUT_FE2BO, eModule::kDMGI, eSensorId::kSUB,
     NSIspTuning::EStage_P2_FM1_LR, false},
    {BID_FEFM_OUT_FE1BO_ODT, eModule::kDEPI, eSensorId::kMAIN,
     NSIspTuning::EStage_P2_FM1_LR, true},
    {BID_FEFM_OUT_FE2BO_ODT, eModule::kDMGI, eSensorId::kSUB,
     NSIspTuning::EStage_P2_FM1_LR, true},
    {BID_FEFM_OUT_FMBO_LR, eModule::kFEO_D1, eSensorId::kMAIN,
     NSIspTuning::EStage_P2_FM1_LR, false},
    // P2_FM1_RL
    {BID_FEFM_OUT_FE1BO, eModule::kDMGI, eSensorId::kMAIN,
     NSIspTuning::EStage_P2_FM1_RL, false},
    {BID_FEFM_OUT_FE2BO, eModule::kDEPI, eSensorId::kSUB,
     NSIspTuning::EStage_P2_FM1_RL, false},
    {BID_FEFM_OUT_FE1BO_ODT, eModule::kDMGI, eSensorId::kMAIN,
     NSIspTuning::EStage_P2_FM1_RL, true},
    {BID_FEFM_OUT_FE2BO_ODT, eModule::kDEPI, eSensorId::kSUB,
     NSIspTuning::EStage_P2_FM1_RL, true},
    {BID_FEFM_OUT_FMBO_RL, eModule::kFEO_D1, eSensorId::kMAIN,
     NSIspTuning::EStage_P2_FM1_RL, false},
    // P2_FM2_LR
    {BID_FEFM_OUT_FE1CO, eModule::kDEPI, eSensorId::kMAIN,
     NSIspTuning::EStage_P2_FM2_LR, false},
    {BID_FEFM_OUT_FE2CO, eModule::kDMGI, eSensorId::kSUB,
     NSIspTuning::EStage_P2_FM2_LR, false},
    {BID_FEFM_OUT_FE1CO_ODT, eModule::kDEPI, eSensorId::kMAIN,
     NSIspTuning::EStage_P2_FM2_LR, true},
    {BID_FEFM_OUT_FE2CO_ODT, eModule::kDMGI, eSensorId::kSUB,
     NSIspTuning::EStage_P2_FM2_LR, true},
    {BID_FEFM_OUT_FMCO_LR, eModule::kFEO_D1, eSensorId::kMAIN,
     NSIspTuning::EStage_P2_FM2_LR, false},
    // P2_FM2_RL
    {BID_FEFM_OUT_FE1CO, eModule::kDMGI, eSensorId::kMAIN,
     NSIspTuning::EStage_P2_FM2_RL, false},
    {BID_FEFM_OUT_FE2CO, eModule::kDEPI, eSensorId::kSUB,
     NSIspTuning::EStage_P2_FM2_RL, false},
    {BID_FEFM_OUT_FE1CO_ODT, eModule::kDMGI, eSensorId::kMAIN,
     NSIspTuning::EStage_P2_FM2_RL, true},
    {BID_FEFM_OUT_FE2CO_ODT, eModule::kDEPI, eSensorId::kSUB,
     NSIspTuning::EStage_P2_FM2_RL, true},
    {BID_FEFM_OUT_FMCO_RL, eModule::kFEO_D1, eSensorId::kMAIN,
     NSIspTuning::EStage_P2_FM2_RL, false},
    // end with invalid
    {BID_INVALID, eModule::kDEBUGPORT, eSensorId::kINVALID,
     NSIspTuning::EStage_Default, false}};

// N3D NDD dump
NddItem nddData_TO_DUMP_NDD_N3D[] = {
    // end with invalid
    {BID_INVALID, eModule::kDEBUGPORT, eSensorId::kINVALID,
     NSIspTuning::EStage_Default, false}};

// WPE NDD dump
NddItem nddData_TO_DUMP_NDD_WPE[] = {
    // WPE_DPEI_M
    {BID_ROOT_IN_DEPTH1, eModule::kWPECI, eSensorId::kMAIN,
     NSIspTuning::EStage_WPE_DPEI_M, true},
    {BID_WPE_IN_WARPMAP_MAIN1, eModule::kWPEC_MAP_X, eSensorId::kMAIN,
     NSIspTuning::EStage_WPE_DPEI_M, true},
    {BID_WPE_OUT_MV_Y, eModule::kWPECO, eSensorId::kMAIN,
     NSIspTuning::EStage_WPE_DPEI_M, false},
    {BID_WPE_OUT_MASK_M, eModule::kWPEC_MASK, eSensorId::kMAIN,
     NSIspTuning::EStage_WPE_DPEI_M, false},
    // WPE_DPEI_S
    {BID_ROOT_IN_DEPTH2, eModule::kWPECI, eSensorId::kSUB,
     NSIspTuning::EStage_WPE_DPEI_S, true},
    {BID_N3D_OUT_WARPMAP_MAIN2, eModule::kWPEC_MAP_X, eSensorId::kSUB,
     NSIspTuning::EStage_WPE_DPEI_S, true},
    {BID_WPE_OUT_SV_Y, eModule::kWPECO, eSensorId::kSUB,
     NSIspTuning::EStage_WPE_DPEI_S, false},
    {BID_WPE_OUT_MASK_S, eModule::kWPEC_MASK, eSensorId::kSUB,
     NSIspTuning::EStage_WPE_DPEI_S, false},
    // end with invalid
    {BID_INVALID, eModule::kDEBUGPORT, eSensorId::kINVALID,
     NSIspTuning::EStage_Default, false}};

// DVS NDD dump
NddItem nddData_TO_DUMP_NDD_DVS[] = {
    // DPEI_IMG_M
    {BID_WPE_OUT_MV_Y, eModule::kDPEI_IMG_M, eSensorId::kMAIN,
     NSIspTuning::EStage_DVS, true},
    // DPEI_IMG_S
    {BID_WPE_OUT_SV_Y, eModule::kDPEI_IMG_S, eSensorId::kSUB,
     NSIspTuning::EStage_DVS, true},
    // DPEI_IMG_M_PRE
    {BID_WPE_OUT_MV_Y_PRE, eModule::kDPEI_IMG_M_PRE, eSensorId::kMAIN,
     NSIspTuning::EStage_DVS, true},
    // DPEI_IMG_S_PRE
    {BID_WPE_OUT_SV_Y_PRE, eModule::kDPEI_IMG_S_PRE, eSensorId::kSUB,
     NSIspTuning::EStage_DVS, true},
    // DVS_DV_L
    {BID_DVS_OUT_DV_L_STATIC, eModule::kDVS_DV_L, eSensorId::kMAIN,
     NSIspTuning::EStage_DVS, true},
     // DVS_DV_R
    {BID_DVS_OUT_DV_R_STATIC, eModule::kDVS_DV_R, eSensorId::kMAIN,
     NSIspTuning::EStage_DVS, true},
    {BID_OCC_OUT_CFM_M, eModule::kDVS_CFM, eSensorId::kMAIN,
     NSIspTuning::EStage_DVS, false},
    {BID_OCC_OUT_NOC_M, eModule::kDVS_DEPTH, eSensorId::kMAIN,
     NSIspTuning::EStage_DVS, false},
    {BID_DVS_OUT_HIST, eModule::kDVS_HIST, eSensorId::kMAIN,
    NSIspTuning::EStage_DVS, false},
    // end with invalid
    {BID_INVALID, eModule::kDEBUGPORT, eSensorId::kINVALID,
     NSIspTuning::EStage_Default, false}};

// Slant NDD dump
NddItem nddData_TO_DUMP_NDD_SLANT[] = {
    // WPE_DVS_DEPTH_ROT
    {BID_OCC_OUT_NOC_M, eModule::kWPECI, eSensorId::kMAIN,
     NSIspTuning::EStage_WPE_DVS_DEPTH_ROT, true},
    // SLANT_IN_NOC_WARPMAP
    {BID_SLANT_IN_NOC_WARPMAP, eModule::kWPEC_MAP_X, eSensorId::kMAIN,
     NSIspTuning::EStage_WPE_DVS_DEPTH_ROT, true},
    {BID_OCC_OUT_NOC_M_NONSLANT, eModule::kWPECO, eSensorId::kMAIN,
     NSIspTuning::EStage_WPE_DVS_DEPTH_ROT, false},
    // WPE_AI_DEPTH_ROT
    {BID_DLDEPTH_INTERNAL_DEPTHMAP, eModule::kWPECI, eSensorId::kMAIN,
     NSIspTuning::EStage_WPE_AI_DEPTH_ROT, true},
    // SLANT_IN_DLDEPTH_WARPMAP
    {BID_SLANT_IN_DLDEPTH_WARPMAP, eModule::kWPEC_MAP_X, eSensorId::kMAIN,
     NSIspTuning::EStage_WPE_AI_DEPTH_ROT, true},
    // DLDEPTH_INTERNAL_DEPTHMAP_NONSLANT
    {BID_DLDEPTH_INTERNAL_DEPTHMAP_NONSLANT, eModule::kWPECO,
     eSensorId::kMAIN, NSIspTuning::EStage_WPE_AI_DEPTH_ROT, false},
    // WPE_DVS_CFM_ROT
    {BID_OCC_OUT_CFM_M, eModule::kWPECI, eSensorId::kMAIN,
     NSIspTuning::EStage_WPE_DVS_CFM_ROT, true},
    // SLANT_WMAP_NOC Stage
    {BID_SLANT_IN_CFM_WARPMAP, eModule::kWPEC_MAP_X, eSensorId::kMAIN,
     NSIspTuning::EStage_WPE_DVS_CFM_ROT, true},
    // OCC_OUT_CFM_M_NONSLANT
    {BID_OCC_OUT_CFM_M_NONSLANT, eModule::kWPECO, eSensorId::kMAIN,
     NSIspTuning::EStage_WPE_DVS_CFM_ROT, false},
    // WPE_AI_DEPTH_CFM_ROT
    {BID_DLDEPTH_OUT_CFM_M, eModule::kWPECI, eSensorId::kMAIN,
     NSIspTuning::EStage_WPE_AI_DEPTH_CFM_ROT, true},
    {BID_SLANT_IN_DLCFM_WARPMAP, eModule::kWPEC_MAP_X, eSensorId::kMAIN,
     NSIspTuning::EStage_WPE_AI_DEPTH_CFM_ROT, true},
    {BID_DLDEPTH_OUT_CFM_M_NONSLANT, eModule::kWPECO, eSensorId::kMAIN,
     NSIspTuning::EStage_WPE_AI_DEPTH_CFM_ROT, false},
    // end with invalid
    {BID_INVALID, eModule::kDEBUGPORT, eSensorId::kINVALID,
     NSIspTuning::EStage_Default, false}};

// DVP NDD dump
NddItem nddData_TO_DUMP_NDD_DVP[] = {
    // P1_M
    {BID_ROOT_IN_DEPTH1, eModule::kGUIDE_IMG_Y, eSensorId::kMAIN,
     NSIspTuning::EStage_DVP, true},
    {BID_ROOT_IN_DEPTH1, eModule::kGUIDE_IMG_C, eSensorId::kMAIN,
     NSIspTuning::EStage_DVP, true},
    // NOC
    {BID_OCC_OUT_NOC_M, eModule::kDVS_DEPTH, eSensorId::kMAIN,
     NSIspTuning::EStage_DVP, true},
    {BID_OCC_OUT_NOC_M_NONSLANT, eModule::kDVS_DEPTH, eSensorId::kMAIN,
     NSIspTuning::EStage_DVP, true},
    // DVP_OUT
    {BID_ASF_OUT_CRM, eModule::kDVP_ASF_ARM, eSensorId::kMAIN,
     NSIspTuning::EStage_DVP, false},
    {BID_WMF_OUT_RD, eModule::kDVP_WMF_R, eSensorId::kMAIN,
     NSIspTuning::EStage_DVP, false},
    {BID_ASF_OUT_HF, eModule::kDVP_ASF_HF, eSensorId::kMAIN,
     NSIspTuning::EStage_DVP, false},
    {BID_WMF_OUT_DMW, eModule::kDVP_DEPTH, eSensorId::kMAIN,
     NSIspTuning::EStage_DVP, false},
    // end with invalid
    {BID_INVALID, eModule::kDEBUGPORT, eSensorId::kINVALID,
     NSIspTuning::EStage_Default, false}};

// DLDEPTH NDD dump
NddItem nddData_TO_DUMP_NDD_DLDEPTH[] = {
    // DPEI_IMG_M
    {BID_WPE_OUT_MV_Y, eModule::kDPEI_IMG_M, eSensorId::kMAIN,
     NSIspTuning::EStage_AI_DEPTH, true},
    // DPEI_IMG_S
    {BID_WPE_OUT_SV_Y, eModule::kDPEI_IMG_S, eSensorId::kSUB,
     NSIspTuning::EStage_AI_DEPTH, true},
    // pre MV_Y
    {BID_WPE_OUT_MV_Y_PRE, eModule::kGUIDE_IMG_PRE, eSensorId::kMAIN,
    NSIspTuning::EStage_AI_DEPTH, true},
    // AI_DEPTH_PRE
    {BID_DLDEPTH_INTERNAL_DEPTHMAP_PRE, eModule::kAI_DEPTH_PRE_WPE,
    eSensorId::kMAIN, NSIspTuning::EStage_AI_DEPTH, true},
    // AI_DEPTH
    {BID_DLDEPTH_INTERNAL_DEPTHMAP, eModule::kAI_DEPTH, eSensorId::kMAIN,
     NSIspTuning::EStage_AI_DEPTH, false},
    // CFM
    {BID_DLDEPTH_OUT_CFM_M, eModule::kAI_DEPTH_CFM, eSensorId::kMAIN,
     NSIspTuning::EStage_AI_DEPTH, false},
    // end with invalid
    {BID_INVALID, eModule::kDEBUGPORT, eSensorId::kINVALID,
     NSIspTuning::EStage_Default, false}};

// ME NDD dump
NddItem nddData_TO_DUMP_NDD_ME[] = {
    // ME_IN_WARPMAP
    {BID_ME_IN_WARPMAP, eModule::kMMAP_X, eSensorId::kMAIN,
     NSIspTuning::EStage_MMAP_ROT, false},
    // ME_ROT_WARPMAP_MV_Y
    {BID_ME_ROT_WARPMAP_MV_Y, eModule::kWPEC_MAP_X, eSensorId::kMAIN,
     NSIspTuning::EStage_WPE_ME_DPEI_M_PRE, true},
    // ME_ROT_WARPMAP_DLDEPTH_DEPTHMAP
    {BID_ME_ROT_WARPMAP_DLDEPTH_DEPTHMAP, eModule::kWPEC_MAP_X,
    eSensorId::kMAIN, NSIspTuning::EStage_WPE_ME_AI_DEPTH_PRE, true},
    // WPE_OUT_MV_Y_PRE
    {BID_WPE_OUT_MV_Y_PRE, eModule::kWPECI, eSensorId::kMAIN,
     NSIspTuning::EStage_WPE_ME_DPEI_M_PRE, true},
    // DLDEPTH_INTERNAL_DEPTHMAP_PRE
    {BID_DLDEPTH_INTERNAL_DEPTHMAP_PRE, eModule::kWPECI, eSensorId::kMAIN,
     NSIspTuning::EStage_WPE_ME_AI_DEPTH_PRE, true},
    // ME_OUT_MV_Y_PRE
    {BID_ME_OUT_MV_Y_PRE, eModule::kWPECO, eSensorId::kMAIN,
     NSIspTuning::EStage_WPE_ME_DPEI_M_PRE, false},
    // ME_OUT_DLDEPTH_DEPTHMAP_PRE
    {BID_ME_OUT_DLDEPTH_DEPTHMAP_PRE, eModule::kWPECO, eSensorId::kMAIN,
     NSIspTuning::EStage_WPE_ME_AI_DEPTH_PRE, false},
    // end with invalid
    {BID_INVALID, eModule::kDEBUGPORT, eSensorId::kINVALID,
     NSIspTuning::EStage_Default, false}};

// GFAF NDD dump
NddItem nddData_TO_DUMP_NDD_GFAF[] = {
    // GFAF out
    {BID_GFAF_OUT_IMG, eModule::kGF_BLUR, eSensorId::kMAIN,
     NSIspTuning::EStage_GFAF, false},
    // end with invalid
    {BID_INVALID, eModule::kDEBUGPORT, eSensorId::kINVALID,
     NSIspTuning::EStage_Default, false}};

// GF NDD dump
NddItem nddData_TO_DUMP_NDD_GF[] = {
    // GF preProc
    // GF preProc input
    {BID_DLDEPTH_INTERNAL_DEPTHMAP, eModule::kGF_BLUR, eSensorId::kMAIN,
     NSIspTuning::EStage_GF_PRE, false},
    {BID_DLDEPTH_INTERNAL_DEPTHMAP_NONSLANT, eModule::kGF_BLUR,
     eSensorId::kMAIN, NSIspTuning::EStage_GF_PRE, false},
    {BID_ASF_OUT_HF, eModule::kGF_BLUR, eSensorId::kMAIN,
     NSIspTuning::EStage_GF_PRE, false},
    {BID_WMF_OUT_DMW, eModule::kGF_BLUR, eSensorId::kMAIN,
     NSIspTuning::EStage_GF_PRE, false},
    // GF preProc output
    {BID_GF_PREPROC_OUT_IMG, eModule::kGF_BLUR_BOK, eSensorId::kMAIN,
     NSIspTuning::EStage_GF_PRE, false},
    // DVGF
    // Main1 P1 Depth
    {BID_ROOT_IN_DEPTH1, eModule::kGUIDE_IMG, eSensorId::kMAIN,
     NSIspTuning::EStage_DVGF, true},
    // Main1 P1 pre Depth
    {BID_ROOT_IN_DEPTH1_PRE, eModule::kGUIDE_IMG_PRE, eSensorId::kMAIN,
     NSIspTuning::EStage_DVGF, true},
    // {BID_GF_INTERNAL_IIR_STATIC, eModule::kIIR_PRE, eSensorId::kMAIN,
    // NSIspTuning::EStage_DVGF, false},
    {BID_GF_INTERNAL_IIR_STATIC, eModule::kIIR, eSensorId::kMAIN,
     NSIspTuning::EStage_DVGF, true},
    // SW GF output
    {BID_GFAF_OUT_IMG, eModule::kGF_BLUR, eSensorId::kMAIN,
     NSIspTuning::EStage_DVGF, true},
    // Depth from GF preProc
    {BID_GF_PREPROC_OUT_IMG, eModule::kGF_DEPTH, eSensorId::kMAIN,
     NSIspTuning::EStage_DVGF, false},
    {BID_GF_PREPROC_OUT_IMG_ODT, eModule::kGF_DEPTH, eSensorId::kMAIN,
     NSIspTuning::EStage_DVGF, true},
    // GF_CFM
    {BID_OCC_OUT_CFM_M, eModule::kGF_CFM, eSensorId::kMAIN,
     NSIspTuning::EStage_DVGF, true},
    {BID_OCC_OUT_CFM_M_NONSLANT, eModule::kGF_CFM, eSensorId::kMAIN,
     NSIspTuning::EStage_DVGF, true},
    {BID_DLDEPTH_OUT_CFM_M, eModule::kGF_CFM, eSensorId::kMAIN,
     NSIspTuning::EStage_DVGF, true},
    {BID_DLDEPTH_OUT_CFM_M_NONSLANT, eModule::kGF_CFM, eSensorId::kMAIN,
     NSIspTuning::EStage_DVGF, true},
    // DVGF output
    {BID_GF_DVGF_OUT_IMG, eModule::kGF_BLUR_BOK, eSensorId::kMAIN,
     NSIspTuning::EStage_DVGF, false},
    // GF postProc
    // GF postProc input
    {BID_GF_DVGF_OUT_IMG_ODT, eModule::kGF_BLUR, eSensorId::kMAIN,
     NSIspTuning::EStage_GF_POST, false},
    // GF postProc output
    // queued depth
    {BID_GF_INTERNAL_DMBG, eModule::kGF_BLUR_BOK, eSensorId::kMAIN,
     NSIspTuning::EStage_GF_POST, false},
    // not queued depth
    {BID_GF_OUT_DMBG, eModule::kGF_BLUR_BOK, eSensorId::kMAIN,
     NSIspTuning::EStage_GF_POST, false},
    // end with invalid
    {BID_INVALID, eModule::kDEBUGPORT, eSensorId::kINVALID,
     NSIspTuning::EStage_Default, false}};

BufferConfig::BufferConfig() {
  CAM_ULOGM_TAGLIFE("BufferConfig::ctor");
  constructBidMap();
  constructNddMap();
  VSDOF_LOGI("ctor, this(%p)", this);
}

BufferConfig::~BufferConfig() {
  CAM_ULOGM_TAGLIFE("BufferConfig::dtor");
  VSDOF_LOGI("dtor, this(%p)", this);
}

bool BufferConfig::dumpBufferBase(
          NodeBufferHandler* const pHandler,
          const uint32_t reqNo,
          const DataID_T dataID,
          const char* dataName,
          const NodeID_T nodeID,
          const char* nodeName,
          TuningUtils::FILE_DUMP_NAMING_HINT* const dumpHint,
          const uint32_t depthdelay) {
  TRACE_FUNC_ENTER();
  bool ret = true;
  auto search = mBidMap.find(dataID);
  if (search == mBidMap.end()) {
    VSDOF_LOGE("Node(%s) cannot find DataID(%s) in BIDMap of reqNo(%u)!",
                nodeName, dataName, reqNo);
    return false;
  }
  // start to dump
  const size_t PATH_SIZE = 1024;
  char writepath[PATH_SIZE];
  char filename[PATH_SIZE];
  // extract metadata
  IMetadata* pHalIn1 = nullptr;
  pHandler->requestMetadata(nodeID, BID_META_IN_HAL_MAIN1, pHalIn1);
  extract(dumpHint, pHalIn1);

  const std::vector<BufferID_T>& vDumpBufferID = search->second;
  VSDOF_DEBUG("Node(%s), DataID(%s), reqNo(%u) vDumpBufferIDSize(%zu)",
               nodeName, dataName, reqNo, vDumpBufferID.size());
  for (size_t i = 0; i < vDumpBufferID.size(); ++i) {
    const BufferID_T bID = vDumpBufferID.at(i);
    VSDOF_DEBUG("Dump -- index%zu, buffer id=%d", i, bID);
    mcam::IImageBuffer* pImgBuf = nullptr;
    if (!pHandler->getEnqueBuffer(nodeID, bID, pImgBuf, true)) {
      VSDOF_DEBUG("Failed to get enqued buffer, id: %d", bID);
      continue;
    }
    int cx = snprintf(filename, PATH_SIZE, "%s_reqID_%u",
                      onDumpBIDToName(bID), reqNo);
    // skipDepth or queueDepth
    if (dataID == ROOT_FRAME_DONE || dataID == REQUEST_DEPTH_NOT_READY) {
      int res = snprintf(filename + cx, PATH_SIZE - cx, "_dummy_");
      if (res < 0) {
        VSDOF_LOGE("snprinf failed!");
      }
    // depth delay hint when user is GF
    } else if (bID == BID_GF_OUT_DMBG) {
      int res = snprintf(filename + cx, PATH_SIZE - cx, "_delay_%d",
                         depthdelay);
      if (res < 0) {
        VSDOF_LOGE("snprinf failed!");
      }
    }
    extract(dumpHint, pImgBuf);
    genFileName_YUV(writepath, PATH_SIZE, dumpHint,
                    TuningUtils::YUV_PORT_UNDEFINED, filename);
    pImgBuf->saveToFile(writepath);
    VSDOF_DEBUG("saveToFile: %s", writepath);
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool BufferConfig::dumpNddBufferBase(
          NodeBufferHandler* const pHandler,
          const uint32_t reqNo,
          const DataID_T dataID,
          const char* dataName,
          const NodeID_T nodeID,
          const char* nodeName,
          const uint32_t masterID,
          const uint32_t slaveID,
          const bool isPreview) {
  TRACE_FUNC_ENTER();
  bool ret = true;
  auto search = mNddMap.find(nodeID);
  if (search == mNddMap.end()) {
    VSDOF_LOGE("Cannot find node(%s) in NddMap of reqNo(%u)!", nodeName, reqNo);
    return false;
  }
  // start to dump
  const std::vector<NddItem>& vNddData = search->second;
  VSDOF_DEBUG("Node(%s), DataID(%s), reqNo(%u) vNddDataSize(%zu)",
               nodeName, dataName, reqNo, vNddData.size());
  for (size_t i = 0; i < vNddData.size(); ++i) {
    const BufferID_T bID = vNddData.at(i).bid;
    const char* bIDname = onDumpBIDToName(bID);
    TuningUtils::eSensorId sID = TuningUtils::eSensorId::kINVALID;
    TuningUtils::eDualCamId camID = TuningUtils::eDualCamId::kINVALID;
    const TuningUtils::eSensorId sIdname = vNddData.at(i).sensorId;

    mcam::IImageBuffer* pImgBuf = nullptr;
    MRect crop = MRect();
    IMetadata* pInHalMeta = nullptr;
    if (sIdname == TuningUtils::eSensorId::kMAIN) {
      pHandler->requestMetadata(nodeID, BID_META_IN_HAL_MAIN1, pInHalMeta);
      sID = static_cast<TuningUtils::eSensorId>(masterID);
      camID = TuningUtils::eDualCamId::kMASTER;
    } else {
      pHandler->requestMetadata(nodeID, BID_META_IN_HAL_MAIN2, pInHalMeta);
      sID = static_cast<TuningUtils::eSensorId>(slaveID);
      camID = TuningUtils::eDualCamId::kSLAVE;
    }
    VSDOF_DEBUG("Dump -- index(%zu), BufferID(%s) %s SensorID(%u)", i, bIDname,
                sIdname == TuningUtils::eSensorId::kMAIN ? "MAIN" : "SUB", sID);

    // ONLY MASK_M and WARPMAP_MAIN1 static buffer need to check
    if (!pHandler->getEnqueBuffer(nodeID, bID, pImgBuf, true)) {
      pHandler->requestBuffer(nodeID, bID, pImgBuf, crop);
      if (pImgBuf == nullptr) {
        VSDOF_DEBUG("Failed to get enqued buffer, bid(%s)", bIDname);
        continue;
      } else {
        VSDOF_DEBUG("get static buffer success, bid(%s)", bIDname);
      }
    }
    TuningUtils::INdd* instance = TuningUtils::INdd::getInstance();
    if (instance != nullptr && pInHalMeta != nullptr) {
      TuningUtils::NddData data;
      TuningUtils::eCategory category = TuningUtils::eCategory::kSTREAMING;
      instance->query_ndd_info(*pInHalMeta, category, data);
      data.stage = vNddData.at(i).stage;
      data.sensorId = sID;
      data.dualCamId = camID;
      data.action = isPreview ? NSIspTuning::EAction_Preview
                              : NSIspTuning::EAction_Video;
      NDD_DUMP(TuningUtils::eCategory::kSTREAMING,
               vNddData.at(i).module, data, pImgBuf);
    }
  }
  TRACE_FUNC_EXIT();
  return ret;
}

void BufferConfig::onDeviceTuning(const uint32_t frameNo,
                                  const NodeID_T nodeID,
                                  const uint32_t masterID,
                                  const uint32_t slaveID,
                                  const bool isPreview,
                                  const BufferID_T bufferID,
                                  mcam::IImageBuffer* const pBuffer) {
  TRACE_FUNC_ENTER();
  auto search = mNddMap.find(nodeID);
  if (search != mNddMap.end()) {
    const std::vector<NddItem>& vNddItems = search->second;
    // loop through by bufferID to find the matched item
    for (const NddItem item : vNddItems) {
      if (item.bid == bufferID && item.dumpIn) {
        // sensorID
        auto __sensorID =
          item.sensorId == TuningUtils::eSensorId::kMAIN ? masterID : slaveID;
        // action
        auto action = isPreview ? NSIspTuning::EAction_Preview
                                : NSIspTuning::EAction_Video;
        // perform readback operation
        readBackImage(onNodeIDToName(nodeID), frameNo,
                      item.module, item.stage, -1, action, __sensorID, pBuffer);
      }
    }
  } else {
    VSDOF_LOGE("Failed to find Node(%s) in mNddMap!", onNodeIDToName(nodeID));
  }
  TRACE_FUNC_EXIT();
}

void BufferConfig::constructBidMap() {
  TRACE_FUNC_ENTER();
  #define ADD_TO_DBIDMAP(DATAID) \
    addBidMapItem(DATAID, bufIDs_##DATAID);

    // P2A
    ADD_TO_DBIDMAP(TO_DUMP_YUVS);
    ADD_TO_DBIDMAP(ROOT_FRAME_DONE);
    ADD_TO_DBIDMAP(REQUEST_DEPTH_NOT_READY);
    // FEFM
    ADD_TO_DBIDMAP(FEFM_TO_N3D_FEOFMO);
    // N3D
    ADD_TO_DBIDMAP(N3D_TO_WPE_WARPMTX);
    // ME
    ADD_TO_DBIDMAP(ME_TO_DLDEPTH_WARP_PRE);
    // WPE
    ADD_TO_DBIDMAP(WPE_TO_DVS_WARP_IMG);
    // DVS
    ADD_TO_DBIDMAP(DVS_TO_DVP_NOC_CFM);
    ADD_TO_DBIDMAP(DVS_TO_DLDEPTH_MVSV_NOC);
    ADD_TO_DBIDMAP(DVS_TO_SLANT_NOC_CFM);
    ADD_TO_DBIDMAP(DVS_OUT_INTERNAL_DEPTH);
    ADD_TO_DBIDMAP(DVS_OUT_DEPTHMAP);
    // DVP
    ADD_TO_DBIDMAP(DVP_TO_GF_DMW_N_DEPTH);
    ADD_TO_DBIDMAP(DVP_OUT_INTERNAL_DEPTH);
    ADD_TO_DBIDMAP(DVP_OUT_DEPTHMAP);
    // DLDepth
    ADD_TO_DBIDMAP(DLDEPTH_TO_GF_DEPTHMAP);
    ADD_TO_DBIDMAP(DLDEPTH_TO_SLANT_DEPTH);
    ADD_TO_DBIDMAP(DLDEPTH_OUT_INTERNAL_DEPTH);
    ADD_TO_DBIDMAP(DLDEPTH_OUT_DEPTHMAP);
    // GFAF & GF
    ADD_TO_DBIDMAP(GFAF_TO_GF);
    ADD_TO_DBIDMAP(GF_OUT_DMBG);
    ADD_TO_DBIDMAP(GF_OUT_INTERNAL_DMBG);
    ADD_TO_DBIDMAP(GF_OUT_DEPTHMAP);
    ADD_TO_DBIDMAP(QUEUED_FLOW_DONE);
    // Slant
    ADD_TO_DBIDMAP(SLANT_TO_DVP_NOC_CFM);
    ADD_TO_DBIDMAP(SLANT_TO_GF_DEPTH_CFM);
    ADD_TO_DBIDMAP(SLANT_OUT_DEPTHMAP);
  #undef ADD_TO_DBIDMAP
  TRACE_FUNC_EXIT();
}

void BufferConfig::constructNddMap() {
  TRACE_FUNC_ENTER();
  #define ADD_TO_NDATAMAP(nodeID, dataID)    \
    addNddMapItem(nodeID, nddData_##dataID);

    ADD_TO_NDATAMAP(eDPETHMAP_PIPE_NODEID_ROOT, TO_DUMP_NDD_ROOT);
    ADD_TO_NDATAMAP(eDPETHMAP_PIPE_NODEID_FEFM, TO_DUMP_NDD_FEFM);
    ADD_TO_NDATAMAP(eDPETHMAP_PIPE_NODEID_N3D, TO_DUMP_NDD_N3D);
    ADD_TO_NDATAMAP(eDPETHMAP_PIPE_NODEID_WPE, TO_DUMP_NDD_WPE);
    ADD_TO_NDATAMAP(eDPETHMAP_PIPE_NODEID_SLANT, TO_DUMP_NDD_SLANT);
    ADD_TO_NDATAMAP(eDPETHMAP_PIPE_NODEID_DVS, TO_DUMP_NDD_DVS);
    ADD_TO_NDATAMAP(eDPETHMAP_PIPE_NODEID_DVP, TO_DUMP_NDD_DVP);
    ADD_TO_NDATAMAP(eDPETHMAP_PIPE_NODEID_DLDEPTH, TO_DUMP_NDD_DLDEPTH);
    ADD_TO_NDATAMAP(eDPETHMAP_PIPE_NODEID_ME, TO_DUMP_NDD_ME);
    ADD_TO_NDATAMAP(eDPETHMAP_PIPE_NODEID_GFAF, TO_DUMP_NDD_GFAF);
    ADD_TO_NDATAMAP(eDPETHMAP_PIPE_NODEID_GF, TO_DUMP_NDD_GF);
  #undef ADD_TO_NDATAMAP
  TRACE_FUNC_EXIT();
}

void BufferConfig::readBackImage(const char* pUsername,
                                 const uint32_t frameNo,
                                 const TuningUtils::eModule module,
                                 const int32_t stage,
                                 const int32_t layer,
                                 const int32_t action,
                                 const uint32_t sensorID,
                                 mcam::IImageBuffer* const pBuffer) {
  TRACE_FUNC_ENTER();
  bool ret = false;
  // get odt instance
  const auto pOdt = TuningUtils::IOdtUtils::getInstance(sensorID);
  TuningUtils::mtk_tuning_cfg_info info;
  info.error = TuningUtils::kNotEnable;
  if (pOdt && pOdt->is_enable()) {
    info = pOdt->get_cfg_info(frameNo, module, stage, layer, action);
    if (info.error == TuningUtils::kOK) {
      pBuffer->unlockBuf(pUsername);
      ret = pBuffer->loadFromFile((info.file_path).c_str());
      const auto usage = (mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                          mcam::eBUFFER_USAGE_SW_WRITE_OFTEN |
                          mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE);
      pBuffer->lockBuf(pUsername, usage);
      pBuffer->syncCache(mcam::eCACHECTRL_FLUSH);
    }
    VSDOF_DEBUG("User(%s), frameNo(%u), module(%d), stage(%d) action(%d), "
                "sensorID(%u) is_enable(%d), error(%d), ret(%d)",
                pUsername, frameNo, module, stage, action, sensorID,
                pOdt->is_enable(), info.error, ret);
  }
  TRACE_FUNC_EXIT();
}

void BufferConfig::addBidMapItem(const DataID_T id, BufferID_T* p) {
  TRACE_FUNC_ENTER();
  std::vector<BufferID_T> v;
  while (p != nullptr && *p != BID_INVALID) {
    v.emplace_back(*p);
    p++;
  }
  mBidMap.emplace(std::make_pair(id, v));
  TRACE_FUNC_EXIT();
}

void BufferConfig::addNddMapItem(const NodeID_T nodeID, NddItem* p) {
  TRACE_FUNC_ENTER();
  std::vector<NddItem> v;
  while (p != nullptr && p->bid != BID_INVALID) {
    v.emplace_back(*p);
    p++;
  }
  mNddMap.emplace(std::make_pair(nodeID, v));
  TRACE_FUNC_EXIT();
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
