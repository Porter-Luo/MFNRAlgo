/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2020. All rights reserved.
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
 * ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL
 * PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR
 * ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A
 * PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software")
 * have been modified by MediaTek Inc. All revisions are subject to any
 * receiver's
 * applicable license agreements with MediaTek Inc.
 */

#include "inc/ndd_autogen.h"
#include <EAction_string.h>
#include <ECustomFeature_string.h>
#include <EFeature_string.h>
#include <EStage_string.h>

#include <stdio.h>
#include <iostream>
#include <string>

using std::string;

namespace NSCam {
namespace TuningUtils {

NddAutoGenExcel2C::NddAutoGenExcel2C() {
  Init_Module_Part1();
  Init_Module_Part2();
  Init_Argument();
  Init_Convert();
}

void NddAutoGenExcel2C::Init_Module_Part1() {
  mapModule[eModule::kAAHO] = "AAHO";
  mapModule[eModule::kAAHO_SW] = "AAHO_SW";
  mapModule[eModule::kAAHO_U1] = "AAHO_U1";
  mapModule[eModule::kAAO] = "AAO";
  mapModule[eModule::kAAO_APPLIED] = "AAO_APPLIED";
  mapModule[eModule::kAAO_SW] = "AAO_SW";
  mapModule[eModule::kAAO_U1] = "AAO_U1";
  mapModule[eModule::kACTSO] = "ACTSO";
  mapModule[eModule::kAE_OUT] = "AE_OUT";
  mapModule[eModule::kAFO] = "AFO";
  mapModule[eModule::kAI_DEPTH] = "AI_DEPTH";
  mapModule[eModule::kAI_DEPTH_CFM] = "AI_DEPTH_CFM";
  mapModule[eModule::kAI_DEPTH_PRE_WPE] = "AI_DEPTH_PRE_WPE";
  mapModule[eModule::kAI3AO] = "AI3AO";
  mapModule[eModule::kAIFA] = "AIFA";
  mapModule[eModule::kAIFLASH_INFO] = "AIFLASH_INFO";
  mapModule[eModule::kAIFR_IN_AEINFO] = "AIFR_IN_AEINFO";
  mapModule[eModule::kAIFR_IN_AWBINFO] = "AIFR_IN_AWBINFO";
  mapModule[eModule::kAIFR_IN_FACEINFO] = "AIFR_IN_FACEINFO";
  mapModule[eModule::kAIFR_IN_IMG2O] = "AIFR_IN_IMG2O";
  mapModule[eModule::kAIFR_IN_IMG3O] = "AIFR_IN_IMG3O";
  mapModule[eModule::kAIFR_IN_TUNING_PARA] = "AIFR_IN_TUNING_PARA";
  mapModule[eModule::kAIFR_IN_YUVOR3] = "AIFR_IN_YUVOR3";
  mapModule[eModule::kAIFR_INTERMEDIA_CONFIG] = "AIFR_INTERMEDIA_CONFIG";
  mapModule[eModule::kAIFR_INTERMEDIA_DLA_IN] = "AIFR_INTERMEDIA_DLA_IN";
  mapModule[eModule::kAIFR_INTERMEDIA_DLA_OUT] = "AIFR_INTERMEDIA_DLA_OUT";
  mapModule[eModule::kAIFR_INTERMEDIA_GEN_LSM_DATA_1] =
      "AIFR_INTERMEDIA_GEN_LSM_DATA_1";
  mapModule[eModule::kAIFR_INTERMEDIA_GEN_LSM_DATA_2] =
      "AIFR_INTERMEDIA_GEN_LSM_DATA_2";
  mapModule[eModule::kAIFR_INTERMEDIA_GEN_SKIN_MAP_DATA_1] =
      "AIFR_INTERMEDIA_GEN_SKIN_MAP_DATA_1";
  mapModule[eModule::kAIFR_INTERMEDIA_GEN_SKIN_MAP_DATA_2] =
      "AIFR_INTERMEDIA_GEN_SKIN_MAP_DATA_2";
  mapModule[eModule::kAIFR_INTERMEDIA_RELIGHTING_DATA_1] =
      "AIFR_INTERMEDIA_RELIGHTING_DATA_1";
  mapModule[eModule::kAIFR_INTERMEDIA_RELIGHTING_DATA_2] =
      "AIFR_INTERMEDIA_RELIGHTING_DATA_2";
  mapModule[eModule::kAIFR_OUT_APPLY_RAWOUT] = "AIFR_OUT_APPLY_RAWOUT";
  mapModule[eModule::kAIHDR_DRCCORE_AE_EVD] = "AIHDR_DRCCORE_AE_EVD";
  mapModule[eModule::kAIHDR_DRCCORE_GTM_LV] = "AIHDR_DRCCORE_GTM_LV";
  mapModule[eModule::kAIHDR_DRCCORE_IN_APPLY_RAWIN] =
      "AIHDR_DRCCORE_IN_APPLY_RAWIN";
  mapModule[eModule::kAIHDR_DRCCORE_IN_FACEINFO] = "AIHDR_DRCCORE_IN_FACEINFO";
  mapModule[eModule::kAIHDR_DRCCORE_IN_NVRAM] = "AIHDR_DRCCORE_IN_NVRAM";
  mapModule[eModule::kAIHDR_DRCCORE_IN_STAT_RAWIN] =
      "AIHDR_DRCCORE_IN_STAT_RAWIN";
  mapModule[eModule::kAIHDR_DRCCORE_IN_STRUCT] = "AIHDR_DRCCORE_IN_STRUCT";
  mapModule[eModule::kAIHDR_DRCCORE_LIN_TSF] = "AIHDR_DRCCORE_LIN_TSF";
  mapModule[eModule::kAIHDR_DRCCORE_OUT_APPLY_GTMT] =
      "AIHDR_DRCCORE_OUT_APPLY_GTMT";
  mapModule[eModule::kAIHDR_DRCCORE_OUT_APPLY_LTM] =
      "AIHDR_DRCCORE_OUT_APPLY_LTM";
  mapModule[eModule::kAIHDR_DRCCORE_OUT_APPLY_RAWOUT] =
      "AIHDR_DRCCORE_OUT_APPLY_RAWOUT";
  mapModule[eModule::kAIHDR_HDRCORE_CONFIG] = "AIHDR_HDRCORE_CONFIG";
  mapModule[eModule::kAIHDR_HDRCORE_DLA_IN] = "AIHDR_HDRCORE_DLA_IN";
  mapModule[eModule::kAIHDR_HDRCORE_DLA_OUT] = "AIHDR_HDRCORE_DLA_OUT";
  mapModule[eModule::kAIHDR_HDRCORE_INPUT_4CH_0] = "AIHDR_HDRCORE_INPUT_4CH_0";
  mapModule[eModule::kAIHDR_HDRCORE_INPUT_4CH_1] = "AIHDR_HDRCORE_INPUT_4CH_1";
  mapModule[eModule::kAIHDR_HDRCORE_INPUT_4CH_10] =
      "AIHDR_HDRCORE_INPUT_4CH_10";
  mapModule[eModule::kAIHDR_HDRCORE_INPUT_4CH_11] =
      "AIHDR_HDRCORE_INPUT_4CH_11";
  mapModule[eModule::kAIHDR_HDRCORE_INPUT_4CH_12] =
      "AIHDR_HDRCORE_INPUT_4CH_12";
  mapModule[eModule::kAIHDR_HDRCORE_INPUT_4CH_13] =
      "AIHDR_HDRCORE_INPUT_4CH_13";
  mapModule[eModule::kAIHDR_HDRCORE_INPUT_4CH_14] =
      "AIHDR_HDRCORE_INPUT_4CH_14";
  mapModule[eModule::kAIHDR_HDRCORE_INPUT_4CH_15] =
      "AIHDR_HDRCORE_INPUT_4CH_15";
  mapModule[eModule::kAIHDR_HDRCORE_INPUT_4CH_2] = "AIHDR_HDRCORE_INPUT_4CH_2";
  mapModule[eModule::kAIHDR_HDRCORE_INPUT_4CH_3] = "AIHDR_HDRCORE_INPUT_4CH_3";
  mapModule[eModule::kAIHDR_HDRCORE_INPUT_4CH_4] = "AIHDR_HDRCORE_INPUT_4CH_4";
  mapModule[eModule::kAIHDR_HDRCORE_INPUT_4CH_5] = "AIHDR_HDRCORE_INPUT_4CH_5";
  mapModule[eModule::kAIHDR_HDRCORE_INPUT_4CH_6] = "AIHDR_HDRCORE_INPUT_4CH_6";
  mapModule[eModule::kAIHDR_HDRCORE_INPUT_4CH_7] = "AIHDR_HDRCORE_INPUT_4CH_7";
  mapModule[eModule::kAIHDR_HDRCORE_INPUT_4CH_8] = "AIHDR_HDRCORE_INPUT_4CH_8";
  mapModule[eModule::kAIHDR_HDRCORE_INPUT_4CH_9] = "AIHDR_HDRCORE_INPUT_4CH_9";
  mapModule[eModule::kAIHDR_HDRCORE_OUTPUT] = "AIHDR_HDRCORE_OUTPUT";
  mapModule[eModule::kAIHDR_MODEL_NVRAM_OUT] = "AIHDR_MODEL_NVRAM_OUT";
  mapModule[eModule::kAIMA] = "AIMA";
  mapModule[eModule::kAIMUB_IMAGESELECTION1_IN_AAHO_HIST_Y_LE_MSTM] =
      "AIMUB_ImageSelection1_IN_aaho_hist_y_le_mstm";
  mapModule[eModule::kAIMUB_IMAGESELECTION1_IN_AE_INFO] =
      "AIMUB_ImageSelection1_IN_AE_INFO";
  mapModule[eModule::kAIMUB_IMAGESELECTION1_IN_IMGSELINPUT_1] =
      "AIMUB_ImageSelection1_IN_IMGSELInput_1";
  mapModule[eModule::kAIMUB_IMAGESELECTION1_IN_NVRAM] =
      "AIMUB_ImageSelection1_IN_NVRAM";
  mapModule[eModule::kAIMUB_IMAGESELECTION1_IN_STRUCTURE] =
      "AIMUB_ImageSelection1_IN_STRUCTURE";
  mapModule[eModule::kAIMUB_IMAGESELECTION1_IN_ZOOM_INFO] =
      "AIMUB_ImageSelection1_IN_ZOOM_INFO";
  mapModule[eModule::kAIMUB_IMAGESELECTION1_OUT_IMGSELOUTPUT_1] =
      "AIMUB_ImageSelection1_OUT_IMGSELOutput_1";
  mapModule[eModule::kAIMUB_IMAGESELECTION1_OUT_SHRUCTURE] =
      "AIMUB_ImageSelection1_OUT_SHRUCTURE";
  mapModule[eModule::kAIMUB_IMAGESELECTION2_IN_AAHO_HIST_Y_LE_MSTM] =
      "AIMUB_ImageSelection2_IN_aaho_hist_y_le_mstm";
  mapModule[eModule::kAIMUB_IMAGESELECTION2_IN_AE_INFO] =
      "AIMUB_ImageSelection2_IN_AE_INFO";
  mapModule[eModule::kAIMUB_IMAGESELECTION2_IN_BSS_GROUP_INFO] =
      "AIMUB_ImageSelection2_IN_BSS_GROUP_INFO";
  mapModule[eModule::kAIMUB_IMAGESELECTION2_IN_IMGSELINPUT_2] =
      "AIMUB_ImageSelection2_IN_IMGSELInput_2";
  mapModule[eModule::kAIMUB_IMAGESELECTION2_IN_NVRAM] =
      "AIMUB_ImageSelection2_IN_NVRAM";
  mapModule[eModule::kAIMUB_IMAGESELECTION2_IN_ZOOM_INFO] =
      "AIMUB_ImageSelection2_IN_ZOOM_INFO";
  mapModule[eModule::kAIMUB_IMAGESELECTION2_OUT_IMGSELOUTPUT_2] =
      "AIMUB_ImageSelection2_OUT_IMGSELOutput_2";
  mapModule[eModule::kAIMUB_IMAGESELECTION2_OUT_STRUCTURE] =
      "AIMUB_ImageSelection2_OUT_STRUCTURE";
  mapModule[eModule::kAIMUB_MSTM_IN_APPLY_RAWIN] = "AIMUB_MSTM_IN_APPLY_RAWIN";
  mapModule[eModule::kAIMUB_MSTM_IN_MSTMINPUT] = "AIMUB_MSTM_IN_MSTMInput";
  mapModule[eModule::kAIMUB_MSTM_IN_NVRAM] = "AIMUB_MSTM_IN_NVRAM";
  mapModule[eModule::kAIMUB_MSTM_IN_NVRAMTABLE1LIST] =
      "AIMUB_MSTM_IN_NVRAMTable1List";
  mapModule[eModule::kAIMUB_MSTM_IN_NVRAMTABLE2LIST] =
      "AIMUB_MSTM_IN_NVRAMTable2List";
  mapModule[eModule::kAIMUB_MSTM_IN_NVRAMTABLE3LIST] =
      "AIMUB_MSTM_IN_NVRAMTable3List";
  mapModule[eModule::kAIMUB_MSTM_IN_NVRAMTABLE4LIST] =
      "AIMUB_MSTM_IN_NVRAMTable4List";
  mapModule[eModule::kAIMUB_MSTM_IN_NVRAMTABLE5LIST] =
      "AIMUB_MSTM_IN_NVRAMTable5List";
  mapModule[eModule::kAIMUB_MSTM_OUT_APPLY_LTM] = "AIMUB_MSTM_OUT_APPLY_LTM";
  mapModule[eModule::kAIMUB_MSTM_OUT_APPLY_RAWOUT] =
      "AIMUB_MSTM_OUT_APPLY_RAWOUT";
  mapModule[eModule::kAIMUB_MSTM_OUT_MSTMOUTPUT] = "AIMUB_MSTM_OUT_MSTMOutput";
  mapModule[eModule::kAINR_MODEL_NVRAM] = "AINR_MODEL_NVRAM";
  mapModule[eModule::kAINR_NRCORE_CONFIG] = "AINR_NRCORE_CONFIG";
  mapModule[eModule::kAINR_NRCORE_DLA_IN] = "AINR_NRCORE_DLA_IN";
  mapModule[eModule::kAINR_NRCORE_DLA_OUT] = "AINR_NRCORE_DLA_OUT";
  mapModule[eModule::kAINR_NRCORE_INPUT_4CH_0] = "AINR_NRCORE_INPUT_4CH_0";
  mapModule[eModule::kAINR_NRCORE_INPUT_4CH_1] = "AINR_NRCORE_INPUT_4CH_1";
  mapModule[eModule::kAINR_NRCORE_INPUT_4CH_10] = "AINR_NRCORE_INPUT_4CH_10";
  mapModule[eModule::kAINR_NRCORE_INPUT_4CH_11] = "AINR_NRCORE_INPUT_4CH_11";
  mapModule[eModule::kAINR_NRCORE_INPUT_4CH_12] = "AINR_NRCORE_INPUT_4CH_12";
  mapModule[eModule::kAINR_NRCORE_INPUT_4CH_13] = "AINR_NRCORE_INPUT_4CH_13";
  mapModule[eModule::kAINR_NRCORE_INPUT_4CH_14] = "AINR_NRCORE_INPUT_4CH_14";
  mapModule[eModule::kAINR_NRCORE_INPUT_4CH_15] = "AINR_NRCORE_INPUT_4CH_15";
  mapModule[eModule::kAINR_NRCORE_INPUT_4CH_2] = "AINR_NRCORE_INPUT_4CH_2";
  mapModule[eModule::kAINR_NRCORE_INPUT_4CH_3] = "AINR_NRCORE_INPUT_4CH_3";
  mapModule[eModule::kAINR_NRCORE_INPUT_4CH_4] = "AINR_NRCORE_INPUT_4CH_4";
  mapModule[eModule::kAINR_NRCORE_INPUT_4CH_5] = "AINR_NRCORE_INPUT_4CH_5";
  mapModule[eModule::kAINR_NRCORE_INPUT_4CH_6] = "AINR_NRCORE_INPUT_4CH_6";
  mapModule[eModule::kAINR_NRCORE_INPUT_4CH_7] = "AINR_NRCORE_INPUT_4CH_7";
  mapModule[eModule::kAINR_NRCORE_INPUT_4CH_8] = "AINR_NRCORE_INPUT_4CH_8";
  mapModule[eModule::kAINR_NRCORE_INPUT_4CH_9] = "AINR_NRCORE_INPUT_4CH_9";
  mapModule[eModule::kAINR_NRCORE_OUTPUT] = "AINR_NRCORE_OUTPUT";
  mapModule[eModule::kAINR_TUNING_BIN] = "AINR_TUNING_BIN";
  mapModule[eModule::kAINR_UPKO] = "AINR_UPKO";
  mapModule[eModule::kAINR_WPEI] = "AINR_WPEI";
  mapModule[eModule::kAINR_WPEO] = "AINR_WPEO";
  mapModule[eModule::kAINROUTPUT] = "AinrOutput";
  mapModule[eModule::kAISA] = "AISA";
  mapModule[eModule::kAISHUTTER20_HDRCORE_CONFIG] =
      "AIShutter20_HDRCORE_CONFIG";
  mapModule[eModule::kAISHUTTER20_HDRCORE_DLA_IN] =
      "AIShutter20_HDRCORE_DLA_IN";
  mapModule[eModule::kAISHUTTER20_HDRCORE_DLA_OUT] =
      "AIShutter20_HDRCORE_DLA_OUT";
  mapModule[eModule::kAISHUTTER20_HDRCORE_OUTPUT] =
      "AIShutter20_HDRCORE_OUTPUT";
  mapModule[eModule::kAISHUTTER20_IMAGESELECTION2_IN_NVRAM] =
      "AIShutter20_ImageSelection2_IN_NVRAM";
  mapModule[eModule::kAISHUTTER20_IMAGESELECTION2_OUT_IMGSELOUTPUT_2] =
      "AIShutter20_ImageSelection2_OUT_IMGSELOutput_2";
  mapModule[eModule::kAISHUTTER20_MODEL_NVRAM_OUT] =
      "AIShutter20_MODEL_NVRAM_OUT";
  mapModule[eModule::kAISHUTTER20_MSTMCORE_IN_APPLY_RAWIN] =
      "AIShutter20_MSTMCORE_IN_APPLY_RAWIN";
  mapModule[eModule::kAISHUTTER20_MSTMCORE_IN_MSTMINPUT] =
      "AIShutter20_MSTMCORE_IN_MSTMInput";
  mapModule[eModule::kAISHUTTER20_MSTMCORE_IN_NVRAM] =
      "AIShutter20_MSTMCORE_IN_NVRAM";
  mapModule[eModule::kAISHUTTER20_MSTMCORE_IN_NVRAMTABLE1LIST] =
      "AIShutter20_MSTMCORE_IN_NVRAMTable1List";
  mapModule[eModule::kAISHUTTER20_MSTMCORE_IN_NVRAMTABLE2LIST] =
      "AIShutter20_MSTMCORE_IN_NVRAMTable2List";
  mapModule[eModule::kAISHUTTER20_MSTMCORE_IN_NVRAMTABLE3LIST] =
      "AIShutter20_MSTMCORE_IN_NVRAMTable3List";
  mapModule[eModule::kAISHUTTER20_MSTMCORE_IN_NVRAMTABLE4LIST] =
      "AIShutter20_MSTMCORE_IN_NVRAMTable4List";
  mapModule[eModule::kAISHUTTER20_MSTMCORE_IN_NVRAMTABLE5LIST] =
      "AIShutter20_MSTMCORE_IN_NVRAMTable5List";
  mapModule[eModule::kAISHUTTER20_MSTMCORE_OUT_APPLY_LTM] =
      "AIShutter20_MSTMCORE_OUT_APPLY_LTM";
  mapModule[eModule::kAISHUTTER20_MSTMCORE_OUT_APPLY_RAWOUT] =
      "AIShutter20_MSTMCORE_OUT_APPLY_RAWOUT";
  mapModule[eModule::kAISHUTTER20_MSTMCORE_OUT_MSTMOUTPUT] =
      "AIShutter20_MSTMCORE_OUT_MSTMOutput";
  mapModule[eModule::kAPU_NVRAM] = "APU_NVRAM";
  mapModule[eModule::kAPU_TUNING] = "APU_TUNING";
  mapModule[eModule::kAWBLITE_OUT] = "AWBLITE_OUT";
  mapModule[eModule::kBOKMI] = "BOKMI";
  mapModule[eModule::kBOKMO] = "BOKMO";
  mapModule[eModule::kBOKPCI] = "BOKPCI";
  mapModule[eModule::kBOKPYI] = "BOKPYI";
  mapModule[eModule::kBPCI_R1] = "BPCI_R1";
  mapModule[eModule::kBPCI_R2] = "BPCI_R2";
  mapModule[eModule::kBPCI_R3] = "BPCI_R3";
  mapModule[eModule::kBPCI_T1] = "BPCI_T1";
  mapModule[eModule::kBSS_ACTS_STAT] = "BSS_ACTS_STAT";
  mapModule[eModule::kBSS_DATAG] = "BSS_DATAG";
  mapModule[eModule::kBSS_FACES] = "BSS_FACES";
  mapModule[eModule::kBSS_FD_INFO] = "BSS_FD_INFO";
  mapModule[eModule::kBSS_FD_MAIN] = "BSS_FD_MAIN";
  mapModule[eModule::kBSS_GM] = "BSS_GM";
  mapModule[eModule::kBSS_IN] = "BSS_IN";
  mapModule[eModule::kBSS_INFO] = "BSS_INFO";
  mapModule[eModule::kBSS_OUT] = "BSS_OUT";
  mapModule[eModule::kBSS_PARA_BIN] = "BSS_PARA_BIN";
  mapModule[eModule::kBSS_PARAM] = "BSS_PARAM";
  mapModule[eModule::kBSS_POS] = "BSS_POS";
  mapModule[eModule::kBSS_TUNING] = "BSS_TUNING";
  mapModule[eModule::kCAC] = "CAC";
  mapModule[eModule::kCAMSV_IMGO] = "CAMSV_IMGO";
  mapModule[eModule::kCNRBO] = "CNRBO";
  mapModule[eModule::kCNRO] = "CNRO";
  mapModule[eModule::kCONF_MAP] = "CONF_MAP";
  mapModule[eModule::kCSMCI] = "CSMCI";
  mapModule[eModule::kCSMCSI] = "CSMCSI";
  mapModule[eModule::kCSMCSO] = "CSMCSO";
  mapModule[eModule::kDBGBO_T1] = "DBGBO_T1";
  mapModule[eModule::kDBGO_T1] = "DBGO_T1";
  mapModule[eModule::kDEBUGPORT] = "DebugPort";
  mapModule[eModule::kDEPI] = "DEPI";
  mapModule[eModule::kDHZAI] = "DHZAI";
  mapModule[eModule::kDHZAO] = "DHZAO";
  mapModule[eModule::kDHZDI] = "DHZDI";
  mapModule[eModule::kDHZFEBI] = "DHZFEBI";
  mapModule[eModule::kDHZFEI] = "DHZFEI";
  mapModule[eModule::kDHZGI] = "DHZGI";
  mapModule[eModule::kDHZGO] = "DHZGO";
  mapModule[eModule::kDHZPAI] = "DHZPAI";
  mapModule[eModule::kDHZPGI] = "DHZPGI";
  mapModule[eModule::kDMGI] = "DMGI";
  mapModule[eModule::kDPEI_IMG_M] = "DPEI_IMG_M";
  mapModule[eModule::kDPEI_IMG_M_PRE] = "DPEI_IMG_M_PRE";
  mapModule[eModule::kDPEI_IMG_S] = "DPEI_IMG_S";
  mapModule[eModule::kDPEI_IMG_S_PRE] = "DPEI_IMG_S_PRE";
  mapModule[eModule::kDPEI_MASK_M] = "DPEI_MASK_M";
  mapModule[eModule::kDPEI_MASK_S] = "DPEI_MASK_S";
  mapModule[eModule::kDRZB2NO_R1] = "DRZB2NO_R1";
  mapModule[eModule::kDRZH2NO_R8] = "DRZH2NO_R8";
  mapModule[eModule::kDRZS4NO_R3] = "DRZS4NO_R3";
  mapModule[eModule::kDRZS4NO_T1] = "DRZS4NO_T1";
  mapModule[eModule::kDVP_ASF_ARM] = "DVP_ASF_ARM";
  mapModule[eModule::kDVP_ASF_HF] = "DVP_ASF_HF";
  mapModule[eModule::kDVP_ASF_R] = "DVP_ASF_R";
  mapModule[eModule::kDVP_DEPTH] = "DVP_DEPTH";
  mapModule[eModule::kDVP_WMF_HF] = "DVP_WMF_HF";
  mapModule[eModule::kDVP_WMF_R] = "DVP_WMF_R";
  mapModule[eModule::kDVS_CFM] = "DVS_CFM";
  mapModule[eModule::kDVS_DEPTH] = "DVS_DEPTH";
  mapModule[eModule::kDVS_DV] = "DVS_DV";
  mapModule[eModule::kDVS_DV_L] = "DVS_DV_L";
  mapModule[eModule::kDVS_DV_R] = "DVS_DV_R";
  mapModule[eModule::kDVS_HIST] = "DVS_HIST";
  mapModule[eModule::kEECSI] = "EECSI";
  mapModule[eModule::kFEFM_DEC_OUT] = "FEFM_DEC_OUT";
  mapModule[eModule::kFEO] = "FEO";
  mapModule[eModule::kFEO_D1] = "FEO_D1";
  mapModule[eModule::kFMB_L0] = "FMB_L0";
  mapModule[eModule::kFMB_L0_DBG] = "FMB_L0_DBG";
  mapModule[eModule::kFMB_L1] = "FMB_L1";
  mapModule[eModule::kFMB_L1_M0] = "FMB_L1_M0";
  mapModule[eModule::kFMO] = "FMO";
  mapModule[eModule::kFPRI_R1] = "FPRI_R1";
  mapModule[eModule::kFSC_OUT] = "FSC_OUT";
  mapModule[eModule::kFST] = "FST";
  mapModule[eModule::kFST_M0] = "FST_M0";
  mapModule[eModule::kFW_ME_TCY_O] = "FW_ME_TCY_O";
  mapModule[eModule::kFW_ME_TCY_P] = "FW_ME_TCY_P";
  mapModule[eModule::kFW_ME_TCY_TCYSO] = "FW_ME_TCY_TCYSO";
  mapModule[eModule::kFW_TSF_FLOATGAIN_OUTINFO] = "FW_TSF_FLOATGAIN_OUTINFO";
  mapModule[eModule::kFW_TSF_MRGTBL_OUTINFO] = "FW_TSF_MRGTBL_OUTINFO";
  mapModule[eModule::kFW_TSF_PLANE2BAYER_OUTINFO] =
      "FW_TSF_PLANE2BAYER_OUTINFO";
  mapModule[eModule::kFW_TSF_PLANE2INORDER_OUTINFO] =
      "FW_TSF_PLANE2INORDER_OUTINFO";
  mapModule[eModule::kFW_TSF_SWRA_OUTINFO] = "FW_TSF_SWRA_OUTINFO";
  mapModule[eModule::kFW_TSF_TRANS_OUTINFO] = "FW_TSF_TRANS_OUTINFO";
  mapModule[eModule::kFW_TSF_TSFPLUS_OUTINFO] = "FW_TSF_TSFPLUS_OUTINFO";
  mapModule[eModule::kFW_TSF_TSFSOSEP_OUTINFO] = "FW_TSF_TSFSOSEP_OUTINFO";
  mapModule[eModule::kFW_TSF_TSFSOTRANS_OUTINFO] = "FW_TSF_TSFSOTRANS_OUTINFO";
  mapModule[eModule::kFW_TSF_VRA_OUTINFO] = "FW_TSF_VRA_OUTINFO";
  mapModule[eModule::kFWAICS_CV] = "FWAICS_CV";
  mapModule[eModule::kFWAICS_LABEL] = "FWAICS_LABEL";
  mapModule[eModule::kFWCS_SNREE_CV] = "FWCS_SNREE_CV";
  mapModule[eModule::kFWCS_SNREE_SEG] = "FWCS_SNREE_SEG";
  mapModule[eModule::kFWCS_SNREE_INIMG] = "FWCS_SNREE_INIMG";
  mapModule[eModule::kFWDHZ_CROP] = "FWDHZ_CROP";
  mapModule[eModule::kFWDHZ_FD] = "FWDHZ_FD";
  mapModule[eModule::kFWDHZ_LEVEL] = "FWDHZ_LEVEL";
  mapModule[eModule::kFWDHZ_LEVEL_PREV] = "FWDHZ_LEVEL_PREV";
  mapModule[eModule::kFWDHZ_MAP] = "FWDHZ_MAP";
  mapModule[eModule::kFWDHZ_MAP_PREV] = "FWDHZ_MAP_PREV";
  mapModule[eModule::kFWDHZ_TNCSBO_T1] = "FWDHZ_TNCSBO_T1";
  mapModule[eModule::kFWDHZ_TNCSHO_T1] = "FWDHZ_TNCSHO_T1";
  mapModule[eModule::kFWDHZ_YUVBO_T2] = "FWDHZ_YUVBO_T2";
  mapModule[eModule::kFWDHZ_YUVBO_T3] = "FWDHZ_YUVBO_T3";
  mapModule[eModule::kFWDHZ_YUVO_T2] = "FWDHZ_YUVO_T2";
  mapModule[eModule::kFWDHZ_YUVO_T3] = "FWDHZ_YUVO_T3";
  mapModule[eModule::kFWME_FW_FST] = "FWME_FW_FST";
  mapModule[eModule::kFWME_FW_FST_P] = "FWME_FW_FST_P";
  mapModule[eModule::kFWME_HW_FST_1PASS] = "FWME_HW_FST_1PASS";
  mapModule[eModule::kFWME_HW_FST_MD0] = "FWME_HW_FST_MD0";
  mapModule[eModule::kFWME_HW_FST_MD0_3PASS_0] = "FWME_HW_FST_MD0_3PASS_0";
  mapModule[eModule::kFWME_HW_FST_MD1_3PASS_0] = "FWME_HW_FST_MD1_3PASS_0";
  mapModule[eModule::kFWME_MMG_FBFST] = "FWME_MMG_FBFST";
  mapModule[eModule::kFWME_MMG_FST] = "FWME_MMG_FST";
  mapModule[eModule::kFWME_MMG_RST] = "FWME_MMG_RST";
  mapModule[eModule::kFWME_TCY_FST] = "FWME_TCY_FST";
  mapModule[eModule::kFWME_WPE_FST] = "FWME_WPE_FST";
  mapModule[eModule::kFWMM_CAMERA_MV] = "FWMM_CAMERA_MV";
  mapModule[eModule::kFWMM_FBFST] = "FWMM_FBFST";
  mapModule[eModule::kFWMM_FST] = "FWMM_FST";
  mapModule[eModule::kFWMM_GYRO_MV] = "FWMM_GYRO_MV";
  mapModule[eModule::kFWMM_HW_FMB] = "FWMM_HW_FMB";
  mapModule[eModule::kFWMM_HW_FST] = "FWMM_HW_FST";
  mapModule[eModule::kFWMM_MIL] = "FWMM_MIL";
  mapModule[eModule::kFWMM_RST] = "FWMM_RST";
  mapModule[eModule::kFWMM_TUNING] = "FWMM_TUNING";
  mapModule[eModule::kFWTNC_DHZ_BCE_CURV_F0] = "FWTNC_DHZ_BCE_CURV_F0";
  mapModule[eModule::kFWTNC_DHZ_BCE_CURV_SL] = "FWTNC_DHZ_BCE_CURV_SL";
  mapModule[eModule::kFWTNC_DHZ_BCE_FD] = "FWTNC_DHZ_BCE_FD";
  mapModule[eModule::kFWTNC_DHZ_BCE_FLTCURV] = "FWTNC_DHZ_BCE_FLTCURV";
  mapModule[eModule::kFWTNC_DHZ_BCE_FLTCURV_PREV] =
      "FWTNC_DHZ_BCE_FLTCURV_PREV";
  mapModule[eModule::kFWTNC_DHZ_CROP] = "FWTNC_DHZ_CROP";
  mapModule[eModule::kFWTNC_DHZ_GGM_CURV] = "FWTNC_DHZ_GGM_CURV";
  mapModule[eModule::kFWTNC_DHZ_GTM_AE] = "FWTNC_DHZ_GTM_AE";
  mapModule[eModule::kFWTNC_DHZ_GTM_CURV_PREV] = "FWTNC_DHZ_GTM_CURV_PREV";
  mapModule[eModule::kFWTNC_DHZ_GTM_FACE_PARA] = "FWTNC_DHZ_GTM_FACE_PARA";
  mapModule[eModule::kFWTNC_DHZ_GTM_STR_TBL] = "FWTNC_DHZ_GTM_STR_TBL";
  mapModule[eModule::kFWTNC_DHZ_IGGM_CURV] = "FWTNC_DHZ_IGGM_CURV";
  mapModule[eModule::kFWTNC_DHZ_LEVEL] = "FWTNC_DHZ_LEVEL";
  mapModule[eModule::kFWTNC_DHZ_MAP] = "FWTNC_DHZ_MAP";
  mapModule[eModule::kFWTNC_DHZ_TNCSBO_T1] = "FWTNC_DHZ_TNCSBO_T1";
  mapModule[eModule::kFWTNC_DHZ_TNCSHO_T1] = "FWTNC_DHZ_TNCSHO_T1";
  mapModule[eModule::kFWTNC_DHZ_TNCSO_T1] = "FWTNC_DHZ_TNCSO_T1";
  mapModule[eModule::kGF_BLUR] = "GF_BLUR";
  mapModule[eModule::kGF_BLUR_BOK] = "GF_BLUR_BOK";
  mapModule[eModule::kGF_CFM] = "GF_CFM";
  mapModule[eModule::kGF_DEPTH] = "GF_DEPTH";
  mapModule[eModule::kGF_NVRAM] = "GF_NVRAM";
  mapModule[eModule::kGF_RESULT_INFO] = "GF_RESULT_INFO";
  mapModule[eModule::kGGRID_MAP_X] = "GGRID_MAP_X";
  mapModule[eModule::kGGRID_MAP_Y] = "GGRID_MAP_Y";
  mapModule[eModule::kGGRID_PARA_IN] = "GGRID_PARA_IN";
  mapModule[eModule::kGGRID_PARA_OUT] = "GGRID_PARA_OUT";
  mapModule[eModule::kGUIDE_IMG] = "GUIDE_IMG";
  mapModule[eModule::kGUIDE_IMG_C] = "GUIDE_IMG_C";
  mapModule[eModule::kGUIDE_IMG_PRE] = "GUIDE_IMG_PRE";
  mapModule[eModule::kGUIDE_IMG_PRE_WPE] = "GUIDE_IMG_PRE_WPE";
  mapModule[eModule::kGUIDE_IMG_Y] = "GUIDE_IMG_Y";
  mapModule[eModule::kGYRO_MV] = "GYRO_MV";
  mapModule[eModule::kHLS] = "HLS";
  mapModule[eModule::kHOMO_IN] = "HOMO_IN";
  mapModule[eModule::kHOMO_OUT] = "HOMO_OUT";
  mapModule[eModule::kHOMO_PARA] = "HOMO_PARA";
  mapModule[eModule::kHWMM_FST] = "HWMM_FST";
  mapModule[eModule::kHWMM_GYRO_MV] = "HWMM_GYRO_MV";
  mapModule[eModule::kHWMM_HW_FMB] = "HWMM_HW_FMB";
  mapModule[eModule::kHWMM_HW_FST] = "HWMM_HW_FST";
  mapModule[eModule::kHWMM_MIL] = "HWMM_MIL";
  mapModule[eModule::kIC_GYRO_FST] = "IC_GYRO_FST";
  mapModule[eModule::kIC_GYRO_MIL] = "IC_GYRO_MIL";
  mapModule[eModule::kIC_GYRO_MMG_FST] = "IC_GYRO_MMG_FST";
  mapModule[eModule::kIC_GYRO_MV_IN] = "IC_GYRO_MV_IN";
  mapModule[eModule::kIC_GYRO_MV_OUT] = "IC_GYRO_MV_OUT";
  mapModule[eModule::kIC_GYRO_TUNING] = "IC_GYRO_TUNING";
  mapModule[eModule::kIC_GYRO_WPE_MAP_CURR_X] = "IC_GYRO_WPE_MAP_CURR_X";
  mapModule[eModule::kIC_GYRO_WPE_MAP_CURR_Y] = "IC_GYRO_WPE_MAP_CURR_Y";
  mapModule[eModule::kIC_GYRO_WPE_MAP_PREV_X] = "IC_GYRO_WPE_MAP_PREV_X";
  mapModule[eModule::kIC_GYRO_WPE_MAP_PREV_Y] = "IC_GYRO_WPE_MAP_PREV_Y";
  mapModule[eModule::kIEIS_NVRAM] = "IEIS_NVRAM";
  mapModule[eModule::kIIR] = "IIR";
  mapModule[eModule::kIIR_PRE] = "IIR_PRE";
  mapModule[eModule::kIMG2BO] = "IMG2BO";
  mapModule[eModule::kIMG2O] = "IMG2O";
  mapModule[eModule::kIMG3BO] = "IMG3BO";
  mapModule[eModule::kIMG3O] = "IMG3O";
  mapModule[eModule::kIMG4BO] = "IMG4BO";
  mapModule[eModule::kIMG4O] = "IMG4O";
  mapModule[eModule::kIMGBI_D1] = "IMGBI_D1";
  mapModule[eModule::kIMGBI_T1] = "IMGBI_T1";
  mapModule[eModule::kIMGCI_D1] = "IMGCI_D1";
  mapModule[eModule::kIMGCI_T1] = "IMGCI_T1";
  mapModule[eModule::kIMGDI_D1] = "IMGDI_D1";
  mapModule[eModule::kIMGI_D1] = "IMGI_D1";
  mapModule[eModule::kIMGI_T1] = "IMGI_T1";
  mapModule[eModule::kIMGO] = "IMGO";
  mapModule[eModule::kIMGO_E1] = "IMGO_E1";
  mapModule[eModule::kIMGO_E2] = "IMGO_E2";
  mapModule[eModule::kIMGO_E3] = "IMGO_E3";
  mapModule[eModule::kIMGO_PROCESS] = "IMGO_PROCESS";
  mapModule[eModule::kIMGO_U1] = "IMGO_U1";
  mapModule[eModule::kIN_1PBAYER] = "IN_1PBAYER";
  mapModule[eModule::kIN_2PFULLG] = "IN_2PFULLG";
  mapModule[eModule::kIN_3PFULLG] = "IN_3PFULLG";
  mapModule[eModule::kIN_4PBAYER] = "IN_4PBAYER";
  mapModule[eModule::kIN_AUXI] = "IN_AUXI";
  mapModule[eModule::kIN_DATA_P1] = "IN_DATA_P1";
  mapModule[eModule::kIN_DATA_TRAW] = "IN_DATA_TRAW";
  mapModule[eModule::kIN_FRC] = "IN_FRC";
  mapModule[eModule::kIN_GYRO] = "IN_GYRO";
  mapModule[eModule::kISPINFO] = "ISPINFO";
  mapModule[eModule::kJPG] = "JPG";
  mapModule[eModule::kLMI] = "LMI";
  mapModule[eModule::kLSC] = "LSC";
  mapModule[eModule::kLSC_IN] = "LSC_IN";
  mapModule[eModule::kLSC_OUT] = "LSC_OUT";
  mapModule[eModule::kLSC_OUTINFO] = "LSC_OUTINFO";
  mapModule[eModule::kLTM_OUT] = "LTM_OUT";
  mapModule[eModule::kLTMSHO] = "LTMSHO";
  mapModule[eModule::kLTMSO] = "LTMSO";
  mapModule[eModule::kMEI_L0] = "MEI_L0";
  mapModule[eModule::kMEI_L0_P] = "MEI_L0_P";
  mapModule[eModule::kMEI_L1] = "MEI_L1";
  mapModule[eModule::kMEI_L1_P] = "MEI_L1_P";
  mapModule[eModule::kMETA_P1] = "META_P1";
  mapModule[eModule::kMETA_P1CRM] = "META_P1CRM";
  mapModule[eModule::kMETA_P1W] = "META_P1W";
  mapModule[eModule::kMETA_P2] = "META_P2";
  mapModule[eModule::kMETA_U1] = "META_U1";
  mapModule[eModule::kMIL] = "MIL";
  mapModule[eModule::kMMAP_DS0_X] = "MMAP_DS0_X";
  mapModule[eModule::kMMAP_DS0_Y] = "MMAP_DS0_Y";
  mapModule[eModule::kMMAP_DS1_X] = "MMAP_DS1_X";
  mapModule[eModule::kMMAP_DS1_Y] = "MMAP_DS1_Y";
  mapModule[eModule::kMMAP_DS2_X] = "MMAP_DS2_X";
  mapModule[eModule::kMMAP_DS2_Y] = "MMAP_DS2_Y";
  mapModule[eModule::kMMAP_X] = "MMAP_X";
  mapModule[eModule::kMMAP_Y] = "MMAP_Y";
  mapModule[eModule::kMMG_FST] = "MMG_FST";
  mapModule[eModule::kMMG_RST] = "MMG_RST";
  mapModule[eModule::kMV_L0] = "MV_L0";
  mapModule[eModule::kMV_L0_DBG] = "MV_L0_DBG";
  mapModule[eModule::kMV_L0_M0] = "MV_L0_M0";
  mapModule[eModule::kMV_L0_M1_P] = "MV_L0_M1_P";
  mapModule[eModule::kMV_L0_M2_P] = "MV_L0_M2_P";
  mapModule[eModule::kMV_L0_M3_P] = "MV_L0_M3_P";
  mapModule[eModule::kMV_L1] = "MV_L1";
  mapModule[eModule::kMV_L1_M0_P] = "MV_L1_M0_P";
  mapModule[eModule::kMV_L1_M2_P] = "MV_L1_M2_P";
  mapModule[eModule::kMV_L1_M3_P] = "MV_L1_M3_P";
  mapModule[eModule::kMV_PACK] = "MV_PACK";
  mapModule[eModule::kMV_PACK_M0] = "MV_PACK_M0";
  mapModule[eModule::kMV_PACK_M0_P] = "MV_PACK_M0_P";
  mapModule[eModule::kMV_PACK_M1_P] = "MV_PACK_M1_P";
  mapModule[eModule::kMV_PACK_M2_P] = "MV_PACK_M2_P";
  mapModule[eModule::kN3D_INIT_INFO] = "N3D_INIT_INFO";
  mapModule[eModule::kN3D_LOG] = "N3D_LOG";
  mapModule[eModule::kN3D_NVRAM_IN] = "N3D_NVRAM_IN";
  mapModule[eModule::kN3D_NVRAM_OUT] = "N3D_NVRAM_OUT";
  mapModule[eModule::kN3D_PROC_INFO] = "N3D_PROC_INFO";
}

void NddAutoGenExcel2C::Init_Module_Part2() {
  mapModule[eModule::kOFFLINE_AWB_IN_PARAM] = "OFFLINE_AWB_IN_PARAM";
  mapModule[eModule::kOIS_MAP_X] = "OIS_MAP_X";
  mapModule[eModule::kOIS_MAP_Y] = "OIS_MAP_Y";
  mapModule[eModule::kOUT_1PBAYER] = "OUT_1PBAYER";
  mapModule[eModule::kOUT_2PFULLG] = "OUT_2PFULLG";
  mapModule[eModule::kOUT_DATA] = "OUT_DATA";
  mapModule[eModule::kOUT_DBG] = "OUT_DBG";
  mapModule[eModule::kOUT_FRC] = "OUT_FRC";
  mapModule[eModule::kP1_DEPTH] = "P1_DEPTH";
  mapModule[eModule::kP1_FE] = "P1_FE";
  mapModule[eModule::kPARAM_IN] = "PARAM_IN";
  mapModule[eModule::kPARAM_OUT] = "PARAM_OUT";
  mapModule[eModule::kPIMGBI_P1] = "PIMGBI_P1";
  mapModule[eModule::kPIMGCI_P1] = "PIMGCI_P1";
  mapModule[eModule::kPIMGI_P1] = "PIMGI_P1";
  mapModule[eModule::kPOST_SW] = "POST_SW";
  mapModule[eModule::kPS_MAP_X] = "PS_MAP_X";
  mapModule[eModule::kPS_MAP_Y] = "PS_MAP_Y";
  mapModule[eModule::kRAWI_R2] = "RAWI_R2";
  mapModule[eModule::kRECBI_D1] = "RECBI_D1";
  mapModule[eModule::kRECBI_D2] = "RECBI_D2";
  mapModule[eModule::kRECBI_D3] = "RECBI_D3";
  mapModule[eModule::kRECI_D1] = "RECI_D1";
  mapModule[eModule::kRECI_D2] = "RECI_D2";
  mapModule[eModule::kRECI_D3] = "RECI_D3";
  mapModule[eModule::kREG_DHZE] = "REG_DHZE";
  mapModule[eModule::kREG_DIP] = "REG_DIP";
  mapModule[eModule::kREG_DPE] = "REG_DPE";
  mapModule[eModule::kREG_LTRAW] = "REG_LTRAW";
  mapModule[eModule::kREG_ME] = "REG_ME";
  mapModule[eModule::kREG_MM] = "REG_MM";
  mapModule[eModule::kREG_P1] = "REG_P1";
  mapModule[eModule::kREG_PQDIP_A] = "REG_PQDIP_A";
  mapModule[eModule::kREG_PQDIP_B] = "REG_PQDIP_B";
  mapModule[eModule::kREG_TRAW] = "REG_TRAW";
  mapModule[eModule::kREG_WPE] = "REG_WPE";
  mapModule[eModule::kREG_WPEC] = "REG_WPEC";
  mapModule[eModule::kREG_WPET] = "REG_WPET";
  mapModule[eModule::kREG_XTRAW] = "REG_XTRAW";
  mapModule[eModule::kRGBWI_R1] = "RGBWI_R1";
  mapModule[eModule::kRZH1N2TBO_R1] = "RZH1N2TBO_R1";
  mapModule[eModule::kRZH1N2TBO_R3] = "RZH1N2TBO_R3";
  mapModule[eModule::kRZH1N2TO_R1] = "RZH1N2TO_R1";
  mapModule[eModule::kRZH1N2TO_R2] = "RZH1N2TO_R2";
  mapModule[eModule::kRZH1N2TO_R3] = "RZH1N2TO_R3";
  mapModule[eModule::kSAT_IN_PARAM_PRE_TPI_IN] = "SAT_IN_PARAM_PRE_TPI_IN";
  mapModule[eModule::kSAT_IN_PARAM_PRE_TPI_OUT] = "SAT_IN_PARAM_PRE_TPI_OUT";
  mapModule[eModule::kSAT_IN_PARAM_SENSOR_CONTROL_IN] =
      "SAT_IN_PARAM_SENSOR_CONTROL_IN";
  mapModule[eModule::kSAT_IN_PARAM_SENSOR_CONTROL_OUT] =
      "SAT_IN_PARAM_SENSOR_CONTROL_OUT";
  mapModule[eModule::kSHAD_CAL_INFO] = "SHAD_CAL_INFO";
  mapModule[eModule::kSNR_FACE_INFO] = "SNR_FACE_INFO";
  mapModule[eModule::kSNRAIMI] = "SNRAIMI";
  mapModule[eModule::kSNRCSI] = "SNRCSI";
  mapModule[eModule::kSTT_PACK] = "STT_PACK";
  mapModule[eModule::kSTT_PACK_M0] = "STT_PACK_M0";
  mapModule[eModule::kSW_RAW_IN] = "SW_RAW_IN";
  mapModule[eModule::kSWAA_IN_PARAM] = "SWAA_IN_PARAM";
  mapModule[eModule::kSWDATA] = "SwData";
  mapModule[eModule::kSWME_CONF_MAP] = "SWME_CONF_MAP";
  mapModule[eModule::kSWME_GMV_IN] = "SWME_GMV_IN";
  mapModule[eModule::kSWME_IN] = "SWME_IN";
  mapModule[eModule::kSWME_IN_BASE] = "SWME_IN_BASE";
  mapModule[eModule::kSWME_IN_REF] = "SWME_IN_REF";
  mapModule[eModule::kSWME_OUT] = "SWME_OUT";
  mapModule[eModule::kSWME_PARA_BIN] = "SWME_PARA_BIN";
  mapModule[eModule::kSWME_PARAM] = "SWME_PARAM";
  mapModule[eModule::kSWME_TUNING] = "SWME_TUNING";
  mapModule[eModule::kSWME_WPE_X_MAP] = "SWME_WPE_X_MAP";
  mapModule[eModule::kSWME_WPE_Y_MAP] = "SWME_WPE_Y_MAP";
  mapModule[eModule::kSWME_WPEX_MAP] = "SWME_WPEX_MAP";
  mapModule[eModule::kSWME_WPEY_MAP] = "SWME_WPEY_MAP";
  mapModule[eModule::kTCCSI_P1] = "TCCSI_P1";
  mapModule[eModule::kTCCSO_P1] = "TCCSO_P1";
  mapModule[eModule::kTCYSO_R1] = "TCYSO_R1";
  mapModule[eModule::kTIMGO] = "TIMGO";
  mapModule[eModule::kTIMGO_T1] = "TIMGO_T1";
  mapModule[eModule::kTNC_OUT] = "TNC_OUT";
  mapModule[eModule::kTNCBO_D1] = "TNCBO_D1";
  mapModule[eModule::kTNCO_D1] = "TNCO_D1";
  mapModule[eModule::kTNCSBO_D1] = "TNCSBO_D1";
  mapModule[eModule::kTNCSBO_T1] = "TNCSBO_T1";
  mapModule[eModule::kTNCSHO_D1] = "TNCSHO_D1";
  mapModule[eModule::kTNCSHO_T1] = "TNCSHO_T1";
  mapModule[eModule::kTNCSO_D1] = "TNCSO_D1";
  mapModule[eModule::kTNCSO_T1] = "TNCSO_T1";
  mapModule[eModule::kTNCSYO_D1] = "TNCSYO_D1";
  mapModule[eModule::kTNCSYO_R1] = "TNCSYO_R1";
  mapModule[eModule::kTNCSYO_T1] = "TNCSYO_T1";
  mapModule[eModule::kTNRAIMI] = "TNRAIMI";
  mapModule[eModule::kTNRCI] = "TNRCI";
  mapModule[eModule::kTNRLI] = "TNRLI";
  mapModule[eModule::kTNRMI] = "TNRMI";
  mapModule[eModule::kTNRMO] = "TNRMO";
  mapModule[eModule::kTNRSI] = "TNRSI";
  mapModule[eModule::kTNRSO] = "TNRSO";
  mapModule[eModule::kTNRVBI] = "TNRVBI";
  mapModule[eModule::kTNRWI] = "TNRWI";
  mapModule[eModule::kTNRWO] = "TNRWO";
  mapModule[eModule::kTSFDBG_R1] = "TSFDBG_R1";
  mapModule[eModule::kTSFDBG_R2] = "TSFDBG_R2";
  mapModule[eModule::kTSFDBG2_R1] = "TSFDBG2_R1";
  mapModule[eModule::kTSFDBG2_R2] = "TSFDBG2_R2";
  mapModule[eModule::kTSFSO_R1] = "TSFSO_R1";
  mapModule[eModule::kTSFSO_R2] = "TSFSO_R2";
  mapModule[eModule::kTSFSO_SW1] = "TSFSO_SW1";
  mapModule[eModule::kTSFSO_SW2] = "TSFSO_SW2";
  mapModule[eModule::kUFDI_T1] = "UFDI_T1";
  mapModule[eModule::kVAINR_APU_NVRAM] = "VAINR_APU_NVRAM";
  mapModule[eModule::kVAINR_AUXI_IN_DATA] = "VAINR_AUXI_IN_DATA";
  mapModule[eModule::kVAINR_AUXI_OUT_DATA] = "VAINR_AUXI_OUT_DATA";
  mapModule[eModule::kVAINR_PARAM_AUXIINPUT] = "VAINR_PARAM_AUXIINPUT";
  mapModule[eModule::kVAINR_PARAM_AUXIOUTPUT] = "VAINR_PARAM_AUXIOUTPUT";
  mapModule[eModule::kVAINR_PARAM_DETAILEXTBUFINFO] =
      "VAINR_PARAM_DETAILEXTBUFINFO";
  mapModule[eModule::kVAINR_PARAM_INITINFO] = "VAINR_PARAM_INITINFO";
  mapModule[eModule::kVAINR_PARAM_PROCESSINPUT] = "VAINR_PARAM_PROCESSINPUT";
  mapModule[eModule::kVAINR_PARAM_PROCESSOUTPUT] = "VAINR_PARAM_PROCESSOUTPUT";
  mapModule[eModule::kVAINR_PARAM_WPEQUERYIN] = "VAINR_PARAM_WPEQUERYIN";
  mapModule[eModule::kVAINR_PARAM_WPEROIINFO] = "VAINR_PARAM_WPEROIINFO";
  mapModule[eModule::kVAINR_PARAM_WRK_ALPHA] = "VAINR_PARAM_WRK_ALPHA";
  mapModule[eModule::kVAINR_PARAM_WRK_IN_FRC] = "VAINR_PARAM_WRK_IN_FRC";
  mapModule[eModule::kVAINR_PARAM_WRK_MDLA_G] = "VAINR_PARAM_WRK_MDLA_G";
  mapModule[eModule::kVAINR_PARAM_WRK_MDLA_RBA] = "VAINR_PARAM_WRK_MDLA_RBA";
  mapModule[eModule::kVAINR_PARAM_WRK_OUT_FRC] = "VAINR_PARAM_WRK_OUT_FRC";
  mapModule[eModule::kVAINR_PARAM_WRK_RESIDUAL] = "VAINR_PARAM_WRK_RESIDUAL";
  mapModule[eModule::kVAINR_PARAM_WRKBUFINFO] = "VAINR_PARAM_WRKBUFINFO";
  mapModule[eModule::kVAINR_PROC_IN_AUXI] = "VAINR_PROC_IN_AUXI";
  mapModule[eModule::kVAINR_PROC_IN_CURRENT] = "VAINR_PROC_IN_CURRENT";
  mapModule[eModule::kVAINR_PROC_IN_FRC] = "VAINR_PROC_IN_FRC";
  mapModule[eModule::kVAINR_PROC_IN_PREVIOUS] = "VAINR_PROC_IN_PREVIOUS";
  mapModule[eModule::kVAINR_PROC_OUT_FRC] = "VAINR_PROC_OUT_FRC";
  mapModule[eModule::kVAINR_PROC_OUT_ISP] = "VAINR_PROC_OUT_ISP";
  mapModule[eModule::kVAINR_PROC_OUT_RNN] = "VAINR_PROC_OUT_RNN";
  mapModule[eModule::kVAINR_SYS_NVRAM] = "VAINR_SYS_NVRAM";
  mapModule[eModule::kVAINR_WRK_ALPHA] = "VAINR_WRK_ALPHA";
  mapModule[eModule::kVAINR_WRK_IN_FRC] = "VAINR_WRK_IN_FRC";
  mapModule[eModule::kVAINR_WRK_MDLA_G] = "VAINR_WRK_MDLA_G";
  mapModule[eModule::kVAINR_WRK_MDLA_RBA] = "VAINR_WRK_MDLA_RBA";
  mapModule[eModule::kVAINR_WRK_OUT_FRC] = "VAINR_WRK_OUT_FRC";
  mapModule[eModule::kVAINR_WRK_RESIDUAL] = "VAINR_WRK_RESIDUAL";
  mapModule[eModule::kVIPBI] = "VIPBI";
  mapModule[eModule::kVIPI] = "VIPI";
  mapModule[eModule::kVWMT_IN_VECT] = "VWMT_IN_VECT";
  mapModule[eModule::kVWMT_OUT_BWM_X] = "VWMT_OUT_BWM_X";
  mapModule[eModule::kVWMT_OUT_BWM_Y] = "VWMT_OUT_BWM_Y";
  mapModule[eModule::kVWMT_OUT_FWM_X] = "VWMT_OUT_FWM_X";
  mapModule[eModule::kVWMT_OUT_FWM_Y] = "VWMT_OUT_FWM_Y";
  mapModule[eModule::kVWMT_OUT_X] = "VWMT_OUT_X";
  mapModule[eModule::kVWMT_OUT_Y] = "VWMT_OUT_Y";
  mapModule[eModule::kVWMT_PARA_OUT] = "VWMT_PARA_OUT";
  mapModule[eModule::kVWMT_PARAM_PROC_PARA] = "VWMT_PARAM_PROC_PARA";
  mapModule[eModule::kVWMT_PARAM_SET] = "VWMT_PARAM_SET";
  mapModule[eModule::kWARP_RSZ_X_IN] = "WARP_RSZ_X_IN";
  mapModule[eModule::kWARP_RSZ_X_OUT] = "WARP_RSZ_X_OUT";
  mapModule[eModule::kWARP_RSZ_Y_IN] = "WARP_RSZ_Y_IN";
  mapModule[eModule::kWARP_RSZ_Y_OUT] = "WARP_RSZ_Y_OUT";
  mapModule[eModule::kWDMAO] = "WDMAO";
  mapModule[eModule::kWPE_MAP_RZ_X_IN] = "WPE_MAP_RZ_X_IN";
  mapModule[eModule::kWPE_MAP_RZ_X_OUT] = "WPE_MAP_RZ_X_OUT";
  mapModule[eModule::kWPE_MAP_RZ_Y_IN] = "WPE_MAP_RZ_Y_IN";
  mapModule[eModule::kWPE_MAP_RZ_Y_OUT] = "WPE_MAP_RZ_Y_OUT";
  mapModule[eModule::kWPE_MAP_X] = "WPE_MAP_X";
  mapModule[eModule::kWPE_MAP_Y] = "WPE_MAP_Y";
  mapModule[eModule::kWPE_MASK] = "WPE_MASK";
  mapModule[eModule::kWPE_ROT_MAP_X] = "WPE_ROT_MAP_X";
  mapModule[eModule::kWPE_ROT_MAP_Y] = "WPE_ROT_MAP_Y";
  mapModule[eModule::kWPEC_MAP_X] = "WPEC_MAP_X";
  mapModule[eModule::kWPEC_MAP_Y] = "WPEC_MAP_Y";
  mapModule[eModule::kWPEC_MASK] = "WPEC_MASK";
  mapModule[eModule::kWPECI] = "WPECI";
  mapModule[eModule::kWPECO] = "WPECO";
  mapModule[eModule::kWPEI] = "WPEI";
  mapModule[eModule::kWPEO] = "WPEO";
  mapModule[eModule::kWPET_MAP_X] = "WPET_MAP_X";
  mapModule[eModule::kWPET_MAP_Y] = "WPET_MAP_Y";
  mapModule[eModule::kWPET_MASK] = "WPET_MASK";
  mapModule[eModule::kWPETI] = "WPETI";
  mapModule[eModule::kWPETO] = "WPETO";
  mapModule[eModule::kWROTO] = "WROTO";
  mapModule[eModule::kXTFDBO] = "XTFDBO";
  mapModule[eModule::kXTFDO] = "XTFDO";
  mapModule[eModule::kXTMEO] = "XTMEO";
  mapModule[eModule::kYUVBO_R1] = "YUVBO_R1";
  mapModule[eModule::kYUVBO_R2] = "YUVBO_R2";
  mapModule[eModule::kYUVBO_R3] = "YUVBO_R3";
  mapModule[eModule::kYUVBO_R4] = "YUVBO_R4";
  mapModule[eModule::kYUVBO_R5] = "YUVBO_R5";
  mapModule[eModule::kYUVBO_T1] = "YUVBO_T1";
  mapModule[eModule::kYUVBO_T2] = "YUVBO_T2";
  mapModule[eModule::kYUVBO_T3] = "YUVBO_T3";
  mapModule[eModule::kYUVBO_T4] = "YUVBO_T4";
  mapModule[eModule::kYUVBO_U1] = "YUVBO_U1";
  mapModule[eModule::kYUVBO_U2] = "YUVBO_U2";
  mapModule[eModule::kYUVCO_R1] = "YUVCO_R1";
  mapModule[eModule::kYUVDO_R1] = "YUVDO_R1";
  mapModule[eModule::kYUVO_R1] = "YUVO_R1";
  mapModule[eModule::kYUVO_R2] = "YUVO_R2";
  mapModule[eModule::kYUVO_R3] = "YUVO_R3";
  mapModule[eModule::kYUVO_R4] = "YUVO_R4";
  mapModule[eModule::kYUVO_R5] = "YUVO_R5";
  mapModule[eModule::kYUVO_T1] = "YUVO_T1";
  mapModule[eModule::kYUVO_T2] = "YUVO_T2";
  mapModule[eModule::kYUVO_T3] = "YUVO_T3";
  mapModule[eModule::kYUVO_T4] = "YUVO_T4";
  mapModule[eModule::kYUVO_T5] = "YUVO_T5";
  mapModule[eModule::kYUVO_U1] = "YUVO_U1";
  mapModule[eModule::kYUVO_U2] = "YUVO_U2";
  mapModule[eModule::kSWLTM_OPEN_PARAM] = "SWLTM_OPEN_PARAM";
  mapModule[eModule::kSWLTM_P2_PARAM] = "SWLTM_P2_PARAM";
  mapModule[eModule::kSWLTM_P3_PARAM] = "SWLTM_P3_PARAM";
  mapModule[eModule::kSWLTM_PROCESS_PARAM] = "SWLTM_PROCESS_PARAM";
  mapModule[eModule::kSWLTM_IN] = "SWLTM_IN";
  mapModule[eModule::kSWLTM_OUT] = "SWLTM_OUT";
}

void NddAutoGenExcel2C::Init_Argument() {
  mapCategory[eCategory::kCAPTURE] = "Capture";
  mapCategory[eCategory::kSTREAMING] = "Streaming";

  mapSensorId[eSensorId::kMAIN] = "main";
  mapSensorId[eSensorId::kSUB] = "sub";
  mapSensorId[eSensorId::kMAIN2] = "main2";
  mapSensorId[eSensorId::kSUB2] = "sub2";
  mapSensorId[eSensorId::kMAIN3] = "main3";
  mapSensorId[eSensorId::kSUB3] = "sub3";
  mapSensorId[eSensorId::kMAIN4] = "main4";
  mapSensorId[eSensorId::kSUB4] = "sub4";
  mapSensorId[eSensorId::kMAIN5] = "main5";
  mapSensorId[eSensorId::kSUB5] = "sub5";
  mapSensorId[eSensorId::kMAIN6] = "main6";
  mapSensorId[eSensorId::kSUB6] = "sub6";

  mapSensorFeatureMode[eSensorFeatureMode::kOFF] = "Off";
  mapSensorFeatureMode[eSensorFeatureMode::kMHDR] = "mHDR";
  mapSensorFeatureMode[eSensorFeatureMode::kMS_2EXP_SE_NE] = "ms_2exp_se_ne";
  mapSensorFeatureMode[eSensorFeatureMode::kMS_2EXP_NE_SE] = "ms_2exp_ne_se";
  mapSensorFeatureMode[eSensorFeatureMode::kSTG_2EXP_NE_SE] = "stg_2exp_ne_se";
  mapSensorFeatureMode[eSensorFeatureMode::kSTG_3EXP_NE_ME_SE] =
      "stg_3exp_ne_me_se";
  mapSensorFeatureMode[eSensorFeatureMode::kRCFG_1EXP_NE] = "rcfg_1exp_ne";
  mapSensorFeatureMode[eSensorFeatureMode::kDCG_2EXP_DCG12] = "dcg_2exp_dcg12";
  mapSensorFeatureMode[eSensorFeatureMode::kDCG_2EXP_DCG14] = "dcg_2exp_dcg14";
  mapSensorFeatureMode[eSensorFeatureMode::kDCG_2EXP_HCG_LCG] =
      "dcg_2exp_hcg_lcg";
  mapSensorFeatureMode[eSensorFeatureMode::kDCG_3EXP_DCG12_SGE] =
      "dcg_3exp_dcg12_sge";
  mapSensorFeatureMode[eSensorFeatureMode::kDCG_3EXP_DCG14_SGE] =
      "dcg_3exp_dcg14_sge";
  mapSensorFeatureMode[eSensorFeatureMode::kDCG_3EXP_SGE_DCG12] =
      "dcg_3exp_sge_dcg12";
  mapSensorFeatureMode[eSensorFeatureMode::kDCG_3EXP_SGE_DCG14] =
      "dcg_3exp_sge_dcg14";
  mapSensorFeatureMode[eSensorFeatureMode::kDCG_3EXP_HCG_LCG_SGE] =
      "dcg_3exp_hcg_lcg_sge";
  mapSensorFeatureMode[eSensorFeatureMode::kDCG_3EXP_SGE_HCG_LCG] =
      "dcg_3exp_sge_hcg_lcg";
  mapSensorFeatureMode[eSensorFeatureMode::kFC_2EXP_QUAD] = "fc_2exp_quad";
  mapSensorFeatureMode[eSensorFeatureMode::kFC_3EXP_QUAD] = "fc_3exp_quad";
  mapSensorFeatureMode[eSensorFeatureMode::kFMTFC_2EXP_NE_SE] =
      "fmtfc_2exp_ne_se";
  mapSensorFeatureMode[eSensorFeatureMode::kFMTFC_3EXP_NE_ME_SE] =
      "fmtfc_3exp_ne_me_se";
  mapSensorFeatureMode[eSensorFeatureMode::kQDOL4_4EXP_MQD12_MQD12] =
      "qdol4_4exp_mqd12_mqd12";
  mapSensorFeatureMode[eSensorFeatureMode::kQDOL4_4EXP_MQD14_MQD14] =
      "qdol4_4exp_mqd14_mqd14";
  mapSensorFeatureMode[eSensorFeatureMode::kQDOL4_3EXP_NE_MQD12] =
      "qdol4_3exp_ne_mqd12";
  mapSensorFeatureMode[eSensorFeatureMode::kQDOL4_3EXP_NE_MQD14] =
      "qdol4_3exp_ne_mqd14";
  mapSensorFeatureMode[eSensorFeatureMode::kQDOL4_3EXP_MQD12_SE] =
      "qdol4_3exp_mqd12_se";
  mapSensorFeatureMode[eSensorFeatureMode::kQDOL4_3EXP_MQD14_SE] =
      "qdol4_3exp_mqd14_se";
  mapSensorFeatureMode[eSensorFeatureMode::kFC_2EXP_MQD12] = "fc_2exp_mqd12";
  mapSensorFeatureMode[eSensorFeatureMode::kFC_2EXP_MQD14] = "fc_2exp_mqd14";
  mapSensorFeatureMode[eSensorFeatureMode::kLBMF_2EXP_SE_NE] =
      "lbmf_2exp_se_ne";
  mapSensorFeatureMode[eSensorFeatureMode::kLBMF_2EXP_NE_SE] =
      "lbmf_2exp_ne_se";
  mapSensorFeatureMode[eSensorFeatureMode::kLBMF_3EXP_SE_ME_NE] =
      "lbmf_3exp_se_me_ne";
  mapSensorFeatureMode[eSensorFeatureMode::kLBMF_3EXP_NE_ME_SE] =
      "lbmf_3exp_ne_me_se";
  mapSensorFeatureMode[eSensorFeatureMode::kTCG_3EXP_HCG_MCG_LCG] =
      "tcg_3exp_hcg_mcg_lcg";
  mapSensorFeatureMode[eSensorFeatureMode::kTCG_3EXP_TCG16] = "tcg_3exp_tcg16";
  mapSensorFeatureMode[eSensorFeatureMode::kTCG_3EXP_TCG18] = "tcg_3exp_tcg18";

  mapSensorExp[eSensorExp::kNOREXP] = "NorExp";
  mapSensorExp[eSensorExp::kSHTEXP] = "ShtExp";
  mapSensorExp[eSensorExp::kMIDEXP] = "MidExp";
  mapSensorExp[eSensorExp::kNOREXP_SHTEXP] = "NorExp_ShtExp";
  mapSensorExp[eSensorExp::kNOREXP_MIDEXP_SHTEXP] = "NorExp_MidExp_ShtExp";
  mapSensorExp[eSensorExp::kMIDEXP_SHTEXP] = "MidExp_ShtExp";

  mapExpOdr[eExpOdr::kE1] = "E1";
  mapExpOdr[eExpOdr::kE2] = "E2";
  mapExpOdr[eExpOdr::kE3] = "E3";
  mapExpOdr[eExpOdr::kE1_E2] = "E1_E2";
  mapExpOdr[eExpOdr::kE2_E3] = "E2_E3";
  mapExpOdr[eExpOdr::kE1_E2_E3] = "E1_E2_E3";

  mapDualCamId[eDualCamId::kMASTER] = "Master";
  mapDualCamId[eDualCamId::kSLAVE] = "Slave";

  mapCoreEngineInfo[eCoreEngineInfo::kR2R] = "R2R";
  mapCoreEngineInfo[eCoreEngineInfo::kR2Y] = "R2Y";
  mapCoreEngineInfo[eCoreEngineInfo::kG2Y] = "G2Y";
  mapCoreEngineInfo[eCoreEngineInfo::kY2Y] = "Y2Y";
  mapCoreEngineInfo[eCoreEngineInfo::kY2J] = "Y2J";
  mapCoreEngineInfo[eCoreEngineInfo::kMFNR] = "MFNR";
  mapCoreEngineInfo[eCoreEngineInfo::kAINR] = "AINR";
  mapCoreEngineInfo[eCoreEngineInfo::kMCNR] = "MCNR";
  mapCoreEngineInfo[eCoreEngineInfo::k2PASS_MCNR_1RUN] = "2PASS_MCNR_1RUN";
  mapCoreEngineInfo[eCoreEngineInfo::k2PASS_MCNR_2RUN] = "2PASS_MCNR_2RUN";
  mapCoreEngineInfo[eCoreEngineInfo::kHWME] = "HWME";
  mapCoreEngineInfo[eCoreEngineInfo::kWPE_PQDIP] = "WPE_PQDIP";
  mapCoreEngineInfo[eCoreEngineInfo::kWPE] = "WPE";
  mapCoreEngineInfo[eCoreEngineInfo::kPQDIP] = "PQDIP";
}

void NddAutoGenExcel2C::Init_Convert() {
  convert_names["Platform"] = &NddAutoGenExcel2C::ConvertNameRule_Platform;
  convert_names["Prefix"] = &NddAutoGenExcel2C::ConvertNameRule_Prefix;
  convert_names["SensorId"] = &NddAutoGenExcel2C::ConvertNameRule_SensorId;
  convert_names["SensorMode"] = &NddAutoGenExcel2C::ConvertNameRule_SensorMode;
  convert_names["Stage"] = &NddAutoGenExcel2C::ConvertNameRule_Stage;
  convert_names["Feature"] = &NddAutoGenExcel2C::ConvertNameRule_Feature;
  convert_names["Action"] = &NddAutoGenExcel2C::ConvertNameRule_Action;
  convert_names["CustomFeature"] =
      &NddAutoGenExcel2C::ConvertNameRule_CustomFeature;
  convert_names["SensorFeatureMode"] =
      &NddAutoGenExcel2C::ConvertNameRule_SensorFeatureMode;
  convert_names["UserStr"] = &NddAutoGenExcel2C::ConvertNameRule_UserStr;
  convert_names["Padding"] = &NddAutoGenExcel2C::ConvertNameRule_Padding;
  convert_names["Size"] = &NddAutoGenExcel2C::ConvertNameRule_Size;
  convert_names["Bit"] = &NddAutoGenExcel2C::ConvertNameRule_Bit;
  convert_names["BayerOrder"] = &NddAutoGenExcel2C::ConvertNameRule_BayerOrder;
  convert_names["Sign"] = &NddAutoGenExcel2C::ConvertNameRule_Sign;
  convert_names["Cell"] = &NddAutoGenExcel2C::ConvertNameRule_Cell;
  convert_names["Port"] = &NddAutoGenExcel2C::ConvertNameRule_Port;
  convert_names["Plane"] = &NddAutoGenExcel2C::ConvertNameRule_Plane;
  convert_names["Format"] = &NddAutoGenExcel2C::ConvertNameRule_Format;
  convert_names["Delay"] = &NddAutoGenExcel2C::ConvertNameRule_Delay;
  convert_names["Layer"] = &NddAutoGenExcel2C::ConvertNameRule_Layer;
  convert_names["Batchfid"] = &NddAutoGenExcel2C::ConvertNameRule_Batchfid;
  convert_names["Tile"] = &NddAutoGenExcel2C::ConvertNameRule_Tile;
  convert_names["SensorExp"] = &NddAutoGenExcel2C::ConvertNameRule_SensorExp;
  convert_names["ExpOdr"] = &NddAutoGenExcel2C::ConvertNameRule_ExpOdr;
  convert_names["DualCamId"] = &NddAutoGenExcel2C::ConvertNameRule_DualCamId;
  convert_names["Version"] = &NddAutoGenExcel2C::ConvertNameRule_Version;
  convert_names["FPRMapSize"] = &NddAutoGenExcel2C::ConvertNameRule_FPRMapSize;
  convert_names["SttId"] = &NddAutoGenExcel2C::ConvertNameRule_SttId;
  convert_names["CoreEngineInfo"] =
      &NddAutoGenExcel2C::ConvertNameRule_CoreEngineInfo;
  convert_names["OnlyBss"] = &NddAutoGenExcel2C::ConvertNameRule_OnlyBss;
}

string NddAutoGenExcel2C::ConvertNameRule_Platform(NddData& data) {
  char out_char[100] = {'\0'};
  size_t count = 0;
  if (data.platform >= 0)
    count = snprintf(out_char, sizeof(out_char), "-p%d", data.platform);
  if (count >= 100)
    return string("");
  string out_str(out_char);
  return out_str;
}

string NddAutoGenExcel2C::ConvertNameRule_Prefix(NddData& data) {
  char out_char[100] = {'\0'};
  size_t count = 0;
  if ((data.timestamp >= 0) && (data.requestNo >= 0) && (data.frameNo >= 0))
    count = snprintf(out_char, sizeof(out_char),
                     "%09d-%04d-%04d", data.timestamp,
                     data.requestNo % 10000, data.frameNo % 10000);
  if (count >= 100)
    return string("");
  string out_str(out_char);
  return out_str;
}

string NddAutoGenExcel2C::ConvertNameRule_SensorId(NddData& data) {
  char out_char[100] = {'\0'};
  size_t count = 0;
  if (static_cast<int>(data.sensorId) != INVALID_VALUE)
    count = snprintf(out_char, sizeof(out_char), "-%s",
             mapSensorId[data.sensorId].c_str());
  else
    count = snprintf(out_char, sizeof(out_char), "-INVALID_SENSORID");
  if (count >= 100)
    return string("");
  string out_str(out_char);
  return out_str;
}

string NddAutoGenExcel2C::ConvertNameRule_SensorMode(NddData& data) {
  char out_char[100] = {'\0'};
  size_t count = 0;
  if (data.sensorMode >= 0)
    count = snprintf(out_char, sizeof(out_char), "-sm%02d", data.sensorMode);
  if (count >= 100)
    return string("");
  string out_str(out_char);
  return out_str;
}

string NddAutoGenExcel2C::ConvertNameRule_Stage(NddData& data) {
  char out_char[100] = {'\0'};
  size_t count = 0;
  if (data.stage != INVALID_VALUE && data.stage >= 0)
    count = snprintf(out_char, sizeof(out_char), "-%s", strEStage[data.stage]);
  else
    count = snprintf(out_char, sizeof(out_char), "-INVALID_STAGE");
  if (count >= 100)
    return string("");
  string out_str(out_char);
  return out_str;
}

string NddAutoGenExcel2C::ConvertNameRule_Feature(NddData& data) {
  char out_char[100] = {'\0'};
  size_t count = 0;
  if (data.feature != INVALID_VALUE && data.feature >= 0)
    count = snprintf(out_char, sizeof(out_char), "-%s",
                     strEFeature[data.feature]);
  else
    count = snprintf(out_char, sizeof(out_char), "-INVALID_FEATURE");
  if (count >= 100)
    return string("");
  string out_str(out_char);
  return out_str;
}

string NddAutoGenExcel2C::ConvertNameRule_Action(NddData& data) {
  char out_char[100] = {'\0'};
  size_t count = 0;
  if (data.action != INVALID_VALUE && data.action >= 0)
    count = snprintf(out_char, sizeof(out_char), "-%s",
                     strEAction[data.action]);
  if (count >= 100)
    return string("");
  string out_str(out_char);
  return out_str;
}

string NddAutoGenExcel2C::ConvertNameRule_CustomFeature(NddData& data) {
  char out_char[100] = {'\0'};
  size_t count = 0;
  if (data.customFeature != INVALID_VALUE && data.customFeature >= 0)
    count = snprintf(out_char, sizeof(out_char), "-%s",
                     strECustomFeature[data.customFeature]);
  if (count >= 100)
    return string("");
  string out_str(out_char);
  return out_str;
}

string NddAutoGenExcel2C::ConvertNameRule_SensorFeatureMode(NddData& data) {
  char out_char[100] = {'\0'};
  size_t count = 0;
  if (static_cast<int>(data.hdrMode) != INVALID_VALUE)
    count = snprintf(out_char, sizeof(out_char), "-%s",
                     mapSensorFeatureMode[data.hdrMode].c_str());
  if (count >= 100)
    return string("");
  string out_str(out_char);
  return out_str;
}

string NddAutoGenExcel2C::ConvertNameRule_UserStr(NddData& data) {
  char out_char[100] = {'\0'};
  size_t count = 0;
  if (data.userstring.size() != 0)
    count = snprintf(out_char, sizeof(out_char), "-%s",
                     data.userstring.c_str());
  if (count >= 100)
    return string("");
  string out_str(out_char);
  return out_str;
}

string NddAutoGenExcel2C::ConvertNameRule_Padding(NddData& data) {
  char out_char[100] = {'\0'};
  size_t count = 0;
  if ((data.pixelWidth >= 0) && (data.pixelHeight >= 0) &&
      (data.byteWidth >= 0))
    count = snprintf(out_char, sizeof(out_char), "-PW%d-PH%d-BW%d",
                     data.pixelWidth, data.pixelHeight, data.byteWidth);
  if (count >= 100)
    return string("");
  string out_str(out_char);
  return out_str;
}

string NddAutoGenExcel2C::ConvertNameRule_Size(NddData& data) {
  char out_char[100] = {'\0'};
  size_t count = 0;
  if ((data.width >= 0) && (data.height >= 0))
    count = snprintf(out_char, sizeof(out_char), "__%dx%d",
                     data.width, data.height);
  if (count >= 100)
    return string("");
  string out_str(out_char);
  return out_str;
}

string NddAutoGenExcel2C::ConvertNameRule_Bit(NddData& data) {
  char out_char[100] = {'\0'};
  size_t count = 0;
  if (data.bitResultion >= 0)
    count = snprintf(out_char, sizeof(out_char), "_%d", data.bitResultion);
  if (count >= 100)
    return string("");
  string out_str(out_char);
  return out_str;
}

string NddAutoGenExcel2C::ConvertNameRule_BayerOrder(NddData& data) {
  char out_char[100] = {'\0'};
  size_t count = 0;
  if (data.bayerOrder >= 0)
    count = snprintf(out_char, sizeof(out_char), "_%d", data.bayerOrder);
  if (count >= 100)
    return string("");
  string out_str(out_char);
  return out_str;
}

string NddAutoGenExcel2C::ConvertNameRule_Sign(NddData& data) {
  char out_char[100] = {'\0'};
  size_t count = 0;
  if (data.signedness >= 0)
    count = snprintf(out_char, sizeof(out_char), "_s%d", data.signedness);
  if (count >= 100)
    return string("");
  string out_str(out_char);
  return out_str;
}

string NddAutoGenExcel2C::ConvertNameRule_Cell(NddData& data) {
  char out_char[100] = {'\0'};
  size_t count = 0;
  if (data.cell >= 0)
    count = snprintf(out_char, sizeof(out_char), "_c%d", data.cell);
  if (count >= 100)
    return string("");
  string out_str(out_char);
  return out_str;
}

string NddAutoGenExcel2C::ConvertNameRule_Port(NddData& /* data */) {
  return "";
}

string NddAutoGenExcel2C::ConvertNameRule_Plane(NddData& /* data */) {
  return "";
}

string NddAutoGenExcel2C::ConvertNameRule_Format(NddData& /* data */) {
  return "";
}

string NddAutoGenExcel2C::ConvertNameRule_Delay(NddData& data) {
  char out_char[100] = {'\0'};
  size_t count = 0;
  if (data.delay >= 0)
    count = snprintf(out_char, sizeof(out_char), "_delay%d", data.delay);
  if (count >= 100)
    return string("");
  string out_str(out_char);
  return out_str;
}

string NddAutoGenExcel2C::ConvertNameRule_Layer(NddData& data) {
  char out_char[100] = {'\0'};
  size_t count = 0;
  if (data.layer >= 0)
    count = snprintf(out_char, sizeof(out_char), "-F%d", data.layer);
  if (count >= 100)
    return string("");
  string out_str(out_char);
  return out_str;
}

string NddAutoGenExcel2C::ConvertNameRule_Batchfid(NddData& data) {
  char out_char[100] = {'\0'};
  size_t count = 0;
  if (data.batchfid >= 0)
    count = snprintf(out_char, sizeof(out_char), "-Batchfid%02d",
                     data.batchfid);
  if (count >= 100)
    return string("");
  string out_str(out_char);
  return out_str;
}

string NddAutoGenExcel2C::ConvertNameRule_Tile(NddData& data) {
  char out_char[100] = {'\0'};
  size_t count = 0;
  if (data.tile >= 0)
    count = snprintf(out_char, sizeof(out_char), "-T%d", data.tile);
  if (count >= 100)
    return string("");
  string out_str(out_char);
  return out_str;
}

string NddAutoGenExcel2C::ConvertNameRule_SensorExp(NddData& data) {
  char out_char[100] = {'\0'};
  size_t count = 0;
  if (static_cast<int>(data.sensorExp) != INVALID_VALUE)
    count = snprintf(out_char, sizeof(out_char), "-%s",
             mapSensorExp[data.sensorExp].c_str());
  if (count >= 100)
    return string("");
  string out_str(out_char);
  return out_str;
}

string NddAutoGenExcel2C::ConvertNameRule_ExpOdr(NddData& data) {
  char out_char[100] = {'\0'};
  size_t count = 0;
  if (static_cast<int>(data.expOdr) != INVALID_VALUE)
    count = snprintf(out_char, sizeof(out_char), "-%s",
                     mapExpOdr[data.expOdr].c_str());
  if (count >= 100)
    return string("");
  string out_str(out_char);
  return out_str;
}

string NddAutoGenExcel2C::ConvertNameRule_DualCamId(NddData& data) {
  char out_char[100] = {'\0'};
  size_t count = 0;
  if (static_cast<int>(data.dualCamId) != INVALID_VALUE)
    count = snprintf(out_char, sizeof(out_char), "-%s",
             mapDualCamId[data.dualCamId].c_str());
  if (count >= 100)
    return string("");
  string out_str(out_char);
  return out_str;
}

string NddAutoGenExcel2C::ConvertNameRule_Version(NddData& data) {
  char out_char[100] = {'\0'};
  size_t count = 0;
  if (data.version >= 0)
    count = snprintf(out_char, sizeof(out_char), "-v%d", data.version);
  if (count >= 100)
    return string("");
  string out_str(out_char);
  return out_str;
}

string NddAutoGenExcel2C::ConvertNameRule_FPRMapSize(NddData& data) {
  char out_char[100] = {'\0'};
  size_t count = 0;
  if ((data.mapWidth >= 0) && (data.mapHeight >= 0))
    count = snprintf(out_char, sizeof(out_char), "__%dx%d", data.mapWidth,
             data.mapHeight);
  if (count >= 100)
    return string("");
  string out_str(out_char);
  return out_str;
}

string NddAutoGenExcel2C::ConvertNameRule_SttId(NddData& data) {
  char out_char[100] = {'\0'};
  size_t count = 0;
  count = snprintf(out_char, sizeof(out_char), "-stt%04d", data.sttId);
  if (count >= 100)
    return string("");
  string out_str(out_char);
  return out_str;
}

string NddAutoGenExcel2C::ConvertNameRule_CoreEngineInfo(NddData& data) {
  char out_char[100] = {'\0'};
  size_t count = 0;
  if ((data.engineId >= 0) && (data.functionId >= 0)) {
    if (data.order >= 0)
      count = snprintf(out_char, sizeof(out_char), "-E%dF%dO%d", data.engineId,
               data.functionId, data.order);
    else
      count = snprintf(out_char, sizeof(out_char), "-E%dF%d", data.engineId,
               data.functionId);
  }
  if (count >= 100)
    return string("");
  string out_str(out_char);
  return out_str;
}

string NddAutoGenExcel2C::ConvertNameRule_OnlyBss(NddData& data) {
  char out_char[100] = {'\0'};
  size_t count = 0;
  if (data.isBssFrame >= 0)
    count = snprintf(out_char, sizeof(out_char), "-Bss%02d", data.isBssFrame);
  if (count >= 100)
    return string("");
  string out_str(out_char);
  return out_str;
}

}  // namespace TuningUtils
}  // namespace NSCam
