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
#ifndef AAA_ISPHAL_SRC_V3_ISP_INTERPOLATION_ISP_TUNING_ISP_INTERPOLATION_H_
#define AAA_ISPHAL_SRC_V3_ISP_INTERPOLATION_ISP_TUNING_ISP_INTERPOLATION_H_

#include <isphal/IspControls.h>

#include <unordered_map>

#include "BasicModule/auto/isp/isp_db_Type.h"

#define SNR_TBL_NUM 256


typedef struct {
MUINT32 u4ToneGain;
} tone_gain_output;

/*
MVOID Smooth_AIISP_DRC_TBL1(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_aiispdrctbl1_Param const& rUpperLowerAIISP_DRC_TBL1,
  isp_aiispdrctbl1_Param const& rLowerLowerAIISP_DRC_TBL1,
  isp_aiispdrctbl1_Param const& rUpperUpperAIISP_DRC_TBL1,
  isp_aiispdrctbl1_Param const& rLowerUpperAIISP_DRC_TBL1,
  isp_aiispdrctbl1_Param& rSmoothAIISP_DRC_TBL1);

MVOID Smooth_AIISP_DRC_TBL2(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_aiispdrctbl2_Param const& rUpperLowerAIISP_DRC_TBL2,
  isp_aiispdrctbl2_Param const& rLowerLowerAIISP_DRC_TBL2,
  isp_aiispdrctbl2_Param const& rUpperUpperAIISP_DRC_TBL2,
  isp_aiispdrctbl2_Param const& rLowerUpperAIISP_DRC_TBL2,
  isp_aiispdrctbl2_Param& rSmoothAIISP_DRC_TBL2);
*/

MVOID Smooth_AIISP_ISO_DRC(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_aiispisodrc_Param const& rUpperLowerAIISP_ISO_DRC,
  isp_aiispisodrc_Param const& rLowerLowerAIISP_ISO_DRC,
  isp_aiispisodrc_Param const& rUpperUpperAIISP_ISO_DRC,
  isp_aiispisodrc_Param const& rLowerUpperAIISP_ISO_DRC,
  isp_aiispisodrc_Param& rSmoothAIISP_ISO_DRC);

MVOID Smooth_AIISP_ISO_APU_Part1(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_aiispisoapupart1_Param const& rUpperLowerAIISP_ISO_APU_Part1,
  isp_aiispisoapupart1_Param const& rLowerLowerAIISP_ISO_APU_Part1,
  isp_aiispisoapupart1_Param const& rUpperUpperAIISP_ISO_APU_Part1,
  isp_aiispisoapupart1_Param const& rLowerUpperAIISP_ISO_APU_Part1,
  isp_aiispisoapupart1_Param& rSmoothAIISP_ISO_APU_Part1);

MVOID Smooth_AIISP_ISO_APU_Part3(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_aiispisoapupart3_Param const& rUpperLowerAIISP_ISO_APU_Part3,
  isp_aiispisoapupart3_Param const& rLowerLowerAIISP_ISO_APU_Part3,
  isp_aiispisoapupart3_Param const& rUpperUpperAIISP_ISO_APU_Part3,
  isp_aiispisoapupart3_Param const& rLowerUpperAIISP_ISO_APU_Part3,
  isp_aiispisoapupart3_Param& rSmoothAIISP_ISO_APU_Part3);

MVOID Smooth_AIISP_ISO_APU_Part2(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_aiispisoapupart2_Param const& rUpperLowerAIISP_ISO_APU_Part2,
  isp_aiispisoapupart2_Param const& rLowerLowerAIISP_ISO_APU_Part2,
  isp_aiispisoapupart2_Param const& rUpperUpperAIISP_ISO_APU_Part2,
  isp_aiispisoapupart2_Param const& rLowerUpperAIISP_ISO_APU_Part2,
  isp_aiispisoapupart2_Param& rSmoothAIISP_ISO_APU_Part2);

MVOID Smooth_AIISP_ISO_PostSW(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_aiispisopostsw_Param const& rUpperLowerAIISP_ISO_PostSW,
  isp_aiispisopostsw_Param const& rLowerLowerAIISP_ISO_PostSW,
  isp_aiispisopostsw_Param const& rUpperUpperAIISP_ISO_PostSW,
  isp_aiispisopostsw_Param const& rLowerUpperAIISP_ISO_PostSW,
  isp_aiispisopostsw_Param& rSmoothAIISP_ISO_PostSW);

MVOID Smooth_AIISP_LV_Pre(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_aiisplvpre_Param const& rUpperLowerAIISP_LV_Pre,
  isp_aiisplvpre_Param const& rLowerLowerAIISP_LV_Pre,
  isp_aiisplvpre_Param const& rUpperUpperAIISP_LV_Pre,
  isp_aiisplvpre_Param const& rLowerUpperAIISP_LV_Pre,
  isp_aiisplvpre_Param& rSmoothAIISP_LV_Pre);

MVOID Smooth_AIISP_EV(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_aiispev_Param const& rUpperLowerAIISP_EV,
  isp_aiispev_Param const& rLowerLowerAIISP_EV,
  isp_aiispev_Param const& rUpperUpperAIISP_EV,
  isp_aiispev_Param const& rLowerUpperAIISP_EV,
  isp_aiispev_Param& rSmoothAIISP_EV);

MVOID Smooth_AKS(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_aks_Param const& rUpperLowerAKS,
  isp_aks_Param const& rLowerLowerAKS,
  isp_aks_Param const& rUpperUpperAKS,
  isp_aks_Param const& rLowerUpperAKS,
  isp_aks_Param& rSmoothAKS);

MVOID Smooth_BPC_PDC(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_bpcpdc_Param const& rUpperLowerBPC_PDC,
  isp_bpcpdc_Param const& rLowerLowerBPC_PDC,
  isp_bpcpdc_Param const& rUpperUpperBPC_PDC,
  isp_bpcpdc_Param const& rLowerUpperBPC_PDC,
  isp_bpcpdc_Param& rSmoothBPC_PDC);

MVOID Smooth_BPC_CT(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_bpcct_Param const& rUpperLowerBPC_CT,
  isp_bpcct_Param const& rLowerLowerBPC_CT,
  isp_bpcct_Param const& rUpperUpperBPC_CT,
  isp_bpcct_Param const& rLowerUpperBPC_CT,
  isp_bpcct_Param& rSmoothBPC_CT);

MVOID Smooth_BPC_BPC(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_bpcbpc_Param const& rUpperLowerBPC_BPC,
  isp_bpcbpc_Param const& rLowerLowerBPC_BPC,
  isp_bpcbpc_Param const& rUpperUpperBPC_BPC,
  isp_bpcbpc_Param const& rLowerUpperBPC_BPC,
  isp_bpcbpc_Param& rSmoothBPC_BPC);

MVOID Smooth_BSS(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_bss_Param const& rUpperLowerBSS,
  isp_bss_Param const& rLowerLowerBSS,
  isp_bss_Param const& rUpperUpperBSS,
  isp_bss_Param const& rLowerUpperBSS,
  isp_bss_Param& rSmoothBSS);

MVOID Smooth_CNR_CNR(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_cnrcnr_Param const& rUpperLowerCNR_CNR,
  isp_cnrcnr_Param const& rLowerLowerCNR_CNR,
  isp_cnrcnr_Param const& rUpperUpperCNR_CNR,
  isp_cnrcnr_Param const& rLowerUpperCNR_CNR,
  isp_cnrcnr_Param& rSmoothCNR_CNR);

MVOID Smooth_CNR_ABF(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_cnrabf_Param const& rUpperLowerCNR_ABF,
  isp_cnrabf_Param const& rLowerLowerCNR_ABF,
  isp_cnrabf_Param const& rUpperUpperCNR_ABF,
  isp_cnrabf_Param const& rLowerUpperCNR_ABF,
  isp_cnrabf_Param& rSmoothCNR_ABF);

MVOID Smooth_DM(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_dm_Param const& rUpperLowerDM,
  isp_dm_Param const& rLowerLowerDM,
  isp_dm_Param const& rUpperUpperDM,
  isp_dm_Param const& rLowerUpperDM,
  isp_dm_Param& rSmoothDM);

MVOID Smooth_DRZ8T(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_drz8t_Param const& rUpperLowerDRZ8T,
    isp_drz8t_Param const& rLowerLowerDRZ8T,
    isp_drz8t_Param const& rUpperUpperDRZ8T,
    isp_drz8t_Param const& rLowerUpperDRZ8T,
    isp_drz8t_Param& rSmoothDRZ8T);

MVOID Smooth_DRZF2N(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_drzf2n_Param const& rUpperLowerDRZF2N,
    isp_drzf2n_Param const& rLowerLowerDRZF2N,
    isp_drzf2n_Param const& rUpperUpperDRZF2N,
    isp_drzf2n_Param const& rLowerUpperDRZF2N,
    isp_drzf2n_Param& rSmoothDRZF2N);

MVOID Smooth_SW_DRZH2N(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_swdrzh2n_Param const& rUpperLowerSW_DRZH2N,
    isp_swdrzh2n_Param const& rLowerLowerSW_DRZH2N,
    isp_swdrzh2n_Param const& rUpperUpperSW_DRZH2N,
    isp_swdrzh2n_Param const& rLowerUpperSW_DRZH2N,
    isp_swdrzh2n_Param& rSmoothSW_DRZH2N);

MVOID Smooth_DRZS4N(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_drzs4n_Param const& rUpperLowerDRZS4N,
    isp_drzs4n_Param const& rLowerLowerDRZS4N,
    isp_drzs4n_Param const& rUpperUpperDRZS4N,
    isp_drzs4n_Param const& rLowerUpperDRZS4N,
    isp_drzs4n_Param& rSmoothDRZS4N);

MVOID Smooth_DRZS8T(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_drzs8t_Param const& rUpperLowerDRZS8T,
    isp_drzs8t_Param const& rLowerLowerDRZS8T,
    isp_drzs8t_Param const& rUpperUpperDRZS8T,
    isp_drzs8t_Param const& rLowerUpperDRZS8T,
    isp_drzs8t_Param& rSmoothDRZS8T);

MVOID Smooth_EE(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_ee_Param const& rUpperLowerEE,
  isp_ee_Param const& rLowerLowerEE,
  isp_ee_Param const& rUpperUpperEE,
  isp_ee_Param const& rLowerUpperEE,
  isp_ee_Param& rSmoothEE);

MVOID Smooth_FW_FUS(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_fwfus_Param const& rUpperLowerFW_FUS,
  isp_fwfus_Param const& rLowerLowerFW_FUS,
  isp_fwfus_Param const& rUpperUpperFW_FUS,
  isp_fwfus_Param const& rLowerUpperFW_FUS,
  isp_fwfus_Param& rSmoothFW_FUS);

MVOID Smooth_FW_FUS_NM(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_fwfusnm_Param const& rUpperLowerFW_FUS_NM,
  isp_fwfusnm_Param const& rLowerLowerFW_FUS_NM,
  isp_fwfusnm_Param const& rUpperUpperFW_FUS_NM,
  isp_fwfusnm_Param const& rLowerUpperFW_FUS_NM,
  isp_fwfusnm_Param& rSmoothFW_FUS_NM);

MVOID Smooth_FW_RA(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwra_Param const& rUpperLowerFW_RA,
    isp_fwra_Param const& rLowerLowerFW_RA,
    isp_fwra_Param const& rUpperUpperFW_RA,
    isp_fwra_Param const& rLowerUpperFW_RA,
    isp_fwra_Param& rSmoothFW_RA);

MVOID Smooth_FW_RA_LV(
    MINT32 i4RealLV,
    MUINT32 u4RealZoom,
    MINT32 i4UpperLV,
    MINT32 i4LowerLV,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwra_Param const& rUpperLowerFW_RA,
    isp_fwra_Param const& rLowerLowerFW_RA,
    isp_fwra_Param const& rUpperUpperFW_RA,
    isp_fwra_Param const& rLowerUpperFW_RA,
    isp_fwra_Param& rSmoothFW_RA);

MVOID Smooth_LSC_CONFIG(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_lscconfig_Param const& rUpperLowerLSC_CONFIG,
    isp_lscconfig_Param const& rLowerLowerLSC_CONFIG,
    isp_lscconfig_Param const& rUpperUpperLSC_CONFIG,
    isp_lscconfig_Param const& rLowerUpperLSC_CONFIG,
    isp_lscconfig_Param& rSmoothLSC_CONFIG);

MVOID Smooth_LSC_ZOOM(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_lsczoom_Param const& rUpperLowerLSC_ZOOM,
    isp_lsczoom_Param const& rLowerLowerLSC_ZOOM,
    isp_lsczoom_Param const& rUpperUpperLSC_ZOOM,
    isp_lsczoom_Param const& rLowerUpperLSC_ZOOM,
    isp_lsczoom_Param& rSmoothLSC_ZOOM);

MVOID Smooth_LSC_OTP_CONFIG(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_lscotpconfig_Param const& rUpperLowerLSC_OTP_CONFIG,
    isp_lscotpconfig_Param const& rLowerLowerLSC_OTP_CONFIG,
    isp_lscotpconfig_Param const& rUpperUpperLSC_OTP_CONFIG,
    isp_lscotpconfig_Param const& rLowerUpperLSC_OTP_CONFIG,
    isp_lscotpconfig_Param& rSmoothLSC_OTP_CONFIG);

MVOID Smooth_FW_MM(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_fwmm_Param const& rUpperLowerFW_MM,
  isp_fwmm_Param const& rLowerLowerFW_MM,
  isp_fwmm_Param const& rUpperUpperFW_MM,
  isp_fwmm_Param const& rLowerUpperFW_MM,
  isp_fwmm_Param& rSmoothFW_MM);

MVOID Smooth_FW_ME_CFG_BI(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwmecfgbi_Param const& rUpperLowerFW_ME_CFG_BI,
    isp_fwmecfgbi_Param const& rLowerLowerFW_ME_CFG_BI,
    isp_fwmecfgbi_Param const& rUpperUpperFW_ME_CFG_BI,
    isp_fwmecfgbi_Param const& rLowerUpperFW_ME_CFG_BI,
    isp_fwmecfgbi_Param& rSmoothFW_ME_CFG_BI);

MVOID Smooth_FW_ME_CFG_BS(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwmecfgbs_Param const& rUpperLowerFW_ME_CFG_BS,
    isp_fwmecfgbs_Param const& rLowerLowerFW_ME_CFG_BS,
    isp_fwmecfgbs_Param const& rUpperUpperFW_ME_CFG_BS,
    isp_fwmecfgbs_Param const& rLowerUpperFW_ME_CFG_BS,
    isp_fwmecfgbs_Param& rSmoothFW_ME_CFG_BS);

MVOID Smooth_FW_ME(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_fwme_Param const& rUpperLowerFW_ME,
  isp_fwme_Param const& rLowerLowerFW_ME,
  isp_fwme_Param const& rUpperUpperFW_ME,
  isp_fwme_Param const& rLowerUpperFW_ME,
  isp_fwme_Param& rSmoothFW_ME);

MVOID Smooth_MEMM(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_memm_Param const& rUpperLowerMEMM,
    isp_memm_Param const& rLowerLowerMEMM,
    isp_memm_Param const& rUpperUpperMEMM,
    isp_memm_Param const& rLowerUpperMEMM,
    isp_memm_Param& rSmoothMEMM);

MVOID Smooth_LPNR_THRES(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_lpnrthres_Param const& rUpperLowerLPNR_THRES,
    isp_lpnrthres_Param const& rLowerLowerLPNR_THRES,
    isp_lpnrthres_Param const& rUpperUpperLPNR_THRES,
    isp_lpnrthres_Param const& rLowerUpperLPNR_THRES,
    isp_lpnrthres_Param& rSmoothLPNR_THRES);

MVOID Smooth_MSYUV_MSABF(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_msyuvmsabf_Param const& rUpperLowerMSYUV_MSABF,
  isp_msyuvmsabf_Param const& rLowerLowerMSYUV_MSABF,
  isp_msyuvmsabf_Param const& rUpperUpperMSYUV_MSABF,
  isp_msyuvmsabf_Param const& rLowerUpperMSYUV_MSABF,
  isp_msyuvmsabf_Param& rSmoothMSYUV_MSABF);

MVOID Smooth_MSYUV_MSCNR(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_msyuvmscnr_Param const& rUpperLowerMSYUV_MSCNR,
  isp_msyuvmscnr_Param const& rLowerLowerMSYUV_MSCNR,
  isp_msyuvmscnr_Param const& rUpperUpperMSYUV_MSCNR,
  isp_msyuvmscnr_Param const& rLowerUpperMSYUV_MSCNR,
  isp_msyuvmscnr_Param& rSmoothMSYUV_MSCNR);

MVOID Smooth_MSYUV_MSCNT(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_msyuvmscnt_Param const& rUpperLowerMSYUV_MSCNT,
    isp_msyuvmscnt_Param const& rLowerLowerMSYUV_MSCNT,
    isp_msyuvmscnt_Param const& rUpperUpperMSYUV_MSCNT,
    isp_msyuvmscnt_Param const& rLowerUpperMSYUV_MSCNT,
    isp_msyuvmscnt_Param& rSmoothMSYUV_MSCNT);

MVOID Smooth_MSYUV_MSEE(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_msyuvmsee_Param const& rUpperLowerMSYUV_MSEE,
  isp_msyuvmsee_Param const& rLowerLowerMSYUV_MSEE,
  isp_msyuvmsee_Param const& rUpperUpperMSYUV_MSEE,
  isp_msyuvmsee_Param const& rLowerUpperMSYUV_MSEE,
  isp_msyuvmsee_Param& rSmoothMSYUV_MSEE);

MVOID Smooth_MSYUV_MSSNR(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_msyuvmssnr_Param const& rUpperLowerMSYUV_MSSNR,
  isp_msyuvmssnr_Param const& rLowerLowerMSYUV_MSSNR,
  isp_msyuvmssnr_Param const& rUpperUpperMSYUV_MSSNR,
  isp_msyuvmssnr_Param const& rLowerUpperMSYUV_MSSNR,
  isp_msyuvmssnr_Param& rSmoothMSYUV_MSSNR);

MVOID Smooth_MSYUV_MSSNRS(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_msyuvmssnrs_Param const& rUpperLowerMSYUV_MSSNRS,
  isp_msyuvmssnrs_Param const& rLowerLowerMSYUV_MSSNRS,
  isp_msyuvmssnrs_Param const& rUpperUpperMSYUV_MSSNRS,
  isp_msyuvmssnrs_Param const& rLowerUpperMSYUV_MSSNRS,
  isp_msyuvmssnrs_Param& rSmoothMSYUV_MSSNRS);

MVOID Smooth_FW_OBC_PN1_R(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwobcpn1r_Param const& rUpperLowerFW_OBC_PN1_R,
    isp_fwobcpn1r_Param const& rLowerLowerFW_OBC_PN1_R,
    isp_fwobcpn1r_Param const& rUpperUpperFW_OBC_PN1_R,
    isp_fwobcpn1r_Param const& rLowerUpperFW_OBC_PN1_R,
    isp_fwobcpn1r_Param& rSmoothFW_OBC_PN1_R);

MVOID Smooth_FW_OBC_PN1_GB(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwobcpn1gb_Param const& rUpperLowerFW_OBC_PN1_GB,
    isp_fwobcpn1gb_Param const& rLowerLowerFW_OBC_PN1_GB,
    isp_fwobcpn1gb_Param const& rUpperUpperFW_OBC_PN1_GB,
    isp_fwobcpn1gb_Param const& rLowerUpperFW_OBC_PN1_GB,
    isp_fwobcpn1gb_Param& rSmoothFW_OBC_PN1_GB);

MVOID Smooth_FW_OBC_PN1_GR(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwobcpn1gr_Param const& rUpperLowerFW_OBC_PN1_GR,
    isp_fwobcpn1gr_Param const& rLowerLowerFW_OBC_PN1_GR,
    isp_fwobcpn1gr_Param const& rUpperUpperFW_OBC_PN1_GR,
    isp_fwobcpn1gr_Param const& rLowerUpperFW_OBC_PN1_GR,
    isp_fwobcpn1gr_Param& rSmoothFW_OBC_PN1_GR);

MVOID Smooth_FW_OBC_PN1_B(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwobcpn1b_Param const& rUpperLowerFW_OBC_PN1_B,
    isp_fwobcpn1b_Param const& rLowerLowerFW_OBC_PN1_B,
    isp_fwobcpn1b_Param const& rUpperUpperFW_OBC_PN1_B,
    isp_fwobcpn1b_Param const& rLowerUpperFW_OBC_PN1_B,
    isp_fwobcpn1b_Param& rSmoothFW_OBC_PN1_B);

MVOID Smooth_FW_OBC_PN2_R(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwobcpn2r_Param const& rUpperLowerFW_OBC_PN2_R,
    isp_fwobcpn2r_Param const& rLowerLowerFW_OBC_PN2_R,
    isp_fwobcpn2r_Param const& rUpperUpperFW_OBC_PN2_R,
    isp_fwobcpn2r_Param const& rLowerUpperFW_OBC_PN2_R,
    isp_fwobcpn2r_Param& rSmoothFW_OBC_PN2_R);

MVOID Smooth_FW_OBC_PN2_GB(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwobcpn2gb_Param const& rUpperLowerFW_OBC_PN2_GB,
    isp_fwobcpn2gb_Param const& rLowerLowerFW_OBC_PN2_GB,
    isp_fwobcpn2gb_Param const& rUpperUpperFW_OBC_PN2_GB,
    isp_fwobcpn2gb_Param const& rLowerUpperFW_OBC_PN2_GB,
    isp_fwobcpn2gb_Param& rSmoothFW_OBC_PN2_GB);

MVOID Smooth_FW_OBC_PN2_GR(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwobcpn2gr_Param const& rUpperLowerFW_OBC_PN2_GR,
    isp_fwobcpn2gr_Param const& rLowerLowerFW_OBC_PN2_GR,
    isp_fwobcpn2gr_Param const& rUpperUpperFW_OBC_PN2_GR,
    isp_fwobcpn2gr_Param const& rLowerUpperFW_OBC_PN2_GR,
    isp_fwobcpn2gr_Param& rSmoothFW_OBC_PN2_GR);

MVOID Smooth_FW_OBC_PN2_B(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwobcpn2b_Param const& rUpperLowerFW_OBC_PN2_B,
    isp_fwobcpn2b_Param const& rLowerLowerFW_OBC_PN2_B,
    isp_fwobcpn2b_Param const& rUpperUpperFW_OBC_PN2_B,
    isp_fwobcpn2b_Param const& rLowerUpperFW_OBC_PN2_B,
    isp_fwobcpn2b_Param& rSmoothFW_OBC_PN2_B);

MVOID Smooth_FW_OBC_PN3_R(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwobcpn3r_Param const& rUpperLowerFW_OBC_PN3_R,
    isp_fwobcpn3r_Param const& rLowerLowerFW_OBC_PN3_R,
    isp_fwobcpn3r_Param const& rUpperUpperFW_OBC_PN3_R,
    isp_fwobcpn3r_Param const& rLowerUpperFW_OBC_PN3_R,
    isp_fwobcpn3r_Param& rSmoothFW_OBC_PN3_R);

MVOID Smooth_FW_OBC_PN3_GB(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwobcpn3gb_Param const& rUpperLowerFW_OBC_PN3_GB,
    isp_fwobcpn3gb_Param const& rLowerLowerFW_OBC_PN3_GB,
    isp_fwobcpn3gb_Param const& rUpperUpperFW_OBC_PN3_GB,
    isp_fwobcpn3gb_Param const& rLowerUpperFW_OBC_PN3_GB,
    isp_fwobcpn3gb_Param& rSmoothFW_OBC_PN3_GB);

MVOID Smooth_FW_OBC_PN3_GR(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwobcpn3gr_Param const& rUpperLowerFW_OBC_PN3_GR,
    isp_fwobcpn3gr_Param const& rLowerLowerFW_OBC_PN3_GR,
    isp_fwobcpn3gr_Param const& rUpperUpperFW_OBC_PN3_GR,
    isp_fwobcpn3gr_Param const& rLowerUpperFW_OBC_PN3_GR,
    isp_fwobcpn3gr_Param& rSmoothFW_OBC_PN3_GR);

MVOID Smooth_FW_OBC_PN3_GR(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwobcpn3gr_Param const& rUpperLowerFW_OBC_PN3_GR,
    isp_fwobcpn3gr_Param const& rLowerLowerFW_OBC_PN3_GR,
    isp_fwobcpn3gr_Param const& rUpperUpperFW_OBC_PN3_GR,
    isp_fwobcpn3gr_Param const& rLowerUpperFW_OBC_PN3_GR,
    isp_fwobcpn3gr_Param& rSmoothFW_OBC_PN3_GR);

MVOID Smooth_FW_OBC_PN3_B(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwobcpn3b_Param const& rUpperLowerFW_OBC_PN3_B,
    isp_fwobcpn3b_Param const& rLowerLowerFW_OBC_PN3_B,
    isp_fwobcpn3b_Param const& rUpperUpperFW_OBC_PN3_B,
    isp_fwobcpn3b_Param const& rLowerUpperFW_OBC_PN3_B,
    isp_fwobcpn3b_Param& rSmoothFW_OBC_PN3_B);

MVOID Smooth_OBC_GRAY(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_obcgray_Param const& rUpperLowerOBC_GRAY,
  isp_obcgray_Param const& rLowerLowerOBC_GRAY,
  isp_obcgray_Param const& rUpperUpperOBC_GRAY,
  isp_obcgray_Param const& rLowerUpperOBC_GRAY,
  isp_obcgray_Param& rSmoothOBC_GRAY);

MVOID Smooth_OBC_OFST(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_obcofst_Param const& rUpperLowerOBC_OFST,
  isp_obcofst_Param const& rLowerLowerOBC_OFST,
  isp_obcofst_Param const& rUpperUpperOBC_OFST,
  isp_obcofst_Param const& rLowerUpperOBC_OFST,
  isp_obcofst_Param& rSmoothOBC_OFST);

MVOID Smooth_QBPC(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_qbpc_Param const& rUpperLowerQBPC,
  isp_qbpc_Param const& rLowerLowerQBPC,
  isp_qbpc_Param const& rUpperUpperQBPC,
  isp_qbpc_Param const& rLowerUpperQBPC,
  isp_qbpc_Param& rSmoothQBPC);

MVOID Smooth_QRM(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_qrm_Param const& rUpperLowerQRM,
  isp_qrm_Param const& rLowerLowerQRM,
  isp_qrm_Param const& rUpperUpperQRM,
  isp_qrm_Param const& rLowerUpperQRM,
  isp_qrm_Param& rSmoothQRM);

MVOID Smooth_REC(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_rec_Param const& rUpperLowerREC,
  isp_rec_Param const& rLowerLowerREC,
  isp_rec_Param const& rUpperUpperREC,
  isp_rec_Param const& rLowerUpperREC,
  isp_rec_Param& rSmoothREC);

MVOID Smooth_RGBWM(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_rgbwm_Param const& rUpperLowerRGBWM,
    isp_rgbwm_Param const& rLowerLowerRGBWM,
    isp_rgbwm_Param const& rUpperUpperRGBWM,
    isp_rgbwm_Param const& rLowerUpperRGBWM,
    isp_rgbwm_Param& rSmoothRGBWM);

MVOID Smooth_SNRS(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_snrs_Param const& rUpperLowerSNRS,
  isp_snrs_Param const& rLowerLowerSNRS,
  isp_snrs_Param const& rUpperUpperSNRS,
  isp_snrs_Param const& rLowerUpperSNRS,
  isp_snrs_Param& rSmoothSNRS);

MVOID Smooth_SNRS_TBL(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_snrstbl_Param const& rUpperLowerSNRS_TBL,
    isp_snrstbl_Param const& rLowerLowerSNRS_TBL,
    isp_snrstbl_Param const& rUpperUpperSNRS_TBL,
    isp_snrstbl_Param const& rLowerUpperSNRS_TBL,
    isp_snrstbl_Param& rSmoothSNRS_TBL);

MVOID Smooth_SNR(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_snr_Param const& rUpperLowerSNR,
  isp_snr_Param const& rLowerLowerSNR,
  isp_snr_Param const& rUpperUpperSNR,
  isp_snr_Param const& rLowerUpperSNR,
  isp_snr_Param& rSmoothSNR);

MVOID Smooth_SNR_CNT(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_snrcnt_Param const& rUpperLowerSNR_CNT,
    isp_snrcnt_Param const& rLowerLowerSNR_CNT,
    isp_snrcnt_Param const& rUpperUpperSNR_CNT,
    isp_snrcnt_Param const& rLowerUpperSNR_CNT,
    isp_snrcnt_Param& rSmoothSNR_CNT);

MVOID Smooth_SNR_TBL(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_snrtbl_Param const& rUpperLowerSNR_TBL,
    isp_snrtbl_Param const& rLowerLowerSNR_TBL,
    isp_snrtbl_Param const& rUpperUpperSNR_TBL,
    isp_snrtbl_Param const& rLowerUpperSNR_TBL,
    isp_snrtbl_Param& rSmoothSNR_TBL);

MVOID Smooth_SW_ME(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_swme_Param const& rUpperLowerSW_ME,
  isp_swme_Param const& rLowerLowerSW_ME,
  isp_swme_Param const& rUpperUpperSW_ME,
  isp_swme_Param const& rLowerUpperSW_ME,
  isp_swme_Param& rSmoothSW_ME);

MVOID Smooth_FW_ME_TCY(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwmetcy_Param const& rUpperLowerFW_ME_TCY,
    isp_fwmetcy_Param const& rLowerLowerFW_ME_TCY,
    isp_fwmetcy_Param const& rUpperUpperFW_ME_TCY,
    isp_fwmetcy_Param const& rLowerUpperFW_ME_TCY,
    isp_fwmetcy_Param& rSmoothFW_ME_TCY);

MVOID Smooth_SW_HG(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_hg_Param const& rUpperLowerSW_HG,
    isp_hg_Param const& rLowerLowerSW_HG,
    isp_hg_Param const& rUpperUpperSW_HG,
    isp_hg_Param const& rLowerUpperSW_HG,
    isp_hg_Param& rSmoothSW_HG);

MVOID Smooth_TDSHP(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_tdshp_Param const& rUpperLowerTDSHP,
  isp_tdshp_Param const& rLowerLowerTDSHP,
  isp_tdshp_Param const& rUpperUpperTDSHP,
  isp_tdshp_Param const& rLowerUpperTDSHP,
  isp_tdshp_Param& rSmoothTDSHP);

MVOID Smooth_TDSHP_HFG(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_tdshphfg_Param const& rUpperLowerTDSHP_HFG,
  isp_tdshphfg_Param const& rLowerLowerTDSHP_HFG,
  isp_tdshphfg_Param const& rUpperUpperTDSHP_HFG,
  isp_tdshphfg_Param const& rLowerUpperTDSHP_HFG,
  isp_tdshphfg_Param& rSmoothTDSHP_HFG);

MVOID Smooth_TNC_HFE(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_tnchfe_Param const& rUpperLowerTNC_HFE,
    isp_tnchfe_Param const& rLowerLowerTNC_HFE,
    isp_tnchfe_Param const& rUpperUpperTNC_HFE,
    isp_tnchfe_Param const& rLowerUpperTNC_HFE,
    isp_tnchfe_Param& rSmoothTNC_HFE);

MVOID Smooth_TNC_HFR(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_tnchfr_Param const& rUpperLowerTNC_HFR,
    isp_tnchfr_Param const& rLowerLowerTNC_HFR,
    isp_tnchfr_Param const& rUpperUpperTNC_HFR,
    isp_tnchfr_Param const& rLowerUpperTNC_HFR,
    isp_tnchfr_Param& rSmoothTNC_HFR);

MVOID Smooth_SW_TNR(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_swtnr_Param const& rUpperLowerSW_TNR,
  isp_swtnr_Param const& rLowerLowerSW_TNR,
  isp_swtnr_Param const& rUpperUpperSW_TNR,
  isp_swtnr_Param const& rLowerUpperSW_TNR,
  isp_swtnr_Param& rSmoothSW_TNR);

MVOID Smooth_SW_VHDR(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_swvhdr_Param const& rUpperLowerSW_VHDR,
  isp_swvhdr_Param const& rLowerLowerSW_VHDR,
  isp_swvhdr_Param const& rUpperUpperSW_VHDR,
  isp_swvhdr_Param const& rLowerUpperSW_VHDR,
  isp_swvhdr_Param& rSmoothSW_VHDR);

MVOID Smooth_URZ6T(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_urz6t_Param const& rUpperLowerURZ6T,
  isp_urz6t_Param const& rLowerLowerURZ6T,
  isp_urz6t_Param const& rUpperUpperURZ6T,
  isp_urz6t_Param const& rLowerUpperURZ6T,
  isp_urz6t_Param& rSmoothURZ6T);

MVOID Smooth_VAINR_APU(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_vainrapu_Param const& rUpperLowerVAINR_APU,
    isp_vainrapu_Param const& rLowerLowerVAINR_APU,
    isp_vainrapu_Param const& rUpperUpperVAINR_APU,
    isp_vainrapu_Param const& rLowerUpperVAINR_APU,
    isp_vainrapu_Param& rSmoothVAINR_APU);

MVOID Smooth_VAINR_SYS(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_vainrsys_Param const& rUpperLowerVAINR_SYS,
    isp_vainrsys_Param const& rLowerLowerVAINR_SYS,
    isp_vainrsys_Param const& rUpperUpperVAINR_SYS,
    isp_vainrsys_Param const& rLowerUpperVAINR_SYS,
    isp_vainrsys_Param& rSmoothVAINR_SYS);

MVOID Smooth_VAINRA_THRES(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_vainrathres_Param const& rUpperLowerVAINRA_THRES,
    isp_vainrathres_Param const& rLowerLowerVAINRA_THRES,
    isp_vainrathres_Param const& rUpperUpperVAINRA_THRES,
    isp_vainrathres_Param const& rLowerUpperVAINRA_THRES,
    isp_vainrathres_Param& rSmoothVAINRA_THRES);

MVOID Smooth_WPE_E1A(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_wpe_Param const& rUpperLowerWPE_E1A,
    isp_wpe_Param const& rLowerLowerWPE_E1A,
    isp_wpe_Param const& rUpperUpperWPE_E1A,
    isp_wpe_Param const& rLowerUpperWPE_E1A,
    isp_wpe_Param& rSmoothWPE_E1A);

MVOID Smooth_WPE_E1B(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_wpe_Param const& rUpperLowerWPE_E1B,
    isp_wpe_Param const& rLowerLowerWPE_E1B,
    isp_wpe_Param const& rUpperUpperWPE_E1B,
    isp_wpe_Param const& rLowerUpperWPE_E1B,
    isp_wpe_Param& rSmoothWPE_E1B);

MVOID Smooth_WPE_E1C(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_wpe_Param const& rUpperLowerWPE_E1C,
    isp_wpe_Param const& rLowerLowerWPE_E1C,
    isp_wpe_Param const& rUpperUpperWPE_E1C,
    isp_wpe_Param const& rLowerUpperWPE_E1C,
    isp_wpe_Param& rSmoothWPE_E1C);

MVOID ISP_INTERPOLATION(
  EModuleDB_T module,
  void* interpInfo,
  void* output);


MVOID Smooth_TONEGAIN(
  void* tonegainInfo,  // input
  tone_gain_output& rOutputToneGain);  // Output

MVOID Tripod_Smooth_DM(
                double RATIO,
                isp_dm_Param const& rUpperDM,
                isp_dm_Param const& rLowerDM,
                isp_dm_Param& rSmoothDM);
MVOID Tripod_Smooth_EE(
                double RATIO,
                isp_ee_Param const& rUpperEE,
                isp_ee_Param const& rLowerEE,
                isp_ee_Param& rSmoothEE);
MVOID Tripod_Smooth_FW_MM(
                double RATIO,
                isp_fwmm_Param const& rUpperFW_MM,
                isp_fwmm_Param const& rLowerFW_MM,
                isp_fwmm_Param& rSmoothFW_MM);
MVOID Tripod_Smooth_FW_ME_CFG_BS(
                double RATIO,
                isp_fwmecfgbs_Param const& rUpperFW_ME_CFG_BS,
                isp_fwmecfgbs_Param const& rLowerFW_ME_CFG_BS,
                isp_fwmecfgbs_Param& rSmoothFW_ME_CFG_BS);
MVOID Tripod_Smooth_FW_ME_CFG_BI(
                double RATIO,
                isp_fwmecfgbi_Param const& rUpperFW_ME_CFG_BI,
                isp_fwmecfgbi_Param const& rLowerFW_ME_CFG_BI,
                isp_fwmecfgbi_Param& rSmoothFW_ME_CFG_BI);
MVOID Tripod_Smooth_FW_ME(
                double RATIO,
                isp_fwme_Param const& rUpperFW_ME,
                isp_fwme_Param const& rLowerFW_ME,
                isp_fwme_Param& rSmoothFW_ME);
MVOID Tripod_Smooth_SNR(
                double RATIO,
                isp_snr_Param const& rUpperSNR,
                isp_snr_Param const& rLowerSNR,
                isp_snr_Param& rSmoothSNR);
MVOID Tripod_Smooth_SW_TNR(
                double RATIO,
                isp_swtnr_Param const& rUpperSW_TNR,
                isp_swtnr_Param const& rLowerSW_TNR,
                isp_swtnr_Param& rSmoothSW_TNR);

#endif  // AAA_ISPHAL_SRC_V3_ISP_INTERPOLATION_ISP_TUNING_ISP_INTERPOLATION_H_
