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
#ifndef AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_ISP_TUNING_ISP_INTERPOLATION_H_
#define AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_ISP_TUNING_ISP_INTERPOLATION_H_

#include <isphal/IspControls.h>
#include <isp_interpolation_meta.h>
#include <isp_interpolation_meta2db.h>
#include <unordered_map>

#include "BasicModule/auto/isp/isp_db_Type.h"


#define SNR_TBL_NUM 256


typedef struct {
MUINT32 u4ToneGain;
} tone_gain_output;

template <class T>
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
  T& rSmoothAIISP_EV);

template <class T>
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
  T& rSmoothAIISP_ISO_APU_Part1);

template <class T>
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
  T& rSmoothAIISP_ISO_APU_Part2);

template <class T>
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
  T& rSmoothAIISP_ISO_APU_Part3);

#if 0
template <class T>
MVOID Smooth_AIISP_ISO_FEFM(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_aiispisofefm_Param const& rUpperLowerAIISP_ISO_FEFM,
  isp_aiispisofefm_Param const& rLowerLowerAIISP_ISO_FEFM,
  isp_aiispisofefm_Param const& rUpperUpperAIISP_ISO_FEFM,
  isp_aiispisofefm_Param const& rLowerUpperAIISP_ISO_FEFM,
  T& rSmoothAIISP_ISO_FEFM);
#endif

template <class T>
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
  T& rSmoothAIISP_ISO_PostSW);

#if 0
template <class T>
MVOID Smooth_AIISP_ISO_SWME(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_aiispisoswme_Param const& rUpperLowerAIISP_ISO_SWME,
  isp_aiispisoswme_Param const& rLowerLowerAIISP_ISO_SWME,
  isp_aiispisoswme_Param const& rUpperUpperAIISP_ISO_SWME,
  isp_aiispisoswme_Param const& rLowerUpperAIISP_ISO_SWME,
  T& rSmoothAIISP_ISO_SWME);
#endif

template <class T>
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
  T& rSmoothAIISP_LV_Pre);

template <class T>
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
  T& rSmoothAKS);

template <class T>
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
  T& rSmoothBPC_BPC);

template <class T>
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
  T& rSmoothBPC_CT);

template <class T>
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
  T& rSmoothBPC_PDC);

template <class T>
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
  T& rSmoothBSS);

template <class T>
MVOID Smooth_CNR_ABF_0(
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
  T& rSmoothCNR_ABF);

template <class T>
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
  T& rSmoothCNR_ABF);

template <class T>
MVOID Smooth_CNR_CNR_0(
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
  T& rSmoothCNR_CNR);

template <class T>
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
  T& rSmoothCNR_CNR);

template <class T>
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
  T& rSmoothDM);

template <class T>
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
  T& rSmoothRGBWM);

template <class T>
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
  T& rSmoothDRZ8T);

template <class T>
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
  T& rSmoothDRZF2N);

template <class T>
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
  T& rSmoothSW_DRZH2N);

template <class T>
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
  T& rSmoothDRZS4N);

template <class T>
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
  T& rSmoothDRZS8T);

template <class T>
MVOID Smooth_EE_0(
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
  T& rSmoothEE);

template <class T>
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
  T& rSmoothEE);

template <class T>
MVOID Smooth_3DIntpl_EE(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4RealGain,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  MUINT32 u4UpperGain,
  MUINT32 u4LowerGain,
  isp_ee_Param const& rUpperLowerLowerEE,
  isp_ee_Param const& rLowerLowerLowerEE,
  isp_ee_Param const& rUpperUpperLowerEE,
  isp_ee_Param const& rLowerUpperLowerEE,
  isp_ee_Param const& rUpperLowerUpperEE,
  isp_ee_Param const& rLowerLowerUpperEE,
  isp_ee_Param const& rUpperUpperUpperEE,
  isp_ee_Param const& rLowerUpperUpperEE,
  T& rSmoothEE);

template <class T>
MVOID Smooth_FW_CSEE(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_fwcsee_Param const& rUpperLowerFW_CSEE,
  isp_fwcsee_Param const& rLowerLowerFW_CSEE,
  isp_fwcsee_Param const& rUpperUpperFW_CSEE,
  isp_fwcsee_Param const& rLowerUpperFW_CSEE,
  T& rSmoothFW_CSEE);

template <class T>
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
  T& rSmoothFW_FUS);

template <class T>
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
  T& rSmoothFW_FUS_NM);

template <class T>
MVOID Smooth_HDBPC(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_hdbpc_Param const& rUpperLowerHDBPC,
  isp_hdbpc_Param const& rLowerLowerHDBPC,
  isp_hdbpc_Param const& rUpperUpperHDBPC,
  isp_hdbpc_Param const& rLowerUpperHDBPC,
  T& rSmoothHDBPC);

template <class T>
MVOID Smooth_HDQMLS(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_hdqmls_Param const& rUpperLowerHDQMLS,
  isp_hdqmls_Param const& rLowerLowerHDQMLS,
  isp_hdqmls_Param const& rUpperUpperHDQMLS,
  isp_hdqmls_Param const& rLowerUpperHDQMLS,
  T& rSmoothHDQMLS);

template <class T>
MVOID Smooth_HDRM(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_hdrm_Param const& rUpperLowerHDRM,
  isp_hdrm_Param const& rLowerLowerHDRM,
  isp_hdrm_Param const& rUpperUpperHDRM,
  isp_hdrm_Param const& rLowerUpperHDRM,
  T& rSmoothHDRM);

template <class T>
MVOID Smooth_HG(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_hg_Param const& rUpperLowerHG,
    isp_hg_Param const& rLowerLowerHG,
    isp_hg_Param const& rUpperUpperHG,
    isp_hg_Param const& rLowerUpperHG,
    T& rSmoothHG);

template <class T>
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
  T& rSmoothFW_RA);

template <class T>
MVOID Smooth_LSC(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_lsc_Param const& rUpperLowerLSC,
  isp_lsc_Param const& rLowerLowerLSC,
  isp_lsc_Param const& rUpperUpperLSC,
  isp_lsc_Param const& rLowerUpperLSC,
  T& rSmoothLSC);

template <class T>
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
  T& rSmoothLSC_CONFIG);

template <class T>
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
  T& rSmoothLSC_OTP_CONFIG);

template <class T>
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
  T& rSmoothLSC_ZOOM);

template <class T>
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
  T& rSmoothFW_RA);

template <class T>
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
  T& rSmoothMEMM);

template <class T>
MVOID Smooth_FW_ICGYRO(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_fwicgyro_Param const& rUpperLowerFW_ICGYRO,
  isp_fwicgyro_Param const& rLowerLowerFW_ICGYRO,
  isp_fwicgyro_Param const& rUpperUpperFW_ICGYRO,
  isp_fwicgyro_Param const& rLowerUpperFW_ICGYRO,
  T& rSmoothFW_ICGYRO);

template <class T>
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
  T& rSmoothFW_ME);

template <class T>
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
  T& rSmoothFW_ME_CFG_BI);

template <class T>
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
  T& rSmoothFW_ME_CFG_BS);

template <class T>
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
  T& rSmoothFW_MM);

#if 0
template <class T>
MVOID Smooth_LPNR(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_lpnr_Param const& rUpperLowerLPNR,
  isp_lpnr_Param const& rLowerLowerLPNR,
  isp_lpnr_Param const& rUpperUpperLPNR,
  isp_lpnr_Param const& rLowerUpperLPNR,
  T& rSmoothLPNR);
#endif

template <class T>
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
  T& rSmoothLPNR_THRES);

template <class T>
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
  T& rSmoothMSYUV_MSABF);

template <class T>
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
  T& rSmoothMSYUV_MSCNR);

template <class T>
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
  T& rSmoothMSYUV_MSCNT);

template <class T>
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
  T& rSmoothMSYUV_MSEE);

template <class T>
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
  T& rSmoothMSYUV_MSSNR);

template <class T>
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
  T& rSmoothMSYUV_MSSNRS);

template <class T>
MVOID Smooth_NBPC_0(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_nbpc_Param const& rUpperLowerNBPC,
  isp_nbpc_Param const& rLowerLowerNBPC,
  isp_nbpc_Param const& rUpperUpperNBPC,
  isp_nbpc_Param const& rLowerUpperNBPC,
  T& rSmoothNBPC);

template <class T>
MVOID Smooth_NBPC(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_nbpc_Param const& rUpperLowerNBPC,
  isp_nbpc_Param const& rLowerLowerNBPC,
  isp_nbpc_Param const& rUpperUpperNBPC,
  isp_nbpc_Param const& rLowerUpperNBPC,
  T& rSmoothNBPC);

template <class T>
MVOID Smooth_NRM(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_nrm_Param const& rUpperLowerNRM,
  isp_nrm_Param const& rLowerLowerNRM,
  isp_nrm_Param const& rUpperUpperNRM,
  isp_nrm_Param const& rLowerUpperNRM,
  T& rSmoothNRM);

template <class T>
MVOID Smooth_FW_OBC(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_fwobc_Param const& rUpperLowerFW_OBC,
  isp_fwobc_Param const& rLowerLowerFW_OBC,
  isp_fwobc_Param const& rUpperUpperFW_OBC,
  isp_fwobc_Param const& rLowerUpperFW_OBC,
  T& rSmoothFW_OBC);

template <class T>
MVOID Smooth_FW_OBC_PN1(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_fwobcpn1_Param const& rUpperLowerFW_OBC_PN1,
  isp_fwobcpn1_Param const& rLowerLowerFW_OBC_PN1,
  isp_fwobcpn1_Param const& rUpperUpperFW_OBC_PN1,
  isp_fwobcpn1_Param const& rLowerUpperFW_OBC_PN1,
  T& rSmoothFW_OBC_PN1);

template <class T>
MVOID Smooth_FW_OBC_PN2(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_fwobcpn2_Param const& rUpperLowerFW_OBC_PN2,
  isp_fwobcpn2_Param const& rLowerLowerFW_OBC_PN2,
  isp_fwobcpn2_Param const& rUpperUpperFW_OBC_PN2,
  isp_fwobcpn2_Param const& rLowerUpperFW_OBC_PN2,
  T& rSmoothFW_OBC_PN2);

template <class T>
MVOID Smooth_FW_OBC_PN3(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_fwobcpn3_Param const& rUpperLowerFW_OBC_PN3,
  isp_fwobcpn3_Param const& rLowerLowerFW_OBC_PN3,
  isp_fwobcpn3_Param const& rUpperUpperFW_OBC_PN3,
  isp_fwobcpn3_Param const& rLowerUpperFW_OBC_PN3,
  T& rSmoothFW_OBC_PN3);

template <class T>
MVOID Smooth_OBC(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_obc_Param const& rUpperLowerOBC,
  isp_obc_Param const& rLowerLowerOBC,
  isp_obc_Param const& rUpperUpperOBC,
  isp_obc_Param const& rLowerUpperOBC,
  T& rSmoothOBC);

template <class T>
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
  T& rSmoothQBPC);

template <class T>
MVOID Smooth_QMLS(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_qmls_Param const& rUpperLowerQMLS,
  isp_qmls_Param const& rLowerLowerQMLS,
  isp_qmls_Param const& rUpperUpperQMLS,
  isp_qmls_Param const& rLowerUpperQMLS,
  T& rSmoothQMLS);

template <class T>
MVOID Smooth_ISZ_INFO(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_iszinfo_Param const& rUpperLowerISZ_INFO,
  isp_iszinfo_Param const& rLowerLowerISZ_INFO,
  isp_iszinfo_Param const& rUpperUpperISZ_INFO,
  isp_iszinfo_Param const& rLowerUpperISZ_INFO,
  T& rSmoothISZ_INFO);

template <class T>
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
  T& rSmoothQRM);

template <class T>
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
  T& rSmoothREC);

template <class T>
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
  T& rSmoothRGBWM);

template <class T>
MVOID Smooth_SNRS_0(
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
  T& rSmoothSNRS);

template <class T>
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
  T& rSmoothSNRS);

template <class T>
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
  T& rSmoothSNRS_TBL);

template <class T>
MVOID Smooth_FW_CSSNR(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_fwcssnr_Param const& rUpperLowerFW_CSSNR,
  isp_fwcssnr_Param const& rLowerLowerFW_CSSNR,
  isp_fwcssnr_Param const& rUpperUpperFW_CSSNR,
  isp_fwcssnr_Param const& rLowerUpperFW_CSSNR,
  T& rSmoothFW_CSSNR);

template <class T>
MVOID Smooth_SNR_0(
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
  T& rSmoothSNR);

template <class T>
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
  T& rSmoothSNR);

template <class T>
MVOID Smooth_3DIntpl_SNR(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4RealGain,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  MUINT32 u4UpperGain,
  MUINT32 u4LowerGain,
  isp_snr_Param const& rUpperLowerLowerSNR,
  isp_snr_Param const& rLowerLowerLowerSNR,
  isp_snr_Param const& rUpperUpperLowerSNR,
  isp_snr_Param const& rLowerUpperLowerSNR,
  isp_snr_Param const& rUpperLowerUpperSNR,
  isp_snr_Param const& rLowerLowerUpperSNR,
  isp_snr_Param const& rUpperUpperUpperSNR,
  isp_snr_Param const& rLowerUpperUpperSNR,
  T& rSmoothSNR);

template <class T>
MVOID Smooth_SNR_CNT_0(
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
  T& rSmoothSNR_CNT);

template <class T>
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
  T& rSmoothSNR_CNT);

#if 0
template <class T>
MVOID Smooth_SNR_FD(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_snrfd_Param const& rUpperLowerSNR_FD,
  isp_snrfd_Param const& rLowerLowerSNR_FD,
  isp_snrfd_Param const& rUpperUpperSNR_FD,
  isp_snrfd_Param const& rLowerUpperSNR_FD,
  T& rSmoothSNR_FD);
#endif

template <class T>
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
  T& rSmoothSNR_TBL);

template <class T>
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
  T& rSmoothSW_ME);

template <class T>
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
  T& rSmoothFW_ME_TCY);

template <class T>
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
  T& rSmoothTDSHP);

template <class T>
MVOID Smooth_TDSHP_HFG_0(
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
  T& rSmoothTDSHP_HFG);

template <class T>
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
  T& rSmoothTDSHP_HFG);

template <class T>
MVOID Smooth_TNC_HFE_0(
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
  T& rSmoothTNC_HFE);

template <class T>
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
  T& rSmoothTNC_HFE);

template <class T>
MVOID Smooth_TNC_HFR_0(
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
  T& rSmoothTNC_HFR);

template <class T>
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
  T& rSmoothTNC_HFR);

template <class T>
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
  T& rSmoothSW_TNR);

template <class T>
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
  T& rSmoothURZ6T);

template <class T>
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
  T& rSmoothSW_VHDR);

template <class T>
MVOID Smooth_WPE(
  MUINT32 u4RealISO,
  MUINT32 u4RealZoom,
  MUINT32 u4UpperISO,
  MUINT32 u4LowerISO,
  MUINT32 u4UpperZoom,
  MUINT32 u4LowerZoom,
  isp_wpe_Param const& rUpperLowerWPE,
  isp_wpe_Param const& rLowerLowerWPE,
  isp_wpe_Param const& rUpperUpperWPE,
  isp_wpe_Param const& rLowerUpperWPE,
  T& rSmoothWPE);

MVOID Smooth_TONEGAIN(
  void* tonegainInfo,  // input
  tone_gain_output& rOutputToneGain);  // Output

template <class T>
MVOID Tripod_Smooth_DM(
  double RATIO_lo,
  isp_dm_Param const& rUpperDM,
  isp_dm_Param const& rLowerDM,
  T& rSmoothDM);

template <class T>
MVOID Tripod_Smooth_EE_0(
  double RATIO_lo,
  isp_ee_Param const& rUpperEE,
  isp_ee_Param const& rLowerEE,
  T& rSmoothEE);

template <class T>
MVOID Tripod_Smooth_EE(
  double RATIO_lo,
  isp_ee_Param const& rUpperEE,
  isp_ee_Param const& rLowerEE,
  T& rSmoothEE);

template <class T>
MVOID Tripod_Smooth_FW_ICGYRO(
  double RATIO_lo,
  isp_fwicgyro_Param const& rUpperFW_ICGYRO,
  isp_fwicgyro_Param const& rLowerFW_ICGYRO,
  T& rSmoothFW_ICGYRO);

template <class T>
MVOID Tripod_Smooth_FW_ME(
  double RATIO_lo,
  isp_fwme_Param const& rUpperFW_ME,
  isp_fwme_Param const& rLowerFW_ME,
  T& rSmoothFW_ME);

template <class T>
MVOID Tripod_Smooth_FW_ME_CFG_BI(
  double RATIO_lo,
  isp_fwmecfgbi_Param const& rUpperFW_ME_CFG_BI,
  isp_fwmecfgbi_Param const& rLowerFW_ME_CFG_BI,
  T& rSmoothFW_ME_CFG_BI);

template <class T>
MVOID Tripod_Smooth_FW_ME_CFG_BS(
  double RATIO_lo,
  isp_fwmecfgbs_Param const& rUpperFW_ME_CFG_BS,
  isp_fwmecfgbs_Param const& rLowerFW_ME_CFG_BS,
  T& rSmoothFW_ME_CFG_BS);

template <class T>
MVOID Tripod_Smooth_FW_MM(
  double RATIO_lo,
  isp_fwmm_Param const& rUpperFW_MM,
  isp_fwmm_Param const& rLowerFW_MM,
  T& rSmoothFW_MM);

template <class T>
MVOID Tripod_Smooth_SNR_0(
  double RATIO_lo,
  isp_snr_Param const& rUpperSNR,
  isp_snr_Param const& rLowerSNR,
  T& rSmoothSNR);

template <class T>
MVOID Tripod_Smooth_SNR(
  double RATIO_lo,
  isp_snr_Param const& rUpperSNR,
  isp_snr_Param const& rLowerSNR,
  T& rSmoothSNR);

#if 0
template <class T>
MVOID Tripod_Smooth_SNR_CNT_0(
  double RATIO_lo,
  isp_snrcnt_Param const& rUpperSNR_CNT,
  isp_snrcnt_Param const& rLowerSNR_CNT,
  T& rSmoothSNR_CNT);

template <class T>
MVOID Tripod_Smooth_SNR_CNT(
  double RATIO_lo,
  isp_snrcnt_Param const& rUpperSNR_CNT,
  isp_snrcnt_Param const& rLowerSNR_CNT,
  T& rSmoothSNR_CNT);

template <class T>
MVOID Tripod_Smooth_SNR_FD(
  double RATIO_lo,
  isp_snrfd_Param const& rUpperSNR_FD,
  isp_snrfd_Param const& rLowerSNR_FD,
  T& rSmoothSNR_FD)

template <class T>
MVOID Tripod_Smooth_SNR_TBL(
  double RATIO_lo,
  isp_snrtbl_Param const& rUpperSNR_TBL,
  isp_snrtbl_Param const& rLowerSNR_TBL,
  T& rSmoothSNR_TBL);
#endif

template <class T>
MVOID Tripod_Smooth_SW_TNR(
  double RATIO_lo,
  isp_swtnr_Param const& rUpperSW_TNR,
  isp_swtnr_Param const& rLowerSW_TNR,
  T& rSmoothSW_TNR);

MVOID ISP_INTERPOLATION(
  EModuleDB_T module,
  void* interpInfo,
  void* output,
  bool is_3d_intpl = false);

#endif  // AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_ISP_TUNING_ISP_INTERPOLATION_H_
