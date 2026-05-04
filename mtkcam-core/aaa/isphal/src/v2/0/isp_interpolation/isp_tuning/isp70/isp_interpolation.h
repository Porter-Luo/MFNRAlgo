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

#ifndef AAA_ISPHAL_SRC_V2_0_ISP_INTERPOLATION_ISP_TUNING_V1_ISP_INTERPOLATION_H_
#define AAA_ISPHAL_SRC_V2_0_ISP_INTERPOLATION_ISP_TUNING_V1_ISP_INTERPOLATION_H_

#include <isphal/IspControls.h>
#include "BasicModule/auto/isp/isp_db_Type.h"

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
                MUINT32 u4UpperISO,
                MUINT32 u4LowerISO,
                isp_bpcpdc_Param const& rUpperBPC_PDC,
                isp_bpcpdc_Param const& rLowerBPC_PDC,
                isp_bpcpdc_Param& rSmoothBPC_PDC);

MVOID Smooth_BPC_BPC(
                MUINT32 u4RealISO,
                MUINT32 u4UpperISO,
                MUINT32 u4LowerISO,
                isp_bpcbpc_Param const& rUpperBPC_BPC,
                isp_bpcbpc_Param const& rLowerBPC_BPC,
                isp_bpcbpc_Param& rSmoothBPC_BPC);

MVOID Smooth_BPC_CT(
                MUINT32 u4RealISO,
                MUINT32 u4UpperISO,
                MUINT32 u4LowerISO,
                isp_bpcct_Param const& rUpperBPC_CT,
                isp_bpcct_Param const& rLowerBPC_CT,
                isp_bpcct_Param& rSmoothBPC_CT);

#if !defined(ISP_HAL_MT6983) && !defined(ISP_HAL_MT6879)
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
#endif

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

MVOID Smooth_CNR_CCR(
                MUINT32 u4RealISO,
                MUINT32 u4RealZoom,
                MUINT32 u4UpperISO,
                MUINT32 u4LowerISO,
                MUINT32 u4UpperZoom,
                MUINT32 u4LowerZoom,
                isp_cnrccr_Param const& rUpperLowerCNR_CCR,
                isp_cnrccr_Param const& rLowerLowerCNR_CCR,
                isp_cnrccr_Param const& rUpperUpperCNR_CCR,
                isp_cnrccr_Param const& rLowerUpperCNR_CCR,
                isp_cnrccr_Param& rSmoothCNR_CCR);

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
                MUINT32 u4UpperISO,
                MUINT32 u4LowerISO,
                isp_drzs4n_Param const& rUpperDRZS4N,
                isp_drzs4n_Param const& rLowerDRZS4N,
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

MVOID Smooth_FRZ(
                MUINT32 u4RealISO,
                MUINT32 u4UpperISO,
                MUINT32 u4LowerISO,
                isp_frz_Param const& rUpperFRZ,
                isp_frz_Param const& rLowerFRZ,
                isp_frz_Param& rSmoothFRZ);

MVOID Smooth_FW_FUS_NR(
                MUINT32 u4RealISO,
                MUINT32 u4RealZoom,
                MUINT32 u4UpperISO,
                MUINT32 u4LowerISO,
                MUINT32 u4UpperZoom,
                MUINT32 u4LowerZoom,
                isp_fwfusnr_Param const& rUpperLowerFW_FUS_NR,
                isp_fwfusnr_Param const& rLowerLowerFW_FUS_NR,
                isp_fwfusnr_Param const& rUpperUpperFW_FUS_NR,
                isp_fwfusnr_Param const& rLowerUpperFW_FUS_NR,
                isp_fwfusnr_Param& rSmoothFW_FUS_NR);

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

MVOID Smooth_FW_FUS(
                MUINT32 u4RealISO,
                MUINT32 u4UpperISO,
                MUINT32 u4LowerISO,
                isp_fwfus_Param const& rUpperFW_FUS,
                isp_fwfus_Param const& rLowerFW_FUS,
                isp_fwfus_Param& rSmoothFW_FUS);

MVOID Smooth_FW_FUS_CFG(
                MUINT32 u4RealISO,
                MUINT32 u4RealZoom,
                MUINT32 u4UpperISO,
                MUINT32 u4LowerISO,
                MUINT32 u4UpperZoom,
                MUINT32 u4LowerZoom,
                isp_fwfuscfg_Param const& rUpperLowerFW_FUS_CFG,
                isp_fwfuscfg_Param const& rLowerLowerFW_FUS_CFG,
                isp_fwfuscfg_Param const& rUpperUpperFW_FUS_CFG,
                isp_fwfuscfg_Param const& rLowerUpperFW_FUS_CFG,
                isp_fwfuscfg_Param& rSmoothFW_FUS_CFG);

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

MVOID Smooth_MSYUV_MSCCR(
                MUINT32 u4RealISO,
                MUINT32 u4RealZoom,
                MUINT32 u4UpperISO,
                MUINT32 u4LowerISO,
                MUINT32 u4UpperZoom,
                MUINT32 u4LowerZoom,
                isp_msyuvmsccr_Param const& rUpperLowerMSYUV_MSCCR,
                isp_msyuvmsccr_Param const& rLowerLowerMSYUV_MSCCR,
                isp_msyuvmsccr_Param const& rUpperUpperMSYUV_MSCCR,
                isp_msyuvmsccr_Param const& rLowerUpperMSYUV_MSCCR,
                isp_msyuvmsccr_Param& rSmoothMSYUV_MSCCR);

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

MVOID Smooth_OBC_OFST(
                MUINT32 u4RealISO,
                MUINT32 u4UpperISO,
                MUINT32 u4LowerISO,
                isp_obcofst_Param const& rUpperOBC_OFST,
                isp_obcofst_Param const& rLowerOBC_OFST,
                isp_obcofst_Param& rSmoothOBC_OFST);

MVOID Smooth_OBC_GRAY(
                MUINT32 u4RealISO,
                MUINT32 u4UpperISO,
                MUINT32 u4LowerISO,
                isp_obcgray_Param const& rUpperOBC_GRAY,
                isp_obcgray_Param const& rLowerOBC_GRAY,
                isp_obcgray_Param& rSmoothOBC_GRAY);

#if SUPPORT_QuadBayer == 1
MVOID Smooth_QBPC(
                MUINT32 u4RealISO,
                MUINT32 u4UpperISO,
                MUINT32 u4LowerISO,
                isp_qbpc_Param const& rUpperQBPC,
                isp_qbpc_Param const& rLowerQBPC,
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
#endif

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

#if !defined(ISP_HAL_MT6983) && !defined(ISP_HAL_MT6879)
MVOID Smooth_RZH4N6T(
                MUINT32 u4RealISO,
                MUINT32 u4RealZoom,
                MUINT32 u4UpperISO,
                MUINT32 u4LowerISO,
                MUINT32 u4UpperZoom,
                MUINT32 u4LowerZoom,
                isp_rzh4n6t_Param const& rUpperLowerRZH4N6T,
                isp_rzh4n6t_Param const& rLowerLowerRZH4N6T,
                isp_rzh4n6t_Param const& rUpperUpperRZH4N6T,
                isp_rzh4n6t_Param const& rLowerUpperRZH4N6T,
                isp_rzh4n6t_Param& rSmoothRZH4N6T);
#endif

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

#if !defined(ISP_HAL_MT6983) && !defined(ISP_HAL_MT6879)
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
#endif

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
                MUINT32 u4UpperISO,
                MUINT32 u4LowerISO,
                isp_tdshphfg_Param const& rUpperTDSHP_HFG,
                isp_tdshphfg_Param const& rLowerTDSHP_HFG,
                isp_tdshphfg_Param& rSmoothTDSHP_HFG);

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

MVOID ISP_INTERPOLATION(
                EModuleDB_T module,
                void* interpInfo,
                void* output);

#endif  // AAA_ISPHAL_SRC_V2_0_ISP_INTERPOLATION_ISP_TUNING_V1_ISP_INTERPOLATION_H_
