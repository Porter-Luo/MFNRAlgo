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
#ifndef AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_ISP_TUNING_ISP_INTERPOLATION_META_H_
#define AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_ISP_TUNING_ISP_INTERPOLATION_META_H_

#include <isphal/IspControls.h>

#include <camsys/mtk_cam_metabuf.h>
#include <imgsys/mtk_img_metabuf.h>

#define TRANSFER_META_TO_DB(meta_ptr, db_data, hw_group, field) \
  (db_data).field = (meta_ptr)->hw_group.bits.field;

#define GET_PARAM_FROM_DB(OUTPUT, NAME) \
  OUTPUT.NAME

#define GET_PARAM_FROM_META(OUTPUT, HW_GROUP, NAME) \
  OUTPUT.HW_GROUP.bits.NAME

#define AKS_USE_META_BUFFER
#define BPC_PDC_USE_META_BUFFER
#define BPC_CT_USE_META_BUFFER
#define BPC_BPC_USE_META_BUFFER
#define CNR_CNR_USE_META_BUFFER
#define CNR_ABF_USE_META_BUFFER
#define DM_USE_META_BUFFER
#define EE_USE_META_BUFFER
#define MEMM_USE_META_BUFFER
#define QRM_USE_META_BUFFER
#define REC_USE_META_BUFFER
#define RGBWN_USE_META_BUFFER
#define SNR_USE_META_BUFFER
#define SNR_CNT_USE_META_BUFFER
#define SNRS_USE_META_BUFFER
#define TDSHP_USE_META_BUFFER
#define TDSHP_HFG_USE_META_BUFFER
#define TNC_HFE_USE_META_BUFFER
#define TNC_HFR_USE_META_BUFFER
#define URZ6T_USE_META_BUFFER

#ifdef AKS_USE_META_BUFFER
#define BREF_AKS_INTERP_TYPE \
  typedef mtk_img_uapi_regmap_raw_aks P1_INTERP_TYPE; \
  typedef mtk_img_uapi_regmap_raw_aks P2_INTERP_TYPE;
#endif

#ifdef BPC_PDC_USE_META_BUFFER
#define BREF_BPC_PDC_INTERP_TYPE \
  typedef mtk_cam_uapi_regmap_raw_bpc P1_INTERP_TYPE; \
  typedef mtk_img_uapi_regmap_raw_bpc P2_INTERP_TYPE;
#endif

#ifdef BPC_CT_USE_META_BUFFER
#define BREF_BPC_CT_INTERP_TYPE \
  typedef mtk_cam_uapi_regmap_raw_bpc P1_INTERP_TYPE; \
  typedef mtk_img_uapi_regmap_raw_bpc P2_INTERP_TYPE;
#endif

#ifdef BPC_BPC_USE_META_BUFFER
#define BREF_BPC_BPC_INTERP_TYPE \
  typedef mtk_cam_uapi_regmap_raw_bpc P1_INTERP_TYPE; \
  typedef mtk_img_uapi_regmap_raw_bpc P2_INTERP_TYPE;
#endif

#ifdef CNR_CNR_USE_META_BUFFER
#define BREF_CNR_CNR_INTERP_TYPE \
  typedef mtk_img_uapi_regmap_raw_cnr P1_INTERP_TYPE; \
  typedef mtk_img_uapi_regmap_raw_cnr P2_INTERP_TYPE;
#endif

#ifdef CNR_ABF_USE_META_BUFFER
#define BREF_CNR_ABF_INTERP_TYPE \
  typedef mtk_img_uapi_regmap_raw_cnr P1_INTERP_TYPE; \
  typedef mtk_img_uapi_regmap_raw_cnr P2_INTERP_TYPE;
#endif

#ifdef DM_USE_META_BUFFER
#define BREF_DM_INTERP_TYPE \
  typedef mtk_cam_uapi_regmap_raw_dm P1_INTERP_TYPE; \
  typedef mtk_img_uapi_regmap_raw_dm P2_INTERP_TYPE;
#endif

#ifdef EE_USE_META_BUFFER
#define BREF_EE_INTERP_TYPE \
  typedef mtk_img_uapi_regmap_raw_ee P1_INTERP_TYPE; \
  typedef mtk_img_uapi_regmap_raw_ee P2_INTERP_TYPE;
#endif

#ifdef MEMM_USE_META_BUFFER
#define BREF_MEMM_INTERP_TYPE \
  typedef mtk_img_uapi_regmap_raw_memm P1_INTERP_TYPE; \
  typedef mtk_img_uapi_regmap_raw_memm P2_INTERP_TYPE;
#endif

#ifdef QRM_USE_META_BUFFER
#define BREF_QRM_INTERP_TYPE \
  typedef mtk_cam_uapi_regmap_raw_qrm P1_INTERP_TYPE; \
  typedef mtk_img_uapi_regmap_raw_qrm P2_INTERP_TYPE;
#endif

#ifdef REC_USE_META_BUFFER
#define BREF_REC_INTERP_TYPE \
  typedef mtk_img_uapi_regmap_raw_rec P1_INTERP_TYPE; \
  typedef mtk_img_uapi_regmap_raw_rec P2_INTERP_TYPE;
#endif

#ifdef RGBWN_USE_META_BUFFER
#define BREF_RGBWM_INTERP_TYPE \
  typedef mtk_cam_uapi_regmap_raw_rgbwm P1_INTERP_TYPE; \
  typedef mtk_img_uapi_regmap_raw_rgbwm P2_INTERP_TYPE;
#endif

#ifdef SNR_USE_META_BUFFER
#define BREF_SNR_INTERP_TYPE \
  typedef mtk_img_uapi_regmap_raw_snr P1_INTERP_TYPE; \
  typedef mtk_img_uapi_regmap_raw_snr P2_INTERP_TYPE;
#endif

#ifdef SNR_CNT_USE_META_BUFFER
#define BREF_SNR_CNT_INTERP_TYPE \
  typedef mtk_img_uapi_regmap_raw_snr P1_INTERP_TYPE; \
  typedef mtk_img_uapi_regmap_raw_snr P2_INTERP_TYPE;
#endif

#ifdef SNRS_USE_META_BUFFER
#define BREF_SNRS_INTERP_TYPE \
  typedef mtk_img_uapi_regmap_raw_snrs P1_INTERP_TYPE; \
  typedef mtk_img_uapi_regmap_raw_snrs P2_INTERP_TYPE;
#endif

#ifdef TDSHP_HFG_USE_META_BUFFER
#define BREF_TDSHP_HFG_INTERP_TYPE \
  typedef mtk_img_uapi_regmap_raw_tdshp P1_INTERP_TYPE; \
  typedef mtk_img_uapi_regmap_raw_tdshp P2_INTERP_TYPE;
#endif

#ifdef TDSHP_USE_META_BUFFER
#define BREF_TDSHP_INTERP_TYPE \
  typedef mtk_img_uapi_regmap_raw_tdshp P1_INTERP_TYPE; \
  typedef mtk_img_uapi_regmap_raw_tdshp P2_INTERP_TYPE;
#endif

#ifdef TNC_HFE_USE_META_BUFFER
#define BREF_TNC_HFE_INTERP_TYPE \
  typedef mtk_img_uapi_regmap_raw_tnc P1_INTERP_TYPE; \
  typedef mtk_img_uapi_regmap_raw_tnc P2_INTERP_TYPE;
#endif

#ifdef TNC_HFR_USE_META_BUFFER
#define BREF_TNC_HFR_INTERP_TYPE \
  typedef mtk_img_uapi_regmap_raw_tnc P1_INTERP_TYPE; \
  typedef mtk_img_uapi_regmap_raw_tnc P2_INTERP_TYPE;
#endif

#ifdef URZ6T_USE_META_BUFFER
#define BREF_URZ6T_INTERP_TYPE \
  typedef mtk_img_uapi_regmap_raw_urz6t P1_INTERP_TYPE; \
  typedef mtk_img_uapi_regmap_raw_urz6t P2_INTERP_TYPE;
#endif

#define TRIPOD_SMOOTH_DM_META_TEMPLATE \
  template MVOID Tripod_Smooth_DM<mtk_cam_uapi_regmap_raw_dm>( \
                double RATIO, \
                isp_dm_Param const& rUpperDM, \
                isp_dm_Param const& rLowerDM, \
                mtk_cam_uapi_regmap_raw_dm& rSmoothDM); \
  template MVOID Tripod_Smooth_DM<mtk_img_uapi_regmap_raw_dm>( \
                double RATIO, \
                isp_dm_Param const& rUpperDM, \
                isp_dm_Param const& rLowerDM, \
                mtk_img_uapi_regmap_raw_dm& rSmoothDM);

#define TRIPOD_SMOOTH_EE_META_TEMPLATE \
  template MVOID Tripod_Smooth_EE_0<mtk_img_uapi_regmap_raw_ee>( \
    double RATIO_lo, \
    isp_ee_Param const& rUpperEE, \
    isp_ee_Param const& rLowerEE, \
    mtk_img_uapi_regmap_raw_ee& rSmoothEE); \
  template MVOID Tripod_Smooth_EE<mtk_img_uapi_regmap_raw_ee>( \
    double RATIO_lo, \
    isp_ee_Param const& rUpperEE, \
    isp_ee_Param const& rLowerEE, \
    mtk_img_uapi_regmap_raw_ee& rSmoothEE);

#define TRIPOD_SMOOTH_SNR_META_TEMPLATE \
  template MVOID Tripod_Smooth_SNR_0<mtk_img_uapi_regmap_raw_snr>( \
    double RATIO_lo, \
    isp_snr_Param const& rUpperSNR, \
    isp_snr_Param const& rLowerSNR, \
    mtk_img_uapi_regmap_raw_snr& rSmoothSNR); \
  template MVOID Tripod_Smooth_SNR<mtk_img_uapi_regmap_raw_snr>( \
    double RATIO_lo, \
    isp_snr_Param const& rUpperSNR, \
    isp_snr_Param const& rLowerSNR, \
    mtk_img_uapi_regmap_raw_snr& rSmoothSNR);

#define SMOOTH_AKS_META_TEMPLATE \
  template MVOID Smooth_AKS<mtk_img_uapi_regmap_raw_aks>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_aks_Param const& rUpperLowerAKS, \
    isp_aks_Param const& rLowerLowerAKS, \
    isp_aks_Param const& rUpperUpperAKS, \
    isp_aks_Param const& rLowerUpperAKS, \
    mtk_img_uapi_regmap_raw_aks& rSmoothAKS);

#define SMOOTH_BPC_PDC_META_TEMPLATE \
  template MVOID Smooth_BPC_PDC<mtk_cam_uapi_regmap_raw_bpc>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_bpcpdc_Param const& rUpperLowerBPC_PDC, \
    isp_bpcpdc_Param const& rLowerLowerBPC_PDC, \
    isp_bpcpdc_Param const& rUpperUpperBPC_PDC, \
    isp_bpcpdc_Param const& rLowerUpperBPC_PDC, \
    mtk_cam_uapi_regmap_raw_bpc& rSmoothBPC_PDC); \
  template MVOID Smooth_BPC_PDC<mtk_img_uapi_regmap_raw_bpc>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_bpcpdc_Param const& rUpperLowerBPC_PDC, \
    isp_bpcpdc_Param const& rLowerLowerBPC_PDC, \
    isp_bpcpdc_Param const& rUpperUpperBPC_PDC, \
    isp_bpcpdc_Param const& rLowerUpperBPC_PDC, \
    mtk_img_uapi_regmap_raw_bpc& rSmoothBPC_PDC);

#define SMOOTH_BPC_CT_META_TEMPLATE \
  template MVOID Smooth_BPC_CT<mtk_cam_uapi_regmap_raw_bpc>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_bpcct_Param const& rUpperLowerBPC_CT, \
    isp_bpcct_Param const& rLowerLowerBPC_CT, \
    isp_bpcct_Param const& rUpperUpperBPC_CT, \
    isp_bpcct_Param const& rLowerUpperBPC_CT, \
    mtk_cam_uapi_regmap_raw_bpc& rSmoothBPC_CT); \
  template MVOID Smooth_BPC_CT<mtk_img_uapi_regmap_raw_bpc>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_bpcct_Param const& rUpperLowerBPC_CT, \
    isp_bpcct_Param const& rLowerLowerBPC_CT, \
    isp_bpcct_Param const& rUpperUpperBPC_CT, \
    isp_bpcct_Param const& rLowerUpperBPC_CT, \
    mtk_img_uapi_regmap_raw_bpc& rSmoothBPC_CT);

#define SMOOTH_BPC_BPC_META_TEMPLATE \
  template MVOID Smooth_BPC_BPC<mtk_cam_uapi_regmap_raw_bpc>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_bpcbpc_Param const& rUpperLowerBPC_BPC, \
    isp_bpcbpc_Param const& rLowerLowerBPC_BPC, \
    isp_bpcbpc_Param const& rUpperUpperBPC_BPC, \
    isp_bpcbpc_Param const& rLowerUpperBPC_BPC, \
    mtk_cam_uapi_regmap_raw_bpc& rSmoothBPC_BPC); \
  template MVOID Smooth_BPC_BPC<mtk_img_uapi_regmap_raw_bpc>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_bpcbpc_Param const& rUpperLowerBPC_BPC, \
    isp_bpcbpc_Param const& rLowerLowerBPC_BPC, \
    isp_bpcbpc_Param const& rUpperUpperBPC_BPC, \
    isp_bpcbpc_Param const& rLowerUpperBPC_BPC, \
    mtk_img_uapi_regmap_raw_bpc& rSmoothBPC_BPC);

#define SMOOTH_CNR_CNR_META_TEMPLATE \
  template MVOID Smooth_CNR_CNR_0<mtk_img_uapi_regmap_raw_cnr>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_cnrcnr_Param const& rUpperLowerCNR_CNR, \
    isp_cnrcnr_Param const& rLowerLowerCNR_CNR, \
    isp_cnrcnr_Param const& rUpperUpperCNR_CNR, \
    isp_cnrcnr_Param const& rLowerUpperCNR_CNR, \
    mtk_img_uapi_regmap_raw_cnr& rSmoothCNR_CNR); \
  template MVOID Smooth_CNR_CNR<mtk_img_uapi_regmap_raw_cnr>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_cnrcnr_Param const& rUpperLowerCNR_CNR, \
    isp_cnrcnr_Param const& rLowerLowerCNR_CNR, \
    isp_cnrcnr_Param const& rUpperUpperCNR_CNR, \
    isp_cnrcnr_Param const& rLowerUpperCNR_CNR, \
    mtk_img_uapi_regmap_raw_cnr& rSmoothCNR_CNR);

#define SMOOTH_CNR_ABF_META_TEMPLATE \
  template MVOID Smooth_CNR_ABF_0<mtk_img_uapi_regmap_raw_cnr>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_cnrabf_Param const& rUpperLowerCNR_ABF, \
    isp_cnrabf_Param const& rLowerLowerCNR_ABF, \
    isp_cnrabf_Param const& rUpperUpperCNR_ABF, \
    isp_cnrabf_Param const& rLowerUpperCNR_ABF, \
    mtk_img_uapi_regmap_raw_cnr& rSmoothCNR_ABF); \
  template MVOID Smooth_CNR_ABF<mtk_img_uapi_regmap_raw_cnr>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_cnrabf_Param const& rUpperLowerCNR_ABF, \
    isp_cnrabf_Param const& rLowerLowerCNR_ABF, \
    isp_cnrabf_Param const& rUpperUpperCNR_ABF, \
    isp_cnrabf_Param const& rLowerUpperCNR_ABF, \
    mtk_img_uapi_regmap_raw_cnr& rSmoothCNR_ABF);

#define SMOOTH_DM_META_TEMPLATE \
  template MVOID Smooth_DM<mtk_cam_uapi_regmap_raw_dm>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_dm_Param const& rUpperLowerDM, \
    isp_dm_Param const& rLowerLowerDM, \
    isp_dm_Param const& rUpperUpperDM, \
    isp_dm_Param const& rLowerUpperDM, \
    mtk_cam_uapi_regmap_raw_dm& rSmoothDM); \
  template MVOID Smooth_DM<mtk_img_uapi_regmap_raw_dm>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_dm_Param const& rUpperLowerDM, \
    isp_dm_Param const& rLowerLowerDM, \
    isp_dm_Param const& rUpperUpperDM, \
    isp_dm_Param const& rLowerUpperDM, \
    mtk_img_uapi_regmap_raw_dm& rSmoothDM);

#define SMOOTH_EE_META_TEMPLATE \
  template MVOID Smooth_EE_0<mtk_img_uapi_regmap_raw_ee>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_ee_Param const& rUpperLowerEE, \
    isp_ee_Param const& rLowerLowerEE, \
    isp_ee_Param const& rUpperUpperEE, \
    isp_ee_Param const& rLowerUpperEE, \
    mtk_img_uapi_regmap_raw_ee& rSmoothEE); \
  template MVOID Smooth_EE<mtk_img_uapi_regmap_raw_ee>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_ee_Param const& rUpperLowerEE, \
    isp_ee_Param const& rLowerLowerEE, \
    isp_ee_Param const& rUpperUpperEE, \
    isp_ee_Param const& rLowerUpperEE, \
    mtk_img_uapi_regmap_raw_ee& rSmoothEE); \
  template MVOID Smooth_3DIntpl_EE<mtk_img_uapi_regmap_raw_ee>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4RealGain, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    MUINT32 u4UpperGain, \
    MUINT32 u4LowerGain, \
    isp_ee_Param const& rUpperLowerLowerEE, \
    isp_ee_Param const& rLowerLowerLowerEE, \
    isp_ee_Param const& rUpperUpperLowerEE, \
    isp_ee_Param const& rLowerUpperLowerEE, \
    isp_ee_Param const& rUpperLowerUpperEE, \
    isp_ee_Param const& rLowerLowerUpperEE, \
    isp_ee_Param const& rUpperUpperUpperEE, \
    isp_ee_Param const& rLowerUpperUpperEE, \
    mtk_img_uapi_regmap_raw_ee& rSmoothEE);

#define SMOOTH_FW_CSEE_META_TEMPLATE \
template MVOID Smooth_FW_CSEE<isp_fwcsee_Param>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_fwcsee_Param const& rUpperLowerFW_CSEE, \
    isp_fwcsee_Param const& rLowerLowerFW_CSEE, \
    isp_fwcsee_Param const& rUpperUpperFW_CSEE, \
    isp_fwcsee_Param const& rLowerUpperFW_CSEE, \
    mtk_img_uapi_regmap_raw_ee& rSmoothFW_CSEE);

#define SMOOTH_MEMM_META_TEMPLATE \
  template MVOID Smooth_MEMM<mtk_img_uapi_regmap_raw_memm>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_memm_Param const& rUpperLowerMEMM, \
    isp_memm_Param const& rLowerLowerMEMM, \
    isp_memm_Param const& rUpperUpperMEMM, \
    isp_memm_Param const& rLowerUpperMEMM, \
    mtk_img_uapi_regmap_raw_memm& rSmoothMEMM);

#define SMOOTH_QRM_META_TEMPLATE \
  template MVOID Smooth_QRM<mtk_cam_uapi_regmap_raw_qrm>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_qrm_Param const& rUpperLowerQRM, \
    isp_qrm_Param const& rLowerLowerQRM, \
    isp_qrm_Param const& rUpperUpperQRM, \
    isp_qrm_Param const& rLowerUpperQRM, \
    mtk_cam_uapi_regmap_raw_qrm& rSmoothQRM); \
  template MVOID Smooth_QRM<mtk_img_uapi_regmap_raw_qrm>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_qrm_Param const& rUpperLowerQRM, \
    isp_qrm_Param const& rLowerLowerQRM, \
    isp_qrm_Param const& rUpperUpperQRM, \
    isp_qrm_Param const& rLowerUpperQRM, \
    mtk_img_uapi_regmap_raw_qrm& rSmoothQRM);

#define SMOOTH_REC_META_TEMPLATE \
  template MVOID Smooth_REC<mtk_img_uapi_regmap_raw_rec>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_rec_Param const& rUpperLowerREC, \
    isp_rec_Param const& rLowerLowerREC, \
    isp_rec_Param const& rUpperUpperREC, \
    isp_rec_Param const& rLowerUpperREC, \
    mtk_img_uapi_regmap_raw_rec& rSmoothREC);

#define SMOOTH_RGBWM_META_TEMPLATE \
  template MVOID Smooth_RGBWM<mtk_cam_uapi_regmap_raw_rgbwm>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_rgbwm_Param const& rUpperLowerRGBWM, \
    isp_rgbwm_Param const& rLowerLowerRGBWM, \
    isp_rgbwm_Param const& rUpperUpperRGBWM, \
    isp_rgbwm_Param const& rLowerUpperRGBWM, \
    mtk_cam_uapi_regmap_raw_rgbwm& rSmoothRGBWM); \
  template MVOID Smooth_RGBWM<mtk_img_uapi_regmap_raw_rgbwm>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_rgbwm_Param const& rUpperLowerRGBWM, \
    isp_rgbwm_Param const& rLowerLowerRGBWM, \
    isp_rgbwm_Param const& rUpperUpperRGBWM, \
    isp_rgbwm_Param const& rLowerUpperRGBWM, \
    mtk_img_uapi_regmap_raw_rgbwm& rSmoothRGBWM);

#define SMOOTH_FW_CSSNR_META_TEMPLATE \
template MVOID Smooth_FW_CSSNR<isp_fwcssnr_Param>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_fwcssnr_Param const& rUpperLowerFW_CSSNR, \
    isp_fwcssnr_Param const& rLowerLowerFW_CSSNR, \
    isp_fwcssnr_Param const& rUpperUpperFW_CSSNR, \
    isp_fwcssnr_Param const& rLowerUpperFW_CSSNR, \
    mtk_img_uapi_regmap_raw_snr& rSmoothFW_CSSNR);

#define SMOOTH_SNR_META_TEMPLATE \
  template MVOID Smooth_SNR_0<mtk_img_uapi_regmap_raw_snr>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_snr_Param const& rUpperLowerSNR, \
    isp_snr_Param const& rLowerLowerSNR, \
    isp_snr_Param const& rUpperUpperSNR, \
    isp_snr_Param const& rLowerUpperSNR, \
    mtk_img_uapi_regmap_raw_snr& rSmoothSNR); \
  template MVOID Smooth_SNR<mtk_img_uapi_regmap_raw_snr>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_snr_Param const& rUpperLowerSNR, \
    isp_snr_Param const& rLowerLowerSNR, \
    isp_snr_Param const& rUpperUpperSNR, \
    isp_snr_Param const& rLowerUpperSNR, \
    mtk_img_uapi_regmap_raw_snr& rSmoothSNR); \
  template MVOID Smooth_3DIntpl_SNR<mtk_img_uapi_regmap_raw_snr>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4RealGain, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    MUINT32 u4UpperGain, \
    MUINT32 u4LowerGain, \
    isp_snr_Param const& rUpperLowerLowerSNR, \
    isp_snr_Param const& rLowerLowerLowerSNR, \
    isp_snr_Param const& rUpperUpperLowerSNR, \
    isp_snr_Param const& rLowerUpperLowerSNR, \
    isp_snr_Param const& rUpperLowerUpperSNR, \
    isp_snr_Param const& rLowerLowerUpperSNR, \
    isp_snr_Param const& rUpperUpperUpperSNR, \
    isp_snr_Param const& rLowerUpperUpperSNR, \
    mtk_img_uapi_regmap_raw_snr& rSmoothSNR);

#define SMOOTH_SNR_CNT_META_TEMPLATE \
  template MVOID Smooth_SNR_CNT_0<mtk_img_uapi_regmap_raw_snr>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_snrcnt_Param const& rUpperLowerSNR_CNT, \
    isp_snrcnt_Param const& rLowerLowerSNR_CNT, \
    isp_snrcnt_Param const& rUpperUpperSNR_CNT, \
    isp_snrcnt_Param const& rLowerUpperSNR_CNT, \
    mtk_img_uapi_regmap_raw_snr& rSmoothSNR_CNT); \
  template MVOID Smooth_SNR_CNT<mtk_img_uapi_regmap_raw_snr>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_snrcnt_Param const& rUpperLowerSNR_CNT, \
    isp_snrcnt_Param const& rLowerLowerSNR_CNT, \
    isp_snrcnt_Param const& rUpperUpperSNR_CNT, \
    isp_snrcnt_Param const& rLowerUpperSNR_CNT, \
    mtk_img_uapi_regmap_raw_snr& rSmoothSNR_CNT);

#define SMOOTH_SNRS_META_TEMPLATE \
  template MVOID Smooth_SNRS_0<mtk_img_uapi_regmap_raw_snrs>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_snrs_Param const& rUpperLowerSNRS, \
    isp_snrs_Param const& rLowerLowerSNRS, \
    isp_snrs_Param const& rUpperUpperSNRS, \
    isp_snrs_Param const& rLowerUpperSNRS, \
    mtk_img_uapi_regmap_raw_snrs& rSmoothSNRS); \
  template MVOID Smooth_SNRS<mtk_img_uapi_regmap_raw_snrs>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_snrs_Param const& rUpperLowerSNRS, \
    isp_snrs_Param const& rLowerLowerSNRS, \
    isp_snrs_Param const& rUpperUpperSNRS, \
    isp_snrs_Param const& rLowerUpperSNRS, \
    mtk_img_uapi_regmap_raw_snrs& rSmoothSNRS);

#define SMOOTH_TDSHP_META_TEMPLATE \
  template MVOID Smooth_TDSHP<mtk_img_uapi_regmap_raw_tdshp>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_tdshp_Param const& rUpperLowerTDSHP, \
    isp_tdshp_Param const& rLowerLowerTDSHP, \
    isp_tdshp_Param const& rUpperUpperTDSHP, \
    isp_tdshp_Param const& rLowerUpperTDSHP, \
    mtk_img_uapi_regmap_raw_tdshp& rSmoothTDSHP);

#define SMOOTH_TDSHP_HFG_META_TEMPLATE \
  template MVOID Smooth_TDSHP_HFG_0<mtk_img_uapi_regmap_raw_tdshp>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_tdshphfg_Param const& rUpperLowerTDSHP_HFG, \
    isp_tdshphfg_Param const& rLowerLowerTDSHP_HFG, \
    isp_tdshphfg_Param const& rUpperUpperTDSHP_HFG, \
    isp_tdshphfg_Param const& rLowerUpperTDSHP_HFG, \
    mtk_img_uapi_regmap_raw_tdshp& rSmoothTDSHP_HFG); \
  template MVOID Smooth_TDSHP_HFG<mtk_img_uapi_regmap_raw_tdshp>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_tdshphfg_Param const& rUpperLowerTDSHP_HFG, \
    isp_tdshphfg_Param const& rLowerLowerTDSHP_HFG, \
    isp_tdshphfg_Param const& rUpperUpperTDSHP_HFG, \
    isp_tdshphfg_Param const& rLowerUpperTDSHP_HFG, \
    mtk_img_uapi_regmap_raw_tdshp& rSmoothTDSHP_HFG);

#define SMOOTH_TNC_HFE_META_TEMPLATE \
  template MVOID Smooth_TNC_HFE_0<mtk_img_uapi_regmap_raw_tnc>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_tnchfe_Param const& rUpperLowerTNC_HFE, \
    isp_tnchfe_Param const& rLowerLowerTNC_HFE, \
    isp_tnchfe_Param const& rUpperUpperTNC_HFE, \
    isp_tnchfe_Param const& rLowerUpperTNC_HFE, \
    mtk_img_uapi_regmap_raw_tnc& rSmoothTNC_HFE); \
  template MVOID Smooth_TNC_HFE<mtk_img_uapi_regmap_raw_tnc>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_tnchfe_Param const& rUpperLowerTNC_HFE, \
    isp_tnchfe_Param const& rLowerLowerTNC_HFE, \
    isp_tnchfe_Param const& rUpperUpperTNC_HFE, \
    isp_tnchfe_Param const& rLowerUpperTNC_HFE, \
    mtk_img_uapi_regmap_raw_tnc& rSmoothTNC_HFE);

#define SMOOTH_TNC_HFR_META_TEMPLATE \
  template MVOID Smooth_TNC_HFR_0<mtk_img_uapi_regmap_raw_tnc>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_tnchfr_Param const& rUpperLowerTNC_HFR, \
    isp_tnchfr_Param const& rLowerLowerTNC_HFR, \
    isp_tnchfr_Param const& rUpperUpperTNC_HFR, \
    isp_tnchfr_Param const& rLowerUpperTNC_HFR, \
    mtk_img_uapi_regmap_raw_tnc& rSmoothTNC_HFR); \
  template MVOID Smooth_TNC_HFR<mtk_img_uapi_regmap_raw_tnc>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_tnchfr_Param const& rUpperLowerTNC_HFR, \
    isp_tnchfr_Param const& rLowerLowerTNC_HFR, \
    isp_tnchfr_Param const& rUpperUpperTNC_HFR, \
    isp_tnchfr_Param const& rLowerUpperTNC_HFR, \
    mtk_img_uapi_regmap_raw_tnc& rSmoothTNC_HFR);

#define SMOOTH_URZ6T_META_TEMPLATE \
  template MVOID Smooth_URZ6T<mtk_img_uapi_regmap_raw_urz6t>( \
    MUINT32 u4RealISO, \
    MUINT32 u4RealZoom, \
    MUINT32 u4UpperISO, \
    MUINT32 u4LowerISO, \
    MUINT32 u4UpperZoom, \
    MUINT32 u4LowerZoom, \
    isp_urz6t_Param const& rUpperLowerURZ6T, \
    isp_urz6t_Param const& rLowerLowerURZ6T, \
    isp_urz6t_Param const& rUpperUpperURZ6T, \
    isp_urz6t_Param const& rLowerUpperURZ6T, \
    mtk_img_uapi_regmap_raw_urz6t& rSmoothURZ6T);

#endif  // AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_ISP_TUNING_ISP_INTERPOLATION_META_H_
