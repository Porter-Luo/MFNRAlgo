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
#ifndef AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_ISP_TUNING_ISP_INTERPOLATION_META2DB_H_
#define AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_ISP_TUNING_ISP_INTERPOLATION_META2DB_H_

#include <isphal/IspControls.h>
#include <isp_interpolation_meta.h>

#if EN_MEDIAN_FILTER_INPUT && EN_DM_LIGHTWEIGHT
#define DM_INTERP_TYPE_TO_DB_TYPE(meta_ptr, db_data) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_CRS, DM_CD_SRC_BLD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_CRS, DM_CD_KNL1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_CRS, DM_SCDG_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_CRS, DM_CD_KNL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_CRS, DM_CDG_RAT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_CRS, DM_CDG_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_CRS, DM_CDG_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_NAT, DM_CD_SLC) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_NAT, DM_CD_SLL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_NAT, DM_L0_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_NAT, DM_L0_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_NAT, DM_HL_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_AUG, DM_L1_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_AUG, DM_L1_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_AUG, DM_L2_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_AUG, DM_L2_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_AUG, DM_DN_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LUMA_LUT1, DM_LM_Y0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LUMA_LUT1, DM_LM_Y1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LUMA_LUT1, DM_LM_Y2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LUMA_LUT2, DM_LM_Y3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LUMA_LUT2, DM_LM_Y4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LUMA_LUT2, DM_LM_Y5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_SL_CTL, DM_SL_Y1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_SL_CTL, DM_SL_Y2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_SL_CTL, DM_SL_HR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_SL_CTL, DM_SL_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFTD_CTL, DM_HT_GN1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFTD_CTL, DM_HT_GN2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFTD_CTL, DM_HD_GN1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFTD_CTL, DM_HD_GN2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFTD_CTL, DM_CORE_TH1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_STR, DM_XTK_RAT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_STR, DM_XTK_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_STR, DM_XTK_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_STR, DM_N0_STR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_STR, DM_N1_STR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_STR, DM_N2_STR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_ACT, DM_N0_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_ACT, DM_N1_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_ACT, DM_N2_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_ACT, DM_NSL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_ACT, DM_NGR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_STR, DM_HA_STR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_STR, DM_H1_GN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_STR, DM_H2_GN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_STR, DM_H3_GN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_STR, DM_HI_RAT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_STR, DM_CORE_TH2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_ACT1, DM_H1_LWB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_ACT1, DM_H1_UPB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_ACT1, DM_H2_LWB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_ACT1, DM_H2_UPB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_ACT2, DM_H3_LWB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_ACT2, DM_H3_UPB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_ACT2, DM_HSLR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_ACT2, DM_HSLL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_CLIP, DM_OV_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_CLIP, DM_UN_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_CLIP, DM_CLIP_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_P1_ACT, DM_P1_LWB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_P1_ACT, DM_P1_UPB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LR_RAT, DM_LR_RAT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFTD_CTL2, DM_HFRB_GN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFTD_CTL2, DM_HD_GN3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_EST_CTL, DM_P1_BLD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_EST_CTL, DM_P2_CLIP) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_SPARE_2, DM_SPARE_2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_SPARE_3, DM_SPARE_3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INT_CTL, DM_LPG_LTH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INT_CTL, DM_LPG_GTH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INT_CTL, DM_INT_CDTH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INT_CTL, DM_INT_LTH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_EE, DM_HNEG_GN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_EE, DM_HPOS_GN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LMT, DM_LMT_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LMT, DM_LMT_LWB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LMT, DM_LMT_UPB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_RCCC, DM_RCDM_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFD_1, DM_HFD_DGRD_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFD_1, DM_HFD_DGRD_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFD_1, DM_HFD_CDG_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFD_1, DM_HFD_CDG_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFD_2, DM_HFD_STR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFD_2, DM_HFD_CCG_TH)
#elif EN_MEDIAN_FILTER_INPUT
#define DM_INTERP_TYPE_TO_DB_TYPE(meta_ptr, db_data) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_CRS, DM_CD_SRC_BLD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_CRS, DM_CD_KNL1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_CRS, DM_CD_KNL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_CRS, DM_CDG_RAT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_CRS, DM_CDG_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_CRS, DM_CDG_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_NAT, DM_CD_SLC) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_NAT, DM_CD_SLL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_NAT, DM_L0_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_NAT, DM_L0_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_NAT, DM_HL_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_AUG, DM_L1_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_AUG, DM_L1_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_AUG, DM_L2_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_AUG, DM_L2_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_AUG, DM_DN_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LUMA_LUT1, DM_LM_Y0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LUMA_LUT1, DM_LM_Y1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LUMA_LUT1, DM_LM_Y2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LUMA_LUT2, DM_LM_Y3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LUMA_LUT2, DM_LM_Y4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LUMA_LUT2, DM_LM_Y5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_SL_CTL, DM_SL_Y1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_SL_CTL, DM_SL_Y2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_SL_CTL, DM_SL_HR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_SL_CTL, DM_SL_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFTD_CTL, DM_HT_GN1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFTD_CTL, DM_HT_GN2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFTD_CTL, DM_HD_GN1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFTD_CTL, DM_HD_GN2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_STR, DM_XTK_RAT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_STR, DM_XTK_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_STR, DM_XTK_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_STR, DM_N0_STR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_STR, DM_N1_STR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_STR, DM_N2_STR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_ACT, DM_N0_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_ACT, DM_N1_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_ACT, DM_N2_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_ACT, DM_NSL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_ACT, DM_NGR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_STR, DM_HA_STR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_STR, DM_H1_GN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_STR, DM_H2_GN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_STR, DM_H3_GN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_STR, DM_HI_RAT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_ACT1, DM_H1_LWB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_ACT1, DM_H1_UPB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_ACT1, DM_H2_LWB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_ACT1, DM_H2_UPB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_ACT2, DM_H3_LWB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_ACT2, DM_H3_UPB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_ACT2, DM_HSLR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_ACT2, DM_HSLL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_CLIP, DM_OV_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_CLIP, DM_UN_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_CLIP, DM_CLIP_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_P1_ACT, DM_P1_LWB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_P1_ACT, DM_P1_UPB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFTD_CTL2, DM_HFRB_GN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFTD_CTL2, DM_HD_GN3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_EST_CTL, DM_P1_BLD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_SPARE_2, DM_SPARE_2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_SPARE_3, DM_SPARE_3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INT_CTL, DM_INT_CDTH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INT_CTL, DM_INT_LTH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_EE, DM_HNEG_GN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_EE, DM_HPOS_GN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LMT, DM_LMT_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LMT, DM_LMT_LWB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LMT, DM_LMT_UPB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_RCCC, DM_RCDM_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFD_1, DM_HFD_DGRD_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFD_1, DM_HFD_DGRD_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFD_1, DM_HFD_CDG_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFD_1, DM_HFD_CDG_SL)
#elif EN_DM_LIGHTWEIGHT
#define DM_INTERP_TYPE_TO_DB_TYPE(meta_ptr, db_data) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_CRS, DM_SCDG_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_CRS, DM_CD_KNL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_CRS, DM_CDG_RAT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_CRS, DM_CDG_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_CRS, DM_CDG_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_NAT, DM_CD_SLC) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_NAT, DM_CD_SLL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_NAT, DM_L0_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_NAT, DM_L0_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_NAT, DM_HL_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_AUG, DM_L1_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_AUG, DM_L1_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_AUG, DM_L2_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_AUG, DM_L2_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_AUG, DM_DN_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LUMA_LUT1, DM_LM_Y0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LUMA_LUT1, DM_LM_Y1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LUMA_LUT1, DM_LM_Y2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LUMA_LUT2, DM_LM_Y3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LUMA_LUT2, DM_LM_Y4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LUMA_LUT2, DM_LM_Y5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_SL_CTL, DM_SL_Y1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_SL_CTL, DM_SL_Y2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_SL_CTL, DM_SL_HR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_SL_CTL, DM_SL_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFTD_CTL, DM_HT_GN1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFTD_CTL, DM_HT_GN2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFTD_CTL, DM_HD_GN1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFTD_CTL, DM_HD_GN2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFTD_CTL, DM_CORE_TH1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_STR, DM_XTK_RAT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_STR, DM_XTK_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_STR, DM_XTK_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_STR, DM_N0_STR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_STR, DM_N1_STR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_STR, DM_N2_STR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_ACT, DM_N0_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_ACT, DM_N1_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_ACT, DM_N2_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_ACT, DM_NSL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_ACT, DM_NGR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_STR, DM_HA_STR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_STR, DM_H1_GN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_STR, DM_H2_GN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_STR, DM_H3_GN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_STR, DM_HI_RAT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_STR, DM_CORE_TH2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_ACT1, DM_H1_LWB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_ACT1, DM_H1_UPB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_ACT1, DM_H2_LWB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_ACT1, DM_H2_UPB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_ACT2, DM_H3_LWB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_ACT2, DM_H3_UPB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_ACT2, DM_HSLR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_ACT2, DM_HSLL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_CLIP, DM_OV_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_CLIP, DM_UN_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_CLIP, DM_CLIP_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_P1_ACT, DM_P1_LWB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_P1_ACT, DM_P1_UPB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LR_RAT, DM_LR_RAT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFTD_CTL2, DM_HFRB_GN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFTD_CTL2, DM_HD_GN3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_EST_CTL, DM_P1_BLD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_EST_CTL, DM_P2_CLIP) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_SPARE_2, DM_SPARE_2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_SPARE_3, DM_SPARE_3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INT_CTL, DM_LPG_LTH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INT_CTL, DM_LPG_GTH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INT_CTL, DM_INT_CDTH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INT_CTL, DM_INT_LTH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_EE, DM_HNEG_GN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_EE, DM_HPOS_GN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LMT, DM_LMT_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LMT, DM_LMT_LWB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LMT, DM_LMT_UPB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_RCCC, DM_RCDM_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFD_1, DM_HFD_DGRD_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFD_1, DM_HFD_DGRD_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFD_1, DM_HFD_CDG_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFD_1, DM_HFD_CDG_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFD_2, DM_HFD_STR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFD_2, DM_HFD_CCG_TH)
#else
#define DM_INTERP_TYPE_TO_DB_TYPE(meta_ptr, db_data) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_CRS, DM_CD_KNL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_CRS, DM_CDG_RAT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_CRS, DM_CDG_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_CRS, DM_CDG_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_NAT, DM_CD_SLC) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_NAT, DM_CD_SLL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_NAT, DM_L0_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_NAT, DM_L0_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_NAT, DM_HL_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_AUG, DM_L1_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_AUG, DM_L1_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_AUG, DM_L2_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_AUG, DM_L2_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INTP_AUG, DM_DN_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LUMA_LUT1, DM_LM_Y0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LUMA_LUT1, DM_LM_Y1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LUMA_LUT1, DM_LM_Y2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LUMA_LUT2, DM_LM_Y3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LUMA_LUT2, DM_LM_Y4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LUMA_LUT2, DM_LM_Y5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_SL_CTL, DM_SL_Y1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_SL_CTL, DM_SL_Y2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_SL_CTL, DM_SL_HR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_SL_CTL, DM_SL_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFTD_CTL, DM_HT_GN1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFTD_CTL, DM_HT_GN2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFTD_CTL, DM_HD_GN1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFTD_CTL, DM_HD_GN2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_STR, DM_XTK_RAT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_STR, DM_XTK_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_STR, DM_XTK_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_STR, DM_N0_STR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_STR, DM_N1_STR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_STR, DM_N2_STR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_ACT, DM_N0_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_ACT, DM_N1_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_ACT, DM_N2_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_ACT, DM_NSL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_NR_ACT, DM_NGR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_STR, DM_HA_STR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_STR, DM_H1_GN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_STR, DM_H2_GN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_STR, DM_H3_GN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_STR, DM_HI_RAT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_ACT1, DM_H1_LWB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_ACT1, DM_H1_UPB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_ACT1, DM_H2_LWB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_ACT1, DM_H2_UPB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_ACT2, DM_H3_LWB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_ACT2, DM_H3_UPB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_ACT2, DM_HSLR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HF_ACT2, DM_HSLL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_CLIP, DM_OV_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_CLIP, DM_UN_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_CLIP, DM_CLIP_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_P1_ACT, DM_P1_LWB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_P1_ACT, DM_P1_UPB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFTD_CTL2, DM_HFRB_GN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFTD_CTL2, DM_HD_GN3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_EST_CTL, DM_P1_BLD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_SPARE_2, DM_SPARE_2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_SPARE_3, DM_SPARE_3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INT_CTL, DM_INT_CDTH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_INT_CTL, DM_INT_LTH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_EE, DM_HNEG_GN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_EE, DM_HPOS_GN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LMT, DM_LMT_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LMT, DM_LMT_LWB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_LMT, DM_LMT_UPB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_RCCC, DM_RCDM_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFD_1, DM_HFD_DGRD_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFD_1, DM_HFD_DGRD_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFD_1, DM_HFD_CDG_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, DM_HFD_1, DM_HFD_CDG_SL)
#endif

#define RGBWM_INTERP_TYPE_TO_DB_TYPE(meta_ptr, db_data) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, RGBWM_GEN_CTL, RGBWM_MAXV_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, RGBWM_GEN_CTL, RGBWM_ZP_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, RGBWM_GEN_CTL, RGBWM_MRG_RT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, RGBWM_LUM_CNV_1, RGBWM_CNV_00) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, RGBWM_LUM_CNV_1, RGBWM_CNV_01) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, RGBWM_LUM_CNV_2, RGBWM_CNV_02) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, RGBWM_LUM_CNV_2, RGBWM_Y_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, RGBWM_SPARE, RGBWM_SPARE) \

#define EE_INTERP_TYPE_TO_DB_TYPE(meta_ptr, db_data) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_BLND_CTRL_1, EE_H3_DI_BLND_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_BLND_CTRL_1, EE_H2_DI_BLND_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_BLND_CTRL_1, EE_H1_DI_BLND_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_BLND_CTRL_2, EE_HX_ISO_BLND_RAT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_BLND_CTRL_2, EE_H3_DI_BLND_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_BLND_CTRL_2, EE_H2_DI_BLND_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_BLND_CTRL_2, EE_H1_DI_BLND_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_CORE_CTRL, EE_FLT_CORE_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_CORE_CTRL, EE_H3_FLT_CORE_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_CORE_CTRL, EE_H2_FLT_CORE_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_CORE_CTRL, EE_H1_FLT_CORE_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_GN_CTRL_1, EE_H3_GN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_GN_CTRL_1, EE_H2_GN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_GN_CTRL_1, EE_H1_GN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_GN_CTRL_1, EE_LUMA_MOD_Y6) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_LUMA_CTRL_1, EE_LUMA_MOD_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_LUMA_CTRL_1, EE_LUMA_MOD_Y2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_LUMA_CTRL_1, EE_LUMA_MOD_Y1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_LUMA_CTRL_1, EE_LUMA_MOD_Y0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_LUMA_CTRL_2, EE_LUMA_MOD_Y5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_LUMA_CTRL_2, EE_LUMA_MOD_Y4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_LUMA_CTRL_2, EE_LUMA_MOD_Y3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_LUMA_SLNK_CTRL, EE_GLUT_LINK_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_LUMA_SLNK_CTRL, EE_SLNK_GN_Y2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_LUMA_SLNK_CTRL, EE_SLNK_GN_Y1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_LUMA_SLNK_CTRL, EE_SLNK_GN_Y0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_GLUT_CTRL_1, EE_GLUT_Y1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_GLUT_CTRL_1, EE_GLUT_X1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_GLUT_CTRL_2, EE_GLUT_Y2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_GLUT_CTRL_2, EE_GLUT_X2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_GLUT_CTRL_3, EE_GLUT_Y3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_GLUT_CTRL_3, EE_GLUT_X3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_GLUT_CTRL_4, EE_GLUT_Y4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_GLUT_CTRL_4, EE_GLUT_X4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_GLUT_CTRL_5, EE_GLUT_SL_DEC_Y) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_GLUT_CTRL_6, EE_GLUT_TH_MIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_GLUT_CTRL_6, EE_GLUT_TH_UND) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_GLUT_CTRL_6, EE_GLUT_TH_OVR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_ARTIFACT_CTRL, EE_DOT_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    EE_ARTIFACT_CTRL, EE_DOT_REDUC_AMNT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    EE_ARTIFACT_CTRL, EE_OVRSH_CLIP_STR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_ARTIFACT_CTRL, EE_RESP_SMO_STR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    EE_CLIP_CTRL, EE_RESP_CLIP_LUMA_UPB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    EE_CLIP_CTRL, EE_RESP_CLIP_LUMA_LWB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    EE_CLIP_CTRL, EE_RESP_CLIP_LUMA_SPC_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_CLIP_CTRL, EE_RESP_CLIP) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_GN_CTRL_2, EE_MASTER_GN_POS) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_GN_CTRL_2, EE_MASTER_GN_NEG) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_ST_CTRL_1, EE_ST_LB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_ST_CTRL_1, EE_ST_UB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_ST_CTRL_2, EE_ST_OFST_RESP) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_ST_CTRL_2, EE_ST_SL_RESP) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_ST_CTRL_2, EE_ST_OFST_CE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_ST_CTRL_2, EE_ST_SL_CE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_CE_CTRL, EE_CHR_MAXI) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_CE_CTRL, EE_CHR_MINI) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_CE_CTRL, EE_CHR_CNTST_LV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_CE_CTRL, EE_LUMA_MAXI) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_CE_CTRL, EE_LUMA_MINI) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_CE_CTRL, EE_LUMA_CNTST_LV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_CE_CTRL, EE_LUMA_LMT_DIFF) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_CE_SL_CTRL, EE_CE_SLMOD_Y2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_CE_SL_CTRL, EE_CE_SLMOD_Y1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_CE_SL_CTRL, EE_CE_SLMOD_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_CBOOST_CTRL_1, EE_CBOOST_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_CBOOST_CTRL_1, EE_CBOOST_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_CBOOST_CTRL_1, EE_CBOOST_LMT_L) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_CBOOST_CTRL_1, EE_CBOOST_LMT_U) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    EE_CBOOST_CTRL_2, EE_CBOOST_YOFFSET_SEL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    EE_CBOOST_CTRL_2, EE_CBOOST_YOFFSET) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_CBOOST_CTRL_2, EE_CBOOST_YCONST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC1_CTRL_0, EE_PBC_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC1_CTRL_0, EE_PBC_EDS_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC1_CTRL_0, EE_PBC_EDS_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC1_CTRL_0, EE_PBC1_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC1_CTRL_0, EE_PBC1_EDS_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC1_CTRL_0, EE_PBC1_LUMA_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC1_CTRL_1, EE_PBC1_LUMA_THH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC1_CTRL_1, EE_PBC1_LUMA_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC1_CTRL_1, EE_PBC1_HUE_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC1_CTRL_1, EE_PBC1_HUE_THH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC1_CTRL_2, EE_PBC1_HUE_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC1_CTRL_2, EE_PBC1_SAT_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC1_CTRL_2, EE_PBC1_SAT_THH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC1_CTRL_2, EE_PBC1_SAT_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    EE_PBC1_CTRL_3, EE_PBC1_AI_GAIN_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    EE_PBC1_CTRL_3, EE_PBC1_AI_GAIN_THH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC1_CTRL_3, EE_PBC1_AI_GAIN_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC1_CTRL_4, EE_PBC1_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC1_CTRL_4, EE_PBC1_CONF_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC1_CTRL_4, EE_PBC1_EDGE_THR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC1_CTRL_4, EE_PBC1_EDGE_SLOPE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC1_CTRL_4, EE_PBC1_EDGE_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC1_CTRL_4, EE_PBC1_LPF_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC1_CTRL_4, EE_PBC1_LPF_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC2_CTRL_0, EE_PBC2_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC2_CTRL_0, EE_PBC2_EDS_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC2_CTRL_0, EE_PBC2_LUMA_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC2_CTRL_1, EE_PBC2_LUMA_THH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC2_CTRL_1, EE_PBC2_LUMA_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC2_CTRL_1, EE_PBC2_HUE_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC2_CTRL_1, EE_PBC2_HUE_THH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC2_CTRL_2, EE_PBC2_HUE_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC2_CTRL_2, EE_PBC2_SAT_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC2_CTRL_2, EE_PBC2_SAT_THH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC2_CTRL_2, EE_PBC2_SAT_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    EE_PBC2_CTRL_3, EE_PBC2_AI_GAIN_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    EE_PBC2_CTRL_3, EE_PBC2_AI_GAIN_THH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC2_CTRL_3, EE_PBC2_AI_GAIN_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC2_CTRL_4, EE_PBC2_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC2_CTRL_4, EE_PBC2_CONF_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC2_CTRL_4, EE_PBC2_EDGE_THR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC2_CTRL_4, EE_PBC2_EDGE_SLOPE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC2_CTRL_4, EE_PBC2_EDGE_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC2_CTRL_4, EE_PBC2_LPF_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC2_CTRL_4, EE_PBC2_LPF_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC3_CTRL_0, EE_PBC3_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC3_CTRL_0, EE_PBC3_EDS_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC3_CTRL_0, EE_PBC3_LUMA_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC3_CTRL_1, EE_PBC3_LUMA_THH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC3_CTRL_1, EE_PBC3_LUMA_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC3_CTRL_1, EE_PBC3_HUE_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC3_CTRL_1, EE_PBC3_HUE_THH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC3_CTRL_2, EE_PBC3_HUE_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC3_CTRL_2, EE_PBC3_SAT_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC3_CTRL_2, EE_PBC3_SAT_THH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC3_CTRL_2, EE_PBC3_SAT_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    EE_PBC3_CTRL_3, EE_PBC3_AI_GAIN_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    EE_PBC3_CTRL_3, EE_PBC3_AI_GAIN_THH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC3_CTRL_3, EE_PBC3_AI_GAIN_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC3_CTRL_4, EE_PBC3_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC3_CTRL_4, EE_PBC3_CONF_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC3_CTRL_4, EE_PBC3_EDGE_THR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC3_CTRL_4, EE_PBC3_EDGE_SLOPE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC3_CTRL_4, EE_PBC3_EDGE_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC3_CTRL_4, EE_PBC3_LPF_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_PBC3_CTRL_4, EE_PBC3_LPF_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, EE_AI_CTRL, EE_AI_GAIN_PBC_LINK) \

#define FW_ICGYRO_INTERP_TYPE_TO_DB_TYPE(meta_ptr, db_data) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_ICGYRO_THD, FW_ICGYRO_STILL_THD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_ICGYRO_THD, FW_ICGYRO_ISO_THD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ICGYRO_EN, FW_ICGYRO_ICGYROMV_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ICGYRO_EN, FW_ICGYRO_GYROMODE_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ICGYRO_GYROMODE, FW_ICGYRO_GYROMODE_GLOBAL_CONF) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ICGYRO_GYROMODE, FW_ICGYRO_GYROMODE_USE_ALL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ICGYRO_GYROMODE, FW_ICGYRO_GYROMODE_MAX_RGN_CONF) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_ICGYRO_RSV0, FW_ICGYRO_RSV0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_ICGYRO_RSV1, FW_ICGYRO_RSV1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_ICGYRO_RSV2, FW_ICGYRO_RSV2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_ICGYRO_RSV3, FW_ICGYRO_RSV3) \

#define FW_ME_INTERP_TYPE_TO_DB_TYPE(meta_ptr, db_data) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, FW_ME_FB_MODE, FWME_FB_MODE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, FW_ME_FB_MODE, FWME_FB_HANDHELD_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    FW_ME_FB_MODE, FWME_FB_GMM_MAPPING_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, FW_ME_FBSAD, FWME_AVG_SAD_OFFSET) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, FW_ME_FBD, FWME_DURATION_THD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, FW_ME_FBD, FWME_DEGRADE_RATE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    FW_ME_FBD_PARAM1, FWME_HIGH_MVVAR_THD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    FW_ME_FBD_PARAM2, FWME_BG_MVVAR_L_THD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    FW_ME_FBD_PARAM2, FWME_BG_MVVAR_M_THD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    FW_ME_FBD_PARAM2, FWME_BG_MVVAR_H_THD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    FW_ME_FBD_PARAM2, FWME_BG_MVVAR_THD_PLUS) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    FW_ME_WPE_BW_CTRL, FWME_WPE_BW_DECT_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    FW_ME_WPE_BW_PARAM0, FWME_WPE_BW_RSV0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    FW_ME_WPE_BW_PARAM1, FWME_WPE_BW_RSV1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    FW_ME_WPE_BW_PARAM2, FWME_WPE_BW_RSV2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    FW_ME_WPE_BW_PARAM3, FWME_WPE_BW_RSV3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    FW_ME_WPE_BW_PARAM4, FWME_WPE_BW_RSV4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, FW_ME_RSV0, FWME_RSV0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, FW_ME_RSV1, FWME_RSV1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, FW_ME_RSV2, FWME_RSV2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, FW_ME_RSV3, FWME_RSV3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, FW_ME_RSV4, FWME_RSV4) \

#define FW_ME_CFG_BI_INTERP_TYPE_TO_DB_TYPE(meta_ptr, db_data) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, ME_TOP, FWME_SLK_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, ME_TOP, FWME_FNL_MV_FLT_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, ME_CONF_CTRL, FWME_CONF_SAD_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, ME_CONF_CTRL, FWME_CONF_MV_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, ME_CONF_CTRL, FWME_CONF_HARRIS_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, ME_CONF_CTRL, FWME_CONF_MV_EDGE_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, ME_CONF_CTRL, FWME_CONF_MV_FLT_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_CTRL, FWME_CONF_RM_OTL_BYPASS) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, ME_CONF_CTRL, FWME_CONF_DLT_BYPASS) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, ME_CONF_CTRL, FWME_CONF_LPF_BYPASS) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, ME_CONF_CTRL, FWME_CONF_LPF_STC_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, ME_CONF_CTRL, FWME_CONF_FORCE_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, ME_CONF_CTRL, FWME_CONF_FORCE_VAL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_CURR_BLK_CANDIDATE_CTRL, FWME_ZERO_CANDIDATE_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_CURR_BLK_CANDIDATE_CTRL, FWME_AVGE_CANDIDATE_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_CURR_BLK_CANDIDATE_CTRL, FWME_HIER_CANDIDATE_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_CURR_BLK_CANDIDATE_CTRL, FWME_MV_PNLTY_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_CURR_BLK_CANDIDATE_CTRL, FWME_ADAPTIVE_ZERO_PNLTY_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_CURR_BLK_CANDIDATE_CTRL, FWME_ADAPTIVE_AVGE_PNLTY_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_CURR_BLK_CANDIDATE_CTRL, FWME_ADAPTIVE_TEMP_PNLTY_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_CURR_BLK_CANDIDATE_CTRL, FWME_ADAPTIVE_RAND_PNLTY_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_CURR_BLK_CANDIDATE_CTRL, FWME_ADAPTIVE_HIER_PNLTY_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_CURR_BLK_COST_CTRL, FWME_L0_COST_VAR_THL_SHIFT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_CURR_BLK_COST_CTRL, FWME_L0_COST_VAR_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_CURR_BLK_COST_CTRL, FWME_L0_COST_VAR_STP) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_CURR_BLK_CTRL_1, FWME_L0_VAR_COR_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_CURR_BLK_CTRL_1, FWME_L0_EDGE_PENLTY_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_CURR_BLK_CTRL_1, FWME_L0_SAD_COR_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_CURR_BLK_CTRL_1, FWME_L0_AC_SAD_COR_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_CURR_BLK_CTRL_1, FWME_L0_CENSUS_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_RAND_PNLTY_CTRL, FWME_L0_RAND_SAD_PENLTY) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_RAND_PNLTY_CTRL, FWME_L0_RND_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_RAND_PNLTY_CTRL, FWME_L0_RND_PENLTY_HARRIS_WT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_AVG_PNLTY_CTRL_1, FWME_L0_AVG_PENLTY_CTRL_DIST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_AVG_PNLTY_CTRL_1, FWME_L0_AVG_PENLTY_CTRL_FLAT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_AVG_PNLTY_CTRL_1, FWME_L0_AVG_1ST_PENLTY) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_AVG_PNLTY_CTRL_1, FWME_L0_AVG_2ND_PENLTY) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_TMPR_PNLTY_CTRL_1, FWME_L0_TMPR_SAD_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_TMPR_PNLTY_CTRL_1, FWME_L0_TMPR_SAD_PENLTY) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_TMPR_PNLTY_CTRL_1, FWME_L0_TMPR_2ND_PENLTY) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_HIER_PNLTY_CTRL, FWME_L0_HIER_SAD_PENLTY) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_HIER_PNLTY_CTRL, FWME_L0_HIER_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_MV_PNLTY_CTRL, FWME_L0_MVPNLTY_SEL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_MV_PNLTY_CTRL, FWME_L0_MVPNLTY_CLIP_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_MV_PNLTY_CTRL, FWME_L0_MVPNLTY_CLIP_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_CURR_BLK_COST_CTRL, FWME_L1_COST_VAR_THL_SHIFT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_CURR_BLK_COST_CTRL, FWME_L1_COST_VAR_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_CURR_BLK_COST_CTRL, FWME_L1_COST_VAR_STP) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_CURR_BLK_CTRL_1, FWME_L1_VAR_COR_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_CURR_BLK_CTRL_1, FWME_L1_EDGE_PENLTY_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_CURR_BLK_CTRL_1, FWME_L1_SAD_COR_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_CURR_BLK_CTRL_1, FWME_L1_AC_SAD_COR_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_CURR_BLK_CTRL_1, FWME_L1_CENSUS_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_RAND_PNLTY_CTRL, FWME_L1_RAND_SAD_PENLTY) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_RAND_PNLTY_CTRL, FWME_L1_RND_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_RAND_PNLTY_CTRL, FWME_L1_RND_PENLTY_HARRIS_WT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_AVG_PNLTY_CTRL_1, FWME_L1_AVG_PENLTY_CTRL_DIST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_AVG_PNLTY_CTRL_1, FWME_L1_AVG_PENLTY_CTRL_FLAT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_AVG_PNLTY_CTRL_1, FWME_L1_AVG_1ST_PENLTY) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_AVG_PNLTY_CTRL_1, FWME_L1_AVG_2ND_PENLTY) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_TMPR_PNLTY_CTRL_1, FWME_L1_TMPR_SAD_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_TMPR_PNLTY_CTRL_1, FWME_L1_TMPR_SAD_PENLTY) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_TMPR_PNLTY_CTRL_1, FWME_L1_TMPR_2ND_PENLTY) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_MV_PNLTY_CTRL, FWME_L1_MVPNLTY_SEL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_MV_PNLTY_CTRL, FWME_L1_MVPNLTY_CLIP_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_MV_PNLTY_CTRL, FWME_L1_MVPNLTY_CLIP_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_PREPARE_MV_CTRL, FWME_L1_MV_AVGCAND_DIFF_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_PREPARE_MV_CTRL, FWME_L1_MV_RAND_X_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_PREPARE_MV_CTRL, FWME_L1_MV_RAND_Y_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_SEARCH_RANGE, FWME_L0_VER_SRCH_RNG) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_SEARCH_RANGE, FWME_L0_HOR_SRCH_RNG) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_SEARCH_RANGE, FWME_L1_VER_SRCH_RNG) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_SEARCH_RANGE, FWME_L1_HOR_SRCH_RNG) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_MVP_SEARCH_RANGE, FWME_MVP_MMG_VER_SRCH_RNG) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_MVP_SEARCH_RANGE, FWME_MVP_MMG_HOR_SRCH_RNG) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, ME_ME_FMB_PARAM1, FWME_FMB_HIER_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_MVCLUSTER_PARAM0, FWME_MV_CLUSTER_THD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_LCNF_PARAM0, FWME_MMG_LCNF_FLAT_SCORE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_LCNF_PARAM0, FWME_MMG_LCNF_OUTLIER_VAL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_LCNF_PARAM1, FWME_MMG_LCNF_OUTLIER_SCOREX0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_LCNF_PARAM2, FWME_MMG_LCNF_OUTLIER_SCOREY0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_LCNF_PARAM3, FWME_MMG_LCNF_INLIER_SCOREX0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_LCNF_PARAM4, FWME_MMG_LCNF_INLIER_SCOREY0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_LCNF_PARAM5, FWME_MMG_LCNF_SLOPE_B) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_LCNF_PARAM5, FWME_MMG_LCNF_B_X0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_LCNF_PARAM6, FWME_MMG_LCNF_B_Y0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_LCNF_PARAM7, FWME_MMG_LCNF_C1_X0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_LCNF_PARAM7, FWME_MMG_LCNF_C2_X0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_LCNF_PARAM8, FWME_MMG_LCNF_SLOPE_C1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_LCNF_PARAM8, FWME_MMG_LCNF_C1_Y0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_LCNF_PARAM9, FWME_MMG_LCNF_SLOPE_C2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_LCNF_PARAM10, FWME_MMG_LCNF_C2_Y0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_LCNF_PARAM11, FWME_MMG_LCNF_SLOPE_CSCORE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_LCNF_PARAM11, FWME_MMG_LCNF_SLOPE_D) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_LCNF_PARAM12, FWME_MMG_LCNF_D_Y0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_LCNF_PARAM13, FWME_MMG_LCNF_SLOPE_DSCORE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_BWP_RISK0, FWME_CACHE_PROTECTION_L0SUM_THD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_BWP_RISK0, FWME_CACHE_PROTECTION_L1SUM_THD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_BWP_RISK1, FWME_CACHE_PROTECTION_APLDIF_THDA) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_BWP_RISK1, FWME_CACHE_PROTECTION_APLDIF_THDB) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_BWP_RISK1, FWME_CACHE_PROTECTION_APLDIF_THDC) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_BWP_RISK2, FWME_CACHE_PROTECTION_IDCSTA_THD0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_BWP_RISK2, FWME_CACHE_PROTECTION_IDCSTA_THD1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_BWP_RISK2, FWME_CACHE_PROTECTION_IDCSTA_THD2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_BWP_RISK2, FWME_CACHE_PROTECTION_IDCSTA_THD3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_BWP_RISK3, FWME_CACHE_PROTECTION_IDCSTA_THD4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_BWP_RISK3, FWME_CACHE_PROTECTION_IDCSTA_THD5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_BWP_RISK3, FWME_CACHE_PROTECTION_IDCSTA_THD6) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_BWP_FB0, FWME_CACHE_PROTECTION_RISK_THD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_BWP_FB0, FWME_CACHE_PROTECTION_MVDIFF_THD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_BWP_FB0, FWME_CACHE_PROTECTION_MVDIFF_CONF_THD0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_BWP_FB1, FWME_CACHE_PROTECTION_MVDIFF_CONF_THD1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_BWP_FB1, FWME_CACHE_PROTECTION_MVDIFF_CONF_THD2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_BWP_FB1, FWME_CACHE_PROTECTION_MVDIFF_CONF_THD3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_BWP_FB1, FWME_CACHE_PROTECTION_MVDIFF_CONF_THD4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_BWP_FB2, FWME_CACHE_PROTECTION_MVDIFF_CONF_THD5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_BWP_FB2, FWME_CACHE_PROTECTION_MVDIFF_CONF_THD6) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_BWP_FB2, FWME_CACHE_PROTECTION_CONF_IDX_THD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_BWP_FB2, FWME_CACHE_PROTECTION_PREV_RISK) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_BWP_FB3, FWME_CACHE_PROTECTION_TMP_BLD_WT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_MV_BLK_EDGE_1, FWME_CONF_MV_BLK_EDGE_WD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_MV_BLK_EDGE_1, FWME_CONF_MV_BLK_EDGE_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_MV_BLK_EDGE_2, FWME_CONF_MV_BLK_EDGE_EXT_THD0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_MV_BLK_EDGE_2, FWME_CONF_MV_BLK_EDGE_EXT_THD1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_MV_BLK_EDGE_2, FWME_CONF_MV_BLK_EDGE_EXT_THD2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_MV_BLK_EDGE_3, FWME_CONF_MV_BLK_EDGE_EXT_THD3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_MV_BLK_EDGE_3, FWME_CONF_MV_BLK_EDGE_EXT_THD4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_MV_BLK_EDGE_3, FWME_CONF_MV_BLK_EDGE_EXT_THD5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_MV_BLK_EDGE_4, FWME_CONF_MV_BLK_EDGE_COP_THD0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_MV_BLK_EDGE_4, FWME_CONF_MV_BLK_EDGE_COP_THD1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_MV_BLK_EDGE_4, FWME_CONF_MV_BLK_EDGE_COP_THD2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, ME_CONF_MV, FWME_CONF_MV_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, ME_CONF_MV, FWME_CONF_MV_STEP) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_PARAM1, FWME_CONF_OLT_CNT_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_PARAM1, FWME_CONF_OLT_IDX_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_PARAM1, FWME_CONF_DIL_CNT_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_PARAM1, FWME_CONF_DIL_DST2ADJ_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_PARAM1, FWME_CONF_DIL_DST1ADJ_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_PARAM1, FWME_CONF_IDX2VAL_OFS) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_PARAM2, FWME_CONF_IDX2VAL_SLP) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_FRM_STAT1, FWME_FRM_LEV_HAR_THD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_FRM_STAT1, FWME_FRM_LEV_FMB_THD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_FRM_STAT2, FWME_FRM_LEV_MV_VAR_THD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, ME_CONF_MV, FWME_CONF_HARRIS_OFS) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_MV, FWME_CONF_MVIDX_BLD_WEIGHT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_HARRIS_1, FWME_CONF_HARRIS_LUT_0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_HARRIS_1, FWME_CONF_HARRIS_LUT_1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_HARRIS_1, FWME_CONF_HARRIS_LUT_2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_HARRIS_1, FWME_CONF_HARRIS_LUT_3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_HARRIS_1, FWME_CONF_HARRIS_LUT_4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_HARRIS_1, FWME_CONF_HARRIS_LUT_5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_HARRIS_1, FWME_CONF_HARRIS_LUT_6) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_HARRIS_1, FWME_CONF_HARRIS_LUT_7) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_HARRIS_2, FWME_CONF_HARRIS_LUT_8) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_HARRIS_2, FWME_CONF_HARRIS_LUT_9) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_HARRIS_2, FWME_CONF_HARRIS_LUT_10) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_HARRIS_2, FWME_CONF_HARRIS_LUT_11) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_HARRIS_2, FWME_CONF_HARRIS_LUT_12) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_HARRIS_2, FWME_CONF_HARRIS_LUT_13) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_HARRIS_2, FWME_CONF_HARRIS_LUT_14) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_HARRIS_2, FWME_CONF_HARRIS_LUT_15) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_HARRIS_3, FWME_CONF_HARRIS_LUT_16) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, ME_CONF_SAD, FWME_CONF_SAD_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, ME_CONF_SAD, FWME_CONF_SAD_STEP) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_SAD, FWME_CONF_SAD_MVVAR_THD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, ME_CONF_SAD, FWME_CONF_SAD_DOG) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_SLK_SAD_1, FWME_SAD_STEP_THD0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_SLK_SAD_1, FWME_SAD_STEP_THD1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_SLK_SAD_1, FWME_SAD_STEP_THD2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_SLK_SAD_1, FWME_SAD_STEP_THD3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_SLK_SAD_2, FWME_SAD_STEP_THD4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, ME_CONF_SLK_SAD_2, FWME_SAD_THD0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, ME_CONF_SLK_SAD_2, FWME_SAD_THD1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, ME_CONF_SLK_SAD_2, FWME_SAD_THD2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, ME_CONF_SLK_SAD_3, FWME_SAD_THD3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, ME_CONF_SLK_SAD_3, FWME_SAD_THD4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, ME_MV_FIL, FWME_MV_BLD_HAR_TH0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, ME_MV_FIL, FWME_MV_BLD_HAR_TH1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, ME_MV_FIL, FWME_MV_MIN_MVFLT_WT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_MV_BLD_SLF_WT_0, FWME_MV_BLD_SLF_WT_00) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_MV_BLD_SLF_WT_0, FWME_MV_BLD_SLF_WT_01) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_MV_BLD_SLF_WT_0, FWME_MV_BLD_SLF_WT_02) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_MV_BLD_SLF_WT_0, FWME_MV_BLD_SLF_WT_03) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_MV_BLD_SLF_WT_1, FWME_MV_BLD_SLF_WT_04) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_MV_BLD_SLF_WT_1, FWME_MV_BLD_SLF_WT_05) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_MV_BLD_SLF_WT_1, FWME_MV_BLD_SLF_WT_06) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_MV_BLD_SLF_WT_1, FWME_MV_BLD_SLF_WT_07) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_MV_BLD_SLF_WT_2, FWME_MV_BLD_SLF_WT_08) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_CURR_BLK_CTRL_2, FWME_L0_PNLTY_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_CURR_BLK_CTRL_2, FWME_L0_HARRIS_K) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_CURR_BLK_CTRL_2, FWME_L0_ZERO_SAD_PENLTY) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_DENOISE_CTRL1, FWME_L0_BLK_DENOISE_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_DENOISE_CTRL1, FWME_L0_BLK_DENOISE_VAR_TCY_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_DENOISE_CTRL1, FWME_L0_BLK_DENOISE_VAR_SLK_LOG2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_DENOISE_CTRL1, FWME_L0_BLK_DENOISE_VAR_SLK_0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_DENOISE_CTRL1, FWME_L0_BLK_DENOISE_VAR_SLK_64) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_DENOISE_CTRL2, FWME_L0_BLK_DENOISE_VAR_SLK_128) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_DENOISE_CTRL2, FWME_L0_BLK_DENOISE_VAR_SLK_192) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_DENOISE_CTRL2, FWME_L0_BLK_DENOISE_VAR_SLK_256) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_DENOISE_CTRL2, FWME_L0_BLK_DENOISE_RESP_SLK_0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_DENOISE_CTRL3, FWME_L0_BLK_DENOISE_RESP_SLK_32) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_DENOISE_CTRL3, FWME_L0_BLK_DENOISE_RESP_SLK_64) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_DENOISE_CTRL3, FWME_L0_BLK_DENOISE_RESP_SLK_96) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_DENOISE_CTRL3, FWME_L0_BLK_DENOISE_RESP_SLK_128) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_DENOISE_CTRL4, FWME_L0_BLK_DENOISE_RESP_SLK_160) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_DENOISE_CTRL4, FWME_L0_BLK_DENOISE_RESP_SLK_192) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_DENOISE_CTRL4, FWME_L0_BLK_DENOISE_RESP_SLK_224) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_DENOISE_CTRL4, FWME_L0_BLK_DENOISE_RESP_SLK_MAX) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_DENOISE_CTRL5, FWME_L0_BLK_STILL_RGN_DENOISE_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_DENOISE_CTRL5, FWME_L0_BLK_DENOISE_EDGE_MATCH_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_CURR_BLK_CTRL_2, FWME_L1_PNLTY_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_CURR_BLK_CTRL_2, FWME_L1_HARRIS_K) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_CURR_BLK_CTRL_2, FWME_L1_ZERO_SAD_PENLTY) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_DENOISE_CTRL1, FWME_L1_BLK_DENOISE_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_DENOISE_CTRL1, FWME_L1_BLK_DENOISE_VAR_TCY_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_DENOISE_CTRL1, FWME_L1_BLK_DENOISE_VAR_SLK_LOG2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_DENOISE_CTRL1, FWME_L1_BLK_DENOISE_VAR_SLK_0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_DENOISE_CTRL1, FWME_L1_BLK_DENOISE_VAR_SLK_64) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_DENOISE_CTRL2, FWME_L1_BLK_DENOISE_VAR_SLK_128) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_DENOISE_CTRL2, FWME_L1_BLK_DENOISE_VAR_SLK_192) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_DENOISE_CTRL2, FWME_L1_BLK_DENOISE_VAR_SLK_256) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_DENOISE_CTRL2, FWME_L1_BLK_DENOISE_RESP_SLK_0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_DENOISE_CTRL3, FWME_L1_BLK_DENOISE_RESP_SLK_32) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_DENOISE_CTRL3, FWME_L1_BLK_DENOISE_RESP_SLK_64) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_DENOISE_CTRL3, FWME_L1_BLK_DENOISE_RESP_SLK_96) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_DENOISE_CTRL3, FWME_L1_BLK_DENOISE_RESP_SLK_128) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_DENOISE_CTRL4, FWME_L1_BLK_DENOISE_RESP_SLK_160) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_DENOISE_CTRL4, FWME_L1_BLK_DENOISE_RESP_SLK_192) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_DENOISE_CTRL4, FWME_L1_BLK_DENOISE_RESP_SLK_224) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_DENOISE_CTRL4, FWME_L1_BLK_DENOISE_RESP_SLK_MAX) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_DENOISE_CTRL5, FWME_L1_BLK_STILL_RGN_DENOISE_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_DENOISE_CTRL5, FWME_L1_BLK_DENOISE_EDGE_MATCH_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_MVCLUSTER_PARAM1, FWME_MV_CLUSTER_FMB_THD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_RST0, FWME_MMG_MV_PNLTY_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_RST1, FWME_MMG_CAND_PNLTY) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_RST1, FWME_MMG_GLB_CONF_THD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_PARAM0, FWME_MMG_PNLTY_CLIP_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_PARAM1, FWME_MMG_SLK_SLOPE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, ME_ME_MMG_PARAM1, FWME_MMG_SLK_X0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_PARAM2, FWME_MMG_MATCH_MV_THD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_PARAM3, FWME_MMG_MATCH_SAD_THD_LV0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_PARAM4, FWME_MMG_MATCH_SAD_THD_LV1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_PARAM5, FWME_MMG_MATCH_SAD_THD_LV2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_PARAM6, FWME_MMG_MATCH_SAD_THD_LV3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_PARAM7, FWME_MMG_MATCH_SAD_THD_LV4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_PARAM8, FWME_MMG_MATCH_SAD_THD_LV5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_PARAM9, FWME_MMG_MATCH_SAD_THD_LV6) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_PARAM10, FWME_MMG_MATCH_SAD_THD_LV7) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_PARAM11, FWME_MMG_MATCH_SAD_THD_LV8) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_PARAM12, FWME_MMG_MATCH_SAD_THD_LV9) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_PARAM13, FWME_MMG_MATCH_SAD_THD_LV10) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_PARAM14, FWME_MMG_MATCH_SAD_THD_LV11) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_PARAM15, FWME_MMG_MATCH_SAD_THD_LV12) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_MMG_PARAM16, FWME_MMG_MATCH_SAD_THD_LV13) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, ME_ME_RSV0, FWME_CFG_RSV0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, ME_ME_RSV1, FWME_CFG_RSV1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, ME_ME_RSV2, FWME_CFG_RSV2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, ME_ME_RSV3, FWME_CFG_RSV3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, ME_ME_RSV4, FWME_CFG_RSV4) \

#define FW_ME_CFG_BS_INTERP_TYPE_TO_DB_TYPE(meta_ptr, db_data) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_FMB_PARAM0, FWME_TCY_LV1_FMB_RESP_THL_1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_FMB_PARAM0, FWME_TCY_LV1_FMB_RESP_THL_2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_FMB_PARAM0, FWME_TCY_LV1_FMB_DS16_WEIGHT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_FMB_PARAM0, FWME_TCY_LV1_FMB_BLK_LVL_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_FMB_PARAM1, FWME_TCY_LV1_FMB_RESP_SHIFT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_FMB_PARAM1, FWME_TCY_LV1_FMB_RESP_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_FMB_PARAM1, FWME_TCY_LV1_FMB_CENSUS_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_FMB_PARAM1, FWME_TCY_LV1_FMB_CENSUS_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L0_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV1_L0_VAR2CORNER_LV1_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L0_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV1_L0_VAR2CORNER_LV2_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L0_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV1_L0_VAR2CORNER_LV3_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L0_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV1_L0_VAR2CORNER_LV4_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L0_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV1_L0_VAR2CORNER_LV5_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L0_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV1_L0_VAR2CORNER_LV6_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L0_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV1_L0_VAR2CORNER_LV7_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L0_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV1_L0_VAR2CORNER_GAIN_LOG2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L0_HARRIS_TO_CORNER_LEVEL_CTRL6, \
    FWME_TCY_LV1_L0_HARRIS2CORNER_EDGE_LV1_LV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L0_HARRIS_TO_CORNER_LEVEL_CTRL6, \
    FWME_TCY_LV1_L0_HARRIS2CORNER_EDGE_LV1_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L0_HARRIS_TO_CORNER_LEVEL_CTRL5, \
    FWME_TCY_LV1_L0_HARRIS2CORNER_EDGE_LV2_LV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L0_HARRIS_TO_CORNER_LEVEL_CTRL5, \
    FWME_TCY_LV1_L0_HARRIS2CORNER_EDGE_LV2_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L0_HARRIS_TO_CORNER_LEVEL_CTRL4, \
    FWME_TCY_LV1_L0_HARRIS2CORNER_LV1_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L0_HARRIS_TO_CORNER_LEVEL_CTRL3, \
    FWME_TCY_LV1_L0_HARRIS2CORNER_LV2_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L0_HARRIS_TO_CORNER_LEVEL_CTRL3, \
    FWME_TCY_LV1_L0_HARRIS2CORNER_LV3_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L0_HARRIS_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV1_L0_HARRIS2CORNER_LV4_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L0_HARRIS_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV1_L0_HARRIS2CORNER_LV5_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L0_HARRIS_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV1_L0_HARRIS2CORNER_LV6_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L0_HARRIS_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV1_L0_HARRIS2CORNER_LV7_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L1_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV1_L1_VAR2CORNER_LV1_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L1_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV1_L1_VAR2CORNER_LV2_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L1_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV1_L1_VAR2CORNER_LV3_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L1_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV1_L1_VAR2CORNER_LV4_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L1_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV1_L1_VAR2CORNER_LV5_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L1_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV1_L1_VAR2CORNER_LV6_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L1_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV1_L1_VAR2CORNER_LV7_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L1_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV1_L1_VAR2CORNER_GAIN_LOG2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L1_HARRIS_TO_CORNER_LEVEL_CTRL6, \
    FWME_TCY_LV1_L1_HARRIS2CORNER_EDGE_LV1_LV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L1_HARRIS_TO_CORNER_LEVEL_CTRL6, \
    FWME_TCY_LV1_L1_HARRIS2CORNER_EDGE_LV1_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L1_HARRIS_TO_CORNER_LEVEL_CTRL5, \
    FWME_TCY_LV1_L1_HARRIS2CORNER_EDGE_LV2_LV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L1_HARRIS_TO_CORNER_LEVEL_CTRL5, \
    FWME_TCY_LV1_L1_HARRIS2CORNER_EDGE_LV2_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L1_HARRIS_TO_CORNER_LEVEL_CTRL4, \
    FWME_TCY_LV1_L1_HARRIS2CORNER_LV1_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L1_HARRIS_TO_CORNER_LEVEL_CTRL3, \
    FWME_TCY_LV1_L1_HARRIS2CORNER_LV2_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L1_HARRIS_TO_CORNER_LEVEL_CTRL3, \
    FWME_TCY_LV1_L1_HARRIS2CORNER_LV3_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L1_HARRIS_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV1_L1_HARRIS2CORNER_LV4_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L1_HARRIS_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV1_L1_HARRIS2CORNER_LV5_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L1_HARRIS_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV1_L1_HARRIS2CORNER_LV6_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L1_HARRIS_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV1_L1_HARRIS2CORNER_LV7_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L0_STILL_STRIP_CTRL_1, FWME_TCY_LV1_L0_STIL_AC_SAD_STP) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L0_STILL_STRIP_CTRL_1, FWME_TCY_LV1_L0_STIL_AC_SAD_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L0_STILL_STRIP_CTRL_1, FWME_TCY_LV1_L0_STIL_SAD_STP) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L0_STILL_STRIP_CTRL_1, FWME_TCY_LV1_L0_STIL_SAD_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L0_STILL_STRIP_CTRL_2, FWME_TCY_LV1_L0_STIL_HARRIS_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L0_STILL_STRIP_CTRL_2, \
    FWME_TCY_LV1_L0_STIL_EDGE_NOISE_TOL_RATIO) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L0_STILL_STRIP_CTRL_2, \
    FWME_TCY_LV1_L0_STIL_EDGE_MAX_NOISE_TOL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L0_STILL_STRIP_CTRL_3, \
    FWME_TCY_LV1_L0_STIL_CUR_HOR_EDGE_RATIO) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L0_STILL_STRIP_CTRL_3, \
    FWME_TCY_LV1_L0_STIL_CUR_VER_EDGE_RATIO) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L1_STILL_STRIP_CTRL_1, FWME_TCY_LV1_L1_STIL_AC_SAD_STP) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L1_STILL_STRIP_CTRL_1, FWME_TCY_LV1_L1_STIL_AC_SAD_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L1_STILL_STRIP_CTRL_1, FWME_TCY_LV1_L1_STIL_SAD_STP) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L1_STILL_STRIP_CTRL_1, FWME_TCY_LV1_L1_STIL_SAD_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L1_STILL_STRIP_CTRL_2, FWME_TCY_LV1_L1_STIL_HARRIS_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L1_STILL_STRIP_CTRL_2, \
    FWME_TCY_LV1_L1_STIL_EDGE_NOISE_TOL_RATIO) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L1_STILL_STRIP_CTRL_2, \
    FWME_TCY_LV1_L1_STIL_EDGE_MAX_NOISE_TOL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L1_STILL_STRIP_CTRL_3, \
    FWME_TCY_LV1_L1_STIL_CUR_HOR_EDGE_RATIO) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV1_L1_STILL_STRIP_CTRL_3, \
    FWME_TCY_LV1_L1_STIL_CUR_VER_EDGE_RATIO) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_FMB_PARAM0, FWME_TCY_LV2_FMB_RESP_THL_1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_FMB_PARAM0, FWME_TCY_LV2_FMB_RESP_THL_2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_FMB_PARAM0, FWME_TCY_LV2_FMB_DS16_WEIGHT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_FMB_PARAM0, FWME_TCY_LV2_FMB_BLK_LVL_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_FMB_PARAM1, FWME_TCY_LV2_FMB_RESP_SHIFT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_FMB_PARAM1, FWME_TCY_LV2_FMB_RESP_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_FMB_PARAM1, FWME_TCY_LV2_FMB_CENSUS_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_FMB_PARAM1, FWME_TCY_LV2_FMB_CENSUS_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L0_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV2_L0_VAR2CORNER_LV1_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L0_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV2_L0_VAR2CORNER_LV2_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L0_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV2_L0_VAR2CORNER_LV3_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L0_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV2_L0_VAR2CORNER_LV4_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L0_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV2_L0_VAR2CORNER_LV5_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L0_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV2_L0_VAR2CORNER_LV6_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L0_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV2_L0_VAR2CORNER_LV7_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L0_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV2_L0_VAR2CORNER_GAIN_LOG2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L0_HARRIS_TO_CORNER_LEVEL_CTRL6, \
    FWME_TCY_LV2_L0_HARRIS2CORNER_EDGE_LV1_LV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L0_HARRIS_TO_CORNER_LEVEL_CTRL6, \
    FWME_TCY_LV2_L0_HARRIS2CORNER_EDGE_LV1_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L0_HARRIS_TO_CORNER_LEVEL_CTRL5, \
    FWME_TCY_LV2_L0_HARRIS2CORNER_EDGE_LV2_LV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L0_HARRIS_TO_CORNER_LEVEL_CTRL5, \
    FWME_TCY_LV2_L0_HARRIS2CORNER_EDGE_LV2_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L0_HARRIS_TO_CORNER_LEVEL_CTRL4, \
    FWME_TCY_LV2_L0_HARRIS2CORNER_LV1_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L0_HARRIS_TO_CORNER_LEVEL_CTRL3, \
    FWME_TCY_LV2_L0_HARRIS2CORNER_LV2_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L0_HARRIS_TO_CORNER_LEVEL_CTRL3, \
    FWME_TCY_LV2_L0_HARRIS2CORNER_LV3_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L0_HARRIS_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV2_L0_HARRIS2CORNER_LV4_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L0_HARRIS_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV2_L0_HARRIS2CORNER_LV5_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L0_HARRIS_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV2_L0_HARRIS2CORNER_LV6_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L0_HARRIS_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV2_L0_HARRIS2CORNER_LV7_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L1_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV2_L1_VAR2CORNER_LV1_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L1_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV2_L1_VAR2CORNER_LV2_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L1_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV2_L1_VAR2CORNER_LV3_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L1_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV2_L1_VAR2CORNER_LV4_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L1_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV2_L1_VAR2CORNER_LV5_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L1_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV2_L1_VAR2CORNER_LV6_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L1_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV2_L1_VAR2CORNER_LV7_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L1_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV2_L1_VAR2CORNER_GAIN_LOG2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L1_HARRIS_TO_CORNER_LEVEL_CTRL6, \
    FWME_TCY_LV2_L1_HARRIS2CORNER_EDGE_LV1_LV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L1_HARRIS_TO_CORNER_LEVEL_CTRL6, \
    FWME_TCY_LV2_L1_HARRIS2CORNER_EDGE_LV1_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L1_HARRIS_TO_CORNER_LEVEL_CTRL5, \
    FWME_TCY_LV2_L1_HARRIS2CORNER_EDGE_LV2_LV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L1_HARRIS_TO_CORNER_LEVEL_CTRL5, \
    FWME_TCY_LV2_L1_HARRIS2CORNER_EDGE_LV2_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L1_HARRIS_TO_CORNER_LEVEL_CTRL4, \
    FWME_TCY_LV2_L1_HARRIS2CORNER_LV1_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L1_HARRIS_TO_CORNER_LEVEL_CTRL3, \
    FWME_TCY_LV2_L1_HARRIS2CORNER_LV2_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L1_HARRIS_TO_CORNER_LEVEL_CTRL3, \
    FWME_TCY_LV2_L1_HARRIS2CORNER_LV3_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L1_HARRIS_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV2_L1_HARRIS2CORNER_LV4_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L1_HARRIS_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV2_L1_HARRIS2CORNER_LV5_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L1_HARRIS_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV2_L1_HARRIS2CORNER_LV6_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L1_HARRIS_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV2_L1_HARRIS2CORNER_LV7_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L0_STILL_STRIP_CTRL_1, FWME_TCY_LV2_L0_STIL_AC_SAD_STP) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L0_STILL_STRIP_CTRL_1, FWME_TCY_LV2_L0_STIL_AC_SAD_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L0_STILL_STRIP_CTRL_1, FWME_TCY_LV2_L0_STIL_SAD_STP) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L0_STILL_STRIP_CTRL_1, FWME_TCY_LV2_L0_STIL_SAD_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L0_STILL_STRIP_CTRL_2, FWME_TCY_LV2_L0_STIL_HARRIS_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L0_STILL_STRIP_CTRL_2, \
    FWME_TCY_LV2_L0_STIL_EDGE_NOISE_TOL_RATIO) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L0_STILL_STRIP_CTRL_2, \
    FWME_TCY_LV2_L0_STIL_EDGE_MAX_NOISE_TOL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L0_STILL_STRIP_CTRL_3, \
    FWME_TCY_LV2_L0_STIL_CUR_HOR_EDGE_RATIO) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L0_STILL_STRIP_CTRL_3, \
    FWME_TCY_LV2_L0_STIL_CUR_VER_EDGE_RATIO) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L1_STILL_STRIP_CTRL_1, FWME_TCY_LV2_L1_STIL_AC_SAD_STP) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L1_STILL_STRIP_CTRL_1, FWME_TCY_LV2_L1_STIL_AC_SAD_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L1_STILL_STRIP_CTRL_1, FWME_TCY_LV2_L1_STIL_SAD_STP) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L1_STILL_STRIP_CTRL_1, FWME_TCY_LV2_L1_STIL_SAD_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L1_STILL_STRIP_CTRL_2, FWME_TCY_LV2_L1_STIL_HARRIS_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L1_STILL_STRIP_CTRL_2, \
    FWME_TCY_LV2_L1_STIL_EDGE_NOISE_TOL_RATIO) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L1_STILL_STRIP_CTRL_2, \
    FWME_TCY_LV2_L1_STIL_EDGE_MAX_NOISE_TOL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L1_STILL_STRIP_CTRL_3, \
    FWME_TCY_LV2_L1_STIL_CUR_HOR_EDGE_RATIO) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV2_L1_STILL_STRIP_CTRL_3, \
    FWME_TCY_LV2_L1_STIL_CUR_VER_EDGE_RATIO) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_FMB_PARAM0, FWME_TCY_LV3_FMB_RESP_THL_1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_FMB_PARAM0, FWME_TCY_LV3_FMB_RESP_THL_2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_FMB_PARAM0, FWME_TCY_LV3_FMB_DS16_WEIGHT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_FMB_PARAM0, FWME_TCY_LV3_FMB_BLK_LVL_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_FMB_PARAM1, FWME_TCY_LV3_FMB_RESP_SHIFT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_FMB_PARAM1, FWME_TCY_LV3_FMB_RESP_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_FMB_PARAM1, FWME_TCY_LV3_FMB_CENSUS_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_FMB_PARAM1, FWME_TCY_LV3_FMB_CENSUS_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L0_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV3_L0_VAR2CORNER_LV1_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L0_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV3_L0_VAR2CORNER_LV2_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L0_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV3_L0_VAR2CORNER_LV3_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L0_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV3_L0_VAR2CORNER_LV4_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L0_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV3_L0_VAR2CORNER_LV5_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L0_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV3_L0_VAR2CORNER_LV6_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L0_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV3_L0_VAR2CORNER_LV7_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L0_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV3_L0_VAR2CORNER_GAIN_LOG2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L0_HARRIS_TO_CORNER_LEVEL_CTRL6, \
    FWME_TCY_LV3_L0_HARRIS2CORNER_EDGE_LV1_LV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L0_HARRIS_TO_CORNER_LEVEL_CTRL6, \
    FWME_TCY_LV3_L0_HARRIS2CORNER_EDGE_LV1_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L0_HARRIS_TO_CORNER_LEVEL_CTRL5, \
    FWME_TCY_LV3_L0_HARRIS2CORNER_EDGE_LV2_LV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L0_HARRIS_TO_CORNER_LEVEL_CTRL5, \
    FWME_TCY_LV3_L0_HARRIS2CORNER_EDGE_LV2_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L0_HARRIS_TO_CORNER_LEVEL_CTRL4, \
    FWME_TCY_LV3_L0_HARRIS2CORNER_LV1_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L0_HARRIS_TO_CORNER_LEVEL_CTRL3, \
    FWME_TCY_LV3_L0_HARRIS2CORNER_LV2_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L0_HARRIS_TO_CORNER_LEVEL_CTRL3, \
    FWME_TCY_LV3_L0_HARRIS2CORNER_LV3_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L0_HARRIS_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV3_L0_HARRIS2CORNER_LV4_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L0_HARRIS_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV3_L0_HARRIS2CORNER_LV5_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L0_HARRIS_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV3_L0_HARRIS2CORNER_LV6_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L0_HARRIS_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV3_L0_HARRIS2CORNER_LV7_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L1_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV3_L1_VAR2CORNER_LV1_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L1_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV3_L1_VAR2CORNER_LV2_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L1_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV3_L1_VAR2CORNER_LV3_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L1_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV3_L1_VAR2CORNER_LV4_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L1_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV3_L1_VAR2CORNER_LV5_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L1_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV3_L1_VAR2CORNER_LV6_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L1_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV3_L1_VAR2CORNER_LV7_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L1_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV3_L1_VAR2CORNER_GAIN_LOG2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L1_HARRIS_TO_CORNER_LEVEL_CTRL6, \
    FWME_TCY_LV3_L1_HARRIS2CORNER_EDGE_LV1_LV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L1_HARRIS_TO_CORNER_LEVEL_CTRL6, \
    FWME_TCY_LV3_L1_HARRIS2CORNER_EDGE_LV1_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L1_HARRIS_TO_CORNER_LEVEL_CTRL5, \
    FWME_TCY_LV3_L1_HARRIS2CORNER_EDGE_LV2_LV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L1_HARRIS_TO_CORNER_LEVEL_CTRL5, \
    FWME_TCY_LV3_L1_HARRIS2CORNER_EDGE_LV2_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L1_HARRIS_TO_CORNER_LEVEL_CTRL4, \
    FWME_TCY_LV3_L1_HARRIS2CORNER_LV1_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L1_HARRIS_TO_CORNER_LEVEL_CTRL3, \
    FWME_TCY_LV3_L1_HARRIS2CORNER_LV2_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L1_HARRIS_TO_CORNER_LEVEL_CTRL3, \
    FWME_TCY_LV3_L1_HARRIS2CORNER_LV3_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L1_HARRIS_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV3_L1_HARRIS2CORNER_LV4_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L1_HARRIS_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV3_L1_HARRIS2CORNER_LV5_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L1_HARRIS_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV3_L1_HARRIS2CORNER_LV6_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L1_HARRIS_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV3_L1_HARRIS2CORNER_LV7_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L0_STILL_STRIP_CTRL_1, FWME_TCY_LV3_L0_STIL_AC_SAD_STP) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L0_STILL_STRIP_CTRL_1, FWME_TCY_LV3_L0_STIL_AC_SAD_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L0_STILL_STRIP_CTRL_1, FWME_TCY_LV3_L0_STIL_SAD_STP) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L0_STILL_STRIP_CTRL_1, FWME_TCY_LV3_L0_STIL_SAD_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L0_STILL_STRIP_CTRL_2, FWME_TCY_LV3_L0_STIL_HARRIS_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L0_STILL_STRIP_CTRL_2, \
    FWME_TCY_LV3_L0_STIL_EDGE_NOISE_TOL_RATIO) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L0_STILL_STRIP_CTRL_2, \
    FWME_TCY_LV3_L0_STIL_EDGE_MAX_NOISE_TOL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L0_STILL_STRIP_CTRL_3, \
    FWME_TCY_LV3_L0_STIL_CUR_HOR_EDGE_RATIO) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L0_STILL_STRIP_CTRL_3, \
    FWME_TCY_LV3_L0_STIL_CUR_VER_EDGE_RATIO) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L1_STILL_STRIP_CTRL_1, FWME_TCY_LV3_L1_STIL_AC_SAD_STP) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L1_STILL_STRIP_CTRL_1, FWME_TCY_LV3_L1_STIL_AC_SAD_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L1_STILL_STRIP_CTRL_1, FWME_TCY_LV3_L1_STIL_SAD_STP) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L1_STILL_STRIP_CTRL_1, FWME_TCY_LV3_L1_STIL_SAD_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L1_STILL_STRIP_CTRL_2, FWME_TCY_LV3_L1_STIL_HARRIS_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L1_STILL_STRIP_CTRL_2, \
    FWME_TCY_LV3_L1_STIL_EDGE_NOISE_TOL_RATIO) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L1_STILL_STRIP_CTRL_2, \
    FWME_TCY_LV3_L1_STIL_EDGE_MAX_NOISE_TOL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L1_STILL_STRIP_CTRL_3, \
    FWME_TCY_LV3_L1_STIL_CUR_HOR_EDGE_RATIO) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV3_L1_STILL_STRIP_CTRL_3, \
    FWME_TCY_LV3_L1_STIL_CUR_VER_EDGE_RATIO) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_FMB_PARAM0, FWME_TCY_LV4_FMB_RESP_THL_1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_FMB_PARAM0, FWME_TCY_LV4_FMB_RESP_THL_2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_FMB_PARAM0, FWME_TCY_LV4_FMB_DS16_WEIGHT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_FMB_PARAM0, FWME_TCY_LV4_FMB_BLK_LVL_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_FMB_PARAM1, FWME_TCY_LV4_FMB_RESP_SHIFT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_FMB_PARAM1, FWME_TCY_LV4_FMB_RESP_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_FMB_PARAM1, FWME_TCY_LV4_FMB_CENSUS_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_FMB_PARAM1, FWME_TCY_LV4_FMB_CENSUS_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L0_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV4_L0_VAR2CORNER_LV1_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L0_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV4_L0_VAR2CORNER_LV2_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L0_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV4_L0_VAR2CORNER_LV3_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L0_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV4_L0_VAR2CORNER_LV4_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L0_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV4_L0_VAR2CORNER_LV5_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L0_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV4_L0_VAR2CORNER_LV6_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L0_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV4_L0_VAR2CORNER_LV7_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L0_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV4_L0_VAR2CORNER_GAIN_LOG2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L0_HARRIS_TO_CORNER_LEVEL_CTRL6, \
    FWME_TCY_LV4_L0_HARRIS2CORNER_EDGE_LV1_LV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L0_HARRIS_TO_CORNER_LEVEL_CTRL6, \
    FWME_TCY_LV4_L0_HARRIS2CORNER_EDGE_LV1_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L0_HARRIS_TO_CORNER_LEVEL_CTRL5, \
    FWME_TCY_LV4_L0_HARRIS2CORNER_EDGE_LV2_LV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L0_HARRIS_TO_CORNER_LEVEL_CTRL5, \
    FWME_TCY_LV4_L0_HARRIS2CORNER_EDGE_LV2_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L0_HARRIS_TO_CORNER_LEVEL_CTRL4, \
    FWME_TCY_LV4_L0_HARRIS2CORNER_LV1_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L0_HARRIS_TO_CORNER_LEVEL_CTRL3, \
    FWME_TCY_LV4_L0_HARRIS2CORNER_LV2_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L0_HARRIS_TO_CORNER_LEVEL_CTRL3, \
    FWME_TCY_LV4_L0_HARRIS2CORNER_LV3_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L0_HARRIS_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV4_L0_HARRIS2CORNER_LV4_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L0_HARRIS_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV4_L0_HARRIS2CORNER_LV5_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L0_HARRIS_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV4_L0_HARRIS2CORNER_LV6_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L0_HARRIS_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV4_L0_HARRIS2CORNER_LV7_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L1_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV4_L1_VAR2CORNER_LV1_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L1_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV4_L1_VAR2CORNER_LV2_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L1_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV4_L1_VAR2CORNER_LV3_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L1_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV4_L1_VAR2CORNER_LV4_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L1_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV4_L1_VAR2CORNER_LV5_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L1_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV4_L1_VAR2CORNER_LV6_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L1_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV4_L1_VAR2CORNER_LV7_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L1_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV4_L1_VAR2CORNER_GAIN_LOG2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L1_HARRIS_TO_CORNER_LEVEL_CTRL6, \
    FWME_TCY_LV4_L1_HARRIS2CORNER_EDGE_LV1_LV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L1_HARRIS_TO_CORNER_LEVEL_CTRL6, \
    FWME_TCY_LV4_L1_HARRIS2CORNER_EDGE_LV1_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L1_HARRIS_TO_CORNER_LEVEL_CTRL5, \
    FWME_TCY_LV4_L1_HARRIS2CORNER_EDGE_LV2_LV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L1_HARRIS_TO_CORNER_LEVEL_CTRL5, \
    FWME_TCY_LV4_L1_HARRIS2CORNER_EDGE_LV2_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L1_HARRIS_TO_CORNER_LEVEL_CTRL4, \
    FWME_TCY_LV4_L1_HARRIS2CORNER_LV1_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L1_HARRIS_TO_CORNER_LEVEL_CTRL3, \
    FWME_TCY_LV4_L1_HARRIS2CORNER_LV2_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L1_HARRIS_TO_CORNER_LEVEL_CTRL3, \
    FWME_TCY_LV4_L1_HARRIS2CORNER_LV3_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L1_HARRIS_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV4_L1_HARRIS2CORNER_LV4_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L1_HARRIS_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV4_L1_HARRIS2CORNER_LV5_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L1_HARRIS_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV4_L1_HARRIS2CORNER_LV6_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L1_HARRIS_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV4_L1_HARRIS2CORNER_LV7_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L0_STILL_STRIP_CTRL_1, FWME_TCY_LV4_L0_STIL_AC_SAD_STP) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L0_STILL_STRIP_CTRL_1, FWME_TCY_LV4_L0_STIL_AC_SAD_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L0_STILL_STRIP_CTRL_1, FWME_TCY_LV4_L0_STIL_SAD_STP) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L0_STILL_STRIP_CTRL_1, FWME_TCY_LV4_L0_STIL_SAD_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L0_STILL_STRIP_CTRL_2, FWME_TCY_LV4_L0_STIL_HARRIS_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L0_STILL_STRIP_CTRL_2, \
    FWME_TCY_LV4_L0_STIL_EDGE_NOISE_TOL_RATIO) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L0_STILL_STRIP_CTRL_2, \
    FWME_TCY_LV4_L0_STIL_EDGE_MAX_NOISE_TOL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L0_STILL_STRIP_CTRL_3, \
    FWME_TCY_LV4_L0_STIL_CUR_HOR_EDGE_RATIO) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L0_STILL_STRIP_CTRL_3, \
    FWME_TCY_LV4_L0_STIL_CUR_VER_EDGE_RATIO) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L1_STILL_STRIP_CTRL_1, FWME_TCY_LV4_L1_STIL_AC_SAD_STP) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L1_STILL_STRIP_CTRL_1, FWME_TCY_LV4_L1_STIL_AC_SAD_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L1_STILL_STRIP_CTRL_1, FWME_TCY_LV4_L1_STIL_SAD_STP) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L1_STILL_STRIP_CTRL_1, FWME_TCY_LV4_L1_STIL_SAD_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L1_STILL_STRIP_CTRL_2, FWME_TCY_LV4_L1_STIL_HARRIS_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L1_STILL_STRIP_CTRL_2, \
    FWME_TCY_LV4_L1_STIL_EDGE_NOISE_TOL_RATIO) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L1_STILL_STRIP_CTRL_2, \
    FWME_TCY_LV4_L1_STIL_EDGE_MAX_NOISE_TOL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L1_STILL_STRIP_CTRL_3, \
    FWME_TCY_LV4_L1_STIL_CUR_HOR_EDGE_RATIO) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV4_L1_STILL_STRIP_CTRL_3, \
    FWME_TCY_LV4_L1_STIL_CUR_VER_EDGE_RATIO) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_FMB_PARAM0, FWME_TCY_LV5_FMB_RESP_THL_1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_FMB_PARAM0, FWME_TCY_LV5_FMB_RESP_THL_2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_FMB_PARAM0, FWME_TCY_LV5_FMB_DS16_WEIGHT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_FMB_PARAM0, FWME_TCY_LV5_FMB_BLK_LVL_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_FMB_PARAM1, FWME_TCY_LV5_FMB_RESP_SHIFT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_FMB_PARAM1, FWME_TCY_LV5_FMB_RESP_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_FMB_PARAM1, FWME_TCY_LV5_FMB_CENSUS_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_FMB_PARAM1, FWME_TCY_LV5_FMB_CENSUS_OFST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L0_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV5_L0_VAR2CORNER_LV1_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L0_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV5_L0_VAR2CORNER_LV2_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L0_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV5_L0_VAR2CORNER_LV3_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L0_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV5_L0_VAR2CORNER_LV4_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L0_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV5_L0_VAR2CORNER_LV5_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L0_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV5_L0_VAR2CORNER_LV6_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L0_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV5_L0_VAR2CORNER_LV7_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L0_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV5_L0_VAR2CORNER_GAIN_LOG2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L0_HARRIS_TO_CORNER_LEVEL_CTRL6, \
    FWME_TCY_LV5_L0_HARRIS2CORNER_EDGE_LV1_LV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L0_HARRIS_TO_CORNER_LEVEL_CTRL6, \
    FWME_TCY_LV5_L0_HARRIS2CORNER_EDGE_LV1_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L0_HARRIS_TO_CORNER_LEVEL_CTRL5, \
    FWME_TCY_LV5_L0_HARRIS2CORNER_EDGE_LV2_LV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L0_HARRIS_TO_CORNER_LEVEL_CTRL5, \
    FWME_TCY_LV5_L0_HARRIS2CORNER_EDGE_LV2_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L0_HARRIS_TO_CORNER_LEVEL_CTRL4, \
    FWME_TCY_LV5_L0_HARRIS2CORNER_LV1_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L0_HARRIS_TO_CORNER_LEVEL_CTRL3, \
    FWME_TCY_LV5_L0_HARRIS2CORNER_LV2_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L0_HARRIS_TO_CORNER_LEVEL_CTRL3, \
    FWME_TCY_LV5_L0_HARRIS2CORNER_LV3_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L0_HARRIS_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV5_L0_HARRIS2CORNER_LV4_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L0_HARRIS_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV5_L0_HARRIS2CORNER_LV5_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L0_HARRIS_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV5_L0_HARRIS2CORNER_LV6_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L0_HARRIS_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV5_L0_HARRIS2CORNER_LV7_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L1_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV5_L1_VAR2CORNER_LV1_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L1_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV5_L1_VAR2CORNER_LV2_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L1_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV5_L1_VAR2CORNER_LV3_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L1_VAR_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV5_L1_VAR2CORNER_LV4_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L1_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV5_L1_VAR2CORNER_LV5_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L1_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV5_L1_VAR2CORNER_LV6_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L1_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV5_L1_VAR2CORNER_LV7_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L1_VAR_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV5_L1_VAR2CORNER_GAIN_LOG2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L1_HARRIS_TO_CORNER_LEVEL_CTRL6, \
    FWME_TCY_LV5_L1_HARRIS2CORNER_EDGE_LV1_LV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L1_HARRIS_TO_CORNER_LEVEL_CTRL6, \
    FWME_TCY_LV5_L1_HARRIS2CORNER_EDGE_LV1_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L1_HARRIS_TO_CORNER_LEVEL_CTRL5, \
    FWME_TCY_LV5_L1_HARRIS2CORNER_EDGE_LV2_LV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L1_HARRIS_TO_CORNER_LEVEL_CTRL5, \
    FWME_TCY_LV5_L1_HARRIS2CORNER_EDGE_LV2_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L1_HARRIS_TO_CORNER_LEVEL_CTRL4, \
    FWME_TCY_LV5_L1_HARRIS2CORNER_LV1_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L1_HARRIS_TO_CORNER_LEVEL_CTRL3, \
    FWME_TCY_LV5_L1_HARRIS2CORNER_LV2_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L1_HARRIS_TO_CORNER_LEVEL_CTRL3, \
    FWME_TCY_LV5_L1_HARRIS2CORNER_LV3_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L1_HARRIS_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV5_L1_HARRIS2CORNER_LV4_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L1_HARRIS_TO_CORNER_LEVEL_CTRL2, \
    FWME_TCY_LV5_L1_HARRIS2CORNER_LV5_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L1_HARRIS_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV5_L1_HARRIS2CORNER_LV6_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L1_HARRIS_TO_CORNER_LEVEL_CTRL1, \
    FWME_TCY_LV5_L1_HARRIS2CORNER_LV7_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L0_STILL_STRIP_CTRL_1, FWME_TCY_LV5_L0_STIL_AC_SAD_STP) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L0_STILL_STRIP_CTRL_1, FWME_TCY_LV5_L0_STIL_AC_SAD_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L0_STILL_STRIP_CTRL_1, FWME_TCY_LV5_L0_STIL_SAD_STP) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L0_STILL_STRIP_CTRL_1, FWME_TCY_LV5_L0_STIL_SAD_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L0_STILL_STRIP_CTRL_2, FWME_TCY_LV5_L0_STIL_HARRIS_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L0_STILL_STRIP_CTRL_2, \
    FWME_TCY_LV5_L0_STIL_EDGE_NOISE_TOL_RATIO) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L0_STILL_STRIP_CTRL_2, \
    FWME_TCY_LV5_L0_STIL_EDGE_MAX_NOISE_TOL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L0_STILL_STRIP_CTRL_3, \
    FWME_TCY_LV5_L0_STIL_CUR_HOR_EDGE_RATIO) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L0_STILL_STRIP_CTRL_3, \
    FWME_TCY_LV5_L0_STIL_CUR_VER_EDGE_RATIO) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L1_STILL_STRIP_CTRL_1, FWME_TCY_LV5_L1_STIL_AC_SAD_STP) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L1_STILL_STRIP_CTRL_1, FWME_TCY_LV5_L1_STIL_AC_SAD_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L1_STILL_STRIP_CTRL_1, FWME_TCY_LV5_L1_STIL_SAD_STP) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L1_STILL_STRIP_CTRL_1, FWME_TCY_LV5_L1_STIL_SAD_THL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L1_STILL_STRIP_CTRL_2, FWME_TCY_LV5_L1_STIL_HARRIS_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L1_STILL_STRIP_CTRL_2, \
    FWME_TCY_LV5_L1_STIL_EDGE_NOISE_TOL_RATIO) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L1_STILL_STRIP_CTRL_2, \
    FWME_TCY_LV5_L1_STIL_EDGE_MAX_NOISE_TOL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L1_STILL_STRIP_CTRL_3, \
    FWME_TCY_LV5_L1_STIL_CUR_HOR_EDGE_RATIO) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_TCY_LV5_L1_STILL_STRIP_CTRL_3, \
    FWME_TCY_LV5_L1_STIL_CUR_VER_EDGE_RATIO) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_LUMA_CMPS_CTRL, FWME_LUMA_CMPS_FUNC) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_LUMA_CMPS_CTRL, FWME_LUMA_CMPS_COR_QUARTER) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_LUMA_CMPS_CTRL, FWME_LUMA_CMPS_WT_BIN_TH1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_LUMA_CMPS_CTRL, FWME_LUMA_CMPS_WT_BIN_TH2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_CURR_BLK_CTRL_1, FWME_MV_SORT_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_CURR_BLK_CTRL_1, FWME_MV_CAND_NUM_UP) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_CURR_BLK_CTRL_1, FWME_MV_MED_NZBLK_SEL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_CURR_BLK_CTRL_1, FWME_SAD2MVP_ANTINOISE_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_CURR_BLK_CTRL_2, FWME_HARRIS_CORN_FORCE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_CURR_BLK_CTRL_2, FWME_FORCE_HARRIS_RESP_VALUE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_CURR_BLK_CTRL_3, FWME_VARIANCE_FORCE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_CURR_BLK_CTRL_3, FWME_FORCE_VARIANCE_VALUE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_CURR_BLK_CTRL_4, FWME_CORNER_LEVEL_FORCE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_CURR_BLK_CTRL_4, FWME_FORCE_CORNER_LEVEL_VALUE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_CURR_BLK_CTRL_4, FWME_STILL_REGION_FORCE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_CURR_BLK_CTRL_4, FWME_FORCE_STILRGN_FCTR_VALUE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_CURR_BLK_COST_CTRL_1, FWME_COST_APL_THL_APPLY) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_CURR_BLK_COST_CTRL_1, FWME_COST_APL_STP_APPLY) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_CURR_BLK_COST_CTRL_1, FWME_COST_APL_THL_NAPPLY) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_CURR_BLK_COST_CTRL_1, FWME_COST_APL_STP_NAPPLY) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_CURR_BLK_COST_CTRL_2, FWME_COST_APL_APPLY_WT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_CURR_BLK_COST_CTRL_2, FWME_SAD_BLENDING_FORCE_MODE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_CURR_BLK_COST_CTRL_2, FWME_SAD_BLENDING_FORCE_WT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_RAND_HORZ_LUT_1, FWME_L0_RNDTBL_H1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_RAND_HORZ_LUT_1, FWME_L0_RNDTBL_H2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_RAND_HORZ_LUT_1, FWME_L0_RNDTBL_H3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_RAND_HORZ_LUT_1, FWME_L0_RNDTBL_H4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_RAND_HORZ_LUT_2, FWME_L0_RNDTBL_H5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_RAND_VERT_LUT_1, FWME_L0_RNDTBL_V1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_RAND_VERT_LUT_1, FWME_L0_RNDTBL_V2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_RAND_VERT_LUT_1, FWME_L0_RNDTBL_V3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_RAND_VERT_LUT_1, FWME_L0_RNDTBL_V4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_RAND_VERT_LUT_2, FWME_L0_RNDTBL_V5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_PREPARE_MV_CTRL, FWME_L0_MV_AVGCAND_DIFF_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_PREPARE_MV_CTRL, FWME_L0_MV_RAND_X_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L0_PREPARE_MV_CTRL, FWME_L0_MV_RAND_Y_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_RAND_HORZ_LUT_1, FWME_L1_RNDTBL_H1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_RAND_HORZ_LUT_1, FWME_L1_RNDTBL_H2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_RAND_HORZ_LUT_1, FWME_L1_RNDTBL_H3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_RAND_HORZ_LUT_1, FWME_L1_RNDTBL_H4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_RAND_HORZ_LUT_2, FWME_L1_RNDTBL_H5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_RAND_VERT_LUT_1, FWME_L1_RNDTBL_V1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_RAND_VERT_LUT_1, FWME_L1_RNDTBL_V2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_RAND_VERT_LUT_1, FWME_L1_RNDTBL_V3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_RAND_VERT_LUT_1, FWME_L1_RNDTBL_V4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_L1_RAND_VERT_LUT_2, FWME_L1_RNDTBL_V5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_FRM_STAT_CTRL, FWME_L0_SAD_SUM_DENOISE_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_FRM_STAT_CTRL, FWME_L0_AC_SAD_SUM_DENOISE_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_FRM_STAT_CTRL, FWME_L1_SAD_SUM_DENOISE_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_FRM_STAT_CTRL, FWME_L1_AC_SAD_SUM_DENOISE_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_GMM_PARAM0_NORMAL, FWME_GMM_NORMAL_TRANSLATION_BLEND_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_GMM_PARAM0_NORMAL, FWME_GMM_NORMAL_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_GMM_PARAM1_NORMAL, FWME_GMM_NORMAL_TRANSLATION_MVX) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_GMM_PARAM1_NORMAL, FWME_GMM_NORMAL_TRANSLATION_MVY) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_GMM_PARAM2_NORMAL, FWME_GMM_NORMAL_TRANSLATION_BLEND_WEIGHT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_GMM_PARAM2_NORMAL, FWME_GMM_NORMAL_BLENDING_WEIGHT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_MV_NORMAL, FWME_CONF_NORMAL_MV_MAX) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_MV_NORMAL, FWME_CONF_NORMAL_MV_BLK_EDGE_MAX) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_MV_NORMAL, FWME_CONF_NORMAL_MV_FIL_MAX) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_MV_NORMAL, FWME_CONF_NORMAL_SAD_MAX) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_GMM_PARAM0_FORCE0, FWME_GMM_FORCE0_TRANSLATION_BLEND_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_GMM_PARAM0_FORCE0, FWME_GMM_FORCE0_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_GMM_PARAM1_FORCE0, FWME_GMM_FORCE0_TRANSLATION_MVX) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_GMM_PARAM1_FORCE0, FWME_GMM_FORCE0_TRANSLATION_MVY) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_GMM_PARAM2_FORCE0, FWME_GMM_FORCE0_TRANSLATION_BLEND_WEIGHT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_GMM_PARAM2_FORCE0, FWME_GMM_FORCE0_BLENDING_WEIGHT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_MV_FORCE0, FWME_CONF_FORCE0_MV_MAX) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_MV_FORCE0, FWME_CONF_FORCE0_MV_BLK_EDGE_MAX) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_MV_FORCE0, FWME_CONF_FORCE0_MV_FIL_MAX) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_MV_FORCE0, FWME_CONF_FORCE0_SAD_MAX) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_GMM_PARAM0_MMGMV, FWME_GMM_MMGMV_TRANSLATION_BLEND_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_GMM_PARAM0_MMGMV, FWME_GMM_MMGMV_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_GMM_PARAM1_MMGMV, FWME_GMM_MMGMV_TRANSLATION_MVX) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_GMM_PARAM1_MMGMV, FWME_GMM_MMGMV_TRANSLATION_MVY) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_GMM_PARAM2_MMGMV, FWME_GMM_MMGMV_TRANSLATION_BLEND_WEIGHT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_GMM_PARAM2_MMGMV, FWME_GMM_MMGMV_BLENDING_WEIGHT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_MV_MMGMV, FWME_CONF_MMGMV_MV_MAX) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_MV_MMGMV, FWME_CONF_MMGMV_MV_BLK_EDGE_MAX) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_MV_MMGMV, FWME_CONF_MMGMV_MV_FIL_MAX) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_MV_MMGMV, FWME_CONF_MMGMV_SAD_MAX) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_BWP_CTRL, FWME_CACHE_PROTECTION_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_BWP_CTRL, FWME_CACHE_PROTECTION_TMP_SMT_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_BWP_CTRL, FWME_CACHE_PROTECTION_CONF_REFINE_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_BWP_CTRL, FWME_CACHE_PROTECTION_FB_MODE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_BWA_COST, FWME_MVS_CACHE_COST_L0_THD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_BWA_COST, FWME_MVS_CACHE_COST_L1_THD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_ME_BWA_COST, FWME_MVP_CACHE_COST_THD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_MV_FIL, FWME_CONF_MV_FIL_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    ME_CONF_MV_FIL, FWME_CONF_MV_FIL_STEP) \

#define FW_MM_INTERP_TYPE_TO_DB_TYPE(meta_ptr, db_data) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ME_MM_CTRL, FW_ME_MM_GYRO_MV_TO_HMGF_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ME_MM_CTRL, FW_ME_MM_INL_VAR_NONCONF_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ME_MM_CTRL, FW_ME_MM_GYRO_MODE_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ME_MM_FMB, FW_ME_MM_FMB_BLK_LVL_THD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ME_MM_OUTLIER_RM, FW_ME_MM_OR_ROUGH_MV_DIFF_X0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ME_MM_OUTLIER_RM, FW_ME_MM_OR_ROUGH_MV_DIFF_Y0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ME_MM_OUTLIER_RM, FW_ME_MM_OR_ROUGH_MV_DIFF_X1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ME_MM_OUTLIER_RM, FW_ME_MM_OR_ROUGH_MV_DIFF_Y1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ME_MM_OUTLIER_RM, FW_ME_MM_OR_ROUGH_MV_DIFF_X2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ME_MM_OUTLIER_RM2, FW_ME_MM_OR_ROUGH_MV_DIFF_Y2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ME_MM_OUTLIER_RM2, FW_ME_MM_OR_MEAN_MV_VAR_MULTI) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ME_MM_RANSAC, FW_ME_MM_RANSAC_ITER_MAX) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ME_MM_RANSAC, FW_ME_MM_RANSAC_ITER_MIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ME_MM_RANSAC, FW_ME_MM_RANSAC_STOP_INL_RTO_THD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ME_MM_HMGF_INL_THD, FW_ME_MM_STILL_HMGF_INL_THD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ME_MM_HMGF_INL_THD, FW_ME_MM_RANSAC_HMGF_INL_THD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ME_MM_HMGF_INL_THD, FW_ME_MM_REPEC_HMGF_INL_THD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ME_MM_GLB_CONF1, FW_ME_MM_CONF_INLIER_CNT_LX0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ME_MM_GLB_CONF1, FW_ME_MM_CONF_INLIER_CNT_LX1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ME_MM_GLB_CONF2, FW_ME_MM_CONF_INLIER_CNT_HX0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ME_MM_GLB_CONF2, FW_ME_MM_CONF_INLIER_CNT_HX1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ME_MM_GLB_CONF3, FW_ME_MM_CONF_INLIER_RTO_LX0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ME_MM_GLB_CONF3, FW_ME_MM_CONF_INLIER_RTO_LX1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ME_MM_GLB_CONF4, FW_ME_MM_CONF_INLIER_RTO_HX0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ME_MM_GLB_CONF4, FW_ME_MM_CONF_INLIER_RTO_HX1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ME_MM_INL_VAR, FW_ME_MM_INL_VAR_X0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ME_MM_INL_VAR, FW_ME_MM_INL_VAR_X1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ME_MM_GYRO_THD, FW_ME_MM_GYRO_STILL_THD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ME_MM_GYRO_THD, FW_ME_MM_GYRO_MATCH_CLUSTER_THD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_ME_MM_RSV0, FW_ME_MM_RSV0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_ME_MM_RSV1, FW_ME_MM_RSV1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ME_MM_EIS, FW_ME_MM_EIS_STILL_THD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ME_MM_EIS, FW_ME_MM_EIS_MATCH_CLUSTER_THD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ME_MM_EIS, FW_ME_MM_EIS_MV_TO_HMGF_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_ME_MM_EIS, FW_ME_MM_EIS_MODE_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ME_MM_ZOOM_DETECT, FW_ME_MM_ZOOM_DETECT_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ME_MM_GYROMODE, FW_ME_MM_GYROMODE_GLOBAL_CONF) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ME_MM_GYROMODE, FW_ME_MM_GYROMODE_USE_ALL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_ME_MM_GYROMODE, FW_ME_MM_GYROMODE_MAX_RGN_CONF) \

#define SNR_INTERP_TYPE_TO_DB_TYPE(meta_ptr, db_data) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CON1, SNR_TBL_PRC) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CON1, SNR_TABLE_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CON1, SNR_TBL_BASE_STD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CON1, SNR_Y_PFLT_IDX) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CON1, SNR_SLK_LINK) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CON1, SNR_TNR_LINK) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CON1, SNR_Y_L3_OFF) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CON1, SNR_C_FLT_IDX) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CON1, SNR_Y_FLT3_IDX) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CON1, SNR_Y_FLT2_IDX) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CON1, SNR_Y_FLT1_IDX) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CON1, SNR_ENY) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CON1, SNR_ENC) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_SM_EDGE, SNR_Y_SM_EDGE_STR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_SM_EDGE, SNR_Y_SM_EDGE_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_SM_EDGE, SNR_Y_SM_EDGE_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_SM_EDGE, SNR_C_SM_EDGE_STR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_SM_EDGE, SNR_C_SM_EDGE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_SM_EDGE, SNR_Y_SM_EDGE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_YNLM, SNR_Y_NLM_EDGE_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_YNLM, SNR_Y_NLM_EDGE_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_YNLM, SNR_Y_NLM_ACT_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_YNLM, SNR_Y_NLM_ACT_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_YIMP, SNR_Y_IM_DECT_LV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_YIMP, SNR_Y_IM_ACT_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_YIMP, SNR_Y_IM_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_YAD2, SNR_Y_SLOPE_H_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_YAD2, SNR_Y_SLOPE_V_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_YAD2, SNR_Y_VERT_SIGMA) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_YAD2, SNR_Y_SLOPE_MODE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_YAD2, SNR_Y_VERT_ACT_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_YAD1, SNR_CEN_GAIN_HI_TH_LPF) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_YAD1, SNR_CEN_GAIN_LO_TH_LPF) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_YAD1, SNR_CEN_GAIN_HI_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_YAD1, SNR_CEN_GAIN_LO_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_IPC_VAR, SNR_IPC_VAR_TH0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_IPC_VAR, SNR_IPC_VAR_TH1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_IPC_VAR, SNR_IPC_VAR_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_IPC_EDGE, SNR_IPC_EDGE_TH0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_IPC_EDGE, SNR_IPC_EDGE_TH1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_IPC_EDGE, SNR_IPC_EDGE_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_Y4LUT2, SNR_Y_CPX8) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_Y4LUT2, SNR_Y_CPX7) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_Y4LUT2, SNR_Y_CPX6) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_Y4LUT2, SNR_Y_CPX5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_Y4LUT1, SNR_Y_CPX4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_Y4LUT1, SNR_Y_CPX3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_Y4LUT1, SNR_Y_CPX2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_Y4LUT1, SNR_Y_CPX1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_Y4LUT5, SNR_Y_SCALE_CPY8) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_Y4LUT4, SNR_Y_SCALE_CPY7) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_Y4LUT4, SNR_Y_SCALE_CPY6) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_Y4LUT4, SNR_Y_SCALE_CPY5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_Y4LUT4, SNR_Y_SCALE_CPY4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_Y4LUT3, SNR_Y_SCALE_CPY3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_Y4LUT3, SNR_Y_SCALE_CPY2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_Y4LUT3, SNR_Y_SCALE_CPY1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_Y4LUT3, SNR_Y_SCALE_CPY0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_Y4LUT7, SNR_Y_SCALE_SP8) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_SLK1, SNR_SLK_X3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_SLK1, SNR_SLK_X2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_SLK1, SNR_SLK_X1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_SLK2, SNR_SLK_GAIN3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_SLK2, SNR_SLK_GAIN2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_SLK2, SNR_SLK_GAIN1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_SLK2, SNR_SLK_GAIN0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_SLK3, SNR_SLK_SP3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_SLK4, SNR_SLK_C_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_STD1, SNR_STD_ADAPTIVE_L0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_STD1, SNR_STD_ADAPTIVE_L1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_STD1, SNR_STD_ADAPTIVE_L2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_STD1, SNR_STD_ADAPTIVE_L3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_STD2, SNR_STD_TO_AI_ACT_RATIO) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_STD2, SNR_STD_TO_ACT_RATIO) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_STD2, SNR_ACT_TO_STD_RATIO) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_ACT1, SNR_ACT_DIF_LO_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_ACT1, SNR_ACT_DIF_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_ACT1, SNR_ACT_DIF_HI_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_ACT1, SNR_Y_ACT_BLD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_ACT2, SNR_Y_ACT_CEN_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_ACT2, SNR_Y_ACT_CEN_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_ACT2, SNR_Y_ACT_CEN_OFT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_STDCON1, SNR_Y_L0_STD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_STDCON1, SNR_Y_L1_STD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_STDCON2, SNR_Y_L2_STD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_STDCON2, SNR_Y_L3_STD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_STDCON3, SNR_C_STD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_STDCON3, SNR_C_REF_Y_STD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_STDCON4, SNR_C_REF_Y_EDGE_STD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_STDCON4, SNR_Y_STD_V_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_STDCON4, SNR_C_STD_V_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_STDCON4, SNR_FLT_RNG_ACC) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_STDCON5, SNR_FLT_RNG1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_STDCON5, SNR_FLT_RNG2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_STDCON6, SNR_FLT_RNG3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_STDCON6, SNR_FLT_RNG4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CATH, SNR_C_ALPHA_TH1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CATH, SNR_C_ALPHA_TH2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CATH, SNR_C_ALPHA_TH3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CATH, SNR_C_ALPHA_TH4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_YLVL0, SNR_Y_L3_RNG_RAT_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_YLVL0, SNR_Y_L2_RNG_RAT_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_YLVL0, SNR_Y_L1_RNG_RAT_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_YLVL0, SNR_Y_L3_RNG_RAT_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_YLVL0, SNR_Y_L2_RNG_RAT_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_YLVL0, SNR_Y_L1_RNG_RAT_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_YLVL1, SNR_Y_L3_HF_W) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_YLVL1, SNR_Y_L2_HF_W) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_YLVL1, SNR_Y_L1_HF_W) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_YLVL1, SNR_Y_L0_HF_W) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_HF_COR, SNR_Y_HF_BAL_STR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_HF_COR, SNR_Y_HF_BAL_MODE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_HF_COR, SNR_Y_HF_CLIP) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_HF_COR, SNR_C_HF_BAL_STR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_HF_COR, SNR_Y_HF_CORE_SL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_HF_COR, SNR_Y_HF_CORE_TH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_HF_ACT4, SNR_Y_DITH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_HF_ACT4, SNR_Y_HF_ACT_SP4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_HF_ACT3, SNR_Y_HF_ACT_Y4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_HF_ACT2, SNR_Y_HF_ACT_Y3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_HF_ACT2, SNR_Y_HF_ACT_Y2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_HF_ACT2, SNR_Y_HF_ACT_Y1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_HF_ACT2, SNR_Y_HF_ACT_Y0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_HF_ACT1, SNR_Y_HF_ACT_X4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_HF_ACT1, SNR_Y_HF_ACT_X3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_HF_ACT1, SNR_Y_HF_ACT_X2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_HF_ACT1, SNR_Y_HF_ACT_X1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_HF_LUMA4, SNR_Y_HF_LUMA_SP4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_HF_LUMA3, SNR_Y_HF_LUMA_Y4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_HF_LUMA2, SNR_Y_HF_LUMA_Y3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_HF_LUMA2, SNR_Y_HF_LUMA_Y2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_HF_LUMA2, SNR_Y_HF_LUMA_Y1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_HF_LUMA2, SNR_Y_HF_LUMA_Y0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_HF_LUMA1, SNR_Y_HF_LUMA_X4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_HF_LUMA1, SNR_Y_HF_LUMA_X3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_HF_LUMA1, SNR_Y_HF_LUMA_X2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_HF_LUMA1, SNR_Y_HF_LUMA_X1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_ACTC, SNR_C_DITH_V) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_ACTC, SNR_C_DITH_U) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_ACTC, SNR_C_BLD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_ACTC, SNR_RSV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_SKIN_CON, SNR_SKIN_C_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_RSV1, SNR_RSV1) \

#define SNR_CNT_INTERP_TYPE_TO_DB_TYPE(meta_ptr, db_data) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CNT_CON, SNR_CNT_Y_CPX3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CNT_CON, SNR_CNT_UV_GAIN2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CNT_CON, SNR_CNT_SLK_MODE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CNT_CON, SNR_CNT_SLK_LINK) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CNT_CON, SNR_CNT_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CNT_YLUT, SNR_CNT_Y_CPY1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CNT_YLUT, SNR_CNT_Y_CPX2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CNT_YLUT, SNR_CNT_Y_CPX1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CNT_UVLUT, SNR_CNT_UV_GAIN1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CNT_UVLUT, SNR_CNT_UV_X3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CNT_UVLUT, SNR_CNT_UV_X2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CNT_UVLUT, SNR_CNT_UV_X1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CNT_YLUT2, SNR_CNT_Y_CPY2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CNT_YLUT2, SNR_CNT_Y_CPY0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CNT_YLUT2, SNR_CNT_Y_SP2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CNT_SAT_CTRL, SNR_CNT_CEN_V) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CNT_SAT_CTRL, SNR_CNT_CEN_U) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SNR_CNT_UVLUT_SP, SNR_CNT_UV_GAIN_SP2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CNT_HUE1, SNR_CNT_HUE_X2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CNT_HUE1, SNR_CNT_HUE_X1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CNT_HUE2, SNR_CNT_HUE_X4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CNT_HUE2, SNR_CNT_HUE_X3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CNT_HUE3, SNR_CNT_HUE_GAIN2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CNT_HUE3, SNR_CNT_HUE_GAIN1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CNT_L4LUT1, SNR_CNT_SLK_X3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CNT_L4LUT1, SNR_CNT_SLK_X2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CNT_L4LUT1, SNR_CNT_SLK_X1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CNT_L4LUT2, SNR_CNT_SLK_GAIN3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CNT_L4LUT2, SNR_CNT_SLK_GAIN2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CNT_L4LUT2, SNR_CNT_SLK_GAIN1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CNT_L4LUT2, SNR_CNT_SLK_GAIN0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_CNT_L4LUT3, SNR_CNT_SLK_SP3) \

#define SNR_FD_INTERP_TYPE_TO_DB_TYPE(meta_ptr, db_data) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_FD_MAP1_1, SNR_FD_MAP_MAX_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_FD_MAP1_1, SNR_FD_MAP_M_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_FD_MAP1_1, SNR_FD_MAP_F_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_FD_MAP1_1, SNR_FD_MAP_U_GAIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_FD_MAP1_2, SNR_FD_MAP_W_R) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_FD_MAP1_2, SNR_FD_MAP_H_R) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_FD_MAP1_3, SNR_FD_MAP_DOWN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_FD_MAP1_3, SNR_FD_MAP_Y_RANGE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_FD_MAP1_3, SNR_FD_MAP_U_RANGE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_FD_MAP1_3, SNR_FD_MAP_V_RANGE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_FD_MAP1_4, SNR_FD_MAP_EYES_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SNR_FD_MAP1_4, SNR_FD_MAP_EYES_SIZE_R) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SNR_FD_MAP1_4, SNR_FD_MAP_EYES_CV_TH0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SNR_FD_MAP1_4, SNR_FD_MAP_EYES_CV_TH1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_FD_MAP2_1, SNR_FD_MAP_SIZE_TH0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SNR_FD_MAP2_1, SNR_FD_MAP_SIZE_TH1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SNR_FD_MAP2_2, SNR_FD_MAP_SIZE_GAIN1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SNR_FD_MAP2_2, SNR_FD_MAP_GENDER_BAL_EN) \

#define SW_TNR_INTERP_TYPE_TO_DB_TYPE(meta_ptr, db_data) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_GENERAL, TNR_FUS_SS_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_GENERAL, TNR_AIMP_MODE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_GENERAL, TNR_SWAP_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_COMPENSATION, TNR_LE_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_COMPENSATION, TNR_SE_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_ESTIMATION, TNR_GF_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_ESTIMATION, TNR_EG_4DIR_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_DETECTION, TNR_RA_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_DETECTION, TNR_DS_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_DETECTION, TNR_MVP_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_DETECTION, TNR_MLA_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_DETECTION, TNR_PR_AME_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_DETECTION, TNR_PR_DET_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_MAPPING, TNR_LC_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_MAPPING, TNR_SLK_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_MAPPING, TNR_ER_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_MAPPING, TNR_AB_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_MAPPING, TNR_DMA_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_MAPPING, TNR_PR_BLD_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_MAPPING, TNR_ALPHA_ONE_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_BLENDING, TNR_STNLM_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_ALPHA0, TNR_ALPHA_MAX_Y) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_ALPHA0, TNR_ALPHA_MIN_Y) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_ALPHA1, TNR_ALPHA_MAX_UV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_ALPHA1, TNR_ALPHA_MIN_UV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_ALPHA2, TNR_ALPHA_RATE_Y0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_ALPHA2, TNR_ALPHA_RATE_Y1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_ALPHA2, TNR_ALPHA_RATE_Y2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_ALPHA3, TNR_ALPHA_RATE_Y3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_ALPHA3, TNR_ALPHA_RATE_Y4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_ALPHA3, TNR_ALPHA_RATE_Y5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_ALPHA4, TNR_ALPHA_RATE_UV0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_ALPHA4, TNR_ALPHA_RATE_UV1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_ALPHA4, TNR_ALPHA_RATE_UV2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_ALPHA5, TNR_ALPHA_RATE_UV3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_ALPHA5, TNR_ALPHA_RATE_UV4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_ALPHA5, TNR_ALPHA_RATE_UV5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_ITUNE, TNR_ITUNE_INK) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_ITUNE, TNR_ITUNE_MAP) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_ITUNE, TNR_ITUNE_IN1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_ITUNE, TNR_ITUNE_IN2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_ITUNE, TNR_ITUNE_OUT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_ITUNE, TNR_ITUNE_FW_1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_ITUNE, TNR_ITUNE_FW_2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MULTISCALE_ROLLING0, TNR_MS_ROLL_SCALE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MULTISCALE_ROLLING0, TNR_MS_ROLL_RATIO1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MULTISCALE_ROLLING1, TNR_MS_ROLL_RATIO2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MULTISCALE_ROLLING1, TNR_MS_ROLL_RATIO3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MULTISCALE_ROLLING2, TNR_MS_ROLL_RATIO4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MULTISCALE_ROLLING2, TNR_MS_ROLL_RATIO5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MS_ROLL_THRESHOLD0, TNR_MS_ROLL_THD1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MS_ROLL_THRESHOLD0, TNR_MS_ROLL_THD2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MS_ROLL_THRESHOLD1, TNR_MS_ROLL_THD3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MS_ROLL_THRESHOLD1, TNR_MS_ROLL_THD4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MS_ROLL_THRESHOLD1, TNR_MS_ROLL_THD5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MS_ROLL_THRESHOLD1, TNR_MS_ROLL_MODE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MULTISCALE_ACCUMULATION0, TNR_MS_ACCU_SCALE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MULTISCALE_ACCUMULATION0, TNR_MS_ACCU_RATIO0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MULTISCALE_ACCUMULATION1, TNR_MS_ACCU_RATIO1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MULTISCALE_ACCUMULATION1, TNR_MS_ACCU_RATIO2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MULTISCALE_ACCUMULATION2, TNR_MS_ACCU_RATIO3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MULTISCALE_ACCUMULATION2, TNR_MS_ACCU_RATIO4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FREQUENCY_THRESHOLD0, TNR_FD_THD0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FREQUENCY_THRESHOLD0, TNR_FD_THD1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FREQUENCY_THRESHOLD0, TNR_FD_THD2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FREQUENCY_THRESHOLD1, TNR_FD_THD3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FREQUENCY_THRESHOLD1, TNR_FD_THD4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FREQUENCY_THRESHOLD1, TNR_FD_THD5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_THRESHOLD0, TNR_GD_THD0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_THRESHOLD0, TNR_GD_THD1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_THRESHOLD0, TNR_GD_THD2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_THRESHOLD1, TNR_GD_THD3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_THRESHOLD1, TNR_GD_THD4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_THRESHOLD1, TNR_GD_THD5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_THRESHOLD2, TNR_GD_VAR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_THRESHOLD2, TNR_GDS_RANGE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_THRESHOLD0, TNR_MD_THD0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_THRESHOLD0, TNR_MD_THD1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_THRESHOLD0, TNR_MD_THD2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_THRESHOLD1, TNR_MD_THD3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_THRESHOLD1, TNR_MD_THD4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_THRESHOLD1, TNR_MD_THD5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_MEAN_THRESHOLD2, TNR_MD_VAR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_THRESHOLD2, TNR_MDS_RANGE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_RESIDUE_THRESHOLD0, TNR_RD_THD0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_RESIDUE_THRESHOLD0, TNR_RD_THD1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_RESIDUE_THRESHOLD0, TNR_RD_THD2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_RESIDUE_THRESHOLD1, TNR_RD_THD3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_RESIDUE_THRESHOLD1, TNR_RD_THD4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_RESIDUE_THRESHOLD1, TNR_RD_THD5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_RESIDUE_THRESHOLD2, TNR_RD_VAR_Y) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_RESIDUE_THRESHOLD2, TNR_RD_VAR_UV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BRIGHTNESS_COMPENSATION0, TNR_BC_RANGE_DFT_Y) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BRIGHTNESS_COMPENSATION0, TNR_BC_RATE_INV_Y) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BRIGHTNESS_COMPENSATION0, TNR_BC_RANGE_DFT_UV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BRIGHTNESS_COMPENSATION0, TNR_BC_RATE_INV_UV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_LUMINANCE_ENHANCEMENT3, TNR_LE_GAMMA_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_LUMINANCE_ENHANCEMENT0, TNR_LE_GAMMA0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_LUMINANCE_ENHANCEMENT0, TNR_LE_GAMMA1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_LUMINANCE_ENHANCEMENT1, TNR_LE_GAMMA2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_LUMINANCE_ENHANCEMENT1, TNR_LE_GAMMA3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_LUMINANCE_ENHANCEMENT2, TNR_LE_GAMMA4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_LUMINANCE_ENHANCEMENT2, TNR_LE_GAMMA5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_LUMINANCE_ENHANCEMENT3, TNR_LE_GAMMA_RATIO) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_TEXTURE_CONFIDENCE2, TNR_EG_VAR_SCALE_INDEX_CUR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_TEXTURE_CONFIDENCE2, TNR_EG_VAR_SCALE_VALUE_CUR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_TEXTURE_CONFIDENCE2, TNR_EG_VAR_SCALE_RATE_INV_CUR) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_TEXTURE_CONFIDENCE3, TNR_EG_VAR_SCALE_INDEX_PRE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_TEXTURE_CONFIDENCE3, TNR_EG_VAR_SCALE_VALUE_PRE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_TEXTURE_CONFIDENCE3, TNR_EG_VAR_SCALE_RATE_INV_PRE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_TEXTURE_CONFIDENCE0, TNR_EG_TD_RATE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_TEXTURE_CONFIDENCE1, TNR_EG_EDGE_INTE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_TEXTURE_CONFIDENCE1, TNR_EG_EDGE_RATE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_TEXTURE_CONFIDENCE1, TNR_EG_EDGE_MODE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD_CUR_SCALE0, TNR_VAR_THD0_CUR_SCALE0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD_CUR_SCALE0, TNR_VAR_THD1_CUR_SCALE0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD_CUR_SCALE0, TNR_VAR_THD2_CUR_SCALE0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD_CUR_SCALE0, TNR_VAR_THD3_CUR_SCALE0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD_CUR_SCALE1, TNR_VAR_THD0_CUR_SCALE1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD_CUR_SCALE1, TNR_VAR_THD1_CUR_SCALE1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD_CUR_SCALE1, TNR_VAR_THD2_CUR_SCALE1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD_CUR_SCALE1, TNR_VAR_THD3_CUR_SCALE1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD_CUR_SCALE2, TNR_VAR_THD0_CUR_SCALE2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD_CUR_SCALE2, TNR_VAR_THD1_CUR_SCALE2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD_CUR_SCALE2, TNR_VAR_THD2_CUR_SCALE2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD_CUR_SCALE2, TNR_VAR_THD3_CUR_SCALE2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD_CUR_SCALE3, TNR_VAR_THD0_CUR_SCALE3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD_CUR_SCALE3, TNR_VAR_THD1_CUR_SCALE3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD_CUR_SCALE3, TNR_VAR_THD2_CUR_SCALE3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD_CUR_SCALE3, TNR_VAR_THD3_CUR_SCALE3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD_CUR_SCALE4, TNR_VAR_THD0_CUR_SCALE4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD_CUR_SCALE4, TNR_VAR_THD1_CUR_SCALE4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD_CUR_SCALE4, TNR_VAR_THD2_CUR_SCALE4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD_CUR_SCALE4, TNR_VAR_THD3_CUR_SCALE4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD_CUR_SCALE5, TNR_VAR_THD0_CUR_SCALE5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD_CUR_SCALE5, TNR_VAR_THD1_CUR_SCALE5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD_CUR_SCALE5, TNR_VAR_THD2_CUR_SCALE5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD_CUR_SCALE5, TNR_VAR_THD3_CUR_SCALE5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_CUR_UB0, TNR_VAR_UB_CUR_SCALE0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_CUR_UB0, TNR_VAR_UB_CUR_SCALE1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_CUR_UB0, TNR_VAR_UB_CUR_SCALE2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_CUR_UB1, TNR_VAR_UB_CUR_SCALE3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_CUR_UB1, TNR_VAR_UB_CUR_SCALE4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_CUR_UB1, TNR_VAR_UB_CUR_SCALE5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD0_PRE_SCALE0, TNR_VAR_THD0_PRE_SCALE0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD1_PRE_SCALE0, TNR_VAR_THD1_PRE_SCALE0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD2_PRE_SCALE0, TNR_VAR_THD2_PRE_SCALE0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD3_PRE_SCALE0, TNR_VAR_THD3_PRE_SCALE0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD0_PRE_SCALE1, TNR_VAR_THD0_PRE_SCALE1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD1_PRE_SCALE1, TNR_VAR_THD1_PRE_SCALE1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD2_PRE_SCALE1, TNR_VAR_THD2_PRE_SCALE1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD3_PRE_SCALE1, TNR_VAR_THD3_PRE_SCALE1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD0_PRE_SCALE2, TNR_VAR_THD0_PRE_SCALE2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD1_PRE_SCALE2, TNR_VAR_THD1_PRE_SCALE2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD2_PRE_SCALE2, TNR_VAR_THD2_PRE_SCALE2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD3_PRE_SCALE2, TNR_VAR_THD3_PRE_SCALE2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD0_PRE_SCALE3, TNR_VAR_THD0_PRE_SCALE3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD1_PRE_SCALE3, TNR_VAR_THD1_PRE_SCALE3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD2_PRE_SCALE3, TNR_VAR_THD2_PRE_SCALE3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD3_PRE_SCALE3, TNR_VAR_THD3_PRE_SCALE3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD0_PRE_SCALE4, TNR_VAR_THD0_PRE_SCALE4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD1_PRE_SCALE4, TNR_VAR_THD1_PRE_SCALE4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD2_PRE_SCALE4, TNR_VAR_THD2_PRE_SCALE4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD3_PRE_SCALE4, TNR_VAR_THD3_PRE_SCALE4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD0_PRE_SCALE5, TNR_VAR_THD0_PRE_SCALE5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD1_PRE_SCALE5, TNR_VAR_THD1_PRE_SCALE5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD2_PRE_SCALE5, TNR_VAR_THD2_PRE_SCALE5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_THD3_PRE_SCALE5, TNR_VAR_THD3_PRE_SCALE5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_UB_PRE_SCALE0, TNR_VAR_UB_PRE_SCALE0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_UB_PRE_SCALE1, TNR_VAR_UB_PRE_SCALE1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_UB_PRE_SCALE2, TNR_VAR_UB_PRE_SCALE2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_UB_PRE_SCALE3, TNR_VAR_UB_PRE_SCALE3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_UB_PRE_SCALE4, TNR_VAR_UB_PRE_SCALE4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_VAR_UB_PRE_SCALE5, TNR_VAR_UB_PRE_SCALE5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_EDGE_CONFIDENCE0, TNR_EC_LIMIT_RATE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_EDGE_CONFIDENCE0, TNR_EC_PRE_WEIGHT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_EDGE_CONFIDENCE0, TNR_EC_CUR_WEIGHT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_EDGE_CONFIDENCE0, TNR_EC_UV_RATE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_EDGE_CONFIDENCE1, TNR_EC_DOWN_RATE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_EDGE_CONFIDENCE1, TNR_MR_EC_COEF0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_EDGE_CONFIDENCE1, TNR_MR_EC_COEF1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_EDGE_CONFIDENCE1, TNR_MR_EC_COEF2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GLOBAL_FREQUENCY0, TNR_GF_LUMA_THD0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GLOBAL_FREQUENCY0, TNR_GF_LUMA_THD1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GLOBAL_FREQUENCY0, TNR_GF_EXP_MAX) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GLOBAL_FREQUENCY1, TNR_GF_EXP_MIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GLOBAL_FREQUENCY1, TNR_GF_THD_RATE_MIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GLOBAL_FREQUENCY1, TNR_GF_ALP_RATE_MIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GLOBAL_FREQUENCY2, TNR_GF_SCALE_DEG) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MOTION_DETECTION0, TNR_DE_MODE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MOTION_DETECTION0, TNR_SM_DIST_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MOTION_DETECTION0, TNR_RG_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MOTION_DETECTION0, TNR_RG_STRENGTH) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FREQUENCY_DIFFERENCE0, TNR_FD_SLOPE0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FREQUENCY_DIFFERENCE0, TNR_FD_SLOPE1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FREQUENCY_DIFFERENCE0, TNR_FD_SLOPE2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FREQUENCY_DIFFERENCE1, TNR_FD_SLOPE3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FREQUENCY_DIFFERENCE1, TNR_FD_SLOPE4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FREQUENCY_DIFFERENCE1, TNR_FD_SLOPE5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FREQUENCY_DIFFERENCE2, TNR_FD_DEGRA_RATE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FREQUENCY_DIFFERENCE2, TNR_FD_LFA_MODE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FD_KERNEL0, TNR_FD_KERNEL_C0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FD_KERNEL0, TNR_FD_KERNEL_C1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FD_KERNEL0, TNR_FD_KERNEL_C2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FD_KERNEL1, TNR_FD_KERNEL_C3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FD_KERNEL1, TNR_FD_KERNEL_C4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FD_KERNEL1, TNR_FD_KERNEL_C5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FD_KERNEL2, TNR_FD_COEF_SEL0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FD_KERNEL3, TNR_FD_COEF_SEL1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FD_KERNEL4, TNR_FD_COEF_SEL2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FD_KERNEL5, TNR_FD_COEF_SEL3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FD_KERNEL6, TNR_FD_COEF_SEL4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FD_KERNEL7, TNR_FD_COEF_SEL5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FREQUENCY_DIFFERENCE2, TNR_CONF_FD_MIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FREQUENCY_DIFFERENCE2, TNR_FD_FILTER_NORMALIZE_INV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FREQUENCY_ADAPTIVE0, TNR_FD_AA_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FREQUENCY_ADAPTIVE0, TNR_FD_AA_RATE_MIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FREQUENCY_ADAPTIVE0, TNR_FD_AA_RATE_MAX) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FREQUENCY_ADAPTIVE1, TNR_FD_AA_THD1_S0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FREQUENCY_ADAPTIVE1, TNR_FD_AA_THD2_S0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FREQUENCY_ADAPTIVE1, TNR_FD_AA_THD1_S1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FREQUENCY_ADAPTIVE1, TNR_FD_AA_THD2_S1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FREQUENCY_ADAPTIVE2, TNR_FD_AA_THD1_S2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FREQUENCY_ADAPTIVE2, TNR_FD_AA_THD2_S2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FREQUENCY_ADAPTIVE2, TNR_FD_AA_THD1_S3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FREQUENCY_ADAPTIVE2, TNR_FD_AA_THD2_S3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FREQUENCY_ADAPTIVE3, TNR_FD_AA_THD1_S4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FREQUENCY_ADAPTIVE3, TNR_FD_AA_THD2_S4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FREQUENCY_ADAPTIVE3, TNR_FD_AA_THD1_S5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FREQUENCY_ADAPTIVE3, TNR_FD_AA_THD2_S5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FREQUENCY_ADAPTIVE4, TNR_FD_SLK_WEIGHT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_FREQUENCY_ADAPTIVE4, TNR_FD_SLK_RATE_INV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_DIFFERENCE0, TNR_GD_SLOPE0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_DIFFERENCE0, TNR_GD_SLOPE1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_DIFFERENCE0, TNR_GD_SLOPE2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_DIFFERENCE1, TNR_GD_SLOPE3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_DIFFERENCE1, TNR_GD_SLOPE4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_DIFFERENCE1, TNR_GD_SLOPE5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_DIFFERENCE2, TNR_GD_DEGRA_RATE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_DIFFERENCE2, TNR_GD_UV_RATE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_DIFFERENCE2, TNR_GD_4DIR_RATE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_GD_VARIANCE0, TNR_GD_VAR0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_GD_VARIANCE0, TNR_GD_VAR1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_GD_VARIANCE1, TNR_GD_VAR2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_GD_VARIANCE1, TNR_GD_VAR3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_GD_VARIANCE2, TNR_GD_VAR4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_GD_VARIANCE2, TNR_GD_VAR5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_DIFFERENCE3, TNR_CONF_GD_MIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_DIFFERENCE4, TNR_GD_EDGE_CENTER_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_DIFFERENCE5, TNR_MR_GD_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_DIFFERENCE5, TNR_MR_GD_UV_R5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_DIFFERENCE5, TNR_MR_GD_UV_R7) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_DIFFERENCE5, TNR_MR_GD_UV_R9) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_DIFFERENCE6, TNR_MR_GD_COEF0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_DIFFERENCE6, TNR_MR_GD_COEF1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_DIFFERENCE6, TNR_MR_GD_COEF2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_DIFFERENCE6, TNR_MR_GD_COEF3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_DIFFERENCE7, TNR_GD_MMM_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_DIFFERENCE7, TNR_GD_MMM_RATE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_DIFFERENCE7, TNR_GD_MMM_THDC) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_DIFFERENCE7, TNR_GD_MMM_ECRT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_ADAPTIVE0, TNR_GD_AA_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_ADAPTIVE0, TNR_GD_AA_RATE_MIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_ADAPTIVE0, TNR_GD_AA_RATE_MAX) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_ADAPTIVE1, TNR_GD_AA_THD1_S0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_ADAPTIVE1, TNR_GD_AA_THD2_S0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_ADAPTIVE1, TNR_GD_AA_THD1_S1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_ADAPTIVE1, TNR_GD_AA_THD2_S1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_ADAPTIVE2, TNR_GD_AA_THD1_S2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_ADAPTIVE2, TNR_GD_AA_THD2_S2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_ADAPTIVE2, TNR_GD_AA_THD1_S3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_ADAPTIVE2, TNR_GD_AA_THD2_S3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_ADAPTIVE3, TNR_GD_AA_THD1_S4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_ADAPTIVE3, TNR_GD_AA_THD2_S4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_ADAPTIVE3, TNR_GD_AA_THD1_S5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_ADAPTIVE3, TNR_GD_AA_THD2_S5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_ADAPTIVE4, TNR_GD_SLK_WEIGHT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_GRADIENT_ADAPTIVE4, TNR_GD_SLK_RATE_INV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_DIFFERENCE0, TNR_MD_SLOPE0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_DIFFERENCE0, TNR_MD_SLOPE1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_DIFFERENCE0, TNR_MD_SLOPE2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_DIFFERENCE1, TNR_MD_SLOPE3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_DIFFERENCE1, TNR_MD_SLOPE4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_DIFFERENCE1, TNR_MD_SLOPE5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_DIFFERENCE2, TNR_MD_DEGRA_RATE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_DIFFERENCE2, TNR_MD_UV_RATE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_DIFFERENCE3, TNR_MD_PR_MLA_WT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_DIFFERENCE3, TNR_MD_PR_MVP_WT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_DIFFERENCE3, TNR_MD_AVG_WT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_DIFFERENCE4, TNR_MD_AVG_THD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_DIFFERENCE4, TNR_MD_AVG_MAX) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_MD_VARIANCE0, TNR_MD_VAR0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_MD_VARIANCE0, TNR_MD_VAR1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_MD_VARIANCE1, TNR_MD_VAR2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_MD_VARIANCE1, TNR_MD_VAR3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_MD_VARIANCE2, TNR_MD_VAR4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_MD_VARIANCE2, TNR_MD_VAR5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_DIFFERENCE5, TNR_RD_LIMIT_RATE0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_DIFFERENCE5, TNR_RD_LIMIT_RATE1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_DIFFERENCE5, TNR_RD_LIMIT_RATE2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_DIFFERENCE6, TNR_RD_LIMIT_RATE3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_DIFFERENCE6, TNR_RD_LIMIT_RATE4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_DIFFERENCE6, TNR_RD_LIMIT_RATE5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_DIFFERENCE7, TNR_RD_DEGRA_RATE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_DIFFERENCE7, TNR_RD_UV_RATE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_RD_Y_VARIANCE0, TNR_RD_Y_VAR0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_RD_Y_VARIANCE0, TNR_RD_Y_VAR1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_RD_Y_VARIANCE1, TNR_RD_Y_VAR2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_RD_Y_VARIANCE1, TNR_RD_Y_VAR3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_RD_Y_VARIANCE2, TNR_RD_Y_VAR4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_RD_Y_VARIANCE2, TNR_RD_Y_VAR5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_RD_UV_VARIANCE0, TNR_RD_UV_VAR0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_RD_UV_VARIANCE0, TNR_RD_UV_VAR1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_RD_UV_VARIANCE1, TNR_RD_UV_VAR2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_RD_UV_VARIANCE1, TNR_RD_UV_VAR3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_RD_UV_VARIANCE2, TNR_RD_UV_VAR4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_RD_UV_VARIANCE2, TNR_RD_UV_VAR5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_DIFFERENCE7, TNR_XD_MODE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_DIFFERENCE7, TNR_XD_THD0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_DIFFERENCE8, TNR_XD_THD1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_DIFFERENCE8, TNR_XD_DOWN_RATE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_DIFFERENCE8, TNR_CONF_MD_MIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_DIFFERENCE9, TNR_HD_UV_RATE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_DIFFERENCE9, TNR_HD_SAD_SHT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_DIFFERENCE10, TNR_MD_FUSE_RATE_M) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_DIFFERENCE10, TNR_MD_FUSE_RATE_R) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_DIFFERENCE10, TNR_MD_FUSE_RATE_A) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_DIFFERENCE10, TNR_MD_FUSE_RATE_H) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_DIFFERENCE11, TNR_MD_MEMA_TEXT_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_ADAPTIVE0, TNR_MD_AA_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_ADAPTIVE0, TNR_MD_AA_RATE_MIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_ADAPTIVE0, TNR_MD_AA_RATE_MAX) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_ADAPTIVE1, TNR_MD_AA_THD1_S0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_ADAPTIVE1, TNR_MD_AA_THD2_S0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_ADAPTIVE1, TNR_MD_AA_THD1_S1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_ADAPTIVE1, TNR_MD_AA_THD2_S1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_ADAPTIVE2, TNR_MD_AA_THD1_S2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_ADAPTIVE2, TNR_MD_AA_THD2_S2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_ADAPTIVE2, TNR_MD_AA_THD1_S3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_ADAPTIVE2, TNR_MD_AA_THD2_S3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_ADAPTIVE3, TNR_MD_AA_THD1_S4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_ADAPTIVE3, TNR_MD_AA_THD2_S4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_ADAPTIVE3, TNR_MD_AA_THD1_S5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_ADAPTIVE3, TNR_MD_AA_THD2_S5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_ADAPTIVE4, TNR_MD_SLK_WEIGHT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_ADAPTIVE4, TNR_MD_SLK_RATE_INV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_ADAPTIVE4, TNR_RD_SLK_WEIGHT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MEAN_ADAPTIVE4, TNR_RD_SLK_RATE_INV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_MLA0, TNR_MLA_PR_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_MLA0, TNR_MLA_THD_DFT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_MLA1, TNR_MLA_THD_DFT_S0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_MLA1, TNR_MLA_THD_DFT_S1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_MLA1, TNR_MLA_THD_DFT_S2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_MLA2, TNR_MLA_THD_DFT_S3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_MLA2, TNR_MLA_THD_DFT_S4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_MLA2, TNR_MLA_THD_DFT_S5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_MVP0, TNR_MVP_PR_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_MVP0, TNR_MVP_THD_DFT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_MVP1, TNR_MVP_THD_DFT_S0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_MVP1, TNR_MVP_THD_DFT_S1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_MVP1, TNR_MVP_THD_DFT_S2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_MVP2, TNR_MVP_THD_DFT_S3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_MVP2, TNR_MVP_THD_DFT_S4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_MVP2, TNR_MVP_THD_DFT_S5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MOTION_ACCUMULATION0, TNR_CM_ACCU_THD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MOTION_ACCUMULATION0, TNR_ACCU_CM_WEIGHT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MOTION_ACCUMULATION1, TNR_ACCU_CM_WEIGHT_S0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MOTION_ACCUMULATION1, TNR_ACCU_CM_WEIGHT_S1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MOTION_ACCUMULATION2, TNR_ACCU_CM_WEIGHT_S2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MOTION_ACCUMULATION2, TNR_ACCU_CM_WEIGHT_S3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MOTION_ACCUMULATION3, TNR_ACCU_CM_WEIGHT_S4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MOTION_ACCUMULATION3, TNR_ACCU_CM_WEIGHT_S5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_MOTION_ACCUMULATION, TNR_ACCU_ME_WEIGHT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD0, TNR_BD_THD0_L_Y_S0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD0, TNR_BD_THD0_H_Y_S0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD0, TNR_BD_THD1_L_Y_S0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD0, TNR_BD_THD1_H_Y_S0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD1, TNR_BD_THD0_L_UV_S0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD1, TNR_BD_THD0_H_UV_S0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD1, TNR_BD_THD1_L_UV_S0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD1, TNR_BD_THD1_H_UV_S0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD2, TNR_BD_THD0_L_Y_S1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD2, TNR_BD_THD0_H_Y_S1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD2, TNR_BD_THD1_L_Y_S1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD2, TNR_BD_THD1_H_Y_S1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD3, TNR_BD_THD0_L_UV_S1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD3, TNR_BD_THD0_H_UV_S1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD3, TNR_BD_THD1_L_UV_S1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD3, TNR_BD_THD1_H_UV_S1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD4, TNR_BD_THD0_L_Y_S2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD4, TNR_BD_THD0_H_Y_S2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD4, TNR_BD_THD1_L_Y_S2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD4, TNR_BD_THD1_H_Y_S2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD5, TNR_BD_THD0_L_UV_S2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD5, TNR_BD_THD0_H_UV_S2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD5, TNR_BD_THD1_L_UV_S2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD5, TNR_BD_THD1_H_UV_S2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD6, TNR_BD_THD0_L_Y_S3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD6, TNR_BD_THD0_H_Y_S3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD6, TNR_BD_THD1_L_Y_S3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD6, TNR_BD_THD1_H_Y_S3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD7, TNR_BD_THD0_L_UV_S3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD7, TNR_BD_THD0_H_UV_S3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD7, TNR_BD_THD1_L_UV_S3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD7, TNR_BD_THD1_H_UV_S3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD8, TNR_BD_THD0_L_Y_S4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD8, TNR_BD_THD0_H_Y_S4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD8, TNR_BD_THD1_L_Y_S4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD8, TNR_BD_THD1_H_Y_S4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD9, TNR_BD_THD0_L_UV_S4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD9, TNR_BD_THD0_H_UV_S4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD9, TNR_BD_THD1_L_UV_S4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD9, TNR_BD_THD1_H_UV_S4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD10, TNR_BD_THD0_L_Y_S5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD10, TNR_BD_THD0_H_Y_S5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD10, TNR_BD_THD1_L_Y_S5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD10, TNR_BD_THD1_H_Y_S5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD11, TNR_BD_THD0_L_UV_S5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD11, TNR_BD_THD0_H_UV_S5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD11, TNR_BD_THD1_L_UV_S5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_BLENDING_THRESHOLD11, TNR_BD_THD1_H_UV_S5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_ENHANCEMENT_RATE, TNR_ER_RATE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_ENHANCEMENT_RATE, TNR_ER_MAX) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_ENHANCEMENT_RATE, TNR_ER_MODE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_ENHANCEMENT_RATE, TNR_ER_WT_E) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_LUMINANCE_CONTROL0, TNR_LC_THD_MAX0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_LUMINANCE_CONTROL0, TNR_LC_THD_MAX1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_LUMINANCE_CONTROL0, TNR_LC_THD_MAX2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_LUMINANCE_CONTROL0, TNR_LC_THD_MAX3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_LUMINANCE_CONTROL0, TNR_LC_THD_MAX4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_LUMINANCE_CONTROL1, TNR_LC_THD_MAX5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_LUMINANCE_CONTROL1, TNR_LC_THD_MAX6) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_LUMINANCE_CONTROL1, TNR_LC_THD_MAX7) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_LUMINANCE_CONTROL1, TNR_LC_THD_MAX8) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_SHADING_LINK, TNR_SL_THD_MAX0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_SHADING_LINK, TNR_SL_THD_MAX1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_SHADING_LINK, TNR_SL_THD_MAX2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_SHADING_LINK, TNR_SL_THD_MAX3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_SHADING_LINK, TNR_SL_THD_MAX4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_ALPHA_MAPPING0, TNR_AB_THD_MAX) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_ALPHA_MAPPING1, TNR_PR_THD_MAX0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_ALPHA_MAPPING1, TNR_PR_THD_MAX1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_ALPHA_MAPPING1, TNR_PR_THD_MAX2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_ALPHA_MAPPING2, TNR_PR_THD_MAX3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_ALPHA_MAPPING2, TNR_PR_THD_MAX4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_ALPHA_MAPPING2, TNR_PR_THD_MAX5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_ALPHA_MAPPING3, TNR_PR_THD_MAX6) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_ALPHA_MAPPING3, TNR_PR_THD_MAX7) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_ALPHA_MAPPING3, TNR_PR_THD_MAX8) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_ALPHA_MAPPING4, TNR_ALPHA_DOWN_RATE_Y) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_ALPHA_MAPPING4, TNR_ALPHA_DOWN_RATE_UV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_ALPHA_MAPPING5, TNR_AB_GF_MIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_ALPHA_MAPPING5, TNR_AB_MODE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_ALPHA_MAPPING5, TNR_AB_WT_E) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_ALPHA_MAPPING5, TNR_AB_WT_T) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_ALPHA_MAPPING6, TNR_ACCU_CONSTANT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_ALPHA_MAPPING6, TNR_ALPHA_CM_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_ALPHA_MAPPING6, TNR_ALPHA_CM_MODE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA0, TNR_DMA_STD_EST) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA0, TNR_DMA_STD_DOWN_RATE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA0, TNR_DMA_STD_TARGET) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA0, TNR_DMA_STD_PRECISION) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA1, TNR_DMA_FORCE_ALPHA_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA1, TNR_DMA_FORCE_ALPHA_CLIP) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA2, TNR_DMA_LB0_Y) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA2, TNR_DMA_LB1_Y) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA3, TNR_DMA_LB2_Y) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA3, TNR_DMA_LB3_Y) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA4, TNR_DMA_LB4_Y) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA4, TNR_DMA_LB5_Y) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA5, TNR_DMA_LB6_Y) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA5, TNR_DMA_LB7_Y) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA6, TNR_DMA_LB8_Y) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA7, TNR_DMA_LB0_UV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA7, TNR_DMA_LB1_UV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA8, TNR_DMA_LB2_UV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA8, TNR_DMA_LB3_UV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA9, TNR_DMA_LB4_UV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA9, TNR_DMA_LB5_UV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA10, TNR_DMA_LB6_UV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA10, TNR_DMA_LB7_UV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA11, TNR_DMA_LB8_UV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA12, TNR_DMA_EDGE_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA12, TNR_DMA_EDGE_INV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA12, TNR_DMA_EDGE_RATE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA13, TNR_DMA_CONF_EDGE_RATE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA13, TNR_DMA_CONF_TEXT_RATE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA14, TNR_DMA_ALPHA_MAX0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA14, TNR_DMA_ALPHA_MAX1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA15, TNR_DMA_ALPHA_MAX2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA15, TNR_DMA_ALPHA_MAX3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA16, TNR_DMA_ALPHA_MAX4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA16, TNR_DMA_ALPHA_MAX5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA17, TNR_DMA_OPT_Y) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA17, TNR_DMA_OPT_UV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_DYNAMIC_ALPHA17, TNR_DMA_OPT_MODE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_WEIGHTING_CONVERSION, TNR_WTC_OPT_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_WEIGHTING_CONVERSION, TNR_WTC_MODE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING0, TNR_STNLM_UV) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING0, TNR_STNLM_STD_MIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING0, TNR_STNLM_STD_MAX) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING1, TNR_STNLM_STD_DOWN_RATE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING1, TNR_STNLM_ALPHA_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING1, TNR_STNLM_LUMA_THD0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING1, TNR_STNLM_LUMA_THD1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING2, TNR_STNLM_LUMA_RATE0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING2, TNR_STNLM_LUMA_RATE1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING2, TNR_STNLM_EDGE_THD0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING2, TNR_STNLM_EDGE_THD1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING3, TNR_STNLM_EDGE_RATE0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING3, TNR_STNLM_EDGE_RATE1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING3, TNR_STNLM_STD_THD0_Y) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING3, TNR_STNLM_STD_THD1_Y) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING4, TNR_STNLM_STD_THD0_C) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING4, TNR_STNLM_STD_THD1_C) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING5, TNR_STNLM_STD_THD0_Y_S0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING5, TNR_STNLM_STD_THD1_Y_S0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING5, TNR_STNLM_STD_THD0_C_S0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING5, TNR_STNLM_STD_THD1_C_S0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING6, TNR_STNLM_STD_THD0_Y_S1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING6, TNR_STNLM_STD_THD1_Y_S1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING6, TNR_STNLM_STD_THD0_C_S1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING6, TNR_STNLM_STD_THD1_C_S1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING7, TNR_STNLM_STD_THD0_Y_S2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING7, TNR_STNLM_STD_THD1_Y_S2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING7, TNR_STNLM_STD_THD0_C_S2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING7, TNR_STNLM_STD_THD1_C_S2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING8, TNR_STNLM_STD_THD0_Y_S3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING8, TNR_STNLM_STD_THD1_Y_S3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING8, TNR_STNLM_STD_THD0_C_S3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING8, TNR_STNLM_STD_THD1_C_S3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING9, TNR_STNLM_STD_THD0_Y_S4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING9, TNR_STNLM_STD_THD1_Y_S4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING9, TNR_STNLM_STD_THD0_C_S4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING9, TNR_STNLM_STD_THD1_C_S4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING10, TNR_STNLM_STD_THD0_Y_S5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING10, TNR_STNLM_STD_THD1_Y_S5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING10, TNR_STNLM_STD_THD0_C_S5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING10, TNR_STNLM_STD_THD1_C_S5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING11, TNR_STNLM_BM_MUL_MIN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING11, TNR_STNLM_BM_MUL_MAX) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING11, TNR_STNLM_BM_ARRAY_00) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING11, TNR_STNLM_BM_ARRAY_01) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING12, TNR_STNLM_BM_ARRAY_11) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING12, TNR_STNLM_BM_ARRAY_02) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING12, TNR_STNLM_BM_ARRAY_12) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING12, TNR_STNLM_BM_ARRAY_22) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_NN_SCALE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_NN_S0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_NN_S1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_NN_S2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_NN_S3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_NN_S4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_NN_S5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_CANDIDATE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_BM_SHIFT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_33) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_LUMA_MODE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_EDGE_MODE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING13, TNR_STNLM_EDGE_INVS) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING14, TNR_STNLM_NOISE_EN) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING14, TNR_STNLM_NOISE_T0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING14, TNR_STNLM_NOISE_V0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING15, TNR_STNLM_HIGH_MODE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING15, TNR_STNLM_HIGH_SHIFT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING16, TNR_STNLM_HIGH_THD0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING16, TNR_STNLM_HIGH_THD1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING16, TNR_STNLM_HIGH_RATE0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING16, TNR_STNLM_HIGH_RATE1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING17, TNR_STNLM_SIGN_THD0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING17, TNR_STNLM_SIGN_THD1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING17, TNR_STNLM_SIGN_RATE0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_STNLM_BLENDING17, TNR_STNLM_SIGN_RATE1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_FALLBACK, TNR_FB_ROLL) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_FALLBACK, TNR_FB_LE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_FALLBACK, TNR_FB_XD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_FALLBACK, TNR_FB_BD) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_FALLBACK, TNR_FB_STNLM) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_GUIDE, TNR_GUIDE_DE_T_WT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_GUIDE, TNR_GUIDE_DE_G_WT) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_GUIDE, TNR_GUIDE_AM_FUSE) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_UPNR_IMG1, TNR_UPNR_IMG_Y_BLD_S0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_UPNR_IMG1, TNR_UPNR_IMG_Y_BLD_S1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_UPNR_IMG1, TNR_UPNR_IMG_Y_BLD_S2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_UPNR_IMG2, TNR_UPNR_IMG_Y_BLD_S3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_UPNR_IMG2, TNR_UPNR_IMG_Y_BLD_S4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_UPNR_IMG2, TNR_UPNR_IMG_Y_BLD_S5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_UPNR_IMG3, TNR_UPNR_IMG_C_BLD_S0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_UPNR_IMG3, TNR_UPNR_IMG_C_BLD_S1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_UPNR_IMG3, TNR_UPNR_IMG_C_BLD_S2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_UPNR_IMG4, TNR_UPNR_IMG_C_BLD_S3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_UPNR_IMG4, TNR_UPNR_IMG_C_BLD_S4) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, \
    SW_TNR_UPNR_IMG4, TNR_UPNR_IMG_C_BLD_S5) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_RSV_A, TNR_RSV_A0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_RSV_A, TNR_RSV_A1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_RSV_A, TNR_RSV_A2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_RSV_A, TNR_RSV_A3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_RSV_B, TNR_RSV_B0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_RSV_B, TNR_RSV_B1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_RSV_B, TNR_RSV_B2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_RSV_B, TNR_RSV_B3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_RSV_C, TNR_RSV_C0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_RSV_C, TNR_RSV_C1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_RSV_C, TNR_RSV_C2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_RSV_C, TNR_RSV_C3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_RSV_D, TNR_RSV_D0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_RSV_D, TNR_RSV_D1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_RSV_D, TNR_RSV_D2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_RSV_D, TNR_RSV_D3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_RSV_E, TNR_RSV_E0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_RSV_E, TNR_RSV_E1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_RSV_E, TNR_RSV_E2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_RSV_E, TNR_RSV_E3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_RSV_F, TNR_RSV_F0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_RSV_F, TNR_RSV_F1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_RSV_F, TNR_RSV_F2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_RSV_F, TNR_RSV_F3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_RSV_G, TNR_RSV_G0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_RSV_G, TNR_RSV_G1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_RSV_G, TNR_RSV_G2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_RSV_G, TNR_RSV_G3) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_RSV_H, TNR_RSV_H0) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_RSV_H, TNR_RSV_H1) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_RSV_H, TNR_RSV_H2) \
  TRANSFER_META_TO_DB(meta_ptr, db_data, SW_TNR_RSV_H, TNR_RSV_H3) \

#endif  // AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_ISP_TUNING_ISP_INTERPOLATION_META2DB_H_
