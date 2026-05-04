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

#define LOG_TAG "isp_interpolation"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

#include <isp_interpolation_comm.h>
#include <isp_interpolation.h>
#include <aaahal/source/Hal3A/utils/property_utils.h>
#include <stdlib.h>
#include <math.h>
#include <aaa_types.h>
#include <aaa_log.h>
#include <camera_custom_nvram.h>
#include <isp_interpInfo_db.h>
#include <temporal_smooth_history.h>
#include <isp_feature.h>
#include <utilSystrace.h>
#include <isphalimp/utils/Properties.h>  //  mtk::isphal::GET_PROP
#include <isphal/IspControls.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include "BasicModule/auto/isp/isp_db_Type.h"


// interpolation core
#ifndef DM_USE_META_BUFFER
  #define FOR_DM_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_CD_SRC_BLD, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_CD_KNL1, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_SCDG_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_CD_KNL, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_CDG_RAT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_CDG_OFST, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_CDG_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_CD_SLC, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_CD_SLL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_L0_OFST, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_L0_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_HL_OFST, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_L1_OFST, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_L1_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_L2_OFST, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_L2_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_DN_OFST, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_LM_Y0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_LM_Y1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_LM_Y2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_LM_Y3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_LM_Y4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_LM_Y5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_SL_Y1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_SL_Y2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_SL_HR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_SL_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_HT_GN1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_HT_GN2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_HD_GN1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_HD_GN2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_CORE_TH1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_XTK_RAT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_XTK_OFST, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_XTK_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_N0_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_N1_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_N2_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_N0_OFST, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_N1_OFST, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_N2_OFST, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_NSL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_NGR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_HA_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_H1_GN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_H2_GN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_H3_GN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_HI_RAT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_CORE_TH2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_H1_LWB, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_H1_UPB, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_H2_LWB, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_H2_UPB, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_H3_LWB, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_H3_UPB, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_HSLR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_HSLL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_OV_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_UN_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_CLIP_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_P1_LWB, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_P1_UPB, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_LR_RAT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_HFRB_GN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_HD_GN3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_P1_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_P2_CLIP, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_SPARE_2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_SPARE_3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_LPG_LTH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_LPG_GTH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_INT_CDTH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_INT_LTH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_HNEG_GN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_HPOS_GN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_LMT_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_LMT_LWB, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_LMT_UPB, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_RCDM_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_HFD_DGRD_OFST, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_HFD_DGRD_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_HFD_CDG_OFST, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_HFD_CDG_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_HFD_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, DM_HFD_CCG_TH, 4)

#else
#if EN_MEDIAN_FILTER_INPUT && EN_DM_LIGHTWEIGHT
  #define FOR_DM_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_CRS, DM_CD_SRC_BLD, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_CRS, DM_CD_KNL1, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_CRS, DM_SCDG_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_CRS, DM_CD_KNL, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_CRS, DM_CDG_RAT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_CRS, DM_CDG_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_CRS, DM_CDG_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_NAT, DM_CD_SLC, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_NAT, DM_CD_SLL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_NAT, DM_L0_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_NAT, DM_L0_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_NAT, DM_HL_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_AUG, DM_L1_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_AUG, DM_L1_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_AUG, DM_L2_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_AUG, DM_L2_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_AUG, DM_DN_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_LUMA_LUT1, DM_LM_Y0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_LUMA_LUT1, DM_LM_Y1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_LUMA_LUT1, DM_LM_Y2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_LUMA_LUT2, DM_LM_Y3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_LUMA_LUT2, DM_LM_Y4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_LUMA_LUT2, DM_LM_Y5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_SL_CTL, DM_SL_Y1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_SL_CTL, DM_SL_Y2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_SL_CTL, DM_SL_HR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_SL_CTL, DM_SL_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFTD_CTL, DM_HT_GN1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFTD_CTL, DM_HT_GN2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFTD_CTL, DM_HD_GN1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFTD_CTL, DM_HD_GN2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFTD_CTL, DM_CORE_TH1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_NR_STR, DM_XTK_RAT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_NR_STR, DM_XTK_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_NR_STR, DM_XTK_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_NR_STR, DM_N0_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_NR_STR, DM_N1_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_NR_STR, DM_N2_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_NR_ACT, DM_N0_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_NR_ACT, DM_N1_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_NR_ACT, DM_N2_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_NR_ACT, DM_NSL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_NR_ACT, DM_NGR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HF_STR, DM_HA_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_HF_STR, DM_H1_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_HF_STR, DM_H2_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_HF_STR, DM_H3_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HF_STR, DM_HI_RAT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HF_STR, DM_CORE_TH2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HF_ACT1, DM_H1_LWB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HF_ACT1, DM_H1_UPB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HF_ACT1, DM_H2_LWB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HF_ACT1, DM_H2_UPB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HF_ACT2, DM_H3_LWB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HF_ACT2, DM_H3_UPB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT2, DM_HSLR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT2, DM_HSLL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_CLIP, DM_OV_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_CLIP, DM_UN_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_CLIP, DM_CLIP_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_P1_ACT, DM_P1_LWB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_P1_ACT, DM_P1_UPB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_LR_RAT, DM_LR_RAT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFTD_CTL2, DM_HFRB_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFTD_CTL2, DM_HD_GN3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_EST_CTL, DM_P1_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_EST_CTL, DM_P2_CLIP, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_SPARE_2, DM_SPARE_2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_SPARE_3, DM_SPARE_3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INT_CTL, DM_LPG_LTH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INT_CTL, DM_LPG_GTH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INT_CTL, DM_INT_CDTH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INT_CTL, DM_INT_LTH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_EE, DM_HNEG_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_EE, DM_HPOS_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_LMT, DM_LMT_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_LMT, DM_LMT_LWB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_LMT, DM_LMT_UPB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_RCCC, DM_RCDM_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_1, DM_HFD_DGRD_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_1, DM_HFD_DGRD_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_1, DM_HFD_CDG_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_1, DM_HFD_CDG_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_2, DM_HFD_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_2, DM_HFD_CCG_TH, 4)
#elif EN_MEDIAN_FILTER_INPUT
  #define FOR_DM_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_CRS, DM_CD_SRC_BLD, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_CRS, DM_CD_KNL1, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_CRS, DM_CD_KNL, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_CRS, DM_CDG_RAT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_CRS, DM_CDG_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_CRS, DM_CDG_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_NAT, DM_CD_SLC, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_NAT, DM_CD_SLL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_NAT, DM_L0_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_NAT, DM_L0_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_NAT, DM_HL_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_AUG, DM_L1_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_AUG, DM_L1_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_AUG, DM_L2_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_AUG, DM_L2_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_AUG, DM_DN_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_LUMA_LUT1, DM_LM_Y0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_LUMA_LUT1, DM_LM_Y1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_LUMA_LUT1, DM_LM_Y2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_LUMA_LUT2, DM_LM_Y3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_LUMA_LUT2, DM_LM_Y4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_LUMA_LUT2, DM_LM_Y5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_SL_CTL, DM_SL_Y1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_SL_CTL, DM_SL_Y2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_SL_CTL, DM_SL_HR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_SL_CTL, DM_SL_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFTD_CTL, DM_HT_GN1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFTD_CTL, DM_HT_GN2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFTD_CTL, DM_HD_GN1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFTD_CTL, DM_HD_GN2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_NR_STR, DM_XTK_RAT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_NR_STR, DM_XTK_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_NR_STR, DM_XTK_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_NR_STR, DM_N0_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_NR_STR, DM_N1_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_NR_STR, DM_N2_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_NR_ACT, DM_N0_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_NR_ACT, DM_N1_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_NR_ACT, DM_N2_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_NR_ACT, DM_NSL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_NR_ACT, DM_NGR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HF_STR, DM_HA_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_HF_STR, DM_H1_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_HF_STR, DM_H2_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_HF_STR, DM_H3_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HF_STR, DM_HI_RAT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HF_ACT1, DM_H1_LWB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HF_ACT1, DM_H1_UPB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HF_ACT1, DM_H2_LWB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HF_ACT1, DM_H2_UPB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HF_ACT2, DM_H3_LWB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HF_ACT2, DM_H3_UPB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT2, DM_HSLR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT2, DM_HSLL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_CLIP, DM_OV_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_CLIP, DM_UN_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_CLIP, DM_CLIP_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_P1_ACT, DM_P1_LWB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_P1_ACT, DM_P1_UPB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFTD_CTL2, DM_HFRB_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFTD_CTL2, DM_HD_GN3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_EST_CTL, DM_P1_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_SPARE_2, DM_SPARE_2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_SPARE_3, DM_SPARE_3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INT_CTL, DM_INT_CDTH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INT_CTL, DM_INT_LTH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_EE, DM_HNEG_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_EE, DM_HPOS_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_LMT, DM_LMT_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_LMT, DM_LMT_LWB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_LMT, DM_LMT_UPB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_RCCC, DM_RCDM_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_1, DM_HFD_DGRD_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_1, DM_HFD_DGRD_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_1, DM_HFD_CDG_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_1, DM_HFD_CDG_SL, 4)
#elif EN_DM_LIGHTWEIGHT
  #define FOR_DM_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_CRS, DM_SCDG_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_CRS, DM_CD_KNL, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_CRS, DM_CDG_RAT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_CRS, DM_CDG_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_CRS, DM_CDG_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_NAT, DM_CD_SLC, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_NAT, DM_CD_SLL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_NAT, DM_L0_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_NAT, DM_L0_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_NAT, DM_HL_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_AUG, DM_L1_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_AUG, DM_L1_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_AUG, DM_L2_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_AUG, DM_L2_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_AUG, DM_DN_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_LUMA_LUT1, DM_LM_Y0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_LUMA_LUT1, DM_LM_Y1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_LUMA_LUT1, DM_LM_Y2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_LUMA_LUT2, DM_LM_Y3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_LUMA_LUT2, DM_LM_Y4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_LUMA_LUT2, DM_LM_Y5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_SL_CTL, DM_SL_Y1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_SL_CTL, DM_SL_Y2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_SL_CTL, DM_SL_HR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_SL_CTL, DM_SL_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFTD_CTL, DM_HT_GN1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFTD_CTL, DM_HT_GN2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFTD_CTL, DM_HD_GN1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFTD_CTL, DM_HD_GN2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFTD_CTL, DM_CORE_TH1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_NR_STR, DM_XTK_RAT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_NR_STR, DM_XTK_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_NR_STR, DM_XTK_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_NR_STR, DM_N0_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_NR_STR, DM_N1_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_NR_STR, DM_N2_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_NR_ACT, DM_N0_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_NR_ACT, DM_N1_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_NR_ACT, DM_N2_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_NR_ACT, DM_NSL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_NR_ACT, DM_NGR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HF_STR, DM_HA_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_HF_STR, DM_H1_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_HF_STR, DM_H2_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_HF_STR, DM_H3_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HF_STR, DM_HI_RAT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HF_STR, DM_CORE_TH2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HF_ACT1, DM_H1_LWB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HF_ACT1, DM_H1_UPB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HF_ACT1, DM_H2_LWB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HF_ACT1, DM_H2_UPB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HF_ACT2, DM_H3_LWB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HF_ACT2, DM_H3_UPB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT2, DM_HSLR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT2, DM_HSLL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_CLIP, DM_OV_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_CLIP, DM_UN_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_CLIP, DM_CLIP_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_P1_ACT, DM_P1_LWB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_P1_ACT, DM_P1_UPB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_LR_RAT, DM_LR_RAT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFTD_CTL2, DM_HFRB_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFTD_CTL2, DM_HD_GN3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_EST_CTL, DM_P1_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_EST_CTL, DM_P2_CLIP, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_SPARE_2, DM_SPARE_2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_SPARE_3, DM_SPARE_3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INT_CTL, DM_LPG_LTH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INT_CTL, DM_LPG_GTH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INT_CTL, DM_INT_CDTH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INT_CTL, DM_INT_LTH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_EE, DM_HNEG_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_EE, DM_HPOS_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_LMT, DM_LMT_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_LMT, DM_LMT_LWB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_LMT, DM_LMT_UPB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_RCCC, DM_RCDM_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_1, DM_HFD_DGRD_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_1, DM_HFD_DGRD_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_1, DM_HFD_CDG_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_1, DM_HFD_CDG_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_2, DM_HFD_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_2, DM_HFD_CCG_TH, 4)
#else
  #define FOR_DM_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_CRS, DM_CD_KNL, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_CRS, DM_CDG_RAT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_CRS, DM_CDG_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_CRS, DM_CDG_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_NAT, DM_CD_SLC, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_NAT, DM_CD_SLL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_NAT, DM_L0_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_NAT, DM_L0_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_NAT, DM_HL_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_AUG, DM_L1_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_AUG, DM_L1_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_AUG, DM_L2_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_AUG, DM_L2_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_AUG, DM_DN_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_LUMA_LUT1, DM_LM_Y0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_LUMA_LUT1, DM_LM_Y1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_LUMA_LUT1, DM_LM_Y2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_LUMA_LUT2, DM_LM_Y3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_LUMA_LUT2, DM_LM_Y4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_LUMA_LUT2, DM_LM_Y5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_SL_CTL, DM_SL_Y1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_SL_CTL, DM_SL_Y2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_SL_CTL, DM_SL_HR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_SL_CTL, DM_SL_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFTD_CTL, DM_HT_GN1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFTD_CTL, DM_HT_GN2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFTD_CTL, DM_HD_GN1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFTD_CTL, DM_HD_GN2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_NR_STR, DM_XTK_RAT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_NR_STR, DM_XTK_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_NR_STR, DM_XTK_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_NR_STR, DM_N0_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_NR_STR, DM_N1_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_NR_STR, DM_N2_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_NR_ACT, DM_N0_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_NR_ACT, DM_N1_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_NR_ACT, DM_N2_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_NR_ACT, DM_NSL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_NR_ACT, DM_NGR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HF_STR, DM_HA_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_HF_STR, DM_H1_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_HF_STR, DM_H2_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_HF_STR, DM_H3_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HF_STR, DM_HI_RAT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HF_ACT1, DM_H1_LWB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HF_ACT1, DM_H1_UPB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HF_ACT1, DM_H2_LWB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HF_ACT1, DM_H2_UPB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HF_ACT2, DM_H3_LWB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HF_ACT2, DM_H3_UPB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT2, DM_HSLR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT2, DM_HSLL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_CLIP, DM_OV_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_CLIP, DM_UN_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_CLIP, DM_CLIP_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_P1_ACT, DM_P1_LWB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_P1_ACT, DM_P1_UPB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFTD_CTL2, DM_HFRB_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFTD_CTL2, DM_HD_GN3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_EST_CTL, DM_P1_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_SPARE_2, DM_SPARE_2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_SPARE_3, DM_SPARE_3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INT_CTL, DM_INT_CDTH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INT_CTL, DM_INT_LTH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_EE, DM_HNEG_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_EE, DM_HPOS_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_LMT, DM_LMT_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_LMT, DM_LMT_LWB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_LMT, DM_LMT_UPB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, DM_RCCC, DM_RCDM_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_1, DM_HFD_DGRD_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_1, DM_HFD_DGRD_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_1, DM_HFD_CDG_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_1, DM_HFD_CDG_SL, 4)
#endif
#endif

// interpolation log
#ifndef DM_USE_META_BUFFER
  #define FOR_DM_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_CD_SRC_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_CD_KNL1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_SCDG_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_CD_KNL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_CDG_RAT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_CDG_OFST) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_CDG_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_CD_SLC) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_CD_SLL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_L0_OFST) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_L0_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_HL_OFST) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_L1_OFST) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_L1_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_L2_OFST) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_L2_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_DN_OFST) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_LM_Y0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_LM_Y1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_LM_Y2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_LM_Y3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_LM_Y4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_LM_Y5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_SL_Y1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_SL_Y2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_SL_HR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_SL_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_HT_GN1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_HT_GN2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_HD_GN1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_HD_GN2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_CORE_TH1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_XTK_RAT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_XTK_OFST) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_XTK_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_N0_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_N1_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_N2_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_N0_OFST) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_N1_OFST) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_N2_OFST) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_NSL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_NGR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_HA_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_H1_GN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_H2_GN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_H3_GN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_HI_RAT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_CORE_TH2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_H1_LWB) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_H1_UPB) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_H2_LWB) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_H2_UPB) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_H3_LWB) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_H3_UPB) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_HSLR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_HSLL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_OV_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_UN_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_CLIP_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_P1_LWB) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_P1_UPB) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_LR_RAT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_HFRB_GN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_HD_GN3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_P1_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_P2_CLIP) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_SPARE_2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_SPARE_3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_LPG_LTH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_LPG_GTH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_INT_CDTH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_INT_LTH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_HNEG_GN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_HPOS_GN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_LMT_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_LMT_LWB) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_LMT_UPB) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_RCDM_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_HFD_DGRD_OFST) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_HFD_DGRD_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_HFD_CDG_OFST) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_HFD_CDG_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_HFD_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DM_HFD_CCG_TH)
#else
#if EN_MEDIAN_FILTER_INPUT && EN_DM_LIGHTWEIGHT
  #define FOR_DM_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_CRS, DM_CD_SRC_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_CRS, DM_CD_KNL1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_CRS, DM_SCDG_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_INTP_CRS, DM_CD_KNL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_CRS, DM_CDG_RAT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_CRS, DM_CDG_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_INTP_CRS, DM_CDG_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_INTP_NAT, DM_CD_SLC) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_INTP_NAT, DM_CD_SLL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_NAT, DM_L0_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_INTP_NAT, DM_L0_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_NAT, DM_HL_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_AUG, DM_L1_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_INTP_AUG, DM_L1_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_AUG, DM_L2_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_INTP_AUG, DM_L2_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_AUG, DM_DN_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LUMA_LUT1, DM_LM_Y0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LUMA_LUT1, DM_LM_Y1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LUMA_LUT1, DM_LM_Y2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LUMA_LUT2, DM_LM_Y3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LUMA_LUT2, DM_LM_Y4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LUMA_LUT2, DM_LM_Y5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_SL_CTL, DM_SL_Y1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_SL_CTL, DM_SL_Y2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_SL_CTL, DM_SL_HR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_SL_CTL, DM_SL_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HFTD_CTL, DM_HT_GN1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HFTD_CTL, DM_HT_GN2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HFTD_CTL, DM_HD_GN1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HFTD_CTL, DM_HD_GN2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFTD_CTL, DM_CORE_TH1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_STR, DM_XTK_RAT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_STR, DM_XTK_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_STR, DM_XTK_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_STR, DM_N0_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_STR, DM_N1_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_STR, DM_N2_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_ACT, DM_N0_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_ACT, DM_N1_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_ACT, DM_N2_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_ACT, DM_NSL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_ACT, DM_NGR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_STR, DM_HA_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_STR, DM_H1_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_STR, DM_H2_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_STR, DM_H3_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_STR, DM_HI_RAT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_STR, DM_CORE_TH2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT1, DM_H1_LWB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT1, DM_H1_UPB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT1, DM_H2_LWB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT1, DM_H2_UPB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT2, DM_H3_LWB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT2, DM_H3_UPB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT2, DM_HSLR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT2, DM_HSLL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_CLIP, DM_OV_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_CLIP, DM_UN_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_CLIP, DM_CLIP_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_P1_ACT, DM_P1_LWB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_P1_ACT, DM_P1_UPB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LR_RAT, DM_LR_RAT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFTD_CTL2, DM_HFRB_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFTD_CTL2, DM_HD_GN3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_EST_CTL, DM_P1_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_EST_CTL, DM_P2_CLIP) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_SPARE_2, DM_SPARE_2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_SPARE_3, DM_SPARE_3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_INT_CTL, DM_LPG_LTH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_INT_CTL, DM_LPG_GTH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INT_CTL, DM_INT_CDTH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_INT_CTL, DM_INT_LTH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_EE, DM_HNEG_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_EE, DM_HPOS_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LMT, DM_LMT_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LMT, DM_LMT_LWB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LMT, DM_LMT_UPB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_RCCC, DM_RCDM_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_1, DM_HFD_DGRD_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_1, DM_HFD_DGRD_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_1, DM_HFD_CDG_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_1, DM_HFD_CDG_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HFD_2, DM_HFD_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_2, DM_HFD_CCG_TH)
#elif EN_MEDIAN_FILTER_INPUT
  #define FOR_DM_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_CRS, DM_CD_SRC_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_CRS, DM_CD_KNL1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_INTP_CRS, DM_CD_KNL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_CRS, DM_CDG_RAT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_CRS, DM_CDG_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_INTP_CRS, DM_CDG_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_INTP_NAT, DM_CD_SLC) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_INTP_NAT, DM_CD_SLL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_NAT, DM_L0_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_INTP_NAT, DM_L0_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_NAT, DM_HL_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_AUG, DM_L1_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_INTP_AUG, DM_L1_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_AUG, DM_L2_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_INTP_AUG, DM_L2_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_AUG, DM_DN_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LUMA_LUT1, DM_LM_Y0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LUMA_LUT1, DM_LM_Y1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LUMA_LUT1, DM_LM_Y2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LUMA_LUT2, DM_LM_Y3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LUMA_LUT2, DM_LM_Y4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LUMA_LUT2, DM_LM_Y5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_SL_CTL, DM_SL_Y1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_SL_CTL, DM_SL_Y2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_SL_CTL, DM_SL_HR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_SL_CTL, DM_SL_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HFTD_CTL, DM_HT_GN1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HFTD_CTL, DM_HT_GN2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HFTD_CTL, DM_HD_GN1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HFTD_CTL, DM_HD_GN2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_STR, DM_XTK_RAT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_STR, DM_XTK_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_STR, DM_XTK_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_STR, DM_N0_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_STR, DM_N1_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_STR, DM_N2_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_ACT, DM_N0_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_ACT, DM_N1_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_ACT, DM_N2_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_ACT, DM_NSL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_ACT, DM_NGR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_STR, DM_HA_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_STR, DM_H1_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_STR, DM_H2_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_STR, DM_H3_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_STR, DM_HI_RAT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT1, DM_H1_LWB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT1, DM_H1_UPB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT1, DM_H2_LWB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT1, DM_H2_UPB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT2, DM_H3_LWB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT2, DM_H3_UPB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT2, DM_HSLR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT2, DM_HSLL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_CLIP, DM_OV_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_CLIP, DM_UN_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_CLIP, DM_CLIP_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_P1_ACT, DM_P1_LWB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_P1_ACT, DM_P1_UPB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFTD_CTL2, DM_HFRB_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFTD_CTL2, DM_HD_GN3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_EST_CTL, DM_P1_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_SPARE_2, DM_SPARE_2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_SPARE_3, DM_SPARE_3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INT_CTL, DM_INT_CDTH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_INT_CTL, DM_INT_LTH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_EE, DM_HNEG_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_EE, DM_HPOS_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LMT, DM_LMT_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LMT, DM_LMT_LWB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LMT, DM_LMT_UPB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_RCCC, DM_RCDM_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_1, DM_HFD_DGRD_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_1, DM_HFD_DGRD_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_1, DM_HFD_CDG_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_1, DM_HFD_CDG_SL)
#elif EN_DM_LIGHTWEIGHT
  #define FOR_DM_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_CRS, DM_SCDG_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_INTP_CRS, DM_CD_KNL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_CRS, DM_CDG_RAT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_CRS, DM_CDG_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_INTP_CRS, DM_CDG_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_INTP_NAT, DM_CD_SLC) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_INTP_NAT, DM_CD_SLL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_NAT, DM_L0_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_INTP_NAT, DM_L0_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_NAT, DM_HL_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_AUG, DM_L1_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_INTP_AUG, DM_L1_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_AUG, DM_L2_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_INTP_AUG, DM_L2_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_AUG, DM_DN_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LUMA_LUT1, DM_LM_Y0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LUMA_LUT1, DM_LM_Y1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LUMA_LUT1, DM_LM_Y2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LUMA_LUT2, DM_LM_Y3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LUMA_LUT2, DM_LM_Y4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LUMA_LUT2, DM_LM_Y5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_SL_CTL, DM_SL_Y1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_SL_CTL, DM_SL_Y2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_SL_CTL, DM_SL_HR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_SL_CTL, DM_SL_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HFTD_CTL, DM_HT_GN1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HFTD_CTL, DM_HT_GN2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HFTD_CTL, DM_HD_GN1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HFTD_CTL, DM_HD_GN2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFTD_CTL, DM_CORE_TH1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_STR, DM_XTK_RAT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_STR, DM_XTK_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_STR, DM_XTK_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_STR, DM_N0_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_STR, DM_N1_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_STR, DM_N2_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_ACT, DM_N0_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_ACT, DM_N1_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_ACT, DM_N2_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_ACT, DM_NSL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_ACT, DM_NGR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_STR, DM_HA_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_STR, DM_H1_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_STR, DM_H2_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_STR, DM_H3_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_STR, DM_HI_RAT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_STR, DM_CORE_TH2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT1, DM_H1_LWB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT1, DM_H1_UPB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT1, DM_H2_LWB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT1, DM_H2_UPB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT2, DM_H3_LWB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT2, DM_H3_UPB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT2, DM_HSLR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT2, DM_HSLL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_CLIP, DM_OV_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_CLIP, DM_UN_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_CLIP, DM_CLIP_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_P1_ACT, DM_P1_LWB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_P1_ACT, DM_P1_UPB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LR_RAT, DM_LR_RAT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFTD_CTL2, DM_HFRB_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFTD_CTL2, DM_HD_GN3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_EST_CTL, DM_P1_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_EST_CTL, DM_P2_CLIP) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_SPARE_2, DM_SPARE_2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_SPARE_3, DM_SPARE_3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_INT_CTL, DM_LPG_LTH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_INT_CTL, DM_LPG_GTH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INT_CTL, DM_INT_CDTH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_INT_CTL, DM_INT_LTH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_EE, DM_HNEG_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_EE, DM_HPOS_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LMT, DM_LMT_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LMT, DM_LMT_LWB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LMT, DM_LMT_UPB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_RCCC, DM_RCDM_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_1, DM_HFD_DGRD_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_1, DM_HFD_DGRD_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_1, DM_HFD_CDG_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_1, DM_HFD_CDG_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HFD_2, DM_HFD_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_2, DM_HFD_CCG_TH)
#else
  #define FOR_DM_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_INTP_CRS, DM_CD_KNL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_CRS, DM_CDG_RAT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_CRS, DM_CDG_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_INTP_CRS, DM_CDG_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_INTP_NAT, DM_CD_SLC) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_INTP_NAT, DM_CD_SLL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_NAT, DM_L0_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_INTP_NAT, DM_L0_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_NAT, DM_HL_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_AUG, DM_L1_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_INTP_AUG, DM_L1_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_AUG, DM_L2_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_INTP_AUG, DM_L2_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INTP_AUG, DM_DN_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LUMA_LUT1, DM_LM_Y0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LUMA_LUT1, DM_LM_Y1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LUMA_LUT1, DM_LM_Y2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LUMA_LUT2, DM_LM_Y3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LUMA_LUT2, DM_LM_Y4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LUMA_LUT2, DM_LM_Y5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_SL_CTL, DM_SL_Y1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_SL_CTL, DM_SL_Y2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_SL_CTL, DM_SL_HR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_SL_CTL, DM_SL_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HFTD_CTL, DM_HT_GN1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HFTD_CTL, DM_HT_GN2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HFTD_CTL, DM_HD_GN1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HFTD_CTL, DM_HD_GN2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_STR, DM_XTK_RAT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_STR, DM_XTK_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_STR, DM_XTK_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_STR, DM_N0_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_STR, DM_N1_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_STR, DM_N2_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_ACT, DM_N0_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_ACT, DM_N1_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_ACT, DM_N2_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_ACT, DM_NSL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_NR_ACT, DM_NGR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_STR, DM_HA_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_STR, DM_H1_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_STR, DM_H2_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_STR, DM_H3_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_STR, DM_HI_RAT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT1, DM_H1_LWB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT1, DM_H1_UPB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT1, DM_H2_LWB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT1, DM_H2_UPB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT2, DM_H3_LWB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT2, DM_H3_UPB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT2, DM_HSLR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_HF_ACT2, DM_HSLL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_CLIP, DM_OV_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_CLIP, DM_UN_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_CLIP, DM_CLIP_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_P1_ACT, DM_P1_LWB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_P1_ACT, DM_P1_UPB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFTD_CTL2, DM_HFRB_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFTD_CTL2, DM_HD_GN3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_EST_CTL, DM_P1_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_SPARE_2, DM_SPARE_2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_SPARE_3, DM_SPARE_3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_INT_CTL, DM_INT_CDTH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_INT_CTL, DM_INT_LTH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_EE, DM_HNEG_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_EE, DM_HPOS_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LMT, DM_LMT_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LMT, DM_LMT_LWB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_LMT, DM_LMT_UPB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, DM_RCCC, DM_RCDM_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_1, DM_HFD_DGRD_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_1, DM_HFD_DGRD_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_1, DM_HFD_CDG_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    DM_HFD_1, DM_HFD_CDG_SL)
#endif
#endif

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
    T& rSmoothDM) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // DM settings for upper ISO, lower Zoom
    // DM settings for lower ISO, lower Zoom
    // DM settings for upper ISO, upper Zoom
    // DM settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_DM =
      mtk::isphal::GET_PROP("vendor.debug.smooth_dm.enable", 0);

    INTER_LOG_IF(DB_enable_DM,
        "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
        __FUNCTION__, \
        u4RealISO, \
        u4UpperISO, \
        u4LowerISO);
    INTER_LOG_IF(DB_enable_DM, \
        "[%s()] u4RealZoom: %d, u4UpperZoom = %d, u4LowerZoom = %d\n", \
        __FUNCTION__, \
        u4RealZoom, \
        u4UpperZoom, \
        u4LowerZoom);

    // interpolation initial
    double RATIO_ISO_lo = 0.0;
    double RATIO_ISO_up = 0.0;
    double RATIO_Zoom_lo = 0.0;
    double RATIO_Zoom_up = 0.0;

    // protection for out-of-bound
    if (u4RealISO <= u4LowerISO) {
        RATIO_ISO_lo = 1.0;
    } else if (u4RealISO >= u4UpperISO) {
        RATIO_ISO_lo = 0.0;
    } else {
        RATIO_ISO_lo = static_cast<double>(u4UpperISO - u4RealISO) /
          static_cast<double>(u4UpperISO - u4LowerISO);
    }

    RATIO_ISO_up = 1.0 - RATIO_ISO_lo;

    if (u4RealZoom <= u4LowerZoom) {
        RATIO_Zoom_lo = 1.0;
    } else if (u4RealZoom >= u4UpperZoom) {
        RATIO_Zoom_lo = 0.0;
    } else {
        RATIO_Zoom_lo = static_cast<double>(u4UpperZoom - u4RealZoom) /
          static_cast<double>(u4UpperZoom - u4LowerZoom);
    }

    RATIO_Zoom_up = 1.0 - RATIO_Zoom_lo;

    FOR_DM_ELEMENTS_INTPL(rSmoothDM, \
      rLowerLowerDM, rUpperLowerDM, \
      rLowerUpperDM, rUpperUpperDM, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_DM != 0) {
      FOR_DM_ELEMENTS_LOG(rSmoothDM, \
        rLowerLowerDM, rUpperLowerDM, \
        rLowerUpperDM, rUpperUpperDM, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_DM)
    }
}

#ifndef DM_USE_META_BUFFER
template MVOID Smooth_DM<isp_dm_Param>(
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
#else
SMOOTH_DM_META_TEMPLATE
#endif

