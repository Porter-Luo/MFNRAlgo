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
#ifndef BSS_USE_META_BUFFER
  #define FOR_BSS_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, bss_ver, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, scale_factor, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, clip_th0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, clip_th1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, clip_th2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, clip_th3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, zero_gmv, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, adf_th, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, sdf_th, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ypf_en, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ypf_fac, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ypf_adj_th, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ypf_dfmed0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ypf_dfmed1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ypf_th0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ypf_th1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ypf_th2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ypf_th3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ypf_th4, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ypf_th5, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ypf_th6, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ypf_th7, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ypf_th8, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ypf_th9, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, fd_en, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, fd_fac, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, fd_fnum, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, eye_en, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, eye_cfth, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, eye_ratio0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, eye_ratio1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, eye_fac, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FaceCVTh, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, GradThL, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, GradThH, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FaceAreaThL0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FaceAreaThL1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FaceAreaThH0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FaceAreaThH1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, APLDeltaTh0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, APLDeltaTh1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, APLDeltaTh2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, APLDeltaTh3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, APLDeltaTh4, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, APLDeltaTh5, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, APLDeltaTh6, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, APLDeltaTh7, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, APLDeltaTh8, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, APLDeltaTh9, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, APLDeltaTh10, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, APLDeltaTh11, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, APLDeltaTh12, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, APLDeltaTh13, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, APLDeltaTh14, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, APLDeltaTh15, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, APLDeltaTh16, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, APLDeltaTh17, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, APLDeltaTh18, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, APLDeltaTh19, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, APLDeltaTh20, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, APLDeltaTh21, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, APLDeltaTh22, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, APLDeltaTh23, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, APLDeltaTh24, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, APLDeltaTh25, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, APLDeltaTh26, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, APLDeltaTh27, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, APLDeltaTh28, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, APLDeltaTh29, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, APLDeltaTh30, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, APLDeltaTh31, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, APLDeltaTh32, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, GradRatioTh0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, GradRatioTh1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, GradRatioTh2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, GradRatioTh3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, GradRatioTh4, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, GradRatioTh5, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, GradRatioTh6, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, GradRatioTh7, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EyeDistThL, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EyeDistThH, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EyeMinWeight, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, MF_BSS_ACTS_CLIP_TH0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, MF_BSS_ACTS_CLIP_TH1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, MF_BSS_BLEND_ISO_ThH, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, MF_BSS_BLEND_ISO_ThL, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, MF_BSS_Sharp_min_weight, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AI_SHUTTER_MODE, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SCORE_WEIGHT0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SCORE_WEIGHT1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SCORE_WEIGHT2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SCORE_WEIGHT3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SCORE_WEIGHT4, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SCORE_WEIGHT5, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SCORE_WEIGHT6, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SCORE_WEIGHT7, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SCORE_WEIGHT8, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SCORE_WEIGHT9, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ZSL_MODE, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ZSL_SCORE_WEIGHT0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ZSL_SCORE_WEIGHT1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ZSL_SCORE_WEIGHT2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ZSL_SCORE_WEIGHT3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ZSL_SCORE_WEIGHT4, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ZSL_SCORE_WEIGHT5, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ZSL_SCORE_WEIGHT6, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ZSL_SCORE_WEIGHT7, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ZSL_SCORE_WEIGHT8, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, ZSL_SCORE_WEIGHT9, 0) \

#else
  #define FOR_BSS_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, bss_ver, bss_ver, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, scale_factor, scale_factor, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, clip_th0, clip_th0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, clip_th1, clip_th1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, clip_th2, clip_th2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, clip_th3, clip_th3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, zero_gmv, zero_gmv, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, adf_th, adf_th, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, sdf_th, sdf_th, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ypf_en, ypf_en, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ypf_fac, ypf_fac, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ypf_adj_th, ypf_adj_th, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ypf_dfmed0, ypf_dfmed0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ypf_dfmed1, ypf_dfmed1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ypf_th0, ypf_th0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ypf_th1, ypf_th1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ypf_th2, ypf_th2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ypf_th3, ypf_th3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ypf_th4, ypf_th4, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ypf_th5, ypf_th5, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ypf_th6, ypf_th6, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ypf_th7, ypf_th7, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ypf_th8, ypf_th8, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, ypf_th9, ypf_th9, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, fd_en, fd_en, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, fd_fac, fd_fac, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, fd_fnum, fd_fnum, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, eye_en, eye_en, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, eye_cfth, eye_cfth, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, eye_ratio0, eye_ratio0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, eye_ratio1, eye_ratio1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, eye_fac, eye_fac, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, bss_faceCVTh, FaceCVTh, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, bss_grad_thL, GradThL, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, bss_grad_thH, GradThH, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, faceareaThL0, FaceAreaThL0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, faceareaThL1, FaceAreaThL1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, faceareaThH0, FaceAreaThH0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, faceareaThH1, FaceAreaThH1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, apldeltaTh0, APLDeltaTh0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, apldeltaTh1, APLDeltaTh1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, apldeltaTh2, APLDeltaTh2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, apldeltaTh3, APLDeltaTh3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, apldeltaTh4, APLDeltaTh4, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, apldeltaTh5, APLDeltaTh5, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, apldeltaTh6, APLDeltaTh6, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, apldeltaTh7, APLDeltaTh7, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, apldeltaTh8, APLDeltaTh8, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, apldeltaTh9, APLDeltaTh9, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, apldeltaTh10, APLDeltaTh10, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, apldeltaTh11, APLDeltaTh11, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, apldeltaTh12, APLDeltaTh12, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, apldeltaTh13, APLDeltaTh13, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, apldeltaTh14, APLDeltaTh14, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, apldeltaTh15, APLDeltaTh15, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, apldeltaTh16, APLDeltaTh16, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, apldeltaTh17, APLDeltaTh17, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, apldeltaTh18, APLDeltaTh18, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, apldeltaTh19, APLDeltaTh19, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, apldeltaTh20, APLDeltaTh20, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, apldeltaTh21, APLDeltaTh21, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, apldeltaTh22, APLDeltaTh22, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, apldeltaTh23, APLDeltaTh23, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, apldeltaTh24, APLDeltaTh24, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, apldeltaTh25, APLDeltaTh25, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, apldeltaTh26, APLDeltaTh26, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, apldeltaTh27, APLDeltaTh27, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, apldeltaTh28, APLDeltaTh28, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, apldeltaTh29, APLDeltaTh29, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, apldeltaTh30, APLDeltaTh30, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, apldeltaTh31, APLDeltaTh31, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, apldeltaTh32, APLDeltaTh32, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, gradRatioTh0, GradRatioTh0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, gradRatioTh1, GradRatioTh1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, gradRatioTh2, GradRatioTh2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, gradRatioTh3, GradRatioTh3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, gradRatioTh4, GradRatioTh4, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, gradRatioTh5, GradRatioTh5, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, gradRatioTh6, GradRatioTh6, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, gradRatioTh7, GradRatioTh7, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, eyedistThL, EyeDistThL, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, eyedistThH, EyeDistThH, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, eyeminweight, EyeMinWeight, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    acts_clip_th0, MF_BSS_ACTS_CLIP_TH0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    acts_clip_th1, MF_BSS_ACTS_CLIP_TH1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    blend_iso_thH, MF_BSS_BLEND_ISO_ThH, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    blend_iso_thL, MF_BSS_BLEND_ISO_ThL, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    sharpness_min_weight, MF_BSS_Sharp_min_weight, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    ai_shutter_mode, AI_SHUTTER_MODE, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, score_weight0, SCORE_WEIGHT0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, score_weight1, SCORE_WEIGHT1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, score_weight2, SCORE_WEIGHT2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, score_weight3, SCORE_WEIGHT3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, score_weight4, SCORE_WEIGHT4, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, score_weight5, SCORE_WEIGHT5, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, score_weight6, SCORE_WEIGHT6, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, score_weight7, SCORE_WEIGHT7, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, score_weight8, SCORE_WEIGHT8, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, score_weight9, SCORE_WEIGHT9, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, zsl_mode, ZSL_MODE, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    zsl_score_weight0, ZSL_SCORE_WEIGHT0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    zsl_score_weight1, ZSL_SCORE_WEIGHT1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    zsl_score_weight2, ZSL_SCORE_WEIGHT2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    zsl_score_weight3, ZSL_SCORE_WEIGHT3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    zsl_score_weight4, ZSL_SCORE_WEIGHT4, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    zsl_score_weight5, ZSL_SCORE_WEIGHT5, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    zsl_score_weight6, ZSL_SCORE_WEIGHT6, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    zsl_score_weight7, ZSL_SCORE_WEIGHT7, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    zsl_score_weight8, ZSL_SCORE_WEIGHT8, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    zsl_score_weight9, ZSL_SCORE_WEIGHT9, 0) \

#endif

// interpolation log
#ifndef BSS_USE_META_BUFFER
  #define FOR_BSS_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, bss_ver) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, scale_factor) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, clip_th0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, clip_th1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, clip_th2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, clip_th3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, zero_gmv) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, adf_th) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, sdf_th) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ypf_en) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ypf_fac) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ypf_adj_th) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ypf_dfmed0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ypf_dfmed1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ypf_th0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ypf_th1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ypf_th2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ypf_th3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ypf_th4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ypf_th5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ypf_th6) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ypf_th7) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ypf_th8) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ypf_th9) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, fd_en) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, fd_fac) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, fd_fnum) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, eye_en) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, eye_cfth) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, eye_ratio0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, eye_ratio1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, eye_fac) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FaceCVTh) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, GradThL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, GradThH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FaceAreaThL0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FaceAreaThL1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FaceAreaThH0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FaceAreaThH1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, APLDeltaTh0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, APLDeltaTh1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, APLDeltaTh2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, APLDeltaTh3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, APLDeltaTh4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, APLDeltaTh5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, APLDeltaTh6) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, APLDeltaTh7) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, APLDeltaTh8) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, APLDeltaTh9) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, APLDeltaTh10) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, APLDeltaTh11) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, APLDeltaTh12) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, APLDeltaTh13) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, APLDeltaTh14) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, APLDeltaTh15) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, APLDeltaTh16) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, APLDeltaTh17) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, APLDeltaTh18) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, APLDeltaTh19) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, APLDeltaTh20) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, APLDeltaTh21) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, APLDeltaTh22) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, APLDeltaTh23) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, APLDeltaTh24) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, APLDeltaTh25) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, APLDeltaTh26) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, APLDeltaTh27) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, APLDeltaTh28) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, APLDeltaTh29) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, APLDeltaTh30) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, APLDeltaTh31) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, APLDeltaTh32) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, GradRatioTh0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, GradRatioTh1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, GradRatioTh2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, GradRatioTh3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, GradRatioTh4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, GradRatioTh5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, GradRatioTh6) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, GradRatioTh7) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EyeDistThL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EyeDistThH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EyeMinWeight) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, MF_BSS_ACTS_CLIP_TH0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, MF_BSS_ACTS_CLIP_TH1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, MF_BSS_BLEND_ISO_ThH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, MF_BSS_BLEND_ISO_ThL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, MF_BSS_Sharp_min_weight) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AI_SHUTTER_MODE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SCORE_WEIGHT0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SCORE_WEIGHT1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SCORE_WEIGHT2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SCORE_WEIGHT3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SCORE_WEIGHT4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SCORE_WEIGHT5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SCORE_WEIGHT6) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SCORE_WEIGHT7) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SCORE_WEIGHT8) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SCORE_WEIGHT9) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ZSL_MODE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ZSL_SCORE_WEIGHT0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ZSL_SCORE_WEIGHT1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ZSL_SCORE_WEIGHT2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ZSL_SCORE_WEIGHT3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ZSL_SCORE_WEIGHT4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ZSL_SCORE_WEIGHT5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ZSL_SCORE_WEIGHT6) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ZSL_SCORE_WEIGHT7) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ZSL_SCORE_WEIGHT8) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, ZSL_SCORE_WEIGHT9) \

#else
  #define FOR_BSS_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, bss_ver, bss_ver) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, scale_factor, scale_factor) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, clip_th0, clip_th0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, clip_th1, clip_th1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, clip_th2, clip_th2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, clip_th3, clip_th3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, zero_gmv, zero_gmv) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, adf_th, adf_th) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, sdf_th, sdf_th) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ypf_en, ypf_en) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ypf_fac, ypf_fac) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ypf_adj_th, ypf_adj_th) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ypf_dfmed0, ypf_dfmed0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ypf_dfmed1, ypf_dfmed1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ypf_th0, ypf_th0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ypf_th1, ypf_th1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ypf_th2, ypf_th2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ypf_th3, ypf_th3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ypf_th4, ypf_th4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ypf_th5, ypf_th5) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ypf_th6, ypf_th6) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ypf_th7, ypf_th7) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ypf_th8, ypf_th8) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ypf_th9, ypf_th9) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, fd_en, fd_en) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, fd_fac, fd_fac) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, fd_fnum, fd_fnum) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, eye_en, eye_en) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, eye_cfth, eye_cfth) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, eye_ratio0, eye_ratio0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, eye_ratio1, eye_ratio1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, eye_fac, eye_fac) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, bss_faceCVTh, FaceCVTh) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, bss_grad_thL, GradThL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, bss_grad_thH, GradThH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, faceareaThL0, FaceAreaThL0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, faceareaThL1, FaceAreaThL1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, faceareaThH0, FaceAreaThH0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, faceareaThH1, FaceAreaThH1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, apldeltaTh0, APLDeltaTh0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, apldeltaTh1, APLDeltaTh1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, apldeltaTh2, APLDeltaTh2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, apldeltaTh3, APLDeltaTh3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, apldeltaTh4, APLDeltaTh4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, apldeltaTh5, APLDeltaTh5) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, apldeltaTh6, APLDeltaTh6) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, apldeltaTh7, APLDeltaTh7) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, apldeltaTh8, APLDeltaTh8) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, apldeltaTh9, APLDeltaTh9) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, apldeltaTh10, APLDeltaTh10) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, apldeltaTh11, APLDeltaTh11) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, apldeltaTh12, APLDeltaTh12) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, apldeltaTh13, APLDeltaTh13) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, apldeltaTh14, APLDeltaTh14) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, apldeltaTh15, APLDeltaTh15) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, apldeltaTh16, APLDeltaTh16) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, apldeltaTh17, APLDeltaTh17) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, apldeltaTh18, APLDeltaTh18) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, apldeltaTh19, APLDeltaTh19) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, apldeltaTh20, APLDeltaTh20) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, apldeltaTh21, APLDeltaTh21) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, apldeltaTh22, APLDeltaTh22) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, apldeltaTh23, APLDeltaTh23) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, apldeltaTh24, APLDeltaTh24) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, apldeltaTh25, APLDeltaTh25) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, apldeltaTh26, APLDeltaTh26) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, apldeltaTh27, APLDeltaTh27) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, apldeltaTh28, APLDeltaTh28) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, apldeltaTh29, APLDeltaTh29) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, apldeltaTh30, APLDeltaTh30) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, apldeltaTh31, APLDeltaTh31) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, apldeltaTh32, APLDeltaTh32) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, gradRatioTh0, GradRatioTh0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, gradRatioTh1, GradRatioTh1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, gradRatioTh2, GradRatioTh2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, gradRatioTh3, GradRatioTh3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, gradRatioTh4, GradRatioTh4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, gradRatioTh5, GradRatioTh5) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, gradRatioTh6, GradRatioTh6) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, gradRatioTh7, GradRatioTh7) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, eyedistThL, EyeDistThL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, eyedistThH, EyeDistThH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, eyeminweight, EyeMinWeight) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    acts_clip_th0, MF_BSS_ACTS_CLIP_TH0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    acts_clip_th1, MF_BSS_ACTS_CLIP_TH1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    blend_iso_thH, MF_BSS_BLEND_ISO_ThH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    blend_iso_thL, MF_BSS_BLEND_ISO_ThL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    sharpness_min_weight, MF_BSS_Sharp_min_weight) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, ai_shutter_mode, AI_SHUTTER_MODE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, score_weight0, SCORE_WEIGHT0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, score_weight1, SCORE_WEIGHT1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, score_weight2, SCORE_WEIGHT2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, score_weight3, SCORE_WEIGHT3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, score_weight4, SCORE_WEIGHT4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, score_weight5, SCORE_WEIGHT5) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, score_weight6, SCORE_WEIGHT6) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, score_weight7, SCORE_WEIGHT7) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, score_weight8, SCORE_WEIGHT8) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, score_weight9, SCORE_WEIGHT9) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, zsl_mode, ZSL_MODE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    zsl_score_weight0, ZSL_SCORE_WEIGHT0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    zsl_score_weight1, ZSL_SCORE_WEIGHT1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    zsl_score_weight2, ZSL_SCORE_WEIGHT2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    zsl_score_weight3, ZSL_SCORE_WEIGHT3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    zsl_score_weight4, ZSL_SCORE_WEIGHT4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    zsl_score_weight5, ZSL_SCORE_WEIGHT5) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    zsl_score_weight6, ZSL_SCORE_WEIGHT6) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    zsl_score_weight7, ZSL_SCORE_WEIGHT7) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    zsl_score_weight8, ZSL_SCORE_WEIGHT8) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    zsl_score_weight9, ZSL_SCORE_WEIGHT9) \

#endif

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
    T& rSmoothBSS) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // BSS settings for upper ISO, lower Zoom
    // BSS settings for lower ISO, lower Zoom
    // BSS settings for upper ISO, upper Zoom
    // BSS settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_BSS =
      mtk::isphal::GET_PROP("vendor.debug.smooth_bss.enable", 0);

    INTER_LOG_IF(DB_enable_BSS,
        "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
        __FUNCTION__, \
        u4RealISO, \
        u4UpperISO, \
        u4LowerISO);

    // interpolation initial
    double RATIO_ISO_lo = 0.0;
    double RATIO_ISO_up = 0.0;
    double RATIO_Zoom_lo = 1.0;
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

    FOR_BSS_ELEMENTS_INTPL(rSmoothBSS, \
      rLowerLowerBSS, rUpperLowerBSS, \
      rLowerUpperBSS, rUpperUpperBSS, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_BSS != 0) {
      FOR_BSS_ELEMENTS_LOG(rSmoothBSS, \
        rLowerLowerBSS, rUpperLowerBSS, \
        rLowerUpperBSS, rUpperUpperBSS, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_BSS)
    }
}

#ifndef BSS_USE_META_BUFFER
template MVOID Smooth_BSS<isp_bss_Param>(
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
#else
SMOOTH_BSS_META_TEMPLATE
#endif
