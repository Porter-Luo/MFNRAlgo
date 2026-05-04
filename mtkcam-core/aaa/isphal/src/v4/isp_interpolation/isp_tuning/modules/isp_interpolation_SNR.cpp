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
#ifndef FW_CSSNR_USE_META_BUFFER
  #define FOR_FW_CSSNR_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_EN, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_GLOBAL_GAIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CLASS1, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_GAIN1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THH1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THL1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CLASS2, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_GAIN2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THH2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THL2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CLASS3, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_GAIN3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THH3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THL3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CLASS4, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_GAIN4, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THH4, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THL4, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CLASS5, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_GAIN5, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THH5, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THL5, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CLASS6, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_GAIN6, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THH6, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THL6, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CLASS7, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_GAIN7, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THH7, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THL7, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CLASS8, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_GAIN8, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THH8, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THL8, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CLASS9, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_GAIN9, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THH9, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THL9, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CLASS10, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_GAIN10, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THH10, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THL10, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CLASS11, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_GAIN11, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THH11, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THL11, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CLASS12, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_GAIN12, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THH12, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THL12, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CLASS13, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_GAIN13, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THH13, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THL13, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CLASS14, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_GAIN14, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THH14, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THL14, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CLASS15, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_GAIN15, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THH15, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THL15, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CLASS16, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_GAIN16, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THH16, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THL16, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM1_RSV1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM1_RSV2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM1_RSV3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM1_RSV4, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM1_RSV5, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM1_RSV6, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM1_RSV7, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM1_RSV8, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM1_RSV9, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM1_RSV10, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM1_RSV11, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM1_RSV12, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM1_RSV13, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM1_RSV14, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM1_RSV15, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM1_RSV16, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM2_RSV1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM2_RSV2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM2_RSV3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM2_RSV4, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM2_RSV5, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM2_RSV6, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM2_RSV7, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM2_RSV8, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM2_RSV9, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM2_RSV10, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM2_RSV11, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM2_RSV12, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM2_RSV13, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM2_RSV14, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM2_RSV15, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM2_RSV16, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM3_RSV1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM3_RSV2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM3_RSV3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM3_RSV4, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM3_RSV5, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM3_RSV6, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM3_RSV7, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM3_RSV8, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM3_RSV9, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM3_RSV10, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM3_RSV11, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM3_RSV12, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM3_RSV13, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM3_RSV14, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM3_RSV15, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSSNR_SEGM3_RSV16, 0) \

#else
  #define FOR_FW_CSSNR_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_CSSNR_CTL, FW_CSSNR_EN, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_GLOBAL_GAIN, FW_CSSNR_GLOBAL_GAIN, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS1, FW_CSSNR_SEGM_CLASS1, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS1, FW_CSSNR_SEGM_GAIN1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS1, FW_CSSNR_SEGM_CV_THH1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS1, FW_CSSNR_SEGM_CV_THL1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS2, FW_CSSNR_SEGM_CLASS2, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS2, FW_CSSNR_SEGM_GAIN2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS2, FW_CSSNR_SEGM_CV_THH2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS2, FW_CSSNR_SEGM_CV_THL2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS3, FW_CSSNR_SEGM_CLASS3, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS3, FW_CSSNR_SEGM_GAIN3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS3, FW_CSSNR_SEGM_CV_THH3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS3, FW_CSSNR_SEGM_CV_THL3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS4, FW_CSSNR_SEGM_CLASS4, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS4, FW_CSSNR_SEGM_GAIN4, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS4, FW_CSSNR_SEGM_CV_THH4, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS4, FW_CSSNR_SEGM_CV_THL4, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS5, FW_CSSNR_SEGM_CLASS5, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS5, FW_CSSNR_SEGM_GAIN5, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS5, FW_CSSNR_SEGM_CV_THH5, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS5, FW_CSSNR_SEGM_CV_THL5, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS6, FW_CSSNR_SEGM_CLASS6, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS6, FW_CSSNR_SEGM_GAIN6, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS6, FW_CSSNR_SEGM_CV_THH6, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS6, FW_CSSNR_SEGM_CV_THL6, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS7, FW_CSSNR_SEGM_CLASS7, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS7, FW_CSSNR_SEGM_GAIN7, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS7, FW_CSSNR_SEGM_CV_THH7, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS7, FW_CSSNR_SEGM_CV_THL7, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS8, FW_CSSNR_SEGM_CLASS8, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS8, FW_CSSNR_SEGM_GAIN8, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS8, FW_CSSNR_SEGM_CV_THH8, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS8, FW_CSSNR_SEGM_CV_THL8, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS9, FW_CSSNR_SEGM_CLASS9, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS9, FW_CSSNR_SEGM_GAIN9, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS9, FW_CSSNR_SEGM_CV_THH9, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS9, FW_CSSNR_SEGM_CV_THL9, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS10, FW_CSSNR_SEGM_CLASS10, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS10, FW_CSSNR_SEGM_GAIN10, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS10, FW_CSSNR_SEGM_CV_THH10, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS10, FW_CSSNR_SEGM_CV_THL10, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS11, FW_CSSNR_SEGM_CLASS11, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS11, FW_CSSNR_SEGM_GAIN11, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS11, FW_CSSNR_SEGM_CV_THH11, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS11, FW_CSSNR_SEGM_CV_THL11, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS12, FW_CSSNR_SEGM_CLASS12, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS12, FW_CSSNR_SEGM_GAIN12, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS12, FW_CSSNR_SEGM_CV_THH12, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS12, FW_CSSNR_SEGM_CV_THL12, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS13, FW_CSSNR_SEGM_CLASS13, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS13, FW_CSSNR_SEGM_GAIN13, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS13, FW_CSSNR_SEGM_CV_THH13, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS13, FW_CSSNR_SEGM_CV_THL13, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS14, FW_CSSNR_SEGM_CLASS14, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS14, FW_CSSNR_SEGM_GAIN14, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS14, FW_CSSNR_SEGM_CV_THH14, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS14, FW_CSSNR_SEGM_CV_THL14, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS15, FW_CSSNR_SEGM_CLASS15, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS15, FW_CSSNR_SEGM_GAIN15, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS15, FW_CSSNR_SEGM_CV_THH15, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS15, FW_CSSNR_SEGM_CV_THL15, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS16, FW_CSSNR_SEGM_CLASS16, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS16, FW_CSSNR_SEGM_GAIN16, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS16, FW_CSSNR_SEGM_CV_THH16, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS16, FW_CSSNR_SEGM_CV_THL16, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM1_RSVG1, FW_CSSNR_SEGM1_RSV1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM1_RSVG1, FW_CSSNR_SEGM1_RSV2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM1_RSVG1, FW_CSSNR_SEGM1_RSV3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM1_RSVG1, FW_CSSNR_SEGM1_RSV4, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM1_RSVG2, FW_CSSNR_SEGM1_RSV5, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM1_RSVG2, FW_CSSNR_SEGM1_RSV6, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM1_RSVG2, FW_CSSNR_SEGM1_RSV7, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM1_RSVG2, FW_CSSNR_SEGM1_RSV8, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM1_RSVG3, FW_CSSNR_SEGM1_RSV9, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM1_RSVG3, FW_CSSNR_SEGM1_RSV10, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM1_RSVG3, FW_CSSNR_SEGM1_RSV11, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM1_RSVG3, FW_CSSNR_SEGM1_RSV12, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM1_RSVG4, FW_CSSNR_SEGM1_RSV13, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM1_RSVG4, FW_CSSNR_SEGM1_RSV14, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM1_RSVG4, FW_CSSNR_SEGM1_RSV15, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM1_RSVG4, FW_CSSNR_SEGM1_RSV16, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM2_RSVG1, FW_CSSNR_SEGM2_RSV1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM2_RSVG1, FW_CSSNR_SEGM2_RSV2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM2_RSVG1, FW_CSSNR_SEGM2_RSV3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM2_RSVG1, FW_CSSNR_SEGM2_RSV4, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM2_RSVG2, FW_CSSNR_SEGM2_RSV5, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM2_RSVG2, FW_CSSNR_SEGM2_RSV6, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM2_RSVG2, FW_CSSNR_SEGM2_RSV7, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM2_RSVG2, FW_CSSNR_SEGM2_RSV8, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM2_RSVG3, FW_CSSNR_SEGM2_RSV9, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM2_RSVG3, FW_CSSNR_SEGM2_RSV10, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM2_RSVG3, FW_CSSNR_SEGM2_RSV11, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM2_RSVG3, FW_CSSNR_SEGM2_RSV12, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSVG4, FW_CSSNR_SEGM2_RSV13, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSVG4, FW_CSSNR_SEGM2_RSV14, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSVG4, FW_CSSNR_SEGM2_RSV15, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSVG4, FW_CSSNR_SEGM2_RSV16, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSV1, FW_CSSNR_SEGM3_RSV1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSV2, FW_CSSNR_SEGM3_RSV2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSV3, FW_CSSNR_SEGM3_RSV3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSV4, FW_CSSNR_SEGM3_RSV4, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSV5, FW_CSSNR_SEGM3_RSV5, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSV6, FW_CSSNR_SEGM3_RSV6, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSV7, FW_CSSNR_SEGM3_RSV7, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSV8, FW_CSSNR_SEGM3_RSV8, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSV9, FW_CSSNR_SEGM3_RSV9, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSV10, FW_CSSNR_SEGM3_RSV10, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSV11, FW_CSSNR_SEGM3_RSV11, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSV12, FW_CSSNR_SEGM3_RSV12, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSV13, FW_CSSNR_SEGM3_RSV13, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSV14, FW_CSSNR_SEGM3_RSV14, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSV15, FW_CSSNR_SEGM3_RSV15, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSV16, FW_CSSNR_SEGM3_RSV16, 0) \

#endif

// interpolation log
#ifndef FW_CSSNR_USE_META_BUFFER
  #define FOR_FW_CSSNR_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_GLOBAL_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CLASS1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_GAIN1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THH1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THL1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CLASS2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_GAIN2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THH2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THL2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CLASS3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_GAIN3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THH3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THL3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CLASS4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_GAIN4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THH4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THL4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CLASS5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_GAIN5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THH5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THL5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CLASS6) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_GAIN6) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THH6) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THL6) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CLASS7) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_GAIN7) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THH7) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THL7) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CLASS8) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_GAIN8) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THH8) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THL8) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CLASS9) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_GAIN9) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THH9) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THL9) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CLASS10) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_GAIN10) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THH10) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THL10) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CLASS11) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_GAIN11) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THH11) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THL11) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CLASS12) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_GAIN12) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THH12) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THL12) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CLASS13) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_GAIN13) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THH13) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THL13) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CLASS14) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_GAIN14) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THH14) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THL14) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CLASS15) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_GAIN15) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THH15) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THL15) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CLASS16) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_GAIN16) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THH16) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM_CV_THL16) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM1_RSV1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM1_RSV2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM1_RSV3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM1_RSV4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM1_RSV5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM1_RSV6) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM1_RSV7) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM1_RSV8) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM1_RSV9) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM1_RSV10) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM1_RSV11) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM1_RSV12) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM1_RSV13) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM1_RSV14) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM1_RSV15) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM1_RSV16) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM2_RSV1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM2_RSV2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM2_RSV3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM2_RSV4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM2_RSV5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM2_RSV6) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM2_RSV7) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM2_RSV8) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM2_RSV9) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM2_RSV10) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM2_RSV11) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM2_RSV12) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM2_RSV13) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM2_RSV14) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM2_RSV15) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM2_RSV16) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM3_RSV1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM3_RSV2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM3_RSV3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM3_RSV4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM3_RSV5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM3_RSV6) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM3_RSV7) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM3_RSV8) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM3_RSV9) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM3_RSV10) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM3_RSV11) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM3_RSV12) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM3_RSV13) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM3_RSV14) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM3_RSV15) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSSNR_SEGM3_RSV16) \

#else
  #define FOR_FW_CSSNR_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_CSSNR_CTL, FW_CSSNR_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_GLOBAL_GAIN, FW_CSSNR_GLOBAL_GAIN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS1, FW_CSSNR_SEGM_CLASS1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS1, FW_CSSNR_SEGM_GAIN1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS1, FW_CSSNR_SEGM_CV_THH1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS1, FW_CSSNR_SEGM_CV_THL1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS2, FW_CSSNR_SEGM_CLASS2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS2, FW_CSSNR_SEGM_GAIN2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS2, FW_CSSNR_SEGM_CV_THH2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS2, FW_CSSNR_SEGM_CV_THL2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS3, FW_CSSNR_SEGM_CLASS3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS3, FW_CSSNR_SEGM_GAIN3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS3, FW_CSSNR_SEGM_CV_THH3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS3, FW_CSSNR_SEGM_CV_THL3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS4, FW_CSSNR_SEGM_CLASS4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS4, FW_CSSNR_SEGM_GAIN4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS4, FW_CSSNR_SEGM_CV_THH4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS4, FW_CSSNR_SEGM_CV_THL4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS5, FW_CSSNR_SEGM_CLASS5) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS5, FW_CSSNR_SEGM_GAIN5) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS5, FW_CSSNR_SEGM_CV_THH5) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS5, FW_CSSNR_SEGM_CV_THL5) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS6, FW_CSSNR_SEGM_CLASS6) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS6, FW_CSSNR_SEGM_GAIN6) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS6, FW_CSSNR_SEGM_CV_THH6) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS6, FW_CSSNR_SEGM_CV_THL6) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS7, FW_CSSNR_SEGM_CLASS7) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS7, FW_CSSNR_SEGM_GAIN7) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS7, FW_CSSNR_SEGM_CV_THH7) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS7, FW_CSSNR_SEGM_CV_THL7) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS8, FW_CSSNR_SEGM_CLASS8) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS8, FW_CSSNR_SEGM_GAIN8) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS8, FW_CSSNR_SEGM_CV_THH8) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS8, FW_CSSNR_SEGM_CV_THL8) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS9, FW_CSSNR_SEGM_CLASS9) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS9, FW_CSSNR_SEGM_GAIN9) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS9, FW_CSSNR_SEGM_CV_THH9) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS9, FW_CSSNR_SEGM_CV_THL9) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS10, FW_CSSNR_SEGM_CLASS10) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS10, FW_CSSNR_SEGM_GAIN10) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS10, FW_CSSNR_SEGM_CV_THH10) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS10, FW_CSSNR_SEGM_CV_THL10) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS11, FW_CSSNR_SEGM_CLASS11) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS11, FW_CSSNR_SEGM_GAIN11) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS11, FW_CSSNR_SEGM_CV_THH11) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS11, FW_CSSNR_SEGM_CV_THL11) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS12, FW_CSSNR_SEGM_CLASS12) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS12, FW_CSSNR_SEGM_GAIN12) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS12, FW_CSSNR_SEGM_CV_THH12) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS12, FW_CSSNR_SEGM_CV_THL12) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS13, FW_CSSNR_SEGM_CLASS13) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS13, FW_CSSNR_SEGM_GAIN13) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS13, FW_CSSNR_SEGM_CV_THH13) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS13, FW_CSSNR_SEGM_CV_THL13) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS14, FW_CSSNR_SEGM_CLASS14) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS14, FW_CSSNR_SEGM_GAIN14) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS14, FW_CSSNR_SEGM_CV_THH14) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS14, FW_CSSNR_SEGM_CV_THL14) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS15, FW_CSSNR_SEGM_CLASS15) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS15, FW_CSSNR_SEGM_GAIN15) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS15, FW_CSSNR_SEGM_CV_THH15) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS15, FW_CSSNR_SEGM_CV_THL15) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS16, FW_CSSNR_SEGM_CLASS16) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS16, FW_CSSNR_SEGM_GAIN16) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS16, FW_CSSNR_SEGM_CV_THH16) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM_CLASS16, FW_CSSNR_SEGM_CV_THL16) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM1_RSVG1, FW_CSSNR_SEGM1_RSV1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM1_RSVG1, FW_CSSNR_SEGM1_RSV2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM1_RSVG1, FW_CSSNR_SEGM1_RSV3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM1_RSVG1, FW_CSSNR_SEGM1_RSV4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM1_RSVG2, FW_CSSNR_SEGM1_RSV5) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM1_RSVG2, FW_CSSNR_SEGM1_RSV6) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM1_RSVG2, FW_CSSNR_SEGM1_RSV7) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM1_RSVG2, FW_CSSNR_SEGM1_RSV8) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM1_RSVG3, FW_CSSNR_SEGM1_RSV9) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM1_RSVG3, FW_CSSNR_SEGM1_RSV10) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM1_RSVG3, FW_CSSNR_SEGM1_RSV11) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM1_RSVG3, FW_CSSNR_SEGM1_RSV12) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM1_RSVG4, FW_CSSNR_SEGM1_RSV13) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM1_RSVG4, FW_CSSNR_SEGM1_RSV14) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM1_RSVG4, FW_CSSNR_SEGM1_RSV15) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM1_RSVG4, FW_CSSNR_SEGM1_RSV16) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM2_RSVG1, FW_CSSNR_SEGM2_RSV1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM2_RSVG1, FW_CSSNR_SEGM2_RSV2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM2_RSVG1, FW_CSSNR_SEGM2_RSV3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM2_RSVG1, FW_CSSNR_SEGM2_RSV4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM2_RSVG2, FW_CSSNR_SEGM2_RSV5) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM2_RSVG2, FW_CSSNR_SEGM2_RSV6) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM2_RSVG2, FW_CSSNR_SEGM2_RSV7) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM2_RSVG2, FW_CSSNR_SEGM2_RSV8) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM2_RSVG3, FW_CSSNR_SEGM2_RSV9) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM2_RSVG3, FW_CSSNR_SEGM2_RSV10) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM2_RSVG3, FW_CSSNR_SEGM2_RSV11) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM2_RSVG3, FW_CSSNR_SEGM2_RSV12) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSVG4, FW_CSSNR_SEGM2_RSV13) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSVG4, FW_CSSNR_SEGM2_RSV14) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSVG4, FW_CSSNR_SEGM2_RSV15) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSVG4, FW_CSSNR_SEGM2_RSV16) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSV1, FW_CSSNR_SEGM3_RSV1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSV2, FW_CSSNR_SEGM3_RSV2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSV3, FW_CSSNR_SEGM3_RSV3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSV4, FW_CSSNR_SEGM3_RSV4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSV5, FW_CSSNR_SEGM3_RSV5) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSV6, FW_CSSNR_SEGM3_RSV6) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSV7, FW_CSSNR_SEGM3_RSV7) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSV8, FW_CSSNR_SEGM3_RSV8) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSV9, FW_CSSNR_SEGM3_RSV9) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSV10, FW_CSSNR_SEGM3_RSV10) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSV11, FW_CSSNR_SEGM3_RSV11) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSV12, FW_CSSNR_SEGM3_RSV12) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSV13, FW_CSSNR_SEGM3_RSV13) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSV14, FW_CSSNR_SEGM3_RSV14) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSV15, FW_CSSNR_SEGM3_RSV15) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSSNR_SEGM3_RSV16, FW_CSSNR_SEGM3_RSV16) \

#endif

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
    T& rSmoothFW_CSSNR) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // FW_CSSNR settings for upper ISO, lower Zoom
    // FW_CSSNR settings for lower ISO, lower Zoom
    // FW_CSSNR settings for upper ISO, upper Zoom
    // FW_CSSNR settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_FW_CSSNR =
      mtk::isphal::GET_PROP("vendor.debug.smooth_fwcssnr.enable", 0);

    INTER_LOG_IF(DB_enable_FW_CSSNR,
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

    FOR_FW_CSSNR_ELEMENTS_INTPL(rSmoothFW_CSSNR, \
      rLowerLowerFW_CSSNR, rUpperLowerFW_CSSNR, \
      rLowerUpperFW_CSSNR, rUpperUpperFW_CSSNR, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_FW_CSSNR != 0) {
      FOR_FW_CSSNR_ELEMENTS_LOG(rSmoothFW_CSSNR, \
        rLowerLowerFW_CSSNR, rUpperLowerFW_CSSNR, \
        rLowerUpperFW_CSSNR, rUpperUpperFW_CSSNR, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_FW_CSSNR)
    }
}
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
    T& rSmoothSNR) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // SNR settings for upper ISO, lower Zoom
    // SNR settings for lower ISO, lower Zoom
    // SNR settings for upper ISO, upper Zoom
    // SNR settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_SNR =
      mtk::isphal::GET_PROP("vendor.debug.smooth_snr.enable", 0);

    INTER_LOG_IF(DB_enable_SNR, \
                "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
                __FUNCTION__, \
                u4RealISO, \
                u4UpperISO, \
                u4LowerISO);
    INTER_LOG_IF(DB_enable_SNR, \
                "[%s()] u4RealZoom: %d, u4UpperZoom = %d, u4LowerZoom = %d\n", \
                __FUNCTION__, \
                u4RealZoom, \
                u4UpperZoom, \
                u4LowerZoom);

    // _L_L = Low ISO Low Zoom, _L_U = Low ISO Up Zoom,
    // _U_L = Up ISO Low Zoom, _U_U = Up ISO Up Zoom
    double RATIO_ISO_lo = 0;
    double RATIO_ISO_up = 0;
    double RATIO_Zoom_lo = 0;
    double RATIO_Zoom_up = 0;

    // protection for out-of-bound
    if (u4RealISO <= u4LowerISO) {
        RATIO_ISO_lo = 1;
    } else if (u4RealISO >= u4UpperISO) {
        RATIO_ISO_lo = 0;
    } else {
        RATIO_ISO_lo = static_cast<double>(u4UpperISO - u4RealISO) /
          static_cast<double>(u4UpperISO - u4LowerISO);
    }

    RATIO_ISO_up = 1.0 - RATIO_ISO_lo;

    if (u4RealZoom <= u4LowerZoom) {
        RATIO_Zoom_lo = 1;
    } else if (u4RealZoom >= u4UpperZoom) {
        RATIO_Zoom_lo = 0;
    } else {
        RATIO_Zoom_lo = static_cast<double>(u4UpperZoom - u4RealZoom) /
          static_cast<double>(u4UpperZoom - u4LowerZoom);
    }

    RATIO_Zoom_up = 1.0 - RATIO_Zoom_lo;

    // pre load value assignment
    #ifndef SNR_USE_META_BUFFER
MINT32 SNR_Y_CPX8 =\
rSmoothSNR.SNR_Y_CPX8;
MINT32 SNR_Y_CPX7 =\
rSmoothSNR.SNR_Y_CPX7;
MINT32 SNR_Y_CPX6 =\
rSmoothSNR.SNR_Y_CPX6;
MINT32 SNR_Y_CPX5 =\
rSmoothSNR.SNR_Y_CPX5;
MINT32 SNR_Y_CPX4 =\
rSmoothSNR.SNR_Y_CPX4;
MINT32 SNR_Y_CPX3 =\
rSmoothSNR.SNR_Y_CPX3;
MINT32 SNR_Y_CPX2 =\
rSmoothSNR.SNR_Y_CPX2;
MINT32 SNR_Y_CPX1 =\
rSmoothSNR.SNR_Y_CPX1;
MINT32 SNR_Y_SCALE_CPY8 =\
rSmoothSNR.SNR_Y_SCALE_CPY8;
MINT32 SNR_Y_SCALE_CPY7 =\
rSmoothSNR.SNR_Y_SCALE_CPY7;
MINT32 SNR_Y_SCALE_CPY6 =\
rSmoothSNR.SNR_Y_SCALE_CPY6;
MINT32 SNR_Y_SCALE_CPY5 =\
rSmoothSNR.SNR_Y_SCALE_CPY5;
MINT32 SNR_Y_SCALE_CPY4 =\
rSmoothSNR.SNR_Y_SCALE_CPY4;
MINT32 SNR_Y_SCALE_CPY3 =\
rSmoothSNR.SNR_Y_SCALE_CPY3;
MINT32 SNR_Y_SCALE_CPY2 =\
rSmoothSNR.SNR_Y_SCALE_CPY2;
MINT32 SNR_Y_SCALE_CPY1 =\
rSmoothSNR.SNR_Y_SCALE_CPY1;
MINT32 SNR_Y_SCALE_CPY0 =\
rSmoothSNR.SNR_Y_SCALE_CPY0;
MINT32 SNR_SLK_X3 =\
rSmoothSNR.SNR_SLK_X3;
MINT32 SNR_SLK_X2 =\
rSmoothSNR.SNR_SLK_X2;
MINT32 SNR_SLK_X1 =\
rSmoothSNR.SNR_SLK_X1;
MINT32 SNR_SLK_GAIN3 =\
rSmoothSNR.SNR_SLK_GAIN3;
MINT32 SNR_SLK_GAIN2 =\
rSmoothSNR.SNR_SLK_GAIN2;
MINT32 SNR_SLK_GAIN1 =\
rSmoothSNR.SNR_SLK_GAIN1;
MINT32 SNR_SLK_GAIN0 =\
rSmoothSNR.SNR_SLK_GAIN0;
MINT32 SNR_Y_HF_ACT_Y4 =\
rSmoothSNR.SNR_Y_HF_ACT_Y4;
MINT32 SNR_Y_HF_ACT_Y3 =\
rSmoothSNR.SNR_Y_HF_ACT_Y3;
MINT32 SNR_Y_HF_ACT_Y2 =\
rSmoothSNR.SNR_Y_HF_ACT_Y2;
MINT32 SNR_Y_HF_ACT_Y1 =\
rSmoothSNR.SNR_Y_HF_ACT_Y1;
MINT32 SNR_Y_HF_ACT_Y0 =\
rSmoothSNR.SNR_Y_HF_ACT_Y0;
MINT32 SNR_Y_HF_ACT_X4 =\
rSmoothSNR.SNR_Y_HF_ACT_X4;
MINT32 SNR_Y_HF_ACT_X3 =\
rSmoothSNR.SNR_Y_HF_ACT_X3;
MINT32 SNR_Y_HF_ACT_X2 =\
rSmoothSNR.SNR_Y_HF_ACT_X2;
MINT32 SNR_Y_HF_ACT_X1 =\
rSmoothSNR.SNR_Y_HF_ACT_X1;
MINT32 SNR_Y_HF_LUMA_Y4 =\
rSmoothSNR.SNR_Y_HF_LUMA_Y4;
MINT32 SNR_Y_HF_LUMA_Y3 =\
rSmoothSNR.SNR_Y_HF_LUMA_Y3;
MINT32 SNR_Y_HF_LUMA_Y2 =\
rSmoothSNR.SNR_Y_HF_LUMA_Y2;
MINT32 SNR_Y_HF_LUMA_Y1 =\
rSmoothSNR.SNR_Y_HF_LUMA_Y1;
MINT32 SNR_Y_HF_LUMA_Y0 =\
rSmoothSNR.SNR_Y_HF_LUMA_Y0;
MINT32 SNR_Y_HF_LUMA_X4 =\
rSmoothSNR.SNR_Y_HF_LUMA_X4;
MINT32 SNR_Y_HF_LUMA_X3 =\
rSmoothSNR.SNR_Y_HF_LUMA_X3;
MINT32 SNR_Y_HF_LUMA_X2 =\
rSmoothSNR.SNR_Y_HF_LUMA_X2;
MINT32 SNR_Y_HF_LUMA_X1 =\
rSmoothSNR.SNR_Y_HF_LUMA_X1;
#else
MINT32 SNR_Y_CPX8 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_Y4LUT2, SNR_Y_CPX8);
MINT32 SNR_Y_CPX7 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_Y4LUT2, SNR_Y_CPX7);
MINT32 SNR_Y_CPX6 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_Y4LUT2, SNR_Y_CPX6);
MINT32 SNR_Y_CPX5 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_Y4LUT2, SNR_Y_CPX5);
MINT32 SNR_Y_CPX4 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_Y4LUT1, SNR_Y_CPX4);
MINT32 SNR_Y_CPX3 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_Y4LUT1, SNR_Y_CPX3);
MINT32 SNR_Y_CPX2 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_Y4LUT1, SNR_Y_CPX2);
MINT32 SNR_Y_CPX1 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_Y4LUT1, SNR_Y_CPX1);
MINT32 SNR_Y_SCALE_CPY8 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_Y4LUT5, SNR_Y_SCALE_CPY8);
MINT32 SNR_Y_SCALE_CPY7 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_Y4LUT4, SNR_Y_SCALE_CPY7);
MINT32 SNR_Y_SCALE_CPY6 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_Y4LUT4, SNR_Y_SCALE_CPY6);
MINT32 SNR_Y_SCALE_CPY5 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_Y4LUT4, SNR_Y_SCALE_CPY5);
MINT32 SNR_Y_SCALE_CPY4 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_Y4LUT4, SNR_Y_SCALE_CPY4);
MINT32 SNR_Y_SCALE_CPY3 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_Y4LUT3, SNR_Y_SCALE_CPY3);
MINT32 SNR_Y_SCALE_CPY2 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_Y4LUT3, SNR_Y_SCALE_CPY2);
MINT32 SNR_Y_SCALE_CPY1 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_Y4LUT3, SNR_Y_SCALE_CPY1);
MINT32 SNR_Y_SCALE_CPY0 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_Y4LUT3, SNR_Y_SCALE_CPY0);
MINT32 SNR_SLK_X3 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_SLK1, SNR_SLK_X3);
MINT32 SNR_SLK_X2 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_SLK1, SNR_SLK_X2);
MINT32 SNR_SLK_X1 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_SLK1, SNR_SLK_X1);
MINT32 SNR_SLK_GAIN3 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_SLK2, SNR_SLK_GAIN3);
MINT32 SNR_SLK_GAIN2 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_SLK2, SNR_SLK_GAIN2);
MINT32 SNR_SLK_GAIN1 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_SLK2, SNR_SLK_GAIN1);
MINT32 SNR_SLK_GAIN0 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_SLK2, SNR_SLK_GAIN0);
MINT32 SNR_Y_HF_ACT_Y4 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_HF_ACT3, SNR_Y_HF_ACT_Y4);
MINT32 SNR_Y_HF_ACT_Y3 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_HF_ACT2, SNR_Y_HF_ACT_Y3);
MINT32 SNR_Y_HF_ACT_Y2 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_HF_ACT2, SNR_Y_HF_ACT_Y2);
MINT32 SNR_Y_HF_ACT_Y1 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_HF_ACT2, SNR_Y_HF_ACT_Y1);
MINT32 SNR_Y_HF_ACT_Y0 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_HF_ACT2, SNR_Y_HF_ACT_Y0);
MINT32 SNR_Y_HF_ACT_X4 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_HF_ACT1, SNR_Y_HF_ACT_X4);
MINT32 SNR_Y_HF_ACT_X3 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_HF_ACT1, SNR_Y_HF_ACT_X3);
MINT32 SNR_Y_HF_ACT_X2 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_HF_ACT1, SNR_Y_HF_ACT_X2);
MINT32 SNR_Y_HF_ACT_X1 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_HF_ACT1, SNR_Y_HF_ACT_X1);
MINT32 SNR_Y_HF_LUMA_Y4 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_HF_LUMA3, SNR_Y_HF_LUMA_Y4);
MINT32 SNR_Y_HF_LUMA_Y3 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_HF_LUMA2, SNR_Y_HF_LUMA_Y3);
MINT32 SNR_Y_HF_LUMA_Y2 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_HF_LUMA2, SNR_Y_HF_LUMA_Y2);
MINT32 SNR_Y_HF_LUMA_Y1 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_HF_LUMA2, SNR_Y_HF_LUMA_Y1);
MINT32 SNR_Y_HF_LUMA_Y0 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_HF_LUMA2, SNR_Y_HF_LUMA_Y0);
MINT32 SNR_Y_HF_LUMA_X4 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_HF_LUMA1, SNR_Y_HF_LUMA_X4);
MINT32 SNR_Y_HF_LUMA_X3 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_HF_LUMA1, SNR_Y_HF_LUMA_X3);
MINT32 SNR_Y_HF_LUMA_X2 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_HF_LUMA1, SNR_Y_HF_LUMA_X2);
MINT32 SNR_Y_HF_LUMA_X1 =\
GET_PARAM_FROM_META(rSmoothSNR, SNR_HF_LUMA1, SNR_Y_HF_LUMA_X1);
#endif

    // Slope Calculation
MINT32 SNR_Y_SCALE_SP7 = 0;
MINT32 SNR_Y_SCALE_SP6 = 0;
MINT32 SNR_Y_SCALE_SP5 = 0;
MINT32 SNR_Y_SCALE_SP4 = 0;
MINT32 SNR_Y_SCALE_SP3 = 0;
MINT32 SNR_Y_SCALE_SP2 = 0;
MINT32 SNR_Y_SCALE_SP1 = 0;
MINT32 SNR_Y_SCALE_SP0 = 0;
{
double S0 = (SNR_Y_CPX1 == 0) ? 0 : \
    128 * (SNR_Y_SCALE_CPY1 - SNR_Y_SCALE_CPY0) / (SNR_Y_CPX1 - 0);
double S1 = (SNR_Y_CPX2 == SNR_Y_CPX1) ? 0 : \
    128 * (SNR_Y_SCALE_CPY2 - SNR_Y_SCALE_CPY1) / (SNR_Y_CPX2 - SNR_Y_CPX1);
double S2 = (SNR_Y_CPX3 == SNR_Y_CPX2) ? 0 : \
    128 * (SNR_Y_SCALE_CPY3 - SNR_Y_SCALE_CPY2) / (SNR_Y_CPX3 - SNR_Y_CPX2);
double S3 = (SNR_Y_CPX4 == SNR_Y_CPX3) ? 0 : \
    128 * (SNR_Y_SCALE_CPY4 - SNR_Y_SCALE_CPY3) / (SNR_Y_CPX4 - SNR_Y_CPX3);
double S4 = (SNR_Y_CPX5 == SNR_Y_CPX4) ? 0 : \
    128 * (SNR_Y_SCALE_CPY5 - SNR_Y_SCALE_CPY4) / (SNR_Y_CPX5 - SNR_Y_CPX4);
double S5 = (SNR_Y_CPX6 == SNR_Y_CPX5) ? 0 : \
    128 * (SNR_Y_SCALE_CPY6 - SNR_Y_SCALE_CPY5) / (SNR_Y_CPX6 - SNR_Y_CPX5);
double S6 = (SNR_Y_CPX7 == SNR_Y_CPX6) ? 0 : \
    128 * (SNR_Y_SCALE_CPY7 - SNR_Y_SCALE_CPY6) / (SNR_Y_CPX7 - SNR_Y_CPX6);
double S7 = (SNR_Y_CPX8 == SNR_Y_CPX7) ? 0 : \
    128 * (SNR_Y_SCALE_CPY8 - SNR_Y_SCALE_CPY7) / (SNR_Y_CPX8 - SNR_Y_CPX7);

S0 = (S0 > 15) ? 15 : ((S0 < -15) ? -15 : S0);
S1 = (S1 > 15) ? 15 : ((S1 < -15) ? -15 : S1);
S2 = (S2 > 15) ? 15 : ((S2 < -15) ? -15 : S2);
S3 = (S3 > 15) ? 15 : ((S3 < -15) ? -15 : S3);
S4 = (S4 > 15) ? 15 : ((S4 < -15) ? -15 : S4);
S5 = (S5 > 15) ? 15 : ((S5 < -15) ? -15 : S5);
S6 = (S6 > 15) ? 15 : ((S6 < -15) ? -15 : S6);
S7 = (S7 > 15) ? 15 : ((S7 < -15) ? -15 : S7);

SNR_Y_SCALE_SP0 = (S0 > 0) ? (MINT32)(S0 + 0.5) : (MINT32)(S0 - 0.5);
SNR_Y_SCALE_SP1 = (S1 > 0) ? (MINT32)(S1 + 0.5) : (MINT32)(S1 - 0.5);
SNR_Y_SCALE_SP2 = (S2 > 0) ? (MINT32)(S2 + 0.5) : (MINT32)(S2 - 0.5);
SNR_Y_SCALE_SP3 = (S3 > 0) ? (MINT32)(S3 + 0.5) : (MINT32)(S3 - 0.5);
SNR_Y_SCALE_SP4 = (S4 > 0) ? (MINT32)(S4 + 0.5) : (MINT32)(S4 - 0.5);
SNR_Y_SCALE_SP5 = (S5 > 0) ? (MINT32)(S5 + 0.5) : (MINT32)(S5 - 0.5);
SNR_Y_SCALE_SP6 = (S6 > 0) ? (MINT32)(S6 + 0.5) : (MINT32)(S6 - 0.5);
SNR_Y_SCALE_SP7 = (S7 > 0) ? (MINT32)(S7 + 0.5) : (MINT32)(S7 - 0.5);
}
    SNR_Y_SCALE_SP7 =\
InterConvert2Pos(SNR_Y_SCALE_SP7, 32);
    SNR_Y_SCALE_SP6 =\
InterConvert2Pos(SNR_Y_SCALE_SP6, 32);
    SNR_Y_SCALE_SP5 =\
InterConvert2Pos(SNR_Y_SCALE_SP5, 32);
    SNR_Y_SCALE_SP4 =\
InterConvert2Pos(SNR_Y_SCALE_SP4, 32);
    SNR_Y_SCALE_SP3 =\
InterConvert2Pos(SNR_Y_SCALE_SP3, 32);
    SNR_Y_SCALE_SP2 =\
InterConvert2Pos(SNR_Y_SCALE_SP2, 32);
    SNR_Y_SCALE_SP1 =\
InterConvert2Pos(SNR_Y_SCALE_SP1, 32);
    SNR_Y_SCALE_SP0 =\
InterConvert2Pos(SNR_Y_SCALE_SP0, 32);
#ifndef SNR_USE_META_BUFFER
    rSmoothSNR.SNR_Y_SCALE_SP7 =\
SNR_Y_SCALE_SP7;
    rSmoothSNR.SNR_Y_SCALE_SP6 =\
SNR_Y_SCALE_SP6;
    rSmoothSNR.SNR_Y_SCALE_SP5 =\
SNR_Y_SCALE_SP5;
    rSmoothSNR.SNR_Y_SCALE_SP4 =\
SNR_Y_SCALE_SP4;
    rSmoothSNR.SNR_Y_SCALE_SP3 =\
SNR_Y_SCALE_SP3;
    rSmoothSNR.SNR_Y_SCALE_SP2 =\
SNR_Y_SCALE_SP2;
    rSmoothSNR.SNR_Y_SCALE_SP1 =\
SNR_Y_SCALE_SP1;
    rSmoothSNR.SNR_Y_SCALE_SP0 =\
SNR_Y_SCALE_SP0;
#else
    GET_PARAM_FROM_META(rSmoothSNR, SNR_Y4LUT7, SNR_Y_SCALE_SP7) =\
SNR_Y_SCALE_SP7;
    GET_PARAM_FROM_META(rSmoothSNR, SNR_Y4LUT6, SNR_Y_SCALE_SP6) =\
SNR_Y_SCALE_SP6;
    GET_PARAM_FROM_META(rSmoothSNR, SNR_Y4LUT6, SNR_Y_SCALE_SP5) =\
SNR_Y_SCALE_SP5;
    GET_PARAM_FROM_META(rSmoothSNR, SNR_Y4LUT6, SNR_Y_SCALE_SP4) =\
SNR_Y_SCALE_SP4;
    GET_PARAM_FROM_META(rSmoothSNR, SNR_Y4LUT6, SNR_Y_SCALE_SP3) =\
SNR_Y_SCALE_SP3;
    GET_PARAM_FROM_META(rSmoothSNR, SNR_Y4LUT5, SNR_Y_SCALE_SP2) =\
SNR_Y_SCALE_SP2;
    GET_PARAM_FROM_META(rSmoothSNR, SNR_Y4LUT5, SNR_Y_SCALE_SP1) =\
SNR_Y_SCALE_SP1;
    GET_PARAM_FROM_META(rSmoothSNR, SNR_Y4LUT5, SNR_Y_SCALE_SP0) =\
SNR_Y_SCALE_SP0;
#endif

MINT32 SNR_SLK_SP2 = 0;
MINT32 SNR_SLK_SP1 = 0;
MINT32 SNR_SLK_SP0 = 0;
{
double S0 = (SNR_SLK_X1 == 0) ? 0 : \
    128 * (SNR_SLK_GAIN1 - SNR_SLK_GAIN0) / (SNR_SLK_X1 - 0);
double S1 = (SNR_SLK_X2 == SNR_SLK_X1) ? 0 : \
    128 * (SNR_SLK_GAIN2 - SNR_SLK_GAIN1) / (SNR_SLK_X2 - SNR_SLK_X1);
double S2 = (SNR_SLK_X3 == SNR_SLK_X2) ? 0 : \
    128 * (SNR_SLK_GAIN3 - SNR_SLK_GAIN2) / (SNR_SLK_X3 - SNR_SLK_X2);

S0 = (S0 > 31) ? 31 : ((S0 < -31) ? -31 : S0);
S1 = (S1 > 31) ? 31 : ((S1 < -31) ? -31 : S1);
S2 = (S2 > 31) ? 31 : ((S2 < -31) ? -31 : S2);

SNR_SLK_SP0 = (S0 > 0) ? (MINT32)(S0 + 0.5) : (MINT32)(S0 - 0.5);
SNR_SLK_SP1 = (S1 > 0) ? (MINT32)(S1 + 0.5) : (MINT32)(S1 - 0.5);
SNR_SLK_SP2 = (S2 > 0) ? (MINT32)(S2 + 0.5) : (MINT32)(S2 - 0.5);
}
    SNR_SLK_SP2 =\
InterConvert2Pos(SNR_SLK_SP2, 64);
    SNR_SLK_SP1 =\
InterConvert2Pos(SNR_SLK_SP1, 64);
    SNR_SLK_SP0 =\
InterConvert2Pos(SNR_SLK_SP0, 64);
#ifndef SNR_USE_META_BUFFER
    rSmoothSNR.SNR_SLK_SP2 =\
SNR_SLK_SP2;
    rSmoothSNR.SNR_SLK_SP1 =\
SNR_SLK_SP1;
    rSmoothSNR.SNR_SLK_SP0 =\
SNR_SLK_SP0;
#else
    GET_PARAM_FROM_META(rSmoothSNR, SNR_SLK3, SNR_SLK_SP2) =\
SNR_SLK_SP2;
    GET_PARAM_FROM_META(rSmoothSNR, SNR_SLK3, SNR_SLK_SP1) =\
SNR_SLK_SP1;
    GET_PARAM_FROM_META(rSmoothSNR, SNR_SLK3, SNR_SLK_SP0) =\
SNR_SLK_SP0;
#endif

MINT32 SNR_Y_HF_ACT_SP3 = 0;
MINT32 SNR_Y_HF_ACT_SP2 = 0;
MINT32 SNR_Y_HF_ACT_SP1 = 0;
MINT32 SNR_Y_HF_ACT_SP0 = 0;
{
MINT32 x0 = 0;
MINT32 x1 = SNR_Y_HF_ACT_X1;
MINT32 x2 = SNR_Y_HF_ACT_X2;
MINT32 x3 = SNR_Y_HF_ACT_X3;
MINT32 x4 = SNR_Y_HF_ACT_X4;
MINT32 y0 = SNR_Y_HF_ACT_Y0;
MINT32 y1 = SNR_Y_HF_ACT_Y1;
MINT32 y2 = SNR_Y_HF_ACT_Y2;
MINT32 y3 = SNR_Y_HF_ACT_Y3;
MINT32 y4 = SNR_Y_HF_ACT_Y4;
double slope_prc = 8;
MINT32 slope_min = -31;
MINT32 slope_max = 31;

double S0 = (x1 == x0) ? 0 : slope_prc * (y1 - y0) / (x1 - x0);
double S1 = (x2 == x1) ? 0 : slope_prc * (y2 - y1) / (x2 - x1);
double S2 = (x3 == x2) ? 0 : slope_prc * (y3 - y2) / (x3 - x2);
double S3 = (x4 == x3) ? 0 : slope_prc * (y4 - y3) / (x4 - x3);

S0 = (S0 > slope_max) ? slope_max : ((S0 < slope_min) ? slope_min : S0);
S1 = (S1 > slope_max) ? slope_max : ((S1 < slope_min) ? slope_min : S1);
S2 = (S2 > slope_max) ? slope_max : ((S2 < slope_min) ? slope_min : S2);
S3 = (S3 > slope_max) ? slope_max : ((S3 < slope_min) ? slope_min : S3);

SNR_Y_HF_ACT_SP0 = (S0 > 0) ? (MINT32)(S0 + 0.5) : (MINT32)(S0 - 0.5);
SNR_Y_HF_ACT_SP1 = (S1 > 0) ? (MINT32)(S1 + 0.5) : (MINT32)(S1 - 0.5);
SNR_Y_HF_ACT_SP2 = (S2 > 0) ? (MINT32)(S2 + 0.5) : (MINT32)(S2 - 0.5);
SNR_Y_HF_ACT_SP3 = (S3 > 0) ? (MINT32)(S3 + 0.5) : (MINT32)(S3 - 0.5);
}
    SNR_Y_HF_ACT_SP3 =\
InterConvert2Pos(SNR_Y_HF_ACT_SP3, 64);
    SNR_Y_HF_ACT_SP2 =\
InterConvert2Pos(SNR_Y_HF_ACT_SP2, 64);
    SNR_Y_HF_ACT_SP1 =\
InterConvert2Pos(SNR_Y_HF_ACT_SP1, 64);
    SNR_Y_HF_ACT_SP0 =\
InterConvert2Pos(SNR_Y_HF_ACT_SP0, 64);
#ifndef SNR_USE_META_BUFFER
    rSmoothSNR.SNR_Y_HF_ACT_SP3 =\
SNR_Y_HF_ACT_SP3;
    rSmoothSNR.SNR_Y_HF_ACT_SP2 =\
SNR_Y_HF_ACT_SP2;
    rSmoothSNR.SNR_Y_HF_ACT_SP1 =\
SNR_Y_HF_ACT_SP1;
    rSmoothSNR.SNR_Y_HF_ACT_SP0 =\
SNR_Y_HF_ACT_SP0;
#else
    GET_PARAM_FROM_META(rSmoothSNR, SNR_HF_ACT4, SNR_Y_HF_ACT_SP3) =\
SNR_Y_HF_ACT_SP3;
    GET_PARAM_FROM_META(rSmoothSNR, SNR_HF_ACT3, SNR_Y_HF_ACT_SP2) =\
SNR_Y_HF_ACT_SP2;
    GET_PARAM_FROM_META(rSmoothSNR, SNR_HF_ACT3, SNR_Y_HF_ACT_SP1) =\
SNR_Y_HF_ACT_SP1;
    GET_PARAM_FROM_META(rSmoothSNR, SNR_HF_ACT3, SNR_Y_HF_ACT_SP0) =\
SNR_Y_HF_ACT_SP0;
#endif

MINT32 SNR_Y_HF_LUMA_SP3 = 0;
MINT32 SNR_Y_HF_LUMA_SP2 = 0;
MINT32 SNR_Y_HF_LUMA_SP1 = 0;
MINT32 SNR_Y_HF_LUMA_SP0 = 0;
{
MINT32 x0 = 0;
MINT32 x1 = SNR_Y_HF_LUMA_X1;
MINT32 x2 = SNR_Y_HF_LUMA_X2;
MINT32 x3 = SNR_Y_HF_LUMA_X3;
MINT32 x4 = SNR_Y_HF_LUMA_X4;

MINT32 y0 = SNR_Y_HF_LUMA_Y0;
MINT32 y1 = SNR_Y_HF_LUMA_Y1;
MINT32 y2 = SNR_Y_HF_LUMA_Y2;
MINT32 y3 = SNR_Y_HF_LUMA_Y3;
MINT32 y4 = SNR_Y_HF_LUMA_Y4;

double slope_prc = 8;
MINT32 slope_min = -31;
MINT32 slope_max = 31;

double S0 = (x1 == x0) ? 0 : slope_prc * (y1 - y0) / (x1 - x0);
double S1 = (x2 == x1) ? 0 : slope_prc * (y2 - y1) / (x2 - x1);
double S2 = (x3 == x2) ? 0 : slope_prc * (y3 - y2) / (x3 - x2);
double S3 = (x4 == x3) ? 0 : slope_prc * (y4 - y3) / (x4 - x3);

S0 = (S0 > slope_max) ? slope_max : ((S0 < slope_min) ? slope_min : S0);
S1 = (S1 > slope_max) ? slope_max : ((S1 < slope_min) ? slope_min : S1);
S2 = (S2 > slope_max) ? slope_max : ((S2 < slope_min) ? slope_min : S2);
S3 = (S3 > slope_max) ? slope_max : ((S3 < slope_min) ? slope_min : S3);

SNR_Y_HF_LUMA_SP0 = (S0 > 0) ? (MINT32)(S0 + 0.5) : (MINT32)(S0 - 0.5);
SNR_Y_HF_LUMA_SP1 = (S1 > 0) ? (MINT32)(S1 + 0.5) : (MINT32)(S1 - 0.5);
SNR_Y_HF_LUMA_SP2 = (S2 > 0) ? (MINT32)(S2 + 0.5) : (MINT32)(S2 - 0.5);
SNR_Y_HF_LUMA_SP3 = (S3 > 0) ? (MINT32)(S3 + 0.5) : (MINT32)(S3 - 0.5);
}
    SNR_Y_HF_LUMA_SP3 =\
InterConvert2Pos(SNR_Y_HF_LUMA_SP3, 64);
    SNR_Y_HF_LUMA_SP2 =\
InterConvert2Pos(SNR_Y_HF_LUMA_SP2, 64);
    SNR_Y_HF_LUMA_SP1 =\
InterConvert2Pos(SNR_Y_HF_LUMA_SP1, 64);
    SNR_Y_HF_LUMA_SP0 =\
InterConvert2Pos(SNR_Y_HF_LUMA_SP0, 64);
#ifndef SNR_USE_META_BUFFER
    rSmoothSNR.SNR_Y_HF_LUMA_SP3 =\
SNR_Y_HF_LUMA_SP3;
    rSmoothSNR.SNR_Y_HF_LUMA_SP2 =\
SNR_Y_HF_LUMA_SP2;
    rSmoothSNR.SNR_Y_HF_LUMA_SP1 =\
SNR_Y_HF_LUMA_SP1;
    rSmoothSNR.SNR_Y_HF_LUMA_SP0 =\
SNR_Y_HF_LUMA_SP0;
#else
    GET_PARAM_FROM_META(rSmoothSNR, SNR_HF_LUMA4, SNR_Y_HF_LUMA_SP3) =\
SNR_Y_HF_LUMA_SP3;
    GET_PARAM_FROM_META(rSmoothSNR, SNR_HF_LUMA3, SNR_Y_HF_LUMA_SP2) =\
SNR_Y_HF_LUMA_SP2;
    GET_PARAM_FROM_META(rSmoothSNR, SNR_HF_LUMA3, SNR_Y_HF_LUMA_SP1) =\
SNR_Y_HF_LUMA_SP1;
    GET_PARAM_FROM_META(rSmoothSNR, SNR_HF_LUMA3, SNR_Y_HF_LUMA_SP0) =\
SNR_Y_HF_LUMA_SP0;
#endif

    // logging
        INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_Y_SCALE_SP7 = %d, %d, %d", \
rLowerLowerSNR.SNR_Y_SCALE_SP7, \
SNR_Y_SCALE_SP7, \
rUpperLowerSNR.SNR_Y_SCALE_SP7);
    INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_Y_SCALE_SP6 = %d, %d, %d", \
rLowerLowerSNR.SNR_Y_SCALE_SP6, \
SNR_Y_SCALE_SP6, \
rUpperLowerSNR.SNR_Y_SCALE_SP6);
    INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_Y_SCALE_SP5 = %d, %d, %d", \
rLowerLowerSNR.SNR_Y_SCALE_SP5, \
SNR_Y_SCALE_SP5, \
rUpperLowerSNR.SNR_Y_SCALE_SP5);
    INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_Y_SCALE_SP4 = %d, %d, %d", \
rLowerLowerSNR.SNR_Y_SCALE_SP4, \
SNR_Y_SCALE_SP4, \
rUpperLowerSNR.SNR_Y_SCALE_SP4);
    INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_Y_SCALE_SP3 = %d, %d, %d", \
rLowerLowerSNR.SNR_Y_SCALE_SP3, \
SNR_Y_SCALE_SP3, \
rUpperLowerSNR.SNR_Y_SCALE_SP3);
    INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_Y_SCALE_SP2 = %d, %d, %d", \
rLowerLowerSNR.SNR_Y_SCALE_SP2, \
SNR_Y_SCALE_SP2, \
rUpperLowerSNR.SNR_Y_SCALE_SP2);
    INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_Y_SCALE_SP1 = %d, %d, %d", \
rLowerLowerSNR.SNR_Y_SCALE_SP1, \
SNR_Y_SCALE_SP1, \
rUpperLowerSNR.SNR_Y_SCALE_SP1);
    INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_Y_SCALE_SP0 = %d, %d, %d", \
rLowerLowerSNR.SNR_Y_SCALE_SP0, \
SNR_Y_SCALE_SP0, \
rUpperLowerSNR.SNR_Y_SCALE_SP0);
    INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_SLK_SP2 = %d, %d, %d", \
rLowerLowerSNR.SNR_SLK_SP2, \
SNR_SLK_SP2, \
rUpperLowerSNR.SNR_SLK_SP2);
    INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_SLK_SP1 = %d, %d, %d", \
rLowerLowerSNR.SNR_SLK_SP1, \
SNR_SLK_SP1, \
rUpperLowerSNR.SNR_SLK_SP1);
    INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_SLK_SP0 = %d, %d, %d", \
rLowerLowerSNR.SNR_SLK_SP0, \
SNR_SLK_SP0, \
rUpperLowerSNR.SNR_SLK_SP0);
    INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_Y_HF_ACT_SP3 = %d, %d, %d", \
rLowerLowerSNR.SNR_Y_HF_ACT_SP3, \
SNR_Y_HF_ACT_SP3, \
rUpperLowerSNR.SNR_Y_HF_ACT_SP3);
    INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_Y_HF_ACT_SP2 = %d, %d, %d", \
rLowerLowerSNR.SNR_Y_HF_ACT_SP2, \
SNR_Y_HF_ACT_SP2, \
rUpperLowerSNR.SNR_Y_HF_ACT_SP2);
    INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_Y_HF_ACT_SP1 = %d, %d, %d", \
rLowerLowerSNR.SNR_Y_HF_ACT_SP1, \
SNR_Y_HF_ACT_SP1, \
rUpperLowerSNR.SNR_Y_HF_ACT_SP1);
    INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_Y_HF_ACT_SP0 = %d, %d, %d", \
rLowerLowerSNR.SNR_Y_HF_ACT_SP0, \
SNR_Y_HF_ACT_SP0, \
rUpperLowerSNR.SNR_Y_HF_ACT_SP0);
    INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_Y_HF_LUMA_SP3 = %d, %d, %d", \
rLowerLowerSNR.SNR_Y_HF_LUMA_SP3, \
SNR_Y_HF_LUMA_SP3, \
rUpperLowerSNR.SNR_Y_HF_LUMA_SP3);
    INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_Y_HF_LUMA_SP2 = %d, %d, %d", \
rLowerLowerSNR.SNR_Y_HF_LUMA_SP2, \
SNR_Y_HF_LUMA_SP2, \
rUpperLowerSNR.SNR_Y_HF_LUMA_SP2);
    INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_Y_HF_LUMA_SP1 = %d, %d, %d", \
rLowerLowerSNR.SNR_Y_HF_LUMA_SP1, \
SNR_Y_HF_LUMA_SP1, \
rUpperLowerSNR.SNR_Y_HF_LUMA_SP1);
    INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_Y_HF_LUMA_SP0 = %d, %d, %d", \
rLowerLowerSNR.SNR_Y_HF_LUMA_SP0, \
SNR_Y_HF_LUMA_SP0, \
rUpperLowerSNR.SNR_Y_HF_LUMA_SP0);
}

// interpolation core
#ifndef SNR_USE_META_BUFFER
  #define FOR_SNR_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_TBL_V1, 2) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_TBL_U1, 2) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_TBL_Y1, 2) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_TBL_V0, 2) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_TBL_U0, 2) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_TBL_Y0, 2) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_TBL_PRC, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_TABLE_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_TBL_BASE_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_PFLT_IDX, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_SLK_LINK, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_TNR_LINK, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_L3_OFF, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_C_FLT_IDX, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_FLT3_IDX, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_FLT2_IDX, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_FLT1_IDX, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_ENY, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_ENC, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_SM_EDGE_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_SM_EDGE_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_SM_EDGE_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_C_SM_EDGE_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_C_SM_EDGE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_SM_EDGE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_NLM_EDGE_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_NLM_EDGE_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_NLM_ACT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_NLM_ACT_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_IM_DECT_LV, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_IM_ACT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_IM_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_SLOPE_H_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_SLOPE_V_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_VERT_SIGMA, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_SLOPE_MODE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_VERT_ACT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_CEN_GAIN_HI_TH_LPF, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_CEN_GAIN_LO_TH_LPF, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_CEN_GAIN_HI_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_CEN_GAIN_LO_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_IPC_VAR_TH0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_IPC_VAR_TH1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_IPC_VAR_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_IPC_EDGE_TH0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_IPC_EDGE_TH1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_IPC_EDGE_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_CPX8, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_CPX7, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_CPX6, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_CPX5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_CPX4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_CPX3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_CPX2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_CPX1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_SCALE_CPY8, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_SCALE_CPY7, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_SCALE_CPY6, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_SCALE_CPY5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_SCALE_CPY4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_SCALE_CPY3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_SCALE_CPY2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_SCALE_CPY1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_SCALE_CPY0, 4) \
  DEC_2D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_SCALE_SP8, 4, 32) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_SLK_X3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_SLK_X2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_SLK_X1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_SLK_GAIN3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_SLK_GAIN2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_SLK_GAIN1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_SLK_GAIN0, 4) \
  DEC_2D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, SNR_SLK_SP3, 4, 64) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_SLK_C_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_STD_ADAPTIVE_L0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_STD_ADAPTIVE_L1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_STD_ADAPTIVE_L2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_STD_ADAPTIVE_L3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_STD_TO_AI_ACT_RATIO, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_STD_TO_ACT_RATIO, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_ACT_TO_STD_RATIO, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_ACT_DIF_LO_TH, 4) \
  DEC_2D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, SNR_ACT_DIF_GAIN, 4, 16) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_ACT_DIF_HI_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_ACT_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_ACT_CEN_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_ACT_CEN_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_ACT_CEN_OFT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_L0_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_L1_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_L2_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_L3_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_C_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_C_REF_Y_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_C_REF_Y_EDGE_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_STD_V_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_C_STD_V_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_FLT_RNG_ACC, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_FLT_RNG1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_FLT_RNG2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_FLT_RNG3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_FLT_RNG4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_C_ALPHA_TH1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_C_ALPHA_TH2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_C_ALPHA_TH3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_C_ALPHA_TH4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_L3_RNG_RAT_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_L2_RNG_RAT_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_L1_RNG_RAT_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_L3_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_L2_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_L1_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_L3_HF_W, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_L2_HF_W, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_L1_HF_W, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_L0_HF_W, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_BAL_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_BAL_MODE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_CLIP, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_C_HF_BAL_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_CORE_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_CORE_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_DITH, 4) \
  DEC_2D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_ACT_SP4, 4, 64) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_ACT_Y4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_ACT_Y3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_ACT_Y2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_ACT_Y1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_ACT_Y0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_ACT_X4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_ACT_X3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_ACT_X2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_ACT_X1, 4) \
  DEC_2D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_LUMA_SP4, 4, 64) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_LUMA_Y4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_LUMA_Y3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_LUMA_Y2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_LUMA_Y1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_LUMA_Y0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_LUMA_X4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_LUMA_X3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_LUMA_X2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_LUMA_X1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_C_DITH_V, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_C_DITH_U, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_C_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_RSV, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_SKIN_C_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNR_RSV1, 2) \

#else
  #define FOR_SNR_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_CON1, SNR_TBL_PRC, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_CON1, SNR_TABLE_EN, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_CON1, SNR_TBL_BASE_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_CON1, SNR_Y_PFLT_IDX, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_CON1, SNR_SLK_LINK, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_CON1, SNR_TNR_LINK, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_CON1, SNR_Y_L3_OFF, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_CON1, SNR_C_FLT_IDX, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_CON1, SNR_Y_FLT3_IDX, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_CON1, SNR_Y_FLT2_IDX, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_CON1, SNR_Y_FLT1_IDX, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, SNR_CON1, SNR_ENY, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, SNR_CON1, SNR_ENC, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_SM_EDGE, SNR_Y_SM_EDGE_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_SM_EDGE, SNR_Y_SM_EDGE_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_SM_EDGE, SNR_Y_SM_EDGE_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_SM_EDGE, SNR_C_SM_EDGE_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_SM_EDGE, SNR_C_SM_EDGE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_SM_EDGE, SNR_Y_SM_EDGE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YNLM, SNR_Y_NLM_EDGE_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YNLM, SNR_Y_NLM_EDGE_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YNLM, SNR_Y_NLM_ACT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YNLM, SNR_Y_NLM_ACT_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YIMP, SNR_Y_IM_DECT_LV, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YIMP, SNR_Y_IM_ACT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YIMP, SNR_Y_IM_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YAD2, SNR_Y_SLOPE_H_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YAD2, SNR_Y_SLOPE_V_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YAD2, SNR_Y_VERT_SIGMA, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YAD2, SNR_Y_SLOPE_MODE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YAD2, SNR_Y_VERT_ACT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YAD1, SNR_CEN_GAIN_HI_TH_LPF, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YAD1, SNR_CEN_GAIN_LO_TH_LPF, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YAD1, SNR_CEN_GAIN_HI_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YAD1, SNR_CEN_GAIN_LO_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_IPC_VAR, SNR_IPC_VAR_TH0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_IPC_VAR, SNR_IPC_VAR_TH1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_IPC_VAR, SNR_IPC_VAR_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_IPC_EDGE, SNR_IPC_EDGE_TH0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_IPC_EDGE, SNR_IPC_EDGE_TH1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_IPC_EDGE, SNR_IPC_EDGE_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_Y4LUT2, SNR_Y_CPX8, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_Y4LUT2, SNR_Y_CPX7, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_Y4LUT2, SNR_Y_CPX6, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_Y4LUT2, SNR_Y_CPX5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_Y4LUT1, SNR_Y_CPX4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_Y4LUT1, SNR_Y_CPX3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_Y4LUT1, SNR_Y_CPX2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_Y4LUT1, SNR_Y_CPX1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_Y4LUT5, SNR_Y_SCALE_CPY8, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_Y4LUT4, SNR_Y_SCALE_CPY7, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_Y4LUT4, SNR_Y_SCALE_CPY6, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_Y4LUT4, SNR_Y_SCALE_CPY5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_Y4LUT4, SNR_Y_SCALE_CPY4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_Y4LUT3, SNR_Y_SCALE_CPY3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_Y4LUT3, SNR_Y_SCALE_CPY2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_Y4LUT3, SNR_Y_SCALE_CPY1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_Y4LUT3, SNR_Y_SCALE_CPY0, 4) \
  DEC_2D_SIGN_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_Y4LUT7, SNR_Y_SCALE_SP8, 4, 32) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_SLK1, SNR_SLK_X3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_SLK1, SNR_SLK_X2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_SLK1, SNR_SLK_X1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_SLK2, SNR_SLK_GAIN3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_SLK2, SNR_SLK_GAIN2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_SLK2, SNR_SLK_GAIN1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_SLK2, SNR_SLK_GAIN0, 4) \
  DEC_2D_SIGN_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_SLK3, SNR_SLK_SP3, 4, 64) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_SLK4, SNR_SLK_C_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STD1, SNR_STD_ADAPTIVE_L0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STD1, SNR_STD_ADAPTIVE_L1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STD1, SNR_STD_ADAPTIVE_L2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STD1, SNR_STD_ADAPTIVE_L3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STD2, SNR_STD_TO_AI_ACT_RATIO, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STD2, SNR_STD_TO_ACT_RATIO, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STD2, SNR_ACT_TO_STD_RATIO, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_ACT1, SNR_ACT_DIF_LO_TH, 4) \
  DEC_2D_SIGN_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_ACT1, SNR_ACT_DIF_GAIN, 4, 16) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_ACT1, SNR_ACT_DIF_HI_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_ACT1, SNR_Y_ACT_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_ACT2, SNR_Y_ACT_CEN_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_ACT2, SNR_Y_ACT_CEN_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_ACT2, SNR_Y_ACT_CEN_OFT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STDCON1, SNR_Y_L0_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STDCON1, SNR_Y_L1_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STDCON2, SNR_Y_L2_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STDCON2, SNR_Y_L3_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STDCON3, SNR_C_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STDCON3, SNR_C_REF_Y_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STDCON4, SNR_C_REF_Y_EDGE_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STDCON4, SNR_Y_STD_V_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STDCON4, SNR_C_STD_V_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STDCON4, SNR_FLT_RNG_ACC, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STDCON5, SNR_FLT_RNG1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STDCON5, SNR_FLT_RNG2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STDCON6, SNR_FLT_RNG3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STDCON6, SNR_FLT_RNG4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_CATH, SNR_C_ALPHA_TH1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_CATH, SNR_C_ALPHA_TH2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_CATH, SNR_C_ALPHA_TH3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_CATH, SNR_C_ALPHA_TH4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YLVL0, SNR_Y_L3_RNG_RAT_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YLVL0, SNR_Y_L2_RNG_RAT_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YLVL0, SNR_Y_L1_RNG_RAT_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YLVL0, SNR_Y_L3_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YLVL0, SNR_Y_L2_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YLVL0, SNR_Y_L1_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YLVL1, SNR_Y_L3_HF_W, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YLVL1, SNR_Y_L2_HF_W, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YLVL1, SNR_Y_L1_HF_W, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YLVL1, SNR_Y_L0_HF_W, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_COR, SNR_Y_HF_BAL_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_COR, SNR_Y_HF_BAL_MODE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_COR, SNR_Y_HF_CLIP, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_COR, SNR_C_HF_BAL_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_COR, SNR_Y_HF_CORE_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_COR, SNR_Y_HF_CORE_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_ACT4, SNR_Y_DITH, 4) \
  DEC_2D_SIGN_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_ACT4, SNR_Y_HF_ACT_SP4, 4, 64) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_ACT3, SNR_Y_HF_ACT_Y4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_ACT2, SNR_Y_HF_ACT_Y3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_ACT2, SNR_Y_HF_ACT_Y2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_ACT2, SNR_Y_HF_ACT_Y1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_ACT2, SNR_Y_HF_ACT_Y0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_ACT1, SNR_Y_HF_ACT_X4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_ACT1, SNR_Y_HF_ACT_X3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_ACT1, SNR_Y_HF_ACT_X2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_ACT1, SNR_Y_HF_ACT_X1, 4) \
  DEC_2D_SIGN_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_LUMA4, SNR_Y_HF_LUMA_SP4, 4, 64) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_LUMA3, SNR_Y_HF_LUMA_Y4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_LUMA2, SNR_Y_HF_LUMA_Y3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_LUMA2, SNR_Y_HF_LUMA_Y2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_LUMA2, SNR_Y_HF_LUMA_Y1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_LUMA2, SNR_Y_HF_LUMA_Y0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_LUMA1, SNR_Y_HF_LUMA_X4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_LUMA1, SNR_Y_HF_LUMA_X3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_LUMA1, SNR_Y_HF_LUMA_X2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_LUMA1, SNR_Y_HF_LUMA_X1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_ACTC, SNR_C_DITH_V, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_ACTC, SNR_C_DITH_U, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, SNR_ACTC, SNR_C_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, SNR_ACTC, SNR_RSV, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_SKIN_CON, SNR_SKIN_C_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, SNR_RSV1, SNR_RSV1, 2) \

#endif

// interpolation log
#ifndef SNR_USE_META_BUFFER
  #define FOR_SNR_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_TBL_V1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_TBL_U1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_TBL_Y1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_TBL_V0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_TBL_U0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_TBL_Y0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_TBL_PRC) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_TABLE_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_TBL_BASE_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_PFLT_IDX) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_SLK_LINK) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_TNR_LINK) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_L3_OFF) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_C_FLT_IDX) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_FLT3_IDX) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_FLT2_IDX) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_FLT1_IDX) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_ENY) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_ENC) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_SM_EDGE_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_SM_EDGE_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_SM_EDGE_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_C_SM_EDGE_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_C_SM_EDGE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_SM_EDGE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_NLM_EDGE_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_NLM_EDGE_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_NLM_ACT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_NLM_ACT_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_IM_DECT_LV) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_IM_ACT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_IM_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_SLOPE_H_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_SLOPE_V_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_VERT_SIGMA) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_SLOPE_MODE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_VERT_ACT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_CEN_GAIN_HI_TH_LPF) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_CEN_GAIN_LO_TH_LPF) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_CEN_GAIN_HI_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_CEN_GAIN_LO_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_IPC_VAR_TH0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_IPC_VAR_TH1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_IPC_VAR_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_IPC_EDGE_TH0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_IPC_EDGE_TH1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_IPC_EDGE_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_CPX8) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_CPX7) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_CPX6) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_CPX5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_CPX4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_CPX3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_CPX2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_CPX1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_SCALE_CPY8) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_SCALE_CPY7) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_SCALE_CPY6) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_SCALE_CPY5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_SCALE_CPY4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_SCALE_CPY3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_SCALE_CPY2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_SCALE_CPY1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_SCALE_CPY0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_SCALE_SP8) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_SLK_X3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_SLK_X2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_SLK_X1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_SLK_GAIN3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_SLK_GAIN2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_SLK_GAIN1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_SLK_GAIN0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_SLK_SP3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_SLK_C_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_STD_ADAPTIVE_L0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_STD_ADAPTIVE_L1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_STD_ADAPTIVE_L2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_STD_ADAPTIVE_L3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_STD_TO_AI_ACT_RATIO) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_STD_TO_ACT_RATIO) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_ACT_TO_STD_RATIO) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_ACT_DIF_LO_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_ACT_DIF_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_ACT_DIF_HI_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_ACT_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_ACT_CEN_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_ACT_CEN_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_ACT_CEN_OFT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_L0_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_L1_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_L2_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_L3_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_C_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_C_REF_Y_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_C_REF_Y_EDGE_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_STD_V_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_C_STD_V_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_FLT_RNG_ACC) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_FLT_RNG1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_FLT_RNG2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_FLT_RNG3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_FLT_RNG4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_C_ALPHA_TH1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_C_ALPHA_TH2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_C_ALPHA_TH3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_C_ALPHA_TH4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_L3_RNG_RAT_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_L2_RNG_RAT_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_L1_RNG_RAT_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_L3_RNG_RAT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_L2_RNG_RAT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_L1_RNG_RAT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_L3_HF_W) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_L2_HF_W) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_L1_HF_W) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_L0_HF_W) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_BAL_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_BAL_MODE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_CLIP) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_C_HF_BAL_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_CORE_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_CORE_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_DITH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_ACT_SP4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_ACT_Y4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_ACT_Y3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_ACT_Y2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_ACT_Y1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_ACT_Y0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_ACT_X4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_ACT_X3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_ACT_X2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_ACT_X1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_LUMA_SP4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_LUMA_Y4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_LUMA_Y3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_LUMA_Y2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_LUMA_Y1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_LUMA_Y0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_LUMA_X4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_LUMA_X3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_LUMA_X2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_Y_HF_LUMA_X1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_C_DITH_V) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_C_DITH_U) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_C_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_RSV) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_SKIN_C_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNR_RSV1) \

#else
  #define FOR_SNR_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, SNR_CON1, SNR_TBL_PRC) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, SNR_CON1, SNR_TABLE_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_CON1, SNR_TBL_BASE_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_CON1, SNR_Y_PFLT_IDX) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, SNR_CON1, SNR_SLK_LINK) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, SNR_CON1, SNR_TNR_LINK) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, SNR_CON1, SNR_Y_L3_OFF) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_CON1, SNR_C_FLT_IDX) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_CON1, SNR_Y_FLT3_IDX) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_CON1, SNR_Y_FLT2_IDX) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_CON1, SNR_Y_FLT1_IDX) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, SNR_CON1, SNR_ENY) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, SNR_CON1, SNR_ENC) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_SM_EDGE, SNR_Y_SM_EDGE_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_SM_EDGE, SNR_Y_SM_EDGE_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_SM_EDGE, SNR_Y_SM_EDGE_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_SM_EDGE, SNR_C_SM_EDGE_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_SM_EDGE, SNR_C_SM_EDGE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_SM_EDGE, SNR_Y_SM_EDGE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YNLM, SNR_Y_NLM_EDGE_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YNLM, SNR_Y_NLM_EDGE_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YNLM, SNR_Y_NLM_ACT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YNLM, SNR_Y_NLM_ACT_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YIMP, SNR_Y_IM_DECT_LV) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YIMP, SNR_Y_IM_ACT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, SNR_YIMP, SNR_Y_IM_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YAD2, SNR_Y_SLOPE_H_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YAD2, SNR_Y_SLOPE_V_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YAD2, SNR_Y_VERT_SIGMA) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YAD2, SNR_Y_SLOPE_MODE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YAD2, SNR_Y_VERT_ACT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YAD1, SNR_CEN_GAIN_HI_TH_LPF) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YAD1, SNR_CEN_GAIN_LO_TH_LPF) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YAD1, SNR_CEN_GAIN_HI_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YAD1, SNR_CEN_GAIN_LO_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_IPC_VAR, SNR_IPC_VAR_TH0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_IPC_VAR, SNR_IPC_VAR_TH1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_IPC_VAR, SNR_IPC_VAR_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_IPC_EDGE, SNR_IPC_EDGE_TH0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_IPC_EDGE, SNR_IPC_EDGE_TH1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_IPC_EDGE, SNR_IPC_EDGE_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, SNR_Y4LUT2, SNR_Y_CPX8) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, SNR_Y4LUT2, SNR_Y_CPX7) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, SNR_Y4LUT2, SNR_Y_CPX6) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, SNR_Y4LUT2, SNR_Y_CPX5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, SNR_Y4LUT1, SNR_Y_CPX4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, SNR_Y4LUT1, SNR_Y_CPX3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, SNR_Y4LUT1, SNR_Y_CPX2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, SNR_Y4LUT1, SNR_Y_CPX1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_Y4LUT5, SNR_Y_SCALE_CPY8) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_Y4LUT4, SNR_Y_SCALE_CPY7) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_Y4LUT4, SNR_Y_SCALE_CPY6) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_Y4LUT4, SNR_Y_SCALE_CPY5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_Y4LUT4, SNR_Y_SCALE_CPY4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_Y4LUT3, SNR_Y_SCALE_CPY3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_Y4LUT3, SNR_Y_SCALE_CPY2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_Y4LUT3, SNR_Y_SCALE_CPY1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_Y4LUT3, SNR_Y_SCALE_CPY0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_Y4LUT7, SNR_Y_SCALE_SP8) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, SNR_SLK1, SNR_SLK_X3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, SNR_SLK1, SNR_SLK_X2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, SNR_SLK1, SNR_SLK_X1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_SLK2, SNR_SLK_GAIN3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_SLK2, SNR_SLK_GAIN2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_SLK2, SNR_SLK_GAIN1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_SLK2, SNR_SLK_GAIN0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, SNR_SLK3, SNR_SLK_SP3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_SLK4, SNR_SLK_C_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STD1, SNR_STD_ADAPTIVE_L0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STD1, SNR_STD_ADAPTIVE_L1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STD1, SNR_STD_ADAPTIVE_L2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STD1, SNR_STD_ADAPTIVE_L3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STD2, SNR_STD_TO_AI_ACT_RATIO) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STD2, SNR_STD_TO_ACT_RATIO) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STD2, SNR_ACT_TO_STD_RATIO) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_ACT1, SNR_ACT_DIF_LO_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_ACT1, SNR_ACT_DIF_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_ACT1, SNR_ACT_DIF_HI_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_ACT1, SNR_Y_ACT_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_ACT2, SNR_Y_ACT_CEN_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_ACT2, SNR_Y_ACT_CEN_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_ACT2, SNR_Y_ACT_CEN_OFT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STDCON1, SNR_Y_L0_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STDCON1, SNR_Y_L1_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STDCON2, SNR_Y_L2_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STDCON2, SNR_Y_L3_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, SNR_STDCON3, SNR_C_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STDCON3, SNR_C_REF_Y_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STDCON4, SNR_C_REF_Y_EDGE_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STDCON4, SNR_Y_STD_V_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STDCON4, SNR_C_STD_V_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STDCON4, SNR_FLT_RNG_ACC) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STDCON5, SNR_FLT_RNG1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STDCON5, SNR_FLT_RNG2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STDCON6, SNR_FLT_RNG3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_STDCON6, SNR_FLT_RNG4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_CATH, SNR_C_ALPHA_TH1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_CATH, SNR_C_ALPHA_TH2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_CATH, SNR_C_ALPHA_TH3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_CATH, SNR_C_ALPHA_TH4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YLVL0, SNR_Y_L3_RNG_RAT_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YLVL0, SNR_Y_L2_RNG_RAT_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YLVL0, SNR_Y_L1_RNG_RAT_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YLVL0, SNR_Y_L3_RNG_RAT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YLVL0, SNR_Y_L2_RNG_RAT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YLVL0, SNR_Y_L1_RNG_RAT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YLVL1, SNR_Y_L3_HF_W) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YLVL1, SNR_Y_L2_HF_W) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YLVL1, SNR_Y_L1_HF_W) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_YLVL1, SNR_Y_L0_HF_W) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_COR, SNR_Y_HF_BAL_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_COR, SNR_Y_HF_BAL_MODE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_COR, SNR_Y_HF_CLIP) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_COR, SNR_C_HF_BAL_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_COR, SNR_Y_HF_CORE_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_COR, SNR_Y_HF_CORE_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_ACT4, SNR_Y_DITH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_ACT4, SNR_Y_HF_ACT_SP4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_ACT3, SNR_Y_HF_ACT_Y4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_ACT2, SNR_Y_HF_ACT_Y3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_ACT2, SNR_Y_HF_ACT_Y2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_ACT2, SNR_Y_HF_ACT_Y1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_ACT2, SNR_Y_HF_ACT_Y0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_ACT1, SNR_Y_HF_ACT_X4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_ACT1, SNR_Y_HF_ACT_X3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_ACT1, SNR_Y_HF_ACT_X2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_ACT1, SNR_Y_HF_ACT_X1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_LUMA4, SNR_Y_HF_LUMA_SP4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_LUMA3, SNR_Y_HF_LUMA_Y4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_LUMA2, SNR_Y_HF_LUMA_Y3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_LUMA2, SNR_Y_HF_LUMA_Y2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_LUMA2, SNR_Y_HF_LUMA_Y1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_LUMA2, SNR_Y_HF_LUMA_Y0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_LUMA1, SNR_Y_HF_LUMA_X4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_LUMA1, SNR_Y_HF_LUMA_X3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_LUMA1, SNR_Y_HF_LUMA_X2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_HF_LUMA1, SNR_Y_HF_LUMA_X1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, SNR_ACTC, SNR_C_DITH_V) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, SNR_ACTC, SNR_C_DITH_U) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, SNR_ACTC, SNR_C_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, SNR_ACTC, SNR_RSV) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNR_SKIN_CON, SNR_SKIN_C_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, SNR_RSV1, SNR_RSV1) \

#endif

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
    T& rSmoothSNR) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // SNR settings for upper ISO, lower Zoom
    // SNR settings for lower ISO, lower Zoom
    // SNR settings for upper ISO, upper Zoom
    // SNR settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_SNR =
      mtk::isphal::GET_PROP("vendor.debug.smooth_snr.enable", 0);

    INTER_LOG_IF(DB_enable_SNR,
        "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
        __FUNCTION__, \
        u4RealISO, \
        u4UpperISO, \
        u4LowerISO);
    INTER_LOG_IF(DB_enable_SNR, \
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

    FOR_SNR_ELEMENTS_INTPL(rSmoothSNR, \
      rLowerLowerSNR, rUpperLowerSNR, \
      rLowerUpperSNR, rUpperUpperSNR, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_SNR != 0) {
      FOR_SNR_ELEMENTS_LOG(rSmoothSNR, \
        rLowerLowerSNR, rUpperLowerSNR, \
        rLowerUpperSNR, rUpperUpperSNR, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_SNR)
    }

    Smooth_SNR_0(\
      u4RealISO, \
      u4RealZoom, \
      u4UpperISO, \
      u4LowerISO, \
      u4UpperZoom, \
      u4LowerZoom, \
      rUpperLowerSNR, \
      rLowerLowerSNR, \
      rUpperUpperSNR, \
      rLowerUpperSNR, \
      rSmoothSNR);
}


// interpolation core
#ifndef SNR_USE_META_BUFFER
#define FOR_SNR_ELEMENTS_3DINTPL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o)\
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_TBL_V1, 2) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_TBL_U1, 2) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_TBL_Y1, 2) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_TBL_V0, 2) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_TBL_U0, 2) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_TBL_Y0, 2) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_TBL_PRC, 5) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_TABLE_EN, 5) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_TBL_BASE_STD, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_PFLT_IDX, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SLK_LINK, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_TNR_LINK, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_L3_OFF, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_C_FLT_IDX, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_FLT3_IDX, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_FLT2_IDX, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_FLT1_IDX, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_ENY, 5) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_ENC, 5) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_SM_EDGE_STR, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_SM_EDGE_SL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_SM_EDGE_TH, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_C_SM_EDGE_STR, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_C_SM_EDGE, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_SM_EDGE, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_NLM_EDGE_TH, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_NLM_EDGE_SL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_NLM_ACT_TH, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_NLM_ACT_SL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_IM_DECT_LV, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_IM_ACT_TH, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_IM_TH, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_SLOPE_H_TH, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_SLOPE_V_TH, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_VERT_SIGMA, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_SLOPE_MODE, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_VERT_ACT_TH, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CEN_GAIN_HI_TH_LPF, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CEN_GAIN_LO_TH_LPF, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CEN_GAIN_HI_TH, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CEN_GAIN_LO_TH, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_IPC_VAR_TH0, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_IPC_VAR_TH1, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_IPC_VAR_SL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_IPC_EDGE_TH0, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_IPC_EDGE_TH1, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_IPC_EDGE_SL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_Y_CPX8, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_Y_CPX7, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_Y_CPX6, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_Y_CPX5, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_Y_CPX4, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_Y_CPX3, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_Y_CPX2, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_Y_CPX1, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_SCALE_CPY8, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_SCALE_CPY7, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_SCALE_CPY6, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_SCALE_CPY5, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_SCALE_CPY4, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_SCALE_CPY3, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_SCALE_CPY2, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_SCALE_CPY1, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_SCALE_CPY0, 4) \
  DEC_3D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_SCALE_SP8, 4, 32) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_SLK_X3, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_SLK_X2, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_SLK_X1, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SLK_GAIN3, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SLK_GAIN2, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SLK_GAIN1, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SLK_GAIN0, 4) \
  DEC_3D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SLK_SP3, 4, 64) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SLK_C_GAIN, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STD_ADAPTIVE_L0, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STD_ADAPTIVE_L1, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STD_ADAPTIVE_L2, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STD_ADAPTIVE_L3, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STD_TO_AI_ACT_RATIO, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STD_TO_ACT_RATIO, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_ACT_TO_STD_RATIO, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_ACT_DIF_LO_TH, 4) \
  DEC_3D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_ACT_DIF_GAIN, 4, 16) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_ACT_DIF_HI_TH, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_ACT_BLD, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_ACT_CEN_TH, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_ACT_CEN_GAIN, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_ACT_CEN_OFT, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_L0_STD, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_L1_STD, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_L2_STD, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_L3_STD, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_C_STD, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_C_REF_Y_STD, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_C_REF_Y_EDGE_STD, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_STD_V_GAIN, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_C_STD_V_GAIN, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_FLT_RNG_ACC, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_FLT_RNG1, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_FLT_RNG2, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_FLT_RNG3, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_FLT_RNG4, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_C_ALPHA_TH1, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_C_ALPHA_TH2, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_C_ALPHA_TH3, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_C_ALPHA_TH4, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_L3_RNG_RAT_SL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_L2_RNG_RAT_SL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_L1_RNG_RAT_SL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_L3_RNG_RAT_TH, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_L2_RNG_RAT_TH, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_L1_RNG_RAT_TH, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_L3_HF_W, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_L2_HF_W, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_L1_HF_W, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_L0_HF_W, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_BAL_STR, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_BAL_MODE, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_CLIP, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_C_HF_BAL_STR, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_CORE_SL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_CORE_TH, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_Y_DITH, 4) \
  DEC_3D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_ACT_SP4, 4, 64) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_ACT_Y4, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_ACT_Y3, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_ACT_Y2, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_ACT_Y1, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_ACT_Y0, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_ACT_X4, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_ACT_X3, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_ACT_X2, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_ACT_X1, 4) \
  DEC_3D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_LUMA_SP4, 4, 64) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_LUMA_Y4, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_LUMA_Y3, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_LUMA_Y2, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_LUMA_Y1, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_LUMA_Y0, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_LUMA_X4, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_LUMA_X3, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_LUMA_X2, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_LUMA_X1, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_C_DITH_V, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_C_DITH_U, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_C_BLD, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_RSV, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SKIN_C_GAIN, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_RSV1, 2) \

#else
#define FOR_SNR_ELEMENTS_3DINTPL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o)\
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CON1, SNR_TBL_PRC, 5) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CON1, SNR_TABLE_EN, 5) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CON1, SNR_TBL_BASE_STD, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CON1, SNR_Y_PFLT_IDX, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CON1, SNR_SLK_LINK, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CON1, SNR_TNR_LINK, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CON1, SNR_Y_L3_OFF, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CON1, SNR_C_FLT_IDX, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CON1, SNR_Y_FLT3_IDX, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CON1, SNR_Y_FLT2_IDX, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CON1, SNR_Y_FLT1_IDX, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CON1, SNR_ENY, 5) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CON1, SNR_ENC, 5) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SM_EDGE, SNR_Y_SM_EDGE_STR, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SM_EDGE, SNR_Y_SM_EDGE_SL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SM_EDGE, SNR_Y_SM_EDGE_TH, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SM_EDGE, SNR_C_SM_EDGE_STR, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SM_EDGE, SNR_C_SM_EDGE, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SM_EDGE, SNR_Y_SM_EDGE, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YNLM, SNR_Y_NLM_EDGE_TH, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YNLM, SNR_Y_NLM_EDGE_SL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YNLM, SNR_Y_NLM_ACT_TH, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YNLM, SNR_Y_NLM_ACT_SL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YIMP, SNR_Y_IM_DECT_LV, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YIMP, SNR_Y_IM_ACT_TH, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YIMP, SNR_Y_IM_TH, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YAD2, SNR_Y_SLOPE_H_TH, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YAD2, SNR_Y_SLOPE_V_TH, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YAD2, SNR_Y_VERT_SIGMA, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YAD2, SNR_Y_SLOPE_MODE, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YAD2, SNR_Y_VERT_ACT_TH, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YAD1, SNR_CEN_GAIN_HI_TH_LPF, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YAD1, SNR_CEN_GAIN_LO_TH_LPF, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YAD1, SNR_CEN_GAIN_HI_TH, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YAD1, SNR_CEN_GAIN_LO_TH, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_IPC_VAR, SNR_IPC_VAR_TH0, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_IPC_VAR, SNR_IPC_VAR_TH1, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_IPC_VAR, SNR_IPC_VAR_SL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_IPC_EDGE, SNR_IPC_EDGE_TH0, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_IPC_EDGE, SNR_IPC_EDGE_TH1, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_IPC_EDGE, SNR_IPC_EDGE_SL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y4LUT2, SNR_Y_CPX8, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y4LUT2, SNR_Y_CPX7, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y4LUT2, SNR_Y_CPX6, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y4LUT2, SNR_Y_CPX5, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y4LUT1, SNR_Y_CPX4, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y4LUT1, SNR_Y_CPX3, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y4LUT1, SNR_Y_CPX2, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y4LUT1, SNR_Y_CPX1, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y4LUT5, SNR_Y_SCALE_CPY8, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y4LUT4, SNR_Y_SCALE_CPY7, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y4LUT4, SNR_Y_SCALE_CPY6, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y4LUT4, SNR_Y_SCALE_CPY5, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y4LUT4, SNR_Y_SCALE_CPY4, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y4LUT3, SNR_Y_SCALE_CPY3, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y4LUT3, SNR_Y_SCALE_CPY2, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y4LUT3, SNR_Y_SCALE_CPY1, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y4LUT3, SNR_Y_SCALE_CPY0, 4) \
  DEC_3D_SIGN_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y4LUT7, SNR_Y_SCALE_SP8, 4, 32) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SLK1, SNR_SLK_X3, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SLK1, SNR_SLK_X2, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SLK1, SNR_SLK_X1, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SLK2, SNR_SLK_GAIN3, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SLK2, SNR_SLK_GAIN2, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SLK2, SNR_SLK_GAIN1, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SLK2, SNR_SLK_GAIN0, 4) \
  DEC_3D_SIGN_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SLK3, SNR_SLK_SP3, 4, 64) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SLK4, SNR_SLK_C_GAIN, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STD1, SNR_STD_ADAPTIVE_L0, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STD1, SNR_STD_ADAPTIVE_L1, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STD1, SNR_STD_ADAPTIVE_L2, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STD1, SNR_STD_ADAPTIVE_L3, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STD2, SNR_STD_TO_AI_ACT_RATIO, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STD2, SNR_STD_TO_ACT_RATIO, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STD2, SNR_ACT_TO_STD_RATIO, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_ACT1, SNR_ACT_DIF_LO_TH, 4) \
  DEC_3D_SIGN_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_ACT1, SNR_ACT_DIF_GAIN, 4, 16) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_ACT1, SNR_ACT_DIF_HI_TH, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_ACT1, SNR_Y_ACT_BLD, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_ACT2, SNR_Y_ACT_CEN_TH, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_ACT2, SNR_Y_ACT_CEN_GAIN, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_ACT2, SNR_Y_ACT_CEN_OFT, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STDCON1, SNR_Y_L0_STD, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STDCON1, SNR_Y_L1_STD, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STDCON2, SNR_Y_L2_STD, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STDCON2, SNR_Y_L3_STD, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STDCON3, SNR_C_STD, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STDCON3, SNR_C_REF_Y_STD, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STDCON4, SNR_C_REF_Y_EDGE_STD, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STDCON4, SNR_Y_STD_V_GAIN, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STDCON4, SNR_C_STD_V_GAIN, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STDCON4, SNR_FLT_RNG_ACC, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STDCON5, SNR_FLT_RNG1, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STDCON5, SNR_FLT_RNG2, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STDCON6, SNR_FLT_RNG3, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STDCON6, SNR_FLT_RNG4, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CATH, SNR_C_ALPHA_TH1, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CATH, SNR_C_ALPHA_TH2, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CATH, SNR_C_ALPHA_TH3, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CATH, SNR_C_ALPHA_TH4, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YLVL0, SNR_Y_L3_RNG_RAT_SL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YLVL0, SNR_Y_L2_RNG_RAT_SL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YLVL0, SNR_Y_L1_RNG_RAT_SL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YLVL0, SNR_Y_L3_RNG_RAT_TH, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YLVL0, SNR_Y_L2_RNG_RAT_TH, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YLVL0, SNR_Y_L1_RNG_RAT_TH, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YLVL1, SNR_Y_L3_HF_W, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YLVL1, SNR_Y_L2_HF_W, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YLVL1, SNR_Y_L1_HF_W, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YLVL1, SNR_Y_L0_HF_W, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_COR, SNR_Y_HF_BAL_STR, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_COR, SNR_Y_HF_BAL_MODE, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_COR, SNR_Y_HF_CLIP, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_COR, SNR_C_HF_BAL_STR, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_COR, SNR_Y_HF_CORE_SL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_COR, SNR_Y_HF_CORE_TH, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_ACT4, SNR_Y_DITH, 4) \
  DEC_3D_SIGN_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_ACT4, SNR_Y_HF_ACT_SP4, 4, 64) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_ACT3, SNR_Y_HF_ACT_Y4, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_ACT2, SNR_Y_HF_ACT_Y3, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_ACT2, SNR_Y_HF_ACT_Y2, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_ACT2, SNR_Y_HF_ACT_Y1, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_ACT2, SNR_Y_HF_ACT_Y0, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_ACT1, SNR_Y_HF_ACT_X4, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_ACT1, SNR_Y_HF_ACT_X3, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_ACT1, SNR_Y_HF_ACT_X2, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_ACT1, SNR_Y_HF_ACT_X1, 4) \
  DEC_3D_SIGN_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_LUMA4, SNR_Y_HF_LUMA_SP4, 4, 64) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_LUMA3, SNR_Y_HF_LUMA_Y4, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_LUMA2, SNR_Y_HF_LUMA_Y3, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_LUMA2, SNR_Y_HF_LUMA_Y2, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_LUMA2, SNR_Y_HF_LUMA_Y1, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_LUMA2, SNR_Y_HF_LUMA_Y0, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_LUMA1, SNR_Y_HF_LUMA_X4, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_LUMA1, SNR_Y_HF_LUMA_X3, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_LUMA1, SNR_Y_HF_LUMA_X2, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_LUMA1, SNR_Y_HF_LUMA_X1, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_ACTC, SNR_C_DITH_V, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_ACTC, SNR_C_DITH_U, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_ACTC, SNR_C_BLD, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_ACTC, SNR_RSV, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SKIN_CON, SNR_SKIN_C_GAIN, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_RSV1, SNR_RSV1, 2) \

#endif

// interpolation log
#ifndef SNR_USE_META_BUFFER
#define FOR_SNR_ELEMENTS_3DLOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o)\
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_TBL_V1) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_TBL_U1) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_TBL_Y1) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_TBL_V0) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_TBL_U0) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_TBL_Y0) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_TBL_PRC) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_TABLE_EN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_TBL_BASE_STD) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_PFLT_IDX) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_SLK_LINK) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_TNR_LINK) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_Y_L3_OFF) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_C_FLT_IDX) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_FLT3_IDX) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_FLT2_IDX) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_FLT1_IDX) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_ENY) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_ENC) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_SM_EDGE_STR) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_SM_EDGE_SL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_SM_EDGE_TH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_C_SM_EDGE_STR) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_C_SM_EDGE) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_Y_SM_EDGE) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_NLM_EDGE_TH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_NLM_EDGE_SL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_NLM_ACT_TH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_NLM_ACT_SL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_IM_DECT_LV) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_IM_ACT_TH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_Y_IM_TH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_SLOPE_H_TH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_SLOPE_V_TH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_VERT_SIGMA) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_SLOPE_MODE) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_VERT_ACT_TH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CEN_GAIN_HI_TH_LPF) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CEN_GAIN_LO_TH_LPF) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CEN_GAIN_HI_TH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CEN_GAIN_LO_TH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_IPC_VAR_TH0) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_IPC_VAR_TH1) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_IPC_VAR_SL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_IPC_EDGE_TH0) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_IPC_EDGE_TH1) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_IPC_EDGE_SL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_Y_CPX8) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_Y_CPX7) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_Y_CPX6) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_Y_CPX5) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_Y_CPX4) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_Y_CPX3) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_Y_CPX2) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_Y_CPX1) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_SCALE_CPY8) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_SCALE_CPY7) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_SCALE_CPY6) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_SCALE_CPY5) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_SCALE_CPY4) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_SCALE_CPY3) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_SCALE_CPY2) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_SCALE_CPY1) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_SCALE_CPY0) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_SCALE_SP8) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_SLK_X3) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_SLK_X2) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_SLK_X1) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_SLK_GAIN3) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_SLK_GAIN2) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_SLK_GAIN1) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_SLK_GAIN0) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_SLK_SP3) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SLK_C_GAIN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STD_ADAPTIVE_L0) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STD_ADAPTIVE_L1) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STD_ADAPTIVE_L2) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STD_ADAPTIVE_L3) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STD_TO_AI_ACT_RATIO) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STD_TO_ACT_RATIO) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_ACT_TO_STD_RATIO) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_ACT_DIF_LO_TH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_ACT_DIF_GAIN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_ACT_DIF_HI_TH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_Y_ACT_BLD) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_ACT_CEN_TH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_ACT_CEN_GAIN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_ACT_CEN_OFT) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_Y_L0_STD) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_Y_L1_STD) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_Y_L2_STD) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_Y_L3_STD) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_C_STD) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_C_REF_Y_STD) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_C_REF_Y_EDGE_STD) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_STD_V_GAIN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_C_STD_V_GAIN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_FLT_RNG_ACC) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_FLT_RNG1) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_FLT_RNG2) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_FLT_RNG3) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_FLT_RNG4) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_C_ALPHA_TH1) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_C_ALPHA_TH2) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_C_ALPHA_TH3) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_C_ALPHA_TH4) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_L3_RNG_RAT_SL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_L2_RNG_RAT_SL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_L1_RNG_RAT_SL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_L3_RNG_RAT_TH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_L2_RNG_RAT_TH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_L1_RNG_RAT_TH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_Y_L3_HF_W) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_Y_L2_HF_W) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_Y_L1_HF_W) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_Y_L0_HF_W) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_BAL_STR) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_BAL_MODE) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_CLIP) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_C_HF_BAL_STR) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_CORE_SL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_CORE_TH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_Y_DITH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_ACT_SP4) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_ACT_Y4) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_ACT_Y3) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_ACT_Y2) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_ACT_Y1) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_ACT_Y0) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_ACT_X4) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_ACT_X3) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_ACT_X2) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_ACT_X1) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_LUMA_SP4) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_LUMA_Y4) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_LUMA_Y3) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_LUMA_Y2) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_LUMA_Y1) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_LUMA_Y0) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_LUMA_X4) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_LUMA_X3) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_LUMA_X2) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y_HF_LUMA_X1) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_C_DITH_V) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_C_DITH_U) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_C_BLD) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_RSV) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SKIN_C_GAIN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, SNR_RSV1) \

#else
#define FOR_SNR_ELEMENTS_3DLOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o)\
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CON1, SNR_TBL_PRC) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CON1, SNR_TABLE_EN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CON1, SNR_TBL_BASE_STD) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CON1, SNR_Y_PFLT_IDX) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CON1, SNR_SLK_LINK) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CON1, SNR_TNR_LINK) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CON1, SNR_Y_L3_OFF) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CON1, SNR_C_FLT_IDX) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CON1, SNR_Y_FLT3_IDX) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CON1, SNR_Y_FLT2_IDX) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CON1, SNR_Y_FLT1_IDX) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CON1, SNR_ENY) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CON1, SNR_ENC) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SM_EDGE, SNR_Y_SM_EDGE_STR) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SM_EDGE, SNR_Y_SM_EDGE_SL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SM_EDGE, SNR_Y_SM_EDGE_TH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SM_EDGE, SNR_C_SM_EDGE_STR) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SM_EDGE, SNR_C_SM_EDGE) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SM_EDGE, SNR_Y_SM_EDGE) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YNLM, SNR_Y_NLM_EDGE_TH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YNLM, SNR_Y_NLM_EDGE_SL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YNLM, SNR_Y_NLM_ACT_TH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YNLM, SNR_Y_NLM_ACT_SL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YIMP, SNR_Y_IM_DECT_LV) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YIMP, SNR_Y_IM_ACT_TH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YIMP, SNR_Y_IM_TH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YAD2, SNR_Y_SLOPE_H_TH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YAD2, SNR_Y_SLOPE_V_TH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YAD2, SNR_Y_VERT_SIGMA) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YAD2, SNR_Y_SLOPE_MODE) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YAD2, SNR_Y_VERT_ACT_TH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YAD1, SNR_CEN_GAIN_HI_TH_LPF) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YAD1, SNR_CEN_GAIN_LO_TH_LPF) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YAD1, SNR_CEN_GAIN_HI_TH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YAD1, SNR_CEN_GAIN_LO_TH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_IPC_VAR, SNR_IPC_VAR_TH0) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_IPC_VAR, SNR_IPC_VAR_TH1) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_IPC_VAR, SNR_IPC_VAR_SL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_IPC_EDGE, SNR_IPC_EDGE_TH0) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_IPC_EDGE, SNR_IPC_EDGE_TH1) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_IPC_EDGE, SNR_IPC_EDGE_SL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y4LUT2, SNR_Y_CPX8) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y4LUT2, SNR_Y_CPX7) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y4LUT2, SNR_Y_CPX6) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y4LUT2, SNR_Y_CPX5) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y4LUT1, SNR_Y_CPX4) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y4LUT1, SNR_Y_CPX3) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y4LUT1, SNR_Y_CPX2) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y4LUT1, SNR_Y_CPX1) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y4LUT5, SNR_Y_SCALE_CPY8) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y4LUT4, SNR_Y_SCALE_CPY7) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y4LUT4, SNR_Y_SCALE_CPY6) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y4LUT4, SNR_Y_SCALE_CPY5) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y4LUT4, SNR_Y_SCALE_CPY4) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y4LUT3, SNR_Y_SCALE_CPY3) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y4LUT3, SNR_Y_SCALE_CPY2) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y4LUT3, SNR_Y_SCALE_CPY1) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y4LUT3, SNR_Y_SCALE_CPY0) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_Y4LUT7, SNR_Y_SCALE_SP8) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SLK1, SNR_SLK_X3) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SLK1, SNR_SLK_X2) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SLK1, SNR_SLK_X1) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SLK2, SNR_SLK_GAIN3) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SLK2, SNR_SLK_GAIN2) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SLK2, SNR_SLK_GAIN1) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SLK2, SNR_SLK_GAIN0) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SLK3, SNR_SLK_SP3) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SLK4, SNR_SLK_C_GAIN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STD1, SNR_STD_ADAPTIVE_L0) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STD1, SNR_STD_ADAPTIVE_L1) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STD1, SNR_STD_ADAPTIVE_L2) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STD1, SNR_STD_ADAPTIVE_L3) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STD2, SNR_STD_TO_AI_ACT_RATIO) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STD2, SNR_STD_TO_ACT_RATIO) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STD2, SNR_ACT_TO_STD_RATIO) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_ACT1, SNR_ACT_DIF_LO_TH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_ACT1, SNR_ACT_DIF_GAIN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_ACT1, SNR_ACT_DIF_HI_TH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_ACT1, SNR_Y_ACT_BLD) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_ACT2, SNR_Y_ACT_CEN_TH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_ACT2, SNR_Y_ACT_CEN_GAIN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_ACT2, SNR_Y_ACT_CEN_OFT) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STDCON1, SNR_Y_L0_STD) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STDCON1, SNR_Y_L1_STD) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STDCON2, SNR_Y_L2_STD) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STDCON2, SNR_Y_L3_STD) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STDCON3, SNR_C_STD) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STDCON3, SNR_C_REF_Y_STD) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STDCON4, SNR_C_REF_Y_EDGE_STD) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STDCON4, SNR_Y_STD_V_GAIN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STDCON4, SNR_C_STD_V_GAIN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STDCON4, SNR_FLT_RNG_ACC) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STDCON5, SNR_FLT_RNG1) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STDCON5, SNR_FLT_RNG2) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STDCON6, SNR_FLT_RNG3) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_STDCON6, SNR_FLT_RNG4) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CATH, SNR_C_ALPHA_TH1) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CATH, SNR_C_ALPHA_TH2) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CATH, SNR_C_ALPHA_TH3) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_CATH, SNR_C_ALPHA_TH4) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YLVL0, SNR_Y_L3_RNG_RAT_SL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YLVL0, SNR_Y_L2_RNG_RAT_SL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YLVL0, SNR_Y_L1_RNG_RAT_SL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YLVL0, SNR_Y_L3_RNG_RAT_TH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YLVL0, SNR_Y_L2_RNG_RAT_TH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YLVL0, SNR_Y_L1_RNG_RAT_TH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YLVL1, SNR_Y_L3_HF_W) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YLVL1, SNR_Y_L2_HF_W) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YLVL1, SNR_Y_L1_HF_W) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_YLVL1, SNR_Y_L0_HF_W) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_COR, SNR_Y_HF_BAL_STR) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_COR, SNR_Y_HF_BAL_MODE) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_COR, SNR_Y_HF_CLIP) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_COR, SNR_C_HF_BAL_STR) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_COR, SNR_Y_HF_CORE_SL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_COR, SNR_Y_HF_CORE_TH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_ACT4, SNR_Y_DITH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_ACT4, SNR_Y_HF_ACT_SP4) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_ACT3, SNR_Y_HF_ACT_Y4) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_ACT2, SNR_Y_HF_ACT_Y3) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_ACT2, SNR_Y_HF_ACT_Y2) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_ACT2, SNR_Y_HF_ACT_Y1) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_ACT2, SNR_Y_HF_ACT_Y0) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_ACT1, SNR_Y_HF_ACT_X4) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_ACT1, SNR_Y_HF_ACT_X3) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_ACT1, SNR_Y_HF_ACT_X2) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_ACT1, SNR_Y_HF_ACT_X1) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_LUMA4, SNR_Y_HF_LUMA_SP4) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_LUMA3, SNR_Y_HF_LUMA_Y4) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_LUMA2, SNR_Y_HF_LUMA_Y3) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_LUMA2, SNR_Y_HF_LUMA_Y2) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_LUMA2, SNR_Y_HF_LUMA_Y1) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_LUMA2, SNR_Y_HF_LUMA_Y0) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_LUMA1, SNR_Y_HF_LUMA_X4) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_LUMA1, SNR_Y_HF_LUMA_X3) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_LUMA1, SNR_Y_HF_LUMA_X2) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_HF_LUMA1, SNR_Y_HF_LUMA_X1) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_ACTC, SNR_C_DITH_V) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_ACTC, SNR_C_DITH_U) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_ACTC, SNR_C_BLD) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_ACTC, SNR_RSV) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_SKIN_CON, SNR_SKIN_C_GAIN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    SNR_RSV1, SNR_RSV1) \

#endif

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
    T& rSmoothSNR) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // SNR settings for upper ISO, lower Zoom
    // SNR settings for lower ISO, lower Zoom
    // SNR settings for upper ISO, upper Zoom
    // SNR settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_SNR =
      mtk::isphal::GET_PROP("vendor.debug.smooth_snr.enable", 0);

    INTER_LOG_IF(DB_enable_SNR,
        "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
        __FUNCTION__, \
        u4RealISO, \
        u4UpperISO, \
        u4LowerISO);
    INTER_LOG_IF(DB_enable_SNR, \
        "[%s()] u4RealZoom: %d, u4UpperZoom = %d, u4LowerZoom = %d\n", \
        __FUNCTION__, \
        u4RealZoom, \
        u4UpperZoom, \
        u4LowerZoom);
    INTER_LOG_IF(DB_enable_SNR, \
        "[%s()] u4RealGain: %d, u4UpperGain = %d, u4LowerGain = %d\n", \
        __FUNCTION__, \
        u4RealGain, \
        u4UpperGain, \
        u4LowerGain);

    // interpolation initial
    double RATIO_ISO_lo = 0.0;
    double RATIO_ISO_up = 0.0;
    double RATIO_Zoom_lo = 0.0;
    double RATIO_Zoom_up = 0.0;
    double RATIO_Gain_lo = 0.0;
    double RATIO_Gain_up = 0.0;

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

    if (u4RealGain <= u4LowerGain) {
        RATIO_Gain_lo = 1.0;
    } else if (u4RealGain >= u4UpperGain) {
        RATIO_Gain_lo = 0.0;
    } else {
        RATIO_Gain_lo = static_cast<double>(u4UpperGain - u4RealGain) /
          static_cast<double>(u4UpperGain - u4LowerGain);
    }

    RATIO_Gain_up = 1.0 - RATIO_Gain_lo;

    FOR_SNR_ELEMENTS_3DINTPL(rSmoothSNR, \
      rLowerLowerLowerSNR, rUpperLowerLowerSNR, \
      rLowerUpperLowerSNR, rUpperUpperLowerSNR, \
      rLowerLowerUpperSNR, rUpperLowerUpperSNR, \
      rLowerUpperUpperSNR, rUpperUpperUpperSNR, \
      RATIO_ISO_lo, RATIO_ISO_up, \
      RATIO_Zoom_lo, RATIO_Zoom_up, \
      RATIO_Gain_lo, RATIO_Gain_up)

    // log
    if (DB_enable_SNR != 0) {
      FOR_SNR_ELEMENTS_3DLOG(rSmoothSNR, \
      rLowerLowerLowerSNR, rUpperLowerLowerSNR, \
      rLowerUpperLowerSNR, rUpperUpperLowerSNR, \
      rLowerLowerUpperSNR, rUpperLowerUpperSNR, \
      rLowerUpperUpperSNR, rUpperUpperUpperSNR, \
      RATIO_ISO_lo, RATIO_ISO_up, \
      RATIO_Zoom_lo, RATIO_Zoom_up, \
      RATIO_Gain_lo, RATIO_Gain_up)
    }

    Smooth_SNR_0(\
      u4RealISO, \
      u4RealZoom, \
      u4UpperISO, \
      u4LowerISO, \
      u4UpperZoom, \
      u4LowerZoom, \
      rUpperLowerLowerSNR, \
      rLowerLowerLowerSNR, \
      rUpperUpperLowerSNR, \
      rLowerUpperLowerSNR, \
      rSmoothSNR);
}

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
    T& rSmoothSNR_CNT) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // SNR_CNT settings for upper ISO, lower Zoom
    // SNR_CNT settings for lower ISO, lower Zoom
    // SNR_CNT settings for upper ISO, upper Zoom
    // SNR_CNT settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_SNR_CNT =
      mtk::isphal::GET_PROP("vendor.debug.smooth_snrcnt.enable", 0);

    isp_snrcnt_Param rLowerSNR_CNT = \
      rLowerLowerSNR_CNT;
    isp_snrcnt_Param rUpperSNR_CNT = \
      rUpperLowerSNR_CNT;

    INTER_LOG_IF(DB_enable_SNR_CNT,
                "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
                __FUNCTION__, \
                u4RealISO, \
                u4UpperISO, \
                u4LowerISO);

    // interpolation initial
    double RATIO_ISO_lo = 0.0;
    double RATIO_ISO_up = 0.0;

    // protection for out-of-bound
    if (u4RealISO <= u4LowerISO) {
        RATIO_ISO_lo = 1;
    } else if (u4RealISO >= u4UpperISO) {
        RATIO_ISO_lo = 0;
    } else {
        RATIO_ISO_lo = static_cast<double>(u4UpperISO - u4RealISO) /
          static_cast<double>(u4UpperISO - u4LowerISO);
    }

    RATIO_ISO_up = 1.0 - RATIO_ISO_lo;

    // pre load value assignment
    #ifndef SNR_CNT_USE_META_BUFFER
MINT32 SNR_CNT_UV_GAIN2 =\
rSmoothSNR_CNT.SNR_CNT_UV_GAIN2;
MINT32 SNR_CNT_UV_GAIN1 =\
rSmoothSNR_CNT.SNR_CNT_UV_GAIN1;
MINT32 SNR_CNT_UV_X2 =\
rSmoothSNR_CNT.SNR_CNT_UV_X2;
MINT32 SNR_CNT_UV_X1 =\
rSmoothSNR_CNT.SNR_CNT_UV_X1;
MINT32 SNR_CNT_Y_CPY1 =\
rSmoothSNR_CNT.SNR_CNT_Y_CPY1;
MINT32 SNR_CNT_Y_CPX2 =\
rSmoothSNR_CNT.SNR_CNT_Y_CPX2;
MINT32 SNR_CNT_Y_CPX1 =\
rSmoothSNR_CNT.SNR_CNT_Y_CPX1;
MINT32 SNR_CNT_Y_CPY2 =\
rSmoothSNR_CNT.SNR_CNT_Y_CPY2;
MINT32 SNR_CNT_Y_CPY0 =\
rSmoothSNR_CNT.SNR_CNT_Y_CPY0;
MINT32 SNR_CNT_HUE_X2 =\
rSmoothSNR_CNT.SNR_CNT_HUE_X2;
MINT32 SNR_CNT_HUE_X1 =\
rSmoothSNR_CNT.SNR_CNT_HUE_X1;
MINT32 SNR_CNT_HUE_X4 =\
rSmoothSNR_CNT.SNR_CNT_HUE_X4;
MINT32 SNR_CNT_HUE_X3 =\
rSmoothSNR_CNT.SNR_CNT_HUE_X3;
MINT32 SNR_CNT_HUE_GAIN2 =\
rSmoothSNR_CNT.SNR_CNT_HUE_GAIN2;
MINT32 SNR_CNT_HUE_GAIN1 =\
rSmoothSNR_CNT.SNR_CNT_HUE_GAIN1;
MINT32 SNR_CNT_SLK_X3 =\
rSmoothSNR_CNT.SNR_CNT_SLK_X3;
MINT32 SNR_CNT_SLK_X2 =\
rSmoothSNR_CNT.SNR_CNT_SLK_X2;
MINT32 SNR_CNT_SLK_X1 =\
rSmoothSNR_CNT.SNR_CNT_SLK_X1;
MINT32 SNR_CNT_SLK_GAIN3 =\
rSmoothSNR_CNT.SNR_CNT_SLK_GAIN3;
MINT32 SNR_CNT_SLK_GAIN2 =\
rSmoothSNR_CNT.SNR_CNT_SLK_GAIN2;
MINT32 SNR_CNT_SLK_GAIN1 =\
rSmoothSNR_CNT.SNR_CNT_SLK_GAIN1;
MINT32 SNR_CNT_SLK_GAIN0 =\
rSmoothSNR_CNT.SNR_CNT_SLK_GAIN0;
#else
MINT32 SNR_CNT_UV_GAIN2 =\
GET_PARAM_FROM_META(rSmoothSNR_CNT, SNR_CNT_CON, SNR_CNT_UV_GAIN2);
MINT32 SNR_CNT_UV_GAIN1 =\
GET_PARAM_FROM_META(rSmoothSNR_CNT, SNR_CNT_UVLUT, SNR_CNT_UV_GAIN1);
MINT32 SNR_CNT_UV_X2 =\
GET_PARAM_FROM_META(rSmoothSNR_CNT, SNR_CNT_UVLUT, SNR_CNT_UV_X2);
MINT32 SNR_CNT_UV_X1 =\
GET_PARAM_FROM_META(rSmoothSNR_CNT, SNR_CNT_UVLUT, SNR_CNT_UV_X1);
MINT32 SNR_CNT_Y_CPY1 =\
GET_PARAM_FROM_META(rSmoothSNR_CNT, SNR_CNT_YLUT, SNR_CNT_Y_CPY1);
MINT32 SNR_CNT_Y_CPX2 =\
GET_PARAM_FROM_META(rSmoothSNR_CNT, SNR_CNT_YLUT, SNR_CNT_Y_CPX2);
MINT32 SNR_CNT_Y_CPX1 =\
GET_PARAM_FROM_META(rSmoothSNR_CNT, SNR_CNT_YLUT, SNR_CNT_Y_CPX1);
MINT32 SNR_CNT_Y_CPY2 =\
GET_PARAM_FROM_META(rSmoothSNR_CNT, SNR_CNT_YLUT2, SNR_CNT_Y_CPY2);
MINT32 SNR_CNT_Y_CPY0 =\
GET_PARAM_FROM_META(rSmoothSNR_CNT, SNR_CNT_YLUT2, SNR_CNT_Y_CPY0);
MINT32 SNR_CNT_HUE_X2 =\
GET_PARAM_FROM_META(rSmoothSNR_CNT, SNR_CNT_HUE1, SNR_CNT_HUE_X2);
MINT32 SNR_CNT_HUE_X1 =\
GET_PARAM_FROM_META(rSmoothSNR_CNT, SNR_CNT_HUE1, SNR_CNT_HUE_X1);
MINT32 SNR_CNT_HUE_X4 =\
GET_PARAM_FROM_META(rSmoothSNR_CNT, SNR_CNT_HUE2, SNR_CNT_HUE_X4);
MINT32 SNR_CNT_HUE_X3 =\
GET_PARAM_FROM_META(rSmoothSNR_CNT, SNR_CNT_HUE2, SNR_CNT_HUE_X3);
MINT32 SNR_CNT_HUE_GAIN2 =\
GET_PARAM_FROM_META(rSmoothSNR_CNT, SNR_CNT_HUE3, SNR_CNT_HUE_GAIN2);
MINT32 SNR_CNT_HUE_GAIN1 =\
GET_PARAM_FROM_META(rSmoothSNR_CNT, SNR_CNT_HUE3, SNR_CNT_HUE_GAIN1);
MINT32 SNR_CNT_SLK_X3 =\
GET_PARAM_FROM_META(rSmoothSNR_CNT, SNR_CNT_L4LUT1, SNR_CNT_SLK_X3);
MINT32 SNR_CNT_SLK_X2 =\
GET_PARAM_FROM_META(rSmoothSNR_CNT, SNR_CNT_L4LUT1, SNR_CNT_SLK_X2);
MINT32 SNR_CNT_SLK_X1 =\
GET_PARAM_FROM_META(rSmoothSNR_CNT, SNR_CNT_L4LUT1, SNR_CNT_SLK_X1);
MINT32 SNR_CNT_SLK_GAIN3 =\
GET_PARAM_FROM_META(rSmoothSNR_CNT, SNR_CNT_L4LUT2, SNR_CNT_SLK_GAIN3);
MINT32 SNR_CNT_SLK_GAIN2 =\
GET_PARAM_FROM_META(rSmoothSNR_CNT, SNR_CNT_L4LUT2, SNR_CNT_SLK_GAIN2);
MINT32 SNR_CNT_SLK_GAIN1 =\
GET_PARAM_FROM_META(rSmoothSNR_CNT, SNR_CNT_L4LUT2, SNR_CNT_SLK_GAIN1);
MINT32 SNR_CNT_SLK_GAIN0 =\
GET_PARAM_FROM_META(rSmoothSNR_CNT, SNR_CNT_L4LUT2, SNR_CNT_SLK_GAIN0);
#endif

    // Slope Calculation
MINT32 SNR_CNT_UV_GAIN_SP1 = 0;
{
MINT32 x1 = SNR_CNT_UV_X1;
MINT32 x2 = SNR_CNT_UV_X2;
MINT32 y1 = SNR_CNT_UV_GAIN1;
MINT32 y2 = SNR_CNT_UV_GAIN2;
double slope_prc = 32;
MINT32 slope_min = 0;
MINT32 slope_max = 1023;

double S1 = (x2 == x1) ? 0 : slope_prc * (y2 - y1) / (x2 - x1);

S1 = (S1 > slope_max) ? slope_max : ((S1 < slope_min) ? slope_min : S1);

SNR_CNT_UV_GAIN_SP1 = (S1 > 0) ? (MINT32)(S1 + 0.5) : (MINT32)(S1 - 0.5);
}
#ifndef SNR_CNT_USE_META_BUFFER
    rSmoothSNR_CNT.SNR_CNT_UV_GAIN_SP1 =\
SNR_CNT_UV_GAIN_SP1;
#else
    GET_PARAM_FROM_META(rSmoothSNR_CNT, \
    SNR_CNT_UVLUT_SP, SNR_CNT_UV_GAIN_SP1) =\
SNR_CNT_UV_GAIN_SP1;
#endif

MINT32 SNR_CNT_Y_SP1 = 0;
MINT32 SNR_CNT_Y_SP0 = 0;
{
MINT32 x0 = 0;
MINT32 x1 = SNR_CNT_Y_CPX1;
MINT32 x2 = SNR_CNT_Y_CPX2;
MINT32 y0 = SNR_CNT_Y_CPY0;
MINT32 y1 = SNR_CNT_Y_CPY1;
MINT32 y2 = SNR_CNT_Y_CPY2;
double slope_prc = 32;
MINT32 slope_min = 0;
MINT32 slope_max = 127;

double S0 = (x1 == x0) ? 0 : slope_prc * (y1 - y0) / (x1 - x0);
double S1 = (x2 == x1) ? 0 : slope_prc * (y2 - y1) / (x2 - x1);

S0 = (S0 > slope_max) ? slope_max : ((S0 < slope_min) ? slope_min : S0);
S1 = (S1 > slope_max) ? slope_max : ((S1 < slope_min) ? slope_min : S1);

SNR_CNT_Y_SP0 = (S0 > 0) ? (MINT32)(S0 + 0.5) : (MINT32)(S0 - 0.5);
SNR_CNT_Y_SP1 = (S1 > 0) ? (MINT32)(S1 + 0.5) : (MINT32)(S1 - 0.5);
}
#ifndef SNR_CNT_USE_META_BUFFER
    rSmoothSNR_CNT.SNR_CNT_Y_SP1 =\
SNR_CNT_Y_SP1;
    rSmoothSNR_CNT.SNR_CNT_Y_SP0 =\
SNR_CNT_Y_SP0;
#else
    GET_PARAM_FROM_META(rSmoothSNR_CNT, SNR_CNT_YLUT, SNR_CNT_Y_SP1) =\
SNR_CNT_Y_SP1;
    GET_PARAM_FROM_META(rSmoothSNR_CNT, SNR_CNT_YLUT2, SNR_CNT_Y_SP0) =\
SNR_CNT_Y_SP0;
#endif

MINT32 SNR_CNT_HUE_SP2 = 0;
MINT32 SNR_CNT_HUE_SP1 = 0;
{
MINT32 x1 = SNR_CNT_HUE_X1;
MINT32 x2 = SNR_CNT_HUE_X2;
MINT32 x3 = SNR_CNT_HUE_X3;
MINT32 x4 = SNR_CNT_HUE_X4;
MINT32 y1 = SNR_CNT_HUE_GAIN1;
MINT32 y2 = SNR_CNT_HUE_GAIN2;
double slope_prc = 32;
MINT32 slope_min = -128;
MINT32 slope_max = 127;

double S1 = (x2 == x1) ? 0 : slope_prc * (y2 - y1) / (x2 - x1);
double S2 = (x4 == x3) ? 0 : slope_prc * (y1 - y2) / (x4 - x3);

S1 = (S1 > slope_max) ? slope_max : ((S1 < slope_min) ? slope_min : S1);
S2 = (S2 > slope_max) ? slope_max : ((S2 < slope_min) ? slope_min : S2);

SNR_CNT_HUE_SP1 = (S1 > 0) ? (MINT32)(S1 + 0.5) : (MINT32)(S1 - 0.5);
SNR_CNT_HUE_SP2 = (S2 > 0) ? (MINT32)(S2 + 0.5) : (MINT32)(S2 - 0.5);
}
    SNR_CNT_HUE_SP2 =\
InterConvert2Pos(SNR_CNT_HUE_SP2, 256);
    SNR_CNT_HUE_SP1 =\
InterConvert2Pos(SNR_CNT_HUE_SP1, 256);
#ifndef SNR_CNT_USE_META_BUFFER
    rSmoothSNR_CNT.SNR_CNT_HUE_SP2 =\
SNR_CNT_HUE_SP2;
    rSmoothSNR_CNT.SNR_CNT_HUE_SP1 =\
SNR_CNT_HUE_SP1;
#else
    GET_PARAM_FROM_META(rSmoothSNR_CNT, SNR_CNT_HUE3, SNR_CNT_HUE_SP2) =\
SNR_CNT_HUE_SP2;
    GET_PARAM_FROM_META(rSmoothSNR_CNT, SNR_CNT_HUE3, SNR_CNT_HUE_SP1) =\
SNR_CNT_HUE_SP1;
#endif

MINT32 SNR_CNT_SLK_SP2 = 0;
MINT32 SNR_CNT_SLK_SP1 = 0;
MINT32 SNR_CNT_SLK_SP0 = 0;
{
MINT32 x0 = 0;
MINT32 x1 = SNR_CNT_SLK_X1;
MINT32 x2 = SNR_CNT_SLK_X2;
MINT32 x3 = SNR_CNT_SLK_X3;
MINT32 y0 = SNR_CNT_SLK_GAIN0;
MINT32 y1 = SNR_CNT_SLK_GAIN1;
MINT32 y2 = SNR_CNT_SLK_GAIN2;
MINT32 y3 = SNR_CNT_SLK_GAIN3;
double slope_prc = 128;
MINT32 slope_min = -31;
MINT32 slope_max = 31;

double S0 = (x1 == x0) ? 0 : slope_prc * (y1 - y0) / (x1 - x0);
double S1 = (x2 == x1) ? 0 : slope_prc * (y2 - y1) / (x2 - x1);
double S2 = (x3 == x2) ? 0 : slope_prc * (y3 - y2) / (x3 - x2);

S0 = (S0 > slope_max) ? slope_max : ((S0 < slope_min) ? slope_min : S0);
S1 = (S1 > slope_max) ? slope_max : ((S1 < slope_min) ? slope_min : S1);
S2 = (S2 > slope_max) ? slope_max : ((S2 < slope_min) ? slope_min : S2);

SNR_CNT_SLK_SP0 = (S0 > 0) ? (MINT32)(S0 + 0.5) : (MINT32)(S0 - 0.5);
SNR_CNT_SLK_SP1 = (S1 > 0) ? (MINT32)(S1 + 0.5) : (MINT32)(S1 - 0.5);
SNR_CNT_SLK_SP2 = (S2 > 0) ? (MINT32)(S2 + 0.5) : (MINT32)(S2 - 0.5);
}
    SNR_CNT_SLK_SP2 =\
InterConvert2Pos(SNR_CNT_SLK_SP2, 64);
    SNR_CNT_SLK_SP1 =\
InterConvert2Pos(SNR_CNT_SLK_SP1, 64);
    SNR_CNT_SLK_SP0 =\
InterConvert2Pos(SNR_CNT_SLK_SP0, 64);
#ifndef SNR_CNT_USE_META_BUFFER
    rSmoothSNR_CNT.SNR_CNT_SLK_SP2 =\
SNR_CNT_SLK_SP2;
    rSmoothSNR_CNT.SNR_CNT_SLK_SP1 =\
SNR_CNT_SLK_SP1;
    rSmoothSNR_CNT.SNR_CNT_SLK_SP0 =\
SNR_CNT_SLK_SP0;
#else
    GET_PARAM_FROM_META(rSmoothSNR_CNT, SNR_CNT_L4LUT3, SNR_CNT_SLK_SP2) =\
SNR_CNT_SLK_SP2;
    GET_PARAM_FROM_META(rSmoothSNR_CNT, SNR_CNT_L4LUT3, SNR_CNT_SLK_SP1) =\
SNR_CNT_SLK_SP1;
    GET_PARAM_FROM_META(rSmoothSNR_CNT, SNR_CNT_L4LUT3, SNR_CNT_SLK_SP0) =\
SNR_CNT_SLK_SP0;
#endif

    // logging
        INTER_LOG_IF(DB_enable_SNR_CNT, \
"[L,S,U]SNR_CNT_UV_GAIN_SP1 = %d, %d, %d", \
rLowerLowerSNR_CNT.SNR_CNT_UV_GAIN_SP1, \
SNR_CNT_UV_GAIN_SP1, \
rUpperLowerSNR_CNT.SNR_CNT_UV_GAIN_SP1);
    INTER_LOG_IF(DB_enable_SNR_CNT, \
"[L,S,U]SNR_CNT_Y_SP1 = %d, %d, %d", \
rLowerLowerSNR_CNT.SNR_CNT_Y_SP1, \
SNR_CNT_Y_SP1, \
rUpperLowerSNR_CNT.SNR_CNT_Y_SP1);
    INTER_LOG_IF(DB_enable_SNR_CNT, \
"[L,S,U]SNR_CNT_Y_SP0 = %d, %d, %d", \
rLowerLowerSNR_CNT.SNR_CNT_Y_SP0, \
SNR_CNT_Y_SP0, \
rUpperLowerSNR_CNT.SNR_CNT_Y_SP0);
    INTER_LOG_IF(DB_enable_SNR_CNT, \
"[L,S,U]SNR_CNT_HUE_SP2 = %d, %d, %d", \
rLowerLowerSNR_CNT.SNR_CNT_HUE_SP2, \
SNR_CNT_HUE_SP2, \
rUpperLowerSNR_CNT.SNR_CNT_HUE_SP2);
    INTER_LOG_IF(DB_enable_SNR_CNT, \
"[L,S,U]SNR_CNT_HUE_SP1 = %d, %d, %d", \
rLowerLowerSNR_CNT.SNR_CNT_HUE_SP1, \
SNR_CNT_HUE_SP1, \
rUpperLowerSNR_CNT.SNR_CNT_HUE_SP1);
    INTER_LOG_IF(DB_enable_SNR_CNT, \
"[L,S,U]SNR_CNT_SLK_SP2 = %d, %d, %d", \
rLowerLowerSNR_CNT.SNR_CNT_SLK_SP2, \
SNR_CNT_SLK_SP2, \
rUpperLowerSNR_CNT.SNR_CNT_SLK_SP2);
    INTER_LOG_IF(DB_enable_SNR_CNT, \
"[L,S,U]SNR_CNT_SLK_SP1 = %d, %d, %d", \
rLowerLowerSNR_CNT.SNR_CNT_SLK_SP1, \
SNR_CNT_SLK_SP1, \
rUpperLowerSNR_CNT.SNR_CNT_SLK_SP1);
    INTER_LOG_IF(DB_enable_SNR_CNT, \
"[L,S,U]SNR_CNT_SLK_SP0 = %d, %d, %d", \
rLowerLowerSNR_CNT.SNR_CNT_SLK_SP0, \
SNR_CNT_SLK_SP0, \
rUpperLowerSNR_CNT.SNR_CNT_SLK_SP0);
}


// interpolation core
#ifndef SNR_CNT_USE_META_BUFFER
  #define FOR_SNR_CNT_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_CNT_Y_CPX3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_CNT_UV_GAIN2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_CNT_SLK_MODE, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_CNT_SLK_LINK, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_CNT_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_CNT_Y_CPY1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_CNT_Y_CPX2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_CNT_Y_CPX1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_CNT_UV_GAIN1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_CNT_UV_X3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_CNT_UV_X2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_CNT_UV_X1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_CNT_Y_CPY2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_CNT_Y_CPY0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_CNT_Y_SP2, 0) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, SNR_CNT_CEN_V, 0, 64) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, SNR_CNT_CEN_U, 0, 64) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_CNT_UV_GAIN_SP2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_CNT_HUE_X2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_CNT_HUE_X1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_CNT_HUE_X4, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_CNT_HUE_X3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_CNT_HUE_GAIN2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_CNT_HUE_GAIN1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_CNT_SLK_X3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_CNT_SLK_X2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_CNT_SLK_X1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_CNT_SLK_GAIN3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_CNT_SLK_GAIN2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_CNT_SLK_GAIN1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_CNT_SLK_GAIN0, 0) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, SNR_CNT_SLK_SP3, 0, 64) \

#else
  #define FOR_SNR_CNT_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SNR_CNT_CON, SNR_CNT_Y_CPX3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SNR_CNT_CON, SNR_CNT_UV_GAIN2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SNR_CNT_CON, SNR_CNT_SLK_MODE, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SNR_CNT_CON, SNR_CNT_SLK_LINK, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SNR_CNT_CON, SNR_CNT_EN, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SNR_CNT_YLUT, SNR_CNT_Y_CPY1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SNR_CNT_YLUT, SNR_CNT_Y_CPX2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SNR_CNT_YLUT, SNR_CNT_Y_CPX1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SNR_CNT_UVLUT, SNR_CNT_UV_GAIN1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SNR_CNT_UVLUT, SNR_CNT_UV_X3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SNR_CNT_UVLUT, SNR_CNT_UV_X2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SNR_CNT_UVLUT, SNR_CNT_UV_X1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SNR_CNT_YLUT2, SNR_CNT_Y_CPY2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SNR_CNT_YLUT2, SNR_CNT_Y_CPY0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SNR_CNT_YLUT2, SNR_CNT_Y_SP2, 0) \
  DEC_1D_SIGN_CAL_META(a, b, c, f, g, j, \
    SNR_CNT_SAT_CTRL, SNR_CNT_CEN_V, 0, 64) \
  DEC_1D_SIGN_CAL_META(a, b, c, f, g, j, \
    SNR_CNT_SAT_CTRL, SNR_CNT_CEN_U, 0, 64) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    SNR_CNT_UVLUT_SP, SNR_CNT_UV_GAIN_SP2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SNR_CNT_HUE1, SNR_CNT_HUE_X2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SNR_CNT_HUE1, SNR_CNT_HUE_X1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SNR_CNT_HUE2, SNR_CNT_HUE_X4, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SNR_CNT_HUE2, SNR_CNT_HUE_X3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SNR_CNT_HUE3, SNR_CNT_HUE_GAIN2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SNR_CNT_HUE3, SNR_CNT_HUE_GAIN1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SNR_CNT_L4LUT1, SNR_CNT_SLK_X3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SNR_CNT_L4LUT1, SNR_CNT_SLK_X2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SNR_CNT_L4LUT1, SNR_CNT_SLK_X1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    SNR_CNT_L4LUT2, SNR_CNT_SLK_GAIN3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    SNR_CNT_L4LUT2, SNR_CNT_SLK_GAIN2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    SNR_CNT_L4LUT2, SNR_CNT_SLK_GAIN1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    SNR_CNT_L4LUT2, SNR_CNT_SLK_GAIN0, 0) \
  DEC_1D_SIGN_CAL_META(a, b, c, f, g, j, \
    SNR_CNT_L4LUT3, SNR_CNT_SLK_SP3, 0, 64) \

#endif

// interpolation log
#ifndef SNR_CNT_USE_META_BUFFER
  #define FOR_SNR_CNT_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_CNT_Y_CPX3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_CNT_UV_GAIN2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_CNT_SLK_MODE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_CNT_SLK_LINK) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_CNT_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_CNT_Y_CPY1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_CNT_Y_CPX2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_CNT_Y_CPX1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_CNT_UV_GAIN1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_CNT_UV_X3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_CNT_UV_X2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_CNT_UV_X1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_CNT_Y_CPY2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_CNT_Y_CPY0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_CNT_Y_SP2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_CNT_CEN_V) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_CNT_CEN_U) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_CNT_UV_GAIN_SP2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_CNT_HUE_X2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_CNT_HUE_X1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_CNT_HUE_X4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_CNT_HUE_X3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_CNT_HUE_GAIN2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_CNT_HUE_GAIN1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_CNT_SLK_X3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_CNT_SLK_X2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_CNT_SLK_X1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_CNT_SLK_GAIN3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_CNT_SLK_GAIN2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_CNT_SLK_GAIN1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_CNT_SLK_GAIN0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_CNT_SLK_SP3) \

#else
  #define FOR_SNR_CNT_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_CNT_CON, SNR_CNT_Y_CPX3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_CNT_CON, SNR_CNT_UV_GAIN2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_CNT_CON, SNR_CNT_SLK_MODE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_CNT_CON, SNR_CNT_SLK_LINK) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_CNT_CON, SNR_CNT_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_CNT_YLUT, SNR_CNT_Y_CPY1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_CNT_YLUT, SNR_CNT_Y_CPX2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_CNT_YLUT, SNR_CNT_Y_CPX1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_CNT_UVLUT, SNR_CNT_UV_GAIN1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_CNT_UVLUT, SNR_CNT_UV_X3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_CNT_UVLUT, SNR_CNT_UV_X2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_CNT_UVLUT, SNR_CNT_UV_X1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_CNT_YLUT2, SNR_CNT_Y_CPY2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_CNT_YLUT2, SNR_CNT_Y_CPY0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_CNT_YLUT2, SNR_CNT_Y_SP2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_CNT_SAT_CTRL, SNR_CNT_CEN_V) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_CNT_SAT_CTRL, SNR_CNT_CEN_U) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    SNR_CNT_UVLUT_SP, SNR_CNT_UV_GAIN_SP2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_CNT_HUE1, SNR_CNT_HUE_X2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_CNT_HUE1, SNR_CNT_HUE_X1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_CNT_HUE2, SNR_CNT_HUE_X4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_CNT_HUE2, SNR_CNT_HUE_X3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_CNT_HUE3, SNR_CNT_HUE_GAIN2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_CNT_HUE3, SNR_CNT_HUE_GAIN1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_CNT_L4LUT1, SNR_CNT_SLK_X3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_CNT_L4LUT1, SNR_CNT_SLK_X2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_CNT_L4LUT1, SNR_CNT_SLK_X1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_CNT_L4LUT2, SNR_CNT_SLK_GAIN3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_CNT_L4LUT2, SNR_CNT_SLK_GAIN2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_CNT_L4LUT2, SNR_CNT_SLK_GAIN1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_CNT_L4LUT2, SNR_CNT_SLK_GAIN0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_CNT_L4LUT3, SNR_CNT_SLK_SP3) \

#endif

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
    T& rSmoothSNR_CNT) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // SNR_CNT settings for upper ISO, lower Zoom
    // SNR_CNT settings for lower ISO, lower Zoom
    // SNR_CNT settings for upper ISO, upper Zoom
    // SNR_CNT settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_SNR_CNT =
      mtk::isphal::GET_PROP("vendor.debug.smooth_snrcnt.enable", 0);

    INTER_LOG_IF(DB_enable_SNR_CNT,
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

    FOR_SNR_CNT_ELEMENTS_INTPL(rSmoothSNR_CNT, \
      rLowerLowerSNR_CNT, rUpperLowerSNR_CNT, \
      rLowerUpperSNR_CNT, rUpperUpperSNR_CNT, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_SNR_CNT != 0) {
      FOR_SNR_CNT_ELEMENTS_LOG(rSmoothSNR_CNT, \
        rLowerLowerSNR_CNT, rUpperLowerSNR_CNT, \
        rLowerUpperSNR_CNT, rUpperUpperSNR_CNT, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_SNR_CNT)
    }

    Smooth_SNR_CNT_0(\
      u4RealISO, \
      u4RealZoom, \
      u4UpperISO, \
      u4LowerISO, \
      u4UpperZoom, \
      u4LowerZoom, \
      rUpperLowerSNR_CNT, \
      rLowerLowerSNR_CNT, \
      rUpperUpperSNR_CNT, \
      rLowerUpperSNR_CNT, \
      rSmoothSNR_CNT);
}

#if 0
// interpolation core
#ifndef SNR_FD_USE_META_BUFFER
  #define FOR_SNR_FD_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_FD_MAP_MAX_GAIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_FD_MAP_M_GAIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_FD_MAP_F_GAIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_FD_MAP_U_GAIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_FD_MAP_W_R, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_FD_MAP_H_R, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_FD_MAP_DOWN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_FD_MAP_Y_RANGE, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_FD_MAP_U_RANGE, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_FD_MAP_V_RANGE, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_FD_MAP_EYES_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_FD_MAP_EYES_SIZE_R, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_FD_MAP_EYES_CV_TH0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_FD_MAP_EYES_CV_TH1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_FD_MAP_SIZE_TH0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_FD_MAP_SIZE_TH1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_FD_MAP_SIZE_GAIN1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SNR_FD_MAP_GENDER_BAL_EN, 0) \

#else
  #define FOR_SNR_FD_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    SNR_FD_MAP1_1, SNR_FD_MAP_MAX_GAIN, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    SNR_FD_MAP1_1, SNR_FD_MAP_M_GAIN, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    SNR_FD_MAP1_1, SNR_FD_MAP_F_GAIN, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    SNR_FD_MAP1_1, SNR_FD_MAP_U_GAIN, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SNR_FD_MAP1_2, SNR_FD_MAP_W_R, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SNR_FD_MAP1_2, SNR_FD_MAP_H_R, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SNR_FD_MAP1_3, SNR_FD_MAP_DOWN, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    SNR_FD_MAP1_3, SNR_FD_MAP_Y_RANGE, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    SNR_FD_MAP1_3, SNR_FD_MAP_U_RANGE, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    SNR_FD_MAP1_3, SNR_FD_MAP_V_RANGE, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    SNR_FD_MAP1_4, SNR_FD_MAP_EYES_EN, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    SNR_FD_MAP1_4, SNR_FD_MAP_EYES_SIZE_R, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    SNR_FD_MAP1_4, SNR_FD_MAP_EYES_CV_TH0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    SNR_FD_MAP1_4, SNR_FD_MAP_EYES_CV_TH1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    SNR_FD_MAP2_1, SNR_FD_MAP_SIZE_TH0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    SNR_FD_MAP2_1, SNR_FD_MAP_SIZE_TH1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    SNR_FD_MAP2_2, SNR_FD_MAP_SIZE_GAIN1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    SNR_FD_MAP2_2, SNR_FD_MAP_GENDER_BAL_EN, 0) \

#endif

// interpolation log
#ifndef SNR_FD_USE_META_BUFFER
  #define FOR_SNR_FD_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_FD_MAP_MAX_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_FD_MAP_M_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_FD_MAP_F_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_FD_MAP_U_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_FD_MAP_W_R) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_FD_MAP_H_R) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_FD_MAP_DOWN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_FD_MAP_Y_RANGE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_FD_MAP_U_RANGE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_FD_MAP_V_RANGE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_FD_MAP_EYES_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_FD_MAP_EYES_SIZE_R) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_FD_MAP_EYES_CV_TH0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_FD_MAP_EYES_CV_TH1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_FD_MAP_SIZE_TH0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_FD_MAP_SIZE_TH1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_FD_MAP_SIZE_GAIN1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SNR_FD_MAP_GENDER_BAL_EN) \

#else
  #define FOR_SNR_FD_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_FD_MAP1_1, SNR_FD_MAP_MAX_GAIN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_FD_MAP1_1, SNR_FD_MAP_M_GAIN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_FD_MAP1_1, SNR_FD_MAP_F_GAIN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_FD_MAP1_1, SNR_FD_MAP_U_GAIN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_FD_MAP1_2, SNR_FD_MAP_W_R) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_FD_MAP1_2, SNR_FD_MAP_H_R) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_FD_MAP1_3, SNR_FD_MAP_DOWN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_FD_MAP1_3, SNR_FD_MAP_Y_RANGE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_FD_MAP1_3, SNR_FD_MAP_U_RANGE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_FD_MAP1_3, SNR_FD_MAP_V_RANGE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_FD_MAP1_4, SNR_FD_MAP_EYES_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    SNR_FD_MAP1_4, SNR_FD_MAP_EYES_SIZE_R) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    SNR_FD_MAP1_4, SNR_FD_MAP_EYES_CV_TH0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    SNR_FD_MAP1_4, SNR_FD_MAP_EYES_CV_TH1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_FD_MAP2_1, SNR_FD_MAP_SIZE_TH0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SNR_FD_MAP2_1, SNR_FD_MAP_SIZE_TH1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    SNR_FD_MAP2_2, SNR_FD_MAP_SIZE_GAIN1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    SNR_FD_MAP2_2, SNR_FD_MAP_GENDER_BAL_EN) \

#endif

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
    T& rSmoothSNR_FD) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // SNR_FD settings for upper ISO, lower Zoom
    // SNR_FD settings for lower ISO, lower Zoom
    // SNR_FD settings for upper ISO, upper Zoom
    // SNR_FD settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_SNR_FD =
      mtk::isphal::GET_PROP("vendor.debug.smooth_snrfd.enable", 0);

    INTER_LOG_IF(DB_enable_SNR_FD,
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

    FOR_SNR_FD_ELEMENTS_INTPL(rSmoothSNR_FD, \
      rLowerLowerSNR_FD, rUpperLowerSNR_FD, \
      rLowerUpperSNR_FD, rUpperUpperSNR_FD, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_SNR_FD != 0) {
      FOR_SNR_FD_ELEMENTS_LOG(rSmoothSNR_FD, \
        rLowerLowerSNR_FD, rUpperLowerSNR_FD, \
        rLowerUpperSNR_FD, rUpperUpperSNR_FD, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_SNR_FD)
    }
}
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
    T& rSmoothSNR_TBL) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // SNR_TBL settings for upper ISO, lower Zoom
    // SNR_TBL settings for lower ISO, lower Zoom
    // SNR_TBL settings for upper ISO, upper Zoom
    // SNR_TBL settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_SNR_TBL =
      mtk::isphal::GET_PROP("vendor.debug.smooth_snrtbl.enable", 0);

    INTER_LOG_IF(DB_enable_SNR_TBL,
        "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
        __FUNCTION__, \
        u4RealISO, \
        u4UpperISO, \
        u4LowerISO);

    // interpolation initial
    double RATIO_ISO_lo = 0.0;
    double RATIO_ISO_up = 0.0;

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

    isp_snrtbl_Param rLower = \
      rLowerLowerSNR_TBL;
    isp_snrtbl_Param rUpper = \
      rUpperLowerSNR_TBL;

    for (int i = 0; i < SNR_TBL_NUM; ++i) {
      #ifndef SNR_TBL_USE_META_BUFFER
        rSmoothSNR_TBL.SNR_LUT[i] = InterParam1D(
          RATIO_ISO_lo, RATIO_ISO_up,
          rLower.SNR_LUT[i], rUpper.SNR_LUT[i], 2);
      #else
        GET_PARAM_FROM_META(rSmoothSNR_TBL, \
          SNR_LUT, SNR_LUT[i]) \
          = InterParam1D(
            RATIO_ISO_lo, RATIO_ISO_up,
            rLower.SNR_LUT[i], rUpper.SNR_LUT[i], 2);
      #endif
    }

    // logging
    #ifndef SNR_TBL_USE_META_BUFFER
    if (DB_enable_SNR_TBL) {
      INTER_LOG_IF(DB_enable_SNR_TBL, \
        "[S,L,U]SNR_LUT[0] = %d, %d, %d", \
        rSmoothSNR_TBL.SNR_LUT[0], \
        rLower.SNR_LUT[0], \
        rUpper.SNR_LUT[0]);
      INTER_LOG_IF(DB_enable_SNR_TBL, \
        "[S,L,U]SNR_LUT[127] = %d, %d, %d", \
        rSmoothSNR_TBL.SNR_LUT[127], \
        rLower.SNR_LUT[127], \
        rUpper.SNR_LUT[127]);
      INTER_LOG_IF(DB_enable_SNR_TBL, \
        "[S,L,U]SNR_LUT[255] = %d, %d, %d", \
        rSmoothSNR_TBL.SNR_LUT[255], \
        rLower.SNR_LUT[255], \
        rUpper.SNR_LUT[255]);
    }
    #endif
}

#ifndef FW_CSSNR_USE_META_BUFFER
template MVOID Smooth_FW_CSSNR<isp_fwcssnr_Param>(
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
    isp_fwcssnr_Param& rSmoothFW_CSSNR);
#else
SMOOTH_FW_CSSNR_META_TEMPLATE
#endif

#ifndef SNR_USE_META_BUFFER
template MVOID Smooth_SNR_0<isp_snr_Param>(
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

template MVOID Smooth_SNR<isp_snr_Param>(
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

template MVOID Smooth_3DIntpl_SNR<isp_snr_Param>(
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
#else
SMOOTH_SNR_META_TEMPLATE
#endif

#ifndef SNR_CNT_USE_META_BUFFER
template MVOID Smooth_SNR_CNT_0<isp_snrcnt_Param>(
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

template MVOID Smooth_SNR_CNT<isp_snrcnt_Param>(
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
#else
SMOOTH_SNR_CNT_META_TEMPLATE
#endif

#if 0
#ifndef SNR_FD_USE_META_BUFFER
template MVOID Smooth_SNR_FD<isp_snrfd_Param>(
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
    isp_snrfd_Param& rSmoothSNR_FD);
#else
SMOOTH_SNR_FD_META_TEMPLATE
#endif
#endif

#ifndef SNR_TBL_USE_META_BUFFER
template MVOID Smooth_SNR_TBL<isp_snrtbl_Param>(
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
#else
SMOOTH_SNR_TBL_META_TEMPLATE
#endif
