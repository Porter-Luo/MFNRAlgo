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
#ifndef HG_USE_META_BUFFER
  #define FOR_HG_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HG_BACK_THRE_LEAST_NFP, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HG_BACK_THRE_NINLIER_CONF_MAP, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HG_BACK_CONF_THRE_NFP_MAX, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HG_BACK_CONF_THRE_NFP_MIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HG_BACK_CONF_THRE_ERR_MAX, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HG_BACK_CONF_THRE_ERR_MIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HG_BACK_OUTLIER_RM_NITER, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HG_BACK_THRE_OUTLIER_RATIO_VAR, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HG_BACK_LM_MAX_ITER, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HG_BACK_LM_THRE_STOP_DELTA, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HG_BACK_RANSAC_THRE_RATIO_STOP, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HG_BACK_RANSAC_THRE_RATIO_SUCC, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HG_BACK_RANSAC_THRE_INLIER, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HG_BACK_RANSAC_ITER_MAX, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HG_BACK_RANSAC_ITER_MIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HG_BACK_RANSAC_ITER_NFP_RATIO, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HG_FACE_THRE_LEAST_NFP, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HG_FACE_THRE_NINLIER_CONF_MAP, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HG_FACE_CONF_THRE_NFP_MAX, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HG_FACE_CONF_THRE_NFP_MIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HG_FACE_CONF_THRE_ERR_MAX, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HG_FACE_CONF_THRE_ERR_MIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HG_FACE_OUTLIER_RM_NITER, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HG_FACE_THRE_OUTLIER_RATIO_VAR, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HG_FACE_RAIN_OUTLIER_RM_NITER, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HG_FACE_RAIN_THRE_OUTLIER_RATIO_VAR, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HG_FACE_LM_MAX_ITER, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HG_FACE_RANSAC_THRE_RATIO_STOP, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HG_FACE_RANSAC_THRE_RATIO_SUCC, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HG_FACE_RANSAC_THRE_INLIER, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HG_FACE_RANSAC_ITER_MAX, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HG_FACE_RANSAC_ITER_MIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HG_FACE_RANSAC_ITER_NFP_RATIO, 0) \

#else
  #define FOR_HG_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HG_BACK_THRE_LEAST_NFP, HG_BACK_THRE_LEAST_NFP, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HG_BACK_THRE_NINLIER_CONF_MAP, HG_BACK_THRE_NINLIER_CONF_MAP, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HG_BACK_CONF_THRE_NFP_MAX, HG_BACK_CONF_THRE_NFP_MAX, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HG_BACK_CONF_THRE_NFP_MIN, HG_BACK_CONF_THRE_NFP_MIN, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HG_BACK_CONF_THRE_ERR_MAX, HG_BACK_CONF_THRE_ERR_MAX, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HG_BACK_CONF_THRE_ERR_MIN, HG_BACK_CONF_THRE_ERR_MIN, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HG_BACK_OUTLIER_RM_NITER, HG_BACK_OUTLIER_RM_NITER, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HG_BACK_THRE_OUTLIER_RATIO_VAR, HG_BACK_THRE_OUTLIER_RATIO_VAR, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HG_BACK_LM_MAX_ITER, HG_BACK_LM_MAX_ITER, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HG_BACK_LM_THRE_STOP_DELTA, HG_BACK_LM_THRE_STOP_DELTA, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HG_BACK_RANSAC_THRE_RATIO_STOP, HG_BACK_RANSAC_THRE_RATIO_STOP, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HG_BACK_RANSAC_THRE_RATIO_SUCC, HG_BACK_RANSAC_THRE_RATIO_SUCC, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HG_BACK_RANSAC_THRE_INLIER, HG_BACK_RANSAC_THRE_INLIER, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HG_BACK_RANSAC_ITER_MAX, HG_BACK_RANSAC_ITER_MAX, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HG_BACK_RANSAC_ITER_MIN, HG_BACK_RANSAC_ITER_MIN, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HG_BACK_RANSAC_ITER_NFP_RATIO, HG_BACK_RANSAC_ITER_NFP_RATIO, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HG_FACE_THRE_LEAST_NFP, HG_FACE_THRE_LEAST_NFP, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HG_FACE_THRE_NINLIER_CONF_MAP, HG_FACE_THRE_NINLIER_CONF_MAP, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HG_FACE_CONF_THRE_NFP_MAX, HG_FACE_CONF_THRE_NFP_MAX, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HG_FACE_CONF_THRE_NFP_MIN, HG_FACE_CONF_THRE_NFP_MIN, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HG_FACE_CONF_THRE_ERR_MAX, HG_FACE_CONF_THRE_ERR_MAX, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HG_FACE_CONF_THRE_ERR_MIN, HG_FACE_CONF_THRE_ERR_MIN, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HG_FACE_OUTLIER_RM_NITER, HG_FACE_OUTLIER_RM_NITER, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HG_FACE_THRE_OUTLIER_RATIO_VAR, HG_FACE_THRE_OUTLIER_RATIO_VAR, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HG_FACE_RAIN_OUTLIER_RM_NITER, HG_FACE_RAIN_OUTLIER_RM_NITER, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HG_FACE_RAIN_THRE_OUTLIER_RATIO_VAR, \
    HG_FACE_RAIN_THRE_OUTLIER_RATIO_VAR, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HG_FACE_LM_MAX_ITER, HG_FACE_LM_MAX_ITER, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HG_FACE_RANSAC_THRE_RATIO_STOP, HG_FACE_RANSAC_THRE_RATIO_STOP, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HG_FACE_RANSAC_THRE_RATIO_SUCC, HG_FACE_RANSAC_THRE_RATIO_SUCC, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HG_FACE_RANSAC_THRE_INLIER, HG_FACE_RANSAC_THRE_INLIER, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HG_FACE_RANSAC_ITER_MAX, HG_FACE_RANSAC_ITER_MAX, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HG_FACE_RANSAC_ITER_MIN, HG_FACE_RANSAC_ITER_MIN, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HG_FACE_RANSAC_ITER_NFP_RATIO, HG_FACE_RANSAC_ITER_NFP_RATIO, 0) \

#endif

// interpolation log
#ifndef HG_USE_META_BUFFER
  #define FOR_HG_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HG_BACK_THRE_LEAST_NFP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HG_BACK_THRE_NINLIER_CONF_MAP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HG_BACK_CONF_THRE_NFP_MAX) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HG_BACK_CONF_THRE_NFP_MIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HG_BACK_CONF_THRE_ERR_MAX) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HG_BACK_CONF_THRE_ERR_MIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HG_BACK_OUTLIER_RM_NITER) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HG_BACK_THRE_OUTLIER_RATIO_VAR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HG_BACK_LM_MAX_ITER) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HG_BACK_LM_THRE_STOP_DELTA) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HG_BACK_RANSAC_THRE_RATIO_STOP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HG_BACK_RANSAC_THRE_RATIO_SUCC) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HG_BACK_RANSAC_THRE_INLIER) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HG_BACK_RANSAC_ITER_MAX) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HG_BACK_RANSAC_ITER_MIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HG_BACK_RANSAC_ITER_NFP_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HG_FACE_THRE_LEAST_NFP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HG_FACE_THRE_NINLIER_CONF_MAP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HG_FACE_CONF_THRE_NFP_MAX) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HG_FACE_CONF_THRE_NFP_MIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HG_FACE_CONF_THRE_ERR_MAX) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HG_FACE_CONF_THRE_ERR_MIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HG_FACE_OUTLIER_RM_NITER) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HG_FACE_THRE_OUTLIER_RATIO_VAR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HG_FACE_RAIN_OUTLIER_RM_NITER) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HG_FACE_RAIN_THRE_OUTLIER_RATIO_VAR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HG_FACE_LM_MAX_ITER) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HG_FACE_RANSAC_THRE_RATIO_STOP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HG_FACE_RANSAC_THRE_RATIO_SUCC) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HG_FACE_RANSAC_THRE_INLIER) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HG_FACE_RANSAC_ITER_MAX) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HG_FACE_RANSAC_ITER_MIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HG_FACE_RANSAC_ITER_NFP_RATIO) \

#else
  #define FOR_HG_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HG_BACK_THRE_LEAST_NFP, HG_BACK_THRE_LEAST_NFP) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HG_BACK_THRE_NINLIER_CONF_MAP, HG_BACK_THRE_NINLIER_CONF_MAP) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HG_BACK_CONF_THRE_NFP_MAX, HG_BACK_CONF_THRE_NFP_MAX) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HG_BACK_CONF_THRE_NFP_MIN, HG_BACK_CONF_THRE_NFP_MIN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HG_BACK_CONF_THRE_ERR_MAX, HG_BACK_CONF_THRE_ERR_MAX) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HG_BACK_CONF_THRE_ERR_MIN, HG_BACK_CONF_THRE_ERR_MIN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HG_BACK_OUTLIER_RM_NITER, HG_BACK_OUTLIER_RM_NITER) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HG_BACK_THRE_OUTLIER_RATIO_VAR, HG_BACK_THRE_OUTLIER_RATIO_VAR) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HG_BACK_LM_MAX_ITER, HG_BACK_LM_MAX_ITER) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HG_BACK_LM_THRE_STOP_DELTA, HG_BACK_LM_THRE_STOP_DELTA) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HG_BACK_RANSAC_THRE_RATIO_STOP, HG_BACK_RANSAC_THRE_RATIO_STOP) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HG_BACK_RANSAC_THRE_RATIO_SUCC, HG_BACK_RANSAC_THRE_RATIO_SUCC) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HG_BACK_RANSAC_THRE_INLIER, HG_BACK_RANSAC_THRE_INLIER) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HG_BACK_RANSAC_ITER_MAX, HG_BACK_RANSAC_ITER_MAX) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HG_BACK_RANSAC_ITER_MIN, HG_BACK_RANSAC_ITER_MIN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HG_BACK_RANSAC_ITER_NFP_RATIO, HG_BACK_RANSAC_ITER_NFP_RATIO) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HG_FACE_THRE_LEAST_NFP, HG_FACE_THRE_LEAST_NFP) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HG_FACE_THRE_NINLIER_CONF_MAP, HG_FACE_THRE_NINLIER_CONF_MAP) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HG_FACE_CONF_THRE_NFP_MAX, HG_FACE_CONF_THRE_NFP_MAX) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HG_FACE_CONF_THRE_NFP_MIN, HG_FACE_CONF_THRE_NFP_MIN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HG_FACE_CONF_THRE_ERR_MAX, HG_FACE_CONF_THRE_ERR_MAX) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HG_FACE_CONF_THRE_ERR_MIN, HG_FACE_CONF_THRE_ERR_MIN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HG_FACE_OUTLIER_RM_NITER, HG_FACE_OUTLIER_RM_NITER) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HG_FACE_THRE_OUTLIER_RATIO_VAR, HG_FACE_THRE_OUTLIER_RATIO_VAR) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HG_FACE_RAIN_OUTLIER_RM_NITER, HG_FACE_RAIN_OUTLIER_RM_NITER) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HG_FACE_RAIN_THRE_OUTLIER_RATIO_VAR, HG_FACE_RAIN_THRE_OUTLIER_RATIO_VAR) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HG_FACE_LM_MAX_ITER, HG_FACE_LM_MAX_ITER) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HG_FACE_RANSAC_THRE_RATIO_STOP, HG_FACE_RANSAC_THRE_RATIO_STOP) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HG_FACE_RANSAC_THRE_RATIO_SUCC, HG_FACE_RANSAC_THRE_RATIO_SUCC) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HG_FACE_RANSAC_THRE_INLIER, HG_FACE_RANSAC_THRE_INLIER) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HG_FACE_RANSAC_ITER_MAX, HG_FACE_RANSAC_ITER_MAX) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HG_FACE_RANSAC_ITER_MIN, HG_FACE_RANSAC_ITER_MIN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HG_FACE_RANSAC_ITER_NFP_RATIO, HG_FACE_RANSAC_ITER_NFP_RATIO) \

#endif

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
    T& rSmoothHG) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // HG settings for upper ISO, lower Zoom
    // HG settings for lower ISO, lower Zoom
    // HG settings for upper ISO, upper Zoom
    // HG settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_HG =
      mtk::isphal::GET_PROP("vendor.debug.smooth_hg.enable", 0);

    INTER_LOG_IF(DB_enable_HG,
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

    FOR_HG_ELEMENTS_INTPL(rSmoothHG, \
      rLowerLowerHG, rUpperLowerHG, \
      rLowerUpperHG, rUpperUpperHG, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_HG != 0) {
      FOR_HG_ELEMENTS_LOG(rSmoothHG, \
        rLowerLowerHG, rUpperLowerHG, \
        rLowerUpperHG, rUpperUpperHG, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_HG)
    }
}

#ifndef HG_USE_META_BUFFER
template MVOID Smooth_HG<isp_hg_Param>(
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
    isp_hg_Param& rSmoothHG);
#else
SMOOTH_HG_META_TEMPLATE
#endif
