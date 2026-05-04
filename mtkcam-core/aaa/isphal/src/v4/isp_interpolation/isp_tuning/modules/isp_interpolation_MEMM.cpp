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
#ifndef MEMM_USE_META_BUFFER
  #define FOR_MEMM_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MEMM_GYRO_MV_TO_HMGF_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MEMM_INL_VAR_NONCONF_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MEMM_GYRO_STILL_THD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MEMM_GYRO_MATCH_CLUSTER_THD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MEMM_GYRO_TRIPOD_USERDEF_EN, 2) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MEMM_ROUGH_OR_THD_Y0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MEMM_ROUGH_OR_THD_Y4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MEMM_ROUGH_OR_THD_Y8, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MEMM_ROUGH_OR_THD_Y16, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MEMM_ROUGH_OR_THD_Y32, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MEMM_ROUGH_OR_THD_Y64, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MEMM_FMB_BLK_LVL_THD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MEMM_OR_MEAN_MV_VAR_MULTI, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MEMM_RANSAC_ITER_MAX, 2) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MEMM_STILL_HMGF_INL_THD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MEMM_RANSAC_HMGF_INL_THD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MEMM_REPEC_HMGF_INL_THD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MEMM_CONF_INLIER_CNT_X0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MEMM_CONF_INLIER_CNT_Y0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_INLIER_CNT_SLOPE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MEMM_CONF_INLIER_RTO_LX0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MEMM_CONF_INLIER_RTO_LY0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_INLIER_RTO_LSLOPE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MEMM_CONF_INLIER_RTO_HX0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MEMM_CONF_INLIER_RTO_HY0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_INLIER_RTO_HSLOPE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MEMM_INL_VAR_X0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MEMM_INL_VAR_Y0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MEMM_INL_VAR_SLOPE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MEMM_JACOBI_ITER_NUM, 2) \

#else
#if EN_MEDIAN_FILTER_INPUT
  #define FOR_MEMM_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_TOP, MEMM_GYRO_MV_TO_HMGF_EN, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_TOP, MEMM_INL_VAR_NONCONF_EN, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_GYRO_ANA, MEMM_GYRO_STILL_THD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_GYRO_ANA, MEMM_GYRO_MATCH_CLUSTER_THD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_GYRO_ANA, MEMM_GYRO_TRIPOD_USERDEF_EN, 2) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_OR_PARAM1, MEMM_ROUGH_OR_THD_Y0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_OR_PARAM1, MEMM_ROUGH_OR_THD_Y4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_OR_PARAM1, MEMM_ROUGH_OR_THD_Y8, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_OR_PARAM1, MEMM_ROUGH_OR_THD_Y16, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_OR_PARAM2, MEMM_ROUGH_OR_THD_Y32, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_OR_PARAM2, MEMM_ROUGH_OR_THD_Y64, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_OR_PARAM2, MEMM_FMB_BLK_LVL_THD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_OR_PARAM2, MEMM_OR_MEAN_MV_VAR_MULTI, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_RANSAC_PARAM, MEMM_RANSAC_ITER_MAX, 2) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_EVAL_PARAM1, MEMM_STILL_HMGF_INL_THD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_EVAL_PARAM1, MEMM_RANSAC_HMGF_INL_THD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_EVAL_PARAM2, MEMM_REPEC_HMGF_INL_THD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_PARAM1, MEMM_CONF_INLIER_CNT_X0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_PARAM1, MEMM_CONF_INLIER_CNT_Y0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_PARAM2, MEMM_CONF_INLIER_CNT_SLOPE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_PARAM3, MEMM_CONF_INLIER_RTO_LX0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_PARAM3, MEMM_CONF_INLIER_RTO_LY0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_PARAM4, MEMM_CONF_INLIER_RTO_LSLOPE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_PARAM5, MEMM_CONF_INLIER_RTO_HX0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_PARAM5, MEMM_CONF_INLIER_RTO_HY0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_PARAM6, MEMM_CONF_INLIER_RTO_HSLOPE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_INL_VAR_PARAM1, MEMM_INL_VAR_X0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_INL_VAR_PARAM1, MEMM_INL_VAR_Y0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_INL_VAR_PARAM2, MEMM_INL_VAR_SLOPE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_JACOBI_PARAM, MEMM_JACOBI_ITER_NUM, 2)
#else
  #define FOR_MEMM_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_TOP, MEMM_GYRO_MV_TO_HMGF_EN, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_TOP, MEMM_INL_VAR_NONCONF_EN, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_GYRO_ANA, MEMM_GYRO_STILL_THD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_GYRO_ANA, MEMM_GYRO_MATCH_CLUSTER_THD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_OR_PARAM1, MEMM_ROUGH_OR_THD_Y0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_OR_PARAM1, MEMM_ROUGH_OR_THD_Y4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_OR_PARAM1, MEMM_ROUGH_OR_THD_Y8, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_OR_PARAM1, MEMM_ROUGH_OR_THD_Y16, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_OR_PARAM2, MEMM_ROUGH_OR_THD_Y32, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_OR_PARAM2, MEMM_ROUGH_OR_THD_Y64, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_OR_PARAM2, MEMM_FMB_BLK_LVL_THD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_OR_PARAM2, MEMM_OR_MEAN_MV_VAR_MULTI, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_RANSAC_PARAM, MEMM_RANSAC_ITER_MAX, 2) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_EVAL_PARAM1, MEMM_STILL_HMGF_INL_THD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_EVAL_PARAM1, MEMM_RANSAC_HMGF_INL_THD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_EVAL_PARAM2, MEMM_REPEC_HMGF_INL_THD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_PARAM1, MEMM_CONF_INLIER_CNT_X0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_PARAM1, MEMM_CONF_INLIER_CNT_Y0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_PARAM2, MEMM_CONF_INLIER_CNT_SLOPE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_PARAM3, MEMM_CONF_INLIER_RTO_LX0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_PARAM3, MEMM_CONF_INLIER_RTO_LY0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_PARAM4, MEMM_CONF_INLIER_RTO_LSLOPE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_PARAM5, MEMM_CONF_INLIER_RTO_HX0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_PARAM5, MEMM_CONF_INLIER_RTO_HY0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_PARAM6, MEMM_CONF_INLIER_RTO_HSLOPE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_INL_VAR_PARAM1, MEMM_INL_VAR_X0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_INL_VAR_PARAM1, MEMM_INL_VAR_Y0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_INL_VAR_PARAM2, MEMM_INL_VAR_SLOPE, 4)
#endif
#endif

// interpolation log
#ifndef MEMM_USE_META_BUFFER
  #define FOR_MEMM_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MEMM_GYRO_MV_TO_HMGF_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MEMM_INL_VAR_NONCONF_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MEMM_GYRO_STILL_THD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MEMM_GYRO_MATCH_CLUSTER_THD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MEMM_GYRO_TRIPOD_USERDEF_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MEMM_ROUGH_OR_THD_Y0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MEMM_ROUGH_OR_THD_Y4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MEMM_ROUGH_OR_THD_Y8) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MEMM_ROUGH_OR_THD_Y16) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MEMM_ROUGH_OR_THD_Y32) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MEMM_ROUGH_OR_THD_Y64) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MEMM_FMB_BLK_LVL_THD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MEMM_OR_MEAN_MV_VAR_MULTI) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MEMM_RANSAC_ITER_MAX) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MEMM_STILL_HMGF_INL_THD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MEMM_RANSAC_HMGF_INL_THD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MEMM_REPEC_HMGF_INL_THD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MEMM_CONF_INLIER_CNT_X0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MEMM_CONF_INLIER_CNT_Y0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MEMM_CONF_INLIER_CNT_SLOPE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MEMM_CONF_INLIER_RTO_LX0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MEMM_CONF_INLIER_RTO_LY0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MEMM_CONF_INLIER_RTO_LSLOPE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MEMM_CONF_INLIER_RTO_HX0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MEMM_CONF_INLIER_RTO_HY0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MEMM_CONF_INLIER_RTO_HSLOPE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MEMM_INL_VAR_X0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MEMM_INL_VAR_Y0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MEMM_INL_VAR_SLOPE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MEMM_JACOBI_ITER_NUM) \

#else
#if EN_MEDIAN_FILTER_INPUT
  #define FOR_MEMM_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_TOP, MEMM_GYRO_MV_TO_HMGF_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_TOP, MEMM_INL_VAR_NONCONF_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_GYRO_ANA, MEMM_GYRO_STILL_THD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_GYRO_ANA, MEMM_GYRO_MATCH_CLUSTER_THD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_GYRO_ANA, MEMM_GYRO_TRIPOD_USERDEF_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_OR_PARAM1, MEMM_ROUGH_OR_THD_Y0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_OR_PARAM1, MEMM_ROUGH_OR_THD_Y4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_OR_PARAM1, MEMM_ROUGH_OR_THD_Y8) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_OR_PARAM1, MEMM_ROUGH_OR_THD_Y16) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_OR_PARAM2, MEMM_ROUGH_OR_THD_Y32) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_OR_PARAM2, MEMM_ROUGH_OR_THD_Y64) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_OR_PARAM2, MEMM_FMB_BLK_LVL_THD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_OR_PARAM2, MEMM_OR_MEAN_MV_VAR_MULTI) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_RANSAC_PARAM, MEMM_RANSAC_ITER_MAX) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_EVAL_PARAM1, MEMM_STILL_HMGF_INL_THD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_EVAL_PARAM1, MEMM_RANSAC_HMGF_INL_THD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_EVAL_PARAM2, MEMM_REPEC_HMGF_INL_THD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_PARAM1, MEMM_CONF_INLIER_CNT_X0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_PARAM1, MEMM_CONF_INLIER_CNT_Y0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_PARAM2, MEMM_CONF_INLIER_CNT_SLOPE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_PARAM3, MEMM_CONF_INLIER_RTO_LX0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_PARAM3, MEMM_CONF_INLIER_RTO_LY0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_PARAM4, MEMM_CONF_INLIER_RTO_LSLOPE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_PARAM5, MEMM_CONF_INLIER_RTO_HX0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_PARAM5, MEMM_CONF_INLIER_RTO_HY0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_PARAM6, MEMM_CONF_INLIER_RTO_HSLOPE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_INL_VAR_PARAM1, MEMM_INL_VAR_X0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_INL_VAR_PARAM1, MEMM_INL_VAR_Y0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_INL_VAR_PARAM2, MEMM_INL_VAR_SLOPE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_JACOBI_PARAM, MEMM_JACOBI_ITER_NUM)
#else
  #define FOR_MEMM_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_TOP, MEMM_GYRO_MV_TO_HMGF_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_TOP, MEMM_INL_VAR_NONCONF_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_GYRO_ANA, MEMM_GYRO_STILL_THD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_GYRO_ANA, MEMM_GYRO_MATCH_CLUSTER_THD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_OR_PARAM1, MEMM_ROUGH_OR_THD_Y0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_OR_PARAM1, MEMM_ROUGH_OR_THD_Y4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_OR_PARAM1, MEMM_ROUGH_OR_THD_Y8) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_OR_PARAM1, MEMM_ROUGH_OR_THD_Y16) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_OR_PARAM2, MEMM_ROUGH_OR_THD_Y32) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_OR_PARAM2, MEMM_ROUGH_OR_THD_Y64) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_OR_PARAM2, MEMM_FMB_BLK_LVL_THD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_OR_PARAM2, MEMM_OR_MEAN_MV_VAR_MULTI) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_RANSAC_PARAM, MEMM_RANSAC_ITER_MAX) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_EVAL_PARAM1, MEMM_STILL_HMGF_INL_THD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_EVAL_PARAM1, MEMM_RANSAC_HMGF_INL_THD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_EVAL_PARAM2, MEMM_REPEC_HMGF_INL_THD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_PARAM1, MEMM_CONF_INLIER_CNT_X0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_PARAM1, MEMM_CONF_INLIER_CNT_Y0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_PARAM2, MEMM_CONF_INLIER_CNT_SLOPE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_PARAM3, MEMM_CONF_INLIER_RTO_LX0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_PARAM3, MEMM_CONF_INLIER_RTO_LY0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_PARAM4, MEMM_CONF_INLIER_RTO_LSLOPE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_PARAM5, MEMM_CONF_INLIER_RTO_HX0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_PARAM5, MEMM_CONF_INLIER_RTO_HY0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_CONF_PARAM6, MEMM_CONF_INLIER_RTO_HSLOPE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_INL_VAR_PARAM1, MEMM_INL_VAR_X0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_INL_VAR_PARAM1, MEMM_INL_VAR_Y0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MEMM_INL_VAR_PARAM2, MEMM_INL_VAR_SLOPE)
#endif
#endif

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
    T& rSmoothMEMM) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // MEMM settings for upper ISO, lower Zoom
    // MEMM settings for lower ISO, lower Zoom
    // MEMM settings for upper ISO, upper Zoom
    // MEMM settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_MEMM =
      mtk::isphal::GET_PROP("vendor.debug.smooth_memm.enable", 0);

    INTER_LOG_IF(DB_enable_MEMM,
        "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
        __FUNCTION__, \
        u4RealISO, \
        u4UpperISO, \
        u4LowerISO);
    INTER_LOG_IF(DB_enable_MEMM, \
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

    FOR_MEMM_ELEMENTS_INTPL(rSmoothMEMM, \
      rLowerLowerMEMM, rUpperLowerMEMM, \
      rLowerUpperMEMM, rUpperUpperMEMM, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_MEMM != 0) {
      FOR_MEMM_ELEMENTS_LOG(rSmoothMEMM, \
        rLowerLowerMEMM, rUpperLowerMEMM, \
        rLowerUpperMEMM, rUpperUpperMEMM, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_MEMM)
    }
}

#if EN_MM_E1
#if !EN_FWMM
#ifndef MEMM_USE_META_BUFFER
template MVOID Smooth_MEMM<isp_memm_Param>(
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
#else
SMOOTH_MEMM_META_TEMPLATE
#endif
#endif
#endif
