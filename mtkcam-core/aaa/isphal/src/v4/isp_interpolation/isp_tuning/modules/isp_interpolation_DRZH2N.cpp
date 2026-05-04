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
#ifndef SW_DRZH2N_USE_META_BUFFER
  #define FOR_SW_DRZH2N_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_R1A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_R1A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_R2A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_R2A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_R3A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_R3A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_R4A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_R4A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_R5A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_R5A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_R6A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_R6A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_R7A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_R7A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_R8A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_R8A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_T1A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_T1A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_T2A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_T2A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_T3A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_T3A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_T4A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_T4A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_T5A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_T5A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_T6A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_T6A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_T7A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_T7A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_T8A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_T8A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_T9A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_T9A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_D1A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_D1A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_D2A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_D2A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_R1B_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_R1B_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_R2B_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_R2B_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_R3B_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_R3B_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_R4B_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_R4B_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_R5B_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_R5B_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_R6B_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_R6B_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_R7B_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_R7B_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_R8B_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_R8B_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_T1B_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_T1B_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_T2B_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_T2B_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_T3B_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_T3B_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_T4B_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_T4B_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_T5B_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_T5B_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_T6B_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_T6B_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_T7B_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_T7B_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_T8B_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_T8B_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_T9B_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_T9B_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_O1A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_O1A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_O2A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_O2A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_O3A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_O3A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_O4A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_O4A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_O5A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_O5A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_O6A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    DRZH2N_SW_O6A_HORI_TBL_SEL, 4) \

#else
  #define FOR_SW_DRZH2N_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R1A_TBL, DRZH2N_SW_R1A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R1A_TBL, DRZH2N_SW_R1A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R2A_TBL, DRZH2N_SW_R2A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R2A_TBL, DRZH2N_SW_R2A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R3A_TBL, DRZH2N_SW_R3A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R3A_TBL, DRZH2N_SW_R3A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R4A_TBL, DRZH2N_SW_R4A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R4A_TBL, DRZH2N_SW_R4A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R5A_TBL, DRZH2N_SW_R5A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R5A_TBL, DRZH2N_SW_R5A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R6A_TBL, DRZH2N_SW_R6A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R6A_TBL, DRZH2N_SW_R6A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R7A_TBL, DRZH2N_SW_R7A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R7A_TBL, DRZH2N_SW_R7A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R8A_TBL, DRZH2N_SW_R8A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R8A_TBL, DRZH2N_SW_R8A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T1A_TBL, DRZH2N_SW_T1A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T1A_TBL, DRZH2N_SW_T1A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T2A_TBL, DRZH2N_SW_T2A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T2A_TBL, DRZH2N_SW_T2A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T3A_TBL, DRZH2N_SW_T3A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T3A_TBL, DRZH2N_SW_T3A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T4A_TBL, DRZH2N_SW_T4A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T4A_TBL, DRZH2N_SW_T4A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T5A_TBL, DRZH2N_SW_T5A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T5A_TBL, DRZH2N_SW_T5A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T6A_TBL, DRZH2N_SW_T6A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T6A_TBL, DRZH2N_SW_T6A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T7A_TBL, DRZH2N_SW_T7A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T7A_TBL, DRZH2N_SW_T7A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T8A_TBL, DRZH2N_SW_T8A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T8A_TBL, DRZH2N_SW_T8A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T9A_TBL, DRZH2N_SW_T9A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T9A_TBL, DRZH2N_SW_T9A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_D1A_TBL, DRZH2N_SW_D1A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_D1A_TBL, DRZH2N_SW_D1A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_D2A_TBL, DRZH2N_SW_D2A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_D2A_TBL, DRZH2N_SW_D2A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R1B_TBL, DRZH2N_SW_R1B_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R1B_TBL, DRZH2N_SW_R1B_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R2B_TBL, DRZH2N_SW_R2B_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R2B_TBL, DRZH2N_SW_R2B_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R3B_TBL, DRZH2N_SW_R3B_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R3B_TBL, DRZH2N_SW_R3B_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R4B_TBL, DRZH2N_SW_R4B_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R4B_TBL, DRZH2N_SW_R4B_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R5B_TBL, DRZH2N_SW_R5B_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R5B_TBL, DRZH2N_SW_R5B_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R6B_TBL, DRZH2N_SW_R6B_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R6B_TBL, DRZH2N_SW_R6B_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R7B_TBL, DRZH2N_SW_R7B_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R7B_TBL, DRZH2N_SW_R7B_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R8B_TBL, DRZH2N_SW_R8B_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R8B_TBL, DRZH2N_SW_R8B_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T1B_TBL, DRZH2N_SW_T1B_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T1B_TBL, DRZH2N_SW_T1B_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T2B_TBL, DRZH2N_SW_T2B_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T2B_TBL, DRZH2N_SW_T2B_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T3B_TBL, DRZH2N_SW_T3B_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T3B_TBL, DRZH2N_SW_T3B_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T4B_TBL, DRZH2N_SW_T4B_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T4B_TBL, DRZH2N_SW_T4B_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T5B_TBL, DRZH2N_SW_T5B_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T5B_TBL, DRZH2N_SW_T5B_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T6B_TBL, DRZH2N_SW_T6B_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T6B_TBL, DRZH2N_SW_T6B_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T7B_TBL, DRZH2N_SW_T7B_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T7B_TBL, DRZH2N_SW_T7B_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T8B_TBL, DRZH2N_SW_T8B_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T8B_TBL, DRZH2N_SW_T8B_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T9B_TBL, DRZH2N_SW_T9B_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T9B_TBL, DRZH2N_SW_T9B_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_O1A_TBL, DRZH2N_SW_O1A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_O1A_TBL, DRZH2N_SW_O1A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_O2A_TBL, DRZH2N_SW_O2A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_O2A_TBL, DRZH2N_SW_O2A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_O3A_TBL, DRZH2N_SW_O3A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_O3A_TBL, DRZH2N_SW_O3A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_O4A_TBL, DRZH2N_SW_O4A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_O4A_TBL, DRZH2N_SW_O4A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_O5A_TBL, DRZH2N_SW_O5A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_O5A_TBL, DRZH2N_SW_O5A_HORI_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_O6A_TBL, DRZH2N_SW_O6A_VERT_TBL_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_O6A_TBL, DRZH2N_SW_O6A_HORI_TBL_SEL, 4) \

#endif

// interpolation log
#ifndef SW_DRZH2N_USE_META_BUFFER
  #define FOR_SW_DRZH2N_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_R1A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_R1A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_R2A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_R2A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_R3A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_R3A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_R4A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_R4A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_R5A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_R5A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_R6A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_R6A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_R7A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_R7A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_R8A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_R8A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_T1A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_T1A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_T2A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_T2A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_T3A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_T3A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_T4A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_T4A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_T5A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_T5A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_T6A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_T6A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_T7A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_T7A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_T8A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_T8A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_T9A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_T9A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_D1A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_D1A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_D2A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_D2A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_R1B_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_R1B_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_R2B_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_R2B_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_R3B_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_R3B_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_R4B_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_R4B_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_R5B_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_R5B_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_R6B_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_R6B_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_R7B_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_R7B_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_R8B_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_R8B_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_T1B_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_T1B_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_T2B_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_T2B_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_T3B_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_T3B_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_T4B_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_T4B_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_T5B_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_T5B_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_T6B_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_T6B_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_T7B_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_T7B_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_T8B_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_T8B_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_T9B_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_T9B_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_O1A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_O1A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_O2A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_O2A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_O3A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_O3A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_O4A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_O4A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_O5A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_O5A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_O6A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, DRZH2N_SW_O6A_HORI_TBL_SEL) \

#else
  #define FOR_SW_DRZH2N_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R1A_TBL, DRZH2N_SW_R1A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R1A_TBL, DRZH2N_SW_R1A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R2A_TBL, DRZH2N_SW_R2A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R2A_TBL, DRZH2N_SW_R2A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R3A_TBL, DRZH2N_SW_R3A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R3A_TBL, DRZH2N_SW_R3A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R4A_TBL, DRZH2N_SW_R4A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R4A_TBL, DRZH2N_SW_R4A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R5A_TBL, DRZH2N_SW_R5A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R5A_TBL, DRZH2N_SW_R5A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R6A_TBL, DRZH2N_SW_R6A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R6A_TBL, DRZH2N_SW_R6A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R7A_TBL, DRZH2N_SW_R7A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R7A_TBL, DRZH2N_SW_R7A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R8A_TBL, DRZH2N_SW_R8A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R8A_TBL, DRZH2N_SW_R8A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T1A_TBL, DRZH2N_SW_T1A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T1A_TBL, DRZH2N_SW_T1A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T2A_TBL, DRZH2N_SW_T2A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T2A_TBL, DRZH2N_SW_T2A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T3A_TBL, DRZH2N_SW_T3A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T3A_TBL, DRZH2N_SW_T3A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T4A_TBL, DRZH2N_SW_T4A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T4A_TBL, DRZH2N_SW_T4A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T5A_TBL, DRZH2N_SW_T5A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T5A_TBL, DRZH2N_SW_T5A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T6A_TBL, DRZH2N_SW_T6A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T6A_TBL, DRZH2N_SW_T6A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T7A_TBL, DRZH2N_SW_T7A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T7A_TBL, DRZH2N_SW_T7A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T8A_TBL, DRZH2N_SW_T8A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T8A_TBL, DRZH2N_SW_T8A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T9A_TBL, DRZH2N_SW_T9A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T9A_TBL, DRZH2N_SW_T9A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_D1A_TBL, DRZH2N_SW_D1A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_D1A_TBL, DRZH2N_SW_D1A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_D2A_TBL, DRZH2N_SW_D2A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_D2A_TBL, DRZH2N_SW_D2A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R1B_TBL, DRZH2N_SW_R1B_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R1B_TBL, DRZH2N_SW_R1B_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R2B_TBL, DRZH2N_SW_R2B_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R2B_TBL, DRZH2N_SW_R2B_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R3B_TBL, DRZH2N_SW_R3B_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R3B_TBL, DRZH2N_SW_R3B_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R4B_TBL, DRZH2N_SW_R4B_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R4B_TBL, DRZH2N_SW_R4B_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R5B_TBL, DRZH2N_SW_R5B_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R5B_TBL, DRZH2N_SW_R5B_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R6B_TBL, DRZH2N_SW_R6B_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R6B_TBL, DRZH2N_SW_R6B_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R7B_TBL, DRZH2N_SW_R7B_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R7B_TBL, DRZH2N_SW_R7B_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R8B_TBL, DRZH2N_SW_R8B_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_R8B_TBL, DRZH2N_SW_R8B_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T1B_TBL, DRZH2N_SW_T1B_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T1B_TBL, DRZH2N_SW_T1B_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T2B_TBL, DRZH2N_SW_T2B_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T2B_TBL, DRZH2N_SW_T2B_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T3B_TBL, DRZH2N_SW_T3B_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T3B_TBL, DRZH2N_SW_T3B_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T4B_TBL, DRZH2N_SW_T4B_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T4B_TBL, DRZH2N_SW_T4B_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T5B_TBL, DRZH2N_SW_T5B_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T5B_TBL, DRZH2N_SW_T5B_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T6B_TBL, DRZH2N_SW_T6B_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T6B_TBL, DRZH2N_SW_T6B_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T7B_TBL, DRZH2N_SW_T7B_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T7B_TBL, DRZH2N_SW_T7B_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T8B_TBL, DRZH2N_SW_T8B_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T8B_TBL, DRZH2N_SW_T8B_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T9B_TBL, DRZH2N_SW_T9B_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_T9B_TBL, DRZH2N_SW_T9B_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_O1A_TBL, DRZH2N_SW_O1A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_O1A_TBL, DRZH2N_SW_O1A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_O2A_TBL, DRZH2N_SW_O2A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_O2A_TBL, DRZH2N_SW_O2A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_O3A_TBL, DRZH2N_SW_O3A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_O3A_TBL, DRZH2N_SW_O3A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_O4A_TBL, DRZH2N_SW_O4A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_O4A_TBL, DRZH2N_SW_O4A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_O5A_TBL, DRZH2N_SW_O5A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_O5A_TBL, DRZH2N_SW_O5A_HORI_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_O6A_TBL, DRZH2N_SW_O6A_VERT_TBL_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SW_DRZH2N_O6A_TBL, DRZH2N_SW_O6A_HORI_TBL_SEL) \

#endif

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
    T& rSmoothSW_DRZH2N) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // SW_DRZH2N settings for upper ISO, lower Zoom
    // SW_DRZH2N settings for lower ISO, lower Zoom
    // SW_DRZH2N settings for upper ISO, upper Zoom
    // SW_DRZH2N settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_SW_DRZH2N =
      mtk::isphal::GET_PROP("vendor.debug.smooth_swdrzh2n.enable", 0);

    INTER_LOG_IF(DB_enable_SW_DRZH2N,
        "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
        __FUNCTION__, \
        u4RealISO, \
        u4UpperISO, \
        u4LowerISO);
    INTER_LOG_IF(DB_enable_SW_DRZH2N, \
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

    FOR_SW_DRZH2N_ELEMENTS_INTPL(rSmoothSW_DRZH2N, \
      rLowerLowerSW_DRZH2N, rUpperLowerSW_DRZH2N, \
      rLowerUpperSW_DRZH2N, rUpperUpperSW_DRZH2N, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_SW_DRZH2N != 0) {
      FOR_SW_DRZH2N_ELEMENTS_LOG(rSmoothSW_DRZH2N, \
        rLowerLowerSW_DRZH2N, rUpperLowerSW_DRZH2N, \
        rLowerUpperSW_DRZH2N, rUpperUpperSW_DRZH2N, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_SW_DRZH2N)
    }
}

#ifndef SW_DRZH2N_USE_META_BUFFER
template MVOID Smooth_SW_DRZH2N<isp_swdrzh2n_Param>(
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
#else
SMOOTH_SW_DRZH2N_META_TEMPLATE
#endif
