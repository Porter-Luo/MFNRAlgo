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
#ifndef AAA_ISPHAL_SRC_V3_ISP_INTERPOLATION_ISP_TUNING_ISP_INTERPOLATION_COMM_H_
#define AAA_ISPHAL_SRC_V3_ISP_INTERPOLATION_ISP_TUNING_ISP_INTERPOLATION_COMM_H_

#include <isphal/IspControls.h>

#include <unordered_map>

#include "BasicModule/auto/isp/isp_db_Type.h"

#define INTER_LOGD(fmt, arg...) \
    CAM_ULOGD(NSCam::Utils::ULog::MOD_HALISP_QUALITY, fmt, ##arg)

#define INTER_LOGE(fmt, arg...) \
    CAM_ULOGE(NSCam::Utils::ULog::MOD_HALISP_QUALITY, fmt, ##arg)

#define INTER_LOG_IF(cond, ...)    \
    do {                           \
        if ((cond)) {              \
          INTER_LOGD(__VA_ARGS__); \
        }                          \
    } while (0)

#define INTER_LOGE_IF(cond, ...)   \
    do {                           \
        if ((cond)) {              \
          INTER_LOGE(__VA_ARGS__); \
        }                          \
    } while (0)

MINT32 InterParam1D(double Ratio_Lo,
     double Ratio_Up,
     MINT32 PARAMpre,
     MINT32 PARAMpos,
     MINT32 Method);

MINT32 InterParam2D(double RATIO_ISO_lo,
     double RATIO_ISO_up,
     double RATIO_Zoom_lo,
     double RATIO_Zoom_up,
     MINT32 PARAM_L_L,
     MINT32 PARAM_L_U,
     MINT32 PARAM_U_L,
     MINT32 PARAM_U_U,
     MINT32 Method);

MFLOAT InterFloatParam1D(double Ratio_Lo,
     double Ratio_Up,
     MFLOAT PARAMpre,
     MFLOAT PARAMpos,
     MINT32 Method);

MFLOAT InterFloatParam2D(double RATIO_ISO_lo,
     double RATIO_ISO_up,
     double RATIO_Zoom_lo,
     double RATIO_Zoom_up,
     MFLOAT PARAM_L_L,
     MFLOAT PARAM_L_U,
     MFLOAT PARAM_U_L,
     MFLOAT PARAM_U_U,
     MINT32 Method);

double InterDoubleParam1D(double Ratio_Lo,
     double Ratio_Up,
     double PARAMpre,
     double PARAMpos,
     MINT32 Method);

double InterDoubleParam2D(double RATIO_ISO_lo,
     double RATIO_ISO_up,
     double RATIO_Zoom_lo,
     double RATIO_Zoom_up,
     double PARAM_L_L,
     double PARAM_L_U,
     double PARAM_U_L,
     double PARAM_U_U,
     MINT32 Method);

MINT32 InterConvert2Neg(MINT32 Input, MINT32 Range);

MINT32 InterConvert2Pos(MINT32 Input, MINT32 Range);

MINT32 InterCalculateLUTSP(MINT32 X0,
      MINT32 X1,
      MINT32 Y0,
      MINT32 Y1,
      MINT32 slope_base,
      MINT32 max_slope,
      MINT32 min_slope);

void print_Inter1dParamLog(const char *reg_name,
    int out, int lo, int up);

void print_Inter2dParamLog(const char *reg_name,
    int out, int ll, int ul, int lu, int uu);

void print_InterFloat1dParamLog(const char *reg_name,
    MFLOAT out, MFLOAT lo, MFLOAT up);

void print_InterFloat2dParamLog(const char *reg_name,
    MFLOAT out, MFLOAT ll, MFLOAT ul, MFLOAT lu, MFLOAT uu);

void print_InterDouble1dParamLog(const char *reg_name,
    double out, double lo, double up);

void print_InterDouble2dParamLog(const char *reg_name,
    double out, double ll, double ul, double lu, double uu);

#define DEC_1D_USIG_CAL(OUTPUT, \
    ISOLO_ZOOMLO, ISOUP_ZOOMLO, \
    ISO_RATIO_LO, ISO_RATIO_UP, \
    GROUP, NAME, \
    METHOD) \
    OUTPUT.NAME = InterParam1D(ISO_RATIO_LO, ISO_RATIO_UP, \
        ISOLO_ZOOMLO.NAME, ISOUP_ZOOMLO.NAME, METHOD); \


#define DEC_1D_SIGN_CAL(OUTPUT, \
    ISOLO_ZOOMLO, ISOUP_ZOOMLO, \
    ISO_RATIO_LO, ISO_RATIO_UP, \
    GROUP, NAME, \
    METHOD, SIGN_RNG) \
    OUTPUT.NAME = InterConvert2Pos(\
        (InterParam1D(ISO_RATIO_LO, ISO_RATIO_UP, \
        InterConvert2Neg(ISOLO_ZOOMLO.NAME, SIGN_RNG), \
        InterConvert2Neg(ISOUP_ZOOMLO.NAME, SIGN_RNG), \
        METHOD)), SIGN_RNG); \

#define DEC_1D_FLOT_CAL(OUTPUT, \
    ISOLO_ZOOMLO, ISOUP_ZOOMLO, \
    ISO_RATIO_LO, ISO_RATIO_UP, \
    GROUP, NAME, \
    METHOD) \
    OUTPUT.NAME = InterFloatParam1D(ISO_RATIO_LO, ISO_RATIO_UP, \
        ISOLO_ZOOMLO.NAME, ISOUP_ZOOMLO.NAME, METHOD); \

#define DEC_1D_DUBL_CAL(OUTPUT, \
    ISOLO_ZOOMLO, ISOUP_ZOOMLO, \
    ISO_RATIO_LO, ISO_RATIO_UP, \
    GROUP, NAME, \
    METHOD) \
    OUTPUT.NAME = InterDoubleParam1D(ISO_RATIO_LO, ISO_RATIO_UP, \
        ISOLO_ZOOMLO.NAME, ISOUP_ZOOMLO.NAME, METHOD); \

#if 0
#define DEC_1D_PARM_LOG(OUTPUT, \
    ISOLO_ZOOMLO, ISOUP_ZOOMLO, \
    ISO_RATIO_LO, ISO_RATIO_UP, \
    GROUP, NAME) \
    if (GROUP) { \
      INTER_LOGD(#NAME             \
        "[S,L,U] = %d, %d, %d",  \
        OUTPUT.NAME, \
        ISOLO_ZOOMLO.NAME,  \
        ISOUP_ZOOMLO.NAME); \
    }

#define DEC_1D_FLOT_LOG(OUTPUT, \
    ISOLO_ZOOMLO, ISOUP_ZOOMLO, \
    ISO_RATIO_LO, ISO_RATIO_UP, \
    GROUP, NAME) \
    if (GROUP) { \
      INTER_LOGD(#NAME             \
        "[S,L,U] = %.2f, %.2f, %.2f",  \
        OUTPUT.NAME, \
        ISOLO_ZOOMLO.NAME,  \
        ISOUP_ZOOMLO.NAME); \
    }

#define DEC_1D_DUBL_LOG(OUTPUT, \
    ISOLO_ZOOMLO, ISOUP_ZOOMLO, \
    ISO_RATIO_LO, ISO_RATIO_UP, \
    GROUP, NAME) \
    if (GROUP) { \
      INTER_LOGD(#NAME             \
        "[S,L,U] = %lld, %lld, %lld",  \
        OUTPUT.NAME, \
        ISOLO_ZOOMLO.NAME,  \
        ISOUP_ZOOMLO.NAME); \
    }
#else
#define DEC_1D_PARM_LOG(OUTPUT, \
    ISOLO_ZOOMLO, ISOUP_ZOOMLO, \
    ISO_RATIO_LO, ISO_RATIO_UP, \
    GROUP, NAME) \
    if (GROUP) { \
      print_Inter1dParamLog(#NAME, \
        OUTPUT.NAME, \
        ISOLO_ZOOMLO.NAME,  \
        ISOUP_ZOOMLO.NAME); \
    }

#define DEC_1D_FLOT_LOG(OUTPUT, \
    ISOLO_ZOOMLO, ISOUP_ZOOMLO, \
    ISO_RATIO_LO, ISO_RATIO_UP, \
    GROUP, NAME) \
    if (GROUP) { \
      print_InterFloat1dParamLog(#NAME,  \
        OUTPUT.NAME, \
        ISOLO_ZOOMLO.NAME,  \
        ISOUP_ZOOMLO.NAME); \
    }

#define DEC_1D_DUBL_LOG(OUTPUT, \
    ISOLO_ZOOMLO, ISOUP_ZOOMLO, \
    ISO_RATIO_LO, ISO_RATIO_UP, \
    GROUP, NAME) \
    if (GROUP) { \
      print_InterDouble1dParamLog(#NAME,  \
        OUTPUT.NAME, \
        ISOLO_ZOOMLO.NAME,  \
        ISOUP_ZOOMLO.NAME); \
    }
#endif

#define DEC_2D_USIG_CAL(OUTPUT, \
    ISOLO_ZOOMLO, ISOUP_ZOOMLO, ISOLO_ZOOMUP, ISOUP_ZOOMUP, \
    ISO_RATIO_LO, ISO_RATIO_UP, ZOOM_RATIO_LO, ZOOM_RATIO_UP, \
    GROUP, NAME, \
    METHOD) \
    OUTPUT.NAME = InterParam2D(ISO_RATIO_LO, ISO_RATIO_UP, \
        ZOOM_RATIO_LO, ZOOM_RATIO_UP, \
        ISOLO_ZOOMLO.NAME, ISOLO_ZOOMUP.NAME, \
        ISOUP_ZOOMLO.NAME, ISOUP_ZOOMUP.NAME, \
        METHOD); \

#define DEC_2D_SIGN_CAL(OUTPUT, \
    ISOLO_ZOOMLO, ISOUP_ZOOMLO, ISOLO_ZOOMUP, ISOUP_ZOOMUP, \
    ISO_RATIO_LO, ISO_RATIO_UP, ZOOM_RATIO_LO, ZOOM_RATIO_UP, \
    GROUP, NAME, \
    METHOD, SIGN_RNG) \
    OUTPUT.NAME = InterConvert2Pos(\
        (InterParam2D(ISO_RATIO_LO, ISO_RATIO_UP, \
        ZOOM_RATIO_LO, ZOOM_RATIO_UP, \
        InterConvert2Neg(ISOLO_ZOOMLO.NAME, SIGN_RNG), \
        InterConvert2Neg(ISOLO_ZOOMUP.NAME, SIGN_RNG), \
        InterConvert2Neg(ISOUP_ZOOMLO.NAME, SIGN_RNG), \
        InterConvert2Neg(ISOUP_ZOOMUP.NAME, SIGN_RNG), \
        METHOD)), SIGN_RNG); \

#define DEC_2D_FLOT_CAL(OUTPUT, \
    ISOLO_ZOOMLO, ISOUP_ZOOMLO, ISOLO_ZOOMUP, ISOUP_ZOOMUP, \
    ISO_RATIO_LO, ISO_RATIO_UP, ZOOM_RATIO_LO, ZOOM_RATIO_UP, \
    GROUP, NAME, \
    METHOD) \
    OUTPUT.NAME = InterFloatParam2D(ISO_RATIO_LO, ISO_RATIO_UP, \
        ZOOM_RATIO_LO, ZOOM_RATIO_UP, \
        ISOLO_ZOOMLO.NAME, ISOLO_ZOOMUP.NAME, \
        ISOUP_ZOOMLO.NAME, ISOUP_ZOOMUP.NAME, \
        METHOD); \

#define DEC_2D_DUBL_CAL(OUTPUT, \
    ISOLO_ZOOMLO, ISOUP_ZOOMLO, ISOLO_ZOOMUP, ISOUP_ZOOMUP, \
    ISO_RATIO_LO, ISO_RATIO_UP, ZOOM_RATIO_LO, ZOOM_RATIO_UP, \
    GROUP, NAME, \
    METHOD) \
    OUTPUT.NAME = InterDoubleParam2D(ISO_RATIO_LO, ISO_RATIO_UP, \
        ZOOM_RATIO_LO, ZOOM_RATIO_UP, \
        ISOLO_ZOOMLO.NAME, ISOLO_ZOOMUP.NAME, \
        ISOUP_ZOOMLO.NAME, ISOUP_ZOOMUP.NAME, \
        METHOD); \

#if 0
#define DEC_2D_PARM_LOG(OUTPUT, \
    ISOLO_ZOOMLO, ISOUP_ZOOMLO, ISOLO_ZOOMUP, ISOUP_ZOOMUP, \
    ISO_RATIO_LO, ISO_RATIO_UP, ZOOM_RATIO_LO, ZOOM_RATIO_UP, \
    GROUP, NAME) \
    if (GROUP) { \
      INTER_LOGD(#NAME             \
        "[S,LL,UL,LU,UU] = %d, %d, %d, %d, %d", \
        OUTPUT.NAME, \
        ISOLO_ZOOMLO.NAME,  \
        ISOUP_ZOOMLO.NAME,  \
        ISOLO_ZOOMUP.NAME,  \
        ISOUP_ZOOMUP.NAME); \
    }

#define DEC_2D_FLOT_LOG(OUTPUT, \
    ISOLO_ZOOMLO, ISOUP_ZOOMLO, ISOLO_ZOOMUP, ISOUP_ZOOMUP, \
    ISO_RATIO_LO, ISO_RATIO_UP, ZOOM_RATIO_LO, ZOOM_RATIO_UP, \
    GROUP, NAME) \
    if (GROUP) { \
      INTER_LOGD(#NAME             \
        "[S,LL,UL,LU,UU] = %.2f, %.2f, %.2f, %.2f, %.2f", \
        OUTPUT.NAME, \
        ISOLO_ZOOMLO.NAME,  \
        ISOUP_ZOOMLO.NAME,  \
        ISOLO_ZOOMUP.NAME,  \
        ISOUP_ZOOMUP.NAME); \
    }

#define DEC_2D_DUBL_LOG(OUTPUT, \
    ISOLO_ZOOMLO, ISOUP_ZOOMLO, ISOLO_ZOOMUP, ISOUP_ZOOMUP, \
    ISO_RATIO_LO, ISO_RATIO_UP, ZOOM_RATIO_LO, ZOOM_RATIO_UP, \
    GROUP, NAME) \
    if (GROUP) { \
      INTER_LOGD(#NAME \
        "[S,LL,UL,LU,UU] = %lld, %lld, %lld, %lld, %lld", \
        OUTPUT.NAME, \
        ISOLO_ZOOMLO.NAME,  \
        ISOUP_ZOOMLO.NAME,  \
        ISOLO_ZOOMUP.NAME,  \
        ISOUP_ZOOMUP.NAME); \
    }
#else
#define DEC_2D_PARM_LOG(OUTPUT, \
    ISOLO_ZOOMLO, ISOUP_ZOOMLO, ISOLO_ZOOMUP, ISOUP_ZOOMUP, \
    ISO_RATIO_LO, ISO_RATIO_UP, ZOOM_RATIO_LO, ZOOM_RATIO_UP, \
    GROUP, NAME) \
    if (GROUP) { \
      print_Inter2dParamLog(#NAME, \
        OUTPUT.NAME, \
        ISOLO_ZOOMLO.NAME,  \
        ISOUP_ZOOMLO.NAME,  \
        ISOLO_ZOOMUP.NAME,  \
        ISOUP_ZOOMUP.NAME); \
    }

#define DEC_2D_FLOT_LOG(OUTPUT, \
    ISOLO_ZOOMLO, ISOUP_ZOOMLO, ISOLO_ZOOMUP, ISOUP_ZOOMUP, \
    ISO_RATIO_LO, ISO_RATIO_UP, ZOOM_RATIO_LO, ZOOM_RATIO_UP, \
    GROUP, NAME) \
    if (GROUP) { \
      print_InterFloat2dParamLog(#NAME, \
        OUTPUT.NAME, \
        ISOLO_ZOOMLO.NAME,  \
        ISOUP_ZOOMLO.NAME,  \
        ISOLO_ZOOMUP.NAME,  \
        ISOUP_ZOOMUP.NAME); \
    }

#define DEC_2D_DUBL_LOG(OUTPUT, \
    ISOLO_ZOOMLO, ISOUP_ZOOMLO, ISOLO_ZOOMUP, ISOUP_ZOOMUP, \
    ISO_RATIO_LO, ISO_RATIO_UP, ZOOM_RATIO_LO, ZOOM_RATIO_UP, \
    GROUP, NAME) \
    if (GROUP) { \
      print_InterDouble2dParamLog(#NAME, \
        OUTPUT.NAME, \
        ISOLO_ZOOMLO.NAME,  \
        ISOUP_ZOOMLO.NAME,  \
        ISOLO_ZOOMUP.NAME,  \
        ISOUP_ZOOMUP.NAME); \
    }
#endif

#define SMOOTH_INTPL(INFO_TYPE, PARAM_TYPE, FUNC, interpInfo, output) \
    INFO_TYPE* info = reinterpret_cast<INFO_TYPE*>(interpInfo);  \
    PARAM_TYPE* UL = \
      reinterpret_cast<PARAM_TYPE*>(info->Upper_Iso_Lower_zoom); \
    PARAM_TYPE* LL = \
      reinterpret_cast<PARAM_TYPE*>(info->Lower_Iso_Lower_zoom); \
    PARAM_TYPE* UU = \
      reinterpret_cast<PARAM_TYPE*>(info->Upper_Iso_Upper_zoom); \
    PARAM_TYPE* LU = \
      reinterpret_cast<PARAM_TYPE*>(info->Lower_Iso_Upper_zoom); \
    PARAM_TYPE* out = \
      reinterpret_cast<PARAM_TYPE*>(output); \
    if (info == NULL || UL == NULL || LL == NULL || \
        UU == NULL || LU == NULL || out == NULL) { \
       INTER_LOG_IF(1, \
         "Error info: interpolation param = nullptr"); \
       return; \
    } \
    FUNC(\
      info->u4RealISO,   \
      info->u4RealZoom,  \
      info->u4UpperISO,  \
      info->u4LowerISO,  \
      info->u4UpperZoom, \
      info->u4LowerZoom, \
      *UL,   \
      *LL,   \
      *UU,   \
      *LU,   \
      *out); \


#define SMOOTH_INTPL_FUNC_ARRAY(INFO_TYPE, PARAM_TYPE, \
    FUNCS, FUNC_SIZE, interpInfo, output) \
    INFO_TYPE* info = reinterpret_cast<INFO_TYPE*>(interpInfo);  \
    PARAM_TYPE* UL = \
      reinterpret_cast<PARAM_TYPE*>(info->Upper_Iso_Lower_zoom); \
    PARAM_TYPE* LL = \
      reinterpret_cast<PARAM_TYPE*>(info->Lower_Iso_Lower_zoom); \
    PARAM_TYPE* UU = \
      reinterpret_cast<PARAM_TYPE*>(info->Upper_Iso_Upper_zoom); \
    PARAM_TYPE* LU = \
      reinterpret_cast<PARAM_TYPE*>(info->Lower_Iso_Upper_zoom); \
    PARAM_TYPE* out = \
      reinterpret_cast<PARAM_TYPE*>(output); \
    if (info == NULL || UL == NULL || LL == NULL || \
        UU == NULL || LU == NULL || out == NULL) { \
       INTER_LOG_IF(1, \
         "Error info: interpolation param = nullptr"); \
       return; \
    } \
    if (info->uSgid >= FUNC_SIZE) { \
       INTER_LOG_IF(1, \
         "Error info: SubGroupIdx(%d) > Max(%d)", info->uSgid, FUNC_SIZE); \
       return; \
    } \
    if (FUNCS[info->uSgid] == NULL) { \
       INTER_LOG_IF(1, \
         "Error info: FUNCS(%d) was Null", info->uSgid); \
       return; \
    } \
    (*FUNCS[info->uSgid])(\
      info->u4RealISO,   \
      info->u4RealZoom,  \
      info->u4UpperISO,  \
      info->u4LowerISO,  \
      info->u4UpperZoom, \
      info->u4LowerZoom, \
      *UL,   \
      *LL,   \
      *UU,   \
      *LU,   \
      *out); \


#define SMOOTH_INTPL_TRIPOD(INFO_TYPE, PARAM_TYPE, FUNC, \
    MHISTORY, PARAM, TRIPOD_FUNC, interpInfo, output) \
    INFO_TYPE* info = reinterpret_cast<INFO_TYPE*>(interpInfo);  \
    PARAM_TYPE* UL = \
      reinterpret_cast<PARAM_TYPE*>(info->Upper_Iso_Lower_zoom); \
    PARAM_TYPE* LL = \
      reinterpret_cast<PARAM_TYPE*>(info->Lower_Iso_Lower_zoom); \
    PARAM_TYPE* UU = \
      reinterpret_cast<PARAM_TYPE*>(info->Upper_Iso_Upper_zoom); \
    PARAM_TYPE* LU = \
      reinterpret_cast<PARAM_TYPE*>(info->Lower_Iso_Upper_zoom); \
    PARAM_TYPE* out = \
      reinterpret_cast<PARAM_TYPE*>(output); \
    if (info == NULL || UL == NULL || LL == NULL || \
        UU == NULL || LU == NULL || out == NULL) {  \
       INTER_LOG_IF(1, \
         "Error info: interpolation param = nullptr"); \
       return; \
    }                    \
    FUNC(                \
      info->u4RealISO,   \
      info->u4RealZoom,  \
      info->u4UpperISO,  \
      info->u4LowerISO,  \
      info->u4UpperZoom, \
      info->u4LowerZoom, \
      *UL,               \
      *LL,               \
      *UU,               \
      *LU,               \
      *out);             \
    if (info->history != nullptr &&                         \
        info->tripodOutput != nullptr) {                    \
        MHISTORY *history =                                 \
          reinterpret_cast<MHISTORY *>(info->history);      \
        if (info->tripodOutput->smooth_flag == TRUE) {      \
          PARAM_TYPE current;                               \
          memcpy(&current, out,                             \
              sizeof(struct PARAM_TYPE));                   \
          TRIPOD_FUNC(info->tripodOutput->alpha,            \
            current, history->PARAM, *out);                 \
        }                                                   \
        if (info->tripodOutput->storeMeta_flag == TRUE) {   \
          history->frameNum = info->frameNum;               \
          memcpy(&history->PARAM, out,                      \
            sizeof(struct PARAM_TYPE));                     \
        }                                                   \
    }                                                       \


#define SMOOTH_INTPL_RATIO(INFO_TYPE, PARAM_TYPE, FUNC, interpInfo, output) \
    INFO_TYPE* info = reinterpret_cast<INFO_TYPE*>(interpInfo);   \
    PARAM_TYPE* UL = \
      reinterpret_cast<PARAM_TYPE*>(info->Upper_Iso_Lower_Ratio); \
    PARAM_TYPE* LL = \
      reinterpret_cast<PARAM_TYPE*>(info->Lower_Iso_Lower_Ratio); \
    PARAM_TYPE* UU = \
      reinterpret_cast<PARAM_TYPE*>(info->Upper_Iso_Upper_Ratio); \
    PARAM_TYPE* LU = \
      reinterpret_cast<PARAM_TYPE*>(info->Lower_Iso_Upper_Ratio); \
    PARAM_TYPE* out = \
      reinterpret_cast<PARAM_TYPE*>(output); \
    if (info == NULL || UL == NULL || LL == NULL || \
        UU == NULL || LU == NULL || out == NULL) {  \
       INTER_LOG_IF(1, \
         "Error info: interpolation param = nullptr"); \
       return; \
    } \
    FUNC(\
      info->u4RealISO,    \
      info->u4RealRatio,  \
      info->u4UpperISO,   \
      info->u4LowerISO,   \
      info->u4UpperRatio, \
      info->u4LowerRatio, \
      *UL,   \
      *LL,   \
      *UU,   \
      *LU,   \
      *out); \


#define SMOOTH_INTPL_RA(INFO_TYPE, PARAM_TYPE, \
      FUNC_LV, FUNC_ISO, interpInfo, output) \
    INFO_TYPE* info = reinterpret_cast<INFO_TYPE*>(interpInfo);  \
    PARAM_TYPE* UL = \
      reinterpret_cast<PARAM_TYPE*>(info->Upper_Iso_Lower_zoom); \
    PARAM_TYPE* LL = \
      reinterpret_cast<PARAM_TYPE*>(info->Lower_Iso_Lower_zoom); \
    PARAM_TYPE* UU = \
      reinterpret_cast<PARAM_TYPE*>(info->Upper_Iso_Upper_zoom); \
    PARAM_TYPE* LU = \
      reinterpret_cast<PARAM_TYPE*>(info->Lower_Iso_Upper_zoom); \
    PARAM_TYPE* out = \
      reinterpret_cast<PARAM_TYPE*>(output); \
    if (info == NULL || UL == NULL || LL == NULL || \
        UU == NULL || LU == NULL || out == NULL) {  \
       INTER_LOG_IF(1, \
         "Error info: interpolation param = nullptr"); \
       return; \
    } \
    if (info->isLvInterp) { \
        FUNC_LV(\
          info->u4RealISO,   \
          info->u4RealZoom,  \
          info->u4UpperISO,  \
          info->u4LowerISO,  \
          info->u4UpperZoom, \
          info->u4LowerZoom, \
          *UL,   \
          *LL,   \
          *UU,   \
          *LU,   \
          *out); \
    } else { \
        FUNC_ISO(\
          info->u4RealISO,   \
          info->u4RealZoom,  \
          info->u4UpperISO,  \
          info->u4LowerISO,  \
          info->u4UpperZoom, \
          info->u4LowerZoom, \
          *UL,   \
          *LL,   \
          *UU,   \
          *LU,   \
          *out); \
    } \


#endif  // AAA_ISPHAL_SRC_V3_ISP_INTERPOLATION_ISP_TUNING_ISP_INTERPOLATION_COMM_H_
