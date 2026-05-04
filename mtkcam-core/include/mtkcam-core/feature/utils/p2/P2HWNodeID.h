/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein is
 * confidential and proprietary to MediaTek Inc. and/or its licensors. Without
 * the prior written permission of MediaTek inc. and/or its licensors, any
 * reproduction, modification, use or disclosure of MediaTek Software, and
 * information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2020. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER
 * ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 * WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 * NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 * RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY,
 * INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES
 * TO LOOK ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
 * RECEIVER EXPRESSLY ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO
 * OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK
 * SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE
 * RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE
 * RELEASED HEREUNDER WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE
 * MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE
 * CHARGE PAID BY RECEIVER TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#ifndef INCLUDE_MTKCAM_CORE_FEATURE_UTILS_P2_P2HWNODEID_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_UTILS_P2_P2HWNODEID_H_

namespace P2 {

// Current support 4 sensor
#define DEF_ENUM_BY_SENSOR(function) \
  function(1), function(2), function(3), function(4)

#define DEF_FUNC_BY_SENSOR(function) \
  function(1) function(2) function(3) function(4)

#define DEF_SWITCH_BY_SENSOR(function) \
  function(1);                         \
  function(2);                         \
  function(3);                         \
  function(4)

/* Becareful order must the same as ID_META main enum define*/
#define ENUM_ID_META(idx) \
  SENSOR_META_START_##idx, \
  IN_APP_PHY_##idx, \
  IN_P1_APP_##idx, \
  IN_P1_HAL_##idx, \
  IN_P1_EARLY_HAL_##idx, \
  OUT_APP_PHY_##idx, \
  OUT_HAL_PHY_##idx, \
  SENSOR_META_END_##idx \

/* Becareful order must the same as ID_IMG main enum define*/
#define ENUM_ID_IMG(idx)  \
  SENSOR_IMG_START_##idx, \
  IN_OPAQUE_##idx,        \
  IN_SEAMLESS_FULL_##idx, \
  IN_CAMSV_QBIN_RESIZED_##idx, \
  IN_FULL_##idx,          \
  IN_FULL_ME_##idx,        \
  IN_FULL_SE_##idx,        \
  IN_RESIZED_##idx,       \
  IN_RESIZED_R2_##idx,    \
  IN_RESIZED_R3_##idx,    \
  IN_RESIZED_R4_##idx,    \
  IN_RESIZED_R5_##idx,    \
  IN_ME0_##idx,           \
  IN_EXT_ME0_##idx,       \
  IN_SAT_REF_##idx,       \
  IN_FE_##idx,            \
  IN_DEPTH_##idx,         \
  IN_AI_STREAM_##idx,     \
  IN_VAINRRAW_##idx,      \
  IN_P1STT_##idx,         \
  SENSOR_IMG_END_##idx

/* Becareful order must the same as ID_STREAM main enum define*/
#define ENUM_ID_STREAM(idx) \
  SENSOR_S_IMG_START_##idx, \
  IN_S_OPAQUE_##idx,        \
  IN_S_SEAMLESS_FULL_##idx, \
  IN_S_CAMSV_QBIN_RESIZED_##idx, \
  IN_S_FULL_##idx,          \
  IN_S_FULL_ME_##idx,        \
  IN_S_FULL_SE_##idx,        \
  IN_S_RESIZED_##idx,       \
  IN_S_RESIZED_R2_##idx,    \
  IN_S_RESIZED_R3_##idx,    \
  IN_S_RESIZED_R4_##idx,    \
  IN_S_RESIZED_R5_##idx,    \
  IN_S_ME0_##idx,           \
  IN_S_EXT_ME0_##idx,       \
  IN_S_SAT_REF_##idx,       \
  IN_S_FE_##idx,            \
  IN_S_DEPTH_##idx,         \
  IN_S_AI_STREAM_##idx,     \
  IN_S_VAINRRAW_##idx,      \
  IN_S_P1STT_##idx,         \
  SENSOR_S_IMG_END_##idx

enum ID_META {
  NO_META,
  IN_APP,
  // === Main (MIRROR ID Use) ===
  IN_MAIN_META_START,
  SENSOR_META_START,
  IN_APP_PHY,
  IN_P1_APP,
  IN_P1_HAL,
  IN_P1_EARLY_HAL,
  OUT_APP_PHY,
  OUT_HAL_PHY,
  SENSOR_META_END,
  // === Subs ====
  IN_SUB_1_META_START = IN_MAIN_META_START,
  DEF_ENUM_BY_SENSOR(ENUM_ID_META),

  // == Subs end ====
  OUT_APP,
  OUT_HAL,
  ID_META_MAX,
  ID_META_INVALID,
};

enum ID_IMG {
  NO_IMG,
  IN_REPROCESS,
  IN_REPROCESS2,
  IN_FULL_APP,
  IN_REPROCESS_HAL,
  IN_MAIN_IMG_START,
  // === Main input (MIRROR ID Use) ===
  SENSOR_IMG_START,
  IN_OPAQUE,
  IN_SEAMLESS_FULL,
  IN_CAMSV_QBIN_RESIZED,
  IN_FULL,    /*In HDR usecase, Normal Exposure(NE)*/
  IN_FULL_ME, /*In HDR usecase, Mid Exposure(ME)*/
  IN_FULL_SE, /*In HDR usecase, Short Exposure(NE)*/
  IN_RESIZED,
  IN_RESIZED_R2,
  IN_RESIZED_R3,
  IN_RESIZED_R4,
  IN_RESIZED_R5,
  IN_ME0,
  IN_EXT_ME0,
  IN_SAT_REF,
  IN_FE,
  IN_DEPTH,
  IN_AI_STREAM,
  IN_VAINRRAW,
  IN_P1STT,
  SENSOR_IMG_END,
  // === Sub input ===
  IN_SUB_1_IMG_START = IN_MAIN_IMG_START,
  DEF_ENUM_BY_SENSOR(ENUM_ID_IMG),
  // === Sub input end ===
  OUT_IMG_START,
  OUT_FD,
  OUT_FULL,
  OUT_YUV,
  OUT_JPEG_YUV,
  OUT_THN_YUV,
  OUT_AISEG_MAP_YUV,
  OUT_JPEG,
  OUT_POSTVIEW,
  OUT_CLEAN,
  OUT_DEPTH,
  OUT_BOKEH,
  OUT_RAW,
  OUT_RAW_ME, /*In HDR usecase, Mid Exposure(ME)*/
  OUT_RAW_SE, /*In HDR usecase, Short Exposure(NE)*/
  OUT_APP_DEPTH,
  ID_IMG_MAX,
  ID_IMG_INVALID,
};

enum ID_STREAM {
  NO_STREAM,
  IN_S_REPROCESS,
  IN_S_REPROCESS2,
  IN_S_FULL_APP,
  IN_S_REPROCESS_HAL,
  // === Main input (MIRROR ID Use) ===
  IN_S_MAIN_START,
  SENSOR_S_IMG_START,
  IN_S_OPAQUE,
  IN_S_SEAMLESS_FULL,
  IN_S_CAMSV_QBIN_RESIZED,
  IN_S_FULL,    /*In HDR usecase, Normal Exposure(NE)*/
  IN_S_FULL_ME, /*In HDR usecase, Mid Exposure(ME)*/
  IN_S_FULL_SE, /*In HDR usecase, Short Exposure(SE)*/
  IN_S_RESIZED,
  IN_S_RESIZED_R2,
  IN_S_RESIZED_R3,
  IN_S_RESIZED_R4,
  IN_S_RESIZED_R5,
  IN_S_ME0,
  IN_S_EXT_ME0,
  IN_S_SAT_REF,
  IN_S_FE,
  IN_S_DEPTH,
  IN_S_AI_STREAM,
  IN_S_VAINRRAW,
  IN_S_P1STT,
  SENSOR_S_IMG_END,
  // === Sub input ===
  IN_S_SUB_1_START = IN_S_MAIN_START,
  DEF_ENUM_BY_SENSOR(ENUM_ID_STREAM),
  // === Sub input end ===
  OUT_S_FD,
  OUT_S_FULL,
  OUT_S_YUV,
  OUT_S_JPEG_YUV,
  OUT_S_THN_YUV,
  OUT_S_AISEG_MAP_YUV,
  OUT_S_JPEG,
  OUT_S_POSTVIEW,
  OUT_S_CLEAN,
  OUT_S_DEPTH,
  OUT_S_BOKEH,
  OUT_S_RAW,
  OUT_S_RAW_ME, /*In HDR usecase, Mid Exposure(ME)*/
  OUT_S_RAW_SE, /*In HDR usecase, Short Exposure(SE)*/
  OUT_S_APP_DEPTH,
  ID_STREAM_MAX,
  ID_STREAM_INVALID,
};

inline const char* mirrorToName(ID_IMG id) {
  switch (id) {
    case IN_FULL :        return "inFull";
    case IN_FULL_APP :    return "inFullApp";
    case IN_CAMSV_QBIN_RESIZED: return "inCamsvQBinResize";
    case IN_RESIZED :     return "inResize";
    case IN_RESIZED_R2 :  return "inResize_r2";
    case IN_RESIZED_R3 :  return "inResize_r3";
    case IN_RESIZED_R4 :  return "inResize_r4";
    case IN_RESIZED_R5 :  return "inResize_r5";
    case IN_ME0 :         return "inME0";
    case IN_EXT_ME0 :     return "inExtME0";
    case IN_SAT_REF :     return "inSATRef";
    case IN_FE :          return "inFE";
    case IN_DEPTH :       return "inDepth";
    case IN_AI_STREAM :   return "inAIStream";
    case IN_VAINRRAW :    return "inVainrRaw";
    case NO_IMG :         return "noImg";
    case ID_IMG_INVALID : return "invalid";
    default : return "unknown";
  }
}

}  // namespace P2

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_UTILS_P2_P2HWNODEID_H_
