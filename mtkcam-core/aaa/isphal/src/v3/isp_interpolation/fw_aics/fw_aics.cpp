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
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#define LOG_TAG "fw_aics"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

#include <aaa_log.h>
#include <aaa_types.h>
#include <aaahal/source/Hal3A/utils/property_utils.h>
#include <camera_custom_nvram.h>
#include <fw_aics/fw_aics.h>
// #include <isp_feature.h>
#include <isp_tuning_cam_info.h>
#include <ispif_fw_db.h>
#include <math.h>
#include <mtkcam/utils/std/Trace.h>
#include <stdlib.h>
#include <utilSystrace.h>

#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <type_traits>

#include <MTKAicsmap.h>

#define CLIP(a, b, c) ((a < b) ? b : ((a > c) ? c : a))

#define INTER_LOGD(fmt, arg...) \
  CAM_ULOGD(NSCam::Utils::ULog::MOD_HALISP_QUALITY, fmt, ##arg)

#define AICS_LOG_IF(cond, ...) \
  do {                          \
    if ((cond)) {               \
      INTER_LOGD(__VA_ARGS__);  \
    }                           \
  } while (0)

int32_t fw_aics_ver = 100;  // fw_aics algo version
MBOOL AICSdebug = MFALSE;   // Enable dump debug: include basic infomation

typedef struct {
  bool is_first_time;
  bool ai_assisted_color_flag;
  bool is_capture;
  bool is_simple_capture;
  uint32_t real_mired;       // Real Mired CT
  uint32_t upper_mired;      // Upper Mired CT
  uint32_t lower_mired;      // Lower Mired CT
  int32_t real_lv;
  int32_t upper_lv;
  int32_t lower_lv;
  uint32_t y_spd;
  uint32_t uv_spd;
} ISP_INTERPOLATION_AICS_PARAM_T;

typedef struct {
  int32_t fd_info_x0;          // fd coordinate x0
  int32_t fd_info_y0;          // fd coordinate y0
  int32_t fd_info_x1;          // fd coordinate x1
  int32_t fd_info_y1;          // fd coordinate y1
  int32_t fd_refine_ratio_w;   // fd refine ratio w from db
  int32_t fd_refine_ratio_h;   // fd refine ratio h from db
  int32_t rrz_in_w;            // f1 layer image w size
  int32_t rrz_in_h;            // f1 layer image h size
} ISP_FDREFINE_AICS_PARAM_T;

typedef struct {
  uint32_t aiseg_frame_id;      // AI segmentation map frame ID
  uint32_t aiseg_size_w;        // AI segmentation map size width
  uint32_t aiseg_size_h;        // AI segmentation map size height
  bool aiseg_flag;              // True if AI seg map can be trust
  uint8_t* aiseg_map;           // AI segmentation map
  int32_t aiseg_filter_en;      // AI segmentation filter enable
  uint8_t* filter_aiseg_map;    // Filtered AI segmentation map
  uint8_t* aicfd_map;           // AI segmentation confidence map
  uint8_t label1_tag;           // label1 tag
  uint8_t label2_tag;           // label2 tag
  uint8_t label3_tag;           // label3 tag
  MBOOL label1_dilation_flag;   // whether label1 do the dilation or not
  MBOOL label2_dilation_flag;   // whether label2 do the dilation or not
  MBOOL label3_dilation_flag;   // whether label3 do the dilation or not
  MBOOL label1_blur_flag;       // whether label1 do the blur or not
  MBOOL label2_blur_flag;       // whether label1 do the blur or not
  MBOOL label3_blur_flag;       // whether label1 do the blur or not
  uint32_t buf_size;            // buf size(Byte)
  uint8_t* bufAddr;             // buf pointer
  int32_t aicsmap_algo_ver;     // aicsmap algo version
} ISP_GENMAP_AICS_PARAM_T;      // GENMAP_AICS_PARAM struct

/*
 * This function assign TNC LMC as LL table when is_first_time
 * to speed up IIR convergence
 */
void ASSIGN_CSMCS(mtk_img_uapi_regmap_raw_csmcs& rwAICS_PRV,
                  isp_fwaics_Param const& DB_FWAICS_LV_LO_CT_LO) {
  rwAICS_PRV.CSMCS_L1_Y_TH.bits.CSMCS_L1_Y_LO =
      DB_FWAICS_LV_LO_CT_LO.CSMCS_L1_Y_LO;
  rwAICS_PRV.CSMCS_L1_Y_TH.bits.CSMCS_L1_Y_UP =
      DB_FWAICS_LV_LO_CT_LO.CSMCS_L1_Y_UP;
  rwAICS_PRV.CSMCS_L1_U_TH.bits.CSMCS_L1_U_LO =
      DB_FWAICS_LV_LO_CT_LO.CSMCS_L1_U_LO;
  rwAICS_PRV.CSMCS_L1_U_TH.bits.CSMCS_L1_U_UP =
      DB_FWAICS_LV_LO_CT_LO.CSMCS_L1_U_UP;
  rwAICS_PRV.CSMCS_L1_V_TH.bits.CSMCS_L1_V_LO =
      DB_FWAICS_LV_LO_CT_LO.CSMCS_L1_V_LO;
  rwAICS_PRV.CSMCS_L1_V_TH.bits.CSMCS_L1_V_UP =
      DB_FWAICS_LV_LO_CT_LO.CSMCS_L1_V_UP;
  rwAICS_PRV.CSMCS_L2_Y_TH.bits.CSMCS_L2_Y_LO =
      DB_FWAICS_LV_LO_CT_LO.CSMCS_L2_Y_LO;
  rwAICS_PRV.CSMCS_L2_Y_TH.bits.CSMCS_L2_Y_UP =
      DB_FWAICS_LV_LO_CT_LO.CSMCS_L2_Y_UP;
  rwAICS_PRV.CSMCS_L2_U_TH.bits.CSMCS_L2_U_LO =
      DB_FWAICS_LV_LO_CT_LO.CSMCS_L2_U_LO;
  rwAICS_PRV.CSMCS_L2_U_TH.bits.CSMCS_L2_U_UP =
      DB_FWAICS_LV_LO_CT_LO.CSMCS_L2_U_UP;
  rwAICS_PRV.CSMCS_L2_V_TH.bits.CSMCS_L2_V_LO =
      DB_FWAICS_LV_LO_CT_LO.CSMCS_L2_V_LO;
  rwAICS_PRV.CSMCS_L2_V_TH.bits.CSMCS_L2_V_UP =
      DB_FWAICS_LV_LO_CT_LO.CSMCS_L2_V_UP;
  rwAICS_PRV.CSMCS_L3_Y_TH.bits.CSMCS_L3_Y_LO =
      DB_FWAICS_LV_LO_CT_LO.CSMCS_L3_Y_LO;
  rwAICS_PRV.CSMCS_L3_Y_TH.bits.CSMCS_L3_Y_UP =
      DB_FWAICS_LV_LO_CT_LO.CSMCS_L3_Y_UP;
  rwAICS_PRV.CSMCS_L3_U_TH.bits.CSMCS_L3_U_LO =
      DB_FWAICS_LV_LO_CT_LO.CSMCS_L3_U_LO;
  rwAICS_PRV.CSMCS_L3_U_TH.bits.CSMCS_L3_U_UP =
      DB_FWAICS_LV_LO_CT_LO.CSMCS_L3_U_UP;
  rwAICS_PRV.CSMCS_L3_V_TH.bits.CSMCS_L3_V_LO =
      DB_FWAICS_LV_LO_CT_LO.CSMCS_L3_V_LO;
  rwAICS_PRV.CSMCS_L3_V_TH.bits.CSMCS_L3_V_UP =
      DB_FWAICS_LV_LO_CT_LO.CSMCS_L3_V_UP;
}

/*
 * This function do calculate the ratio of interpolation.
 * Which the input include real_mired, upper_mired, lower_mired, real_lv,
 * upper_lv, lower_lv and the result
 */
void AICS_RatioCalc(double* ratio_list, double real_mired, double upper_mired,
                    double lower_mired, double real_lv, double upper_lv,
                    double lower_lv) {
  double ratio_lv = (upper_lv == lower_lv)
                  ? 0
                  : (real_lv - lower_lv) / (upper_lv - lower_lv);
  double ratio_mired = (upper_mired == lower_mired)
                     ? 0
                     : (real_mired - lower_mired) / (upper_mired - lower_mired);
  // ratio_list index [0, 1, 2, 3] are the ratios of {LL, LU, UL, UU}
  ratio_list[3] = ratio_lv * ratio_mired;
  ratio_list[2] = ratio_lv * (1-ratio_mired);
  ratio_list[1] = (1-ratio_lv) * ratio_mired;
  ratio_list[0] = 1 - ratio_list[3] - ratio_list[2] - ratio_list[1];
  AICS_LOG_IF(AICSdebug,
      "[%s()] ratio_list[0] = %f, ratio_list[1] = %f, "
      "ratio_list[2] = %f, ratio_list[3] = %f\n",
      __FUNCTION__, ratio_list[0], ratio_list[1], ratio_list[2], ratio_list[3]);
}

/*
 * This function do AICS interpolation for one param and save the value
 * to param_temp, Where input includes ratio list of 4 table, param_temp,
 * 4 params.
 */
uint32_t AICS_ParamInterpolation(double* ratio_list,
                     const uint32_t param_LL, const uint32_t param_LU,
                     const uint32_t param_UL, const uint32_t param_UU) {
  return ((uint32_t)(ratio_list[0] * param_LL +
                          ratio_list[1] * param_LU +
                          ratio_list[2] * param_UL +
                          ratio_list[3] * param_UU + 0.5));
}

/*
 * This function do IIR
 */
uint32_t AICS_ParamIIR(uint32_t cur, uint32_t tar, uint32_t step) {
  int32_t delta = cur - tar;
  if (abs(delta) > step) {
    return (delta > 0) ? (cur + step) : (cur - step);
  } else {
    return tar;
  }
}

// InterCSMCS result log function
void CSMCS_DB_LOG(mtk_img_uapi_regmap_raw_csmcs& rwAICS_PRV,
                  bool intercsmcsDebug) {
  // debug info
  AICS_LOG_IF(intercsmcsDebug, "[%s()] Start!\n"
                        "CSMCS L1_Y_TH = %d, %d\n"
                        "CSMCS L1_U_TH = %d, %d\n"
                        "CSMCS L1_V_TH = %d, %d\n"
                        "CSMCS L2_Y_TH = %d, %d\n"
                        "CSMCS L2_U_TH = %d, %d\n"
                        "CSMCS L2_V_TH = %d, %d\n"
                        "CSMCS L3_Y_TH = %d, %d\n"
                        "CSMCS L3_U_TH = %d, %d\n"
                        "CSMCS L3_V_TH = %d, %d\n",
  __FUNCTION__, rwAICS_PRV.CSMCS_L1_Y_TH.bits.CSMCS_L1_Y_LO,
                rwAICS_PRV.CSMCS_L1_Y_TH.bits.CSMCS_L1_Y_UP,
                rwAICS_PRV.CSMCS_L1_U_TH.bits.CSMCS_L1_U_LO,
                rwAICS_PRV.CSMCS_L1_U_TH.bits.CSMCS_L1_U_UP,
                rwAICS_PRV.CSMCS_L1_V_TH.bits.CSMCS_L1_V_LO,
                rwAICS_PRV.CSMCS_L1_V_TH.bits.CSMCS_L1_V_UP,
                rwAICS_PRV.CSMCS_L2_Y_TH.bits.CSMCS_L2_Y_LO,
                rwAICS_PRV.CSMCS_L2_Y_TH.bits.CSMCS_L2_Y_UP,
                rwAICS_PRV.CSMCS_L2_U_TH.bits.CSMCS_L2_U_LO,
                rwAICS_PRV.CSMCS_L2_U_TH.bits.CSMCS_L2_U_UP,
                rwAICS_PRV.CSMCS_L2_V_TH.bits.CSMCS_L2_V_LO,
                rwAICS_PRV.CSMCS_L2_V_TH.bits.CSMCS_L2_V_UP,
                rwAICS_PRV.CSMCS_L3_Y_TH.bits.CSMCS_L3_Y_LO,
                rwAICS_PRV.CSMCS_L3_Y_TH.bits.CSMCS_L3_Y_UP,
                rwAICS_PRV.CSMCS_L3_U_TH.bits.CSMCS_L3_U_LO,
                rwAICS_PRV.CSMCS_L3_U_TH.bits.CSMCS_L3_U_UP,
                rwAICS_PRV.CSMCS_L3_V_TH.bits.CSMCS_L3_V_LO,
                rwAICS_PRV.CSMCS_L3_V_TH.bits.CSMCS_L3_V_UP);
}

/*
 * This function do AICS interpolation for DB format and assign value from alg
 * Where input includes AICS parameter, 4 db tbl, AICS output.
 */
void InterCSMCS_DB(ISP_INTERPOLATION_AICS_PARAM_T& AICS_PARAM,
              isp_fwaics_Param const& DB_FWAICS_LV_LO_CT_LO,
              isp_fwaics_Param const& DB_FWAICS_LV_LO_CT_UP,
              isp_fwaics_Param const& DB_FWAICS_LV_UP_CT_LO,
              isp_fwaics_Param const& DB_FWAICS_LV_UP_CT_UP,
              mtk_img_uapi_regmap_raw_csmcs& rwAICS_PRV, bool iir_en) {
  // debugDump for necessary log during intermediate steps
  AICS_LOG_IF(AICSdebug, "[%s()] Start!\n", __FUNCTION__);

  MBOOL intercsmcsDebug = MFALSE;  // Ture: Dump LMC setting
  // 1: dump, 0: dont dump
  getPropInt("vendor.debug.fwaics.intercsmcs", &intercsmcsDebug, 0);

  AICS_LOG_IF(intercsmcsDebug,
      "[%s()] real_mired = %d, upper_mired = %d, "
      "lower_mired = %d, real_lv = %d, upper_lv = %d, lower_lv = %d\n",
      __FUNCTION__, AICS_PARAM.real_mired, AICS_PARAM.upper_mired,
      AICS_PARAM.lower_mired, AICS_PARAM.real_lv, AICS_PARAM.upper_lv,
      AICS_PARAM.lower_lv);

  /*--- Initialize Parameter ---*/
  // True if is_capture or is_first_time
  bool is_capture = (AICS_PARAM.is_capture | AICS_PARAM.is_first_time);
  uint32_t real_mired = AICS_PARAM.real_mired;    // Real Mired CT
  uint32_t upper_mired = AICS_PARAM.upper_mired;  // Upper Mired CT
  uint32_t lower_mired = AICS_PARAM.lower_mired;  // Lower Mired CT
  int32_t real_lv = AICS_PARAM.real_lv;           // Real LV
  int32_t upper_lv = AICS_PARAM.upper_lv;         // Upper LV
  int32_t lower_lv = AICS_PARAM.lower_lv;         // Lower LV
  uint32_t y_spd = AICS_PARAM.y_spd;              // IIR Y SPEED
  uint32_t uv_spd = AICS_PARAM.uv_spd;            // IIR UV SPEED

  AICS_LOG_IF(
      intercsmcsDebug,
      "[%s()] real_mired = %d, upper_mired = %d, "
      "lower_mired = %d, real_lv = %d, upper_lv = %d, lower_lv = %d\n",
      __FUNCTION__, real_mired, upper_mired, lower_mired, real_lv,
      upper_lv, lower_lv);
  // interpolation ratio of {LV_LO_CT_LO, LV_LO_CT_UP, LV_UP_CT_LO, LV_UP_CT_UP}
  double ratio_list[4] = {0};
  isp_fwaics_Param DB_FWAICS_TEMP;
  AICS_RatioCalc(ratio_list, real_mired, upper_mired, lower_mired,
                 real_lv, upper_lv, lower_lv);

  DB_FWAICS_TEMP.CSMCS_L1_Y_LO = AICS_ParamInterpolation(ratio_list,
                                    DB_FWAICS_LV_LO_CT_LO.CSMCS_L1_Y_LO,
                                    DB_FWAICS_LV_LO_CT_UP.CSMCS_L1_Y_LO,
                                    DB_FWAICS_LV_UP_CT_LO.CSMCS_L1_Y_LO,
                                    DB_FWAICS_LV_UP_CT_UP.CSMCS_L1_Y_LO);
  DB_FWAICS_TEMP.CSMCS_L1_Y_UP = AICS_ParamInterpolation(ratio_list,
                                    DB_FWAICS_LV_LO_CT_LO.CSMCS_L1_Y_UP,
                                    DB_FWAICS_LV_LO_CT_UP.CSMCS_L1_Y_UP,
                                    DB_FWAICS_LV_UP_CT_LO.CSMCS_L1_Y_UP,
                                    DB_FWAICS_LV_UP_CT_UP.CSMCS_L1_Y_UP);
  DB_FWAICS_TEMP.CSMCS_L1_U_LO = AICS_ParamInterpolation(ratio_list,
                                    DB_FWAICS_LV_LO_CT_LO.CSMCS_L1_U_LO,
                                    DB_FWAICS_LV_LO_CT_UP.CSMCS_L1_U_LO,
                                    DB_FWAICS_LV_UP_CT_LO.CSMCS_L1_U_LO,
                                    DB_FWAICS_LV_UP_CT_UP.CSMCS_L1_U_LO);
  DB_FWAICS_TEMP.CSMCS_L1_U_UP = AICS_ParamInterpolation(ratio_list,
                                    DB_FWAICS_LV_LO_CT_LO.CSMCS_L1_U_UP,
                                    DB_FWAICS_LV_LO_CT_UP.CSMCS_L1_U_UP,
                                    DB_FWAICS_LV_UP_CT_LO.CSMCS_L1_U_UP,
                                    DB_FWAICS_LV_UP_CT_UP.CSMCS_L1_U_UP);
  DB_FWAICS_TEMP.CSMCS_L1_V_LO = AICS_ParamInterpolation(ratio_list,
                                    DB_FWAICS_LV_LO_CT_LO.CSMCS_L1_V_LO,
                                    DB_FWAICS_LV_LO_CT_UP.CSMCS_L1_V_LO,
                                    DB_FWAICS_LV_UP_CT_LO.CSMCS_L1_V_LO,
                                    DB_FWAICS_LV_UP_CT_UP.CSMCS_L1_V_LO);
  DB_FWAICS_TEMP.CSMCS_L1_V_UP = AICS_ParamInterpolation(ratio_list,
                                    DB_FWAICS_LV_LO_CT_LO.CSMCS_L1_V_UP,
                                    DB_FWAICS_LV_LO_CT_UP.CSMCS_L1_V_UP,
                                    DB_FWAICS_LV_UP_CT_LO.CSMCS_L1_V_UP,
                                    DB_FWAICS_LV_UP_CT_UP.CSMCS_L1_V_UP);
  DB_FWAICS_TEMP.CSMCS_L2_Y_LO = AICS_ParamInterpolation(ratio_list,
                                    DB_FWAICS_LV_LO_CT_LO.CSMCS_L2_Y_LO,
                                    DB_FWAICS_LV_LO_CT_UP.CSMCS_L2_Y_LO,
                                    DB_FWAICS_LV_UP_CT_LO.CSMCS_L2_Y_LO,
                                    DB_FWAICS_LV_UP_CT_UP.CSMCS_L2_Y_LO);
  DB_FWAICS_TEMP.CSMCS_L2_Y_UP = AICS_ParamInterpolation(ratio_list,
                                    DB_FWAICS_LV_LO_CT_LO.CSMCS_L2_Y_UP,
                                    DB_FWAICS_LV_LO_CT_UP.CSMCS_L2_Y_UP,
                                    DB_FWAICS_LV_UP_CT_LO.CSMCS_L2_Y_UP,
                                    DB_FWAICS_LV_UP_CT_UP.CSMCS_L2_Y_UP);
  DB_FWAICS_TEMP.CSMCS_L2_U_LO = AICS_ParamInterpolation(ratio_list,
                                    DB_FWAICS_LV_LO_CT_LO.CSMCS_L2_U_LO,
                                    DB_FWAICS_LV_LO_CT_UP.CSMCS_L2_U_LO,
                                    DB_FWAICS_LV_UP_CT_LO.CSMCS_L2_U_LO,
                                    DB_FWAICS_LV_UP_CT_UP.CSMCS_L2_U_LO);
  DB_FWAICS_TEMP.CSMCS_L2_U_UP = AICS_ParamInterpolation(ratio_list,
                                    DB_FWAICS_LV_LO_CT_LO.CSMCS_L2_U_UP,
                                    DB_FWAICS_LV_LO_CT_UP.CSMCS_L2_U_UP,
                                    DB_FWAICS_LV_UP_CT_LO.CSMCS_L2_U_UP,
                                    DB_FWAICS_LV_UP_CT_UP.CSMCS_L2_U_UP);
  DB_FWAICS_TEMP.CSMCS_L2_V_LO = AICS_ParamInterpolation(ratio_list,
                                    DB_FWAICS_LV_LO_CT_LO.CSMCS_L2_V_LO,
                                    DB_FWAICS_LV_LO_CT_UP.CSMCS_L2_V_LO,
                                    DB_FWAICS_LV_UP_CT_LO.CSMCS_L2_V_LO,
                                    DB_FWAICS_LV_UP_CT_UP.CSMCS_L2_V_LO);
  DB_FWAICS_TEMP.CSMCS_L2_V_UP = AICS_ParamInterpolation(ratio_list,
                                    DB_FWAICS_LV_LO_CT_LO.CSMCS_L2_V_UP,
                                    DB_FWAICS_LV_LO_CT_UP.CSMCS_L2_V_UP,
                                    DB_FWAICS_LV_UP_CT_LO.CSMCS_L2_V_UP,
                                    DB_FWAICS_LV_UP_CT_UP.CSMCS_L2_V_UP);
  DB_FWAICS_TEMP.CSMCS_L3_Y_LO = AICS_ParamInterpolation(ratio_list,
                                    DB_FWAICS_LV_LO_CT_LO.CSMCS_L3_Y_LO,
                                    DB_FWAICS_LV_LO_CT_UP.CSMCS_L3_Y_LO,
                                    DB_FWAICS_LV_UP_CT_LO.CSMCS_L3_Y_LO,
                                    DB_FWAICS_LV_UP_CT_UP.CSMCS_L3_Y_LO);
  DB_FWAICS_TEMP.CSMCS_L3_Y_UP = AICS_ParamInterpolation(ratio_list,
                                    DB_FWAICS_LV_LO_CT_LO.CSMCS_L3_Y_UP,
                                    DB_FWAICS_LV_LO_CT_UP.CSMCS_L3_Y_UP,
                                    DB_FWAICS_LV_UP_CT_LO.CSMCS_L3_Y_UP,
                                    DB_FWAICS_LV_UP_CT_UP.CSMCS_L3_Y_UP);
  DB_FWAICS_TEMP.CSMCS_L3_U_LO = AICS_ParamInterpolation(ratio_list,
                                    DB_FWAICS_LV_LO_CT_LO.CSMCS_L3_U_LO,
                                    DB_FWAICS_LV_LO_CT_UP.CSMCS_L3_U_LO,
                                    DB_FWAICS_LV_UP_CT_LO.CSMCS_L3_U_LO,
                                    DB_FWAICS_LV_UP_CT_UP.CSMCS_L3_U_LO);
  DB_FWAICS_TEMP.CSMCS_L3_U_UP = AICS_ParamInterpolation(ratio_list,
                                    DB_FWAICS_LV_LO_CT_LO.CSMCS_L3_U_UP,
                                    DB_FWAICS_LV_LO_CT_UP.CSMCS_L3_U_UP,
                                    DB_FWAICS_LV_UP_CT_LO.CSMCS_L3_U_UP,
                                    DB_FWAICS_LV_UP_CT_UP.CSMCS_L3_U_UP);
  DB_FWAICS_TEMP.CSMCS_L3_V_LO = AICS_ParamInterpolation(ratio_list,
                                    DB_FWAICS_LV_LO_CT_LO.CSMCS_L3_V_LO,
                                    DB_FWAICS_LV_LO_CT_UP.CSMCS_L3_V_LO,
                                    DB_FWAICS_LV_UP_CT_LO.CSMCS_L3_V_LO,
                                    DB_FWAICS_LV_UP_CT_UP.CSMCS_L3_V_LO);
  DB_FWAICS_TEMP.CSMCS_L3_V_UP = AICS_ParamInterpolation(ratio_list,
                                    DB_FWAICS_LV_LO_CT_LO.CSMCS_L3_V_UP,
                                    DB_FWAICS_LV_LO_CT_UP.CSMCS_L3_V_UP,
                                    DB_FWAICS_LV_UP_CT_LO.CSMCS_L3_V_UP,
                                    DB_FWAICS_LV_UP_CT_UP.CSMCS_L3_V_UP);
  if ((is_capture == true) || (iir_en == false)) {
    rwAICS_PRV.CSMCS_L1_Y_TH.bits.CSMCS_L1_Y_LO =
        DB_FWAICS_TEMP.CSMCS_L1_Y_LO;
    rwAICS_PRV.CSMCS_L1_Y_TH.bits.CSMCS_L1_Y_UP =
        DB_FWAICS_TEMP.CSMCS_L1_Y_UP;
    rwAICS_PRV.CSMCS_L1_U_TH.bits.CSMCS_L1_U_LO =
        DB_FWAICS_TEMP.CSMCS_L1_U_LO;
    rwAICS_PRV.CSMCS_L1_U_TH.bits.CSMCS_L1_U_UP =
        DB_FWAICS_TEMP.CSMCS_L1_U_UP;
    rwAICS_PRV.CSMCS_L1_V_TH.bits.CSMCS_L1_V_LO =
        DB_FWAICS_TEMP.CSMCS_L1_V_LO;
    rwAICS_PRV.CSMCS_L1_V_TH.bits.CSMCS_L1_V_UP =
        DB_FWAICS_TEMP.CSMCS_L1_V_UP;
    rwAICS_PRV.CSMCS_L2_Y_TH.bits.CSMCS_L2_Y_LO =
        DB_FWAICS_TEMP.CSMCS_L2_Y_LO;
    rwAICS_PRV.CSMCS_L2_Y_TH.bits.CSMCS_L2_Y_UP =
        DB_FWAICS_TEMP.CSMCS_L2_Y_UP;
    rwAICS_PRV.CSMCS_L2_U_TH.bits.CSMCS_L2_U_LO =
        DB_FWAICS_TEMP.CSMCS_L2_U_LO;
    rwAICS_PRV.CSMCS_L2_U_TH.bits.CSMCS_L2_U_UP =
        DB_FWAICS_TEMP.CSMCS_L2_U_UP;
    rwAICS_PRV.CSMCS_L2_V_TH.bits.CSMCS_L2_V_LO =
        DB_FWAICS_TEMP.CSMCS_L2_V_LO;
    rwAICS_PRV.CSMCS_L2_V_TH.bits.CSMCS_L2_V_UP =
        DB_FWAICS_TEMP.CSMCS_L2_V_UP;
    rwAICS_PRV.CSMCS_L3_Y_TH.bits.CSMCS_L3_Y_LO =
        DB_FWAICS_TEMP.CSMCS_L3_Y_LO;
    rwAICS_PRV.CSMCS_L3_Y_TH.bits.CSMCS_L3_Y_UP =
        DB_FWAICS_TEMP.CSMCS_L3_Y_UP;
    rwAICS_PRV.CSMCS_L3_U_TH.bits.CSMCS_L3_U_LO =
        DB_FWAICS_TEMP.CSMCS_L3_U_LO;
    rwAICS_PRV.CSMCS_L3_U_TH.bits.CSMCS_L3_U_UP =
        DB_FWAICS_TEMP.CSMCS_L3_U_UP;
    rwAICS_PRV.CSMCS_L3_V_TH.bits.CSMCS_L3_V_LO =
        DB_FWAICS_TEMP.CSMCS_L3_V_LO;
    rwAICS_PRV.CSMCS_L3_V_TH.bits.CSMCS_L3_V_UP =
        DB_FWAICS_TEMP.CSMCS_L3_V_UP;

    AICS_LOG_IF(intercsmcsDebug,
                 "[%s()] Don't do AICS_ParamIIR! is_capture = %d, iir_en = %d\n"
                 , __FUNCTION__, is_capture, iir_en);
  } else {
    rwAICS_PRV.CSMCS_L1_Y_TH.bits.CSMCS_L1_Y_LO =
        AICS_ParamIIR(rwAICS_PRV.CSMCS_L1_Y_TH.bits.CSMCS_L1_Y_LO,
          DB_FWAICS_TEMP.CSMCS_L1_Y_LO, y_spd);
    rwAICS_PRV.CSMCS_L1_Y_TH.bits.CSMCS_L1_Y_UP =
        AICS_ParamIIR(rwAICS_PRV.CSMCS_L1_Y_TH.bits.CSMCS_L1_Y_UP,
          DB_FWAICS_TEMP.CSMCS_L1_Y_UP, y_spd);
    rwAICS_PRV.CSMCS_L1_U_TH.bits.CSMCS_L1_U_LO =
        AICS_ParamIIR(rwAICS_PRV.CSMCS_L1_U_TH.bits.CSMCS_L1_U_LO,
          DB_FWAICS_TEMP.CSMCS_L1_U_LO, uv_spd);
    rwAICS_PRV.CSMCS_L1_U_TH.bits.CSMCS_L1_U_UP =
        AICS_ParamIIR(rwAICS_PRV.CSMCS_L1_U_TH.bits.CSMCS_L1_U_UP,
          DB_FWAICS_TEMP.CSMCS_L1_U_UP, uv_spd);
    rwAICS_PRV.CSMCS_L1_V_TH.bits.CSMCS_L1_V_LO =
        AICS_ParamIIR(rwAICS_PRV.CSMCS_L1_V_TH.bits.CSMCS_L1_V_LO,
          DB_FWAICS_TEMP.CSMCS_L1_V_LO, uv_spd);
    rwAICS_PRV.CSMCS_L1_V_TH.bits.CSMCS_L1_V_UP =
        AICS_ParamIIR(rwAICS_PRV.CSMCS_L1_V_TH.bits.CSMCS_L1_V_UP,
          DB_FWAICS_TEMP.CSMCS_L1_V_UP, uv_spd);
    rwAICS_PRV.CSMCS_L2_Y_TH.bits.CSMCS_L2_Y_LO =
        AICS_ParamIIR(rwAICS_PRV.CSMCS_L2_Y_TH.bits.CSMCS_L2_Y_LO,
          DB_FWAICS_TEMP.CSMCS_L2_Y_LO, y_spd);
    rwAICS_PRV.CSMCS_L2_Y_TH.bits.CSMCS_L2_Y_UP =
        AICS_ParamIIR(rwAICS_PRV.CSMCS_L2_Y_TH.bits.CSMCS_L2_Y_UP,
          DB_FWAICS_TEMP.CSMCS_L2_Y_UP, y_spd);
    rwAICS_PRV.CSMCS_L2_U_TH.bits.CSMCS_L2_U_LO =
        AICS_ParamIIR(rwAICS_PRV.CSMCS_L2_U_TH.bits.CSMCS_L2_U_LO,
          DB_FWAICS_TEMP.CSMCS_L2_U_LO, uv_spd);
    rwAICS_PRV.CSMCS_L2_U_TH.bits.CSMCS_L2_U_UP =
        AICS_ParamIIR(rwAICS_PRV.CSMCS_L2_U_TH.bits.CSMCS_L2_U_UP,
          DB_FWAICS_TEMP.CSMCS_L2_U_UP, uv_spd);
    rwAICS_PRV.CSMCS_L2_V_TH.bits.CSMCS_L2_V_LO =
        AICS_ParamIIR(rwAICS_PRV.CSMCS_L2_V_TH.bits.CSMCS_L2_V_LO,
          DB_FWAICS_TEMP.CSMCS_L2_V_LO, uv_spd);
    rwAICS_PRV.CSMCS_L2_V_TH.bits.CSMCS_L2_V_UP =
        AICS_ParamIIR(rwAICS_PRV.CSMCS_L2_V_TH.bits.CSMCS_L2_V_UP,
          DB_FWAICS_TEMP.CSMCS_L2_V_UP, uv_spd);
    rwAICS_PRV.CSMCS_L3_Y_TH.bits.CSMCS_L3_Y_LO =
        AICS_ParamIIR(rwAICS_PRV.CSMCS_L3_Y_TH.bits.CSMCS_L3_Y_LO,
          DB_FWAICS_TEMP.CSMCS_L3_Y_LO, y_spd);
    rwAICS_PRV.CSMCS_L3_Y_TH.bits.CSMCS_L3_Y_UP =
        AICS_ParamIIR(rwAICS_PRV.CSMCS_L3_Y_TH.bits.CSMCS_L3_Y_UP,
          DB_FWAICS_TEMP.CSMCS_L3_Y_UP, y_spd);
    rwAICS_PRV.CSMCS_L3_U_TH.bits.CSMCS_L3_U_LO =
        AICS_ParamIIR(rwAICS_PRV.CSMCS_L3_U_TH.bits.CSMCS_L3_U_LO,
          DB_FWAICS_TEMP.CSMCS_L3_U_LO, uv_spd);
    rwAICS_PRV.CSMCS_L3_U_TH.bits.CSMCS_L3_U_UP =
        AICS_ParamIIR(rwAICS_PRV.CSMCS_L3_U_TH.bits.CSMCS_L3_U_UP,
          DB_FWAICS_TEMP.CSMCS_L3_U_UP, uv_spd);
    rwAICS_PRV.CSMCS_L3_V_TH.bits.CSMCS_L3_V_LO =
        AICS_ParamIIR(rwAICS_PRV.CSMCS_L3_V_TH.bits.CSMCS_L3_V_LO,
          DB_FWAICS_TEMP.CSMCS_L3_V_LO, uv_spd);
    rwAICS_PRV.CSMCS_L3_V_TH.bits.CSMCS_L3_V_UP =
        AICS_ParamIIR(rwAICS_PRV.CSMCS_L3_V_TH.bits.CSMCS_L3_V_UP,
          DB_FWAICS_TEMP.CSMCS_L3_V_UP, uv_spd);

    AICS_LOG_IF(intercsmcsDebug,
                 "[%s()] Do AICS_ParamIIR! is_capture = %d, iir_en = %d\n",
                 __FUNCTION__, is_capture, iir_en);
  }
  if (intercsmcsDebug) {
    CSMCS_DB_LOG(rwAICS_PRV, intercsmcsDebug);
  }
}

/*
 * This is the function do FD coordinate (x0, y0, x1, y1) Refine, and avoid
 * its coordinate exceed the image size.
 */
void FDBoxRefine(ISP_FDREFINE_AICS_PARAM_T& AICS_FDREFINE_PARAM,
                 mtk_img_uapi_regmap_raw_csmcs& rwAICS_PRV) {
  int32_t fd_info_x0 = AICS_FDREFINE_PARAM.fd_info_x0;
  int32_t fd_info_y0 = AICS_FDREFINE_PARAM.fd_info_y0;
  int32_t fd_info_x1 = AICS_FDREFINE_PARAM.fd_info_x1;
  int32_t fd_info_y1 = AICS_FDREFINE_PARAM.fd_info_y1;
  int32_t fd_refine_ratio_w = AICS_FDREFINE_PARAM.fd_refine_ratio_w;
  int32_t fd_refine_ratio_h = AICS_FDREFINE_PARAM.fd_refine_ratio_h;
  int32_t rrz_in_w = AICS_FDREFINE_PARAM.rrz_in_w;
  int32_t rrz_in_h = AICS_FDREFINE_PARAM.rrz_in_h;

  int32_t fd_center_x = (fd_info_x0 + fd_info_x1) / 2;
  int32_t fd_center_y = (fd_info_y0 + fd_info_y1) / 2;
  double fd_refine_real_ratio_w = static_cast<double>(fd_refine_ratio_w) / 128;
  double fd_refine_real_ratio_h = static_cast<double>(fd_refine_ratio_h) / 128;
  int32_t fd_refine_half_w = fd_refine_real_ratio_w *
                              (fd_info_x1 - fd_info_x0) / 2;
  int32_t fd_refine_half_h = fd_refine_real_ratio_h *
                              (fd_info_y1 - fd_info_y0) / 2;
  rwAICS_PRV.CSMCS_FACE_INFO_1.bits.CSMCS_FACE_X0 =
      CLIP((fd_center_x - fd_refine_half_w), 0 , rrz_in_w);
  rwAICS_PRV.CSMCS_FACE_INFO_1.bits.CSMCS_FACE_Y0 =
      CLIP((fd_center_y - fd_refine_half_h), 0 , rrz_in_h);
  rwAICS_PRV.CSMCS_FACE_INFO_2.bits.CSMCS_FACE_X1 =
      CLIP((fd_center_x + fd_refine_half_w), 0 , rrz_in_w);
  rwAICS_PRV.CSMCS_FACE_INFO_2.bits.CSMCS_FACE_Y1 =
      CLIP((fd_center_y + fd_refine_half_h), 0 , rrz_in_h);

  AICS_LOG_IF(AICSdebug, "[%s()] Do FD refine \nfd_info_x0/y0 = %d, %d\n"
                          "fd_info_x1/y1 = %d, %d\n"
                          "fd_refine_ratio_w/h = %d, %d\nrrz_in_w/h = %d, %d\n"
                          "CSMCS_FACE_X0/Y0 = %d, %d\n"
                          "CSMCS_FACE_X1/Y1 = %d, %d\n",
                __FUNCTION__, fd_info_x0, fd_info_y0, fd_info_x1, fd_info_y1,
                fd_refine_ratio_w, fd_refine_ratio_h, rrz_in_w, rrz_in_h,
                rwAICS_PRV.CSMCS_FACE_INFO_1.bits.CSMCS_FACE_X0,
                rwAICS_PRV.CSMCS_FACE_INFO_1.bits.CSMCS_FACE_Y0,
                rwAICS_PRV.CSMCS_FACE_INFO_2.bits.CSMCS_FACE_X1,
                rwAICS_PRV.CSMCS_FACE_INFO_2.bits.CSMCS_FACE_Y1);
}

/*
 * This function is to filter segmentation map by using confidence
 */
void Filter_AISEG_Map(int curr_lv, ISP_GENMAP_AICS_PARAM_T &rAICS_GENMAP_PARAM,
                            uint32_t rsvdb2, uint32_t rsvdb3) {
  // rsvdb2: bFilterEn / LV_L / sky_L / plant_L / person_L: 0x1A96A001
  // rsvdb3:                 LV_H / sky_H / plant_H / person_H: 0x0A96A001
  #define BACKGROUND_INDEX    (0)
  #define SKY_INDEX           (1)
  #define PLANT_INDEX         (2)
  #define PERSON_INDEX        (3)
  // Tuning info
  int person_conf_l = rsvdb2 & 0xFF;
  int plant_conf_l = (rsvdb2 >> 8) & 0xFF;
  int sky_conf_l = (rsvdb2 >> 16) & 0xFF;
  int lvthr_l = ((rsvdb2 >> 24) & 0xF) * 10;
  int person_conf_h = rsvdb3 & 0xFF;
  int plant_conf_h = (rsvdb3 >> 8) & 0xFF;
  int sky_conf_h = (rsvdb3 >> 16) & 0xFF;
  int lvthr_h = ((rsvdb3 >> 24) & 0xF) * 10;

  // Runtime info
  int buf_size = rAICS_GENMAP_PARAM.aiseg_size_w *\
                    rAICS_GENMAP_PARAM.aiseg_size_h;
  uint8_t *plabel_map = rAICS_GENMAP_PARAM.aiseg_map;
  uint8_t *pfilter_label_map = rAICS_GENMAP_PARAM.filter_aiseg_map;
  uint8_t *pconf_map = rAICS_GENMAP_PARAM.aicfd_map;


  // Calculation
  int curr_person_conf_thr = 0;
  int curr_sky_conf_thr = 0;
  int curr_plant_conf_thr = 0;
  int curr_label, curr_conf;

  AICS_LOG_IF(AICSdebug, "[%s()] curr_lv:%d, lvthr_l:%d, lvthr_h:%d\n",
                            __FUNCTION__, curr_lv, lvthr_l, lvthr_h);

  AICS_LOG_IF(AICSdebug, "[%s()] person_thr:(%d,%d)\n"
                         "plant_thr:(%d,%d), sky_thr:(%d,%d)\n",
                            __FUNCTION__, person_conf_l, person_conf_h,
                                          plant_conf_l, plant_conf_h,
                                          sky_conf_l, sky_conf_h);
  if (curr_lv >= lvthr_h) {
    curr_person_conf_thr = person_conf_h;
    curr_plant_conf_thr = plant_conf_h;
    curr_sky_conf_thr = sky_conf_h;
  } else if (curr_lv <= lvthr_l) {
    curr_person_conf_thr = person_conf_l;
    curr_plant_conf_thr = plant_conf_l;
    curr_sky_conf_thr = sky_conf_l;
  } else {
    curr_person_conf_thr = person_conf_l +
            ((curr_lv - lvthr_l) * (person_conf_h - person_conf_l) /
            (lvthr_h - lvthr_l));
    curr_plant_conf_thr = plant_conf_l +
            ((curr_lv - lvthr_l) * (plant_conf_h - plant_conf_l) /
            (lvthr_h - lvthr_l));
    curr_sky_conf_thr = sky_conf_l +
            ((curr_lv - lvthr_l) * (sky_conf_h - sky_conf_l) /
            (lvthr_h - lvthr_l));
  }

  for (int i = 0; i < buf_size; i++) {
    curr_label = plabel_map[i];
    curr_conf = pconf_map[i];

    if ((curr_label == PERSON_INDEX) && (curr_conf <= curr_person_conf_thr))
        pfilter_label_map[i] = BACKGROUND_INDEX;
    else if ((curr_label == PLANT_INDEX) && (curr_conf <= curr_plant_conf_thr))
        pfilter_label_map[i] = BACKGROUND_INDEX;
    else if ((curr_label == SKY_INDEX) && (curr_conf <= curr_sky_conf_thr))
        pfilter_label_map[i] = BACKGROUND_INDEX;
    else
        pfilter_label_map[i] = curr_label;
  }
}


/*
 * This is the function do generate weight map including segmap2weightmap,
 * image Dilation and blur , 3 weight map pack to 1 ai_weight_map.
 * Call .so from AIR team for speed up.
 */
void GenAICSMap(ISP_GENMAP_AICS_PARAM_T& AICS_GENMAP_PARAM,
                uint8_t*  ai_weight_map) {
  uint32_t aiseg_size_w = AICS_GENMAP_PARAM.aiseg_size_w;
  uint32_t aiseg_size_h = AICS_GENMAP_PARAM.aiseg_size_h;
  uint32_t buf_size = AICS_GENMAP_PARAM.buf_size;
  uint8_t* bufAddr = AICS_GENMAP_PARAM.bufAddr;
  uint8_t* seg_map;
  if (AICS_GENMAP_PARAM.aiseg_filter_en == 1)
    seg_map = AICS_GENMAP_PARAM.filter_aiseg_map;
  else
    seg_map = AICS_GENMAP_PARAM.aiseg_map;

  AICSMAP_INIT_IN_STRUCT sInitIn;
  AICSMAP_INIT_OUT_STRUCT sInitOut;
  AICSMAP_SET_PROC_INFO_STRUCT sSetProcInfo;
  AICSMAP_PROC_IN_STRUCT sProcIn;
  AICSMAP_PROC_OUT_STRUCT sProcOut;

  MRESULT result;
  MTKAicsmap* pAicsmapDrv;


  // 1. createInstance
  pAicsmapDrv = MTKAicsmap::createInstance();
  if (pAicsmapDrv == NULL) {
    AICS_LOG_IF(AICSdebug, "[%s()] Error: Aicsmap createInstance() fail.\n",
                __FUNCTION__);
  } else {
    AICS_LOG_IF(AICSdebug, "[%s()]# AICSMAP CreateInstance Done\n",
      __FUNCTION__);

    // 2. Init
    sInitIn.imgWidth = aiseg_size_w;    // Note: only support 400x400
    sInitIn.imgHeight = aiseg_size_h;
    // Note: it will check if size is(400, 400)
    result = pAicsmapDrv->Init(&sInitIn, &sInitOut);
    if (result != S_AICS_OK) {
      AICS_LOG_IF(AICSdebug, "[%s()] Error: Aicsmap Init() fail %d\n",
                  __FUNCTION__, result);
    }
    AICS_LOG_IF(AICSdebug, "[%s()]# AICSMAP Init Done\n", __FUNCTION__);
    AICS_LOG_IF(AICSdebug, "[%s()]# AICSMAP Version = %d\n", __FUNCTION__,
                sInitOut.AicsmapVersion);
    AICS_GENMAP_PARAM.aicsmap_algo_ver = sInitOut.AicsmapVersion;

    // 3. GET_BUFFER_SIZE
    // skip query buffer size

    // 4. SET_PROC_INFO
    // set working buffer
    sSetProcInfo.buf_size = buf_size;
    sSetProcInfo.workbuf_addr = reinterpret_cast<uint8_t*>(bufAddr);
    // Note: it will check if bufSize is enough
    result = pAicsmapDrv->FeatureCtrl(AICSMAP_FEATURE_SET_PROC_INFO,
                                      &sSetProcInfo, NULL);
    if (result != S_AICS_OK) {
      AICS_LOG_IF(AICSdebug, "[%s()] Error: Aicsmap FeatureCtrl() with "
                  "AICSMAP_FEATURE_SET_PROC_INFO fail %d\n",
                  __FUNCTION__, result);
    }
    AICS_LOG_IF(AICSdebug, "[%s()]# AICSMAP Set Proc Info Done\n",
      __FUNCTION__);

    // 5. Main
    // 5.1 set tags and flags
    sProcIn.label1_tag = AICS_GENMAP_PARAM.label1_tag;
    sProcIn.label2_tag = AICS_GENMAP_PARAM.label2_tag;
    sProcIn.label3_tag = AICS_GENMAP_PARAM.label3_tag;
    sProcIn.label1_dilation_flag = AICS_GENMAP_PARAM.label1_dilation_flag;
    sProcIn.label2_dilation_flag = AICS_GENMAP_PARAM.label2_dilation_flag;
    sProcIn.label3_dilation_flag = AICS_GENMAP_PARAM.label3_dilation_flag;
    sProcIn.label1_blur_flag = AICS_GENMAP_PARAM.label1_blur_flag;
    sProcIn.label2_blur_flag = AICS_GENMAP_PARAM.label2_blur_flag;
    sProcIn.label3_blur_flag = AICS_GENMAP_PARAM.label3_blur_flag;
    AICS_LOG_IF(AICSdebug, "[%s()] Cheak which label do Dilation and Blur\n"
                "label1_tag = %d, label2_tag = %d, label3_tag = %d\n"
                "label1_dilation_flag = %d, label1_blur_flag = %d\n"
                "label2_dilation_flag = %d, label2_blur_flag = %d\n"
                "label3_dilation_flag = %d, label3_blur_flag = %d\n"
                , __FUNCTION__, sProcIn.label1_tag, sProcIn.label2_tag,
                sProcIn.label3_tag,
                sProcIn.label1_dilation_flag,
                sProcIn.label1_blur_flag,
                sProcIn.label2_dilation_flag,
                sProcIn.label2_blur_flag,
                sProcIn.label3_dilation_flag,
                sProcIn.label3_blur_flag);

    // 5.2 set input/output
    sProcIn.seg_map = seg_map;
    sProcOut.weight_map = ai_weight_map;
    result = pAicsmapDrv->Main(&sProcIn, &sProcOut);
    if (result != S_AICS_OK) {
      AICS_LOG_IF(AICSdebug, "[%s()] Error: Aicsmap Main() fail %d\n"
                  , __FUNCTION__, result);
    }
    AICS_LOG_IF(AICSdebug, "[%s()]# AICSMAP Main Done\n", __FUNCTION__);

    // 6. Destroy
    pAicsmapDrv->destroyInstance();
    // free(sSetProcInfo.workbuf_addr);

    AICS_LOG_IF(AICSdebug, "[%s()]# AICSMAP Destroy Done\n", __FUNCTION__);
  }
}

/*
 * This is the function do query the working buffer size.
 * Where the output is the buffer size.
 */
uint32_t FW_AICS_BUFSIZE_QUERY(const AISEG_INFO& aiseg_info) {
  uint32_t buf_size = 136800;  // 4 tile default value
  uint32_t aiseg_aize_w = aiseg_info.AISEG_SIZE_W;
  uint32_t aiseg_aize_h = aiseg_info.AISEG_SIZE_H;

  AICSMAP_INIT_IN_STRUCT sInitIn;
  AICSMAP_INIT_OUT_STRUCT sInitOut;
  AICSMAP_GET_BUFFER_SIZE_OUT_STRUCT sGetBufSizeOUT;

  MRESULT result;
  MTKAicsmap* pAicsmapDrv;

  // 1. createInstance
  pAicsmapDrv = MTKAicsmap::createInstance();
  if (pAicsmapDrv == NULL) {
    buf_size = 0;
    AICS_LOG_IF(AICSdebug, "[%s()] Error: Aicsmap createInstance() fail.\n",
                __FUNCTION__);
  } else {
    AICS_LOG_IF(AICSdebug, "[%s()]# AICSMAP CreateInstance Done\n",
                __FUNCTION__);

    // 2. Init
    sInitIn.imgWidth = aiseg_aize_w;    // Note: only support 400x400
    sInitIn.imgHeight = aiseg_aize_h;
    // Note: it will check if size is(400, 400)
    result = pAicsmapDrv->Init(&sInitIn, &sInitOut);
    if (result != S_AICS_OK) {
      AICS_LOG_IF(AICSdebug, "[%s()] Error: Aicsmap Init() fail %d\n",
                  __FUNCTION__, result);
    }
    AICS_LOG_IF(AICSdebug, "[%s()]# AICSMAP Init Done\n", __FUNCTION__);
    AICS_LOG_IF(AICSdebug, "[%s()]# AICSMAP Version = %d\n", __FUNCTION__,
                sInitOut.AicsmapVersion);

    // 3. GET_BUFFER_SIZE
    result = pAicsmapDrv->FeatureCtrl(AICSMAP_FEATURE_GET_BUFFER_SIZE, NULL,
                                      &sGetBufSizeOUT);
    if (result != S_AICS_OK) {
      AICS_LOG_IF(AICSdebug, "[%s()] Error: Aicsmap FeatureCtrl() with"
                            " AICSMAP_FEATURE_GET_PROC_INFO fail %d\n",
                            __FUNCTION__, result);
    }
    AICS_LOG_IF(AICSdebug, "[%s()]# AICSMAP Get Buffer Size Done\n",
                __FUNCTION__);
    AICS_LOG_IF(AICSdebug, "[%s()]# AICSMAP require %d bytes working buffer\n",
                __FUNCTION__, sGetBufSizeOUT.ext_mem_size);

    buf_size = sGetBufSizeOUT.ext_mem_size;

    // 4. SET_PROC_INFO
    // skip

    // 5. Main
    // skip

    // 6. Destroy
    pAicsmapDrv->destroyInstance();
    AICS_LOG_IF(AICSdebug, "[%s()]# AICSMAP Destroy Done\n", __FUNCTION__);
  }
  return buf_size;
}

/*
 * This is the function do FW_AICS for db version.
 * FW_AICS do the two things. One is convert Segmentation map to the weight map.
 * The other one is do the interpolation of db parameters.
 */
void FW_AICS_CALCULATE(
  const AICS_IN_STRUCT& aics_in_struct,      // read only
  AICS_OUT_STRUCT& aics_out_struct,          // write
  AICS_INOUT_STRUCT& aics_inout_struct) {    // read, write
  /*
   * SET ADB CMD
   */
  // Dump smoothcolor intermediate result debug info if debugDump is true
  getPropInt("vendor.debug.fwaics.dump", &AICSdebug,
             0);  // necessary log for intermediate steps
  MBOOL AICS_IP_UnitTest = MFALSE;  // SmoothCOLOR Unit Test On/Off
  getPropInt("vendor.debug.fwaics.ut", &AICS_IP_UnitTest, 0);
  MBOOL AICS_IP_IsLock = MFALSE;  // Force lock smooth color

  /*
   * Initial readonly parameters AICS_IN_STRUCT
   */
  const bool& ai_assisted_color_flag = aics_in_struct.AI_ASSISTED_COLOR_FLAG;
  const bool& is_capture = aics_in_struct.IS_CAPTURE;
  const bool& is_simple_capture = aics_in_struct.IS_SIMPLE_CAPTURE;
  const uint32_t& upper_ct = aics_in_struct.UPPER_CT;
  const uint32_t& lower_ct = aics_in_struct.LOWER_CT;
  const int32_t& upper_lv = aics_in_struct.UPPER_LV;
  const int32_t& lower_lv = aics_in_struct.LOWER_LV;
  const AISEG_INFO& rAISEG_INFO = aics_in_struct.aiseg_info;
  const AICS_INFO& rAICS_INFO = aics_in_struct.aics_info;
  const mtk::isphal::CAMERA_TUNING_FD_INFO_T& FD_INFO = aics_in_struct.fd_info;
  const uint32_t& rrz_in_w = aics_in_struct.RRZ_IN_W;
  const uint32_t& rrz_in_h = aics_in_struct.RRZ_IN_H;
  const AICS_ISP_DB_INDEX& rAICS_DB_INDEX = aics_in_struct.aics_db_index;
  // Reference isp_csmcs_Param
  const isp_csmcs_Param& DB_CSMCS = aics_in_struct.db_csmcs;
  // Reference isp_aicsparam_Param
  const isp_aicsparam_Param& DB_AICS_PARAM = aics_in_struct.db_aics_param;
  // Reference isp_aicolorparam_Param
  const isp_aicolorparam_Param& DB_AICOLOR_PARAM =
    aics_in_struct.db_aicolor_param;
  // Reference isp_fwaics_Param
  const isp_fwaics_Param& DB_FWAICS_LV_LO_CT_LO =
    aics_in_struct.db_fwaics_lv_lo_ct_lo;
  const isp_fwaics_Param& DB_FWAICS_LV_LO_CT_UP =
    aics_in_struct.db_fwaics_lv_lo_ct_up;
  const isp_fwaics_Param& DB_FWAICS_LV_UP_CT_LO =
    aics_in_struct.db_fwaics_lv_up_ct_lo;
  const isp_fwaics_Param& DB_FWAICS_LV_UP_CT_UP =
    aics_in_struct.db_fwaics_lv_up_ct_up;
  uint32_t aics_param_rsv_2, aics_param_rsv_3;

  if (aics_out_struct.aics_tbl == NULL ||
     aics_out_struct.AI_WEIGHT_MAP == NULL ) {
    AICS_LOG_IF(AICSdebug, "[%s()] Pointer aics_tbl or AI_WEIGHT_MAP is NULL\n"
                           , __FUNCTION__);
    return;
  }
  /*
   * Initial read/write parameters AICS_OUT_STRUCT
   */
  mtk_img_uapi_regmap_raw_csmcs& wAICS_TBL =
    *(aics_out_struct.aics_tbl);  // HW reg
  uint8_t* ai_weight_map = aics_out_struct.AI_WEIGHT_MAP;  // AI weight map
  AICS_EXIF_INFO* wEXIF_INFO = aics_out_struct.exif_info;  // SW tag

  if (aics_inout_struct.aics_prv == NULL || aics_inout_struct.BUFADDR == NULL) {
    AICS_LOG_IF(AICSdebug, "[%s()] Pointer aics_prv or BUFADDR is NULL\n"
                           , __FUNCTION__);
    return;
  }
  /*
   * Initial read/write parameters AICS_INOUT_STRUCT
   */
  // Reference Previous frame
  mtk_img_uapi_regmap_raw_csmcs& rwAICS_PRV =
    *(aics_inout_struct.aics_prv);  // PRV HW reg
  bool& is_first_time = aics_inout_struct.IS_FIRST_TIME;
  uint8_t* bufAddr = aics_inout_struct.BUFADDR;  // (H/Tile+14)*W(Bytes)*3

  /*
   * Log to check infomation
   */
  AICS_LOG_IF(AICSdebug, "[%s()] is_first_time = %d, "
              "ai_assisted_color_flag = %d, "
              "is_capture = %d, "
              "is_simple_capture = %d, "
              "upper_ct = %d, lower_ct = %d, upper_lv = %d, lower_lv = %d, "
              "rAISEG_INFO.AISEG_FRAME_ID = %d, "
              "rAISEG_INFO.AISEG_SIZE_W = %d, "
              "rAISEG_INFO.AISEG_SIZE_H = %d, "
              "rAISEG_INFO.AISEG_FLAG = %d, "
              "rAICS_INFO.FRAME_ID = %d, "
              "rAICS_INFO.RealLV = %d, "
              "rAICS_INFO.NoPrefCCT = %d\n",
               __FUNCTION__, is_first_time, ai_assisted_color_flag, is_capture,
               is_simple_capture, upper_ct, lower_ct, upper_lv, lower_lv,
               rAISEG_INFO.AISEG_FRAME_ID, rAISEG_INFO.AISEG_SIZE_W,
               rAISEG_INFO.AISEG_SIZE_H, rAISEG_INFO.AISEG_FLAG,
               rAICS_INFO.FRAME_ID, rAICS_INFO.RealLV, rAICS_INFO.NoPrefCCT);
  AICS_LOG_IF(AICSdebug, "[%s()] INDEX_FWAICS_LV_LO_CT_LO = %d, "
                         "INDEX_FWAICS_LV_LO_CT_UP = %d, "
                         "INDEX_FWAICS_LV_UP_CT_LO = %d, "
                         "INDEX_FWAICS_LV_UP_CT_UP = %d\n",
              __FUNCTION__, rAICS_DB_INDEX.INDEX_FWAICS_LV_LO_CT_LO,
              rAICS_DB_INDEX.INDEX_FWAICS_LV_LO_CT_UP,
              rAICS_DB_INDEX.INDEX_FWAICS_LV_UP_CT_LO,
              rAICS_DB_INDEX.INDEX_FWAICS_LV_UP_CT_UP);

  /*
   * Assign parameter
   */
  // set first frame to spped up IIR convergence
  if (is_first_time == true) {
    AICS_LOG_IF(AICSdebug, "[%s()] Initialize as LL DB param "
                           "when is_first_time\n", __FUNCTION__);
    ASSIGN_CSMCS(rwAICS_PRV, DB_FWAICS_LV_LO_CT_LO);
  }

  ISP_INTERPOLATION_AICS_PARAM_T AICS_INTERP_PARAM;
  AICS_INTERP_PARAM.is_first_time = is_first_time;
  AICS_INTERP_PARAM.ai_assisted_color_flag = ai_assisted_color_flag;
  AICS_INTERP_PARAM.is_capture = is_capture;
  AICS_INTERP_PARAM.is_simple_capture = is_simple_capture;
  AICS_INTERP_PARAM.y_spd = DB_AICS_PARAM.AICS_PARAM_Y_SPD;
  AICS_INTERP_PARAM.uv_spd = DB_AICS_PARAM.AICS_PARAM_UV_SPD;

  ISP_FDREFINE_AICS_PARAM_T AICS_FDREFINE_PARAM;
  AICS_FDREFINE_PARAM.fd_info_x0 = FD_INFO.rect[0][0];
  AICS_FDREFINE_PARAM.fd_info_y0 = FD_INFO.rect[0][1];
  AICS_FDREFINE_PARAM.fd_info_x1 = FD_INFO.rect[0][2];
  AICS_FDREFINE_PARAM.fd_info_y1 = FD_INFO.rect[0][3];
  AICS_FDREFINE_PARAM.fd_refine_ratio_w = DB_AICS_PARAM.AICS_FD_REFINE_RATIO_W;
  AICS_FDREFINE_PARAM.fd_refine_ratio_h = DB_AICS_PARAM.AICS_FD_REFINE_RATIO_H;
  AICS_FDREFINE_PARAM.rrz_in_w = rrz_in_w;
  AICS_FDREFINE_PARAM.rrz_in_h = rrz_in_h;

  ISP_GENMAP_AICS_PARAM_T AICS_GENMAP_PARAM;
  AICS_GENMAP_PARAM.aiseg_frame_id = rAISEG_INFO.AISEG_FRAME_ID;
  AICS_GENMAP_PARAM.aiseg_size_w = rAISEG_INFO.AISEG_SIZE_W;
  AICS_GENMAP_PARAM.aiseg_size_h = rAISEG_INFO.AISEG_SIZE_H;

  aics_param_rsv_2 = DB_AICS_PARAM.AICS_PARAM_RSV_2;
  aics_param_rsv_3 = DB_AICS_PARAM.AICS_PARAM_RSV_3;
  AICS_GENMAP_PARAM.aiseg_filter_en = (aics_param_rsv_2 >> 28) & 0x1;

  AICS_LOG_IF(AICSdebug, "[%s()] aics_param_rsv_2:0x%x\n"
                         "aics_param_rsv_3:0x%x, aiseg_filter_en:%d \n",
    __FUNCTION__,
    aics_param_rsv_2, aics_param_rsv_3, AICS_GENMAP_PARAM.aiseg_filter_en);

  if (AICS_GENMAP_PARAM.aiseg_filter_en) {
      AICS_GENMAP_PARAM.filter_aiseg_map =
        reinterpret_cast<uint8_t*>
        (calloc(1,
        sizeof(uint8_t)*
        AICS_GENMAP_PARAM.aiseg_size_w*AICS_GENMAP_PARAM.aiseg_size_h));

      if (!AICS_GENMAP_PARAM.filter_aiseg_map) {
        AICS_LOG_IF(1, "[%s()] Filter aiseg map error allocation\n",
            __FUNCTION__);
        return;
      }
  } else {
    AICS_GENMAP_PARAM.filter_aiseg_map = NULL;
  }

  AICS_GENMAP_PARAM.aiseg_flag = rAISEG_INFO.AISEG_FLAG;
  AICS_GENMAP_PARAM.aiseg_map = rAISEG_INFO.AISEG_MAP;
  AICS_GENMAP_PARAM.aicfd_map = rAISEG_INFO.AICFD_MAP;
  AICS_GENMAP_PARAM.label1_tag = DB_CSMCS.CSMCS_LABEL1;
  AICS_GENMAP_PARAM.label2_tag = DB_CSMCS.CSMCS_LABEL2;
  AICS_GENMAP_PARAM.label3_tag = DB_CSMCS.CSMCS_LABEL3;
  AICS_GENMAP_PARAM.buf_size = rAISEG_INFO.BUF_SIZE;
  AICS_GENMAP_PARAM.bufAddr = bufAddr;
  AICS_GENMAP_PARAM.aicsmap_algo_ver = 0;
  AICS_GENMAP_PARAM.label1_dilation_flag = MFALSE;
  // decide whether label1/2/3 do dilation and blur or not
  if (DB_AICOLOR_PARAM.AICOLOR_PARAM_W1_LOCAL_EN)
    AICS_GENMAP_PARAM.label1_blur_flag = MTRUE;
  else
    AICS_GENMAP_PARAM.label1_blur_flag = MFALSE;
  if (DB_AICOLOR_PARAM.AICOLOR_PARAM_W2_LOCAL_EN) {
    AICS_GENMAP_PARAM.label2_dilation_flag = MTRUE;
    AICS_GENMAP_PARAM.label2_blur_flag = MTRUE;
  } else {
    AICS_GENMAP_PARAM.label2_dilation_flag = MFALSE;
    AICS_GENMAP_PARAM.label2_blur_flag = MFALSE;
  }
  if (DB_AICOLOR_PARAM.AICOLOR_PARAM_W3_LOCAL_EN) {
    AICS_GENMAP_PARAM.label3_dilation_flag = MTRUE;
    AICS_GENMAP_PARAM.label3_blur_flag = MTRUE;
  } else {
    AICS_GENMAP_PARAM.label3_dilation_flag = MFALSE;
    AICS_GENMAP_PARAM.label3_blur_flag = MFALSE;
  }

  /*
   * Assign parameter
   */
  if (AICS_IP_UnitTest == true) {
    //--- if unit test, menu LV/CT for UT ---//
    AICS_INTERP_PARAM.real_mired = 1000000 / 5000;   // Real Mired CT
    AICS_INTERP_PARAM.upper_mired = 1000000 / 5500;  // Upper Mired CT
    AICS_INTERP_PARAM.lower_mired = 1000000 / 4000;  // Lower MireAICS_PARAM
    AICS_INTERP_PARAM.real_lv = 60;    // Real LV
    AICS_INTERP_PARAM.upper_lv = 100;  // Upper LV
    AICS_INTERP_PARAM.lower_lv = 50;   // Lower LV
  } else {
    //--- else real phone setting ---//
    // Mired color temperature, and avoid divide to 0
    AICS_INTERP_PARAM.real_mired = (rAICS_INFO.NoPrefCCT == 0)  // Real Mired CT
                            ? 1000000
                            : 1000000 / rAICS_INFO.NoPrefCCT;
    AICS_INTERP_PARAM.upper_mired = (upper_ct == 0)  // Upper Mired CT
                            ? 1000000
                            : (1000000 / upper_ct);
    AICS_INTERP_PARAM.lower_mired = (lower_ct == 0)  // Lower Mired CT
                            ? 1000000
                            : (1000000 / lower_ct);
    AICS_INTERP_PARAM.real_lv = rAICS_INFO.RealLV;   // Real LV
    AICS_INTERP_PARAM.upper_lv = upper_lv;  // Upper LV
    AICS_INTERP_PARAM.lower_lv = lower_lv;  // Lower LV
  }

  /*
   * Interpolation start
   */
  if (AICS_IP_IsLock == true) {
    //--- if force lock, don't do FW_AICS ---//
    AICS_LOG_IF(AICSdebug, "[%s()] Force Lock FW_AICS!\n"
        , __FUNCTION__);
  } else if ((!ai_assisted_color_flag) || (!rAISEG_INFO.AISEG_FLAG) ||
              is_simple_capture) {
    // --- if simple capture or the flag is invalid, don't do FW_AICS ---//
    AICS_LOG_IF(AICSdebug, "[%s()] Don't do FW_AICS!\n"
                           "ai_assisted_color_flag = %d\n"
                           "rAISEG_INFO.AISEG_FLAG = %d\n"
                           "is_simple_capture = %d\n",
                __FUNCTION__, ai_assisted_color_flag, rAISEG_INFO.AISEG_FLAG,
                is_simple_capture);
  } else {
    //-- if fw aics is enable, do AICS interpolation --//
    InterCSMCS_DB(AICS_INTERP_PARAM, DB_FWAICS_LV_LO_CT_LO,
                  DB_FWAICS_LV_LO_CT_UP, DB_FWAICS_LV_UP_CT_LO,
                  DB_FWAICS_LV_UP_CT_UP, rwAICS_PRV, 1);
    // Interpolation End
    // Do FD coordinate(x0, y0, x1, y1) refine
    FDBoxRefine(AICS_FDREFINE_PARAM, rwAICS_PRV);

    if (AICS_GENMAP_PARAM.aiseg_map && bufAddr && ai_weight_map) {
      // Filter segmentation map
      if (AICS_GENMAP_PARAM.aiseg_filter_en &&
        AICS_GENMAP_PARAM.filter_aiseg_map)
        Filter_AISEG_Map(rAICS_INFO.RealLV, AICS_GENMAP_PARAM,
                         aics_param_rsv_2, aics_param_rsv_3);

      // Do generate weight map
      GenAICSMap(AICS_GENMAP_PARAM, ai_weight_map);
    } else {
      AICS_LOG_IF(AICSdebug, "[%s()] Don't do GenAICSMap!\n"
                     "aiseg_map or bufAddr or ai_weight_map is NULL\n"
                     , __FUNCTION__);
    }
  }

  if (AICS_GENMAP_PARAM.filter_aiseg_map) {
    AICS_LOG_IF(AICSdebug, "[%s()] free filtr aiseg buffer\n", __FUNCTION__);
    free(AICS_GENMAP_PARAM.filter_aiseg_map);
    AICS_GENMAP_PARAM.filter_aiseg_map = NULL;
  }

  /*
   * Force some control registers to specific value
   */
  if (DB_FWAICS_LV_LO_CT_LO.CSMCS_L1_EN || DB_FWAICS_LV_LO_CT_UP.CSMCS_L1_EN ||
      DB_FWAICS_LV_UP_CT_LO.CSMCS_L1_EN || DB_FWAICS_LV_UP_CT_UP.CSMCS_L1_EN)
    rwAICS_PRV.CSMCS_LABEL_EN.bits.CSMCS_L1_EN = 1;
  else
    rwAICS_PRV.CSMCS_LABEL_EN.bits.CSMCS_L1_EN = 0;
  if (DB_FWAICS_LV_LO_CT_LO.CSMCS_L2_EN || DB_FWAICS_LV_LO_CT_UP.CSMCS_L2_EN ||
      DB_FWAICS_LV_UP_CT_LO.CSMCS_L2_EN || DB_FWAICS_LV_UP_CT_UP.CSMCS_L2_EN)
    rwAICS_PRV.CSMCS_LABEL_EN.bits.CSMCS_L2_EN = 1;
  else
    rwAICS_PRV.CSMCS_LABEL_EN.bits.CSMCS_L2_EN = 0;
  if (DB_FWAICS_LV_LO_CT_LO.CSMCS_L3_EN || DB_FWAICS_LV_LO_CT_UP.CSMCS_L3_EN ||
      DB_FWAICS_LV_UP_CT_LO.CSMCS_L3_EN || DB_FWAICS_LV_UP_CT_UP.CSMCS_L3_EN)
    rwAICS_PRV.CSMCS_LABEL_EN.bits.CSMCS_L3_EN = 1;
  else
    rwAICS_PRV.CSMCS_LABEL_EN.bits.CSMCS_L3_EN = 0;

  rwAICS_PRV.CSMCS_MODE_SET.bits.CSMCS_MODE = DB_CSMCS.CSMCS_MODE;
  rwAICS_PRV.CSMCS_MODE_SET.bits.CSMCS_MODE_SETTING =
    DB_CSMCS.CSMCS_MODE_SETTING;
  rwAICS_PRV.CSMCS_MODE_SET.bits.CSMCS_LABEL3 = DB_CSMCS.CSMCS_LABEL3;
  rwAICS_PRV.CSMCS_MODE_SET.bits.CSMCS_LABEL2 = DB_CSMCS.CSMCS_LABEL2;
  rwAICS_PRV.CSMCS_MODE_SET.bits.CSMCS_LABEL1 = DB_CSMCS.CSMCS_LABEL1;

  /*
   * Assign CSMCS HW registers from rwAICS_PRV
   */
  wAICS_TBL.CSMCS_LABEL_EN.val = rwAICS_PRV.CSMCS_LABEL_EN.val;
  wAICS_TBL.CSMCS_L1_Y_TH.val = rwAICS_PRV.CSMCS_L1_Y_TH.val;
  wAICS_TBL.CSMCS_L1_U_TH.val = rwAICS_PRV.CSMCS_L1_U_TH.val;
  wAICS_TBL.CSMCS_L1_V_TH.val = rwAICS_PRV.CSMCS_L1_V_TH.val;
  wAICS_TBL.CSMCS_L2_Y_TH.val = rwAICS_PRV.CSMCS_L2_Y_TH.val;
  wAICS_TBL.CSMCS_L2_U_TH.val = rwAICS_PRV.CSMCS_L2_U_TH.val;
  wAICS_TBL.CSMCS_L2_V_TH.val = rwAICS_PRV.CSMCS_L2_V_TH.val;
  wAICS_TBL.CSMCS_L3_Y_TH.val = rwAICS_PRV.CSMCS_L3_Y_TH.val;
  wAICS_TBL.CSMCS_L3_U_TH.val = rwAICS_PRV.CSMCS_L3_U_TH.val;
  wAICS_TBL.CSMCS_L3_V_TH.val = rwAICS_PRV.CSMCS_L3_V_TH.val;
  wAICS_TBL.CSMCS_FACE_INFO_1.val = rwAICS_PRV.CSMCS_FACE_INFO_1.val;
  wAICS_TBL.CSMCS_FACE_INFO_2.val = rwAICS_PRV.CSMCS_FACE_INFO_2.val;
  wAICS_TBL.CSMCS_MODE_SET.val = rwAICS_PRV.CSMCS_MODE_SET.val;

  // Print log to check drv registers has been written
  AICS_LOG_IF(AICSdebug,
                 "[%s()] RD check CSMCS final driver registers log\n"
                 "CSMCS_L1_EN = %d\nCSMCS_L2_EN = %d\nCSMCS_L3_EN = %d\n"
                 "CSMCS_L1_Y/U/V_LO = %d, %d, %d\n"
                 "CSMCS_L1_Y/U/V_UP = %d, %d, %d\n"
                 "CSMCS_L2_Y/U/V_LO = %d, %d, %d\n"
                 "CSMCS_L2_Y/U/V_UP = %d, %d, %d\n"
                 "CSMCS_L3_Y/U/V_LO = %d, %d, %d\n"
                 "CSMCS_L3_Y/U/V_UP = %d, %d, %d\n"
                 "CSMCS_FACE_X0/Y0/X1/Y1 = %d, %d, %d, %d\n"
                 "CSMCS_MODE/MODE_SETTING = %d, %d\n"
                 "CSMCS_LABEL1/LABEL2/LABEL3 = %d, %d, %d\n",
                 __FUNCTION__, wAICS_TBL.CSMCS_LABEL_EN.bits.CSMCS_L1_EN,
                 wAICS_TBL.CSMCS_LABEL_EN.bits.CSMCS_L2_EN,
                 wAICS_TBL.CSMCS_LABEL_EN.bits.CSMCS_L3_EN,
                 wAICS_TBL.CSMCS_L1_Y_TH.bits.CSMCS_L1_Y_LO,
                 wAICS_TBL.CSMCS_L1_U_TH.bits.CSMCS_L1_U_LO,
                 wAICS_TBL.CSMCS_L1_V_TH.bits.CSMCS_L1_V_LO,
                 wAICS_TBL.CSMCS_L1_Y_TH.bits.CSMCS_L1_Y_UP,
                 wAICS_TBL.CSMCS_L1_U_TH.bits.CSMCS_L1_U_UP,
                 wAICS_TBL.CSMCS_L1_V_TH.bits.CSMCS_L1_V_UP,
                 wAICS_TBL.CSMCS_L2_Y_TH.bits.CSMCS_L2_Y_LO,
                 wAICS_TBL.CSMCS_L2_U_TH.bits.CSMCS_L2_U_LO,
                 wAICS_TBL.CSMCS_L2_V_TH.bits.CSMCS_L2_V_LO,
                 wAICS_TBL.CSMCS_L2_Y_TH.bits.CSMCS_L2_Y_UP,
                 wAICS_TBL.CSMCS_L2_U_TH.bits.CSMCS_L2_U_UP,
                 wAICS_TBL.CSMCS_L2_V_TH.bits.CSMCS_L2_V_UP,
                 wAICS_TBL.CSMCS_L3_Y_TH.bits.CSMCS_L3_Y_LO,
                 wAICS_TBL.CSMCS_L3_U_TH.bits.CSMCS_L3_U_LO,
                 wAICS_TBL.CSMCS_L3_V_TH.bits.CSMCS_L3_V_LO,
                 wAICS_TBL.CSMCS_L3_Y_TH.bits.CSMCS_L3_Y_UP,
                 wAICS_TBL.CSMCS_L3_U_TH.bits.CSMCS_L3_U_UP,
                 wAICS_TBL.CSMCS_L3_V_TH.bits.CSMCS_L3_V_UP,
                 wAICS_TBL.CSMCS_FACE_INFO_1.bits.CSMCS_FACE_X0,
                 wAICS_TBL.CSMCS_FACE_INFO_1.bits.CSMCS_FACE_Y0,
                 wAICS_TBL.CSMCS_FACE_INFO_2.bits.CSMCS_FACE_X1,
                 wAICS_TBL.CSMCS_FACE_INFO_2.bits.CSMCS_FACE_Y1,
                 wAICS_TBL.CSMCS_MODE_SET.bits.CSMCS_MODE,
                 wAICS_TBL.CSMCS_MODE_SET.bits.CSMCS_MODE_SETTING,
                 wAICS_TBL.CSMCS_MODE_SET.bits.CSMCS_LABEL1,
                 wAICS_TBL.CSMCS_MODE_SET.bits.CSMCS_LABEL2,
                 wAICS_TBL.CSMCS_MODE_SET.bits.CSMCS_LABEL3);

  /*
   * Set some registers to new status
   */
  is_first_time = false;  // Clear initialize flag

  /*
   * Set sw_tag value
   */
  if (wEXIF_INFO) {
    AICS_LOG_IF(AICSdebug, "[%s()] Exif_info = True\n", __FUNCTION__);
    // frame ID
    wEXIF_INFO->SW_AICS_FRAME_ID = rAICS_INFO.FRAME_ID;
    // DB index of UPPER_LV_UPPER_CT
    wEXIF_INFO->SW_AICS_UPPER_LV_UPPER_CT_DB_IDX =
      rAICS_DB_INDEX.INDEX_FWAICS_LV_UP_CT_UP;
    // DB index of LOWER_LV_UPPER_CT
    wEXIF_INFO->SW_AICS_LOWER_LV_UPPER_CT_DB_IDX =
      rAICS_DB_INDEX.INDEX_FWAICS_LV_LO_CT_UP;
    // DB index of UPPER_LV_LOWER_CT
    wEXIF_INFO->SW_AICS_UPPER_LV_LOWER_CT_DB_IDX =
      rAICS_DB_INDEX.INDEX_FWAICS_LV_UP_CT_LO;
    // DB index of LOWER_LV_LOWER_CT
    wEXIF_INFO->SW_AICS_LOWER_LV_LOWER_CT_DB_IDX =
      rAICS_DB_INDEX.INDEX_FWAICS_LV_LO_CT_LO;
    // DB index of AICS_PARAM
    wEXIF_INFO->SW_AICS_PARAM_DB_IDX = rAICS_DB_INDEX.INDEX_AICS_PARAM;
    // fw_aics algo version
    wEXIF_INFO->SW_AICS_ALGO_VER = fw_aics_ver;
    // aicsmap algo version
    wEXIF_INFO->SW_AICS_AICSMAP_ALGO_VER = AICS_GENMAP_PARAM.aicsmap_algo_ver;
    // True if is capture
    wEXIF_INFO->SW_AICS_IS_CAPTURE = is_capture;
    // True if is simple capture
    wEXIF_INFO->SW_AICS_IS_SIMPLE_CAPTURE = is_simple_capture;
    wEXIF_INFO->SW_AICS_UP_CT = upper_ct;      // Upper CT
    wEXIF_INFO->SW_AICS_LOW_CT = lower_ct;     // Lower CT
    wEXIF_INFO->SW_AICS_UP_LV = upper_lv;      // Upper LV
    wEXIF_INFO->SW_AICS_LOW_LV = lower_lv;     // Lower LV
    // a_rAWBOutput.rAWBInfo.i4CCT (No Pref CT)
    wEXIF_INFO->SW_AICS_NO_PREF_CCT = rAICS_INFO.NoPrefCCT;
    // i4RealLightValue_x10 (LV is signed)
    wEXIF_INFO->SW_AICS_REAL_LV = rAICS_INFO.RealLV;
    // DB AICS_PARAM version
    wEXIF_INFO->SW_AICS_DB_VER = DB_AICS_PARAM.AICS_PARAM_VER;
    // FD_REFINE_RATIO_W
    wEXIF_INFO->SW_AICS_FD_REFINE_RATIO_W =
      DB_AICS_PARAM.AICS_FD_REFINE_RATIO_W;
    // FD_REFINE_RATIO_H
    wEXIF_INFO->SW_AICS_FD_REFINE_RATIO_H =
      DB_AICS_PARAM.AICS_FD_REFINE_RATIO_H;
    // IIR LUM SPD
    wEXIF_INFO->SW_AICS_Y_SPD = DB_AICS_PARAM.AICS_PARAM_Y_SPD;
    // IIR HUE, SAT SPD
    wEXIF_INFO->SW_AICS_UV_SPD = DB_AICS_PARAM.AICS_PARAM_UV_SPD;
    // fd detect x0
    wEXIF_INFO->SW_AICS_INPUT_FACE_X0 = AICS_FDREFINE_PARAM.fd_info_x0;
    // fd detect y0
    wEXIF_INFO->SW_AICS_INPUT_FACE_Y0 = AICS_FDREFINE_PARAM.fd_info_y0;
    // fd detect x1
    wEXIF_INFO->SW_AICS_INPUT_FACE_X1 = AICS_FDREFINE_PARAM.fd_info_x1;
    // fd detect y1
    wEXIF_INFO->SW_AICS_INPUT_FACE_Y1 = AICS_FDREFINE_PARAM.fd_info_y1;
    // AI_ASSISTED_COLOR_FLAG
    wEXIF_INFO->SW_AICS_INPUT_AI_ASSISTED_COLOR_FLAG = ai_assisted_color_flag;
    // AISEG_FLAG
    wEXIF_INFO->SW_AICS_INPUT_AISEG_FLAG = rAISEG_INFO.AISEG_FLAG;
    // AISEG_FRAME_ID
    wEXIF_INFO->SW_AICS_INPUT_AISEG_FRAME_ID = AICS_GENMAP_PARAM.aiseg_frame_id;
    wEXIF_INFO->SW_AICS_RSV0 = 0;
    wEXIF_INFO->SW_AICS_RSV1 = 0;
    wEXIF_INFO->SW_AICS_RSV2 = 0;
    wEXIF_INFO->SW_AICS_RSV3 = 0;
    // PARAM_RSV_0 save rrz_in_w
    wEXIF_INFO->SW_AICS_PARAM_RSV_0 = rrz_in_w;
    // PARAM_RSV_1 save rrz_in_h
    wEXIF_INFO->SW_AICS_PARAM_RSV_1 = rrz_in_h;
    // bFilterEn / LV_L / sky_L / plant_L / person_L: 0xC096A000
    wEXIF_INFO->SW_AICS_PARAM_RSV_2 = DB_AICS_PARAM.AICS_PARAM_RSV_2;
    //                 LV_H / sky_H / plant_H / person_H: 0x4096A000
    wEXIF_INFO->SW_AICS_PARAM_RSV_3 = DB_AICS_PARAM.AICS_PARAM_RSV_3;

    // Print log to check sw tag has been written
    AICS_LOG_IF(AICSdebug, "[%s()] RD check Exif_info has been written\n"
                                 "SW_AICS_IS_CAPTURE = %d\n"
                                 "UP_CT, LOW_CT = %d, %d\n"
                                 "UP_LV, LOW_LV = %d, %d\n",
                 __FUNCTION__,
                 wEXIF_INFO->SW_AICS_IS_CAPTURE,
                 wEXIF_INFO->SW_AICS_UP_CT,
                 wEXIF_INFO->SW_AICS_LOW_CT,
                 wEXIF_INFO->SW_AICS_UP_LV,
                 wEXIF_INFO->SW_AICS_LOW_LV);
  }
  AICS_LOG_IF(AICSdebug, "[%s()] FW_AICS_CALCULATE End!\n", __FUNCTION__);
}
