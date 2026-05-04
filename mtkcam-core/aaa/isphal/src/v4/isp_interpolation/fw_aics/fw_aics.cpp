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

#include <arm_neon.h>
#include <aaa_log.h>
#include <aaa_types.h>
#include <aaahal/source/Hal3A/utils/property_utils.h>
#include <isphalimp/utils/Properties.h>     // mtk::isphal::GET_PROP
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
#include <MTKvAicsmap.h>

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
  int32_t fd_mode;              // FD Mode
  VAICS_FD_INFO *fd_info;   // FD Info
  int32_t count;                // Count for FD ID
  bool is_capture;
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
  uint32_t map_size;            // map size (H*W*Num)
  uint8_t* bufAddr;             // buf pointer
  int32_t aicsmap_algo_ver;     // aicsmap algo version
  MBOOL l1_conf_en;           // L1 Confidence remap mode en
  MBOOL l2_conf_en;           // L2 Confidence remap mode en
  MBOOL l3_conf_en;           // L3 Confidence remap mode en
  uint32_t l1_conf_thr_l;     // L1 Confidence remap thr lo
  uint32_t l1_conf_thr_h;     // L1 Confidence remap thr hi
  uint32_t l2_conf_thr_l;     // L2 Confidence remap thr lo
  uint32_t l2_conf_thr_h;     // L2 Confidence remap thr hi
  uint32_t l3_conf_thr_l;     // L3 Confidence remap thr lo
  uint32_t l3_conf_thr_h;     // L3 Confidence remap thr hi
} ISP_GENMAP_AICS_PARAM_T;      // GENMAP_AICS_PARAM struct

typedef struct {
  uint32_t aiseg_size_w;             // AI segmentation map size width
  uint32_t aiseg_size_h;             // AI segmentation map size height
  bool aiseg_flag;              // True if AI seg map can be trust
  uint8_t* aiseg_map;                 // AI segmentation map
  uint8_t* aicfd_map;                 // AI segmentation confidence map
  VAICS_OBJ_WEI_INFO* wei_info;  // AICS weighting and confidence info
  int curr_lv;                        // Current LV
  uint8_t label0_tag;                 // label1 tag
  uint8_t label1_tag;                 // label1 tag
  uint8_t label2_tag;                 // label2 tag
  uint8_t label3_tag;                 // label3 tag
  int32_t sky_conf_thr_l;             // Confidence In Low thr
  int32_t sky_conf_thr_h;             // Confidence In High thr
  int32_t plant_conf_thr_l;           // Confidence In Low thr
  int32_t plant_conf_thr_h;           // Confidence In High thr
  int32_t person_conf_thr_l;          // Confidence In Low thr
  int32_t person_conf_thr_h;          // Confidence In High thr
  int32_t sky_conf_remap_l;           // Confidence Out Low thr
  int32_t sky_conf_remap_h;           // Confidence Out High thr
  int32_t plant_conf_remap_l;         // Confidence Out Low thr
  int32_t plant_conf_remap_h;         // Confidence Out High thr
  int32_t person_conf_remap_l;        // Confidence Out Low thr
  int32_t person_conf_remap_h;        // Confidence Out High thr
  int32_t sky_count_thr_l;            // Count Ratio Low thr
  int32_t sky_count_thr_m;            // Count Ratio Middle thr
  int32_t sky_count_thr_h;            // Count Ratio High thr
  int32_t plant_count_thr_l;          // Count Ratio Low thr
  int32_t plant_count_thr_m;          // Count Ratio Middle thr
  int32_t plant_count_thr_h;          // Count Ratio High thr
  int32_t person_count_thr_l;         // Count Ratio Low thr
  int32_t person_count_thr_m;         // Count Ratio Middle thr
  int32_t person_count_thr_h;         // Count Ratio High thr
  int32_t sky_count_weight_thr;       // Count Weight Low Thr
  int32_t plant_count_weight_thr;     // Count Weight Low Thr
  int32_t person_count_weight_thr;    // Count Weight Low Thr
  int32_t lv_thr_l;                   // LV low thr
  int32_t lv_thr_h;                   // LV high thr
  int32_t bld_rto_l;                  // Blending Ratio of frame N-2
  int32_t bld_rto_m;                  // Blending Ratio of frame N-1
  int32_t bld_rto_h;                  // Blending Ratio of frame N
  int32_t temp_conf;                  // Temporal Confidence Thr
} ISP_VAICS_CALC_WEIGHT_INFO;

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
    return (delta > 0) ? (cur - step) : (cur + step);
  } else {
    return tar;
  }
}

/*
 * Clamp
 */
int32_t clamp(int32_t const x, int32_t const a, int32_t const b) {
    int32_t max = (a > b) ? (a) : (b);
    int32_t min = (a > b) ? (b) : (a);

    return (((x) > (max)) ? (max) : (((x) < (min)) ? (min) : (x)));
}

/*
 * Divide
 */
int32_t div_round(int32_t const x, int32_t const y) {
    return ((y == 0) ? (0) : (((x < 0) ^ (y < 0)) ?
      ((x - (y / 2)) / y) : ((x + (y / 2)) / y)));
}

/*
 * Interpolation
 */
int32_t interpolate(int32_t const x, int32_t const x0, int32_t const x1,
                    int32_t const y0, int32_t const y1) {
    int32_t final_y;
    int32_t curr_x = clamp(x, x0, x1);

    if ((x0 == x1) || (y0 == y1) || (curr_x == x0)) {
        final_y = y0;
    } else if (curr_x == x1) {
        final_y = y1;
    } else {
        final_y = y0 + div_round((curr_x - x0) * (y1 - y0), (x1 - x0));
    }

    return final_y;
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
  intercsmcsDebug = mtk::isphal::GET_PROP("vendor.debug.fwaics.intercsmcs", 0);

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
  bool is_capture = AICS_FDREFINE_PARAM.is_capture;
  VAICS_FD_INFO *FdInfo = AICS_FDREFINE_PARAM.fd_info;

  int32_t fd_center_x = (fd_info_x0 + fd_info_x1) / 2;
  int32_t fd_center_y = (fd_info_y0 + fd_info_y1) / 2;
  double fd_refine_real_ratio_w = static_cast<double>(fd_refine_ratio_w) / 128;
  double fd_refine_real_ratio_h = static_cast<double>(fd_refine_ratio_h) / 128;
  int32_t fd_refine_half_w = fd_refine_real_ratio_w *
                              (fd_info_x1 - fd_info_x0) / 2;
  int32_t fd_refine_half_h = fd_refine_real_ratio_h *
                              (fd_info_y1 - fd_info_y0) / 2;
  FdInfo->FD_W = fd_refine_half_w * 2;
  FdInfo->FD_H = fd_refine_half_h * 2;
  rwAICS_PRV.CSMCS_FACE_INFO_1.bits.CSMCS_FACE_X0 =
      CLIP((fd_center_x - fd_refine_half_w), 0 , rrz_in_w);
  rwAICS_PRV.CSMCS_FACE_INFO_1.bits.CSMCS_FACE_Y0 =
      CLIP((fd_center_y - fd_refine_half_h), 0 , rrz_in_h);
  rwAICS_PRV.CSMCS_FACE_INFO_2.bits.CSMCS_FACE_X1 =
      CLIP((fd_center_x + fd_refine_half_w), 0 , rrz_in_w);
  rwAICS_PRV.CSMCS_FACE_INFO_2.bits.CSMCS_FACE_Y1 =
      CLIP((fd_center_y + fd_refine_half_h), 0 , rrz_in_h);

  // Set FD window XY coordinate to Image size when no FD window
  /*if (!is_capture) {
    if ((rwAICS_PRV.CSMCS_FACE_INFO_1.bits.CSMCS_FACE_X0 == 0) &&
        (rwAICS_PRV.CSMCS_FACE_INFO_1.bits.CSMCS_FACE_Y0 == 0) &&
        (rwAICS_PRV.CSMCS_FACE_INFO_2.bits.CSMCS_FACE_X1 == 0) &&
        (rwAICS_PRV.CSMCS_FACE_INFO_2.bits.CSMCS_FACE_Y1 == 0)) {
      rwAICS_PRV.CSMCS_FACE_INFO_1.bits.CSMCS_FACE_X0 = 0;
      rwAICS_PRV.CSMCS_FACE_INFO_1.bits.CSMCS_FACE_Y0 = 0;
      rwAICS_PRV.CSMCS_FACE_INFO_2.bits.CSMCS_FACE_X1 = rrz_in_w - 1;
      rwAICS_PRV.CSMCS_FACE_INFO_2.bits.CSMCS_FACE_Y1 = rrz_in_h - 1;
    }
  }*/

  AICS_LOG_IF(AICSdebug, "[%s()] Do FD refine, fd_info_x0/y0 = (%d, %d), "
                     "fd_info_x1/y1 = (%d, %d), "
                     "fd_refine_ratio_w/h = (%d, %d), rrz_in_w/h = (%d, %d), "
                     "CSMCS_FACE_X0/Y0 = (%d, %d), "
                     "CSMCS_FACE_X1/Y1 = (%d, %d)\n",
                __FUNCTION__, fd_info_x0, fd_info_y0, fd_info_x1, fd_info_y1,
                fd_refine_ratio_w, fd_refine_ratio_h, rrz_in_w, rrz_in_h,
                rwAICS_PRV.CSMCS_FACE_INFO_1.bits.CSMCS_FACE_X0,
                rwAICS_PRV.CSMCS_FACE_INFO_1.bits.CSMCS_FACE_Y0,
                rwAICS_PRV.CSMCS_FACE_INFO_2.bits.CSMCS_FACE_X1,
                rwAICS_PRV.CSMCS_FACE_INFO_2.bits.CSMCS_FACE_Y1);
}

/*
 * This function is to do value re-mapping
 */
void Remap(int32_t in, int32_t* out, int32_t in_thr_l,
                   int32_t in_thr_h, int32_t out_thr_l, int32_t out_thr_h) {
  if (in <= in_thr_l) {
    *out = interpolate(in, 0, in_thr_l, 0, out_thr_l);
  } else if ((in > in_thr_l) && (in <= in_thr_h)) {
    *out = interpolate(in, in_thr_l, in_thr_h,
                          out_thr_l, out_thr_h);
  } else {
    *out = out_thr_h;
  }
}

/*
 * This function is to do value re-mapping
 */
void CalcWeight(int32_t in, int32_t* out,
                   int32_t in_thr_l, int32_t in_thr_m, int32_t in_thr_h,
                   int32_t out_thr_l, int32_t out_thr_m, int32_t out_thr_h) {
  if (in <= in_thr_l) {
    *out = interpolate(in, 0, in_thr_l,
                              0, out_thr_l);
  } else if ((in > in_thr_l) && (in <= in_thr_m)) {
    *out = interpolate(in, in_thr_l, in_thr_m,
                            out_thr_l, out_thr_m);
  } else if ((in > in_thr_m) && (in <= in_thr_h)) {
    *out = interpolate(in, in_thr_m, in_thr_h,
                        out_thr_m, out_thr_h);
  } else {
    *out = out_thr_h;
  }
}


/*
 * This function is to calculate weighting of each label for ai color
 */
void CalcAIColorWeight(ISP_VAICS_CALC_WEIGHT_INFO* VAICS_WEIGHT_INFO,
                                AICS_EXIF_INFO* pEXIF_INFO) {
  // Runtime info
  int buf_size = VAICS_WEIGHT_INFO->aiseg_size_w *\
                    VAICS_WEIGHT_INFO->aiseg_size_h;
  uint8_t *plabel_map = VAICS_WEIGHT_INFO->aiseg_map;
  uint8_t *pconf_map = VAICS_WEIGHT_INFO->aicfd_map;
  VAICS_OBJ_WEI_INFO* wei_info = VAICS_WEIGHT_INFO->wei_info;
  wei_info->WEI_OBJ_SKY[0] = wei_info->WEI_OBJ_SKY[1];
  wei_info->WEI_OBJ_SKY[1] = wei_info->WEI_OBJ_SKY[2];
  wei_info->WEI_OBJ_SKY[2] = 0;

  wei_info->WEI_OBJ_PLANT[0] = wei_info->WEI_OBJ_PLANT[1];
  wei_info->WEI_OBJ_PLANT[1] = wei_info->WEI_OBJ_PLANT[2];
  wei_info->WEI_OBJ_PLANT[2] = 0;

  wei_info->WEI_OBJ_PERSON[0] = wei_info->WEI_OBJ_PERSON[1];
  wei_info->WEI_OBJ_PERSON[1] = wei_info->WEI_OBJ_PERSON[2];
  wei_info->WEI_OBJ_PERSON[2] = 0;

  uint8_t label_bg = VAICS_WEIGHT_INFO->label0_tag;
  uint8_t label_sky = VAICS_WEIGHT_INFO->label3_tag;
  uint8_t label_plant = VAICS_WEIGHT_INFO->label2_tag;
  uint8_t label_person = VAICS_WEIGHT_INFO->label1_tag;

  // Threshold
  int32_t sky_conf_thr_l = VAICS_WEIGHT_INFO->sky_conf_thr_l;
  int32_t sky_conf_thr_h = VAICS_WEIGHT_INFO->sky_conf_thr_h;
  int32_t plant_conf_thr_l = VAICS_WEIGHT_INFO->plant_conf_thr_l;
  int32_t plant_conf_thr_h = VAICS_WEIGHT_INFO->plant_conf_thr_h;
  int32_t person_conf_thr_l = VAICS_WEIGHT_INFO->person_conf_thr_l;
  int32_t person_conf_thr_h = VAICS_WEIGHT_INFO->person_conf_thr_h;

  int32_t sky_conf_remap_l = VAICS_WEIGHT_INFO->sky_conf_remap_l;
  int32_t sky_conf_remap_h = VAICS_WEIGHT_INFO->sky_conf_remap_h;
  int32_t plant_conf_remap_l = VAICS_WEIGHT_INFO->plant_conf_remap_l;
  int32_t plant_conf_remap_h = VAICS_WEIGHT_INFO->plant_conf_remap_h;
  int32_t person_conf_remap_l = VAICS_WEIGHT_INFO->person_conf_remap_l;
  int32_t person_conf_remap_h = VAICS_WEIGHT_INFO->person_conf_remap_h;

  int32_t sky_count_thr_l = VAICS_WEIGHT_INFO->sky_count_thr_l;
  int32_t sky_count_thr_m = VAICS_WEIGHT_INFO->sky_count_thr_m;
  int32_t sky_count_thr_h = VAICS_WEIGHT_INFO->sky_count_thr_h;
  int32_t plant_count_thr_l = VAICS_WEIGHT_INFO->plant_count_thr_l;
  int32_t plant_count_thr_m = VAICS_WEIGHT_INFO->plant_count_thr_m;
  int32_t plant_count_thr_h = VAICS_WEIGHT_INFO->plant_count_thr_h;
  int32_t person_count_thr_l = VAICS_WEIGHT_INFO->person_count_thr_l;
  int32_t person_count_thr_m = VAICS_WEIGHT_INFO->person_count_thr_m;
  int32_t person_count_thr_h = VAICS_WEIGHT_INFO->person_count_thr_h;

  int32_t sky_count_weight_thr = VAICS_WEIGHT_INFO->sky_count_weight_thr;
  int32_t plant_count_weight_thr = VAICS_WEIGHT_INFO->plant_count_weight_thr;
  int32_t person_count_weight_thr = VAICS_WEIGHT_INFO->person_count_weight_thr;

  int32_t lv_thr_l = VAICS_WEIGHT_INFO->lv_thr_l;
  int32_t lv_thr_h = VAICS_WEIGHT_INFO->lv_thr_h;

  int32_t bld_rto_l = VAICS_WEIGHT_INFO->bld_rto_l;
  int32_t bld_rto_m = VAICS_WEIGHT_INFO->bld_rto_m;
  int32_t bld_rto_h = VAICS_WEIGHT_INFO->bld_rto_h;
  int32_t bld_rto_sum = bld_rto_l + bld_rto_m + bld_rto_h;
  int32_t temp_conf = VAICS_WEIGHT_INFO->temp_conf;

  // Calculation
  int32_t global_conf_sky = 0;      // Confidence of Sky
  int32_t global_conf_plant = 0;    // Confidence of Plant
  int32_t global_conf_person = 0;   // Confidence of Person
  // int32_t global_conf[4] = {0};     // For Version 1
  // int32_t label_count[4] = {0};     // For Version 1
  int32_t global_conf_neon[4] = {0};   // For Version 2 Neon
  int32_t label_count_neon[4] = {0};   // For Version 2 Neon
  MRESULT result;                      // For Version 3 libcamalgo.vaics
  // VAICSMAP_GET_BUFFER_SIZE_OUT_STRUCT sGetBufSizeOUT;   // For Version 3

  int32_t conf_weight_sky = 0;     // Confidence Weight of Sky after re-map
  int32_t conf_weight_plant = 0;   // Confidence Weight of Plant after re-map
  int32_t conf_weight_person = 0;  // Confidence Weight of Person after re-map

  int32_t cnt_rto_sky = 0;            // Count Ratio of Sky
  int32_t cnt_rto_plant = 0;          // Count Ratio of Plant
  int32_t cnt_rto_person = 0;         // Count Ratio of Person

  int32_t weight_cnt_sky = 0;         // Weight by Count
  int32_t weight_cnt_plant = 0;
  int32_t weight_cnt_person = 0;
  int32_t weight_lv_sky = 0;          // Weight by LV
  int32_t weight_lv_plant = 0;
  int32_t weight_lv_person = 0;
  int32_t weight_bld_sky = 0;         // Weight by Blending Frame N-1 & N-2
  int32_t weight_bld_plant = 0;
  int32_t weight_bld_person = 0;
  int32_t weight_temp_sky = 0;        // Weight by Temporal Confidence
  int32_t weight_temp_plant = 0;
  int32_t weight_temp_person = 0;
  int32_t *temporal_conf_sky = &wei_info->CONF_OBJ_SKY;
  int32_t *temporal_conf_plant = &wei_info->CONF_OBJ_PLANT;
  int32_t *temporal_conf_person = &wei_info->CONF_OBJ_PERSON;

  if (pEXIF_INFO) {
    pEXIF_INFO->SW_VAICS_FINAL_TEMP_CONF =
      (*temporal_conf_person << 16) +
      (*temporal_conf_plant << 8) +
      *temporal_conf_sky;
  }

  if ((VAICS_WEIGHT_INFO->aiseg_flag == true) &&
  (VAICS_WEIGHT_INFO->aiseg_map != nullptr)) {
    // 1. Calculate Global Confidence & Count
    // 1.1 Version_1
    /*for (int i = 0; i < buf_size; i += 4) {
      label_count[plabel_map[i]]++;
      label_count[plabel_map[i + 1]]++;
      label_count[plabel_map[i + 2]]++;
      label_count[plabel_map[i + 3]]++;
      global_conf[plabel_map[i]]+= pconf_map[i];
      global_conf[plabel_map[i + 1]]+= pconf_map[i + 1];
      global_conf[plabel_map[i + 2]]+= pconf_map[i + 2];
      global_conf[plabel_map[i + 3]]+= pconf_map[i + 3];
    }*/

    // 1.2 Version_2 Neon
    /*uint16x8_t v16x8sum_count_bg = vmovq_n_u16(0);
    uint16x8_t v16x8sum_count_sky = vmovq_n_u16(0);
    uint16x8_t v16x8sum_count_plant = vmovq_n_u16(0);
    uint16x8_t v16x8sum_count_person = vmovq_n_u16(0);

    uint32x4_t v32x4sum_conf_bg = vmovq_n_u32(0);
    uint32x4_t v32x4sum_conf_sky = vmovq_n_u32(0);
    uint32x4_t v32x4sum_conf_plant = vmovq_n_u32(0);
    uint32x4_t v32x4sum_conf_person = vmovq_n_u32(0);

    unsigned char *plabel_map_ptr = plabel_map;
    unsigned char *pconf_map_ptr = pconf_map;
    int map_idx = 0;

    for (int i = 0; i < (buf_size / 128); i++) {
      uint16x8_t v16x8sum_conf_bg = vmovq_n_u16(0);
      uint16x8_t v16x8sum_conf_sky = vmovq_n_u16(0);
      uint16x8_t v16x8sum_conf_plant = vmovq_n_u16(0);
      uint16x8_t v16x8sum_conf_person = vmovq_n_u16(0);

      for (int j = 0; j < 128; j += 16) {
        uint8x16_t v8x16map = vld1q_u8(plabel_map_ptr);
        uint8x16_t v8x16one = vdupq_n_u8(1);

        uint8x16_t mask_label_bg =
          vceqq_u8(v8x16map, vmovq_n_u8((unsigned char)label_bg));
        uint8x16_t mask_label_bg_bin = vandq_u8(mask_label_bg, v8x16one);
        uint16x8_t sum_pair_label_bg = vpaddlq_u8(mask_label_bg_bin);
        v16x8sum_count_bg =
          vaddq_u16(v16x8sum_count_bg, sum_pair_label_bg);

        uint8x16_t mask_label_sky =
          vceqq_u8(v8x16map, vmovq_n_u8((unsigned char)label_sky));
        uint8x16_t mask_label_sky_bin = vandq_u8(mask_label_sky, v8x16one);
        uint16x8_t sum_pair_label_sky = vpaddlq_u8(mask_label_sky_bin);
        v16x8sum_count_sky =
          vaddq_u16(v16x8sum_count_sky, sum_pair_label_sky);

        uint8x16_t mask_label_plant =
          vceqq_u8(v8x16map, vmovq_n_u8((unsigned char)label_plant));
        uint8x16_t mask_label_plant_bin =
          vandq_u8(mask_label_plant, v8x16one);
        uint16x8_t sum_pair_label_plant = vpaddlq_u8(mask_label_plant_bin);
        v16x8sum_count_plant =
          vaddq_u16(v16x8sum_count_plant, sum_pair_label_plant);

        uint8x16_t mask_label_person =
          vceqq_u8(v8x16map, vmovq_n_u8((unsigned char)label_person));
        uint8x16_t mask_label_person_bin =
          vandq_u8(mask_label_person, v8x16one);
        uint16x8_t sum_pair_label_person = vpaddlq_u8(mask_label_person_bin);
        v16x8sum_count_person =
          vaddq_u16(v16x8sum_count_person, sum_pair_label_person);

        uint8x16_t v8x16conf = vld1q_u8(pconf_map_ptr);

        uint8x16_t mask_conf_bg = vandq_u8(mask_label_bg, v8x16conf);
        uint16x8_t sum_pair_conf_bg = vpaddlq_u8(mask_conf_bg);
        v16x8sum_conf_bg = vaddq_u16(v16x8sum_conf_bg, sum_pair_conf_bg);

        uint8x16_t mask_conf_sky = vandq_u8(mask_label_sky, v8x16conf);
        uint16x8_t sum_pair_conf_sky = vpaddlq_u8(mask_conf_sky);
        v16x8sum_conf_sky = vaddq_u16(v16x8sum_conf_sky, sum_pair_conf_sky);

        uint8x16_t mask_conf_plant = vandq_u8(mask_label_plant, v8x16conf);
        uint16x8_t sum_pair_conf_plant = vpaddlq_u8(mask_conf_plant);
        v16x8sum_conf_plant =
          vaddq_u16(v16x8sum_conf_plant, sum_pair_conf_plant);

        uint8x16_t mask_conf_person = vandq_u8(mask_label_person, v8x16conf);
        uint16x8_t sum_pair_conf_person = vpaddlq_u8(mask_conf_person);
        v16x8sum_conf_person =
          vaddq_u16(v16x8sum_conf_person, sum_pair_conf_person);

        plabel_map_ptr += 16;
        pconf_map_ptr += 16;
        map_idx += 16;
      }
      v32x4sum_conf_bg = vpadalq_u16(v32x4sum_conf_bg, v16x8sum_conf_bg);
      v32x4sum_conf_sky = vpadalq_u16(v32x4sum_conf_sky, v16x8sum_conf_sky);
      v32x4sum_conf_plant =
        vpadalq_u16(v32x4sum_conf_plant, v16x8sum_conf_plant);
      v32x4sum_conf_person =
        vpadalq_u16(v32x4sum_conf_person, v16x8sum_conf_person);
    }

    uint16_t sum_count[8] = {0};
    for (int idx = 0; idx < 4; idx++) {
      if (idx == 1) {
        vst1q_u16(sum_count, v16x8sum_count_sky);
      } else if (idx == 2) {
        vst1q_u16(sum_count, v16x8sum_count_plant);
      } else if (idx == 3) {
        vst1q_u16(sum_count, v16x8sum_count_person);
      } else {
        vst1q_u16(sum_count, v16x8sum_count_bg);
      }

      // int label_count_neon[4] = {0};
      for (int i = 0; i < 8; i++) {
        label_count_neon[idx] += sum_count[i];
      }
      // printf("label_count_neon[%d], %d \n", idx, label_count_neon[idx]);
    }

    unsigned int *sum_conf = new unsigned int[4];
    for (int idx = 0; idx < 4; idx++) {
      if (idx == 1) {
        vst1q_u32(sum_conf, v32x4sum_conf_sky);
      } else if (idx == 2) {
        vst1q_u32(sum_conf, v32x4sum_conf_plant);
      } else if (idx == 3) {
        vst1q_u32(sum_conf, v32x4sum_conf_person);
      } else {
        vst1q_u32(sum_conf, v32x4sum_conf_bg);
      }

      // int global_conf_neon[4] = {0};
      for (int i = 0; i < 4; i++) {
        global_conf_neon[idx] += sum_conf[i];
      }
      // printf("global_conf_neon[%d], %d \n", idx, global_conf_neon[idx]);
    }
    delete [] sum_conf;

    for (int i = map_idx; i < buf_size; i++) {
      // label_count[plabel_map[i]]++;
      // global_conf[plabel_map[i]]+= pconf_map[i];
      label_count_neon[plabel_map[i]]++;
      global_conf_neon[plabel_map[i]]+= pconf_map[i];
    }*/

    // 1.3 Version_3 libcamalgo.vaics
    VAICSMAP_INIT_IN_STRUCT sInitIn;
    VAICSMAP_INIT_OUT_STRUCT sInitOut;
    // VAICSMAP_SET_PROC_INFO_STRUCT sSetProcInfo;
    VAICSMAP_PROC_IN_STRUCT sProcIn;
    VAICSMAP_PROC_OUT_STRUCT sProcOut;
    MTKvAicsmap* pvAicsmapDrv;

    // 1.3.1 createInstance
    pvAicsmapDrv = MTKvAicsmap::createInstance();
    if (pvAicsmapDrv == NULL) {
        AICS_LOG_IF(AICSdebug, " Error: VAICS createInstance() fail.\n");
    } else {
      // 1.3.2 Init
      sInitIn.aiseg_size_w = 128;     // Note: only support 128*128
      sInitIn.aiseg_size_h = 128;
      result = pvAicsmapDrv->Init(&sInitIn, &sInitOut);

      // 1.3.3 query buffer size      // Note: current size is 0
      // result = pvAicsmapDrv->FeatureCtrl
      //   (VAICSMAP_FEATURE_GET_BUFFER_SIZE, NULL, &sGetBufSizeOUT);

      // 1.3.4 set working buffer     // Note: current size is 0
      // sSetProcInfo.workbuf_size = 0;
      // sSetProcInfo.workbuf_addr = NULL;
      // result = pvAicsmapDrv->FeatureCtrl
      //   (VAICSMAP_FEATURE_SET_PROC_INFO, &sSetProcInfo, NULL);

      // 1.3.5 Main
      // 1.3.5.1 set tags and flags
      sProcIn.aiseg_flag = TRUE;
      sProcIn.label0_tag = 0;
      sProcIn.label1_tag = VAICS_WEIGHT_INFO->label1_tag;
      sProcIn.label2_tag = VAICS_WEIGHT_INFO->label2_tag;
      sProcIn.label3_tag = VAICS_WEIGHT_INFO->label3_tag;

      // 1.3.5.2 set input & output
      sProcIn.aiseg_map = VAICS_WEIGHT_INFO->aiseg_map;
      sProcIn.aicfd_map = VAICS_WEIGHT_INFO->aicfd_map;
      result = pvAicsmapDrv->Main(&sProcIn, &sProcOut);
      if (result != S_VAICS_OK) {
          AICS_LOG_IF(AICSdebug, " Error: VAICS Main() fail %d\n", result);
      } else {
          for (int i = 0; i < 4; i ++) {
              label_count_neon[i] = sProcOut.label_count_neon[i];
              global_conf_neon[i] = sProcOut.global_conf_neon[i];
          }
      }
      // 1.3.6 Destroy
      pvAicsmapDrv->destroyInstance();
    }

    // AICS_LOG_IF(AICSdebug, "[%s()] Sky/Plant/Person count(%d/%d/%d)\n",
    //   __FUNCTION__, label_count[1], label_count[2], label_count[3]);
    // AICS_LOG_IF(AICSdebug, "[%s()] Sky/Plant/Person count neon(%d/%d/%d)\n",
    //   __FUNCTION__, label_count_neon[1], label_count_neon[2],
    //   label_count_neon[3]);
    AICS_LOG_IF(AICSdebug, "[%s()] Sky/Plant/Person count vaics(%d/%d/%d)\n",
      __FUNCTION__, label_count_neon[1], label_count_neon[2],
      label_count_neon[3]);

    // AICS_LOG_IF(AICSdebug, "[%s()] Sky/Plant/Person conf(%d/%d/%d)\n",
    //   __FUNCTION__, global_conf[1], global_conf[2], global_conf[3]);
    // AICS_LOG_IF(AICSdebug, "[%s()] Sky/Plant/Person conf neon(%d/%d/%d)\n",
    //   __FUNCTION__, global_conf_neon[1], global_conf_neon[2],
    //   global_conf_neon[3]);
    AICS_LOG_IF(AICSdebug, "[%s()] Sky/Plant/Person conf vaics(%d/%d/%d)\n",
      __FUNCTION__, global_conf_neon[1], global_conf_neon[2],
      global_conf_neon[3]);

    global_conf_sky = (label_count_neon[label_sky] > 0) ?
      ((global_conf_neon[label_sky] + (label_count_neon[label_sky] >> 1))
      / label_count_neon[label_sky]) : 0;
    global_conf_plant = (label_count_neon[label_plant] > 0) ?
      ((global_conf_neon[label_plant] + (label_count_neon[label_plant] >> 1))
      / label_count_neon[label_plant]) : 0;
    global_conf_person = (label_count_neon[label_person] > 0) ?
      ((global_conf_neon[label_person] + (label_count_neon[label_person] >> 1))
      / label_count_neon[label_person]) : 0;

    AICS_LOG_IF(AICSdebug, "[%s()] Sky/Plant/Person conf(%d/%d/%d)\n",
      __FUNCTION__, global_conf_sky, global_conf_plant, global_conf_person);

    global_conf_sky = (global_conf_sky * 100 + 128) / 255;
    global_conf_plant = (global_conf_plant * 100 + 128) / 255;
    global_conf_person = (global_conf_person * 100 + 128) / 255;

    AICS_LOG_IF(AICSdebug, "[%s()] Sky/Plant/Person conf "
                              "normalize(%d/%d/%d)\n",
      __FUNCTION__, global_conf_sky, global_conf_plant, global_conf_person);

    // 2. Do Confidence re-mapping
    //    return Confidence Weight (conf_weight_xxx)
    Remap(global_conf_sky, &conf_weight_sky, sky_conf_thr_l,
            sky_conf_thr_h, sky_conf_remap_l, sky_conf_remap_h);
    Remap(global_conf_plant, &conf_weight_plant, plant_conf_thr_l,
            plant_conf_thr_h, plant_conf_remap_l, plant_conf_remap_h);
    Remap(global_conf_person, &conf_weight_person, person_conf_thr_l,
            person_conf_thr_h, person_conf_remap_l, person_conf_remap_h);

    AICS_LOG_IF(AICSdebug, "[%s()] Sky/Plant/Person conf remap(%d/%d/%d)\n",
      __FUNCTION__, conf_weight_sky, conf_weight_plant, conf_weight_person);

    // 3.1 Calculate Count Ratio
    cnt_rto_sky = label_count_neon[label_sky] * 1000 / buf_size;
    cnt_rto_plant = label_count_neon[label_plant] * 1000 / buf_size;
    cnt_rto_person = label_count_neon[label_person] * 1000 / buf_size;

    AICS_LOG_IF(AICSdebug, "[%s()] Sky/Plant/Person count(%d/%d/%d),"
                              " Sky/Plant/Person count ratio(%d/%d/%d)\n",
      __FUNCTION__, label_count_neon[label_sky],
      label_count_neon[label_plant], label_count_neon[label_person],
      cnt_rto_sky, cnt_rto_plant, cnt_rto_person);

    // 3.2 Calculate Count Weighting by Count Ratio
    int32_t temp_wei_m_sky = 0;
    int32_t temp_wei_m_plant = 0;
    int32_t temp_wei_m_person = 0;

    temp_wei_m_sky =
      (conf_weight_sky * sky_count_weight_thr + 50)/ 100;
    CalcWeight(cnt_rto_sky, &weight_cnt_sky,
      sky_count_thr_l, sky_count_thr_m, sky_count_thr_h,
      0, temp_wei_m_sky, conf_weight_sky);

    temp_wei_m_plant =
      (conf_weight_plant * plant_count_weight_thr + 50)/ 100;
    CalcWeight(cnt_rto_plant, &weight_cnt_plant,
      plant_count_thr_l, plant_count_thr_m, plant_count_thr_h,
      0, temp_wei_m_plant, conf_weight_plant);

    temp_wei_m_person =
      (conf_weight_person * person_count_weight_thr + 50)/ 100;
    CalcWeight(cnt_rto_person, &weight_cnt_person,
      person_count_thr_l, person_count_thr_m, person_count_thr_h,
      0, temp_wei_m_person, conf_weight_person);

    AICS_LOG_IF(AICSdebug, "[%s()] Sky/Plant/Person temp count ratio"
                              " weight(%d/%d/%d)\n",
      __FUNCTION__, temp_wei_m_sky, temp_wei_m_plant, temp_wei_m_person);

    AICS_LOG_IF(AICSdebug, "[%s()] Sky/Plant/Person count "
                              "ratio weight(%d/%d/%d)\n",
      __FUNCTION__, weight_cnt_sky, weight_cnt_plant, weight_cnt_person);

    // 4. Calculate LV Weighting
    Remap(VAICS_WEIGHT_INFO->curr_lv, &weight_lv_sky, lv_thr_l, lv_thr_h,
            0, weight_cnt_sky);
    Remap(VAICS_WEIGHT_INFO->curr_lv, &weight_lv_plant, lv_thr_l, lv_thr_h,
            0, weight_cnt_plant);
    Remap(VAICS_WEIGHT_INFO->curr_lv, &weight_lv_person, lv_thr_l, lv_thr_h,
            0, weight_cnt_person);

    AICS_LOG_IF(AICSdebug, "[%s()] Sky/Plant/Person LV weight(%d/%d/%d)\n",
      __FUNCTION__, weight_lv_sky, weight_lv_plant, weight_lv_person);

    // 5. Blend with Weighting of Frame N-2 & N-1
    weight_bld_sky = div_round(
      wei_info->WEI_OBJ_SKY[0] * bld_rto_l +
      wei_info->WEI_OBJ_SKY[1] * bld_rto_m +
      weight_lv_sky * bld_rto_h, bld_rto_sum);

    weight_bld_plant = div_round(
      wei_info->WEI_OBJ_PLANT[0] * bld_rto_l +
      wei_info->WEI_OBJ_PLANT[1] * bld_rto_m +
      weight_lv_plant * bld_rto_h, bld_rto_sum);

    weight_bld_person = div_round(
      wei_info->WEI_OBJ_PERSON[0] * bld_rto_l +
      wei_info->WEI_OBJ_PERSON[1] * bld_rto_m +
      weight_lv_person * bld_rto_h, bld_rto_sum);

    AICS_LOG_IF(AICSdebug, "[%s()] Sky/Plant/Person Blend weight(%d/%d/%d)\n",
      __FUNCTION__, weight_bld_sky, weight_bld_plant, weight_bld_person);

    // 6. Temporal Confidence
    if (weight_lv_sky) {
      *temporal_conf_sky =
      (*temporal_conf_sky < temp_conf)?(*temporal_conf_sky + 1):temp_conf;
    } else {
      *temporal_conf_sky =
        (*temporal_conf_sky > 0) ? (*temporal_conf_sky - 1):0;
    }

    if (weight_lv_plant) {
      *temporal_conf_plant =
      (*temporal_conf_plant < temp_conf)?(*temporal_conf_plant + 1):temp_conf;
    } else {
      *temporal_conf_plant =
        (*temporal_conf_plant > 0) ? (*temporal_conf_plant - 1):0;
    }

    if (weight_lv_person) {
      *temporal_conf_person =
      (*temporal_conf_person < temp_conf)?
      (*temporal_conf_person + 1):temp_conf;
    } else {
      *temporal_conf_person =
        (*temporal_conf_person > 0) ? (*temporal_conf_person - 1):0;
    }

    // 7. Calculate Weight by temporal confidence
    weight_temp_sky = (weight_bld_sky * (*temporal_conf_sky) +
     (temp_conf / 2)) / temp_conf;
    weight_temp_plant = (weight_bld_plant * (*temporal_conf_plant) +
     (temp_conf / 2)) / temp_conf;
    weight_temp_person = (weight_bld_person * (*temporal_conf_person) +
     (temp_conf / 2)) / temp_conf;

    // 8. Re-assign Weighting
    wei_info->WEI_OBJ_SKY[2] = weight_temp_sky;
    wei_info->WEI_OBJ_PLANT[2] = weight_temp_plant;
    wei_info->WEI_OBJ_PERSON[2] = weight_temp_person;

  } else {
    AICS_LOG_IF(AICSdebug, "[%s()] AI Seg Map is null\n",
      __FUNCTION__);

    weight_temp_sky = wei_info->WEI_OBJ_SKY[1];
    weight_temp_plant = wei_info->WEI_OBJ_PLANT[1];
    weight_temp_person = wei_info->WEI_OBJ_PERSON[1];

    *temporal_conf_sky =
      (*temporal_conf_sky > 0) ? (*temporal_conf_sky - 1):0;

    *temporal_conf_plant =
      (*temporal_conf_plant > 0) ? (*temporal_conf_plant - 1):0;

    *temporal_conf_person =
      (*temporal_conf_person > 0) ? (*temporal_conf_person - 1):0;

    // Calculate Weight by temporal confidence
    weight_temp_sky = (weight_temp_sky * (*temporal_conf_sky) +
        (temp_conf / 2)) / temp_conf;
    weight_temp_plant = (weight_temp_plant * (*temporal_conf_plant) +
        (temp_conf / 2)) / temp_conf;
    weight_temp_person = (weight_temp_person * (*temporal_conf_person) +
        (temp_conf / 2)) / temp_conf;

    // Re-assign Weighting
    wei_info->WEI_OBJ_SKY[2] = weight_temp_sky;
    wei_info->WEI_OBJ_PLANT[2] = weight_temp_plant;
    wei_info->WEI_OBJ_PERSON[2] = weight_temp_person;
  }

  AICS_LOG_IF(AICSdebug, "[%s()] LV:%d, Sky_wei/conf(%d/%d), "
                            "Plant_wei/conf(%d/%d), "
                            "Person_wei/conf(%d,%d)\n",
                          __FUNCTION__, VAICS_WEIGHT_INFO->curr_lv,
                                  weight_temp_sky, *temporal_conf_sky,
                                  weight_temp_plant, *temporal_conf_plant,
                                  weight_temp_person, *temporal_conf_person);

  if (pEXIF_INFO) {
    pEXIF_INFO->SW_VAICS_INFO_CONF_SKY = global_conf_sky;
    pEXIF_INFO->SW_VAICS_INFO_CONF_PLANT = global_conf_plant;
    pEXIF_INFO->SW_VAICS_INFO_CONF_PERSON = global_conf_person;

    pEXIF_INFO->SW_VAICS_WEI_CONF_SKY = conf_weight_sky;
    pEXIF_INFO->SW_VAICS_WEI_CONF_PLANT = conf_weight_plant;
    pEXIF_INFO->SW_VAICS_WEI_CONF_PERSON = conf_weight_person;

    pEXIF_INFO->SW_VAICS_INFO_CNT_RTO_SKY = cnt_rto_sky;
    pEXIF_INFO->SW_VAICS_INFO_CNT_RTO_PLANT = cnt_rto_plant;
    pEXIF_INFO->SW_VAICS_INFO_CNT_RTO_PERSON = cnt_rto_person;

    pEXIF_INFO->SW_VAICS_WEI_CNT_SKY = weight_cnt_sky;
    pEXIF_INFO->SW_VAICS_WEI_CNT_PLANT = weight_cnt_plant;
    pEXIF_INFO->SW_VAICS_WEI_CNT_PERSON = weight_cnt_person;

    pEXIF_INFO->SW_VAICS_WEI_LV_SKY = weight_lv_sky;
    pEXIF_INFO->SW_VAICS_WEI_LV_PLANT = weight_lv_plant;
    pEXIF_INFO->SW_VAICS_WEI_LV_PERSON = weight_lv_person;

    pEXIF_INFO->SW_VAICS_WEI_BLD_SKY = weight_bld_sky;
    pEXIF_INFO->SW_VAICS_WEI_BLD_PLANT = weight_bld_plant;
    pEXIF_INFO->SW_VAICS_WEI_BLD_PERSON = weight_bld_person;

    pEXIF_INFO->SW_VAICS_WEI_FINAL_SKY = weight_temp_sky;
    pEXIF_INFO->SW_VAICS_WEI_FINAL_PLANT = weight_temp_plant;
    pEXIF_INFO->SW_VAICS_WEI_FINAL_PERSON = weight_temp_person;

    pEXIF_INFO->SW_VAICS_WEI_N_2_SKY = wei_info->WEI_OBJ_SKY[0];
    pEXIF_INFO->SW_VAICS_WEI_N_2_PLANT = wei_info->WEI_OBJ_PLANT[0];
    pEXIF_INFO->SW_VAICS_WEI_N_2_PERSON = wei_info->WEI_OBJ_PERSON[0];

    pEXIF_INFO->SW_VAICS_WEI_N_1_SKY = wei_info->WEI_OBJ_SKY[1];
    pEXIF_INFO->SW_VAICS_WEI_N_1_PLANT = wei_info->WEI_OBJ_PLANT[1];
    pEXIF_INFO->SW_VAICS_WEI_N_1_PERSON = wei_info->WEI_OBJ_PERSON[1];
  }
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
  uint32_t total_aiseg_size = aiseg_size_w * aiseg_size_h * 5;
  uint32_t map_offset = aiseg_size_w * aiseg_size_h;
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
    if (AICS_GENMAP_PARAM.map_size == total_aiseg_size) {      // 512*512*5
      sProcIn.conf_map_l1 = AICS_GENMAP_PARAM.aicfd_map + map_offset;
      sProcIn.conf_map_l2 = AICS_GENMAP_PARAM.aicfd_map + (map_offset * 2);
      sProcIn.conf_map_l3 = AICS_GENMAP_PARAM.aicfd_map + (map_offset * 3);
      if ((sProcIn.conf_map_l1 == NULL) || (sProcIn.conf_map_l2 == NULL) ||
        (sProcIn.conf_map_l3 == NULL)) {
        AICS_LOG_IF(AICSdebug, "[%s()] Confidence map pointer is null, "
        "use Label mode for map pre-processing\n",
        __FUNCTION__);
      } else {
        sProcIn.l1_conf_en = AICS_GENMAP_PARAM.l1_conf_en;
        sProcIn.l2_conf_en = AICS_GENMAP_PARAM.l2_conf_en;
        sProcIn.l3_conf_en = AICS_GENMAP_PARAM.l3_conf_en;
        sProcIn.l1_conf_thr_l = AICS_GENMAP_PARAM.l1_conf_thr_l;
        sProcIn.l1_conf_thr_h = AICS_GENMAP_PARAM.l1_conf_thr_h;
        sProcIn.l2_conf_thr_l = AICS_GENMAP_PARAM.l2_conf_thr_l;
        sProcIn.l2_conf_thr_h = AICS_GENMAP_PARAM.l2_conf_thr_h;
        sProcIn.l3_conf_thr_l = AICS_GENMAP_PARAM.l3_conf_thr_l;
        sProcIn.l3_conf_thr_h = AICS_GENMAP_PARAM.l3_conf_thr_h;

        AICS_LOG_IF(AICSdebug, "[%s()] Confidence remapping mode, "
        "Map size = %d, Conf_remap_mode en(%d/%d/%d) "
        "Conf_remap_thr: L1(%d/%d), L2(%d/%d), L3(%d/%d),\n",
        __FUNCTION__,
        AICS_GENMAP_PARAM.map_size, sProcIn.l1_conf_en,
        sProcIn.l2_conf_en, sProcIn.l3_conf_en,
        sProcIn.l1_conf_thr_l, sProcIn.l1_conf_thr_h,
        sProcIn.l2_conf_thr_l, sProcIn.l2_conf_thr_h,
        sProcIn.l3_conf_thr_l, sProcIn.l3_conf_thr_h);
      }
    } else {
        AICS_LOG_IF(AICSdebug, "[%s()] Label map mode, map size = %d\n",
        __FUNCTION__, AICS_GENMAP_PARAM.map_size);
    }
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
  AICSdebug = mtk::isphal::GET_PROP("vendor.debug.fwaics.dump",
             0);  // necessary log for intermediate steps
  MBOOL AICS_IP_UnitTest = MFALSE;  // SmoothCOLOR Unit Test On/Off
  AICS_IP_UnitTest = mtk::isphal::GET_PROP("vendor.debug.fwaics.ut", 0);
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

  if ((aics_out_struct.aics_tbl == NULL) ||
     ((aics_out_struct.AI_WEIGHT_MAP == NULL) && (is_capture))) {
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

  if (((aics_inout_struct.aics_prv == NULL) && (is_capture)) ||
      ((aics_inout_struct.vaics_prv == NULL) && (!is_capture)) ||
      ((aics_inout_struct.BUFADDR == NULL) && (is_capture))) {
    AICS_LOG_IF(AICSdebug, "[%s()] Pointer aics_prv or BUFADDR is NULL\n"
                           , __FUNCTION__);
    return;
  }
  /*
   * Initial read/write parameters AICS_INOUT_STRUCT
   */
  // Reference Previous frame
  mtk_img_uapi_regmap_raw_csmcs& rwAICS_PRV = (is_capture == true) ?
    *(aics_inout_struct.aics_prv) :
    *(aics_inout_struct.vaics_prv);  // PRV HW reg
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
  AICS_FDREFINE_PARAM.fd_info = &aics_inout_struct.FINAL_FD_INFO;
  AICS_FDREFINE_PARAM.is_capture = is_capture;
  VAICS_FD_INFO *fd_info = AICS_FDREFINE_PARAM.fd_info;
  if (DB_CSMCS.CSMCS_MODE == 0) {
    fd_info->CSMCS_PIXEL_NUM = 6;
  } else if (DB_CSMCS.CSMCS_MODE == 1) {
    fd_info->CSMCS_PIXEL_NUM = 10;
  } else {
    fd_info->CSMCS_PIXEL_NUM = 18;
  }

  ISP_VAICS_CALC_WEIGHT_INFO VAICS_WEIGHT_INFO;
  VAICS_WEIGHT_INFO.aiseg_size_w = rAISEG_INFO.AISEG_SIZE_W;
  VAICS_WEIGHT_INFO.aiseg_size_h = rAISEG_INFO.AISEG_SIZE_H;
  VAICS_WEIGHT_INFO.aiseg_flag = rAISEG_INFO.AISEG_FLAG;
  VAICS_WEIGHT_INFO.aiseg_map = rAISEG_INFO.AISEG_MAP;
  VAICS_WEIGHT_INFO.aicfd_map = rAISEG_INFO.AICFD_MAP;
  VAICS_WEIGHT_INFO.wei_info = &aics_inout_struct.WEIGHT;
  VAICS_WEIGHT_INFO.curr_lv = rAICS_INFO.RealLV;
  VAICS_WEIGHT_INFO.label0_tag = 0;
  VAICS_WEIGHT_INFO.label1_tag = DB_CSMCS.CSMCS_LABEL1;
  VAICS_WEIGHT_INFO.label2_tag = DB_CSMCS.CSMCS_LABEL2;
  VAICS_WEIGHT_INFO.label3_tag = DB_CSMCS.CSMCS_LABEL3;
  // Threshold  //
  VAICS_WEIGHT_INFO.sky_conf_thr_l =
    DB_AICS_PARAM.FW_VAICS_SKY_CONF_IN_TH_L;         // 40;
  VAICS_WEIGHT_INFO.sky_conf_thr_h =
    DB_AICS_PARAM.FW_VAICS_SKY_CONF_IN_TH_H;         // 90;
  VAICS_WEIGHT_INFO.plant_conf_thr_l =
    DB_AICS_PARAM.FW_VAICS_PLANT_CONF_IN_TH_L;       // 40;
  VAICS_WEIGHT_INFO.plant_conf_thr_h =
    DB_AICS_PARAM.FW_VAICS_PLANT_CONF_IN_TH_H;       // 90;
  VAICS_WEIGHT_INFO.person_conf_thr_l =
    DB_AICS_PARAM.FW_VAICS_PERSON_CONF_IN_TH_L;      // 40;
  VAICS_WEIGHT_INFO.person_conf_thr_h =
    DB_AICS_PARAM.FW_VAICS_PERSON_CONF_IN_TH_H;      // 90;
  VAICS_WEIGHT_INFO.sky_conf_remap_l =
    DB_AICS_PARAM.FW_VAICS_SKY_CONF_OUT_TH_L;        // 80;
  VAICS_WEIGHT_INFO.sky_conf_remap_h =
  DB_AICS_PARAM.FW_VAICS_SKY_CONF_OUT_TH_H;          // 100;
  VAICS_WEIGHT_INFO.plant_conf_remap_l =
    DB_AICS_PARAM.FW_VAICS_PLANT_CONF_OUT_TH_L;      // 80;
  VAICS_WEIGHT_INFO.plant_conf_remap_h =
    DB_AICS_PARAM.FW_VAICS_PLANT_CONF_OUT_TH_H;      // 100;
  VAICS_WEIGHT_INFO.person_conf_remap_l =
    DB_AICS_PARAM.FW_VAICS_PERSON_CONF_OUT_TH_L;     // 80;
  VAICS_WEIGHT_INFO.person_conf_remap_h =
    DB_AICS_PARAM.FW_VAICS_PERSON_CONF_OUT_TH_H;     // 100;
  VAICS_WEIGHT_INFO.sky_count_thr_l =
    DB_AICS_PARAM.FW_VAICS_SKY_CNT_TH_L;             // 20;
  VAICS_WEIGHT_INFO.sky_count_thr_m =
    DB_AICS_PARAM.FW_VAICS_SKY_CNT_TH_M;             // 100;
  VAICS_WEIGHT_INFO.sky_count_thr_h =
    DB_AICS_PARAM.FW_VAICS_SKY_CNT_TH_H;             // 200;
  VAICS_WEIGHT_INFO.plant_count_thr_l =
    DB_AICS_PARAM.FW_VAICS_PLANT_CNT_TH_L;           // 20;
  VAICS_WEIGHT_INFO.plant_count_thr_m =
    DB_AICS_PARAM.FW_VAICS_PLANT_CNT_TH_M;           // 100;
  VAICS_WEIGHT_INFO.plant_count_thr_h =
    DB_AICS_PARAM.FW_VAICS_PLANT_CNT_TH_H;           // 200;
  VAICS_WEIGHT_INFO.person_count_thr_l =
    DB_AICS_PARAM.FW_VAICS_PERSON_CNT_TH_L;          // 20;
  VAICS_WEIGHT_INFO.person_count_thr_m =
    DB_AICS_PARAM.FW_VAICS_PERSON_CNT_TH_M;          // 100;
  VAICS_WEIGHT_INFO.person_count_thr_h =
    DB_AICS_PARAM.FW_VAICS_PERSON_CNT_TH_H;          // 150;
  VAICS_WEIGHT_INFO.sky_count_weight_thr =
    DB_AICS_PARAM.FW_VAICS_SKY_CNT_OUT_TH;           // 50;
  VAICS_WEIGHT_INFO.plant_count_weight_thr =
    DB_AICS_PARAM.FW_VAICS_PLANT_CNT_OUT_TH;         // 50;
  VAICS_WEIGHT_INFO.person_count_weight_thr =
    DB_AICS_PARAM.FW_VAICS_PERSON_CNT_OUT_TH;        // 50;
  VAICS_WEIGHT_INFO.lv_thr_l = DB_AICS_PARAM.FW_VAICS_LV_TH_L;      // 30;
  VAICS_WEIGHT_INFO.lv_thr_h = DB_AICS_PARAM.FW_VAICS_LV_TH_H;      // 50;
  VAICS_WEIGHT_INFO.bld_rto_l = DB_AICS_PARAM.FW_VAICS_WEI_BLD_L;   // 1;
  VAICS_WEIGHT_INFO.bld_rto_m = DB_AICS_PARAM.FW_VAICS_WEI_BLD_M;   // 2;
  VAICS_WEIGHT_INFO.bld_rto_h = DB_AICS_PARAM.FW_VAICS_WEI_BLD_H;   // 4;
  VAICS_WEIGHT_INFO.temp_conf = DB_AICS_PARAM.FW_VAICS_TEMP_CONF;   // 16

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
  AICS_GENMAP_PARAM.map_size = rAISEG_INFO.MAP_SIZE;
  AICS_GENMAP_PARAM.bufAddr = bufAddr;
  AICS_GENMAP_PARAM.aicsmap_algo_ver = 0;
  AICS_GENMAP_PARAM.l1_conf_en = (aics_param_rsv_3 >> 28) & 0x01;
  AICS_GENMAP_PARAM.l2_conf_en = (aics_param_rsv_3 >> 28) & 0x02;
  AICS_GENMAP_PARAM.l3_conf_en = (aics_param_rsv_3 >> 28) & 0x04;
  AICS_GENMAP_PARAM.l1_conf_thr_l = aics_param_rsv_2 & 0xFF;
  AICS_GENMAP_PARAM.l1_conf_thr_h = aics_param_rsv_3 & 0xFF;
  AICS_GENMAP_PARAM.l2_conf_thr_l = (aics_param_rsv_2 >> 8) & 0xFF;
  AICS_GENMAP_PARAM.l2_conf_thr_h = (aics_param_rsv_3 >> 8) & 0xFF;
  AICS_GENMAP_PARAM.l3_conf_thr_l = (aics_param_rsv_2 >> 16) & 0xFF;
  AICS_GENMAP_PARAM.l3_conf_thr_h = (aics_param_rsv_3 >> 16) & 0xFF;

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

    if (AICS_GENMAP_PARAM.aiseg_map) {
      // Filter segmentation map
      if (AICS_GENMAP_PARAM.aiseg_filter_en &&
        AICS_GENMAP_PARAM.filter_aiseg_map)
        Filter_AISEG_Map(rAICS_INFO.RealLV, AICS_GENMAP_PARAM,
                         aics_param_rsv_2, aics_param_rsv_3);

      if (is_capture) {
        // Do generate weight map
        if (bufAddr && ai_weight_map) {
          GenAICSMap(AICS_GENMAP_PARAM, ai_weight_map);
        }
      } else {
        CalcAIColorWeight(&VAICS_WEIGHT_INFO, wEXIF_INFO);
      }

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
    AICS_LOG_IF(AICSdebug, "[%s()] RD check Exif_info has been written, "
                                 "SW_AICS_IS_CAPTURE = %d, "
                                 "UP_CT, LOW_CT = (%d, %d), "
                                 "UP_LV, LOW_LV = (%d, %d)\n",
                 __FUNCTION__,
                 wEXIF_INFO->SW_AICS_IS_CAPTURE,
                 wEXIF_INFO->SW_AICS_UP_CT,
                 wEXIF_INFO->SW_AICS_LOW_CT,
                 wEXIF_INFO->SW_AICS_UP_LV,
                 wEXIF_INFO->SW_AICS_LOW_LV);
  }
  AICS_LOG_IF(AICSdebug, "[%s()] FW_AICS_CALCULATE End!\n", __FUNCTION__);
}
