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

#define LOG_TAG "fw_aicolor"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

#include <aaa_log.h>
#include <aaa_types.h>
#include <aaahal/source/Hal3A/utils/property_utils.h>
#include <isphalimp/utils/Properties.h>     // mtk::isphal::GET_PROP
#include <camera_custom_nvram.h>
#include <fw_aicolor/fw_aicolor.h>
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

#define PI 3.14159265
#define CLIP(a, b, c) ((a < b) ? b : ((a > c) ? c : a))
#define OB(a, b, c) ((a < b) ? true : ((a > c) ? true : false))
#define CORRECTDEGREE(a, b) a > b ? (a - b) : ((a < 0) ? (a+b) : a)
#define MAX(x, y) (((x) > (y)) ? (x) : (y))
#define MIN(x, y) (((x) < (y)) ? (x) : (y))

#define INTER_LOGD(fmt, arg...) \
  CAM_ULOGD(NSCam::Utils::ULog::MOD_HALISP_QUALITY, fmt, ##arg)

#define AICOLOR_LOG_IF(cond, ...) \
  do {                          \
    if ((cond)) {               \
      INTER_LOGD(__VA_ARGS__);  \
    }                           \
  } while (0)

int32_t fw_aicolor_ver = 104;
MBOOL AICOLORdebug = MFALSE;  // Enable dump debug: include basic infomation
uint32_t AICOLORMinWgt = 0;   // Manual Mode for YHS Minimum Weight Enable
                              // 0x01 : Enable Manual YHS Minimum Weight
                              // 0x03 : Enable Y
                              // 0x05 : Enable H
                              // 0x09 : Enable S
uint32_t AICOLOR_YRto = 0;    // Manual Mode for MinWgt refinement (Y)
                              // bit 16    : Mode Enable
                              // bit 8-15  : Y Pos ratio
                              // bit 0-7   : Y Neg ratio
uint32_t AICOLOR_HSRto = 0;   // Manual Mode for MinWgt refinement (H&S)
                              // bit 24-31 : H Pos ratio
                              // bit 16-23 : H Neg ratio
                              // bit 8-15  : S Pos ratio
                              // bit 0-7   : S Neg ratio
uint32_t AICOLORInk = 0;      // Enable Ink
uint32_t AICOLORWinEn = 0;    // Manual Mode for AI Color Window Enable
                              // 0x01 : Enable Manual Mode
                              // 0x03 : Enable Window 1
                              // 0x05 : Enable Window 2
                              // 0x09 : Enable Window 3
int32_t AICOLOROfstSmooth = 0;  // Offset Smooth mode

// YHS Target for Manual Mode
uint32_t En_YHS_Target = 0;
uint32_t W1_Y_Target = 0;
uint32_t W1_H_Target = 0;
uint32_t W1_S_Target = 0;
uint32_t W2_Y_Target = 0;
uint32_t W2_H_Target = 0;
uint32_t W2_S_Target = 0;
uint32_t W3_Y_Target = 0;
uint32_t W3_H_Target = 0;
uint32_t W3_S_Target = 0;

typedef struct {
  uint32_t MinWgt_Y_En;
  uint32_t MinWgt_H_En;
  uint32_t MinWgt_S_En;
  uint32_t MinWgt_Adv_En;
  uint32_t Y_pos_ratio;
  uint32_t Y_neg_ratio;
  uint32_t H_pos_ratio;
  uint32_t H_neg_ratio;
  uint32_t S_pos_ratio;
  uint32_t S_neg_ratio;
}MIN_WGT;

typedef struct {
  uint32_t w1_y_tgt_en;                     // W1 Y Target Mode Enable
  uint32_t w1_h_tgt_en;                     // W1 H Target Mode Enable
  uint32_t w1_s_tgt_en;                     // W1 S Target Mode Enable
  uint32_t w2_y_tgt_en;                     // W2 Y Target Mode Enable
  uint32_t w2_h_tgt_en;                     // W2 H Target Mode Enable
  uint32_t w2_s_tgt_en;                     // W2 S Target Mode Enable
  uint32_t w3_y_tgt_en;                     // W3 Y Target Mode Enable
  uint32_t w3_h_tgt_en;                     // W3 H Target Mode Enable
  uint32_t w3_s_tgt_en;                     // W3 S Target Mode Enable
} TARGET_MODE_EN;

typedef struct {
  bool is_first_time;               // Is First Time Flag
  bool is_capture;                   // Is Capture Flag
  int32_t step;                  // W1 Temporal Smooth Step
  int32_t count_thr;            // W1 Temporal Smooth Count Thr
} VAICOLOR_TGT_OFST_PARAM;

typedef struct {
  bool is_first_time;                 // True if is firstboot
  bool ai_assisted_color_flag;        // True if AI_Assisted_Color is enable
  bool is_capture;                    // True if is capture
  bool is_simple_capture;             // True if is simple capture
  uint32_t real_mired;                // Real Mired CT
  uint32_t upper_mired;               // Upper Mired CT
  uint32_t lower_mired;               // Lower Mired CT
  int32_t real_lv;                    // Real LV
  int32_t upper_lv;                   // Upper LV
  int32_t lower_lv;                   // Lower LV
  uint32_t y_spd;                     // IIR LUM SPEED
  uint32_t h_spd;                     // IIR HUE SPEED
  uint32_t s_spd;                     // IIR SAT SPEED
  uint32_t w1_ai_sta_en;              // DB param, True if user wanna use csmcso
  uint32_t w2_ai_sta_en;              // DB param, True if user wanna use csmcso
  uint32_t w3_ai_sta_en;              // DB param, True if user wanna use csmcso
  uint32_t w1_interpolation_mode;     // 0:nothing, 1:csmcso mode, 2:manual mode
  uint32_t w2_interpolation_mode;     // 0:nothing, 1:csmcso mode, 2:manual mode
  uint32_t w3_interpolation_mode;     // 0:nothing, 1:csmcso mode, 2:manual mode
  bool w1_use_default;                    // True means need to read DB
  bool w2_use_default;                    // True means need to read DB
  bool w3_use_default;                    // True means need to read DB
  int32_t w1_aicolor_wei;                    // AI Color Weighting of W1
  int32_t w2_aicolor_wei;                    // AI Color Weighting of W2
  int32_t w3_aicolor_wei;                    // AI Color Weighting of W3
  int32_t w1_aicolor_conf;                 // AI Color Confidence of W1
  int32_t w2_aicolor_conf;                 // AI Color Confidence of W2
  int32_t w3_aicolor_conf;                 // AI Color Confidence of W3
  AICOLOR_YHS_BOUND w1_csmc_ysh_bnd_default;  // CSMC YSH bound default w1
  AICOLOR_YHS_BOUND w2_csmc_ysh_bnd_default;  // CSMC YSH bound default w2
  AICOLOR_YHS_BOUND w3_csmc_ysh_bnd_default;  // CSMC YSH bound default w3
  MIN_WGT min_wgt_param;                 // MinWgt parameter
  TARGET_MODE_EN tgt_en;                 // Target Mode enable
  VAICOLOR_TGT_OFST_INFO* tgt_ofst_prv;    // Target & Offset of prv frame
  VAICOLOR_TGT_OFST_PARAM tgt_ofst_param;  // Target & Offset Parameter
} ISP_INTERPOLATION_AICOLOR_PARAM_T;  // structure for AICOLOR parameter

typedef struct {
  uint32_t y_max;                     // y max
  uint32_t u_max;                     // u max
  uint32_t v_max;                     // v max
  uint32_t y_min;                     // y min
  uint32_t u_min;                     // u min
  uint32_t v_min;                     // v min
  uint32_t y_sum;                     // y sum
  uint32_t u_sum;                     // u sum
  uint32_t v_sum;                     // v sum
  uint32_t counter;                   // counter
} AICOLOR_YUV_BOUND;                  // YUV_BOUND struct

typedef struct {
  AICOLOR_YUV_BOUND w1_yuv_bound;     // W1 YUV_BOUND
  AICOLOR_YUV_BOUND w2_yuv_bound;     // W2 YUV_BOUND
  AICOLOR_YUV_BOUND w3_yuv_bound;     // W3 YUV_BOUND
  AICOLOR_YHS_BOUND w1_yhs_bound;     // W1 YHS_BOUND
  AICOLOR_YHS_BOUND w2_yhs_bound;     // W2 YHS_BOUND
  AICOLOR_YHS_BOUND w3_yhs_bound;     // W3 YHS_BOUND
  bool w1_csmcs_valid = false;        // True if w1 counter not equal to 0
  bool w2_csmcs_valid = false;        // True if w2 counter not equal to 0
  bool w3_csmcs_valid = false;        // True if w3 counter not equal to 0
} ISP_AICOLOR_CSMCS_OUT;              // CSMCS_OUT struct

typedef struct {
  int32_t w1_step_u;                  // W1 Temporal Smooth Step Up
  int32_t w2_step_u;                  // W2 Temporal Smooth Step Up
  int32_t w3_step_u;                  // W3 Temporal Smooth Step Up
  int32_t w1_delay_frame_u;            // w1 delay frame Up
  int32_t w2_delay_frame_u;            // w2 delay frame Up
  int32_t w3_delay_frame_u;            // w3 delay frame Up
  int32_t w1_step_d;                  // W1 Temporal Smooth Step Down
  int32_t w2_step_d;                  // W2 Temporal Smooth Step Down
  int32_t w3_step_d;                  // W3 Temporal Smooth Step Down
  int32_t w1_delay_frame_d;            // w1 delay frame Down
  int32_t w2_delay_frame_d;            // w2 delay frame Down
  int32_t w3_delay_frame_d;            // w3 delay frame Down
  int32_t w1_wei_thr;                 // w1 ai color weight thr
  int32_t w2_wei_thr;                 // w2 ai color weight thr
  int32_t w3_wei_thr;                 // w3 ai color weight thr
  int32_t csmcso_count_thr;         // CSMCSO Count Thr for update
} ISP_AICOLOR_CSMCS_STB_PARAM;       // CSMCS stability parameter

typedef struct _PARAM_AIWINDOW {    // PARAM_AIWindow structure
  int32_t Y_RATIO;                  // Y RATIO
  int32_t H_RATIO;                  // Y RATIO
  int32_t S_RATIO;                  // Y RATIO
  int32_t Y_RATIO_LO;              // Y RATIO
  int32_t H_RATIO_LO;              // Y RATIO
  int32_t S_RATIO_LO;              // Y RATIO
  int32_t Y_OFFSET;                 // Y OFFSET
  int32_t H_OFFSET1;                // H OFFSET1
  int32_t H_OFFSET2;                // H OFFSET2
  int32_t H_OFFSET3;                // H OFFSET3
  int32_t H_OFFSET4;                // H OFFSET4
  int32_t H_OFFSET5;                // H OFFSET5
  int32_t Y_TARGET;                 // Y Target
  int32_t H_TARGET;                 // H Target
  int32_t S_TARGET;                 // S Target
  int32_t TGT_EN_Y;                 // Y Target Enable
  int32_t TGT_EN_H;                 // H Target Enable
  int32_t TGT_EN_S;                 // S Target Enable
  int32_t POS_L;                     // Enhance L
  int32_t POS_H;                     // Enhance H
  int32_t NEG_L;                     // Reduce L
  int32_t NEG_H;                     // Reduce H
  int32_t S_OFFSET1;                // S OFFSET1
  int32_t S_OFFSET2;                // S OFFSET2
  int32_t S_OFFSET3;                // S OFFSET3
  int32_t Y_VALID_UP;               // Y VALID UP
  int32_t Y_VALID_LO;               // Y VALID LO
  int32_t H_VALID_UP;               // H VALID UP
  int32_t H_VALID_LO;               // H VALID LO
  int32_t S_TH1;                    // S TH1
  int32_t S_TH2;                    // S TH2
  int32_t Y_CONSTRAINT_DIST;        // Y CONSTRAINT DISTANCE
  int32_t H_CONSTRAINT_DIST;        // H CONSTRAINT DISTANCE
  int32_t IN_Y_LO;                  // CSMCSO yhs domain value
  int32_t IN_Y_UP;                  // CSMCSO yhs domain value
  int32_t IN_Y_SOURCE;              // CSMCSO yhs domain value
  int32_t IN_H_LO;                  // CSMCSO yhs domain value
  int32_t IN_H_UP;                  // CSMCSO yhs domain value
  int32_t IN_H_SOURCE;              // CSMCSO yhs domain value
  int32_t IN_S_LO;                  // CSMCSO yhs domain value
  int32_t IN_S_UP;                  // CSMCSO yhs domain value
  int32_t IN_S_SOURCE;              // CSMCSO yhs domain value
  int32_t OUT_Y_LO;                 // AICOLOR OUT affect range
  int32_t OUT_Y_UP;                 // AICOLOR OUT affect range
  int32_t OUT_Y_TARGET;             // AICOLOR OUT affect range
  int32_t OUT_H_LO;                 // AICOLOR OUT affect range
  int32_t OUT_H_UP;                 // AICOLOR OUT affect range
  int32_t OUT_H_TARGET;             // AICOLOR OUT affect range
  int32_t OUT_S_LO;                 // AICOLOR OUT affect range
  int32_t OUT_S_UP;                 // AICOLOR OUT affect range
  int32_t OUT_S_TARGET;             // AICOLOR OUT affect range
  bool SRC_valid;      // record whether SRC out of valid interval or not
} PARAM_AIWINDOW;

typedef struct _PIECEWISE_LINEAR_CURVE {  // PIECEWISE_LINEAR_CURVE
  int32_t Input[7];  // Input[i] => HW register POINTi (i=1~5), Input[0]:L,
                     // Input[6]:U
  int32_t Otput[7];  // Otput[i] => not HW register             Input[0]:L,
                     // Input[6]:U
  int32_t Slope[6];  // Slope[i] => HW register SLOPEi (i=0~5)
  int32_t WgtLS;     // WGT_LSLOPE
  int32_t WgtUS;     // WGT_USLOPE
} PIECEWISE_LINEAR_CURVE;  // PIECEWISE_LINEAR_CURVE structure define

typedef struct _WINDOW {     // Window structure
  PIECEWISE_LINEAR_CURVE H;  // Window H
  PIECEWISE_LINEAR_CURVE Y;  // Window Y
  PIECEWISE_LINEAR_CURVE S;  // Window S
} WINDOW;                    // WINDOW structure define

typedef struct {
  int32_t Ofst1_H;
  int32_t Ofst2_H;
  int32_t Ofst3_H;
  int32_t Ofst4_H;
  int32_t Ofst5_H;
} H_OFFSET;

typedef struct {
  int32_t Tgt_Y;
  int32_t Tgt_H;
  int32_t Tgt_S;
  int32_t Ofst_Y;
  int32_t Ofst1_H;
  int32_t Ofst2_H;
  int32_t Ofst3_H;
  int32_t Ofst4_H;
  int32_t Ofst5_H;
  int32_t PosStr_L;
  int32_t PosStr_H;
  int32_t NegStr_L;
  int32_t NegStr_H;
  int32_t Ofst1_S;
  int32_t Ofst2_S;
  int32_t Ofst3_S;
} YHS_OFFSET;

typedef enum {
  eAISegPerson = 0,
  eAISegPlant,
  eAISegSky,
  eAISegNum,
} AI_SEG_LABEL;

typedef enum {
  eObjStatusAppear = 0,
  eObjStatusStable,
  eObjStatusGone,
  eObjStatusNum,
} OBJ_STATUS;

/*
 * This function assign CSMCS registers as PRV table
 */
void ASSIGN_CSMC(mtk_img_uapi_regmap_raw_csmc& wAICOLOR_TBL,
                 mtk_img_uapi_regmap_raw_csmc& rwAICOLOR_PRV) {
  AICOLOR_LOG_IF(AICOLORdebug, "[%s()] ASSIGN_CSMC start!\n", __FUNCTION__);

  wAICOLOR_TBL.CSMC_CM_W1_HUE_0.val = rwAICOLOR_PRV.CSMC_CM_W1_HUE_0.val;
  wAICOLOR_TBL.CSMC_CM_W1_HUE_1.val = rwAICOLOR_PRV.CSMC_CM_W1_HUE_1.val;
  wAICOLOR_TBL.CSMC_CM_W1_HUE_2.val = rwAICOLOR_PRV.CSMC_CM_W1_HUE_2.val;
  wAICOLOR_TBL.CSMC_CM_W1_HUE_3.val = rwAICOLOR_PRV.CSMC_CM_W1_HUE_3.val;
  wAICOLOR_TBL.CSMC_CM_W1_HUE_4.val = rwAICOLOR_PRV.CSMC_CM_W1_HUE_4.val;
  wAICOLOR_TBL.CSMC_CM_W1_LUMA_0.val = rwAICOLOR_PRV.CSMC_CM_W1_LUMA_0.val;
  wAICOLOR_TBL.CSMC_CM_W1_LUMA_1.val = rwAICOLOR_PRV.CSMC_CM_W1_LUMA_1.val;
  wAICOLOR_TBL.CSMC_CM_W1_LUMA_2.val = rwAICOLOR_PRV.CSMC_CM_W1_LUMA_2.val;
  wAICOLOR_TBL.CSMC_CM_W1_LUMA_3.val = rwAICOLOR_PRV.CSMC_CM_W1_LUMA_3.val;
  wAICOLOR_TBL.CSMC_CM_W1_LUMA_4.val = rwAICOLOR_PRV.CSMC_CM_W1_LUMA_4.val;
  wAICOLOR_TBL.CSMC_CM_W1_SAT_0.val = rwAICOLOR_PRV.CSMC_CM_W1_SAT_0.val;
  wAICOLOR_TBL.CSMC_CM_W1_SAT_1.val = rwAICOLOR_PRV.CSMC_CM_W1_SAT_1.val;
  wAICOLOR_TBL.CSMC_CM_W1_SAT_2.val = rwAICOLOR_PRV.CSMC_CM_W1_SAT_2.val;
  wAICOLOR_TBL.CSMC_CM_W1_SAT_3.val = rwAICOLOR_PRV.CSMC_CM_W1_SAT_3.val;
  wAICOLOR_TBL.CSMC_CM_W1_SAT_4.val = rwAICOLOR_PRV.CSMC_CM_W1_SAT_4.val;
  wAICOLOR_TBL.CSMC_CM_W2_HUE_0.val = rwAICOLOR_PRV.CSMC_CM_W2_HUE_0.val;
  wAICOLOR_TBL.CSMC_CM_W2_HUE_1.val = rwAICOLOR_PRV.CSMC_CM_W2_HUE_1.val;
  wAICOLOR_TBL.CSMC_CM_W2_HUE_2.val = rwAICOLOR_PRV.CSMC_CM_W2_HUE_2.val;
  wAICOLOR_TBL.CSMC_CM_W2_HUE_3.val = rwAICOLOR_PRV.CSMC_CM_W2_HUE_3.val;
  wAICOLOR_TBL.CSMC_CM_W2_HUE_4.val = rwAICOLOR_PRV.CSMC_CM_W2_HUE_4.val;
  wAICOLOR_TBL.CSMC_CM_W2_LUMA_0.val = rwAICOLOR_PRV.CSMC_CM_W2_LUMA_0.val;
  wAICOLOR_TBL.CSMC_CM_W2_LUMA_1.val = rwAICOLOR_PRV.CSMC_CM_W2_LUMA_1.val;
  wAICOLOR_TBL.CSMC_CM_W2_LUMA_2.val = rwAICOLOR_PRV.CSMC_CM_W2_LUMA_2.val;
  wAICOLOR_TBL.CSMC_CM_W2_LUMA_3.val = rwAICOLOR_PRV.CSMC_CM_W2_LUMA_3.val;
  wAICOLOR_TBL.CSMC_CM_W2_LUMA_4.val = rwAICOLOR_PRV.CSMC_CM_W2_LUMA_4.val;
  wAICOLOR_TBL.CSMC_CM_W2_SAT_0.val = rwAICOLOR_PRV.CSMC_CM_W2_SAT_0.val;
  wAICOLOR_TBL.CSMC_CM_W2_SAT_1.val = rwAICOLOR_PRV.CSMC_CM_W2_SAT_1.val;
  wAICOLOR_TBL.CSMC_CM_W2_SAT_2.val = rwAICOLOR_PRV.CSMC_CM_W2_SAT_2.val;
  wAICOLOR_TBL.CSMC_CM_W2_SAT_3.val = rwAICOLOR_PRV.CSMC_CM_W2_SAT_3.val;
  wAICOLOR_TBL.CSMC_CM_W2_SAT_4.val = rwAICOLOR_PRV.CSMC_CM_W2_SAT_4.val;
  wAICOLOR_TBL.CSMC_CM_W3_HUE_0.val = rwAICOLOR_PRV.CSMC_CM_W3_HUE_0.val;
  wAICOLOR_TBL.CSMC_CM_W3_HUE_1.val = rwAICOLOR_PRV.CSMC_CM_W3_HUE_1.val;
  wAICOLOR_TBL.CSMC_CM_W3_HUE_2.val = rwAICOLOR_PRV.CSMC_CM_W3_HUE_2.val;
  wAICOLOR_TBL.CSMC_CM_W3_HUE_3.val = rwAICOLOR_PRV.CSMC_CM_W3_HUE_3.val;
  wAICOLOR_TBL.CSMC_CM_W3_HUE_4.val = rwAICOLOR_PRV.CSMC_CM_W3_HUE_4.val;
  wAICOLOR_TBL.CSMC_CM_W3_LUMA_0.val = rwAICOLOR_PRV.CSMC_CM_W3_LUMA_0.val;
  wAICOLOR_TBL.CSMC_CM_W3_LUMA_1.val = rwAICOLOR_PRV.CSMC_CM_W3_LUMA_1.val;
  wAICOLOR_TBL.CSMC_CM_W3_LUMA_2.val = rwAICOLOR_PRV.CSMC_CM_W3_LUMA_2.val;
  wAICOLOR_TBL.CSMC_CM_W3_LUMA_3.val = rwAICOLOR_PRV.CSMC_CM_W3_LUMA_3.val;
  wAICOLOR_TBL.CSMC_CM_W3_LUMA_4.val = rwAICOLOR_PRV.CSMC_CM_W3_LUMA_4.val;
  wAICOLOR_TBL.CSMC_CM_W3_SAT_0.val = rwAICOLOR_PRV.CSMC_CM_W3_SAT_0.val;
  wAICOLOR_TBL.CSMC_CM_W3_SAT_1.val = rwAICOLOR_PRV.CSMC_CM_W3_SAT_1.val;
  wAICOLOR_TBL.CSMC_CM_W3_SAT_2.val = rwAICOLOR_PRV.CSMC_CM_W3_SAT_2.val;
  wAICOLOR_TBL.CSMC_CM_W3_SAT_3.val = rwAICOLOR_PRV.CSMC_CM_W3_SAT_3.val;
  wAICOLOR_TBL.CSMC_CM_W3_SAT_4.val = rwAICOLOR_PRV.CSMC_CM_W3_SAT_4.val;

  // Print log to check drv registers has been written
  // AICOLOR_LOG_IF(AICOLORdebug,)
  AICOLOR_LOG_IF(AICOLORdebug, "[%s()] ASSIGN_CSMC end!\n", __FUNCTION__);
}
/*
 * This function assign AICOLOR EXIF
 */
void ASSIGN_AICOLOR_EXIF(AICOLOR_EXIF_INFO* wEXIF_INFO,
            const AICOLOR_INFO& rAICOLOR_INFO,
            const AICOLOR_ISP_DB_INDEX& rAICOLOR_DB_INDEX,
            const ISP_INTERPOLATION_AICOLOR_PARAM_T& AICOLOR_INTERP_PARAM,
            const uint32_t& upper_ct, const uint32_t& lower_ct,
            const bool& aiseg_flag,
            const isp_aicolorparam_Param& DB_AICOLOR_PARAM,
            const ISP_AICOLOR_CSMCS_OUT& csmcs_out,
            const PARAM_AIWINDOW& Param_AIW1,
            const PARAM_AIWINDOW& Param_AIW2,
            const PARAM_AIWINDOW& Param_AIW3,
            mtk_img_uapi_regmap_raw_csmc& wAICOLOR_TBL) {
  AICOLOR_LOG_IF(AICOLORdebug, "[%s()] ASSIGN_AICOLOR_EXIF start!\n",
                 __FUNCTION__);
  // EXIF for W1/W2/W3 final EN
  wEXIF_INFO->SW_AICOLOR_CSMC_D1A_W1_EN =
    wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W1_EN;
  wEXIF_INFO->SW_AICOLOR_CSMC_D1A_W2_EN =
    wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W2_EN;
  wEXIF_INFO->SW_AICOLOR_CSMC_D1A_W3_EN =
    wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W3_EN;
  // frame ID
  wEXIF_INFO->SW_AICOLOR_FRAME_ID = rAICOLOR_INFO.FRAME_ID;
  // DB index of UPPER_LV_UPPER_CT
  wEXIF_INFO->SW_AICOLOR_UPPER_LV_UPPER_CT_DB_IDX =
    rAICOLOR_DB_INDEX.INDEX_FWAICOLOR_LV_UP_CT_UP;
  // DB index of LOWER_LV_UPPER_CT
  wEXIF_INFO->SW_AICOLOR_LOWER_LV_UPPER_CT_DB_IDX =
    rAICOLOR_DB_INDEX.INDEX_FWAICOLOR_LV_LO_CT_UP;
  // DB index of UPPER_LV_LOWER_CT
  wEXIF_INFO->SW_AICOLOR_UPPER_LV_LOWER_CT_DB_IDX =
    rAICOLOR_DB_INDEX.INDEX_FWAICOLOR_LV_UP_CT_LO;
  // DB index of LOWER_LV_LOWER_CT
  wEXIF_INFO->SW_AICOLOR_LOWER_LV_LOWER_CT_DB_IDX =
    rAICOLOR_DB_INDEX.INDEX_FWAICOLOR_LV_LO_CT_LO;
  // DB index of AICOLOR_PARAM
  wEXIF_INFO->SW_AICOLOR_PARAM_DB_IDX =
    rAICOLOR_DB_INDEX.INDEX_AICOLOR_PARAM;
  // fw_aicolor algo version
  wEXIF_INFO->SW_AICOLOR_ALGO_VER = fw_aicolor_ver;
  // True if is capture
  wEXIF_INFO->SW_AICOLOR_IS_CAPTURE = AICOLOR_INTERP_PARAM.is_capture;
  // True if is simple capture
  wEXIF_INFO->SW_AICOLOR_IS_SIMPLE_CAPTURE =
    AICOLOR_INTERP_PARAM.is_simple_capture;
  wEXIF_INFO->SW_AICOLOR_UP_CT = upper_ct;      // Upper CT
  wEXIF_INFO->SW_AICOLOR_LOW_CT = lower_ct;     // Lower CT
  wEXIF_INFO->SW_AICOLOR_UP_LV = AICOLOR_INTERP_PARAM.upper_lv;    // Upper LV
  wEXIF_INFO->SW_AICOLOR_LOW_LV = AICOLOR_INTERP_PARAM.lower_lv;   // Lower LV
  // a_rAWBOutput.rAWBInfo.i4CCT (No Pref CT)
  wEXIF_INFO->SW_AICOLOR_NO_PREF_CCT = rAICOLOR_INFO.NoPrefCCT;
  // i4RealLightValue_x10 (LV is signed)
  wEXIF_INFO->SW_AICOLOR_REAL_LV = rAICOLOR_INFO.RealLV;
  // DB AICOLOR_PARAM version
  wEXIF_INFO->SW_AICOLOR_DB_VER = DB_AICOLOR_PARAM.AICOLOR_PARAM_VER;
  // IIR LUM SPD
  wEXIF_INFO->SW_AICOLOR_LUM_SPEED = DB_AICOLOR_PARAM.AICOLOR_PARAM_LUM_SPD;
  // IIR HUE SPD
  wEXIF_INFO->SW_AICOLOR_HUE_SPEED = DB_AICOLOR_PARAM.AICOLOR_PARAM_HUE_SPD;
  // IIR SAT SPD
  wEXIF_INFO->SW_AICOLOR_SAT_SPEED = DB_AICOLOR_PARAM.AICOLOR_PARAM_SAT_SPD;
  // LV THRESHOLD
  wEXIF_INFO->SW_AICOLOR_LV_TH = DB_AICOLOR_PARAM.AICOLOR_PARAM_LV_TH;
  // True if user wanna W1 use statistic feom CSMCS
  wEXIF_INFO->SW_AICOLOR_W1_AI_STA_EN =
    DB_AICOLOR_PARAM.AICOLOR_PARAM_W1_AI_STA_EN;
  // True if user wanna W1 use LOCAL apply
  wEXIF_INFO->SW_AICOLOR_W1_LOCAL_EN =
    DB_AICOLOR_PARAM.AICOLOR_PARAM_W1_LOCAL_EN;
  // True if user wanna W2 use statistic feom CSMCS
  wEXIF_INFO->SW_AICOLOR_W2_AI_STA_EN =
    DB_AICOLOR_PARAM.AICOLOR_PARAM_W2_AI_STA_EN;
  // True if user wanna W2 use LOCAL apply
  wEXIF_INFO->SW_AICOLOR_W2_LOCAL_EN =
    DB_AICOLOR_PARAM.AICOLOR_PARAM_W2_LOCAL_EN;
  // True if user wanna W3 use statistic feom CSMCS
  wEXIF_INFO->SW_AICOLOR_W3_AI_STA_EN =
    DB_AICOLOR_PARAM.AICOLOR_PARAM_W3_AI_STA_EN;
  // True if user wanna W3 use LOCAL apply
  wEXIF_INFO->SW_AICOLOR_W3_LOCAL_EN =
    DB_AICOLOR_PARAM.AICOLOR_PARAM_W3_LOCAL_EN;
  // AI_ASSISTED_COLOR_FLAG
  wEXIF_INFO->SW_AICOLOR_INPUT_AI_ASSISTED_COLOR_FLAG =
    AICOLOR_INTERP_PARAM.ai_assisted_color_flag;
  // AISEG_FLAG
  wEXIF_INFO->SW_AICOLOR_INPUT_AISEG_FLAG = aiseg_flag;
  // True if w1 counter not equal to 0
  wEXIF_INFO->SW_AICOLOR_CSMCS_W1_VALID = csmcs_out.w1_csmcs_valid;
  // True if w2 counter not equal to 0
  wEXIF_INFO->SW_AICOLOR_CSMCS_W2_VALID = csmcs_out.w2_csmcs_valid;
  // True if w3 counter not equal to 0
  wEXIF_INFO->SW_AICOLOR_CSMCS_W3_VALID = csmcs_out.w3_csmcs_valid;
  // AI WINDOW RANGE
  wEXIF_INFO->SW_AICOLOR_W1_IN_Y_LO = Param_AIW1.IN_Y_LO;
  wEXIF_INFO->SW_AICOLOR_W1_IN_Y_UP = Param_AIW1.IN_Y_UP;
  wEXIF_INFO->SW_AICOLOR_W1_IN_Y_SOURCE = Param_AIW1.IN_Y_SOURCE;
  wEXIF_INFO->SW_AICOLOR_W1_IN_H_LO = Param_AIW1.IN_H_LO;
  wEXIF_INFO->SW_AICOLOR_W1_IN_H_UP = Param_AIW1.IN_H_UP;
  wEXIF_INFO->SW_AICOLOR_W1_IN_H_SOURCE = Param_AIW1.IN_H_SOURCE;
  wEXIF_INFO->SW_AICOLOR_W1_IN_S_LO = Param_AIW1.IN_S_LO;
  wEXIF_INFO->SW_AICOLOR_W1_IN_S_UP = Param_AIW1.IN_S_UP;
  wEXIF_INFO->SW_AICOLOR_W1_IN_S_SOURCE = Param_AIW1.IN_S_SOURCE;

  wEXIF_INFO->SW_AICOLOR_W2_IN_Y_LO = Param_AIW2.IN_Y_LO;
  wEXIF_INFO->SW_AICOLOR_W2_IN_Y_UP = Param_AIW2.IN_Y_UP;
  wEXIF_INFO->SW_AICOLOR_W2_IN_Y_SOURCE = Param_AIW2.IN_Y_SOURCE;
  wEXIF_INFO->SW_AICOLOR_W2_IN_H_LO = Param_AIW2.IN_H_LO;
  wEXIF_INFO->SW_AICOLOR_W2_IN_H_UP = Param_AIW2.IN_H_UP;
  wEXIF_INFO->SW_AICOLOR_W2_IN_H_SOURCE = Param_AIW2.IN_H_SOURCE;
  wEXIF_INFO->SW_AICOLOR_W2_IN_S_LO = Param_AIW2.IN_S_LO;
  wEXIF_INFO->SW_AICOLOR_W2_IN_S_UP = Param_AIW2.IN_S_UP;
  wEXIF_INFO->SW_AICOLOR_W2_IN_S_SOURCE = Param_AIW2.IN_S_SOURCE;

  wEXIF_INFO->SW_AICOLOR_W3_IN_Y_LO = Param_AIW3.IN_Y_LO;
  wEXIF_INFO->SW_AICOLOR_W3_IN_Y_UP = Param_AIW3.IN_Y_UP;
  wEXIF_INFO->SW_AICOLOR_W3_IN_Y_SOURCE = Param_AIW3.IN_Y_SOURCE;
  wEXIF_INFO->SW_AICOLOR_W3_IN_H_LO = Param_AIW3.IN_H_LO;
  wEXIF_INFO->SW_AICOLOR_W3_IN_H_UP = Param_AIW3.IN_H_UP;
  wEXIF_INFO->SW_AICOLOR_W3_IN_H_SOURCE = Param_AIW3.IN_H_SOURCE;
  wEXIF_INFO->SW_AICOLOR_W3_IN_S_LO = Param_AIW3.IN_S_LO;
  wEXIF_INFO->SW_AICOLOR_W3_IN_S_UP = Param_AIW3.IN_S_UP;
  wEXIF_INFO->SW_AICOLOR_W3_IN_S_SOURCE = Param_AIW3.IN_S_SOURCE;

  wEXIF_INFO->SW_AICOLOR_W1_OUT_Y_LO = Param_AIW1.OUT_Y_LO;
  wEXIF_INFO->SW_AICOLOR_W1_OUT_Y_UP = Param_AIW1.OUT_Y_UP;
  wEXIF_INFO->SW_AICOLOR_W1_OUT_Y_TARGET = Param_AIW1.OUT_Y_TARGET;
  wEXIF_INFO->SW_AICOLOR_W1_OUT_H_LO = Param_AIW1.OUT_H_LO;
  wEXIF_INFO->SW_AICOLOR_W1_OUT_H_UP = Param_AIW1.OUT_H_UP;
  wEXIF_INFO->SW_AICOLOR_W1_OUT_H_TARGET = Param_AIW1.OUT_H_TARGET;
  wEXIF_INFO->SW_AICOLOR_W1_OUT_S_LO = Param_AIW1.OUT_S_LO;
  wEXIF_INFO->SW_AICOLOR_W1_OUT_S_UP = Param_AIW1.OUT_S_UP;
  wEXIF_INFO->SW_AICOLOR_W1_OUT_S_TARGET = Param_AIW1.OUT_S_TARGET;

  wEXIF_INFO->SW_AICOLOR_W2_OUT_Y_LO = Param_AIW2.OUT_Y_LO;
  wEXIF_INFO->SW_AICOLOR_W2_OUT_Y_UP = Param_AIW2.OUT_Y_UP;
  wEXIF_INFO->SW_AICOLOR_W2_OUT_Y_TARGET = Param_AIW2.OUT_Y_TARGET;
  wEXIF_INFO->SW_AICOLOR_W2_OUT_H_LO = Param_AIW2.OUT_H_LO;
  wEXIF_INFO->SW_AICOLOR_W2_OUT_H_UP = Param_AIW2.OUT_H_UP;
  wEXIF_INFO->SW_AICOLOR_W2_OUT_H_TARGET = Param_AIW2.OUT_H_TARGET;
  wEXIF_INFO->SW_AICOLOR_W2_OUT_S_LO = Param_AIW2.OUT_S_LO;
  wEXIF_INFO->SW_AICOLOR_W2_OUT_S_UP = Param_AIW2.OUT_S_UP;
  wEXIF_INFO->SW_AICOLOR_W2_OUT_S_TARGET = Param_AIW2.OUT_S_TARGET;

  wEXIF_INFO->SW_AICOLOR_W3_OUT_Y_LO = Param_AIW3.OUT_Y_LO;
  wEXIF_INFO->SW_AICOLOR_W3_OUT_Y_UP = Param_AIW3.OUT_Y_UP;
  wEXIF_INFO->SW_AICOLOR_W3_OUT_Y_TARGET = Param_AIW3.OUT_Y_TARGET;
  wEXIF_INFO->SW_AICOLOR_W3_OUT_H_LO = Param_AIW3.OUT_H_LO;
  wEXIF_INFO->SW_AICOLOR_W3_OUT_H_UP = Param_AIW3.OUT_H_UP;
  wEXIF_INFO->SW_AICOLOR_W3_OUT_H_TARGET = Param_AIW3.OUT_H_TARGET;
  wEXIF_INFO->SW_AICOLOR_W3_OUT_S_LO = Param_AIW3.OUT_S_LO;
  wEXIF_INFO->SW_AICOLOR_W3_OUT_S_UP = Param_AIW3.OUT_S_UP;
  wEXIF_INFO->SW_AICOLOR_W3_OUT_S_TARGET = Param_AIW3.OUT_S_TARGET;

  wEXIF_INFO->SW_AICOLOR_RSV0 = DB_AICOLOR_PARAM.AICOLOR_PARAM_RSV_0;
  wEXIF_INFO->SW_AICOLOR_RSV1 = DB_AICOLOR_PARAM.AICOLOR_PARAM_RSV_1;
  wEXIF_INFO->SW_AICOLOR_RSV2 = DB_AICOLOR_PARAM.AICOLOR_PARAM_RSV_2;
  wEXIF_INFO->SW_AICOLOR_RSV3 = DB_AICOLOR_PARAM.AICOLOR_PARAM_RSV_3;

  // AIW1/2/3 WINDOW param interpolation result
  wEXIF_INFO->SW_AICOLOR_Y_W1_RATIO = Param_AIW1.Y_RATIO;
  wEXIF_INFO->SW_AICOLOR_H_W1_RATIO = Param_AIW1.H_RATIO;
  wEXIF_INFO->SW_AICOLOR_S_W1_RATIO = Param_AIW1.S_RATIO;
  wEXIF_INFO->SW_AICOLOR_Y_W2_RATIO = Param_AIW2.Y_RATIO;
  wEXIF_INFO->SW_AICOLOR_H_W2_RATIO = Param_AIW2.H_RATIO;
  wEXIF_INFO->SW_AICOLOR_S_W2_RATIO = Param_AIW2.S_RATIO;
  wEXIF_INFO->SW_AICOLOR_Y_W3_RATIO = Param_AIW3.Y_RATIO;
  wEXIF_INFO->SW_AICOLOR_H_W3_RATIO = Param_AIW3.H_RATIO;
  wEXIF_INFO->SW_AICOLOR_S_W3_RATIO = Param_AIW3.S_RATIO;

  wEXIF_INFO->SW_AICOLOR_Y_W1_RATIO_LO = Param_AIW1.Y_RATIO_LO;
  wEXIF_INFO->SW_AICOLOR_H_W1_RATIO_LO = Param_AIW1.H_RATIO_LO;
  wEXIF_INFO->SW_AICOLOR_S_W1_RATIO_LO = Param_AIW1.S_RATIO_LO;
  wEXIF_INFO->SW_AICOLOR_Y_W2_RATIO_LO = Param_AIW2.Y_RATIO_LO;
  wEXIF_INFO->SW_AICOLOR_H_W2_RATIO_LO = Param_AIW2.H_RATIO_LO;
  wEXIF_INFO->SW_AICOLOR_S_W2_RATIO_LO = Param_AIW2.S_RATIO_LO;
  wEXIF_INFO->SW_AICOLOR_Y_W3_RATIO_LO = Param_AIW3.Y_RATIO_LO;
  wEXIF_INFO->SW_AICOLOR_H_W3_RATIO_LO = Param_AIW3.H_RATIO_LO;
  wEXIF_INFO->SW_AICOLOR_S_W3_RATIO_LO = Param_AIW3.S_RATIO_LO;

  wEXIF_INFO->SW_AICOLOR_Y_W1_OFFSET = Param_AIW1.Y_OFFSET;
  wEXIF_INFO->SW_AICOLOR_H_W1_OFFSET = Param_AIW1.H_OFFSET3;
  wEXIF_INFO->SW_AICOLOR_S_W1_OFFSET1 = Param_AIW1.S_OFFSET1;
  wEXIF_INFO->SW_AICOLOR_S_W1_OFFSET2 = Param_AIW1.S_OFFSET2;
  wEXIF_INFO->SW_AICOLOR_S_W1_OFFSET3 = Param_AIW1.S_OFFSET3;
  wEXIF_INFO->SW_AICOLOR_Y_W2_OFFSET = Param_AIW2.Y_OFFSET;
  wEXIF_INFO->SW_AICOLOR_H_W2_OFFSET = Param_AIW2.H_OFFSET3;
  wEXIF_INFO->SW_AICOLOR_S_W2_OFFSET1 = Param_AIW2.S_OFFSET1;
  wEXIF_INFO->SW_AICOLOR_S_W2_OFFSET2 = Param_AIW2.S_OFFSET2;
  wEXIF_INFO->SW_AICOLOR_S_W2_OFFSET3 = Param_AIW2.S_OFFSET3;
  wEXIF_INFO->SW_AICOLOR_Y_W3_OFFSET = Param_AIW3.Y_OFFSET;
  wEXIF_INFO->SW_AICOLOR_H_W3_OFFSET = Param_AIW3.H_OFFSET3;
  wEXIF_INFO->SW_AICOLOR_S_W3_OFFSET1 = Param_AIW3.S_OFFSET1;
  wEXIF_INFO->SW_AICOLOR_S_W3_OFFSET2 = Param_AIW3.S_OFFSET2;
  wEXIF_INFO->SW_AICOLOR_S_W3_OFFSET3 = Param_AIW3.S_OFFSET3;

  wEXIF_INFO->SW_AICOLOR_Y_W1_VALID_UP = Param_AIW1.Y_VALID_UP;
  wEXIF_INFO->SW_AICOLOR_Y_W1_VALID_LO = Param_AIW1.Y_VALID_LO;
  wEXIF_INFO->SW_AICOLOR_H_W1_VALID_UP = Param_AIW1.H_VALID_UP;
  wEXIF_INFO->SW_AICOLOR_H_W1_VALID_LO = Param_AIW1.H_VALID_LO;
  wEXIF_INFO->SW_AICOLOR_S_W1_TH1 = Param_AIW1.S_TH1;
  wEXIF_INFO->SW_AICOLOR_S_W1_TH2 = Param_AIW1.S_TH2;
  wEXIF_INFO->SW_AICOLOR_Y_W2_VALID_UP = Param_AIW2.Y_VALID_UP;
  wEXIF_INFO->SW_AICOLOR_Y_W2_VALID_LO = Param_AIW2.Y_VALID_LO;
  wEXIF_INFO->SW_AICOLOR_H_W2_VALID_UP = Param_AIW2.H_VALID_UP;
  wEXIF_INFO->SW_AICOLOR_H_W2_VALID_LO = Param_AIW2.H_VALID_LO;
  wEXIF_INFO->SW_AICOLOR_S_W2_TH1 = Param_AIW2.S_TH1;
  wEXIF_INFO->SW_AICOLOR_S_W2_TH2 = Param_AIW2.S_TH2;
  wEXIF_INFO->SW_AICOLOR_Y_W3_VALID_UP = Param_AIW3.Y_VALID_UP;
  wEXIF_INFO->SW_AICOLOR_Y_W3_VALID_LO = Param_AIW3.Y_VALID_LO;
  wEXIF_INFO->SW_AICOLOR_H_W3_VALID_UP = Param_AIW3.H_VALID_UP;
  wEXIF_INFO->SW_AICOLOR_H_W3_VALID_LO = Param_AIW3.H_VALID_LO;
  wEXIF_INFO->SW_AICOLOR_S_W3_TH1 = Param_AIW3.S_TH1;
  wEXIF_INFO->SW_AICOLOR_S_W3_TH2 = Param_AIW3.S_TH2;

  wEXIF_INFO->SW_AICOLOR_RSV_00 = 0;
  wEXIF_INFO->SW_AICOLOR_RSV_01 = Param_AIW1.Y_CONSTRAINT_DIST;
  wEXIF_INFO->SW_AICOLOR_RSV_02 = Param_AIW2.Y_CONSTRAINT_DIST;
  wEXIF_INFO->SW_AICOLOR_RSV_03 = Param_AIW3.Y_CONSTRAINT_DIST;
  wEXIF_INFO->SW_AICOLOR_RSV_04 = Param_AIW1.H_CONSTRAINT_DIST;
  wEXIF_INFO->SW_AICOLOR_RSV_05 = Param_AIW2.H_CONSTRAINT_DIST;
  wEXIF_INFO->SW_AICOLOR_RSV_06 = Param_AIW3.H_CONSTRAINT_DIST;
  wEXIF_INFO->SW_AICOLOR_RSV_07 = (Param_AIW1.H_OFFSET1 << 24) +
  (Param_AIW1.H_OFFSET2 << 16) + (Param_AIW1.H_OFFSET4 << 8) +
  Param_AIW1.H_OFFSET5;
  wEXIF_INFO->SW_AICOLOR_RSV_08 = (Param_AIW2.H_OFFSET1 << 24) +
  (Param_AIW2.H_OFFSET2 << 16) + (Param_AIW2.H_OFFSET4 << 8) +
  Param_AIW2.H_OFFSET5;
  wEXIF_INFO->SW_AICOLOR_RSV_09 = (Param_AIW3.H_OFFSET1 << 24) +
  (Param_AIW3.H_OFFSET2 << 16) + (Param_AIW3.H_OFFSET4 << 8) +
  Param_AIW3.H_OFFSET5;
  wEXIF_INFO->SW_AICOLOR_RSV_10 = (Param_AIW1.POS_L << 24) +
       (Param_AIW1.POS_H << 16) + (Param_AIW1.NEG_L << 8) +
        Param_AIW1.NEG_H;
  wEXIF_INFO->SW_AICOLOR_RSV_11 = (Param_AIW2.POS_L << 24) +
       (Param_AIW2.POS_H << 16) + (Param_AIW2.NEG_L << 8) +
        Param_AIW2.NEG_H;
  wEXIF_INFO->SW_AICOLOR_RSV_12 = (Param_AIW3.POS_L << 24) +
       (Param_AIW3.POS_H << 16) + (Param_AIW3.NEG_L << 8) +
        Param_AIW3.NEG_H;
  wEXIF_INFO->SW_AICOLOR_RSV_13 = 0;

  wEXIF_INFO->SW_VAICOLOR_RSV0 = DB_AICOLOR_PARAM.VAICOLOR_PARAM_RSV_0;
  wEXIF_INFO->SW_VAICOLOR_RSV1 = DB_AICOLOR_PARAM.VAICOLOR_PARAM_RSV_1;
  wEXIF_INFO->SW_VAICOLOR_RSV2 = DB_AICOLOR_PARAM.VAICOLOR_PARAM_RSV_2;
  wEXIF_INFO->SW_VAICOLOR_RSV3 = DB_AICOLOR_PARAM.VAICOLOR_PARAM_RSV_3;

  // Print log to check sw tag has been written
  AICOLOR_LOG_IF(AICOLORdebug, "[%s()] RD check Exif_info has been written\n"
                               "SW_AICOLOR_IS_CAPTURE = %d\n"
                               "UP_CT, LOW_CT = %d, %d\n"
                               "UP_LV, LOW_LV = %d, %d\n"
                               "SW_AICOLOR_DB_VER = %d\n"
                               "SW_AICOLOR_LV_TH = %d\n"
                               "SW_AICOLOR_W1_AI_STA_EN = %d\n"
                               "SW_AICOLOR_W1_LOCAL_EN = %d\n"
                               "SW_AICOLOR_W2_AI_STA_EN = %d\n"
                               "SW_AICOLOR_W2_LOCAL_EN = %d\n"
                               "SW_AICOLOR_W3_AI_STA_EN = %d\n"
                               "SW_AICOLOR_W3_LOCAL_EN = %d\n",
                               __FUNCTION__,
                               wEXIF_INFO->SW_AICOLOR_IS_CAPTURE,
                               wEXIF_INFO->SW_AICOLOR_UP_CT,
                               wEXIF_INFO->SW_AICOLOR_LOW_CT,
                               wEXIF_INFO->SW_AICOLOR_UP_LV,
                               wEXIF_INFO->SW_AICOLOR_LOW_LV,
                               wEXIF_INFO->SW_AICOLOR_DB_VER,
                               wEXIF_INFO->SW_AICOLOR_LV_TH,
                               wEXIF_INFO->SW_AICOLOR_W1_AI_STA_EN,
                               wEXIF_INFO->SW_AICOLOR_W1_LOCAL_EN,
                               wEXIF_INFO->SW_AICOLOR_W2_AI_STA_EN,
                               wEXIF_INFO->SW_AICOLOR_W2_LOCAL_EN,
                               wEXIF_INFO->SW_AICOLOR_W3_AI_STA_EN,
                               wEXIF_INFO->SW_AICOLOR_W3_LOCAL_EN);
}

/*
 * This function assign CSMCS PRV registers as LL table when is_first_time
 * to speed up IIR convergence
 */
void ASSIGN_CSMC_PRV(mtk_img_uapi_regmap_raw_csmc& rwAICOLOR_PRV,
                     isp_fwaicolor_Param const&  DB_FWAICOLOR_LV_LO_CT_LO) {
  // set rwAICOLOR_PRV as LL setting when is_first_time
  // W1
  rwAICOLOR_PRV.CSMC_CM_W1_HUE_0.bits.CSMC_H_W1_L =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W1_L;
  rwAICOLOR_PRV.CSMC_CM_W1_HUE_0.bits.CSMC_H_W1_U =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W1_U;
  rwAICOLOR_PRV.CSMC_CM_W1_HUE_0.bits.CSMC_H_W1_POINT0 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W1_POINT0;
  rwAICOLOR_PRV.CSMC_CM_W1_HUE_1.bits.CSMC_H_W1_POINT1 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W1_POINT1;
  rwAICOLOR_PRV.CSMC_CM_W1_HUE_1.bits.CSMC_H_W1_POINT2 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W1_POINT2;
  rwAICOLOR_PRV.CSMC_CM_W1_HUE_1.bits.CSMC_H_W1_POINT3 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W1_POINT3;
  rwAICOLOR_PRV.CSMC_CM_W1_HUE_2.bits.CSMC_H_W1_POINT4 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W1_POINT4;
  rwAICOLOR_PRV.CSMC_CM_W1_HUE_2.bits.CSMC_H_W1_SLOPE0 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W1_SLOPE0;
  rwAICOLOR_PRV.CSMC_CM_W1_HUE_2.bits.CSMC_H_W1_SLOPE1 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W1_SLOPE1;
  rwAICOLOR_PRV.CSMC_CM_W1_HUE_3.bits.CSMC_H_W1_SLOPE2 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W1_SLOPE2;
  rwAICOLOR_PRV.CSMC_CM_W1_HUE_3.bits.CSMC_H_W1_SLOPE3 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W1_SLOPE3;
  rwAICOLOR_PRV.CSMC_CM_W1_HUE_3.bits.CSMC_H_W1_SLOPE4 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W1_SLOPE4;
  rwAICOLOR_PRV.CSMC_CM_W1_HUE_3.bits.CSMC_H_W1_SLOPE5 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W1_SLOPE5;
  rwAICOLOR_PRV.CSMC_CM_W1_HUE_4.bits.CSMC_H_W1_WGT_LSLOPE =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W1_WGT_LSLOPE;
  rwAICOLOR_PRV.CSMC_CM_W1_HUE_4.bits.CSMC_H_W1_WGT_USLOPE =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W1_WGT_USLOPE;
  rwAICOLOR_PRV.CSMC_CM_W1_LUMA_0.bits.CSMC_Y_W1_L =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W1_L;
  rwAICOLOR_PRV.CSMC_CM_W1_LUMA_0.bits.CSMC_Y_W1_U =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W1_U;
  rwAICOLOR_PRV.CSMC_CM_W1_LUMA_0.bits.CSMC_Y_W1_POINT0 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W1_POINT0;
  rwAICOLOR_PRV.CSMC_CM_W1_LUMA_1.bits.CSMC_Y_W1_POINT1 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W1_POINT1;
  rwAICOLOR_PRV.CSMC_CM_W1_LUMA_1.bits.CSMC_Y_W1_POINT2 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W1_POINT2;
  rwAICOLOR_PRV.CSMC_CM_W1_LUMA_1.bits.CSMC_Y_W1_POINT3 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W1_POINT3;
  rwAICOLOR_PRV.CSMC_CM_W1_LUMA_2.bits.CSMC_Y_W1_POINT4 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W1_POINT4;
  rwAICOLOR_PRV.CSMC_CM_W1_LUMA_2.bits.CSMC_Y_W1_SLOPE0 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W1_SLOPE0;
  rwAICOLOR_PRV.CSMC_CM_W1_LUMA_2.bits.CSMC_Y_W1_SLOPE1 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W1_SLOPE1;
  rwAICOLOR_PRV.CSMC_CM_W1_LUMA_3.bits.CSMC_Y_W1_SLOPE2 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W1_SLOPE2;
  rwAICOLOR_PRV.CSMC_CM_W1_LUMA_3.bits.CSMC_Y_W1_SLOPE3 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W1_SLOPE3;
  rwAICOLOR_PRV.CSMC_CM_W1_LUMA_3.bits.CSMC_Y_W1_SLOPE4 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W1_SLOPE4;
  rwAICOLOR_PRV.CSMC_CM_W1_LUMA_3.bits.CSMC_Y_W1_SLOPE5 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W1_SLOPE5;
  rwAICOLOR_PRV.CSMC_CM_W1_LUMA_4.bits.CSMC_Y_W1_WGT_LSLOPE =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W1_WGT_LSLOPE;
  rwAICOLOR_PRV.CSMC_CM_W1_LUMA_4.bits.CSMC_Y_W1_WGT_USLOPE =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W1_WGT_USLOPE;
  rwAICOLOR_PRV.CSMC_CM_W1_SAT_0.bits.CSMC_S_W1_L =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W1_L;
  rwAICOLOR_PRV.CSMC_CM_W1_SAT_0.bits.CSMC_S_W1_U =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W1_U;
  rwAICOLOR_PRV.CSMC_CM_W1_SAT_0.bits.CSMC_S_W1_POINT0 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W1_POINT0;
  rwAICOLOR_PRV.CSMC_CM_W1_SAT_1.bits.CSMC_S_W1_POINT1 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W1_POINT1;
  rwAICOLOR_PRV.CSMC_CM_W1_SAT_1.bits.CSMC_S_W1_POINT2 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W1_POINT2;
  rwAICOLOR_PRV.CSMC_CM_W1_SAT_1.bits.CSMC_S_W1_POINT3 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W1_POINT3;
  rwAICOLOR_PRV.CSMC_CM_W1_SAT_2.bits.CSMC_S_W1_POINT4 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W1_POINT4;
  rwAICOLOR_PRV.CSMC_CM_W1_SAT_2.bits.CSMC_S_W1_SLOPE0 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W1_SLOPE0;
  rwAICOLOR_PRV.CSMC_CM_W1_SAT_2.bits.CSMC_S_W1_SLOPE1 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W1_SLOPE1;
  rwAICOLOR_PRV.CSMC_CM_W1_SAT_3.bits.CSMC_S_W1_SLOPE2 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W1_SLOPE2;
  rwAICOLOR_PRV.CSMC_CM_W1_SAT_3.bits.CSMC_S_W1_SLOPE3 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W1_SLOPE3;
  rwAICOLOR_PRV.CSMC_CM_W1_SAT_3.bits.CSMC_S_W1_SLOPE4 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W1_SLOPE4;
  rwAICOLOR_PRV.CSMC_CM_W1_SAT_3.bits.CSMC_S_W1_SLOPE5 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W1_SLOPE5;
  rwAICOLOR_PRV.CSMC_CM_W1_SAT_4.bits.CSMC_S_W1_WGT_LSLOPE =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W1_WGT_LSLOPE;
  rwAICOLOR_PRV.CSMC_CM_W1_SAT_4.bits.CSMC_S_W1_WGT_USLOPE =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W1_WGT_USLOPE;

  // W2
  rwAICOLOR_PRV.CSMC_CM_W2_HUE_0.bits.CSMC_H_W2_L =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W2_L;
  rwAICOLOR_PRV.CSMC_CM_W2_HUE_0.bits.CSMC_H_W2_U =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W2_U;
  rwAICOLOR_PRV.CSMC_CM_W2_HUE_0.bits.CSMC_H_W2_POINT0 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W2_POINT0;
  rwAICOLOR_PRV.CSMC_CM_W2_HUE_1.bits.CSMC_H_W2_POINT1 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W2_POINT1;
  rwAICOLOR_PRV.CSMC_CM_W2_HUE_1.bits.CSMC_H_W2_POINT2 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W2_POINT2;
  rwAICOLOR_PRV.CSMC_CM_W2_HUE_1.bits.CSMC_H_W2_POINT3 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W2_POINT3;
  rwAICOLOR_PRV.CSMC_CM_W2_HUE_2.bits.CSMC_H_W2_POINT4 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W2_POINT4;
  rwAICOLOR_PRV.CSMC_CM_W2_HUE_2.bits.CSMC_H_W2_SLOPE0 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W2_SLOPE0;
  rwAICOLOR_PRV.CSMC_CM_W2_HUE_2.bits.CSMC_H_W2_SLOPE1 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W2_SLOPE1;
  rwAICOLOR_PRV.CSMC_CM_W2_HUE_3.bits.CSMC_H_W2_SLOPE2 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W2_SLOPE2;
  rwAICOLOR_PRV.CSMC_CM_W2_HUE_3.bits.CSMC_H_W2_SLOPE3 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W2_SLOPE3;
  rwAICOLOR_PRV.CSMC_CM_W2_HUE_3.bits.CSMC_H_W2_SLOPE4 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W2_SLOPE4;
  rwAICOLOR_PRV.CSMC_CM_W2_HUE_3.bits.CSMC_H_W2_SLOPE5 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W2_SLOPE5;
  rwAICOLOR_PRV.CSMC_CM_W2_HUE_4.bits.CSMC_H_W2_WGT_LSLOPE =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W2_WGT_LSLOPE;
  rwAICOLOR_PRV.CSMC_CM_W2_HUE_4.bits.CSMC_H_W2_WGT_USLOPE =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W2_WGT_USLOPE;
  rwAICOLOR_PRV.CSMC_CM_W2_LUMA_0.bits.CSMC_Y_W2_L =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W2_L;
  rwAICOLOR_PRV.CSMC_CM_W2_LUMA_0.bits.CSMC_Y_W2_U =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W2_U;
  rwAICOLOR_PRV.CSMC_CM_W2_LUMA_0.bits.CSMC_Y_W2_POINT0 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W2_POINT0;
  rwAICOLOR_PRV.CSMC_CM_W2_LUMA_1.bits.CSMC_Y_W2_POINT1 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W2_POINT1;
  rwAICOLOR_PRV.CSMC_CM_W2_LUMA_1.bits.CSMC_Y_W2_POINT2 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W2_POINT2;
  rwAICOLOR_PRV.CSMC_CM_W2_LUMA_1.bits.CSMC_Y_W2_POINT3 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W2_POINT3;
  rwAICOLOR_PRV.CSMC_CM_W2_LUMA_2.bits.CSMC_Y_W2_POINT4 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W2_POINT4;
  rwAICOLOR_PRV.CSMC_CM_W2_LUMA_2.bits.CSMC_Y_W2_SLOPE0 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W2_SLOPE0;
  rwAICOLOR_PRV.CSMC_CM_W2_LUMA_2.bits.CSMC_Y_W2_SLOPE1 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W2_SLOPE1;
  rwAICOLOR_PRV.CSMC_CM_W2_LUMA_3.bits.CSMC_Y_W2_SLOPE2 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W2_SLOPE2;
  rwAICOLOR_PRV.CSMC_CM_W2_LUMA_3.bits.CSMC_Y_W2_SLOPE3 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W2_SLOPE3;
  rwAICOLOR_PRV.CSMC_CM_W2_LUMA_3.bits.CSMC_Y_W2_SLOPE4 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W2_SLOPE4;
  rwAICOLOR_PRV.CSMC_CM_W2_LUMA_3.bits.CSMC_Y_W2_SLOPE5 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W2_SLOPE5;
  rwAICOLOR_PRV.CSMC_CM_W2_LUMA_4.bits.CSMC_Y_W2_WGT_LSLOPE =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W2_WGT_LSLOPE;
  rwAICOLOR_PRV.CSMC_CM_W2_LUMA_4.bits.CSMC_Y_W2_WGT_USLOPE =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W2_WGT_USLOPE;
  rwAICOLOR_PRV.CSMC_CM_W2_SAT_0.bits.CSMC_S_W2_L =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W2_L;
  rwAICOLOR_PRV.CSMC_CM_W2_SAT_0.bits.CSMC_S_W2_U =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W2_U;
  rwAICOLOR_PRV.CSMC_CM_W2_SAT_0.bits.CSMC_S_W2_POINT0 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W2_POINT0;
  rwAICOLOR_PRV.CSMC_CM_W2_SAT_1.bits.CSMC_S_W2_POINT1 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W2_POINT1;
  rwAICOLOR_PRV.CSMC_CM_W2_SAT_1.bits.CSMC_S_W2_POINT2 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W2_POINT2;
  rwAICOLOR_PRV.CSMC_CM_W2_SAT_1.bits.CSMC_S_W2_POINT3 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W2_POINT3;
  rwAICOLOR_PRV.CSMC_CM_W2_SAT_2.bits.CSMC_S_W2_POINT4 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W2_POINT4;
  rwAICOLOR_PRV.CSMC_CM_W2_SAT_2.bits.CSMC_S_W2_SLOPE0 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W2_SLOPE0;
  rwAICOLOR_PRV.CSMC_CM_W2_SAT_2.bits.CSMC_S_W2_SLOPE1 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W2_SLOPE1;
  rwAICOLOR_PRV.CSMC_CM_W2_SAT_3.bits.CSMC_S_W2_SLOPE2 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W2_SLOPE2;
  rwAICOLOR_PRV.CSMC_CM_W2_SAT_3.bits.CSMC_S_W2_SLOPE3 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W2_SLOPE3;
  rwAICOLOR_PRV.CSMC_CM_W2_SAT_3.bits.CSMC_S_W2_SLOPE4 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W2_SLOPE4;
  rwAICOLOR_PRV.CSMC_CM_W2_SAT_3.bits.CSMC_S_W2_SLOPE5 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W2_SLOPE5;
  rwAICOLOR_PRV.CSMC_CM_W2_SAT_4.bits.CSMC_S_W2_WGT_LSLOPE =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W2_WGT_LSLOPE;
  rwAICOLOR_PRV.CSMC_CM_W2_SAT_4.bits.CSMC_S_W2_WGT_USLOPE =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W2_WGT_USLOPE;

  // W3
  rwAICOLOR_PRV.CSMC_CM_W3_HUE_0.bits.CSMC_H_W3_L =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W3_L;
  rwAICOLOR_PRV.CSMC_CM_W3_HUE_0.bits.CSMC_H_W3_U =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W3_U;
  rwAICOLOR_PRV.CSMC_CM_W3_HUE_0.bits.CSMC_H_W3_POINT0 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W3_POINT0;
  rwAICOLOR_PRV.CSMC_CM_W3_HUE_1.bits.CSMC_H_W3_POINT1 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W3_POINT1;
  rwAICOLOR_PRV.CSMC_CM_W3_HUE_1.bits.CSMC_H_W3_POINT2 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W3_POINT2;
  rwAICOLOR_PRV.CSMC_CM_W3_HUE_1.bits.CSMC_H_W3_POINT3 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W3_POINT3;
  rwAICOLOR_PRV.CSMC_CM_W3_HUE_2.bits.CSMC_H_W3_POINT4 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W3_POINT4;
  rwAICOLOR_PRV.CSMC_CM_W3_HUE_2.bits.CSMC_H_W3_SLOPE0 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W3_SLOPE0;
  rwAICOLOR_PRV.CSMC_CM_W3_HUE_2.bits.CSMC_H_W3_SLOPE1 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W3_SLOPE1;
  rwAICOLOR_PRV.CSMC_CM_W3_HUE_3.bits.CSMC_H_W3_SLOPE2 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W3_SLOPE2;
  rwAICOLOR_PRV.CSMC_CM_W3_HUE_3.bits.CSMC_H_W3_SLOPE3 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W3_SLOPE3;
  rwAICOLOR_PRV.CSMC_CM_W3_HUE_3.bits.CSMC_H_W3_SLOPE4 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W3_SLOPE4;
  rwAICOLOR_PRV.CSMC_CM_W3_HUE_3.bits.CSMC_H_W3_SLOPE5 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W3_SLOPE5;
  rwAICOLOR_PRV.CSMC_CM_W3_HUE_4.bits.CSMC_H_W3_WGT_LSLOPE =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W3_WGT_LSLOPE;
  rwAICOLOR_PRV.CSMC_CM_W3_HUE_4.bits.CSMC_H_W3_WGT_USLOPE =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_H_W3_WGT_USLOPE;
  rwAICOLOR_PRV.CSMC_CM_W3_LUMA_0.bits.CSMC_Y_W3_L =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W3_L;
  rwAICOLOR_PRV.CSMC_CM_W3_LUMA_0.bits.CSMC_Y_W3_U =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W3_U;
  rwAICOLOR_PRV.CSMC_CM_W3_LUMA_0.bits.CSMC_Y_W3_POINT0 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W3_POINT0;
  rwAICOLOR_PRV.CSMC_CM_W3_LUMA_1.bits.CSMC_Y_W3_POINT1 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W3_POINT1;
  rwAICOLOR_PRV.CSMC_CM_W3_LUMA_1.bits.CSMC_Y_W3_POINT2 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W3_POINT2;
  rwAICOLOR_PRV.CSMC_CM_W3_LUMA_1.bits.CSMC_Y_W3_POINT3 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W3_POINT3;
  rwAICOLOR_PRV.CSMC_CM_W3_LUMA_2.bits.CSMC_Y_W3_POINT4 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W3_POINT4;
  rwAICOLOR_PRV.CSMC_CM_W3_LUMA_2.bits.CSMC_Y_W3_SLOPE0 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W3_SLOPE0;
  rwAICOLOR_PRV.CSMC_CM_W3_LUMA_2.bits.CSMC_Y_W3_SLOPE1 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W3_SLOPE1;
  rwAICOLOR_PRV.CSMC_CM_W3_LUMA_3.bits.CSMC_Y_W3_SLOPE2 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W3_SLOPE2;
  rwAICOLOR_PRV.CSMC_CM_W3_LUMA_3.bits.CSMC_Y_W3_SLOPE3 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W3_SLOPE3;
  rwAICOLOR_PRV.CSMC_CM_W3_LUMA_3.bits.CSMC_Y_W3_SLOPE4 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W3_SLOPE4;
  rwAICOLOR_PRV.CSMC_CM_W3_LUMA_3.bits.CSMC_Y_W3_SLOPE5 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W3_SLOPE5;
  rwAICOLOR_PRV.CSMC_CM_W3_LUMA_4.bits.CSMC_Y_W3_WGT_LSLOPE =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W3_WGT_LSLOPE;
  rwAICOLOR_PRV.CSMC_CM_W3_LUMA_4.bits.CSMC_Y_W3_WGT_USLOPE =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_Y_W3_WGT_USLOPE;
  rwAICOLOR_PRV.CSMC_CM_W3_SAT_0.bits.CSMC_S_W3_L =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W3_L;
  rwAICOLOR_PRV.CSMC_CM_W3_SAT_0.bits.CSMC_S_W3_U =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W3_U;
  rwAICOLOR_PRV.CSMC_CM_W3_SAT_0.bits.CSMC_S_W3_POINT0 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W3_POINT0;
  rwAICOLOR_PRV.CSMC_CM_W3_SAT_1.bits.CSMC_S_W3_POINT1 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W3_POINT1;
  rwAICOLOR_PRV.CSMC_CM_W3_SAT_1.bits.CSMC_S_W3_POINT2 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W3_POINT2;
  rwAICOLOR_PRV.CSMC_CM_W3_SAT_1.bits.CSMC_S_W3_POINT3 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W3_POINT3;
  rwAICOLOR_PRV.CSMC_CM_W3_SAT_2.bits.CSMC_S_W3_POINT4 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W3_POINT4;
  rwAICOLOR_PRV.CSMC_CM_W3_SAT_2.bits.CSMC_S_W3_SLOPE0 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W3_SLOPE0;
  rwAICOLOR_PRV.CSMC_CM_W3_SAT_2.bits.CSMC_S_W3_SLOPE1 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W3_SLOPE1;
  rwAICOLOR_PRV.CSMC_CM_W3_SAT_3.bits.CSMC_S_W3_SLOPE2 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W3_SLOPE2;
  rwAICOLOR_PRV.CSMC_CM_W3_SAT_3.bits.CSMC_S_W3_SLOPE3 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W3_SLOPE3;
  rwAICOLOR_PRV.CSMC_CM_W3_SAT_3.bits.CSMC_S_W3_SLOPE4 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W3_SLOPE4;
  rwAICOLOR_PRV.CSMC_CM_W3_SAT_3.bits.CSMC_S_W3_SLOPE5 =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W3_SLOPE5;
  rwAICOLOR_PRV.CSMC_CM_W3_SAT_4.bits.CSMC_S_W3_WGT_LSLOPE =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W3_WGT_LSLOPE;
  rwAICOLOR_PRV.CSMC_CM_W3_SAT_4.bits.CSMC_S_W3_WGT_USLOPE =
      DB_FWAICOLOR_LV_LO_CT_LO.CSMC_S_W3_WGT_USLOPE;
}

/*
 * This function assign YHS boundary of PRV registers
 */
void ASSIGN_YHS_BND_PRV(mtk_img_uapi_regmap_raw_csmc rwAICOLOR_PRV,
                    ISP_AICOLOR_PRV_INFO* info_prv) {
  info_prv->w1_yhs_bound.Y_LO =
    (rwAICOLOR_PRV.CSMC_CM_W1_LUMA_0.bits.CSMC_Y_W1_L + 2) >> 2;
  info_prv->w1_yhs_bound.Y_UP =
    (rwAICOLOR_PRV.CSMC_CM_W1_LUMA_0.bits.CSMC_Y_W1_U + 2) >> 2;
  info_prv->w1_yhs_bound.SRC_Y =
    (rwAICOLOR_PRV.CSMC_CM_W1_LUMA_1.bits.CSMC_Y_W1_POINT2 + 2) >> 2;
  info_prv->w1_yhs_bound.H_LO =
    ((rwAICOLOR_PRV.CSMC_CM_W1_HUE_0.bits.CSMC_H_W1_L * 360) + 512) >> 10;
  info_prv->w1_yhs_bound.H_UP =
    ((rwAICOLOR_PRV.CSMC_CM_W1_HUE_0.bits.CSMC_H_W1_U * 360) + 512) >> 10;
  info_prv->w1_yhs_bound.SRC_H =
    ((rwAICOLOR_PRV.CSMC_CM_W1_HUE_1.bits.CSMC_H_W1_POINT2 * 360) + 512) >> 10;
  info_prv->w1_yhs_bound.S_LO =
    rwAICOLOR_PRV.CSMC_CM_W1_SAT_0.bits.CSMC_S_W1_L;
  info_prv->w1_yhs_bound.S_UP =
    rwAICOLOR_PRV.CSMC_CM_W1_SAT_0.bits.CSMC_S_W1_U;
  info_prv->w1_yhs_bound.SRC_S =
    rwAICOLOR_PRV.CSMC_CM_W1_SAT_1.bits.CSMC_S_W1_POINT2;

  info_prv->w2_yhs_bound.Y_LO =
    (rwAICOLOR_PRV.CSMC_CM_W2_LUMA_0.bits.CSMC_Y_W2_L + 2) >> 2;
  info_prv->w2_yhs_bound.Y_UP =
    (rwAICOLOR_PRV.CSMC_CM_W2_LUMA_0.bits.CSMC_Y_W2_U + 2) >> 2;
  info_prv->w2_yhs_bound.SRC_Y =
    (rwAICOLOR_PRV.CSMC_CM_W2_LUMA_1.bits.CSMC_Y_W2_POINT2 + 2) >> 2;
  info_prv->w2_yhs_bound.H_LO =
    ((rwAICOLOR_PRV.CSMC_CM_W2_HUE_0.bits.CSMC_H_W2_L * 360) + 512) >> 10;
  info_prv->w2_yhs_bound.H_UP =
    ((rwAICOLOR_PRV.CSMC_CM_W2_HUE_0.bits.CSMC_H_W2_U * 360) + 512) >> 10;
  info_prv->w2_yhs_bound.SRC_H =
    ((rwAICOLOR_PRV.CSMC_CM_W2_HUE_1.bits.CSMC_H_W2_POINT2 * 360) + 512) >> 10;
  info_prv->w2_yhs_bound.S_LO =
    rwAICOLOR_PRV.CSMC_CM_W2_SAT_0.bits.CSMC_S_W2_L;
  info_prv->w2_yhs_bound.S_UP =
    rwAICOLOR_PRV.CSMC_CM_W2_SAT_0.bits.CSMC_S_W2_U;
  info_prv->w2_yhs_bound.SRC_S =
    rwAICOLOR_PRV.CSMC_CM_W2_SAT_1.bits.CSMC_S_W2_POINT2;

  info_prv->w3_yhs_bound.Y_LO =
    (rwAICOLOR_PRV.CSMC_CM_W3_LUMA_0.bits.CSMC_Y_W3_L + 2) >> 2;
  info_prv->w3_yhs_bound.Y_UP =
    (rwAICOLOR_PRV.CSMC_CM_W3_LUMA_0.bits.CSMC_Y_W3_U + 2) >> 2;
  info_prv->w3_yhs_bound.SRC_Y =
    (rwAICOLOR_PRV.CSMC_CM_W3_LUMA_1.bits.CSMC_Y_W3_POINT2 + 2) >> 2;
  info_prv->w3_yhs_bound.H_LO =
    ((rwAICOLOR_PRV.CSMC_CM_W3_HUE_0.bits.CSMC_H_W3_L * 360) + 512) >> 10;
  info_prv->w3_yhs_bound.H_UP =
    ((rwAICOLOR_PRV.CSMC_CM_W3_HUE_0.bits.CSMC_H_W3_U * 360) + 512) >> 10;
  info_prv->w3_yhs_bound.SRC_H =
    ((rwAICOLOR_PRV.CSMC_CM_W3_HUE_1.bits.CSMC_H_W3_POINT2 * 360) + 512) >> 10;
  info_prv->w3_yhs_bound.S_LO =
    rwAICOLOR_PRV.CSMC_CM_W3_SAT_0.bits.CSMC_S_W3_L;
  info_prv->w3_yhs_bound.S_UP =
    rwAICOLOR_PRV.CSMC_CM_W3_SAT_0.bits.CSMC_S_W3_U;
  info_prv->w3_yhs_bound.SRC_S =
    rwAICOLOR_PRV.CSMC_CM_W3_SAT_1.bits.CSMC_S_W3_POINT2;

  AICOLOR_LOG_IF(AICOLORdebug,
    "[%s()] YHS PRV W1 Y(%d/%d/%d), H(%d/%d/%d), S(%d/%d/%d)\n", __FUNCTION__,
    info_prv->w1_yhs_bound.SRC_Y, info_prv->w1_yhs_bound.Y_UP,
    info_prv->w1_yhs_bound.Y_LO,
    info_prv->w1_yhs_bound.SRC_H, info_prv->w1_yhs_bound.H_UP,
    info_prv->w1_yhs_bound.H_LO,
    info_prv->w1_yhs_bound.SRC_S, info_prv->w1_yhs_bound.S_UP,
    info_prv->w1_yhs_bound.S_LO);

  AICOLOR_LOG_IF(AICOLORdebug,
    "[%s()] YHS PRV W2 Y(%d/%d/%d), H(%d/%d/%d), S(%d/%d/%d)\n", __FUNCTION__,
    info_prv->w2_yhs_bound.SRC_Y,  info_prv->w2_yhs_bound.Y_UP,
    info_prv->w2_yhs_bound.Y_LO,
    info_prv->w2_yhs_bound.SRC_H,  info_prv->w2_yhs_bound.H_UP,
    info_prv->w2_yhs_bound.H_LO,
    info_prv->w2_yhs_bound.SRC_S,  info_prv->w2_yhs_bound.S_UP,
    info_prv->w2_yhs_bound.S_LO);

  AICOLOR_LOG_IF(AICOLORdebug,
    "[%s()] YHS PRV W3 Y(%d/%d/%d), H(%d/%d/%d), S(%d/%d/%d)\n", __FUNCTION__,
    info_prv->w3_yhs_bound.SRC_Y,  info_prv->w3_yhs_bound.Y_UP,
    info_prv->w3_yhs_bound.Y_LO,
    info_prv->w3_yhs_bound.SRC_H,  info_prv->w3_yhs_bound.H_UP,
    info_prv->w3_yhs_bound.H_LO,
    info_prv->w3_yhs_bound.SRC_S,  info_prv->w3_yhs_bound.S_UP,
    info_prv->w3_yhs_bound.S_LO);
}

/*
 * This function do Unpack CSMCS output
 * Where input is csmcso(18*1), ouput is csmcs_out
 */
void Unpack_CSMCS(const uint32_t* csmcso,
                  ISP_AICOLOR_CSMCS_OUT& csmcs_out) {
  AICOLOR_LOG_IF(AICOLORdebug, "[%s()] Unpack_CSMCS start\n", __FUNCTION__);
  csmcs_out.w1_yuv_bound.y_max = csmcso[0] >> 16;
  csmcs_out.w1_yuv_bound.y_max = csmcs_out.w1_yuv_bound.y_max & 0xff;
  csmcs_out.w1_yuv_bound.u_max =
    (csmcso[0] - (csmcs_out.w1_yuv_bound.y_max << 16)) >> 8;
  csmcs_out.w1_yuv_bound.u_max = csmcs_out.w1_yuv_bound.u_max & 0xff;
  csmcs_out.w1_yuv_bound.v_max = csmcso[0] -
    (csmcs_out.w1_yuv_bound.y_max << 16) - (csmcs_out.w1_yuv_bound.u_max << 8);
  csmcs_out.w1_yuv_bound.v_max = csmcs_out.w1_yuv_bound.v_max & 0xff;
  csmcs_out.w1_yuv_bound.y_min = csmcso[1] >> 16;
  csmcs_out.w1_yuv_bound.y_min = csmcs_out.w1_yuv_bound.y_min & 0xff;
  csmcs_out.w1_yuv_bound.u_min =
    (csmcso[1] - (csmcs_out.w1_yuv_bound.y_min << 16)) >> 8;
  csmcs_out.w1_yuv_bound.u_min = csmcs_out.w1_yuv_bound.u_min & 0xff;
  csmcs_out.w1_yuv_bound.v_min = csmcso[1] -
    (csmcs_out.w1_yuv_bound.y_min << 16) - (csmcs_out.w1_yuv_bound.u_min << 8);
  csmcs_out.w1_yuv_bound.v_min = csmcs_out.w1_yuv_bound.v_min & 0xff;
  csmcs_out.w1_yuv_bound.y_sum = csmcso[2];
  csmcs_out.w1_yuv_bound.y_sum = csmcs_out.w1_yuv_bound.y_sum & 0x7fffffff;
  csmcs_out.w1_yuv_bound.u_sum = csmcso[3];
  csmcs_out.w1_yuv_bound.u_sum = csmcs_out.w1_yuv_bound.u_sum & 0x7fffffff;
  csmcs_out.w1_yuv_bound.v_sum = csmcso[4];
  csmcs_out.w1_yuv_bound.v_sum = csmcs_out.w1_yuv_bound.v_sum & 0x7fffffff;

  csmcs_out.w2_yuv_bound.y_max = csmcso[5] >> 16;
  csmcs_out.w2_yuv_bound.y_max = csmcs_out.w2_yuv_bound.y_max & 0xff;
  csmcs_out.w2_yuv_bound.u_max =
    (csmcso[5] - (csmcs_out.w2_yuv_bound.y_max << 16)) >> 8;
  csmcs_out.w2_yuv_bound.u_max = csmcs_out.w2_yuv_bound.u_max & 0xff;
  csmcs_out.w2_yuv_bound.v_max = csmcso[5] -
    (csmcs_out.w2_yuv_bound.y_max << 16) - (csmcs_out.w2_yuv_bound.u_max << 8);
  csmcs_out.w2_yuv_bound.v_max = csmcs_out.w2_yuv_bound.v_max & 0xff;
  csmcs_out.w2_yuv_bound.y_min = csmcso[6] >> 16;
  csmcs_out.w2_yuv_bound.y_min = csmcs_out.w2_yuv_bound.y_min & 0xff;
  csmcs_out.w2_yuv_bound.u_min =
    (csmcso[6] - (csmcs_out.w2_yuv_bound.y_min << 16)) >> 8;
  csmcs_out.w2_yuv_bound.u_min = csmcs_out.w2_yuv_bound.u_min & 0xff;
  csmcs_out.w2_yuv_bound.v_min = csmcso[6] -
    (csmcs_out.w2_yuv_bound.y_min << 16) - (csmcs_out.w2_yuv_bound.u_min << 8);
  csmcs_out.w2_yuv_bound.v_min = csmcs_out.w2_yuv_bound.v_min & 0xff;
  csmcs_out.w2_yuv_bound.y_sum = csmcso[7];
  csmcs_out.w2_yuv_bound.y_sum = csmcs_out.w2_yuv_bound.y_sum & 0x7fffffff;
  csmcs_out.w2_yuv_bound.u_sum = csmcso[8];
  csmcs_out.w2_yuv_bound.u_sum = csmcs_out.w2_yuv_bound.u_sum & 0x7fffffff;
  csmcs_out.w2_yuv_bound.v_sum = csmcso[9];
  csmcs_out.w2_yuv_bound.v_sum = csmcs_out.w2_yuv_bound.v_sum & 0x7fffffff;

  csmcs_out.w3_yuv_bound.y_max = csmcso[10] >> 16;
  csmcs_out.w3_yuv_bound.y_max = csmcs_out.w3_yuv_bound.y_max & 0xff;
  csmcs_out.w3_yuv_bound.u_max =
    (csmcso[10] - (csmcs_out.w3_yuv_bound.y_max << 16)) >> 8;
  csmcs_out.w3_yuv_bound.u_max = csmcs_out.w3_yuv_bound.u_max & 0xff;
  csmcs_out.w3_yuv_bound.v_max = csmcso[10] -
    (csmcs_out.w3_yuv_bound.y_max << 16) - (csmcs_out.w3_yuv_bound.u_max << 8);
  csmcs_out.w3_yuv_bound.v_max = csmcs_out.w3_yuv_bound.v_max & 0xff;
  csmcs_out.w3_yuv_bound.y_min = csmcso[11] >> 16;
  csmcs_out.w3_yuv_bound.y_min = csmcs_out.w3_yuv_bound.y_min & 0xff;
  csmcs_out.w3_yuv_bound.u_min =
    (csmcso[11] - (csmcs_out.w3_yuv_bound.y_min << 16)) >> 8;
  csmcs_out.w3_yuv_bound.u_min = csmcs_out.w3_yuv_bound.u_min & 0xff;
  csmcs_out.w3_yuv_bound.v_min = csmcso[11] -
    (csmcs_out.w3_yuv_bound.y_min << 16) - (csmcs_out.w3_yuv_bound.u_min << 8);
  csmcs_out.w3_yuv_bound.v_min = csmcs_out.w3_yuv_bound.v_min & 0xff;
  csmcs_out.w3_yuv_bound.y_sum = csmcso[12];
  csmcs_out.w3_yuv_bound.y_sum = csmcs_out.w3_yuv_bound.y_sum & 0x7fffffff;
  csmcs_out.w3_yuv_bound.u_sum = csmcso[13];
  csmcs_out.w3_yuv_bound.u_sum = csmcs_out.w3_yuv_bound.u_sum & 0x7fffffff;
  csmcs_out.w3_yuv_bound.v_sum = csmcso[14];
  csmcs_out.w3_yuv_bound.v_sum = csmcs_out.w3_yuv_bound.v_sum & 0x7fffffff;

  csmcs_out.w1_yuv_bound.counter = csmcso[15];
  csmcs_out.w1_yuv_bound.counter = csmcs_out.w1_yuv_bound.counter & 0x7fffffff;
  csmcs_out.w2_yuv_bound.counter = csmcso[16];
  csmcs_out.w2_yuv_bound.counter = csmcs_out.w2_yuv_bound.counter & 0x7fffffff;
  csmcs_out.w3_yuv_bound.counter = csmcso[17];
  csmcs_out.w3_yuv_bound.counter = csmcs_out.w3_yuv_bound.counter & 0x7fffffff;
  AICOLOR_LOG_IF(AICOLORdebug, "[%s()] Unpack_CSMCS result:\n"
                               "w1_yuv_bound.y_max = %d, "
                               "w1_yuv_bound.u_max = %d, "
                               "w1_yuv_bound.v_max = %d, "
                               "w1_yuv_bound.y_min = %d, "
                               "w1_yuv_bound.u_min = %d, "
                               "w1_yuv_bound.v_min = %d, "
                               "w1_yuv_bound.y_sum = %d, "
                               "w1_yuv_bound.u_sum = %d, "
                               "w1_yuv_bound.v_sum = %d, "
                               "w1_yuv_bound.counter = %d\n"
                               "w2_yuv_bound.y_max = %d, "
                               "w2_yuv_bound.u_max = %d, "
                               "w2_yuv_bound.v_max = %d, "
                               "w2_yuv_bound.y_min = %d, "
                               "w2_yuv_bound.u_min = %d, "
                               "w2_yuv_bound.v_min = %d, "
                               "w2_yuv_bound.y_sum = %d, "
                               "w2_yuv_bound.u_sum = %d, "
                               "w2_yuv_bound.v_sum = %d, "
                               "w2_yuv_bound.counter = %d\n"
                               "w3_yuv_bound.y_max = %d, "
                               "w3_yuv_bound.u_max = %d, "
                               "w3_yuv_bound.v_max = %d, "
                               "w3_yuv_bound.y_min = %d, "
                               "w3_yuv_bound.u_min = %d, "
                               "w3_yuv_bound.v_min = %d, "
                               "w3_yuv_bound.y_sum = %d, "
                               "w3_yuv_bound.u_sum = %d, "
                               "w3_yuv_bound.v_sum = %d, "
                               "w3_yuv_bound.counter = %d\n",
                               __FUNCTION__, csmcs_out.w1_yuv_bound.y_max,
                               csmcs_out.w1_yuv_bound.u_max,
                               csmcs_out.w1_yuv_bound.v_max,
                               csmcs_out.w1_yuv_bound.y_min,
                               csmcs_out.w1_yuv_bound.u_min,
                               csmcs_out.w1_yuv_bound.v_min,
                               csmcs_out.w1_yuv_bound.y_sum,
                               csmcs_out.w1_yuv_bound.u_sum,
                               csmcs_out.w1_yuv_bound.v_sum,
                               csmcs_out.w1_yuv_bound.counter,
                               csmcs_out.w2_yuv_bound.y_max,
                               csmcs_out.w2_yuv_bound.u_max,
                               csmcs_out.w2_yuv_bound.v_max,
                               csmcs_out.w2_yuv_bound.y_min,
                               csmcs_out.w2_yuv_bound.u_min,
                               csmcs_out.w2_yuv_bound.v_min,
                               csmcs_out.w2_yuv_bound.y_sum,
                               csmcs_out.w2_yuv_bound.u_sum,
                               csmcs_out.w2_yuv_bound.v_sum,
                               csmcs_out.w2_yuv_bound.counter,
                               csmcs_out.w3_yuv_bound.y_max,
                               csmcs_out.w3_yuv_bound.u_max,
                               csmcs_out.w3_yuv_bound.v_max,
                               csmcs_out.w3_yuv_bound.y_min,
                               csmcs_out.w3_yuv_bound.u_min,
                               csmcs_out.w3_yuv_bound.v_min,
                               csmcs_out.w3_yuv_bound.y_sum,
                               csmcs_out.w3_yuv_bound.u_sum,
                               csmcs_out.w3_yuv_bound.v_sum,
                               csmcs_out.w3_yuv_bound.counter);
  AICOLOR_LOG_IF(AICOLORdebug, "[%s()] Unpack_CSMCS end\n", __FUNCTION__);
}

/*
 * This function do YUV2YHS with CSMCS upper/lower bound, source point
 * Where input is AICOLOR_YUV_BOUND, output is AICOLOR_YHS_BOUND
 */
void YUV2YHS_AICOLOR_BOUND(AICOLOR_YUV_BOUND& yuv_bound,
    AICOLOR_YHS_BOUND& yhs_bound, AI_SEG_LABEL label) {
    int32_t Cb, Cr;

  yhs_bound.Y_UP = yuv_bound.y_max;
  yhs_bound.Y_LO = yuv_bound.y_min;

  if (label == eAISegPerson) {
    // H up bound
    Cb = yuv_bound.u_min - 128;
    Cr = yuv_bound.v_min - 128;
    if (Cb == 0) { Cb++; }  // to avoid divide zero
    yhs_bound.H_UP = (int32_t)((atan2(Cr, Cb) * 180 / PI) + 0.5 + 360) % 360;

    // S up bound
    Cb = yuv_bound.u_min - 128;
    Cr = yuv_bound.v_max - 128;
    if (Cb == 0) { Cb++; }  // to avoid divide zero
    yhs_bound.S_UP = sqrt(Cb * Cb + Cr * Cr);

    // H lo bound
    Cb = yuv_bound.u_max - 128;
    Cr = yuv_bound.v_max - 128;
    if (Cb == 0) { Cb++; }  // to avoid divide zero
    yhs_bound.H_LO = (int32_t)((atan2(Cr, Cb) * 180 / PI) + 0.5 + 360) % 360;

    // S lo bound
    Cb = (yuv_bound.u_max <= 128) ? yuv_bound.u_max - 128 : 0;
    Cr = (yuv_bound.v_min >= 128) ? yuv_bound.v_min - 128 : 0;
    if (Cb == 0) { Cb++; }  // to avoid divide zero
    yhs_bound.S_LO = sqrt(Cb * Cb + Cr * Cr);
  } else if (label == eAISegSky) {
    // H up bound
    Cb = yuv_bound.u_max - 128;
    Cr = yuv_bound.v_max - 128;
    if (Cb == 0) { Cb++; }  // to avoid divide zero
    yhs_bound.H_UP =
      ((int32_t)((atan2(Cr, Cb) * 180 / PI) + 0.5 + 360) % 360 < 90) ?
      ((int32_t)((atan2(Cr, Cb) * 180 / PI) + 0.5 + 360) % 360 + 360) :
      ((int32_t)((atan2(Cr, Cb) * 180 / PI) + 0.5 + 360) % 360);

    // S up bound
    Cb = yuv_bound.u_max - 128;
    Cr = yuv_bound.v_min - 128;
    if (Cb == 0) { Cb++; }  // to avoid divide zero
    yhs_bound.S_UP = sqrt(Cb * Cb + Cr * Cr);

    // H lo bound
    Cb = yuv_bound.u_min - 128;
    Cr = yuv_bound.v_min - 128;
    if (Cb == 0) { Cb++; }  // to avoid divide zero
    yhs_bound.H_LO = (int32_t)((atan2(Cr, Cb) * 180 / PI) + 0.5 + 360) % 360;

    // S lo bound
    Cb = (yuv_bound.u_min >= 128) ? yuv_bound.u_min - 128 : 0;
    Cr = (yuv_bound.v_max <= 128) ? yuv_bound.v_max - 128 : 0;
    if (Cb == 0) { Cb++; }  // to avoid divide zero
    yhs_bound.S_LO = sqrt(Cb * Cb + Cr * Cr);
  } else if (label == eAISegPlant) {
    // H up bound
    Cb = yuv_bound.u_max - 128;
    Cr = yuv_bound.v_min - 128;
    if (Cb == 0) { Cb++; }  // to avoid divide zero
    yhs_bound.H_UP = (int32_t)((atan2(Cr, Cb) * 180 / PI) + 0.5 + 360) % 360;

    // S up bound
    Cb = yuv_bound.u_min - 128;
    Cr = yuv_bound.v_min - 128;
    if (Cb == 0) { Cb++; }  // to avoid divide zero
    yhs_bound.S_UP = sqrt(Cb * Cb + Cr * Cr);

    // H lo bound
    Cb = yuv_bound.u_min - 128;
    Cr = yuv_bound.v_max - 128;
    if (Cb == 0) { Cb++; }  // to avoid divide zero
    yhs_bound.H_LO = (int32_t)((atan2(Cr, Cb) * 180 / PI) + 0.5 + 360) % 360;

    // S lo bound
    Cb = (yuv_bound.u_max <= 128) ? yuv_bound.u_max - 128 : 0;
    Cr = (yuv_bound.v_max <= 128) ? yuv_bound.v_max - 128 : 0;
    if (Cb == 0) { Cb++; }  // to avoid divide zero
    yhs_bound.S_LO = sqrt(Cb * Cb + Cr * Cr);
  } else {}

  // src
  Cb = yuv_bound.u_sum / yuv_bound.counter - 128;
  Cr = yuv_bound.v_sum / yuv_bound.counter - 128;
  if (Cb == 0) { Cb++; }  // to avoid divide zero
  yhs_bound.SRC_Y = yuv_bound.y_sum / yuv_bound.counter;
  yhs_bound.SRC_H = (int32_t)((atan2(Cr, Cb) * 180 / PI) + 0.5 + 360) % 360;
  yhs_bound.SRC_S = sqrt(Cb * Cb + Cr*Cr);

  if (yhs_bound.SRC_Y >= yhs_bound.Y_UP) {
    yhs_bound.Y_UP = ((yhs_bound.SRC_Y + 1) > 255 ?
      255 : (yhs_bound.SRC_Y + 1));
  }
  if (yhs_bound.SRC_Y <= yhs_bound.Y_LO) {
    yhs_bound.Y_LO = ((yhs_bound.SRC_Y - 1) < 0 ? 0 : (yhs_bound.SRC_Y - 1));
  }
  if (yhs_bound.SRC_H >= yhs_bound.H_UP) {
    yhs_bound.H_UP = ((yhs_bound.SRC_H + 1) > 360 ?
      360 : (yhs_bound.SRC_H + 1));
  }
  if (yhs_bound.SRC_H <= yhs_bound.H_LO) {
    yhs_bound.H_LO = ((yhs_bound.SRC_H - 1) < 0 ? 0 : (yhs_bound.SRC_H - 1));
  }
  if (yhs_bound.SRC_S >= yhs_bound.S_UP) {
    yhs_bound.S_UP = ((yhs_bound.SRC_S + 1) > 128 ?
      128 : (yhs_bound.SRC_S + 1));
  }
  if (yhs_bound.SRC_S <= yhs_bound.S_LO) {
    yhs_bound.S_LO = ((yhs_bound.SRC_S - 1) < 0 ? 0 : (yhs_bound.SRC_S - 1));
  }

  AICOLOR_LOG_IF(AICOLORdebug, "[%s()] YUV2YHS_AICOLOR_BOUND result: "
                               "yhs_bound.Y_UP = %d, "
                               "yhs_bound.H_UP = %d, "
                               "yhs_bound.S_UP = %d, "
                               "yhs_bound.Y_LO = %d, "
                               "yhs_bound.H_LO = %d, "
                               "yhs_bound.S_LO = %d, "
                               "yhs_bound.SRC_Y = %d, "
                               "yhs_bound.SRC_H = %d, "
                               "yhs_bound.SRC_S = %d, ", __FUNCTION__,
                               yhs_bound.Y_UP, yhs_bound.H_UP, yhs_bound.S_UP,
                               yhs_bound.Y_LO, yhs_bound.H_LO, yhs_bound.S_LO,
                               yhs_bound.SRC_Y, yhs_bound.SRC_H,
                               yhs_bound.SRC_S);
}

// Read rwAICOLOR_PRV to Final FWAICOLOR TBL
void Read_FWAICOLOR_TBL_Prv(WINDOW& Final_W1, WINDOW& Final_W2,
                            WINDOW& Final_W3,
                            mtk_img_uapi_regmap_raw_csmc& rwAICOLOR_PRV) {
  // Final_W1
  Final_W1.H.Input[0] = rwAICOLOR_PRV.CSMC_CM_W1_HUE_0.bits.CSMC_H_W1_L;
  Final_W1.H.Input[1] = rwAICOLOR_PRV.CSMC_CM_W1_HUE_0.bits.CSMC_H_W1_POINT0;
  Final_W1.H.Input[2] = rwAICOLOR_PRV.CSMC_CM_W1_HUE_1.bits.CSMC_H_W1_POINT1;
  Final_W1.H.Input[3] = rwAICOLOR_PRV.CSMC_CM_W1_HUE_1.bits.CSMC_H_W1_POINT2;
  Final_W1.H.Input[4] = rwAICOLOR_PRV.CSMC_CM_W1_HUE_1.bits.CSMC_H_W1_POINT3;
  Final_W1.H.Input[5] = rwAICOLOR_PRV.CSMC_CM_W1_HUE_2.bits.CSMC_H_W1_POINT4;
  Final_W1.H.Input[6] = rwAICOLOR_PRV.CSMC_CM_W1_HUE_0.bits.CSMC_H_W1_U;

  // deal with Hue crossing 0 degree if 0 (360) degree = 1024 code
  uint32_t i = 0;
  for (i = 0; i < 6; i++) {
    if (Final_W1.H.Input[i + 1] < Final_W1.H.Input[i]) {
      Final_W1.H.Input[i + 1] = Final_W1.H.Input[i + 1] + 1024;

      AICOLOR_LOG_IF(AICOLORdebug,
                   "[%s()] Final_W1 Input[%d], Input[%d] = "
                   "%d %d, => %d\n",
                   __FUNCTION__, i, i + 1, Final_W1.H.Input[i],
                   Final_W1.H.Input[i + 1] - 1024, Final_W1.H.Input[i + 1]);
    }
  }

  Final_W1.H.Slope[0] = rwAICOLOR_PRV.CSMC_CM_W1_HUE_2.bits.CSMC_H_W1_SLOPE0;
  Final_W1.H.Slope[1] = rwAICOLOR_PRV.CSMC_CM_W1_HUE_2.bits.CSMC_H_W1_SLOPE1;
  Final_W1.H.Slope[2] = rwAICOLOR_PRV.CSMC_CM_W1_HUE_3.bits.CSMC_H_W1_SLOPE2;
  Final_W1.H.Slope[3] = rwAICOLOR_PRV.CSMC_CM_W1_HUE_3.bits.CSMC_H_W1_SLOPE3;
  Final_W1.H.Slope[4] = rwAICOLOR_PRV.CSMC_CM_W1_HUE_3.bits.CSMC_H_W1_SLOPE4;
  Final_W1.H.Slope[5] = rwAICOLOR_PRV.CSMC_CM_W1_HUE_3.bits.CSMC_H_W1_SLOPE5;
  Final_W1.H.WgtLS = rwAICOLOR_PRV.CSMC_CM_W1_HUE_4.bits.CSMC_H_W1_WGT_LSLOPE;
  Final_W1.H.WgtUS = rwAICOLOR_PRV.CSMC_CM_W1_HUE_4.bits.CSMC_H_W1_WGT_USLOPE;
  Final_W1.Y.Input[0] = rwAICOLOR_PRV.CSMC_CM_W1_LUMA_0.bits.CSMC_Y_W1_L;
  Final_W1.Y.Input[1] = rwAICOLOR_PRV.CSMC_CM_W1_LUMA_0.bits.CSMC_Y_W1_POINT0;
  Final_W1.Y.Input[2] = rwAICOLOR_PRV.CSMC_CM_W1_LUMA_1.bits.CSMC_Y_W1_POINT1;
  Final_W1.Y.Input[3] = rwAICOLOR_PRV.CSMC_CM_W1_LUMA_1.bits.CSMC_Y_W1_POINT2;
  Final_W1.Y.Input[4] = rwAICOLOR_PRV.CSMC_CM_W1_LUMA_1.bits.CSMC_Y_W1_POINT3;
  Final_W1.Y.Input[5] = rwAICOLOR_PRV.CSMC_CM_W1_LUMA_2.bits.CSMC_Y_W1_POINT4;
  Final_W1.Y.Input[6] = rwAICOLOR_PRV.CSMC_CM_W1_LUMA_0.bits.CSMC_Y_W1_U;
  Final_W1.Y.Slope[0] = rwAICOLOR_PRV.CSMC_CM_W1_LUMA_2.bits.CSMC_Y_W1_SLOPE0;
  Final_W1.Y.Slope[1] = rwAICOLOR_PRV.CSMC_CM_W1_LUMA_2.bits.CSMC_Y_W1_SLOPE1;
  Final_W1.Y.Slope[2] = rwAICOLOR_PRV.CSMC_CM_W1_LUMA_3.bits.CSMC_Y_W1_SLOPE2;
  Final_W1.Y.Slope[3] = rwAICOLOR_PRV.CSMC_CM_W1_LUMA_3.bits.CSMC_Y_W1_SLOPE3;
  Final_W1.Y.Slope[4] = rwAICOLOR_PRV.CSMC_CM_W1_LUMA_3.bits.CSMC_Y_W1_SLOPE4;
  Final_W1.Y.Slope[5] = rwAICOLOR_PRV.CSMC_CM_W1_LUMA_3.bits.CSMC_Y_W1_SLOPE5;
  Final_W1.Y.WgtLS = rwAICOLOR_PRV.CSMC_CM_W1_LUMA_4.bits.CSMC_Y_W1_WGT_LSLOPE;
  Final_W1.Y.WgtUS = rwAICOLOR_PRV.CSMC_CM_W1_LUMA_4.bits.CSMC_Y_W1_WGT_USLOPE;
  Final_W1.S.Input[0] = rwAICOLOR_PRV.CSMC_CM_W1_SAT_0.bits.CSMC_S_W1_L;
  Final_W1.S.Input[1] = rwAICOLOR_PRV.CSMC_CM_W1_SAT_0.bits.CSMC_S_W1_POINT0;
  Final_W1.S.Input[2] = rwAICOLOR_PRV.CSMC_CM_W1_SAT_1.bits.CSMC_S_W1_POINT1;
  Final_W1.S.Input[3] = rwAICOLOR_PRV.CSMC_CM_W1_SAT_1.bits.CSMC_S_W1_POINT2;
  Final_W1.S.Input[4] = rwAICOLOR_PRV.CSMC_CM_W1_SAT_1.bits.CSMC_S_W1_POINT3;
  Final_W1.S.Input[5] = rwAICOLOR_PRV.CSMC_CM_W1_SAT_2.bits.CSMC_S_W1_POINT4;
  Final_W1.S.Input[6] = rwAICOLOR_PRV.CSMC_CM_W1_SAT_0.bits.CSMC_S_W1_U;
  Final_W1.S.Slope[0] = rwAICOLOR_PRV.CSMC_CM_W1_SAT_2.bits.CSMC_S_W1_SLOPE0;
  Final_W1.S.Slope[1] = rwAICOLOR_PRV.CSMC_CM_W1_SAT_2.bits.CSMC_S_W1_SLOPE1;
  Final_W1.S.Slope[2] = rwAICOLOR_PRV.CSMC_CM_W1_SAT_3.bits.CSMC_S_W1_SLOPE2;
  Final_W1.S.Slope[3] = rwAICOLOR_PRV.CSMC_CM_W1_SAT_3.bits.CSMC_S_W1_SLOPE3;
  Final_W1.S.Slope[4] = rwAICOLOR_PRV.CSMC_CM_W1_SAT_3.bits.CSMC_S_W1_SLOPE4;
  Final_W1.S.Slope[5] = rwAICOLOR_PRV.CSMC_CM_W1_SAT_3.bits.CSMC_S_W1_SLOPE5;
  Final_W1.S.WgtLS = rwAICOLOR_PRV.CSMC_CM_W1_SAT_4.bits.CSMC_S_W1_WGT_LSLOPE;
  Final_W1.S.WgtUS = rwAICOLOR_PRV.CSMC_CM_W1_SAT_4.bits.CSMC_S_W1_WGT_USLOPE;

  // Final_W2
  Final_W2.H.Input[0] = rwAICOLOR_PRV.CSMC_CM_W2_HUE_0.bits.CSMC_H_W2_L;
  Final_W2.H.Input[1] = rwAICOLOR_PRV.CSMC_CM_W2_HUE_0.bits.CSMC_H_W2_POINT0;
  Final_W2.H.Input[2] = rwAICOLOR_PRV.CSMC_CM_W2_HUE_1.bits.CSMC_H_W2_POINT1;
  Final_W2.H.Input[3] = rwAICOLOR_PRV.CSMC_CM_W2_HUE_1.bits.CSMC_H_W2_POINT2;
  Final_W2.H.Input[4] = rwAICOLOR_PRV.CSMC_CM_W2_HUE_1.bits.CSMC_H_W2_POINT3;
  Final_W2.H.Input[5] = rwAICOLOR_PRV.CSMC_CM_W2_HUE_2.bits.CSMC_H_W2_POINT4;
  Final_W2.H.Input[6] = rwAICOLOR_PRV.CSMC_CM_W2_HUE_0.bits.CSMC_H_W2_U;

  // deal with Hue crossing 0 degree
  for (i = 0; i < 6; i++) {
    if (Final_W2.H.Input[i + 1] < Final_W2.H.Input[i]) {
      Final_W2.H.Input[i + 1] = Final_W2.H.Input[i + 1] + 1024;

      AICOLOR_LOG_IF(AICOLORdebug,
                   "[%s()] Final_W2 Input[%d], Input[%d] = "
                   "%d %d, => %d\n",
                   __FUNCTION__, i, i + 1, Final_W2.H.Input[i],
                   Final_W2.H.Input[i + 1] - 1024, Final_W2.H.Input[i + 1]);
    }
  }

  Final_W2.H.Slope[0] = rwAICOLOR_PRV.CSMC_CM_W2_HUE_2.bits.CSMC_H_W2_SLOPE0;
  Final_W2.H.Slope[1] = rwAICOLOR_PRV.CSMC_CM_W2_HUE_2.bits.CSMC_H_W2_SLOPE1;
  Final_W2.H.Slope[2] = rwAICOLOR_PRV.CSMC_CM_W2_HUE_3.bits.CSMC_H_W2_SLOPE2;
  Final_W2.H.Slope[3] = rwAICOLOR_PRV.CSMC_CM_W2_HUE_3.bits.CSMC_H_W2_SLOPE3;
  Final_W2.H.Slope[4] = rwAICOLOR_PRV.CSMC_CM_W2_HUE_3.bits.CSMC_H_W2_SLOPE4;
  Final_W2.H.Slope[5] = rwAICOLOR_PRV.CSMC_CM_W2_HUE_3.bits.CSMC_H_W2_SLOPE5;
  Final_W2.H.WgtLS = rwAICOLOR_PRV.CSMC_CM_W2_HUE_4.bits.CSMC_H_W2_WGT_LSLOPE;
  Final_W2.H.WgtUS = rwAICOLOR_PRV.CSMC_CM_W2_HUE_4.bits.CSMC_H_W2_WGT_USLOPE;
  Final_W2.Y.Input[0] = rwAICOLOR_PRV.CSMC_CM_W2_LUMA_0.bits.CSMC_Y_W2_L;
  Final_W2.Y.Input[1] = rwAICOLOR_PRV.CSMC_CM_W2_LUMA_0.bits.CSMC_Y_W2_POINT0;
  Final_W2.Y.Input[2] = rwAICOLOR_PRV.CSMC_CM_W2_LUMA_1.bits.CSMC_Y_W2_POINT1;
  Final_W2.Y.Input[3] = rwAICOLOR_PRV.CSMC_CM_W2_LUMA_1.bits.CSMC_Y_W2_POINT2;
  Final_W2.Y.Input[4] = rwAICOLOR_PRV.CSMC_CM_W2_LUMA_1.bits.CSMC_Y_W2_POINT3;
  Final_W2.Y.Input[5] = rwAICOLOR_PRV.CSMC_CM_W2_LUMA_2.bits.CSMC_Y_W2_POINT4;
  Final_W2.Y.Input[6] = rwAICOLOR_PRV.CSMC_CM_W2_LUMA_0.bits.CSMC_Y_W2_U;
  Final_W2.Y.Slope[0] = rwAICOLOR_PRV.CSMC_CM_W2_LUMA_2.bits.CSMC_Y_W2_SLOPE0;
  Final_W2.Y.Slope[1] = rwAICOLOR_PRV.CSMC_CM_W2_LUMA_2.bits.CSMC_Y_W2_SLOPE1;
  Final_W2.Y.Slope[2] = rwAICOLOR_PRV.CSMC_CM_W2_LUMA_3.bits.CSMC_Y_W2_SLOPE2;
  Final_W2.Y.Slope[3] = rwAICOLOR_PRV.CSMC_CM_W2_LUMA_3.bits.CSMC_Y_W2_SLOPE3;
  Final_W2.Y.Slope[4] = rwAICOLOR_PRV.CSMC_CM_W2_LUMA_3.bits.CSMC_Y_W2_SLOPE4;
  Final_W2.Y.Slope[5] = rwAICOLOR_PRV.CSMC_CM_W2_LUMA_3.bits.CSMC_Y_W2_SLOPE5;
  Final_W2.Y.WgtLS = rwAICOLOR_PRV.CSMC_CM_W2_LUMA_4.bits.CSMC_Y_W2_WGT_LSLOPE;
  Final_W2.Y.WgtUS = rwAICOLOR_PRV.CSMC_CM_W2_LUMA_4.bits.CSMC_Y_W2_WGT_USLOPE;
  Final_W2.S.Input[0] = rwAICOLOR_PRV.CSMC_CM_W2_SAT_0.bits.CSMC_S_W2_L;
  Final_W2.S.Input[1] = rwAICOLOR_PRV.CSMC_CM_W2_SAT_0.bits.CSMC_S_W2_POINT0;
  Final_W2.S.Input[2] = rwAICOLOR_PRV.CSMC_CM_W2_SAT_1.bits.CSMC_S_W2_POINT1;
  Final_W2.S.Input[3] = rwAICOLOR_PRV.CSMC_CM_W2_SAT_1.bits.CSMC_S_W2_POINT2;
  Final_W2.S.Input[4] = rwAICOLOR_PRV.CSMC_CM_W2_SAT_1.bits.CSMC_S_W2_POINT3;
  Final_W2.S.Input[5] = rwAICOLOR_PRV.CSMC_CM_W2_SAT_2.bits.CSMC_S_W2_POINT4;
  Final_W2.S.Input[6] = rwAICOLOR_PRV.CSMC_CM_W2_SAT_0.bits.CSMC_S_W2_U;
  Final_W2.S.Slope[0] = rwAICOLOR_PRV.CSMC_CM_W2_SAT_2.bits.CSMC_S_W2_SLOPE0;
  Final_W2.S.Slope[1] = rwAICOLOR_PRV.CSMC_CM_W2_SAT_2.bits.CSMC_S_W2_SLOPE1;
  Final_W2.S.Slope[2] = rwAICOLOR_PRV.CSMC_CM_W2_SAT_3.bits.CSMC_S_W2_SLOPE2;
  Final_W2.S.Slope[3] = rwAICOLOR_PRV.CSMC_CM_W2_SAT_3.bits.CSMC_S_W2_SLOPE3;
  Final_W2.S.Slope[4] = rwAICOLOR_PRV.CSMC_CM_W2_SAT_3.bits.CSMC_S_W2_SLOPE4;
  Final_W2.S.Slope[5] = rwAICOLOR_PRV.CSMC_CM_W2_SAT_3.bits.CSMC_S_W2_SLOPE5;
  Final_W2.S.WgtLS = rwAICOLOR_PRV.CSMC_CM_W2_SAT_4.bits.CSMC_S_W2_WGT_LSLOPE;
  Final_W2.S.WgtUS = rwAICOLOR_PRV.CSMC_CM_W2_SAT_4.bits.CSMC_S_W2_WGT_USLOPE;

  // Final_W3
  Final_W3.H.Input[0] = rwAICOLOR_PRV.CSMC_CM_W3_HUE_0.bits.CSMC_H_W3_L;
  Final_W3.H.Input[1] = rwAICOLOR_PRV.CSMC_CM_W3_HUE_0.bits.CSMC_H_W3_POINT0;
  Final_W3.H.Input[2] = rwAICOLOR_PRV.CSMC_CM_W3_HUE_1.bits.CSMC_H_W3_POINT1;
  Final_W3.H.Input[3] = rwAICOLOR_PRV.CSMC_CM_W3_HUE_1.bits.CSMC_H_W3_POINT2;
  Final_W3.H.Input[4] = rwAICOLOR_PRV.CSMC_CM_W3_HUE_1.bits.CSMC_H_W3_POINT3;
  Final_W3.H.Input[5] = rwAICOLOR_PRV.CSMC_CM_W3_HUE_2.bits.CSMC_H_W3_POINT4;
  Final_W3.H.Input[6] = rwAICOLOR_PRV.CSMC_CM_W3_HUE_0.bits.CSMC_H_W3_U;

  // deal with Hue crossing 0 degree
  for (i = 0; i < 6; i++) {
    if (Final_W3.H.Input[i + 1] < Final_W3.H.Input[i]) {
      Final_W3.H.Input[i + 1] = Final_W3.H.Input[i + 1] + 1024;

      AICOLOR_LOG_IF(AICOLORdebug,
                   "[%s()] Final_W3 Input[%d], Input[%d] = "
                   "%d %d, => %d\n",
                   __FUNCTION__, i, i + 1, Final_W3.H.Input[i],
                   Final_W3.H.Input[i + 1] - 1024, Final_W3.H.Input[i + 1]);
    }
  }

  Final_W3.H.Slope[0] = rwAICOLOR_PRV.CSMC_CM_W3_HUE_2.bits.CSMC_H_W3_SLOPE0;
  Final_W3.H.Slope[1] = rwAICOLOR_PRV.CSMC_CM_W3_HUE_2.bits.CSMC_H_W3_SLOPE1;
  Final_W3.H.Slope[2] = rwAICOLOR_PRV.CSMC_CM_W3_HUE_3.bits.CSMC_H_W3_SLOPE2;
  Final_W3.H.Slope[3] = rwAICOLOR_PRV.CSMC_CM_W3_HUE_3.bits.CSMC_H_W3_SLOPE3;
  Final_W3.H.Slope[4] = rwAICOLOR_PRV.CSMC_CM_W3_HUE_3.bits.CSMC_H_W3_SLOPE4;
  Final_W3.H.Slope[5] = rwAICOLOR_PRV.CSMC_CM_W3_HUE_3.bits.CSMC_H_W3_SLOPE5;
  Final_W3.H.WgtLS = rwAICOLOR_PRV.CSMC_CM_W3_HUE_4.bits.CSMC_H_W3_WGT_LSLOPE;
  Final_W3.H.WgtUS = rwAICOLOR_PRV.CSMC_CM_W3_HUE_4.bits.CSMC_H_W3_WGT_USLOPE;
  Final_W3.Y.Input[0] = rwAICOLOR_PRV.CSMC_CM_W3_LUMA_0.bits.CSMC_Y_W3_L;
  Final_W3.Y.Input[1] = rwAICOLOR_PRV.CSMC_CM_W3_LUMA_0.bits.CSMC_Y_W3_POINT0;
  Final_W3.Y.Input[2] = rwAICOLOR_PRV.CSMC_CM_W3_LUMA_1.bits.CSMC_Y_W3_POINT1;
  Final_W3.Y.Input[3] = rwAICOLOR_PRV.CSMC_CM_W3_LUMA_1.bits.CSMC_Y_W3_POINT2;
  Final_W3.Y.Input[4] = rwAICOLOR_PRV.CSMC_CM_W3_LUMA_1.bits.CSMC_Y_W3_POINT3;
  Final_W3.Y.Input[5] = rwAICOLOR_PRV.CSMC_CM_W3_LUMA_2.bits.CSMC_Y_W3_POINT4;
  Final_W3.Y.Input[6] = rwAICOLOR_PRV.CSMC_CM_W3_LUMA_0.bits.CSMC_Y_W3_U;
  Final_W3.Y.Slope[0] = rwAICOLOR_PRV.CSMC_CM_W3_LUMA_2.bits.CSMC_Y_W3_SLOPE0;
  Final_W3.Y.Slope[1] = rwAICOLOR_PRV.CSMC_CM_W3_LUMA_2.bits.CSMC_Y_W3_SLOPE1;
  Final_W3.Y.Slope[2] = rwAICOLOR_PRV.CSMC_CM_W3_LUMA_3.bits.CSMC_Y_W3_SLOPE2;
  Final_W3.Y.Slope[3] = rwAICOLOR_PRV.CSMC_CM_W3_LUMA_3.bits.CSMC_Y_W3_SLOPE3;
  Final_W3.Y.Slope[4] = rwAICOLOR_PRV.CSMC_CM_W3_LUMA_3.bits.CSMC_Y_W3_SLOPE4;
  Final_W3.Y.Slope[5] = rwAICOLOR_PRV.CSMC_CM_W3_LUMA_3.bits.CSMC_Y_W3_SLOPE5;
  Final_W3.Y.WgtLS = rwAICOLOR_PRV.CSMC_CM_W3_LUMA_4.bits.CSMC_Y_W3_WGT_LSLOPE;
  Final_W3.Y.WgtUS = rwAICOLOR_PRV.CSMC_CM_W3_LUMA_4.bits.CSMC_Y_W3_WGT_USLOPE;
  Final_W3.S.Input[0] = rwAICOLOR_PRV.CSMC_CM_W3_SAT_0.bits.CSMC_S_W3_L;
  Final_W3.S.Input[1] = rwAICOLOR_PRV.CSMC_CM_W3_SAT_0.bits.CSMC_S_W3_POINT0;
  Final_W3.S.Input[2] = rwAICOLOR_PRV.CSMC_CM_W3_SAT_1.bits.CSMC_S_W3_POINT1;
  Final_W3.S.Input[3] = rwAICOLOR_PRV.CSMC_CM_W3_SAT_1.bits.CSMC_S_W3_POINT2;
  Final_W3.S.Input[4] = rwAICOLOR_PRV.CSMC_CM_W3_SAT_1.bits.CSMC_S_W3_POINT3;
  Final_W3.S.Input[5] = rwAICOLOR_PRV.CSMC_CM_W3_SAT_2.bits.CSMC_S_W3_POINT4;
  Final_W3.S.Input[6] = rwAICOLOR_PRV.CSMC_CM_W3_SAT_0.bits.CSMC_S_W3_U;
  Final_W3.S.Slope[0] = rwAICOLOR_PRV.CSMC_CM_W3_SAT_2.bits.CSMC_S_W3_SLOPE0;
  Final_W3.S.Slope[1] = rwAICOLOR_PRV.CSMC_CM_W3_SAT_2.bits.CSMC_S_W3_SLOPE1;
  Final_W3.S.Slope[2] = rwAICOLOR_PRV.CSMC_CM_W3_SAT_3.bits.CSMC_S_W3_SLOPE2;
  Final_W3.S.Slope[3] = rwAICOLOR_PRV.CSMC_CM_W3_SAT_3.bits.CSMC_S_W3_SLOPE3;
  Final_W3.S.Slope[4] = rwAICOLOR_PRV.CSMC_CM_W3_SAT_3.bits.CSMC_S_W3_SLOPE4;
  Final_W3.S.Slope[5] = rwAICOLOR_PRV.CSMC_CM_W3_SAT_3.bits.CSMC_S_W3_SLOPE5;
  Final_W3.S.WgtLS = rwAICOLOR_PRV.CSMC_CM_W3_SAT_4.bits.CSMC_S_W3_WGT_LSLOPE;
  Final_W3.S.WgtUS = rwAICOLOR_PRV.CSMC_CM_W3_SAT_4.bits.CSMC_S_W3_WGT_USLOPE;
}

// Read 4 FWAICOLOR table
void Read_FWAICOLOR_TBL_DB(WINDOW& W1_AICOLOR_TBL,
                           WINDOW& W2_AICOLOR_TBL,
                           WINDOW& W3_AICOLOR_TBL,
                           isp_fwaicolor_Param const& TBL_AICOLOR) {
  // W1
  W1_AICOLOR_TBL.H.Input[0] = TBL_AICOLOR.CSMC_H_W1_L;
  W1_AICOLOR_TBL.H.Input[1] = TBL_AICOLOR.CSMC_H_W1_POINT0;
  W1_AICOLOR_TBL.H.Input[2] = TBL_AICOLOR.CSMC_H_W1_POINT1;
  W1_AICOLOR_TBL.H.Input[3] = TBL_AICOLOR.CSMC_H_W1_POINT2;
  W1_AICOLOR_TBL.H.Input[4] = TBL_AICOLOR.CSMC_H_W1_POINT3;
  W1_AICOLOR_TBL.H.Input[5] = TBL_AICOLOR.CSMC_H_W1_POINT4;
  W1_AICOLOR_TBL.H.Input[6] = TBL_AICOLOR.CSMC_H_W1_U;

  // deal with Hue crossing 0 degree if 0 (360) degree = 1024 code
  uint32_t i = 0;
  for (i = 0; i < 6; i++) {
    if (W1_AICOLOR_TBL.H.Input[i + 1] < W1_AICOLOR_TBL.H.Input[i]) {
      W1_AICOLOR_TBL.H.Input[i + 1] = W1_AICOLOR_TBL.H.Input[i + 1] + 1024;

      AICOLOR_LOG_IF(AICOLORdebug,
                   "[%s()] W1_AICOLOR_TBL Input[%d], "
                   "Input[%d] = %d %d, => %d\n",
                   __FUNCTION__, i, i + 1, W1_AICOLOR_TBL.H.Input[i],
                   W1_AICOLOR_TBL.H.Input[i + 1] - 1024,
                   W1_AICOLOR_TBL.H.Input[i + 1]);
    }
  }
  W1_AICOLOR_TBL.H.Slope[0] = TBL_AICOLOR.CSMC_H_W1_SLOPE0;
  W1_AICOLOR_TBL.H.Slope[1] = TBL_AICOLOR.CSMC_H_W1_SLOPE1;
  W1_AICOLOR_TBL.H.Slope[2] = TBL_AICOLOR.CSMC_H_W1_SLOPE2;
  W1_AICOLOR_TBL.H.Slope[3] = TBL_AICOLOR.CSMC_H_W1_SLOPE3;
  W1_AICOLOR_TBL.H.Slope[4] = TBL_AICOLOR.CSMC_H_W1_SLOPE4;
  W1_AICOLOR_TBL.H.Slope[5] = TBL_AICOLOR.CSMC_H_W1_SLOPE5;
  W1_AICOLOR_TBL.H.WgtLS = TBL_AICOLOR.CSMC_H_W1_WGT_LSLOPE;
  W1_AICOLOR_TBL.H.WgtUS = TBL_AICOLOR.CSMC_H_W1_WGT_USLOPE;
  W1_AICOLOR_TBL.Y.Input[0] = TBL_AICOLOR.CSMC_Y_W1_L;
  W1_AICOLOR_TBL.Y.Input[1] = TBL_AICOLOR.CSMC_Y_W1_POINT0;
  W1_AICOLOR_TBL.Y.Input[2] = TBL_AICOLOR.CSMC_Y_W1_POINT1;
  W1_AICOLOR_TBL.Y.Input[3] = TBL_AICOLOR.CSMC_Y_W1_POINT2;
  W1_AICOLOR_TBL.Y.Input[4] = TBL_AICOLOR.CSMC_Y_W1_POINT3;
  W1_AICOLOR_TBL.Y.Input[5] = TBL_AICOLOR.CSMC_Y_W1_POINT4;
  W1_AICOLOR_TBL.Y.Input[6] = TBL_AICOLOR.CSMC_Y_W1_U;
  W1_AICOLOR_TBL.Y.Slope[0] = TBL_AICOLOR.CSMC_Y_W1_SLOPE0;
  W1_AICOLOR_TBL.Y.Slope[1] = TBL_AICOLOR.CSMC_Y_W1_SLOPE1;
  W1_AICOLOR_TBL.Y.Slope[2] = TBL_AICOLOR.CSMC_Y_W1_SLOPE2;
  W1_AICOLOR_TBL.Y.Slope[3] = TBL_AICOLOR.CSMC_Y_W1_SLOPE3;
  W1_AICOLOR_TBL.Y.Slope[4] = TBL_AICOLOR.CSMC_Y_W1_SLOPE4;
  W1_AICOLOR_TBL.Y.Slope[5] = TBL_AICOLOR.CSMC_Y_W1_SLOPE5;
  W1_AICOLOR_TBL.Y.WgtLS = TBL_AICOLOR.CSMC_Y_W1_WGT_LSLOPE;
  W1_AICOLOR_TBL.Y.WgtUS = TBL_AICOLOR.CSMC_Y_W1_WGT_USLOPE;
  W1_AICOLOR_TBL.S.Input[0] = TBL_AICOLOR.CSMC_S_W1_L;
  W1_AICOLOR_TBL.S.Input[1] = TBL_AICOLOR.CSMC_S_W1_POINT0;
  W1_AICOLOR_TBL.S.Input[2] = TBL_AICOLOR.CSMC_S_W1_POINT1;
  W1_AICOLOR_TBL.S.Input[3] = TBL_AICOLOR.CSMC_S_W1_POINT2;
  W1_AICOLOR_TBL.S.Input[4] = TBL_AICOLOR.CSMC_S_W1_POINT3;
  W1_AICOLOR_TBL.S.Input[5] = TBL_AICOLOR.CSMC_S_W1_POINT4;
  W1_AICOLOR_TBL.S.Input[6] = TBL_AICOLOR.CSMC_S_W1_U;
  W1_AICOLOR_TBL.S.Slope[0] = TBL_AICOLOR.CSMC_S_W1_SLOPE0;
  W1_AICOLOR_TBL.S.Slope[1] = TBL_AICOLOR.CSMC_S_W1_SLOPE1;
  W1_AICOLOR_TBL.S.Slope[2] = TBL_AICOLOR.CSMC_S_W1_SLOPE2;
  W1_AICOLOR_TBL.S.Slope[3] = TBL_AICOLOR.CSMC_S_W1_SLOPE3;
  W1_AICOLOR_TBL.S.Slope[4] = TBL_AICOLOR.CSMC_S_W1_SLOPE4;
  W1_AICOLOR_TBL.S.Slope[5] = TBL_AICOLOR.CSMC_S_W1_SLOPE5;
  W1_AICOLOR_TBL.S.WgtLS = TBL_AICOLOR.CSMC_S_W1_WGT_LSLOPE;
  W1_AICOLOR_TBL.S.WgtUS = TBL_AICOLOR.CSMC_S_W1_WGT_USLOPE;

  // W2
  W2_AICOLOR_TBL.H.Input[0] = TBL_AICOLOR.CSMC_H_W2_L;
  W2_AICOLOR_TBL.H.Input[1] = TBL_AICOLOR.CSMC_H_W2_POINT0;
  W2_AICOLOR_TBL.H.Input[2] = TBL_AICOLOR.CSMC_H_W2_POINT1;
  W2_AICOLOR_TBL.H.Input[3] = TBL_AICOLOR.CSMC_H_W2_POINT2;
  W2_AICOLOR_TBL.H.Input[4] = TBL_AICOLOR.CSMC_H_W2_POINT3;
  W2_AICOLOR_TBL.H.Input[5] = TBL_AICOLOR.CSMC_H_W2_POINT4;
  W2_AICOLOR_TBL.H.Input[6] = TBL_AICOLOR.CSMC_H_W2_U;

  // deal with Hue crossing 0 degree if 0 (360) degree = 1024 code
  for (i = 0; i < 6; i++) {
    if (W2_AICOLOR_TBL.H.Input[i + 1] < W2_AICOLOR_TBL.H.Input[i]) {
      W2_AICOLOR_TBL.H.Input[i + 1] = W2_AICOLOR_TBL.H.Input[i + 1] + 1024;

      AICOLOR_LOG_IF(AICOLORdebug,
                   "[%s()] W2_AICOLOR_TBL Input[%d], "
                   "Input[%d] = %d %d, => %d\n",
                   __FUNCTION__, i, i + 1, W2_AICOLOR_TBL.H.Input[i],
                   W2_AICOLOR_TBL.H.Input[i + 1] - 1024,
                   W2_AICOLOR_TBL.H.Input[i + 1]);
    }
  }
  W2_AICOLOR_TBL.H.Slope[0] = TBL_AICOLOR.CSMC_H_W2_SLOPE0;
  W2_AICOLOR_TBL.H.Slope[1] = TBL_AICOLOR.CSMC_H_W2_SLOPE1;
  W2_AICOLOR_TBL.H.Slope[2] = TBL_AICOLOR.CSMC_H_W2_SLOPE2;
  W2_AICOLOR_TBL.H.Slope[3] = TBL_AICOLOR.CSMC_H_W2_SLOPE3;
  W2_AICOLOR_TBL.H.Slope[4] = TBL_AICOLOR.CSMC_H_W2_SLOPE4;
  W2_AICOLOR_TBL.H.Slope[5] = TBL_AICOLOR.CSMC_H_W2_SLOPE5;
  W2_AICOLOR_TBL.H.WgtLS = TBL_AICOLOR.CSMC_H_W2_WGT_LSLOPE;
  W2_AICOLOR_TBL.H.WgtUS = TBL_AICOLOR.CSMC_H_W2_WGT_USLOPE;
  W2_AICOLOR_TBL.Y.Input[0] = TBL_AICOLOR.CSMC_Y_W2_L;
  W2_AICOLOR_TBL.Y.Input[1] = TBL_AICOLOR.CSMC_Y_W2_POINT0;
  W2_AICOLOR_TBL.Y.Input[2] = TBL_AICOLOR.CSMC_Y_W2_POINT1;
  W2_AICOLOR_TBL.Y.Input[3] = TBL_AICOLOR.CSMC_Y_W2_POINT2;
  W2_AICOLOR_TBL.Y.Input[4] = TBL_AICOLOR.CSMC_Y_W2_POINT3;
  W2_AICOLOR_TBL.Y.Input[5] = TBL_AICOLOR.CSMC_Y_W2_POINT4;
  W2_AICOLOR_TBL.Y.Input[6] = TBL_AICOLOR.CSMC_Y_W2_U;
  W2_AICOLOR_TBL.Y.Slope[0] = TBL_AICOLOR.CSMC_Y_W2_SLOPE0;
  W2_AICOLOR_TBL.Y.Slope[1] = TBL_AICOLOR.CSMC_Y_W2_SLOPE1;
  W2_AICOLOR_TBL.Y.Slope[2] = TBL_AICOLOR.CSMC_Y_W2_SLOPE2;
  W2_AICOLOR_TBL.Y.Slope[3] = TBL_AICOLOR.CSMC_Y_W2_SLOPE3;
  W2_AICOLOR_TBL.Y.Slope[4] = TBL_AICOLOR.CSMC_Y_W2_SLOPE4;
  W2_AICOLOR_TBL.Y.Slope[5] = TBL_AICOLOR.CSMC_Y_W2_SLOPE5;
  W2_AICOLOR_TBL.Y.WgtLS = TBL_AICOLOR.CSMC_Y_W2_WGT_LSLOPE;
  W2_AICOLOR_TBL.Y.WgtUS = TBL_AICOLOR.CSMC_Y_W2_WGT_USLOPE;
  W2_AICOLOR_TBL.S.Input[0] = TBL_AICOLOR.CSMC_S_W2_L;
  W2_AICOLOR_TBL.S.Input[1] = TBL_AICOLOR.CSMC_S_W2_POINT0;
  W2_AICOLOR_TBL.S.Input[2] = TBL_AICOLOR.CSMC_S_W2_POINT1;
  W2_AICOLOR_TBL.S.Input[3] = TBL_AICOLOR.CSMC_S_W2_POINT2;
  W2_AICOLOR_TBL.S.Input[4] = TBL_AICOLOR.CSMC_S_W2_POINT3;
  W2_AICOLOR_TBL.S.Input[5] = TBL_AICOLOR.CSMC_S_W2_POINT4;
  W2_AICOLOR_TBL.S.Input[6] = TBL_AICOLOR.CSMC_S_W2_U;
  W2_AICOLOR_TBL.S.Slope[0] = TBL_AICOLOR.CSMC_S_W2_SLOPE0;
  W2_AICOLOR_TBL.S.Slope[1] = TBL_AICOLOR.CSMC_S_W2_SLOPE1;
  W2_AICOLOR_TBL.S.Slope[2] = TBL_AICOLOR.CSMC_S_W2_SLOPE2;
  W2_AICOLOR_TBL.S.Slope[3] = TBL_AICOLOR.CSMC_S_W2_SLOPE3;
  W2_AICOLOR_TBL.S.Slope[4] = TBL_AICOLOR.CSMC_S_W2_SLOPE4;
  W2_AICOLOR_TBL.S.Slope[5] = TBL_AICOLOR.CSMC_S_W2_SLOPE5;
  W2_AICOLOR_TBL.S.WgtLS = TBL_AICOLOR.CSMC_S_W2_WGT_LSLOPE;
  W2_AICOLOR_TBL.S.WgtUS = TBL_AICOLOR.CSMC_S_W2_WGT_USLOPE;

  // W3
  W3_AICOLOR_TBL.H.Input[0] = TBL_AICOLOR.CSMC_H_W3_L;
  W3_AICOLOR_TBL.H.Input[1] = TBL_AICOLOR.CSMC_H_W3_POINT0;
  W3_AICOLOR_TBL.H.Input[2] = TBL_AICOLOR.CSMC_H_W3_POINT1;
  W3_AICOLOR_TBL.H.Input[3] = TBL_AICOLOR.CSMC_H_W3_POINT2;
  W3_AICOLOR_TBL.H.Input[4] = TBL_AICOLOR.CSMC_H_W3_POINT3;
  W3_AICOLOR_TBL.H.Input[5] = TBL_AICOLOR.CSMC_H_W3_POINT4;
  W3_AICOLOR_TBL.H.Input[6] = TBL_AICOLOR.CSMC_H_W3_U;

  // deal with Hue crossing 0 degree if 0 (360) degree = 1024 code
  for (i = 0; i < 6; i++) {
    if (W3_AICOLOR_TBL.H.Input[i + 1] < W3_AICOLOR_TBL.H.Input[i]) {
      W3_AICOLOR_TBL.H.Input[i + 1] = W3_AICOLOR_TBL.H.Input[i + 1] + 1024;

      AICOLOR_LOG_IF(AICOLORdebug,
                   "[%s()] W3_AICOLOR_TBL Input[%d], "
                   "Input[%d] = %d %d, => %d\n",
                   __FUNCTION__, i, i + 1, W3_AICOLOR_TBL.H.Input[i],
                   W3_AICOLOR_TBL.H.Input[i + 1] - 1024,
                   W3_AICOLOR_TBL.H.Input[i + 1]);
    }
  }
  W3_AICOLOR_TBL.H.Slope[0] = TBL_AICOLOR.CSMC_H_W3_SLOPE0;
  W3_AICOLOR_TBL.H.Slope[1] = TBL_AICOLOR.CSMC_H_W3_SLOPE1;
  W3_AICOLOR_TBL.H.Slope[2] = TBL_AICOLOR.CSMC_H_W3_SLOPE2;
  W3_AICOLOR_TBL.H.Slope[3] = TBL_AICOLOR.CSMC_H_W3_SLOPE3;
  W3_AICOLOR_TBL.H.Slope[4] = TBL_AICOLOR.CSMC_H_W3_SLOPE4;
  W3_AICOLOR_TBL.H.Slope[5] = TBL_AICOLOR.CSMC_H_W3_SLOPE5;
  W3_AICOLOR_TBL.H.WgtLS = TBL_AICOLOR.CSMC_H_W3_WGT_LSLOPE;
  W3_AICOLOR_TBL.H.WgtUS = TBL_AICOLOR.CSMC_H_W3_WGT_USLOPE;
  W3_AICOLOR_TBL.Y.Input[0] = TBL_AICOLOR.CSMC_Y_W3_L;
  W3_AICOLOR_TBL.Y.Input[1] = TBL_AICOLOR.CSMC_Y_W3_POINT0;
  W3_AICOLOR_TBL.Y.Input[2] = TBL_AICOLOR.CSMC_Y_W3_POINT1;
  W3_AICOLOR_TBL.Y.Input[3] = TBL_AICOLOR.CSMC_Y_W3_POINT2;
  W3_AICOLOR_TBL.Y.Input[4] = TBL_AICOLOR.CSMC_Y_W3_POINT3;
  W3_AICOLOR_TBL.Y.Input[5] = TBL_AICOLOR.CSMC_Y_W3_POINT4;
  W3_AICOLOR_TBL.Y.Input[6] = TBL_AICOLOR.CSMC_Y_W3_U;
  W3_AICOLOR_TBL.Y.Slope[0] = TBL_AICOLOR.CSMC_Y_W3_SLOPE0;
  W3_AICOLOR_TBL.Y.Slope[1] = TBL_AICOLOR.CSMC_Y_W3_SLOPE1;
  W3_AICOLOR_TBL.Y.Slope[2] = TBL_AICOLOR.CSMC_Y_W3_SLOPE2;
  W3_AICOLOR_TBL.Y.Slope[3] = TBL_AICOLOR.CSMC_Y_W3_SLOPE3;
  W3_AICOLOR_TBL.Y.Slope[4] = TBL_AICOLOR.CSMC_Y_W3_SLOPE4;
  W3_AICOLOR_TBL.Y.Slope[5] = TBL_AICOLOR.CSMC_Y_W3_SLOPE5;
  W3_AICOLOR_TBL.Y.WgtLS = TBL_AICOLOR.CSMC_Y_W3_WGT_LSLOPE;
  W3_AICOLOR_TBL.Y.WgtUS = TBL_AICOLOR.CSMC_Y_W3_WGT_USLOPE;
  W3_AICOLOR_TBL.S.Input[0] = TBL_AICOLOR.CSMC_S_W3_L;
  W3_AICOLOR_TBL.S.Input[1] = TBL_AICOLOR.CSMC_S_W3_POINT0;
  W3_AICOLOR_TBL.S.Input[2] = TBL_AICOLOR.CSMC_S_W3_POINT1;
  W3_AICOLOR_TBL.S.Input[3] = TBL_AICOLOR.CSMC_S_W3_POINT2;
  W3_AICOLOR_TBL.S.Input[4] = TBL_AICOLOR.CSMC_S_W3_POINT3;
  W3_AICOLOR_TBL.S.Input[5] = TBL_AICOLOR.CSMC_S_W3_POINT4;
  W3_AICOLOR_TBL.S.Input[6] = TBL_AICOLOR.CSMC_S_W3_U;
  W3_AICOLOR_TBL.S.Slope[0] = TBL_AICOLOR.CSMC_S_W3_SLOPE0;
  W3_AICOLOR_TBL.S.Slope[1] = TBL_AICOLOR.CSMC_S_W3_SLOPE1;
  W3_AICOLOR_TBL.S.Slope[2] = TBL_AICOLOR.CSMC_S_W3_SLOPE2;
  W3_AICOLOR_TBL.S.Slope[3] = TBL_AICOLOR.CSMC_S_W3_SLOPE3;
  W3_AICOLOR_TBL.S.Slope[4] = TBL_AICOLOR.CSMC_S_W3_SLOPE4;
  W3_AICOLOR_TBL.S.Slope[5] = TBL_AICOLOR.CSMC_S_W3_SLOPE5;
  W3_AICOLOR_TBL.S.WgtLS = TBL_AICOLOR.CSMC_S_W3_WGT_LSLOPE;
  W3_AICOLOR_TBL.S.WgtUS = TBL_AICOLOR.CSMC_S_W3_WGT_USLOPE;
}

void Write_Final_FWAICOLOR_TBL(const uint32_t w1_interpolation_mode,
                          const uint32_t w2_interpolation_mode,
                          const uint32_t w3_interpolation_mode,
                          const uint32_t cur_interpolation_mode,
                          WINDOW& Final_W1, WINDOW& Final_W2, WINDOW& Final_W3,
                          mtk_img_uapi_regmap_raw_csmc& rwAICOLOR_PRV) {
  uint32_t i = 0;
  if (w1_interpolation_mode == cur_interpolation_mode) {
    // deal with Hue crossing 0
    for (i = 0; i < 7; i++) {
      if (Final_W1.H.Input[i] >= 1024) {
        Final_W1.H.Input[i] = Final_W1.H.Input[i] - 1024;
        AICOLOR_LOG_IF(AICOLORdebug,
            "[%s()] Final_W1.H.Input[%d] = %d >= 1024, Final: %d\n",
            __FUNCTION__, i, Final_W1.H.Input[i] + 1024, Final_W1.H.Input[i]);
      }
    }

    rwAICOLOR_PRV.CSMC_CM_W1_HUE_0.bits.CSMC_H_W1_L = Final_W1.H.Input[0];
    rwAICOLOR_PRV.CSMC_CM_W1_HUE_0.bits.CSMC_H_W1_POINT0 = Final_W1.H.Input[1];
    rwAICOLOR_PRV.CSMC_CM_W1_HUE_1.bits.CSMC_H_W1_POINT1 = Final_W1.H.Input[2];
    rwAICOLOR_PRV.CSMC_CM_W1_HUE_1.bits.CSMC_H_W1_POINT2 = Final_W1.H.Input[3];
    rwAICOLOR_PRV.CSMC_CM_W1_HUE_1.bits.CSMC_H_W1_POINT3 = Final_W1.H.Input[4];
    rwAICOLOR_PRV.CSMC_CM_W1_HUE_2.bits.CSMC_H_W1_POINT4 = Final_W1.H.Input[5];
    rwAICOLOR_PRV.CSMC_CM_W1_HUE_0.bits.CSMC_H_W1_U = Final_W1.H.Input[6];
    rwAICOLOR_PRV.CSMC_CM_W1_HUE_2.bits.CSMC_H_W1_SLOPE0 = Final_W1.H.Slope[0];
    rwAICOLOR_PRV.CSMC_CM_W1_HUE_2.bits.CSMC_H_W1_SLOPE1 = Final_W1.H.Slope[1];
    rwAICOLOR_PRV.CSMC_CM_W1_HUE_3.bits.CSMC_H_W1_SLOPE2 = Final_W1.H.Slope[2];
    rwAICOLOR_PRV.CSMC_CM_W1_HUE_3.bits.CSMC_H_W1_SLOPE3 = Final_W1.H.Slope[3];
    rwAICOLOR_PRV.CSMC_CM_W1_HUE_3.bits.CSMC_H_W1_SLOPE4 = Final_W1.H.Slope[4];
    rwAICOLOR_PRV.CSMC_CM_W1_HUE_3.bits.CSMC_H_W1_SLOPE5 = Final_W1.H.Slope[5];
    rwAICOLOR_PRV.CSMC_CM_W1_HUE_4.bits.CSMC_H_W1_WGT_LSLOPE = Final_W1.H.WgtLS;
    rwAICOLOR_PRV.CSMC_CM_W1_HUE_4.bits.CSMC_H_W1_WGT_USLOPE = Final_W1.H.WgtUS;
    rwAICOLOR_PRV.CSMC_CM_W1_LUMA_0.bits.CSMC_Y_W1_L = Final_W1.Y.Input[0];
    rwAICOLOR_PRV.CSMC_CM_W1_LUMA_0.bits.CSMC_Y_W1_POINT0 = Final_W1.Y.Input[1];
    rwAICOLOR_PRV.CSMC_CM_W1_LUMA_1.bits.CSMC_Y_W1_POINT1 = Final_W1.Y.Input[2];
    rwAICOLOR_PRV.CSMC_CM_W1_LUMA_1.bits.CSMC_Y_W1_POINT2 = Final_W1.Y.Input[3];
    rwAICOLOR_PRV.CSMC_CM_W1_LUMA_1.bits.CSMC_Y_W1_POINT3 = Final_W1.Y.Input[4];
    rwAICOLOR_PRV.CSMC_CM_W1_LUMA_2.bits.CSMC_Y_W1_POINT4 = Final_W1.Y.Input[5];
    rwAICOLOR_PRV.CSMC_CM_W1_LUMA_0.bits.CSMC_Y_W1_U = Final_W1.Y.Input[6];
    rwAICOLOR_PRV.CSMC_CM_W1_LUMA_2.bits.CSMC_Y_W1_SLOPE0 = Final_W1.Y.Slope[0];
    rwAICOLOR_PRV.CSMC_CM_W1_LUMA_2.bits.CSMC_Y_W1_SLOPE1 = Final_W1.Y.Slope[1];
    rwAICOLOR_PRV.CSMC_CM_W1_LUMA_3.bits.CSMC_Y_W1_SLOPE2 = Final_W1.Y.Slope[2];
    rwAICOLOR_PRV.CSMC_CM_W1_LUMA_3.bits.CSMC_Y_W1_SLOPE3 = Final_W1.Y.Slope[3];
    rwAICOLOR_PRV.CSMC_CM_W1_LUMA_3.bits.CSMC_Y_W1_SLOPE4 = Final_W1.Y.Slope[4];
    rwAICOLOR_PRV.CSMC_CM_W1_LUMA_3.bits.CSMC_Y_W1_SLOPE5 = Final_W1.Y.Slope[5];
    rwAICOLOR_PRV.CSMC_CM_W1_LUMA_4.bits.CSMC_Y_W1_WGT_LSLOPE =
        Final_W1.Y.WgtLS;
    rwAICOLOR_PRV.CSMC_CM_W1_LUMA_4.bits.CSMC_Y_W1_WGT_USLOPE =
        Final_W1.Y.WgtUS;
    rwAICOLOR_PRV.CSMC_CM_W1_SAT_0.bits.CSMC_S_W1_L = Final_W1.S.Input[0];
    rwAICOLOR_PRV.CSMC_CM_W1_SAT_0.bits.CSMC_S_W1_POINT0 = Final_W1.S.Input[1];
    rwAICOLOR_PRV.CSMC_CM_W1_SAT_1.bits.CSMC_S_W1_POINT1 = Final_W1.S.Input[2];
    rwAICOLOR_PRV.CSMC_CM_W1_SAT_1.bits.CSMC_S_W1_POINT2 = Final_W1.S.Input[3];
    rwAICOLOR_PRV.CSMC_CM_W1_SAT_1.bits.CSMC_S_W1_POINT3 = Final_W1.S.Input[4];
    rwAICOLOR_PRV.CSMC_CM_W1_SAT_2.bits.CSMC_S_W1_POINT4 = Final_W1.S.Input[5];
    rwAICOLOR_PRV.CSMC_CM_W1_SAT_0.bits.CSMC_S_W1_U = Final_W1.S.Input[6];
    rwAICOLOR_PRV.CSMC_CM_W1_SAT_2.bits.CSMC_S_W1_SLOPE0 = Final_W1.S.Slope[0];
    rwAICOLOR_PRV.CSMC_CM_W1_SAT_2.bits.CSMC_S_W1_SLOPE1 = Final_W1.S.Slope[1];
    rwAICOLOR_PRV.CSMC_CM_W1_SAT_3.bits.CSMC_S_W1_SLOPE2 = Final_W1.S.Slope[2];
    rwAICOLOR_PRV.CSMC_CM_W1_SAT_3.bits.CSMC_S_W1_SLOPE3 = Final_W1.S.Slope[3];
    rwAICOLOR_PRV.CSMC_CM_W1_SAT_3.bits.CSMC_S_W1_SLOPE4 = Final_W1.S.Slope[4];
    rwAICOLOR_PRV.CSMC_CM_W1_SAT_3.bits.CSMC_S_W1_SLOPE5 = Final_W1.S.Slope[5];
    rwAICOLOR_PRV.CSMC_CM_W1_SAT_4.bits.CSMC_S_W1_WGT_LSLOPE = Final_W1.S.WgtLS;
    rwAICOLOR_PRV.CSMC_CM_W1_SAT_4.bits.CSMC_S_W1_WGT_USLOPE = Final_W1.S.WgtUS;

    // Print W1 log
    AICOLOR_LOG_IF(AICOLORdebug,
                   "[%s()] "
                   "w1_interpolation_mode = %d, cur_interpolation_mode = %d\n"
                   "CSMC_H_W1_L = %d, CSMC_H_W1_POINT0 = %d, "
                   "CSMC_H_W1_POINT1 = %d, CSMC_H_W1_POINT2 = %d, "
                   "CSMC_H_W1_POINT3 = %d, CSMC_H_W1_POINT4 = %d, "
                   "CSMC_H_W1_U = %d, CSMC_H_W1_SLOPE0 = %d, "
                   "CSMC_H_W1_SLOPE1 = %d, CSMC_H_W1_SLOPE2 = %d, "
                   "CSMC_H_W1_SLOPE3 = %d, CSMC_H_W1_SLOPE4 = %d, "
                   "CSMC_H_W1_SLOPE5 = %d, CSMC_H_W1_WGT_LSLOPE = %d, "
                   "CSMC_H_W1_WGT_USLOPE = %d\n", __FUNCTION__,
                   w1_interpolation_mode, cur_interpolation_mode,
                   rwAICOLOR_PRV.CSMC_CM_W1_HUE_0.bits.CSMC_H_W1_L,
                   rwAICOLOR_PRV.CSMC_CM_W1_HUE_0.bits.CSMC_H_W1_POINT0,
                   rwAICOLOR_PRV.CSMC_CM_W1_HUE_1.bits.CSMC_H_W1_POINT1,
                   rwAICOLOR_PRV.CSMC_CM_W1_HUE_1.bits.CSMC_H_W1_POINT2,
                   rwAICOLOR_PRV.CSMC_CM_W1_HUE_1.bits.CSMC_H_W1_POINT3,
                   rwAICOLOR_PRV.CSMC_CM_W1_HUE_2.bits.CSMC_H_W1_POINT4,
                   rwAICOLOR_PRV.CSMC_CM_W1_HUE_0.bits.CSMC_H_W1_U,
                   rwAICOLOR_PRV.CSMC_CM_W1_HUE_2.bits.CSMC_H_W1_SLOPE0,
                   rwAICOLOR_PRV.CSMC_CM_W1_HUE_2.bits.CSMC_H_W1_SLOPE1,
                   rwAICOLOR_PRV.CSMC_CM_W1_HUE_3.bits.CSMC_H_W1_SLOPE2,
                   rwAICOLOR_PRV.CSMC_CM_W1_HUE_3.bits.CSMC_H_W1_SLOPE3,
                   rwAICOLOR_PRV.CSMC_CM_W1_HUE_3.bits.CSMC_H_W1_SLOPE4,
                   rwAICOLOR_PRV.CSMC_CM_W1_HUE_3.bits.CSMC_H_W1_SLOPE5,
                   rwAICOLOR_PRV.CSMC_CM_W1_HUE_4.bits.CSMC_H_W1_WGT_LSLOPE,
                   rwAICOLOR_PRV.CSMC_CM_W1_HUE_4.bits.CSMC_H_W1_WGT_USLOPE);
    AICOLOR_LOG_IF(AICOLORdebug,
                   "CSMC_Y_W1_L = %d, "
                   "CSMC_Y_W1_POINT0 = %d, CSMC_Y_W1_POINT1 = %d, "
                   "CSMC_Y_W1_POINT2 = %d, CSMC_Y_W1_POINT3 = %d, "
                   "CSMC_Y_W1_POINT4 = %d, CSMC_Y_W1_U = %d, "
                   "CSMC_Y_W1_SLOPE0 = %d, CSMC_Y_W1_SLOPE1 = %d, "
                   "CSMC_Y_W1_SLOPE2 = %d, CSMC_Y_W1_SLOPE3 = %d, "
                   "CSMC_Y_W1_SLOPE4 = %d, CSMC_Y_W1_SLOPE5 = %d, "
                   "CSMC_Y_W1_WGT_LSLOPE = %d, CSMC_Y_W1_WGT_USLOPE = %d\n",
                   rwAICOLOR_PRV.CSMC_CM_W1_LUMA_0.bits.CSMC_Y_W1_L,
                   rwAICOLOR_PRV.CSMC_CM_W1_LUMA_0.bits.CSMC_Y_W1_POINT0,
                   rwAICOLOR_PRV.CSMC_CM_W1_LUMA_1.bits.CSMC_Y_W1_POINT1,
                   rwAICOLOR_PRV.CSMC_CM_W1_LUMA_1.bits.CSMC_Y_W1_POINT2,
                   rwAICOLOR_PRV.CSMC_CM_W1_LUMA_1.bits.CSMC_Y_W1_POINT3,
                   rwAICOLOR_PRV.CSMC_CM_W1_LUMA_2.bits.CSMC_Y_W1_POINT4,
                   rwAICOLOR_PRV.CSMC_CM_W1_LUMA_0.bits.CSMC_Y_W1_U,
                   rwAICOLOR_PRV.CSMC_CM_W1_LUMA_2.bits.CSMC_Y_W1_SLOPE0,
                   rwAICOLOR_PRV.CSMC_CM_W1_LUMA_2.bits.CSMC_Y_W1_SLOPE1,
                   rwAICOLOR_PRV.CSMC_CM_W1_LUMA_3.bits.CSMC_Y_W1_SLOPE2,
                   rwAICOLOR_PRV.CSMC_CM_W1_LUMA_3.bits.CSMC_Y_W1_SLOPE3,
                   rwAICOLOR_PRV.CSMC_CM_W1_LUMA_3.bits.CSMC_Y_W1_SLOPE4,
                   rwAICOLOR_PRV.CSMC_CM_W1_LUMA_3.bits.CSMC_Y_W1_SLOPE5,
                   rwAICOLOR_PRV.CSMC_CM_W1_LUMA_4.bits.CSMC_Y_W1_WGT_LSLOPE,
                   rwAICOLOR_PRV.CSMC_CM_W1_LUMA_4.bits.CSMC_Y_W1_WGT_USLOPE);
    AICOLOR_LOG_IF(AICOLORdebug,
                   "CSMC_S_W1_L = %d, CSMC_S_W1_POINT0 = %d, "
                   "CSMC_S_W1_POINT1 = %d, CSMC_S_W1_POINT2 = %d, "
                   "CSMC_S_W1_POINT3 = %d, CSMC_S_W1_POINT4 = %d, "
                   "CSMC_S_W1_U = %d, CSMC_S_W1_SLOPE0 = %d, "
                   "CSMC_S_W1_SLOPE1 = %d, CSMC_S_W1_SLOPE2 = %d, "
                   "CSMC_S_W1_SLOPE3 = %d, CSMC_S_W1_SLOPE4 = %d, "
                   "CSMC_S_W1_SLOPE5 = %d, CSMC_S_W1_WGT_LSLOPE = %d, "
                   "CSMC_S_W1_WGT_USLOPE = %d\n",
                   rwAICOLOR_PRV.CSMC_CM_W1_SAT_0.bits.CSMC_S_W1_L,
                   rwAICOLOR_PRV.CSMC_CM_W1_SAT_0.bits.CSMC_S_W1_POINT0,
                   rwAICOLOR_PRV.CSMC_CM_W1_SAT_1.bits.CSMC_S_W1_POINT1,
                   rwAICOLOR_PRV.CSMC_CM_W1_SAT_1.bits.CSMC_S_W1_POINT2,
                   rwAICOLOR_PRV.CSMC_CM_W1_SAT_1.bits.CSMC_S_W1_POINT3,
                   rwAICOLOR_PRV.CSMC_CM_W1_SAT_2.bits.CSMC_S_W1_POINT4,
                   rwAICOLOR_PRV.CSMC_CM_W1_SAT_0.bits.CSMC_S_W1_U,
                   rwAICOLOR_PRV.CSMC_CM_W1_SAT_2.bits.CSMC_S_W1_SLOPE0,
                   rwAICOLOR_PRV.CSMC_CM_W1_SAT_2.bits.CSMC_S_W1_SLOPE1,
                   rwAICOLOR_PRV.CSMC_CM_W1_SAT_3.bits.CSMC_S_W1_SLOPE2,
                   rwAICOLOR_PRV.CSMC_CM_W1_SAT_3.bits.CSMC_S_W1_SLOPE3,
                   rwAICOLOR_PRV.CSMC_CM_W1_SAT_3.bits.CSMC_S_W1_SLOPE4,
                   rwAICOLOR_PRV.CSMC_CM_W1_SAT_3.bits.CSMC_S_W1_SLOPE5,
                   rwAICOLOR_PRV.CSMC_CM_W1_SAT_4.bits.CSMC_S_W1_WGT_LSLOPE,
                   rwAICOLOR_PRV.CSMC_CM_W1_SAT_4.bits.CSMC_S_W1_WGT_USLOPE);
  }
  if (w2_interpolation_mode == cur_interpolation_mode) {
    // deal with Hue crossing 0
    for (i = 0; i < 7; i++) {
      if (Final_W2.H.Input[i] >= 1024) {
        Final_W2.H.Input[i] = Final_W2.H.Input[i] - 1024;
        AICOLOR_LOG_IF(AICOLORdebug,
            "[%s()] Final_W2.H.Input[%d] = %d >= 1024, Final: %d\n",
            __FUNCTION__, i, Final_W2.H.Input[i] + 1024, Final_W2.H.Input[i]);
      }
    }
    rwAICOLOR_PRV.CSMC_CM_W2_HUE_0.bits.CSMC_H_W2_L = Final_W2.H.Input[0];
    rwAICOLOR_PRV.CSMC_CM_W2_HUE_0.bits.CSMC_H_W2_POINT0 = Final_W2.H.Input[1];
    rwAICOLOR_PRV.CSMC_CM_W2_HUE_1.bits.CSMC_H_W2_POINT1 = Final_W2.H.Input[2];
    rwAICOLOR_PRV.CSMC_CM_W2_HUE_1.bits.CSMC_H_W2_POINT2 = Final_W2.H.Input[3];
    rwAICOLOR_PRV.CSMC_CM_W2_HUE_1.bits.CSMC_H_W2_POINT3 = Final_W2.H.Input[4];
    rwAICOLOR_PRV.CSMC_CM_W2_HUE_2.bits.CSMC_H_W2_POINT4 = Final_W2.H.Input[5];
    rwAICOLOR_PRV.CSMC_CM_W2_HUE_0.bits.CSMC_H_W2_U = Final_W2.H.Input[6];
    rwAICOLOR_PRV.CSMC_CM_W2_HUE_2.bits.CSMC_H_W2_SLOPE0 = Final_W2.H.Slope[0];
    rwAICOLOR_PRV.CSMC_CM_W2_HUE_2.bits.CSMC_H_W2_SLOPE1 = Final_W2.H.Slope[1];
    rwAICOLOR_PRV.CSMC_CM_W2_HUE_3.bits.CSMC_H_W2_SLOPE2 = Final_W2.H.Slope[2];
    rwAICOLOR_PRV.CSMC_CM_W2_HUE_3.bits.CSMC_H_W2_SLOPE3 = Final_W2.H.Slope[3];
    rwAICOLOR_PRV.CSMC_CM_W2_HUE_3.bits.CSMC_H_W2_SLOPE4 = Final_W2.H.Slope[4];
    rwAICOLOR_PRV.CSMC_CM_W2_HUE_3.bits.CSMC_H_W2_SLOPE5 = Final_W2.H.Slope[5];
    rwAICOLOR_PRV.CSMC_CM_W2_HUE_4.bits.CSMC_H_W2_WGT_LSLOPE = Final_W2.H.WgtLS;
    rwAICOLOR_PRV.CSMC_CM_W2_HUE_4.bits.CSMC_H_W2_WGT_USLOPE = Final_W2.H.WgtUS;
    rwAICOLOR_PRV.CSMC_CM_W2_LUMA_0.bits.CSMC_Y_W2_L = Final_W2.Y.Input[0];
    rwAICOLOR_PRV.CSMC_CM_W2_LUMA_0.bits.CSMC_Y_W2_POINT0 = Final_W2.Y.Input[1];
    rwAICOLOR_PRV.CSMC_CM_W2_LUMA_1.bits.CSMC_Y_W2_POINT1 = Final_W2.Y.Input[2];
    rwAICOLOR_PRV.CSMC_CM_W2_LUMA_1.bits.CSMC_Y_W2_POINT2 = Final_W2.Y.Input[3];
    rwAICOLOR_PRV.CSMC_CM_W2_LUMA_1.bits.CSMC_Y_W2_POINT3 = Final_W2.Y.Input[4];
    rwAICOLOR_PRV.CSMC_CM_W2_LUMA_2.bits.CSMC_Y_W2_POINT4 = Final_W2.Y.Input[5];
    rwAICOLOR_PRV.CSMC_CM_W2_LUMA_0.bits.CSMC_Y_W2_U = Final_W2.Y.Input[6];
    rwAICOLOR_PRV.CSMC_CM_W2_LUMA_2.bits.CSMC_Y_W2_SLOPE0 = Final_W2.Y.Slope[0];
    rwAICOLOR_PRV.CSMC_CM_W2_LUMA_2.bits.CSMC_Y_W2_SLOPE1 = Final_W2.Y.Slope[1];
    rwAICOLOR_PRV.CSMC_CM_W2_LUMA_3.bits.CSMC_Y_W2_SLOPE2 = Final_W2.Y.Slope[2];
    rwAICOLOR_PRV.CSMC_CM_W2_LUMA_3.bits.CSMC_Y_W2_SLOPE3 = Final_W2.Y.Slope[3];
    rwAICOLOR_PRV.CSMC_CM_W2_LUMA_3.bits.CSMC_Y_W2_SLOPE4 = Final_W2.Y.Slope[4];
    rwAICOLOR_PRV.CSMC_CM_W2_LUMA_3.bits.CSMC_Y_W2_SLOPE5 = Final_W2.Y.Slope[5];
    rwAICOLOR_PRV.CSMC_CM_W2_LUMA_4.bits.CSMC_Y_W2_WGT_LSLOPE =
        Final_W2.Y.WgtLS;
    rwAICOLOR_PRV.CSMC_CM_W2_LUMA_4.bits.CSMC_Y_W2_WGT_USLOPE =
        Final_W2.Y.WgtUS;
    rwAICOLOR_PRV.CSMC_CM_W2_SAT_0.bits.CSMC_S_W2_L = Final_W2.S.Input[0];
    rwAICOLOR_PRV.CSMC_CM_W2_SAT_0.bits.CSMC_S_W2_POINT0 = Final_W2.S.Input[1];
    rwAICOLOR_PRV.CSMC_CM_W2_SAT_1.bits.CSMC_S_W2_POINT1 = Final_W2.S.Input[2];
    rwAICOLOR_PRV.CSMC_CM_W2_SAT_1.bits.CSMC_S_W2_POINT2 = Final_W2.S.Input[3];
    rwAICOLOR_PRV.CSMC_CM_W2_SAT_1.bits.CSMC_S_W2_POINT3 = Final_W2.S.Input[4];
    rwAICOLOR_PRV.CSMC_CM_W2_SAT_2.bits.CSMC_S_W2_POINT4 = Final_W2.S.Input[5];
    rwAICOLOR_PRV.CSMC_CM_W2_SAT_0.bits.CSMC_S_W2_U = Final_W2.S.Input[6];
    rwAICOLOR_PRV.CSMC_CM_W2_SAT_2.bits.CSMC_S_W2_SLOPE0 = Final_W2.S.Slope[0];
    rwAICOLOR_PRV.CSMC_CM_W2_SAT_2.bits.CSMC_S_W2_SLOPE1 = Final_W2.S.Slope[1];
    rwAICOLOR_PRV.CSMC_CM_W2_SAT_3.bits.CSMC_S_W2_SLOPE2 = Final_W2.S.Slope[2];
    rwAICOLOR_PRV.CSMC_CM_W2_SAT_3.bits.CSMC_S_W2_SLOPE3 = Final_W2.S.Slope[3];
    rwAICOLOR_PRV.CSMC_CM_W2_SAT_3.bits.CSMC_S_W2_SLOPE4 = Final_W2.S.Slope[4];
    rwAICOLOR_PRV.CSMC_CM_W2_SAT_3.bits.CSMC_S_W2_SLOPE5 = Final_W2.S.Slope[5];
    rwAICOLOR_PRV.CSMC_CM_W2_SAT_4.bits.CSMC_S_W2_WGT_LSLOPE = Final_W2.S.WgtLS;
    rwAICOLOR_PRV.CSMC_CM_W2_SAT_4.bits.CSMC_S_W2_WGT_USLOPE = Final_W2.S.WgtUS;

    // Print W2 log
    AICOLOR_LOG_IF(AICOLORdebug,
                   "[%s()] "
                   "w2_interpolation_mode = %d, cur_interpolation_mode = %d\n"
                   "CSMC_H_W2_L = %d, CSMC_H_W2_POINT0 = %d, "
                   "CSMC_H_W2_POINT1 = %d, CSMC_H_W2_POINT2 = %d, "
                   "CSMC_H_W2_POINT3 = %d, CSMC_H_W2_POINT4 = %d, "
                   "CSMC_H_W2_U = %d, CSMC_H_W2_SLOPE0 = %d, "
                   "CSMC_H_W2_SLOPE1 = %d, CSMC_H_W2_SLOPE2 = %d, "
                   "CSMC_H_W2_SLOPE3 = %d, CSMC_H_W2_SLOPE4 = %d, "
                   "CSMC_H_W2_SLOPE5 = %d, CSMC_H_W2_WGT_LSLOPE = %d, "
                   "CSMC_H_W2_WGT_USLOPE = %d\n", __FUNCTION__,
                   w2_interpolation_mode, cur_interpolation_mode,
                   rwAICOLOR_PRV.CSMC_CM_W2_HUE_0.bits.CSMC_H_W2_L,
                   rwAICOLOR_PRV.CSMC_CM_W2_HUE_0.bits.CSMC_H_W2_POINT0,
                   rwAICOLOR_PRV.CSMC_CM_W2_HUE_1.bits.CSMC_H_W2_POINT1,
                   rwAICOLOR_PRV.CSMC_CM_W2_HUE_1.bits.CSMC_H_W2_POINT2,
                   rwAICOLOR_PRV.CSMC_CM_W2_HUE_1.bits.CSMC_H_W2_POINT3,
                   rwAICOLOR_PRV.CSMC_CM_W2_HUE_2.bits.CSMC_H_W2_POINT4,
                   rwAICOLOR_PRV.CSMC_CM_W2_HUE_0.bits.CSMC_H_W2_U,
                   rwAICOLOR_PRV.CSMC_CM_W2_HUE_2.bits.CSMC_H_W2_SLOPE0,
                   rwAICOLOR_PRV.CSMC_CM_W2_HUE_2.bits.CSMC_H_W2_SLOPE1,
                   rwAICOLOR_PRV.CSMC_CM_W2_HUE_3.bits.CSMC_H_W2_SLOPE2,
                   rwAICOLOR_PRV.CSMC_CM_W2_HUE_3.bits.CSMC_H_W2_SLOPE3,
                   rwAICOLOR_PRV.CSMC_CM_W2_HUE_3.bits.CSMC_H_W2_SLOPE4,
                   rwAICOLOR_PRV.CSMC_CM_W2_HUE_3.bits.CSMC_H_W2_SLOPE5,
                   rwAICOLOR_PRV.CSMC_CM_W2_HUE_4.bits.CSMC_H_W2_WGT_LSLOPE,
                   rwAICOLOR_PRV.CSMC_CM_W2_HUE_4.bits.CSMC_H_W2_WGT_USLOPE);
    AICOLOR_LOG_IF(AICOLORdebug,
                   "CSMC_Y_W2_L = %d, "
                   "CSMC_Y_W2_POINT0 = %d, CSMC_Y_W2_POINT1 = %d, "
                   "CSMC_Y_W2_POINT2 = %d, CSMC_Y_W2_POINT3 = %d, "
                   "CSMC_Y_W2_POINT4 = %d, CSMC_Y_W2_U = %d, "
                   "CSMC_Y_W2_SLOPE0 = %d, CSMC_Y_W2_SLOPE1 = %d, "
                   "CSMC_Y_W2_SLOPE2 = %d, CSMC_Y_W2_SLOPE3 = %d, "
                   "CSMC_Y_W2_SLOPE4 = %d, CSMC_Y_W2_SLOPE5 = %d, "
                   "CSMC_Y_W2_WGT_LSLOPE = %d, CSMC_Y_W2_WGT_USLOPE = %d\n",
                   rwAICOLOR_PRV.CSMC_CM_W2_LUMA_0.bits.CSMC_Y_W2_L,
                   rwAICOLOR_PRV.CSMC_CM_W2_LUMA_0.bits.CSMC_Y_W2_POINT0,
                   rwAICOLOR_PRV.CSMC_CM_W2_LUMA_1.bits.CSMC_Y_W2_POINT1,
                   rwAICOLOR_PRV.CSMC_CM_W2_LUMA_1.bits.CSMC_Y_W2_POINT2,
                   rwAICOLOR_PRV.CSMC_CM_W2_LUMA_1.bits.CSMC_Y_W2_POINT3,
                   rwAICOLOR_PRV.CSMC_CM_W2_LUMA_2.bits.CSMC_Y_W2_POINT4,
                   rwAICOLOR_PRV.CSMC_CM_W2_LUMA_0.bits.CSMC_Y_W2_U,
                   rwAICOLOR_PRV.CSMC_CM_W2_LUMA_2.bits.CSMC_Y_W2_SLOPE0,
                   rwAICOLOR_PRV.CSMC_CM_W2_LUMA_2.bits.CSMC_Y_W2_SLOPE1,
                   rwAICOLOR_PRV.CSMC_CM_W2_LUMA_3.bits.CSMC_Y_W2_SLOPE2,
                   rwAICOLOR_PRV.CSMC_CM_W2_LUMA_3.bits.CSMC_Y_W2_SLOPE3,
                   rwAICOLOR_PRV.CSMC_CM_W2_LUMA_3.bits.CSMC_Y_W2_SLOPE4,
                   rwAICOLOR_PRV.CSMC_CM_W2_LUMA_3.bits.CSMC_Y_W2_SLOPE5,
                   rwAICOLOR_PRV.CSMC_CM_W2_LUMA_4.bits.CSMC_Y_W2_WGT_LSLOPE,
                   rwAICOLOR_PRV.CSMC_CM_W2_LUMA_4.bits.CSMC_Y_W2_WGT_USLOPE);
    AICOLOR_LOG_IF(AICOLORdebug,
                   "CSMC_S_W2_L = %d, CSMC_S_W2_POINT0 = %d, "
                   "CSMC_S_W2_POINT1 = %d, CSMC_S_W2_POINT2 = %d, "
                   "CSMC_S_W2_POINT3 = %d, CSMC_S_W2_POINT4 = %d, "
                   "CSMC_S_W2_U = %d, CSMC_S_W2_SLOPE0 = %d, "
                   "CSMC_S_W2_SLOPE1 = %d, CSMC_S_W2_SLOPE2 = %d, "
                   "CSMC_S_W2_SLOPE3 = %d, CSMC_S_W2_SLOPE4 = %d, "
                   "CSMC_S_W2_SLOPE5 = %d, CSMC_S_W2_WGT_LSLOPE = %d, "
                   "CSMC_S_W2_WGT_USLOPE = %d\n",
                   rwAICOLOR_PRV.CSMC_CM_W2_SAT_0.bits.CSMC_S_W2_L,
                   rwAICOLOR_PRV.CSMC_CM_W2_SAT_0.bits.CSMC_S_W2_POINT0,
                   rwAICOLOR_PRV.CSMC_CM_W2_SAT_1.bits.CSMC_S_W2_POINT1,
                   rwAICOLOR_PRV.CSMC_CM_W2_SAT_1.bits.CSMC_S_W2_POINT2,
                   rwAICOLOR_PRV.CSMC_CM_W2_SAT_1.bits.CSMC_S_W2_POINT3,
                   rwAICOLOR_PRV.CSMC_CM_W2_SAT_2.bits.CSMC_S_W2_POINT4,
                   rwAICOLOR_PRV.CSMC_CM_W2_SAT_0.bits.CSMC_S_W2_U,
                   rwAICOLOR_PRV.CSMC_CM_W2_SAT_2.bits.CSMC_S_W2_SLOPE0,
                   rwAICOLOR_PRV.CSMC_CM_W2_SAT_2.bits.CSMC_S_W2_SLOPE1,
                   rwAICOLOR_PRV.CSMC_CM_W2_SAT_3.bits.CSMC_S_W2_SLOPE2,
                   rwAICOLOR_PRV.CSMC_CM_W2_SAT_3.bits.CSMC_S_W2_SLOPE3,
                   rwAICOLOR_PRV.CSMC_CM_W2_SAT_3.bits.CSMC_S_W2_SLOPE4,
                   rwAICOLOR_PRV.CSMC_CM_W2_SAT_3.bits.CSMC_S_W2_SLOPE5,
                   rwAICOLOR_PRV.CSMC_CM_W2_SAT_4.bits.CSMC_S_W2_WGT_LSLOPE,
                   rwAICOLOR_PRV.CSMC_CM_W2_SAT_4.bits.CSMC_S_W2_WGT_USLOPE);
  }
  if (w3_interpolation_mode == cur_interpolation_mode) {
    // deal with Hue crossing 0
    for (i = 0; i < 7; i++) {
      if (Final_W3.H.Input[i] >= 1024) {
        Final_W3.H.Input[i] = Final_W3.H.Input[i] - 1024;
        AICOLOR_LOG_IF(AICOLORdebug,
            "[%s()] Final_W3.H.Input[%d] = %d >= 1024, Final: %d\n",
            __FUNCTION__, i, Final_W3.H.Input[i] + 1024, Final_W3.H.Input[i]);
      }
    }
    rwAICOLOR_PRV.CSMC_CM_W3_HUE_0.bits.CSMC_H_W3_L = Final_W3.H.Input[0];
    rwAICOLOR_PRV.CSMC_CM_W3_HUE_0.bits.CSMC_H_W3_POINT0 = Final_W3.H.Input[1];
    rwAICOLOR_PRV.CSMC_CM_W3_HUE_1.bits.CSMC_H_W3_POINT1 = Final_W3.H.Input[2];
    rwAICOLOR_PRV.CSMC_CM_W3_HUE_1.bits.CSMC_H_W3_POINT2 = Final_W3.H.Input[3];
    rwAICOLOR_PRV.CSMC_CM_W3_HUE_1.bits.CSMC_H_W3_POINT3 = Final_W3.H.Input[4];
    rwAICOLOR_PRV.CSMC_CM_W3_HUE_2.bits.CSMC_H_W3_POINT4 = Final_W3.H.Input[5];
    rwAICOLOR_PRV.CSMC_CM_W3_HUE_0.bits.CSMC_H_W3_U = Final_W3.H.Input[6];
    rwAICOLOR_PRV.CSMC_CM_W3_HUE_2.bits.CSMC_H_W3_SLOPE0 = Final_W3.H.Slope[0];
    rwAICOLOR_PRV.CSMC_CM_W3_HUE_2.bits.CSMC_H_W3_SLOPE1 = Final_W3.H.Slope[1];
    rwAICOLOR_PRV.CSMC_CM_W3_HUE_3.bits.CSMC_H_W3_SLOPE2 = Final_W3.H.Slope[2];
    rwAICOLOR_PRV.CSMC_CM_W3_HUE_3.bits.CSMC_H_W3_SLOPE3 = Final_W3.H.Slope[3];
    rwAICOLOR_PRV.CSMC_CM_W3_HUE_3.bits.CSMC_H_W3_SLOPE4 = Final_W3.H.Slope[4];
    rwAICOLOR_PRV.CSMC_CM_W3_HUE_3.bits.CSMC_H_W3_SLOPE5 = Final_W3.H.Slope[5];
    rwAICOLOR_PRV.CSMC_CM_W3_HUE_4.bits.CSMC_H_W3_WGT_LSLOPE = Final_W3.H.WgtLS;
    rwAICOLOR_PRV.CSMC_CM_W3_HUE_4.bits.CSMC_H_W3_WGT_USLOPE = Final_W3.H.WgtUS;
    rwAICOLOR_PRV.CSMC_CM_W3_LUMA_0.bits.CSMC_Y_W3_L = Final_W3.Y.Input[0];
    rwAICOLOR_PRV.CSMC_CM_W3_LUMA_0.bits.CSMC_Y_W3_POINT0 = Final_W3.Y.Input[1];
    rwAICOLOR_PRV.CSMC_CM_W3_LUMA_1.bits.CSMC_Y_W3_POINT1 = Final_W3.Y.Input[2];
    rwAICOLOR_PRV.CSMC_CM_W3_LUMA_1.bits.CSMC_Y_W3_POINT2 = Final_W3.Y.Input[3];
    rwAICOLOR_PRV.CSMC_CM_W3_LUMA_1.bits.CSMC_Y_W3_POINT3 = Final_W3.Y.Input[4];
    rwAICOLOR_PRV.CSMC_CM_W3_LUMA_2.bits.CSMC_Y_W3_POINT4 = Final_W3.Y.Input[5];
    rwAICOLOR_PRV.CSMC_CM_W3_LUMA_0.bits.CSMC_Y_W3_U = Final_W3.Y.Input[6];
    rwAICOLOR_PRV.CSMC_CM_W3_LUMA_2.bits.CSMC_Y_W3_SLOPE0 = Final_W3.Y.Slope[0];
    rwAICOLOR_PRV.CSMC_CM_W3_LUMA_2.bits.CSMC_Y_W3_SLOPE1 = Final_W3.Y.Slope[1];
    rwAICOLOR_PRV.CSMC_CM_W3_LUMA_3.bits.CSMC_Y_W3_SLOPE2 = Final_W3.Y.Slope[2];
    rwAICOLOR_PRV.CSMC_CM_W3_LUMA_3.bits.CSMC_Y_W3_SLOPE3 = Final_W3.Y.Slope[3];
    rwAICOLOR_PRV.CSMC_CM_W3_LUMA_3.bits.CSMC_Y_W3_SLOPE4 = Final_W3.Y.Slope[4];
    rwAICOLOR_PRV.CSMC_CM_W3_LUMA_3.bits.CSMC_Y_W3_SLOPE5 = Final_W3.Y.Slope[5];
    rwAICOLOR_PRV.CSMC_CM_W3_LUMA_4.bits.CSMC_Y_W3_WGT_LSLOPE =
        Final_W3.Y.WgtLS;
    rwAICOLOR_PRV.CSMC_CM_W3_LUMA_4.bits.CSMC_Y_W3_WGT_USLOPE =
        Final_W3.Y.WgtUS;
    rwAICOLOR_PRV.CSMC_CM_W3_SAT_0.bits.CSMC_S_W3_L = Final_W3.S.Input[0];
    rwAICOLOR_PRV.CSMC_CM_W3_SAT_0.bits.CSMC_S_W3_POINT0 = Final_W3.S.Input[1];
    rwAICOLOR_PRV.CSMC_CM_W3_SAT_1.bits.CSMC_S_W3_POINT1 = Final_W3.S.Input[2];
    rwAICOLOR_PRV.CSMC_CM_W3_SAT_1.bits.CSMC_S_W3_POINT2 = Final_W3.S.Input[3];
    rwAICOLOR_PRV.CSMC_CM_W3_SAT_1.bits.CSMC_S_W3_POINT3 = Final_W3.S.Input[4];
    rwAICOLOR_PRV.CSMC_CM_W3_SAT_2.bits.CSMC_S_W3_POINT4 = Final_W3.S.Input[5];
    rwAICOLOR_PRV.CSMC_CM_W3_SAT_0.bits.CSMC_S_W3_U = Final_W3.S.Input[6];
    rwAICOLOR_PRV.CSMC_CM_W3_SAT_2.bits.CSMC_S_W3_SLOPE0 = Final_W3.S.Slope[0];
    rwAICOLOR_PRV.CSMC_CM_W3_SAT_2.bits.CSMC_S_W3_SLOPE1 = Final_W3.S.Slope[1];
    rwAICOLOR_PRV.CSMC_CM_W3_SAT_3.bits.CSMC_S_W3_SLOPE2 = Final_W3.S.Slope[2];
    rwAICOLOR_PRV.CSMC_CM_W3_SAT_3.bits.CSMC_S_W3_SLOPE3 = Final_W3.S.Slope[3];
    rwAICOLOR_PRV.CSMC_CM_W3_SAT_3.bits.CSMC_S_W3_SLOPE4 = Final_W3.S.Slope[4];
    rwAICOLOR_PRV.CSMC_CM_W3_SAT_3.bits.CSMC_S_W3_SLOPE5 = Final_W3.S.Slope[5];
    rwAICOLOR_PRV.CSMC_CM_W3_SAT_4.bits.CSMC_S_W3_WGT_LSLOPE = Final_W3.S.WgtLS;
    rwAICOLOR_PRV.CSMC_CM_W3_SAT_4.bits.CSMC_S_W3_WGT_USLOPE = Final_W3.S.WgtUS;

    // Print W3 log
    AICOLOR_LOG_IF(AICOLORdebug,
                   "[%s()] "
                   "w3_interpolation_mode = %d, cur_interpolation_mode = %d\n"
                   "CSMC_H_W3_L = %d, CSMC_H_W3_POINT0 = %d, "
                   "CSMC_H_W3_POINT1 = %d, CSMC_H_W3_POINT2 = %d, "
                   "CSMC_H_W3_POINT3 = %d, CSMC_H_W3_POINT4 = %d, "
                   "CSMC_H_W3_U = %d, CSMC_H_W3_SLOPE0 = %d, "
                   "CSMC_H_W3_SLOPE1 = %d, CSMC_H_W3_SLOPE2 = %d, "
                   "CSMC_H_W3_SLOPE3 = %d, CSMC_H_W3_SLOPE4 = %d, "
                   "CSMC_H_W3_SLOPE5 = %d, CSMC_H_W3_WGT_LSLOPE = %d, "
                   "CSMC_H_W3_WGT_USLOPE = %d\n", __FUNCTION__,
                   w3_interpolation_mode, cur_interpolation_mode,
                   rwAICOLOR_PRV.CSMC_CM_W3_HUE_0.bits.CSMC_H_W3_L,
                   rwAICOLOR_PRV.CSMC_CM_W3_HUE_0.bits.CSMC_H_W3_POINT0,
                   rwAICOLOR_PRV.CSMC_CM_W3_HUE_1.bits.CSMC_H_W3_POINT1,
                   rwAICOLOR_PRV.CSMC_CM_W3_HUE_1.bits.CSMC_H_W3_POINT2,
                   rwAICOLOR_PRV.CSMC_CM_W3_HUE_1.bits.CSMC_H_W3_POINT3,
                   rwAICOLOR_PRV.CSMC_CM_W3_HUE_2.bits.CSMC_H_W3_POINT4,
                   rwAICOLOR_PRV.CSMC_CM_W3_HUE_0.bits.CSMC_H_W3_U,
                   rwAICOLOR_PRV.CSMC_CM_W3_HUE_2.bits.CSMC_H_W3_SLOPE0,
                   rwAICOLOR_PRV.CSMC_CM_W3_HUE_2.bits.CSMC_H_W3_SLOPE1,
                   rwAICOLOR_PRV.CSMC_CM_W3_HUE_3.bits.CSMC_H_W3_SLOPE2,
                   rwAICOLOR_PRV.CSMC_CM_W3_HUE_3.bits.CSMC_H_W3_SLOPE3,
                   rwAICOLOR_PRV.CSMC_CM_W3_HUE_3.bits.CSMC_H_W3_SLOPE4,
                   rwAICOLOR_PRV.CSMC_CM_W3_HUE_3.bits.CSMC_H_W3_SLOPE5,
                   rwAICOLOR_PRV.CSMC_CM_W3_HUE_4.bits.CSMC_H_W3_WGT_LSLOPE,
                   rwAICOLOR_PRV.CSMC_CM_W3_HUE_4.bits.CSMC_H_W3_WGT_USLOPE);
    AICOLOR_LOG_IF(AICOLORdebug,
                   "CSMC_Y_W3_L = %d, "
                   "CSMC_Y_W3_POINT0 = %d, CSMC_Y_W3_POINT1 = %d, "
                   "CSMC_Y_W3_POINT2 = %d, CSMC_Y_W3_POINT3 = %d, "
                   "CSMC_Y_W3_POINT4 = %d, CSMC_Y_W3_U = %d, "
                   "CSMC_Y_W3_SLOPE0 = %d, CSMC_Y_W3_SLOPE1 = %d, "
                   "CSMC_Y_W3_SLOPE2 = %d, CSMC_Y_W3_SLOPE3 = %d, "
                   "CSMC_Y_W3_SLOPE4 = %d, CSMC_Y_W3_SLOPE5 = %d, "
                   "CSMC_Y_W3_WGT_LSLOPE = %d, CSMC_Y_W3_WGT_USLOPE = %d\n",
                   rwAICOLOR_PRV.CSMC_CM_W3_LUMA_0.bits.CSMC_Y_W3_L,
                   rwAICOLOR_PRV.CSMC_CM_W3_LUMA_0.bits.CSMC_Y_W3_POINT0,
                   rwAICOLOR_PRV.CSMC_CM_W3_LUMA_1.bits.CSMC_Y_W3_POINT1,
                   rwAICOLOR_PRV.CSMC_CM_W3_LUMA_1.bits.CSMC_Y_W3_POINT2,
                   rwAICOLOR_PRV.CSMC_CM_W3_LUMA_1.bits.CSMC_Y_W3_POINT3,
                   rwAICOLOR_PRV.CSMC_CM_W3_LUMA_2.bits.CSMC_Y_W3_POINT4,
                   rwAICOLOR_PRV.CSMC_CM_W3_LUMA_0.bits.CSMC_Y_W3_U,
                   rwAICOLOR_PRV.CSMC_CM_W3_LUMA_2.bits.CSMC_Y_W3_SLOPE0,
                   rwAICOLOR_PRV.CSMC_CM_W3_LUMA_2.bits.CSMC_Y_W3_SLOPE1,
                   rwAICOLOR_PRV.CSMC_CM_W3_LUMA_3.bits.CSMC_Y_W3_SLOPE2,
                   rwAICOLOR_PRV.CSMC_CM_W3_LUMA_3.bits.CSMC_Y_W3_SLOPE3,
                   rwAICOLOR_PRV.CSMC_CM_W3_LUMA_3.bits.CSMC_Y_W3_SLOPE4,
                   rwAICOLOR_PRV.CSMC_CM_W3_LUMA_3.bits.CSMC_Y_W3_SLOPE5,
                   rwAICOLOR_PRV.CSMC_CM_W3_LUMA_4.bits.CSMC_Y_W3_WGT_LSLOPE,
                   rwAICOLOR_PRV.CSMC_CM_W3_LUMA_4.bits.CSMC_Y_W3_WGT_USLOPE);
    AICOLOR_LOG_IF(AICOLORdebug,
                   "CSMC_S_W3_L = %d, CSMC_S_W3_POINT0 = %d, "
                   "CSMC_S_W3_POINT1 = %d, CSMC_S_W3_POINT2 = %d, "
                   "CSMC_S_W3_POINT3 = %d, CSMC_S_W3_POINT4 = %d, "
                   "CSMC_S_W3_U = %d, CSMC_S_W3_SLOPE0 = %d, "
                   "CSMC_S_W3_SLOPE1 = %d, CSMC_S_W3_SLOPE2 = %d, "
                   "CSMC_S_W3_SLOPE3 = %d, CSMC_S_W3_SLOPE4 = %d, "
                   "CSMC_S_W3_SLOPE5 = %d, CSMC_S_W3_WGT_LSLOPE = %d, "
                   "CSMC_S_W3_WGT_USLOPE = %d\n",
                   rwAICOLOR_PRV.CSMC_CM_W3_SAT_0.bits.CSMC_S_W3_L,
                   rwAICOLOR_PRV.CSMC_CM_W3_SAT_0.bits.CSMC_S_W3_POINT0,
                   rwAICOLOR_PRV.CSMC_CM_W3_SAT_1.bits.CSMC_S_W3_POINT1,
                   rwAICOLOR_PRV.CSMC_CM_W3_SAT_1.bits.CSMC_S_W3_POINT2,
                   rwAICOLOR_PRV.CSMC_CM_W3_SAT_1.bits.CSMC_S_W3_POINT3,
                   rwAICOLOR_PRV.CSMC_CM_W3_SAT_2.bits.CSMC_S_W3_POINT4,
                   rwAICOLOR_PRV.CSMC_CM_W3_SAT_0.bits.CSMC_S_W3_U,
                   rwAICOLOR_PRV.CSMC_CM_W3_SAT_2.bits.CSMC_S_W3_SLOPE0,
                   rwAICOLOR_PRV.CSMC_CM_W3_SAT_2.bits.CSMC_S_W3_SLOPE1,
                   rwAICOLOR_PRV.CSMC_CM_W3_SAT_3.bits.CSMC_S_W3_SLOPE2,
                   rwAICOLOR_PRV.CSMC_CM_W3_SAT_3.bits.CSMC_S_W3_SLOPE3,
                   rwAICOLOR_PRV.CSMC_CM_W3_SAT_3.bits.CSMC_S_W3_SLOPE4,
                   rwAICOLOR_PRV.CSMC_CM_W3_SAT_3.bits.CSMC_S_W3_SLOPE5,
                   rwAICOLOR_PRV.CSMC_CM_W3_SAT_4.bits.CSMC_S_W3_WGT_LSLOPE,
                   rwAICOLOR_PRV.CSMC_CM_W3_SAT_4.bits.CSMC_S_W3_WGT_USLOPE);
  }
}

/*
 * This function do calculate the ratio of interpolation.
 * Which the input include real_mired, upper_mired, lower_mired, real_lv,
 * upper_lv, lower_lv and the result
 */
void AICOLOR_RatioCalc(double* ratio_list, double real_mired,
                       double upper_mired, double lower_mired, double real_lv,
                       double upper_lv, double lower_lv) {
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
}

/*
 * This function do AICOLOR interpolation for one param and save the value
 * to param_temp, Where input includes ratio list of 4 table, param_temp,
 * 4 params.
 */
int32_t AICOLOR_ParamInterpolation(const double* ratio_list,
                                    const int32_t param_LL,
                                    const int32_t param_LU,
                                    const int32_t param_UL,
                                    const int32_t param_UU) {
  double ans = 0;
  ans = ratio_list[0] * param_LL +
        ratio_list[1] * param_LU +
        ratio_list[2] * param_UL +
        ratio_list[3] * param_UU;
  ans = ans > 0 ? ans + 0.5 : ans - 0.5;
  return (int32_t)ans;
}

// fix start & end point
void Fill_Start_End_Point_MANUAL(WINDOW& W_LvLoMiredLo, WINDOW& W_LvLoMiredUp,
                                 WINDOW& W_LvUpMiredLo, WINDOW& W_LvUpMiredUp,
                                 WINDOW& W) {
  // fix start point
  W_LvLoMiredLo.H.Otput[0] = W_LvLoMiredLo.H.Input[0];
  W_LvLoMiredLo.Y.Otput[0] = W_LvLoMiredLo.Y.Input[0];
  W_LvLoMiredLo.S.Otput[0] = W_LvLoMiredLo.S.Input[0];

  W_LvLoMiredUp.H.Otput[0] = W_LvLoMiredUp.H.Input[0];
  W_LvLoMiredUp.Y.Otput[0] = W_LvLoMiredUp.Y.Input[0];
  W_LvLoMiredUp.S.Otput[0] = W_LvLoMiredUp.S.Input[0];

  W_LvUpMiredLo.H.Otput[0] = W_LvUpMiredLo.H.Input[0];
  W_LvUpMiredLo.Y.Otput[0] = W_LvUpMiredLo.Y.Input[0];
  W_LvUpMiredLo.S.Otput[0] = W_LvUpMiredLo.S.Input[0];

  W_LvUpMiredUp.H.Otput[0] = W_LvUpMiredUp.H.Input[0];
  W_LvUpMiredUp.Y.Otput[0] = W_LvUpMiredUp.Y.Input[0];
  W_LvUpMiredUp.S.Otput[0] = W_LvUpMiredUp.S.Input[0];

  W.H.Otput[0] = W.H.Input[0];
  W.Y.Otput[0] = W.Y.Input[0];
  W.S.Otput[0] = W.S.Input[0];

  // fix end point
  W_LvLoMiredLo.H.Otput[6] = W_LvLoMiredLo.H.Input[6];
  W_LvLoMiredLo.Y.Otput[6] = W_LvLoMiredLo.Y.Input[6];
  W_LvLoMiredLo.S.Otput[6] = W_LvLoMiredLo.S.Input[6];

  W_LvLoMiredUp.H.Otput[6] = W_LvLoMiredUp.H.Input[6];
  W_LvLoMiredUp.Y.Otput[6] = W_LvLoMiredUp.Y.Input[6];
  W_LvLoMiredUp.S.Otput[6] = W_LvLoMiredUp.S.Input[6];

  W_LvUpMiredLo.H.Otput[6] = W_LvUpMiredLo.H.Input[6];
  W_LvUpMiredLo.Y.Otput[6] = W_LvUpMiredLo.Y.Input[6];
  W_LvUpMiredLo.S.Otput[6] = W_LvUpMiredLo.S.Input[6];

  W_LvUpMiredUp.H.Otput[6] = W_LvUpMiredUp.H.Input[6];
  W_LvUpMiredUp.Y.Otput[6] = W_LvUpMiredUp.Y.Input[6];
  W_LvUpMiredUp.S.Otput[6] = W_LvUpMiredUp.S.Input[6];

  W.H.Otput[6] = W.H.Input[6];
  W.Y.Otput[6] = W.Y.Input[6];
  W.S.Otput[6] = W.S.Input[6];
}

/*
 * This function do IIR
 */
uint32_t AICOLOR_ParamIIR(uint32_t cur, uint32_t tar, uint32_t step) {
  int32_t delta = cur - tar;
  if (abs(delta) > step) {
    return (delta > 0) ? (cur - step) : (cur + step);
  } else {
    return tar;
  }
}

/*
 * This function is for Y/H Offset calculation by User defined target
 */
void Calculate_YH_Offset(int32_t Target, int32_t Source, int32_t enable,
                   int32_t MaxOfst, int32_t *Offset, int32_t default_offset) {
  MaxOfst = abs(MaxOfst);

  if (Target) {
    if (enable & 0x02) {
      *Offset = ((Target - Source) > 0) ? (Target - Source) : 0;
      if (enable & 0x04) {
        *Offset = (*Offset > MaxOfst) ? MaxOfst : *Offset;
      }
    } else {
      *Offset = Target - Source;
      if (enable & 0x04) {
        if (*Offset > 0) {
          *Offset = (*Offset > MaxOfst) ? MaxOfst : *Offset;
        }
        if (*Offset < 0) {
          *Offset = (abs(*Offset) > MaxOfst) ? (0 - MaxOfst) : *Offset;
        }
      }
    }
  } else {
    *Offset = default_offset;
  }
}

/*
 * This function is for H Offset calculation by User defined target
 */
void Calculate_Final_H_Offset(PARAM_AIWINDOW& param_aiwd,
                              int32_t MaxOffset, H_OFFSET *Ofst_Out) {
  int32_t Diff = param_aiwd.H_OFFSET3;
  if (Diff > 0) {
    Diff = (Diff > MaxOffset) ? MaxOffset: Diff;
  } else if (Diff < 0) {
    Diff = (abs(Diff) > MaxOffset) ? (0 - MaxOffset): Diff;
  } else { }

  if ((param_aiwd.H_TARGET) || ((param_aiwd.H_OFFSET3 != 0) &&
      (param_aiwd.H_OFFSET1 == 0) && (param_aiwd.H_OFFSET2 == 0) &&
      (param_aiwd.H_OFFSET4 == 0) && (param_aiwd.H_OFFSET5 == 0))) {
    int32_t Pos_l = param_aiwd.POS_L;  // 5
    int32_t Pos_h = param_aiwd.POS_H;  // 5
    int32_t Neg_l = param_aiwd.NEG_L;  // 5
    int32_t Neg_h = param_aiwd.NEG_H;  // 5

    if (Diff > 0) {
      Ofst_Out->Ofst1_H = (((Diff*333*(Pos_l+ 10))/10))/ 1000;
      Ofst_Out->Ofst2_H = (((Diff*667*(Pos_h+ 10))/10))/ 1000;
      Ofst_Out->Ofst3_H = Diff;
      Ofst_Out->Ofst4_H = Diff-(((Diff*333*(Neg_l+10))/10))/ 1000;
      Ofst_Out->Ofst5_H = Diff-(((Diff*667*(Neg_h+10))/10))/ 1000;
    } else if (Diff < 0) {
      Ofst_Out->Ofst1_H = 0-(((Diff*333*(Neg_h-10)/10))/ 1000);
      Ofst_Out->Ofst2_H = 0-(((Diff*667*(Neg_l-10)/10))/ 1000);
      Ofst_Out->Ofst3_H = Diff;
      Ofst_Out->Ofst4_H = ((Diff*667*(Pos_h+10)/10))/ 1000;
      Ofst_Out->Ofst5_H = ((Diff*333*(Pos_l+10)/10))/ 1000;
    } else {
      Ofst_Out->Ofst1_H = Ofst_Out->Ofst2_H = Ofst_Out->Ofst3_H =
      Ofst_Out->Ofst4_H = Ofst_Out->Ofst5_H = Diff;
    }

  } else {
      Ofst_Out->Ofst1_H = param_aiwd.H_OFFSET1;
      Ofst_Out->Ofst2_H = param_aiwd.H_OFFSET2;
      Ofst_Out->Ofst3_H = param_aiwd.H_OFFSET3;
      Ofst_Out->Ofst4_H = param_aiwd.H_OFFSET4;
      Ofst_Out->Ofst5_H = param_aiwd.H_OFFSET5;
  }
}

/*
 * This function is for Y/S Offset calculation by User defined target
 */
void Calculate_Final_YS_Offset(int32_t Ofst_In, int32_t MaxOffset,
                                          int32_t *Ofst_Out) {
  if (Ofst_In > 0) {
    *Ofst_Out = (Ofst_In > MaxOffset) ? MaxOffset : Ofst_In;
  } else if (Ofst_In < 0) {
    *Ofst_Out = (abs(Ofst_In) > MaxOffset) ? (0 - MaxOffset): Ofst_In;
  } else {
    *Ofst_Out = 0;
  }
}

/*
 * This function is for S Offset calculation by User defined target
 */
void Calculate_S_Offset(int32_t Target, int32_t Source, int32_t enable,
                 int32_t MaxOfst, YHS_OFFSET *Offset, int32_t default1,
                       int32_t default2, int32_t default3) {
  if (Target) {
    if (enable & 0x02) {
        Offset->Ofst1_S = ((Target - Source) > 0) ? (Target - Source) : 0;
        if (enable & 0x04) {
          Offset->Ofst1_S =
            (Offset->Ofst1_S > MaxOfst) ? MaxOfst : Offset->Ofst1_S;
        }
        Offset->Ofst2_S = Offset->Ofst3_S = Offset->Ofst1_S;
    } else {
        Offset->Ofst1_S = Target - Source;
        if (enable & 0x04) {
          if (Offset->Ofst1_S > 0) {
            Offset->Ofst1_S =
              (Offset->Ofst1_S > MaxOfst) ? MaxOfst : Offset->Ofst1_S;
          }
          if (Offset->Ofst1_S < 0) {
            Offset->Ofst1_S =
              (abs(Offset->Ofst1_S) > MaxOfst) ?
              (0 - MaxOfst) : Offset->Ofst1_S;
          }
        }
        Offset->Ofst2_S = Offset->Ofst3_S = Offset->Ofst1_S;
    }
  } else {
    Offset->Ofst1_S  = default1;
    Offset->Ofst2_S  = default2;
    Offset->Ofst3_S  = default3;
  }
}

void Calculate_DBIndex_Diff(ISP_AICOLOR_PRV_INFO *temporal_info_prv,
  const AICOLOR_ISP_DB_INDEX& aicolor_db_index, uint32_t *diff) {
  AICOLOR_DB_INDEX db_idx_curr;
  AICOLOR_DB_INDEX db_idx_prv;

  db_idx_curr.db_index_ll = aicolor_db_index.INDEX_FWAICOLOR_LV_LO_CT_LO;
  db_idx_curr.db_index_lu = aicolor_db_index.INDEX_FWAICOLOR_LV_LO_CT_UP;
  db_idx_curr.db_index_ul = aicolor_db_index.INDEX_FWAICOLOR_LV_UP_CT_LO;
  db_idx_curr.db_index_uu = aicolor_db_index.INDEX_FWAICOLOR_LV_UP_CT_UP;

  db_idx_prv.db_index_ll = temporal_info_prv->w1_db_index.db_index_ll;
  db_idx_prv.db_index_lu = temporal_info_prv->w1_db_index.db_index_lu;
  db_idx_prv.db_index_ul = temporal_info_prv->w1_db_index.db_index_ul;
  db_idx_prv.db_index_uu = temporal_info_prv->w1_db_index.db_index_uu;

  *diff =
    (abs((db_idx_curr.db_index_ll / 10) - (db_idx_prv.db_index_ll / 10))+
     abs((db_idx_curr.db_index_lu / 10) - (db_idx_prv.db_index_lu / 10))+
     abs((db_idx_curr.db_index_ul / 10) - (db_idx_prv.db_index_ul / 10))+
     abs((db_idx_curr.db_index_uu / 10) - (db_idx_prv.db_index_uu / 10)))/4  +
    (abs((db_idx_curr.db_index_ll % 10) - (db_idx_prv.db_index_ll % 10))+
     abs((db_idx_curr.db_index_lu % 10) - (db_idx_prv.db_index_lu % 10))+
     abs((db_idx_curr.db_index_ul % 10) - (db_idx_prv.db_index_ul % 10))+
     abs((db_idx_curr.db_index_uu % 10) - (db_idx_prv.db_index_uu % 10)))/4;

AICOLOR_LOG_IF(AICOLORdebug, "[%s()] DBIdx (Prv)(%d/%d/%d/%d),"
                 " (Curr)(%d/%d/%d/%d), Diff(%d)\n", __FUNCTION__,
                 db_idx_prv.db_index_ll, db_idx_prv.db_index_lu,
                 db_idx_prv.db_index_ul, db_idx_prv.db_index_uu,
                 db_idx_curr.db_index_ll, db_idx_curr.db_index_lu,
                 db_idx_curr.db_index_ul, db_idx_curr.db_index_uu, *diff);
}

/*
 * This function is for Y/H/S Temporal Smooth Calculation
 */
void TemporalSmooth(int32_t target, int32_t source,
                               int32_t step,  int32_t* final) {
  int32_t diff = target - source;

  if (diff > 0) {
    *final = (abs(diff) >= step) ? (source + step) : (source + diff);
  } else if (diff < 0) {
    *final = (abs(diff) >= step) ? (source - step) : (source + diff);
  } else {
    *final = source;
  }
}

/*
 * This function do Input, Otput points Generating
 * Step 1. Generate param_aiwd"IN" from yhs.bound and param_aiwd
 * Step 2. Generate param_aiwd"OUT" form param_aiwd
 * Step 3. In Y, H, Clip "OUT" if "IN_SOURCE" is in the valid interval
 * Step 4. Generate aiwd"Input", "Otput" , "WgtLS", "WgtUS" from "IN_SOURCE"
 *         and "OUT"
 * Step 5. Generate aiwd"Slope" from "Input", "Otput"
 */
void In_Out_Generating_CSMCSO(WINDOW& aiwd, PARAM_AIWINDOW& param_aiwd,
                              const AICOLOR_YHS_BOUND& yhs_bound,
                              MIN_WGT* min_wgt) {
  // BIAS in DB is 128 based
  double H_bias_h = static_cast<double>(param_aiwd.H_RATIO) - 128;
  double Y_bias_h = static_cast<double>(param_aiwd.Y_RATIO) - 128;
  double S_bias_h = static_cast<double>(param_aiwd.S_RATIO) - 128;
  double H_bias_l = static_cast<double>(param_aiwd.H_RATIO_LO) - 128;
  double Y_bias_l = static_cast<double>(param_aiwd.Y_RATIO_LO) - 128;
  double S_bias_l = static_cast<double>(param_aiwd.S_RATIO_LO) - 128;

  int32_t S_OFFSET = 0;
  int32_t TEMP = 0;
  double wgt_norm[2] = {0.33, 0.33};  // weight between Input, Otput points

  // Hue Offset parameter
  int32_t MaxYOffset = 0, MaxHueOffset = 0, MaxSatOffset = 0;
  int32_t Final_Y_offset = 0, Final_S_offset = 0;
  H_OFFSET Final_H_offset = {};

  // Step 1. Generate param_aiwd"IN" from yhs_bound and param_aiwd
  param_aiwd.IN_H_LO = yhs_bound.H_LO;
  param_aiwd.IN_H_UP = (yhs_bound.H_UP > yhs_bound.H_LO) ?
    yhs_bound.H_UP : (yhs_bound.H_UP + 360);
  param_aiwd.IN_H_SOURCE = (yhs_bound.SRC_H > yhs_bound.H_LO) ?
    yhs_bound.SRC_H : (yhs_bound.SRC_H + 360);

  param_aiwd.IN_Y_LO = yhs_bound.Y_LO;
  param_aiwd.IN_Y_UP = yhs_bound.Y_UP;
  param_aiwd.IN_Y_SOURCE = yhs_bound.SRC_Y;

  param_aiwd.IN_S_LO = yhs_bound.S_LO;
  param_aiwd.IN_S_UP = yhs_bound.S_UP;
  param_aiwd.IN_S_SOURCE = yhs_bound.SRC_S;

  // Step 2. Generate param_aiwd"OUT" form param_aiwd
  param_aiwd.OUT_H_LO =
    (((param_aiwd.IN_H_SOURCE + param_aiwd.H_OFFSET3) <
    (param_aiwd.IN_H_LO - H_bias_l)) ?
    (param_aiwd.IN_H_SOURCE + param_aiwd.H_OFFSET3) :
    (param_aiwd.IN_H_LO - H_bias_l));
  param_aiwd.OUT_H_UP =
    (((param_aiwd.IN_H_SOURCE + param_aiwd.H_OFFSET3) >
    (param_aiwd.IN_H_UP + H_bias_h)) ?
    (param_aiwd.IN_H_SOURCE + param_aiwd.H_OFFSET3) :
    (param_aiwd.IN_H_UP + H_bias_h));
  param_aiwd.OUT_H_TARGET = CLIP((param_aiwd.IN_H_SOURCE + param_aiwd.H_OFFSET3)
        , param_aiwd.OUT_H_LO, param_aiwd.OUT_H_UP);

  param_aiwd.OUT_Y_LO =
    (((yhs_bound.SRC_Y + param_aiwd.Y_OFFSET) <
    (param_aiwd.IN_Y_LO - Y_bias_l)) ?
    (yhs_bound.SRC_Y + param_aiwd.Y_OFFSET) :
    (param_aiwd.IN_Y_LO - Y_bias_l));
  param_aiwd.OUT_Y_UP =
    (((yhs_bound.SRC_Y + param_aiwd.Y_OFFSET) >
    (param_aiwd.IN_Y_UP + Y_bias_h)) ?
    (yhs_bound.SRC_Y + param_aiwd.Y_OFFSET) :
    (param_aiwd.IN_Y_UP + Y_bias_h));
  param_aiwd.OUT_Y_LO = CLIP(param_aiwd.OUT_Y_LO, 0, 255);
  param_aiwd.OUT_Y_UP = CLIP(param_aiwd.OUT_Y_UP, 0, 255);
  param_aiwd.OUT_Y_TARGET = CLIP((yhs_bound.SRC_Y + param_aiwd.Y_OFFSET)
        , param_aiwd.OUT_Y_LO, param_aiwd.OUT_Y_UP);

  // Calcuate S offset
  // a. when SRC_S <= TH1, use interpolation with 0 and OFFSET1
  // b. when TH1 < SRC_S <= TH2, use interpolation with OFFSET1 and OFFSET2
  // c. when TH2 < SRC_S <= TH3, use interpolation with OFFSET2 and OFFSET3
  if (param_aiwd.IN_S_SOURCE <= param_aiwd.S_TH1) {
    // Low Saturation Protection
    // avoid devide by 0
    if (param_aiwd.S_TH1 == 0) {
      S_OFFSET = (param_aiwd.S_OFFSET1 + 1) / 2;
    } else {
      S_OFFSET = yhs_bound.SRC_S * param_aiwd.S_OFFSET1 / param_aiwd.S_TH1;
    }
  } else if (param_aiwd.IN_S_SOURCE > param_aiwd.S_TH1 &&
             param_aiwd.IN_S_SOURCE <= param_aiwd.S_TH2) {
    // avoid devide by 0
    if (param_aiwd.S_TH2 == param_aiwd.S_TH1) {
      S_OFFSET = (param_aiwd.S_OFFSET2 + param_aiwd.S_OFFSET1 + 1) / 2;
    } else {
      S_OFFSET = param_aiwd.S_OFFSET1 +
                 (yhs_bound.SRC_S - param_aiwd.S_TH1) *
                 (param_aiwd.S_OFFSET2 - param_aiwd.S_OFFSET1) /
                 (param_aiwd.S_TH2 - param_aiwd.S_TH1);
    }
  } else {
    // 128 is the ceil of saturation
    if (param_aiwd.S_TH2 == 128) {
      S_OFFSET = (param_aiwd.S_OFFSET3 + param_aiwd.S_OFFSET2 + 1) / 2;
    } else {
      S_OFFSET = param_aiwd.S_OFFSET2 +
                 (yhs_bound.SRC_S - param_aiwd.S_TH2) *
                 (param_aiwd.S_OFFSET3 - param_aiwd.S_OFFSET2) /
                 (128 - param_aiwd.S_TH2);
      }
  }

  param_aiwd.OUT_S_LO =
  (((yhs_bound.SRC_S + S_OFFSET) < (param_aiwd.IN_S_LO - S_bias_l))?
    (yhs_bound.SRC_S + S_OFFSET) : (param_aiwd.IN_S_LO - S_bias_l));
  param_aiwd.OUT_S_UP =
  (((yhs_bound.SRC_S + S_OFFSET) > (param_aiwd.IN_S_UP + S_bias_h))?
    (yhs_bound.SRC_S + S_OFFSET) : (param_aiwd.IN_S_UP + S_bias_h));
  param_aiwd.OUT_S_LO = CLIP(param_aiwd.OUT_S_LO, 0, 128);
  param_aiwd.OUT_S_UP = CLIP(param_aiwd.OUT_S_UP, 0, 128);
  param_aiwd.OUT_S_TARGET = CLIP((param_aiwd.IN_S_SOURCE + S_OFFSET),
      param_aiwd.OUT_S_LO, param_aiwd.OUT_S_UP);

  // deal with Hue crossing 0 degree
  param_aiwd.IN_H_LO = CORRECTDEGREE(param_aiwd.IN_H_LO, 360);
  param_aiwd.IN_H_UP = CORRECTDEGREE(param_aiwd.IN_H_UP, 360);
  param_aiwd.IN_H_SOURCE = CORRECTDEGREE(param_aiwd.IN_H_SOURCE, 360);
  param_aiwd.OUT_H_LO = CORRECTDEGREE(param_aiwd.OUT_H_LO, 360);
  param_aiwd.OUT_H_UP = CORRECTDEGREE(param_aiwd.OUT_H_UP, 360);
  param_aiwd.OUT_H_TARGET = CORRECTDEGREE(param_aiwd.OUT_H_TARGET, 360);

  // Step 3. In H, Y, Clip "OUT" if "IN_SOURCE" is in the valid interval
  // Set SRC_valid to false if SRC out of valid interval
  if (param_aiwd.H_VALID_LO > param_aiwd.H_VALID_UP) {  // With cross 0 degree
    // Judge whether the H source point is within the valid range
    if (OB(param_aiwd.IN_H_SOURCE, param_aiwd.H_VALID_UP,
      param_aiwd.H_VALID_LO)) {
      param_aiwd.SRC_valid = true;
      // Clip H LO, UP
      param_aiwd.OUT_H_LO = OB(param_aiwd.OUT_H_LO, param_aiwd.H_VALID_UP,
        param_aiwd.H_VALID_LO) ? param_aiwd.OUT_H_LO : param_aiwd.H_VALID_LO;
      param_aiwd.OUT_H_UP = OB(param_aiwd.OUT_H_UP, param_aiwd.H_VALID_UP,
        param_aiwd.H_VALID_LO) ? param_aiwd.OUT_H_UP : param_aiwd.H_VALID_UP;
      // Clip H offset
      if (param_aiwd.H_OFFSET3 > 0) {
          param_aiwd.OUT_H_TARGET = OB(param_aiwd.OUT_H_TARGET,
            param_aiwd.H_VALID_UP, param_aiwd.H_VALID_LO) ?
            param_aiwd.OUT_H_TARGET : param_aiwd.H_VALID_UP;
      } else {
          param_aiwd.OUT_H_TARGET = OB(param_aiwd.OUT_H_TARGET,
            param_aiwd.H_VALID_UP, param_aiwd.H_VALID_LO) ?
            param_aiwd.OUT_H_TARGET : param_aiwd.H_VALID_LO;
      }
    } else {
      param_aiwd.SRC_valid = false;
      if (param_aiwd.IN_H_SOURCE <= param_aiwd.H_VALID_LO) {
        param_aiwd.IN_H_SOURCE = param_aiwd.H_VALID_LO + 1;
      }
      if (param_aiwd.IN_H_SOURCE >= param_aiwd.H_VALID_UP) {
        param_aiwd.IN_H_SOURCE = param_aiwd.H_VALID_UP - 1;
      }
    }
  } else {  // Without cross 0 degree
    // Judge whether the H source point is within the valid range
    if (!OB(param_aiwd.IN_H_SOURCE, param_aiwd.H_VALID_LO,
      param_aiwd.H_VALID_UP)) {
      param_aiwd.SRC_valid = true;
      // Clip H LO, UP
      param_aiwd.OUT_H_LO = OB(param_aiwd.OUT_H_LO, param_aiwd.H_VALID_LO,
        param_aiwd.H_VALID_UP) ? param_aiwd.H_VALID_LO : param_aiwd.OUT_H_LO;
      param_aiwd.OUT_H_UP = OB(param_aiwd.OUT_H_UP, param_aiwd.H_VALID_LO,
        param_aiwd.H_VALID_UP) ? param_aiwd.H_VALID_UP : param_aiwd.OUT_H_UP;
      // Clip H offset
      if (param_aiwd.H_OFFSET3 > 0) {
          param_aiwd.OUT_H_TARGET = OB(param_aiwd.OUT_H_TARGET,
            param_aiwd.H_VALID_LO, param_aiwd.H_VALID_UP) ?
            param_aiwd.H_VALID_UP : param_aiwd.OUT_H_TARGET;
      } else {
          param_aiwd.OUT_H_TARGET = OB(param_aiwd.OUT_H_TARGET,
            param_aiwd.H_VALID_LO, param_aiwd.H_VALID_UP) ?
            param_aiwd.H_VALID_LO : param_aiwd.OUT_H_TARGET;
      }
    } else {
      param_aiwd.SRC_valid = false;
      if (param_aiwd.IN_H_SOURCE <= param_aiwd.H_VALID_LO) {
        param_aiwd.IN_H_SOURCE = param_aiwd.H_VALID_LO + 1;
      }
      if (param_aiwd.IN_H_SOURCE >= param_aiwd.H_VALID_UP) {
        param_aiwd.IN_H_SOURCE = param_aiwd.H_VALID_UP - 1;
      }
    }
  }
  // Handle H Constraint Distance(At least how far from the SOURCE)
    if (param_aiwd.SRC_valid == true &&
      param_aiwd.OUT_H_LO > param_aiwd.OUT_H_UP) {  // With cross 0 degree
      TEMP = CORRECTDEGREE((param_aiwd.IN_H_SOURCE -
        param_aiwd.H_CONSTRAINT_DIST), 360);
      param_aiwd.OUT_H_LO = OB(TEMP, param_aiwd.OUT_H_UP,
        param_aiwd.OUT_H_LO) ? param_aiwd.OUT_H_LO : TEMP;
      TEMP = CORRECTDEGREE((param_aiwd.IN_H_SOURCE +
        param_aiwd.H_CONSTRAINT_DIST), 360);
      param_aiwd.OUT_H_UP = OB(TEMP, param_aiwd.OUT_H_UP,
        param_aiwd.OUT_H_LO) ? param_aiwd.OUT_H_UP : TEMP;
    } else if (param_aiwd.SRC_valid == true) {  // Without cross 0 degree
      TEMP = CORRECTDEGREE((param_aiwd.IN_H_SOURCE -
        param_aiwd.H_CONSTRAINT_DIST), 360);
      param_aiwd.OUT_H_LO = OB(TEMP, param_aiwd.OUT_H_LO,
        param_aiwd.OUT_H_UP) ? TEMP : param_aiwd.OUT_H_LO;
      TEMP = CORRECTDEGREE((param_aiwd.IN_H_SOURCE +
        param_aiwd.H_CONSTRAINT_DIST), 360);
      param_aiwd.OUT_H_UP = OB(TEMP, param_aiwd.OUT_H_LO,
        param_aiwd.OUT_H_UP) ? TEMP : param_aiwd.OUT_H_UP;
    }

  // Judge whether the Y source point is within the valid range
  if (OB(param_aiwd.IN_Y_SOURCE, param_aiwd.Y_VALID_LO,
      param_aiwd.Y_VALID_UP)) {
    param_aiwd.SRC_valid = false;
  } else {
    param_aiwd.SRC_valid = true & param_aiwd.SRC_valid;
    param_aiwd.OUT_Y_LO = CLIP(param_aiwd.OUT_Y_LO,
        param_aiwd.Y_VALID_LO, param_aiwd.Y_VALID_UP);
    param_aiwd.OUT_Y_UP = CLIP(param_aiwd.OUT_Y_UP,
        param_aiwd.Y_VALID_LO, param_aiwd.Y_VALID_UP);
    param_aiwd.OUT_Y_TARGET = CLIP((yhs_bound.SRC_Y +
        param_aiwd.Y_OFFSET), param_aiwd.OUT_Y_LO,
        param_aiwd.OUT_Y_UP);
    // Handle Y Constraint Distance(At least how far from the SOURCE)
    param_aiwd.OUT_Y_LO = CLIP((param_aiwd.IN_Y_SOURCE -
      param_aiwd.Y_CONSTRAINT_DIST), 0, param_aiwd.OUT_Y_LO);
    param_aiwd.OUT_Y_UP = CLIP((param_aiwd.IN_Y_SOURCE +
      param_aiwd.Y_CONSTRAINT_DIST), param_aiwd.OUT_Y_UP, 255);
  }

  // deal with Hue crossing 0 degree
  if (param_aiwd.OUT_H_LO > param_aiwd.OUT_H_TARGET)
    param_aiwd.OUT_H_TARGET += 360;
  if (param_aiwd.OUT_H_LO > param_aiwd.OUT_H_UP)
    param_aiwd.OUT_H_UP += 360;
  if (param_aiwd.IN_H_LO > param_aiwd.IN_H_SOURCE)
    param_aiwd.IN_H_SOURCE += 360;

  // Refine Hue Offset
  //     1. For Auto Target Alignment mode
  //     2. For Error handling when offset 1/2/4/5 is 0
  //     3. For Manul Offset
  if ((param_aiwd.POS_L == 0) && (param_aiwd.POS_H == 0) &&
       (param_aiwd.NEG_L == 0) && (param_aiwd.NEG_H == 0)) {
    MaxHueOffset = MIN((param_aiwd.IN_H_SOURCE - param_aiwd.OUT_H_LO),
        (param_aiwd.OUT_H_UP - param_aiwd.IN_H_SOURCE));
  } else {
    MaxHueOffset = (MIN((param_aiwd.IN_H_SOURCE - param_aiwd.OUT_H_LO),
        (param_aiwd.OUT_H_UP - param_aiwd.IN_H_SOURCE)) + 1) >> 1;
  }
  Calculate_Final_H_Offset(
      param_aiwd, MaxHueOffset, &Final_H_offset);
  param_aiwd.OUT_H_TARGET = param_aiwd.IN_H_SOURCE +
      Final_H_offset.Ofst3_H;

  // Refine Y Offset by MaxYOffset
    MaxYOffset = MIN((param_aiwd.IN_Y_SOURCE - param_aiwd.OUT_Y_LO),
      (param_aiwd.OUT_Y_UP - param_aiwd.IN_Y_SOURCE));
    Calculate_Final_YS_Offset(param_aiwd.Y_OFFSET, MaxYOffset,
      &Final_Y_offset);
    param_aiwd.OUT_Y_TARGET = param_aiwd.IN_Y_SOURCE + Final_Y_offset;

  // Refine Saturation Offset by MaxSatOffset
    MaxSatOffset = MIN((param_aiwd.IN_S_SOURCE - param_aiwd.OUT_S_LO),
        (param_aiwd.OUT_S_UP - param_aiwd.IN_S_SOURCE));
    Calculate_Final_YS_Offset(S_OFFSET, MaxSatOffset,
      &Final_S_offset);
    param_aiwd.OUT_S_TARGET = param_aiwd.IN_S_SOURCE + Final_S_offset;

  AICOLOR_LOG_IF(AICOLORdebug,
    "[%s()] Y/H/S Align Target = %d/%d/%d, "
    "Hue Reduce Strength = %d/%d/%d/%d\n",
    __FUNCTION__, param_aiwd.Y_TARGET,
    param_aiwd.H_TARGET, param_aiwd.S_TARGET, param_aiwd.POS_L,
    param_aiwd.POS_H, param_aiwd.NEG_L, param_aiwd.NEG_H);

  // Step 4. Generate aiwd"Input", "Otput" , "WgtLS", "WgtUS" from "IN_SOURCE"
  //         and "OUT"
  // H
  // +180 and +0.5 are for rounding
  aiwd.H.Input[0] = (param_aiwd.OUT_H_LO * 1024 + 180) / 360;
  aiwd.H.Input[6] = (param_aiwd.OUT_H_UP * 1024 + 180) / 360;
  aiwd.H.Input[3] = (param_aiwd.IN_H_SOURCE * 1024 + 180) / 360;
  aiwd.H.Input[1] = aiwd.H.Input[0] + (int32_t)((aiwd.H.Input[3] -
      aiwd.H.Input[0]) * wgt_norm[0] + 0.5);
  aiwd.H.Input[2] = aiwd.H.Input[0] + (int32_t)((aiwd.H.Input[3] -
      aiwd.H.Input[0]) * (wgt_norm[0] + wgt_norm[1]) + 0.5);
  aiwd.H.Input[4] = aiwd.H.Input[6] - (int32_t)((aiwd.H.Input[6] -
      aiwd.H.Input[3]) * (wgt_norm[0] + wgt_norm[1]) + 0.5);
  aiwd.H.Input[5] = aiwd.H.Input[6] - (int32_t)((aiwd.H.Input[6] -
      aiwd.H.Input[3]) * wgt_norm[0] + 0.5);

  aiwd.H.Otput[0] = aiwd.H.Input[0];
  aiwd.H.Otput[6] = aiwd.H.Input[6];
  aiwd.H.Otput[3] = (param_aiwd.OUT_H_TARGET * 1024 + 180) / 360;
  aiwd.H.Otput[1] = aiwd.H.Input[1] +
    ((Final_H_offset.Ofst1_H * 1024 + 180) / 360);
  aiwd.H.Otput[2] = aiwd.H.Input[2] +
    ((Final_H_offset.Ofst2_H * 1024 + 180) / 360);
  aiwd.H.Otput[4] = aiwd.H.Input[4] +
    ((Final_H_offset.Ofst4_H * 1024 + 180) / 360);
  aiwd.H.Otput[5] = aiwd.H.Input[5] +
    ((Final_H_offset.Ofst5_H * 1024 + 180) / 360);

  // H scale wgt is 8192 / 8
  if (min_wgt->MinWgt_H_En) {
    if ((aiwd.H.Input[3] - aiwd.H.Input[0]) <= 1) {
      aiwd.H.WgtLS = 1023;  // to avoid divide zero & overflow
    } else {
      if (min_wgt->MinWgt_Adv_En) {
          aiwd.H.WgtLS = 1024 / ((aiwd.H.Input[3] - aiwd.H.Input[0]) -
                                (((aiwd.H.Input[3] - aiwd.H.Input[0]) *
                                min_wgt->H_neg_ratio) >> 8));
          AICOLOR_LOG_IF(AICOLORdebug, "[%s()] min_wgt->H_neg_ratio = %d, "
                                       "aiwd.H.Input[3][0] = (%d/%d)\n",
          __FUNCTION__, min_wgt->H_neg_ratio, aiwd.H.Input[3], aiwd.H.Input[0]);
      } else {
          aiwd.H.WgtLS = 1024 / (aiwd.H.Input[3] - aiwd.H.Input[0]);
      }
    }
    if ((aiwd.H.Input[6] - aiwd.H.Input[3]) <= 1) {
      aiwd.H.WgtUS = 1023;  // to avoid divide zero & overflow
    } else {
      if (min_wgt->MinWgt_Adv_En) {
          aiwd.H.WgtUS = 1024 / ((aiwd.H.Input[6] - aiwd.H.Input[3]) -
                                (((aiwd.H.Input[6] - aiwd.H.Input[3]) *
                                min_wgt->H_pos_ratio) >> 8));
          AICOLOR_LOG_IF(AICOLORdebug, "[%s()] min_wgt->H_pos_ratio = %d, "
                                       "aiwd.H.Input[6][3] = (%d/%d)\n",
          __FUNCTION__, min_wgt->H_pos_ratio, aiwd.H.Input[6], aiwd.H.Input[3]);
      } else {
          aiwd.H.WgtUS = 1024 / (aiwd.H.Input[6] - aiwd.H.Input[3]);
      }
    }
  } else {
    aiwd.H.WgtLS = aiwd.H.WgtUS = 1023;
  }

  // Y
  aiwd.Y.Input[0] = param_aiwd.OUT_Y_LO << 2;
  aiwd.Y.Input[6] = param_aiwd.OUT_Y_UP << 2;
  aiwd.Y.Input[3] = param_aiwd.IN_Y_SOURCE << 2;
  aiwd.Y.Input[1] = aiwd.Y.Input[0] + (int32_t)((aiwd.Y.Input[3] -
      aiwd.Y.Input[0]) * wgt_norm[0] + 0.5);
  aiwd.Y.Input[2] = aiwd.Y.Input[0] + (int32_t)((aiwd.Y.Input[3] -
      aiwd.Y.Input[0]) * (wgt_norm[0] + wgt_norm[1]) + 0.5);
  aiwd.Y.Input[4] = aiwd.Y.Input[6] - (int32_t)((aiwd.Y.Input[6] -
      aiwd.Y.Input[3]) * (wgt_norm[0] + wgt_norm[1]) + 0.5);
  aiwd.Y.Input[5] = aiwd.Y.Input[6] - (int32_t)((aiwd.Y.Input[6] -
      aiwd.Y.Input[3]) * wgt_norm[0] + 0.5);

  aiwd.Y.Otput[0] = aiwd.Y.Input[0];
  aiwd.Y.Otput[6] = aiwd.Y.Input[6];
  aiwd.Y.Otput[3] = param_aiwd.OUT_Y_TARGET << 2;
  aiwd.Y.Otput[1] = aiwd.Y.Otput[0] + (int32_t)((aiwd.Y.Otput[3] -
      aiwd.Y.Otput[0]) * wgt_norm[0] + 0.5);
  aiwd.Y.Otput[2] = aiwd.Y.Otput[0] + (int32_t)((aiwd.Y.Otput[3] -
      aiwd.Y.Otput[0]) * (wgt_norm[0] + wgt_norm[1]) + 0.5);
  aiwd.Y.Otput[4] = aiwd.Y.Otput[6] - (int32_t)((aiwd.Y.Otput[6] -
      aiwd.Y.Otput[3]) * (wgt_norm[0] + wgt_norm[1]) + 0.5);
  aiwd.Y.Otput[5] = aiwd.Y.Otput[6] - (int32_t)((aiwd.Y.Otput[6] -
      aiwd.Y.Otput[3]) * wgt_norm[0] + 0.5);
  // Y scale wgt is 8192
  if (min_wgt->MinWgt_Y_En) {
    if ((aiwd.Y.Input[3] - aiwd.Y.Input[0]) <= 8) {
      aiwd.Y.WgtLS = 1023;  // to avoid divide zero & overflow
    } else {
      if (min_wgt->MinWgt_Adv_En) {
          aiwd.Y.WgtLS = 8192 / ((aiwd.Y.Input[3] - aiwd.Y.Input[0]) -
                                (((aiwd.Y.Input[3] - aiwd.Y.Input[0]) *
                                min_wgt->Y_neg_ratio) >> 8));
          AICOLOR_LOG_IF(AICOLORdebug, "[%s()] min_wgt->Y_neg_ratio = %d, "
                                       "aiwd.Y.Input[3][0] = (%d/%d)\n",
          __FUNCTION__, min_wgt->Y_neg_ratio, aiwd.Y.Input[3], aiwd.Y.Input[0]);
      } else {
          aiwd.Y.WgtLS = 8192 / (aiwd.Y.Input[3] - aiwd.Y.Input[0]);
      }
    }
    if ((aiwd.Y.Input[6] - aiwd.Y.Input[3]) <= 8) {
      aiwd.Y.WgtUS = 1023;  // to avoid divide zero & overflow
    } else {
      if (min_wgt->MinWgt_Adv_En) {
          aiwd.Y.WgtUS = 8192 / ((aiwd.Y.Input[6] - aiwd.Y.Input[3]) -
                                (((aiwd.Y.Input[6] - aiwd.Y.Input[3]) *
                                min_wgt->Y_pos_ratio) >> 8));
          AICOLOR_LOG_IF(AICOLORdebug, "[%s()]  min_wgt->Y_pos_ratio = %d, "
                                       "aiwd.Y.Input[6][3] = (%d/%d)\n",
          __FUNCTION__, min_wgt->Y_pos_ratio, aiwd.Y.Input[6], aiwd.Y.Input[3]);
      } else {
          aiwd.Y.WgtUS = 8192 / (aiwd.Y.Input[6] - aiwd.Y.Input[3]);
      }
    }
  } else {
    aiwd.Y.WgtLS = aiwd.Y.WgtUS = 1023;
  }

  // S
  // Shift 3 bit for point interpolation
  aiwd.S.Input[0] = param_aiwd.OUT_S_LO << 3;
  aiwd.S.Input[6] = param_aiwd.OUT_S_UP << 3;
  aiwd.S.Input[3] = param_aiwd.IN_S_SOURCE << 3;
  aiwd.S.Input[1] = aiwd.S.Input[0] + (int32_t)((aiwd.S.Input[3] -
      aiwd.S.Input[0]) * wgt_norm[0] + 0.5);
  aiwd.S.Input[2] = aiwd.S.Input[0] + (int32_t)((aiwd.S.Input[3] -
      aiwd.S.Input[0]) * (wgt_norm[0] + wgt_norm[1]) + 0.5);
  aiwd.S.Input[4] = aiwd.S.Input[6] - (int32_t)((aiwd.S.Input[6] -
      aiwd.S.Input[3]) * (wgt_norm[0] + wgt_norm[1]) + 0.5);
  aiwd.S.Input[5] = aiwd.S.Input[6] - (int32_t)((aiwd.S.Input[6] -
      aiwd.S.Input[3]) * wgt_norm[0] + 0.5);

  aiwd.S.Otput[0] = aiwd.S.Input[0];
  aiwd.S.Otput[6] = aiwd.S.Input[6];
  aiwd.S.Otput[3] = param_aiwd.OUT_S_TARGET << 3;
  aiwd.S.Otput[1] = aiwd.S.Otput[0] + (int32_t)((aiwd.S.Otput[3] -
      aiwd.S.Otput[0]) * wgt_norm[0] + 0.5);
  aiwd.S.Otput[2] = aiwd.S.Otput[0] + (int32_t)((aiwd.S.Otput[3] -
      aiwd.S.Otput[0]) * (wgt_norm[0] + wgt_norm[1]) + 0.5);
  aiwd.S.Otput[4] = aiwd.S.Otput[6] - (int32_t)((aiwd.S.Otput[6] -
      aiwd.S.Otput[3]) * (wgt_norm[0] + wgt_norm[1]) + 0.5);
  aiwd.S.Otput[5] = aiwd.S.Otput[6] - (int32_t)((aiwd.S.Otput[6] -
      aiwd.S.Otput[3]) * wgt_norm[0] + 0.5);
  // S scale wgt is 8192 * 8 / 4
  if (min_wgt->MinWgt_S_En) {
    if ((aiwd.S.Input[3] - aiwd.S.Input[0]) <= 16) {
      aiwd.S.WgtLS = 1023;  // to avoid divide zero & overflow
    } else {
      if (min_wgt->MinWgt_Adv_En) {
          aiwd.S.WgtLS = 16384 / ((aiwd.S.Input[3] - aiwd.S.Input[0]) -
                                (((aiwd.S.Input[3] - aiwd.S.Input[0]) *
                                min_wgt->S_neg_ratio) >> 8));
          AICOLOR_LOG_IF(AICOLORdebug, "[%s()] min_wgt->S_neg_ratio = %d, "
                                       "aiwd.S.Input[3][0] = (%d/%d)\n",
          __FUNCTION__, min_wgt->S_neg_ratio, aiwd.S.Input[3], aiwd.S.Input[0]);
      } else {
          aiwd.S.WgtLS = 16384 / (aiwd.S.Input[3] - aiwd.S.Input[0]);
      }
    }
    if ((aiwd.S.Input[6] - aiwd.S.Input[3]) <= 16) {
      aiwd.S.WgtUS = 1023;  // to avoid divide zero & overflow
    } else {
      if (min_wgt->MinWgt_Adv_En) {
          aiwd.S.WgtUS = 16384 / ((aiwd.S.Input[6] - aiwd.S.Input[3]) -
                                (((aiwd.S.Input[6] - aiwd.S.Input[3]) *
                                min_wgt->S_pos_ratio) >> 8));
          AICOLOR_LOG_IF(AICOLORdebug, "[%s()] min_wgt->S_pos_ratio = %d, "
                                       "aiwd.S.Input[6][3] = (%d/%d)\n",
          __FUNCTION__, min_wgt->S_pos_ratio, aiwd.S.Input[6], aiwd.S.Input[3]);
      } else {
          aiwd.S.WgtUS = 16384 / (aiwd.S.Input[6] - aiwd.S.Input[3]);
      }
    }
  } else {
    aiwd.S.WgtLS = aiwd.S.WgtUS = 1023;
  }

  // Step 5. Generate aiwd"Slope" from "Input", "Otput"
  // Slope[i] = (Otput[i+1] - Otput[i])*128/(Input[i+1] - Input[i])
  // -------------------------------------------------------------------------------------------------------
  for (int i = 0; i < 6; i++) {
    if (aiwd.H.Input[i + 1] == aiwd.H.Input[i]) {
      aiwd.H.Slope[i] = 128;  // to avoid divide zero
    } else if (aiwd.H.Otput[i + 1] == aiwd.H.Otput[i]) {
      aiwd.H.Slope[i] = 0;
    } else {  // ((aiwd.H.Input[i+1] - aiwd.H.Input[i])>>1) for rounding
      aiwd.H.Slope[i] = ((
                      (aiwd.H.Otput[i + 1] - aiwd.H.Otput[i]) << 7) +
                      ((aiwd.H.Input[i + 1] - aiwd.H.Input[i]) >> 1)) /
                      (aiwd.H.Input[i + 1] - aiwd.H.Input[i]);
    }
    if (aiwd.Y.Input[i + 1] == aiwd.Y.Input[i]) {
      aiwd.Y.Slope[i] = 128;  // to avoid divide zero
    } else if (aiwd.Y.Otput[i + 1] == aiwd.Y.Otput[i]) {
      aiwd.Y.Slope[i] = 0;
    } else {  // ((aiwd.Y.Input[i+1] - aiwd.Y.Input[i])>>1) for rounding
      aiwd.Y.Slope[i] = ((
                      (aiwd.Y.Otput[i + 1] - aiwd.Y.Otput[i]) << 7) +
                      ((aiwd.Y.Input[i + 1] - aiwd.Y.Input[i]) >> 1)) /
                      (aiwd.Y.Input[i + 1] - aiwd.Y.Input[i]);
    }
    if (aiwd.S.Input[i + 1] == aiwd.S.Input[i]) {
      aiwd.S.Slope[i] = 128;  // to avoid divide zero
    } else if (aiwd.S.Otput[i + 1] == aiwd.S.Otput[i]) {
      aiwd.S.Slope[i] = 0;
    } else {  // ((aiwd.S.Input[i+1] - aiwd.S.Input[i])>>1) for rounding
      aiwd.S.Slope[i] = ((
                      (aiwd.S.Otput[i + 1] - aiwd.S.Otput[i]) << 7) +
                      ((aiwd.S.Input[i + 1] - aiwd.S.Input[i]) >> 1)) /
                      (aiwd.S.Input[i + 1] - aiwd.S.Input[i]);
    }
    aiwd.H.Slope[i] = CLIP(aiwd.H.Slope[i], 0, 255);  // clip 0~255
    aiwd.Y.Slope[i] = CLIP(aiwd.Y.Slope[i], 0, 255);  // clip 0~255
    aiwd.S.Slope[i] = CLIP(aiwd.S.Slope[i], 0, 255);  // clip 0~255
  }

  // Shift 3 bit for CSMC HW
  for (int i = 0; i < 7; i++) {
    aiwd.S.Input[i] = aiwd.S.Input[i] >> 3;
    aiwd.S.Otput[i] = aiwd.S.Otput[i] >> 3;
  }

  // deal with Hue crossing 0
  param_aiwd.IN_H_SOURCE = CORRECTDEGREE(param_aiwd.IN_H_SOURCE, 360);
  param_aiwd.OUT_H_UP = CORRECTDEGREE(param_aiwd.OUT_H_UP, 360);
  param_aiwd.OUT_H_TARGET = CORRECTDEGREE(param_aiwd.OUT_H_TARGET, 360);

  // Wgt Slpoe CLIP
  aiwd.Y.WgtLS = CLIP(aiwd.Y.WgtLS , 0, 1023);  // clip 0~1023
  aiwd.Y.WgtUS = CLIP(aiwd.Y.WgtUS , 0, 1023);  // clip 0~1023
  aiwd.H.WgtLS = CLIP(aiwd.H.WgtLS , 0, 1023);  // clip 0~1023
  aiwd.H.WgtUS = CLIP(aiwd.H.WgtUS , 0, 1023);  // clip 0~1023
  aiwd.S.WgtLS = CLIP(aiwd.S.WgtLS , 0, 1023);  // clip 0~1023
  aiwd.S.WgtUS = CLIP(aiwd.S.WgtUS , 0, 1023);  // clip 0~1023

  // print the IN/OUT result log
  AICOLOR_LOG_IF(AICOLORdebug, "[%s()] "
                 "H_bias_h = %.2f, Y_bias_h = %.2f, S_bias_h = %.2f, "
                 "H_bias_l = %.2f, Y_bias_l = %.2f, S_bias_l = %.2f, "
                 "H_OFFSET = (%d/%d/%d/%d/%d), "
                 "H_OFFSET_FINAL = (%d/%d/%d/%d/%d), Y_OFFSET = %d, "
                 "Y_OFFSET_FINAL = %d, "
                 "S_OFFSET1 = %d, S_OFFSET2 = %d, S_OFFSET3 = %d, "
                 "S_OFFSET_FINAL = %d\n"
                 "H_VALID_UP = %d, H_VALID_LO = %d, Y_VALID_UP = %d, "
                 " Y_VALID_LO = %d, S_TH1 = %d, S_TH2 = %d\n"
                 "IN_H_LO = %d, IN_H_UP = %d, IN_H_SOURCE = %d\n"
                 "IN_Y_LO = %d, IN_Y_UP = %d, IN_Y_SOURCE = %d\n"
                 "IN_S_LO = %d, IN_S_UP = %d, IN_S_SOURCE = %d\n"
                 "OUT_H_LO = %d, OUT_H_UP = %d, OUT_H_TARGET = %d\n"
                 "OUT_Y_LO = %d, OUT_Y_UP = %d, OUT_Y_TARGET = %d\n"
                 "OUT_S_LO = %d, OUT_S_UP = %d, OUT_S_TARGET = %d\n",
                 __FUNCTION__, H_bias_h, Y_bias_h, S_bias_h,
                 H_bias_l, Y_bias_l, S_bias_l, param_aiwd.H_OFFSET1,
                 param_aiwd.H_OFFSET2, param_aiwd.H_OFFSET3,
                 param_aiwd.H_OFFSET4, param_aiwd.H_OFFSET5,
                 Final_H_offset.Ofst1_H,
                 Final_H_offset.Ofst2_H, Final_H_offset.Ofst3_H,
                 Final_H_offset.Ofst4_H, Final_H_offset.Ofst5_H,
                 param_aiwd.Y_OFFSET, Final_Y_offset,
                 param_aiwd.S_OFFSET1, param_aiwd.S_OFFSET2,
                 param_aiwd.S_OFFSET3, Final_S_offset,
                 param_aiwd.H_VALID_UP, param_aiwd.H_VALID_LO,
                 param_aiwd.Y_VALID_UP, param_aiwd.Y_VALID_LO,
                 param_aiwd.S_TH1, param_aiwd.S_TH2,
                 param_aiwd.IN_H_LO, param_aiwd.IN_H_UP,
                 param_aiwd.IN_H_SOURCE,
                 param_aiwd.IN_Y_LO, param_aiwd.IN_Y_UP,
                 param_aiwd.IN_Y_SOURCE,
                 param_aiwd.IN_S_LO, param_aiwd.IN_S_UP,
                 param_aiwd.IN_S_SOURCE,
                 param_aiwd.OUT_H_LO, param_aiwd.OUT_H_UP,
                 param_aiwd.OUT_H_TARGET,
                 param_aiwd.OUT_Y_LO, param_aiwd.OUT_Y_UP,
                 param_aiwd.OUT_Y_TARGET,
                 param_aiwd.OUT_S_LO, param_aiwd.OUT_S_UP,
                 param_aiwd.OUT_S_TARGET);
}

void YHSOffset_Stability(VAICOLOR_TGT_OFST_INFO *tgt_ofst_prv,
            PARAM_AIWINDOW* Param_AIW1, const int32_t step, const int32_t thr,
     int32_t tgt_en_y, int32_t tgt_en_h, int32_t tgt_en_s) {
  int32_t *count = &tgt_ofst_prv->frame_count_tgt;

  int32_t curr_y_tgt, curr_h_tgt, curr_s_tgt, curr_y_ofst, curr_h_ofst1,
          curr_h_ofst2, curr_h_ofst3, curr_h_ofst4, curr_h_ofst5,
          curr_s_ofst1, curr_s_ofst2, curr_s_ofst3;
  int32_t prv_y_tgt, prv_h_tgt, prv_s_tgt, prv_y_ofst, prv_h_ofst1,
          prv_h_ofst2, prv_h_ofst3, prv_h_ofst4, prv_h_ofst5,
          prv_s_ofst1, prv_s_ofst2, prv_s_ofst3;
  int32_t final_y_tgt, final_h_tgt, final_s_tgt, final_y_ofst, final_h_ofst1,
          final_h_ofst2, final_h_ofst3, final_h_ofst4, final_h_ofst5,
          final_s_ofst1, final_s_ofst2, final_s_ofst3;

  curr_y_tgt   = final_y_tgt   = Param_AIW1->Y_TARGET;
  curr_h_tgt   = final_h_tgt   = Param_AIW1->H_TARGET;
  curr_s_tgt   = final_s_tgt   = Param_AIW1->S_TARGET;
  curr_y_ofst  = final_y_ofst  = Param_AIW1->Y_OFFSET;
  curr_h_ofst1 = final_h_ofst1 = Param_AIW1->H_OFFSET1;
  curr_h_ofst2 = final_h_ofst2 = Param_AIW1->H_OFFSET2;
  curr_h_ofst3 = final_h_ofst3 = Param_AIW1->H_OFFSET3;
  curr_h_ofst4 = final_h_ofst4 = Param_AIW1->H_OFFSET4;
  curr_h_ofst5 = final_h_ofst5 = Param_AIW1->H_OFFSET5;
  curr_s_ofst1 = final_s_ofst1 = Param_AIW1->S_OFFSET1;
  curr_s_ofst2 = final_s_ofst2 = Param_AIW1->S_OFFSET2;
  curr_s_ofst3 = final_s_ofst3 = Param_AIW1->S_OFFSET3;

  prv_y_tgt   = tgt_ofst_prv->y_target;
  prv_h_tgt   = tgt_ofst_prv->h_target;
  prv_s_tgt   = tgt_ofst_prv->s_target;
  prv_y_ofst  = tgt_ofst_prv->y_offset;
  prv_h_ofst1 = tgt_ofst_prv->h_offset1;
  prv_h_ofst2 = tgt_ofst_prv->h_offset2;
  prv_h_ofst3 = tgt_ofst_prv->h_offset3;
  prv_h_ofst4 = tgt_ofst_prv->h_offset4;
  prv_h_ofst5 = tgt_ofst_prv->h_offset5;
  prv_s_ofst1 = tgt_ofst_prv->s_offset1;
  prv_s_ofst2 = tgt_ofst_prv->s_offset2;
  prv_s_ofst3 = tgt_ofst_prv->s_offset3;

  AICOLOR_LOG_IF(AICOLORdebug,
    "[%s()] Step(%d), CountThr(%d), Count(%d), TgtEn(%d/%d/%d)\n",
    __FUNCTION__, step, thr, *count, tgt_en_y, tgt_en_h, tgt_en_s);

  if (*count >= thr) {
      TemporalSmooth(curr_y_ofst, prv_y_ofst, step, &final_y_ofst);
      TemporalSmooth(curr_h_ofst1, prv_h_ofst1, step, &final_h_ofst1);
      TemporalSmooth(curr_h_ofst2, prv_h_ofst2, step, &final_h_ofst2);
      TemporalSmooth(curr_h_ofst3, prv_h_ofst3, step, &final_h_ofst3);
      TemporalSmooth(curr_h_ofst4, prv_h_ofst4, step, &final_h_ofst4);
      TemporalSmooth(curr_s_ofst1, prv_s_ofst1, step, &final_s_ofst1);
      TemporalSmooth(curr_s_ofst2, prv_s_ofst2, step, &final_s_ofst2);
      TemporalSmooth(curr_s_ofst3, prv_s_ofst3, step, &final_s_ofst3);
    *count = 0;
  } else {
      final_y_ofst = prv_y_ofst;
      final_h_ofst1 = prv_h_ofst1;
      final_h_ofst2 = prv_h_ofst2;
      final_h_ofst3 = prv_h_ofst3;
      final_h_ofst4 = prv_h_ofst4;
      final_h_ofst5 = prv_h_ofst5;
      final_s_ofst1 = prv_s_ofst1;
      final_s_ofst2 = prv_s_ofst2;
      final_s_ofst3 = prv_s_ofst3;
    *count += 1;
  }
  tgt_ofst_prv->y_target  = final_y_tgt;
  tgt_ofst_prv->h_target  = final_h_tgt;
  tgt_ofst_prv->s_target  = final_s_tgt;
  Param_AIW1->Y_OFFSET  = tgt_ofst_prv->y_offset  = final_y_ofst;
  Param_AIW1->H_OFFSET1 = tgt_ofst_prv->h_offset1 = final_h_ofst1;
  Param_AIW1->H_OFFSET2 = tgt_ofst_prv->h_offset2 = final_h_ofst2;
  Param_AIW1->H_OFFSET3 = tgt_ofst_prv->h_offset3 = final_h_ofst3;
  Param_AIW1->H_OFFSET4 = tgt_ofst_prv->h_offset4 = final_h_ofst4;
  Param_AIW1->H_OFFSET5 = tgt_ofst_prv->h_offset5 = final_h_ofst5;
  Param_AIW1->S_OFFSET1 = tgt_ofst_prv->s_offset1 = final_s_ofst1;
  Param_AIW1->S_OFFSET2 = tgt_ofst_prv->s_offset2 = final_s_ofst2;
  Param_AIW1->S_OFFSET3 = tgt_ofst_prv->s_offset3 = final_s_ofst3;

  AICOLOR_LOG_IF(AICOLORdebug, "[%s()] Curr, YHS Target(%d/%d/%d), "
    "YHS Offset(%d)(%d/%d/%d/%d/%d)(%d/%d/%d)\n", __FUNCTION__,
    curr_y_tgt, curr_h_tgt, curr_s_tgt, curr_y_ofst, curr_h_ofst1,
    curr_h_ofst2, curr_h_ofst3, curr_h_ofst4, curr_h_ofst5,
    curr_s_ofst1, curr_s_ofst2, curr_s_ofst3);
  AICOLOR_LOG_IF(AICOLORdebug, "[%s()] Prv,  YHS Target(%d/%d/%d), "
    "YHS Offset(%d)(%d/%d/%d/%d/%d)(%d/%d/%d)\n", __FUNCTION__,
    prv_y_tgt, prv_h_tgt, prv_s_tgt, prv_y_ofst, prv_h_ofst1,
    prv_h_ofst2, prv_h_ofst3, prv_h_ofst4, prv_h_ofst5,
    prv_s_ofst1, prv_s_ofst2, prv_s_ofst3);
  AICOLOR_LOG_IF(AICOLORdebug, "[%s()] Final, YHS Target(%d/%d/%d), "
    "YHS Offset(%d)(%d/%d/%d/%d/%d)(%d/%d/%d)\n", __FUNCTION__,
    final_y_tgt, final_h_tgt, final_s_tgt, final_y_ofst, final_h_ofst1,
    final_h_ofst2, final_h_ofst3, final_h_ofst4, final_h_ofst5,
    final_s_ofst1, final_s_ofst2, final_s_ofst3);
}
/*
void InterCSMCSOStabilityParam(ISP_INTERPOLATION_AICOLOR_PARAM_T& Param,
                               ISP_AICOLOR_CSMCS_STB_PARAM* csmcs_stb_param,
                               const isp_fwaicolor_Param& TBL_LV_LO_CT_LO,
                               const isp_fwaicolor_Param& TBL_LV_LO_CT_UP,
                               const isp_fwaicolor_Param& TBL_LV_UP_CT_LO,
                               const isp_fwaicolor_Param& TBL_LV_UP_CT_UP) {
  double ratio_list[4] = {0};
  uint32_t real_mired = Param.real_mired;       // Real Mired CT
  uint32_t upper_mired = Param.upper_mired;     // Upper Mired CT
  uint32_t lower_mired = Param.lower_mired;     // Lower Mired CT
  int32_t real_lv = Param.real_lv;              // Real LV
  int32_t upper_lv = Param.upper_lv;            // Upper LV
  int32_t lower_lv = Param.lower_lv;            // Lower LV
  AICOLOR_RatioCalc(ratio_list, real_mired, upper_mired, lower_mired,
                  real_lv, upper_lv, lower_lv);

  csmcs_stb_param->w1_step_u = AICOLOR_ParamInterpolation(
  ratio_list, 1, 1, 1, 1);  // TBL_LV_LO_CT_LO.FW_AICOLOR_W1_SMOOTH_STEP_U,
  // TBL_LV_LO_CT_UP.FW_AICOLOR_W1_SMOOTH_STEP_U,
  // TBL_LV_UP_CT_LO.FW_AICOLOR_W1_SMOOTH_STEP_U,
  // TBL_LV_UP_CT_UP.FW_AICOLOR_W1_SMOOTH_STEP_U);

  csmcs_stb_param->w2_step_u = AICOLOR_ParamInterpolation(
  ratio_list, 1, 1, 1, 1);  // TBL_LV_LO_CT_LO.FW_AICOLOR_W2_SMOOTH_STEP_U,
  // TBL_LV_LO_CT_UP.FW_AICOLOR_W2_SMOOTH_STEP_U,
  // TBL_LV_UP_CT_LO.FW_AICOLOR_W2_SMOOTH_STEP_U,
  // TBL_LV_UP_CT_UP.FW_AICOLOR_W2_SMOOTH_STEP_U);

  csmcs_stb_param->w3_step_u = AICOLOR_ParamInterpolation(
  ratio_list, 1,1,1,1);  // TBL_LV_LO_CT_LO.FW_AICOLOR_W1_SMOOTH_STEP_U,
  // TBL_LV_LO_CT_UP.FW_AICOLOR_W1_SMOOTH_STEP_U,
  // TBL_LV_UP_CT_LO.FW_AICOLOR_W1_SMOOTH_STEP_U,
  // TBL_LV_UP_CT_UP.FW_AICOLOR_W1_SMOOTH_STEP_U);

  csmcs_stb_param->w1_delay_frame_u = AICOLOR_ParamInterpolation(
  ratio_list, 1,1,1,1);  // TBL_LV_LO_CT_LO.FW_AICOLOR_W1_SMOOTH_DELAY_U,
  // TBL_LV_LO_CT_UP.FW_AICOLOR_W1_SMOOTH_DELAY_U,
  // TBL_LV_UP_CT_LO.FW_AICOLOR_W1_SMOOTH_DELAY_U,
  // TBL_LV_UP_CT_UP.FW_AICOLOR_W1_SMOOTH_DELAY_U);

  csmcs_stb_param->w2_delay_frame_u = AICOLOR_ParamInterpolation(
  ratio_list, 1,1,1,1);  // TBL_LV_LO_CT_LO.FW_AICOLOR_W2_SMOOTH_DELAY_U,
  // TBL_LV_LO_CT_UP.FW_AICOLOR_W2_SMOOTH_DELAY_U,
  // TBL_LV_UP_CT_LO.FW_AICOLOR_W2_SMOOTH_DELAY_U,
  // TBL_LV_UP_CT_UP.FW_AICOLOR_W2_SMOOTH_DELAY_U);

  csmcs_stb_param->w3_delay_frame_u = AICOLOR_ParamInterpolation(
  ratio_list, 1,1,1,1);  // TBL_LV_LO_CT_LO.FW_AICOLOR_W3_SMOOTH_DELAY_U,
  // TBL_LV_LO_CT_UP.FW_AICOLOR_W3_SMOOTH_DELAY_U,
  // TBL_LV_UP_CT_LO.FW_AICOLOR_W3_SMOOTH_DELAY_U,
  // TBL_LV_UP_CT_UP.FW_AICOLOR_W3_SMOOTH_DELAY_U);

  csmcs_stb_param->w1_step_d = AICOLOR_ParamInterpolation(
  ratio_list, 1,1,1,1);  // TBL_LV_LO_CT_LO.FW_AICOLOR_W1_SMOOTH_STEP_D,
  // TBL_LV_LO_CT_UP.FW_AICOLOR_W1_SMOOTH_STEP_D,
  // TBL_LV_UP_CT_LO.FW_AICOLOR_W1_SMOOTH_STEP_D,
  // TBL_LV_UP_CT_UP.FW_AICOLOR_W1_SMOOTH_STEP_D);

  csmcs_stb_param->w2_step_d = AICOLOR_ParamInterpolation(
  ratio_list, 1,1,1,1);  // TBL_LV_LO_CT_LO.FW_AICOLOR_W2_SMOOTH_STEP_D,
  // TBL_LV_LO_CT_UP.FW_AICOLOR_W2_SMOOTH_STEP_D,
  // TBL_LV_UP_CT_LO.FW_AICOLOR_W2_SMOOTH_STEP_D,
  // TBL_LV_UP_CT_UP.FW_AICOLOR_W2_SMOOTH_STEP_D);

  csmcs_stb_param->w3_step_d = AICOLOR_ParamInterpolation(
  ratio_list, 1,1,1,1);  // TBL_LV_LO_CT_LO.FW_AICOLOR_W1_SMOOTH_STEP_D,
  // TBL_LV_LO_CT_UP.FW_AICOLOR_W1_SMOOTH_STEP_D,
  // TBL_LV_UP_CT_LO.FW_AICOLOR_W1_SMOOTH_STEP_D,
  // TBL_LV_UP_CT_UP.FW_AICOLOR_W1_SMOOTH_STEP_D);

  csmcs_stb_param->w1_delay_frame_d = AICOLOR_ParamInterpolation(
  ratio_list, 5,5,5,5);  // TBL_LV_LO_CT_LO.FW_AICOLOR_W1_SMOOTH_DELAY_D,
  // TBL_LV_LO_CT_UP.FW_AICOLOR_W1_SMOOTH_DELAY_D,
  // TBL_LV_UP_CT_LO.FW_AICOLOR_W1_SMOOTH_DELAY_D,
  // TBL_LV_UP_CT_UP.FW_AICOLOR_W1_SMOOTH_DELAY_D);

  csmcs_stb_param->w2_delay_frame_d = AICOLOR_ParamInterpolation(
  ratio_list, 5,5,5,5);  // TBL_LV_LO_CT_LO.FW_AICOLOR_W2_SMOOTH_DELAY_D,
  // TBL_LV_LO_CT_UP.FW_AICOLOR_W2_SMOOTH_DELAY_D,
  // TBL_LV_UP_CT_LO.FW_AICOLOR_W2_SMOOTH_DELAY_D,
  // TBL_LV_UP_CT_UP.FW_AICOLOR_W2_SMOOTH_DELAY_D);

  csmcs_stb_param->w3_delay_frame_d = AICOLOR_ParamInterpolation(
  ratio_list, 5,5,5,5);  // TBL_LV_LO_CT_LO.FW_AICOLOR_W3_SMOOTH_DELAY_D,
  // TBL_LV_LO_CT_UP.FW_AICOLOR_W3_SMOOTH_DELAY_D,
  // TBL_LV_UP_CT_LO.FW_AICOLOR_W3_SMOOTH_DELAY_D,
  // TBL_LV_UP_CT_UP.FW_AICOLOR_W3_SMOOTH_DELAY_D);
}*/

void InterFWAICOLOR_DB_W1(PARAM_AIWINDOW& Param_AIW1,
                              ISP_AICOLOR_CSMCS_OUT& csmcs_out,
                              const double* ratio_list,
                              const TARGET_MODE_EN* tgt_en,
                              VAICOLOR_TGT_OFST_INFO *tgt_ofst_prv,
                              const VAICOLOR_TGT_OFST_PARAM* tgt_ofst_param,
                              const isp_fwaicolor_Param& TBL_LV_LO_CT_LO,
                              const isp_fwaicolor_Param& TBL_LV_LO_CT_UP,
                              const isp_fwaicolor_Param& TBL_LV_UP_CT_LO,
                              const isp_fwaicolor_Param& TBL_LV_UP_CT_UP) {
  YHS_OFFSET OFST_LV_LO_CT_LO = {};
  YHS_OFFSET OFST_LV_LO_CT_UP = {};
  YHS_OFFSET OFST_LV_UP_CT_LO = {};
  YHS_OFFSET OFST_LV_UP_CT_UP = {};

  int32_t y_tgt_en, h_tgt_en, s_tgt_en;
  int32_t y_max_ofst, h_max_ofst, s_max_ofst;
  y_tgt_en = Param_AIW1.TGT_EN_Y = tgt_en->w1_y_tgt_en;
  h_tgt_en = Param_AIW1.TGT_EN_H = tgt_en->w1_h_tgt_en;
  s_tgt_en = Param_AIW1.TGT_EN_S = tgt_en->w1_s_tgt_en;
  bool is_first_time = tgt_ofst_param->is_first_time;
  bool is_capture = tgt_ofst_param->is_capture;
  int32_t step = tgt_ofst_param->step;
  int32_t count_thr = tgt_ofst_param->count_thr;
  OFST_LV_LO_CT_LO.Ofst1_H = (TBL_LV_LO_CT_LO.FW_AICOLOR_RSV_07 >> 24) & 0xFF;
  OFST_LV_LO_CT_LO.Ofst2_H = (TBL_LV_LO_CT_LO.FW_AICOLOR_RSV_07 >> 16) & 0xFF;
  OFST_LV_LO_CT_LO.Ofst3_H =  TBL_LV_LO_CT_LO.FW_AICOLOR_H_W1_OFFSET;
  OFST_LV_LO_CT_LO.Ofst4_H = (TBL_LV_LO_CT_LO.FW_AICOLOR_RSV_07 >> 8) & 0xFF;;
  OFST_LV_LO_CT_LO.Ofst5_H =  TBL_LV_LO_CT_LO.FW_AICOLOR_RSV_07 & 0xFF;
  OFST_LV_LO_CT_LO.PosStr_L = (TBL_LV_LO_CT_LO.FW_AICOLOR_RSV_10 >> 24)& 0xFF;
  OFST_LV_LO_CT_LO.PosStr_H = (TBL_LV_LO_CT_LO.FW_AICOLOR_RSV_10 >> 16)& 0xFF;
  OFST_LV_LO_CT_LO.NegStr_L = (TBL_LV_LO_CT_LO.FW_AICOLOR_RSV_10 >> 8)& 0xFF;
  OFST_LV_LO_CT_LO.NegStr_H =  TBL_LV_LO_CT_LO.FW_AICOLOR_RSV_10 & 0xFF;

  OFST_LV_LO_CT_UP.Ofst1_H = (TBL_LV_LO_CT_UP.FW_AICOLOR_RSV_07 >> 24) & 0xFF;
  OFST_LV_LO_CT_UP.Ofst2_H = (TBL_LV_LO_CT_UP.FW_AICOLOR_RSV_07 >> 16) & 0xFF;
  OFST_LV_LO_CT_UP.Ofst3_H =  TBL_LV_LO_CT_UP.FW_AICOLOR_H_W1_OFFSET;
  OFST_LV_LO_CT_UP.Ofst4_H = (TBL_LV_LO_CT_UP.FW_AICOLOR_RSV_07 >> 8) & 0xFF;;
  OFST_LV_LO_CT_UP.Ofst5_H =  TBL_LV_LO_CT_UP.FW_AICOLOR_RSV_07 & 0xFF;
  OFST_LV_LO_CT_UP.PosStr_L = (TBL_LV_LO_CT_UP.FW_AICOLOR_RSV_10 >> 24)& 0xFF;
  OFST_LV_LO_CT_UP.PosStr_H = (TBL_LV_LO_CT_UP.FW_AICOLOR_RSV_10 >> 16)& 0xFF;
  OFST_LV_LO_CT_UP.NegStr_L = (TBL_LV_LO_CT_UP.FW_AICOLOR_RSV_10 >> 8)& 0xFF;
  OFST_LV_LO_CT_UP.NegStr_H =  TBL_LV_LO_CT_UP.FW_AICOLOR_RSV_10 & 0xFF;

  OFST_LV_UP_CT_LO.Ofst1_H = (TBL_LV_UP_CT_LO.FW_AICOLOR_RSV_07 >> 24) & 0xFF;
  OFST_LV_UP_CT_LO.Ofst2_H = (TBL_LV_UP_CT_LO.FW_AICOLOR_RSV_07 >> 16) & 0xFF;
  OFST_LV_UP_CT_LO.Ofst3_H =  TBL_LV_UP_CT_LO.FW_AICOLOR_H_W1_OFFSET;
  OFST_LV_UP_CT_LO.Ofst4_H = (TBL_LV_UP_CT_LO.FW_AICOLOR_RSV_07 >> 8) & 0xFF;;
  OFST_LV_UP_CT_LO.Ofst5_H =  TBL_LV_UP_CT_LO.FW_AICOLOR_RSV_07 & 0xFF;
  OFST_LV_UP_CT_LO.PosStr_L = (TBL_LV_UP_CT_LO.FW_AICOLOR_RSV_10 >> 24)& 0xFF;
  OFST_LV_UP_CT_LO.PosStr_H = (TBL_LV_UP_CT_LO.FW_AICOLOR_RSV_10 >> 16)& 0xFF;
  OFST_LV_UP_CT_LO.NegStr_L = (TBL_LV_UP_CT_LO.FW_AICOLOR_RSV_10 >> 8)& 0xFF;
  OFST_LV_UP_CT_LO.NegStr_H =  TBL_LV_UP_CT_LO.FW_AICOLOR_RSV_10 & 0xFF;

  OFST_LV_UP_CT_UP.Ofst1_H = (TBL_LV_UP_CT_UP.FW_AICOLOR_RSV_07 >> 24) & 0xFF;
  OFST_LV_UP_CT_UP.Ofst2_H = (TBL_LV_UP_CT_UP.FW_AICOLOR_RSV_07 >> 16) & 0xFF;
  OFST_LV_UP_CT_UP.Ofst3_H =  TBL_LV_UP_CT_UP.FW_AICOLOR_H_W1_OFFSET;
  OFST_LV_UP_CT_UP.Ofst4_H = (TBL_LV_UP_CT_UP.FW_AICOLOR_RSV_07 >> 8) & 0xFF;;
  OFST_LV_UP_CT_UP.Ofst5_H =  TBL_LV_UP_CT_UP.FW_AICOLOR_RSV_07 & 0xFF;
  OFST_LV_UP_CT_UP.PosStr_L = (TBL_LV_UP_CT_UP.FW_AICOLOR_RSV_10 >> 24)& 0xFF;
  OFST_LV_UP_CT_UP.PosStr_H = (TBL_LV_UP_CT_UP.FW_AICOLOR_RSV_10 >> 16)& 0xFF;
  OFST_LV_UP_CT_UP.NegStr_L = (TBL_LV_UP_CT_UP.FW_AICOLOR_RSV_10 >> 8)& 0xFF;
  OFST_LV_UP_CT_UP.NegStr_H =  TBL_LV_UP_CT_UP.FW_AICOLOR_RSV_10 & 0xFF;

  Param_AIW1.Y_RATIO = AICOLOR_ParamInterpolation(
  ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_Y_W1_RATIO,
  TBL_LV_LO_CT_UP.FW_AICOLOR_Y_W1_RATIO, TBL_LV_UP_CT_LO.FW_AICOLOR_Y_W1_RATIO,
  TBL_LV_UP_CT_UP.FW_AICOLOR_Y_W1_RATIO);
  Param_AIW1.H_RATIO = AICOLOR_ParamInterpolation(
  ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_H_W1_RATIO,
  TBL_LV_LO_CT_UP.FW_AICOLOR_H_W1_RATIO, TBL_LV_UP_CT_LO.FW_AICOLOR_H_W1_RATIO,
  TBL_LV_UP_CT_UP.FW_AICOLOR_H_W1_RATIO);
  Param_AIW1.S_RATIO = AICOLOR_ParamInterpolation(
  ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_S_W1_RATIO,
  TBL_LV_LO_CT_UP.FW_AICOLOR_S_W1_RATIO, TBL_LV_UP_CT_LO.FW_AICOLOR_S_W1_RATIO,
  TBL_LV_UP_CT_UP.FW_AICOLOR_S_W1_RATIO);

  Param_AIW1.Y_RATIO_LO = AICOLOR_ParamInterpolation(
      ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_Y_W1_RATIO_LO,
      TBL_LV_LO_CT_UP.FW_AICOLOR_Y_W1_RATIO_LO,
      TBL_LV_UP_CT_LO.FW_AICOLOR_Y_W1_RATIO_LO,
      TBL_LV_UP_CT_UP.FW_AICOLOR_Y_W1_RATIO_LO);
  Param_AIW1.H_RATIO_LO = AICOLOR_ParamInterpolation(
      ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_H_W1_RATIO_LO,
      TBL_LV_LO_CT_UP.FW_AICOLOR_H_W1_RATIO_LO,
      TBL_LV_UP_CT_LO.FW_AICOLOR_H_W1_RATIO_LO,
      TBL_LV_UP_CT_UP.FW_AICOLOR_H_W1_RATIO_LO);
  Param_AIW1.S_RATIO_LO = AICOLOR_ParamInterpolation(
      ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_S_W1_RATIO_LO,
      TBL_LV_LO_CT_UP.FW_AICOLOR_S_W1_RATIO_LO,
      TBL_LV_UP_CT_LO.FW_AICOLOR_S_W1_RATIO_LO,
      TBL_LV_UP_CT_UP.FW_AICOLOR_S_W1_RATIO_LO);
  if (En_YHS_Target) {
    OFST_LV_LO_CT_LO.Tgt_Y = OFST_LV_LO_CT_UP.Tgt_Y =
    OFST_LV_UP_CT_LO.Tgt_Y = OFST_LV_UP_CT_UP.Tgt_Y =
    (W1_Y_Target < 255) ? W1_Y_Target : 255;
    OFST_LV_LO_CT_LO.Tgt_H = OFST_LV_LO_CT_UP.Tgt_H =
    OFST_LV_UP_CT_LO.Tgt_H = OFST_LV_UP_CT_UP.Tgt_H =
    (W1_H_Target < 360) ? W1_H_Target : 360;
    OFST_LV_LO_CT_LO.Tgt_S = OFST_LV_LO_CT_UP.Tgt_S =
    OFST_LV_UP_CT_LO.Tgt_S = OFST_LV_UP_CT_UP.Tgt_S =
    (W1_S_Target < 128) ? W1_S_Target : 128;
  } else {  // Assign Y Target from DB
    OFST_LV_LO_CT_LO.Tgt_Y = TBL_LV_LO_CT_LO.FW_AICOLOR_Y_TARGET_W1;
    OFST_LV_LO_CT_UP.Tgt_Y = TBL_LV_LO_CT_UP.FW_AICOLOR_Y_TARGET_W1;
    OFST_LV_UP_CT_LO.Tgt_Y = TBL_LV_UP_CT_LO.FW_AICOLOR_Y_TARGET_W1;
    OFST_LV_UP_CT_UP.Tgt_Y = TBL_LV_UP_CT_UP.FW_AICOLOR_Y_TARGET_W1;
    OFST_LV_LO_CT_LO.Tgt_H = TBL_LV_LO_CT_LO.FW_AICOLOR_H_TARGET_W1;
    OFST_LV_LO_CT_UP.Tgt_H = TBL_LV_LO_CT_UP.FW_AICOLOR_H_TARGET_W1;
    OFST_LV_UP_CT_LO.Tgt_H = TBL_LV_UP_CT_LO.FW_AICOLOR_H_TARGET_W1;
    OFST_LV_UP_CT_UP.Tgt_H = TBL_LV_UP_CT_UP.FW_AICOLOR_H_TARGET_W1;
    OFST_LV_LO_CT_LO.Tgt_S = TBL_LV_LO_CT_LO.FW_AICOLOR_S_TARGET_W1;
    OFST_LV_LO_CT_UP.Tgt_S = TBL_LV_LO_CT_UP.FW_AICOLOR_S_TARGET_W1;
    OFST_LV_UP_CT_LO.Tgt_S = TBL_LV_UP_CT_LO.FW_AICOLOR_S_TARGET_W1;
    OFST_LV_UP_CT_UP.Tgt_S = TBL_LV_UP_CT_UP.FW_AICOLOR_S_TARGET_W1;
  }

  y_max_ofst = AICOLOR_ParamInterpolation(
    ratio_list, 0, 0, 0, 0);  // TBL_LV_LO_CT_LO.FW_AICOLOR_Y_OFST_W1_MAX,
      // TBL_LV_LO_CT_UP.FW_AICOLOR_Y_OFST_W1_MAX,
      // TBL_LV_UP_CT_LO.FW_AICOLOR_Y_OFST_W1_MAX,
      // TBL_LV_UP_CT_UP.FW_AICOLOR_Y_OFST_W1_MAX);
  h_max_ofst = AICOLOR_ParamInterpolation(
    ratio_list, 5, 5, 5, 5);  // TBL_LV_LO_CT_LO.FW_AICOLOR_H_OFST_W1_MAX,
      // TBL_LV_LO_CT_UP.FW_AICOLOR_H_OFST_W1_MAX,
      // TBL_LV_UP_CT_LO.FW_AICOLOR_H_OFST_W1_MAX,
      // TBL_LV_UP_CT_UP.FW_AICOLOR_H_OFST_W1_MAX);
  s_max_ofst = AICOLOR_ParamInterpolation(
    ratio_list, 7, 7, 7, 7);  // TBL_LV_LO_CT_LO.FW_AICOLOR_S_OFST_W1_MAX,
      // TBL_LV_LO_CT_UP.FW_AICOLOR_S_OFST_W1_MAX,
      // TBL_LV_UP_CT_LO.FW_AICOLOR_S_OFST_W1_MAX,
      // TBL_LV_UP_CT_UP.FW_AICOLOR_S_OFST_W1_MAX);

  Calculate_YH_Offset(
    OFST_LV_LO_CT_LO.Tgt_Y, csmcs_out.w1_yhs_bound.SRC_Y, y_tgt_en, y_max_ofst,
    &OFST_LV_LO_CT_LO.Ofst_Y, TBL_LV_LO_CT_LO.FW_AICOLOR_Y_W1_OFFSET);
  Calculate_YH_Offset(
    OFST_LV_LO_CT_UP.Tgt_Y, csmcs_out.w1_yhs_bound.SRC_Y, y_tgt_en, y_max_ofst,
    &OFST_LV_LO_CT_UP.Ofst_Y, TBL_LV_LO_CT_UP.FW_AICOLOR_Y_W1_OFFSET);
  Calculate_YH_Offset(
    OFST_LV_UP_CT_LO.Tgt_Y, csmcs_out.w1_yhs_bound.SRC_Y, y_tgt_en, y_max_ofst,
    &OFST_LV_UP_CT_LO.Ofst_Y, TBL_LV_UP_CT_LO.FW_AICOLOR_Y_W1_OFFSET);
  Calculate_YH_Offset(
    OFST_LV_UP_CT_UP.Tgt_Y, csmcs_out.w1_yhs_bound.SRC_Y, y_tgt_en, y_max_ofst,
    &OFST_LV_UP_CT_UP.Ofst_Y, TBL_LV_UP_CT_UP.FW_AICOLOR_Y_W1_OFFSET);
  Calculate_YH_Offset(
    OFST_LV_LO_CT_LO.Tgt_H, csmcs_out.w1_yhs_bound.SRC_H, h_tgt_en, h_max_ofst,
    &OFST_LV_LO_CT_LO.Ofst3_H, TBL_LV_LO_CT_LO.FW_AICOLOR_H_W1_OFFSET);
  Calculate_YH_Offset(
    OFST_LV_LO_CT_UP.Tgt_H, csmcs_out.w1_yhs_bound.SRC_H, h_tgt_en, h_max_ofst,
    &OFST_LV_LO_CT_UP.Ofst3_H, TBL_LV_LO_CT_UP.FW_AICOLOR_H_W1_OFFSET);
  Calculate_YH_Offset(
    OFST_LV_UP_CT_LO.Tgt_H, csmcs_out.w1_yhs_bound.SRC_H, h_tgt_en, h_max_ofst,
    &OFST_LV_UP_CT_LO.Ofst3_H, TBL_LV_UP_CT_LO.FW_AICOLOR_H_W1_OFFSET);
  Calculate_YH_Offset(
    OFST_LV_UP_CT_UP.Tgt_H, csmcs_out.w1_yhs_bound.SRC_H, h_tgt_en, h_max_ofst,
    &OFST_LV_UP_CT_UP.Ofst3_H, TBL_LV_UP_CT_UP.FW_AICOLOR_H_W1_OFFSET);
  Calculate_S_Offset(
    OFST_LV_LO_CT_LO.Tgt_S, csmcs_out.w1_yhs_bound.SRC_S, s_tgt_en, s_max_ofst,
    &OFST_LV_LO_CT_LO, TBL_LV_LO_CT_LO.FW_AICOLOR_S_W1_OFFSET1,
    TBL_LV_LO_CT_LO.FW_AICOLOR_S_W1_OFFSET2,
    TBL_LV_LO_CT_LO.FW_AICOLOR_S_W1_OFFSET3);
  Calculate_S_Offset(
    OFST_LV_LO_CT_UP.Tgt_S, csmcs_out.w1_yhs_bound.SRC_S, s_tgt_en, s_max_ofst,
    &OFST_LV_LO_CT_UP, TBL_LV_LO_CT_UP.FW_AICOLOR_S_W1_OFFSET1,
    TBL_LV_LO_CT_UP.FW_AICOLOR_S_W1_OFFSET2,
    TBL_LV_LO_CT_UP.FW_AICOLOR_S_W1_OFFSET3);
  Calculate_S_Offset(
    OFST_LV_UP_CT_LO.Tgt_S, csmcs_out.w1_yhs_bound.SRC_S, s_tgt_en, s_max_ofst,
    &OFST_LV_UP_CT_LO, TBL_LV_UP_CT_LO.FW_AICOLOR_S_W1_OFFSET1,
    TBL_LV_UP_CT_LO.FW_AICOLOR_S_W1_OFFSET2,
    TBL_LV_UP_CT_LO.FW_AICOLOR_S_W1_OFFSET3);
  Calculate_S_Offset(
    OFST_LV_UP_CT_UP.Tgt_S, csmcs_out.w1_yhs_bound.SRC_S, s_tgt_en, s_max_ofst,
    &OFST_LV_UP_CT_UP, TBL_LV_UP_CT_UP.FW_AICOLOR_S_W1_OFFSET1,
    TBL_LV_UP_CT_UP.FW_AICOLOR_S_W1_OFFSET2,
    TBL_LV_UP_CT_UP.FW_AICOLOR_S_W1_OFFSET3);

  Param_AIW1.Y_OFFSET = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.Ofst_Y, OFST_LV_LO_CT_UP.Ofst_Y,
    OFST_LV_UP_CT_LO.Ofst_Y, OFST_LV_UP_CT_UP.Ofst_Y);
  Param_AIW1.H_OFFSET1 = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.Ofst1_H, OFST_LV_LO_CT_UP.Ofst1_H,
    OFST_LV_UP_CT_LO.Ofst1_H, OFST_LV_UP_CT_UP.Ofst1_H);
  Param_AIW1.H_OFFSET2 = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.Ofst2_H, OFST_LV_LO_CT_UP.Ofst2_H,
    OFST_LV_UP_CT_LO.Ofst2_H, OFST_LV_UP_CT_UP.Ofst2_H);
  Param_AIW1.H_OFFSET3 = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.Ofst3_H, OFST_LV_LO_CT_UP.Ofst3_H,
    OFST_LV_UP_CT_LO.Ofst3_H, OFST_LV_UP_CT_UP.Ofst3_H);
  Param_AIW1.H_OFFSET4 = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.Ofst4_H, OFST_LV_LO_CT_UP.Ofst4_H,
    OFST_LV_UP_CT_LO.Ofst4_H, OFST_LV_UP_CT_UP.Ofst4_H);
  Param_AIW1.H_OFFSET5 = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.Ofst5_H, OFST_LV_LO_CT_UP.Ofst5_H,
    OFST_LV_UP_CT_LO.Ofst5_H, OFST_LV_UP_CT_UP.Ofst5_H);
  Param_AIW1.Y_TARGET = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.Tgt_Y, OFST_LV_LO_CT_UP.Tgt_Y,
    OFST_LV_UP_CT_LO.Tgt_Y, OFST_LV_UP_CT_UP.Tgt_Y);
  Param_AIW1.H_TARGET = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.Tgt_H, OFST_LV_LO_CT_UP.Tgt_H,
    OFST_LV_UP_CT_LO.Tgt_H, OFST_LV_UP_CT_UP.Tgt_H);
  Param_AIW1.S_TARGET = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.Tgt_S, OFST_LV_LO_CT_UP.Tgt_S,
    OFST_LV_UP_CT_LO.Tgt_S, OFST_LV_UP_CT_UP.Tgt_S);
  Param_AIW1.POS_L = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.PosStr_L, OFST_LV_LO_CT_UP.PosStr_L,
    OFST_LV_UP_CT_LO.PosStr_L, OFST_LV_UP_CT_UP.PosStr_L);
  Param_AIW1.POS_H = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.PosStr_H, OFST_LV_LO_CT_UP.PosStr_H,
    OFST_LV_UP_CT_LO.PosStr_H, OFST_LV_UP_CT_UP.PosStr_H);
  Param_AIW1.NEG_L = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.NegStr_L, OFST_LV_LO_CT_UP.NegStr_L,
    OFST_LV_UP_CT_LO.NegStr_L, OFST_LV_UP_CT_UP.NegStr_L);
  Param_AIW1.NEG_H = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.NegStr_H, OFST_LV_LO_CT_UP.NegStr_H,
    OFST_LV_UP_CT_LO.NegStr_H, OFST_LV_UP_CT_UP.NegStr_H);
  Param_AIW1.S_OFFSET1 = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.Ofst1_S, OFST_LV_LO_CT_UP.Ofst1_S,
    OFST_LV_UP_CT_LO.Ofst1_S, OFST_LV_UP_CT_UP.Ofst1_S);
  Param_AIW1.S_OFFSET2 = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.Ofst2_S, OFST_LV_LO_CT_UP.Ofst2_S,
    OFST_LV_UP_CT_LO.Ofst2_S, OFST_LV_UP_CT_UP.Ofst2_S);
  Param_AIW1.S_OFFSET3 = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.Ofst3_S, OFST_LV_LO_CT_UP.Ofst3_S,
    OFST_LV_UP_CT_LO.Ofst3_S, OFST_LV_UP_CT_UP.Ofst3_S);

  if (is_capture == false) {
    if (is_first_time == false) {
      // YHS Target & Offset stability
      YHSOffset_Stability(tgt_ofst_prv, &Param_AIW1, step, count_thr,
                                   y_tgt_en, h_tgt_en, s_tgt_en);
    } else {
      tgt_ofst_prv->y_target = Param_AIW1.Y_TARGET;
      tgt_ofst_prv->h_target = Param_AIW1.H_TARGET;
      tgt_ofst_prv->s_target = Param_AIW1.S_TARGET;
      tgt_ofst_prv->y_offset = Param_AIW1.Y_OFFSET;
      tgt_ofst_prv->h_offset1 = Param_AIW1.H_OFFSET1;
      tgt_ofst_prv->h_offset2 = Param_AIW1.H_OFFSET2;
      tgt_ofst_prv->h_offset3 = Param_AIW1.H_OFFSET3;
      tgt_ofst_prv->h_offset4 = Param_AIW1.H_OFFSET4;
      tgt_ofst_prv->h_offset5 = Param_AIW1.H_OFFSET5;
      tgt_ofst_prv->s_offset1 = Param_AIW1.S_OFFSET1;
      tgt_ofst_prv->s_offset2 = Param_AIW1.S_OFFSET2;
      tgt_ofst_prv->s_offset3 = Param_AIW1.S_OFFSET3;
    }
  }

  Param_AIW1.Y_VALID_UP = AICOLOR_ParamInterpolation(
      ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_Y_W1_VALID_UP,
      TBL_LV_LO_CT_UP.FW_AICOLOR_Y_W1_VALID_UP,
      TBL_LV_UP_CT_LO.FW_AICOLOR_Y_W1_VALID_UP,
      TBL_LV_UP_CT_UP.FW_AICOLOR_Y_W1_VALID_UP);
  Param_AIW1.Y_VALID_LO = AICOLOR_ParamInterpolation(
      ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_Y_W1_VALID_LO,
      TBL_LV_LO_CT_UP.FW_AICOLOR_Y_W1_VALID_LO,
      TBL_LV_UP_CT_LO.FW_AICOLOR_Y_W1_VALID_LO,
      TBL_LV_UP_CT_UP.FW_AICOLOR_Y_W1_VALID_LO);
  Param_AIW1.H_VALID_UP = AICOLOR_ParamInterpolation(
      ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_H_W1_VALID_UP,
      TBL_LV_LO_CT_UP.FW_AICOLOR_H_W1_VALID_UP,
      TBL_LV_UP_CT_LO.FW_AICOLOR_H_W1_VALID_UP,
      TBL_LV_UP_CT_UP.FW_AICOLOR_H_W1_VALID_UP);
  Param_AIW1.H_VALID_LO = AICOLOR_ParamInterpolation(
      ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_H_W1_VALID_LO,
      TBL_LV_LO_CT_UP.FW_AICOLOR_H_W1_VALID_LO,
      TBL_LV_UP_CT_LO.FW_AICOLOR_H_W1_VALID_LO,
      TBL_LV_UP_CT_UP.FW_AICOLOR_H_W1_VALID_LO);
  Param_AIW1.S_TH1 = AICOLOR_ParamInterpolation(
    ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_S_W1_TH1,
    TBL_LV_LO_CT_UP.FW_AICOLOR_S_W1_TH1, TBL_LV_UP_CT_LO.FW_AICOLOR_S_W1_TH1,
    TBL_LV_UP_CT_UP.FW_AICOLOR_S_W1_TH1);
  Param_AIW1.S_TH2 = AICOLOR_ParamInterpolation(
    ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_S_W1_TH2,
    TBL_LV_LO_CT_UP.FW_AICOLOR_S_W1_TH2, TBL_LV_UP_CT_LO.FW_AICOLOR_S_W1_TH2,
    TBL_LV_UP_CT_UP.FW_AICOLOR_S_W1_TH2);
  Param_AIW1.Y_CONSTRAINT_DIST = AICOLOR_ParamInterpolation(
      ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_RSV_01,
      TBL_LV_LO_CT_UP.FW_AICOLOR_RSV_01, TBL_LV_UP_CT_LO.FW_AICOLOR_RSV_01,
      TBL_LV_UP_CT_UP.FW_AICOLOR_RSV_01);
  Param_AIW1.H_CONSTRAINT_DIST = AICOLOR_ParamInterpolation(
      ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_RSV_04,
      TBL_LV_LO_CT_UP.FW_AICOLOR_RSV_04, TBL_LV_UP_CT_LO.FW_AICOLOR_RSV_04,
      TBL_LV_UP_CT_UP.FW_AICOLOR_RSV_04);
  AICOLOR_LOG_IF(AICOLORdebug, "[%s()] AIW1 InOutGenerating\n", __FUNCTION__);
}

void InterFWAICOLOR_DB_W2(PARAM_AIWINDOW& Param_AIW2,
                              ISP_AICOLOR_CSMCS_OUT& csmcs_out,
                              const double* ratio_list,
                              const TARGET_MODE_EN* tgt_en,
                              const isp_fwaicolor_Param& TBL_LV_LO_CT_LO,
                              const isp_fwaicolor_Param& TBL_LV_LO_CT_UP,
                              const isp_fwaicolor_Param& TBL_LV_UP_CT_LO,
                              const isp_fwaicolor_Param& TBL_LV_UP_CT_UP) {
  YHS_OFFSET OFST_LV_LO_CT_LO = {};
  YHS_OFFSET OFST_LV_LO_CT_UP = {};
  YHS_OFFSET OFST_LV_UP_CT_LO = {};
  YHS_OFFSET OFST_LV_UP_CT_UP = {};

  int32_t y_tgt_en, h_tgt_en, s_tgt_en;
  int32_t y_max_ofst, h_max_ofst, s_max_ofst;
  y_tgt_en = Param_AIW2.TGT_EN_Y = tgt_en->w2_y_tgt_en;
  h_tgt_en = Param_AIW2.TGT_EN_H = tgt_en->w2_h_tgt_en;
  s_tgt_en = Param_AIW2.TGT_EN_S = tgt_en->w2_s_tgt_en;

  OFST_LV_LO_CT_LO.Ofst1_H = (TBL_LV_LO_CT_LO.FW_AICOLOR_RSV_08 >> 24) & 0xFF;
  OFST_LV_LO_CT_LO.Ofst2_H = (TBL_LV_LO_CT_LO.FW_AICOLOR_RSV_08 >> 16) & 0xFF;
  OFST_LV_LO_CT_LO.Ofst3_H =  TBL_LV_LO_CT_LO.FW_AICOLOR_H_W2_OFFSET;
  OFST_LV_LO_CT_LO.Ofst4_H = (TBL_LV_LO_CT_LO.FW_AICOLOR_RSV_08 >> 8) & 0xFF;;
  OFST_LV_LO_CT_LO.Ofst5_H =  TBL_LV_LO_CT_LO.FW_AICOLOR_RSV_08 & 0xFF;
  OFST_LV_LO_CT_LO.PosStr_L = (TBL_LV_LO_CT_LO.FW_AICOLOR_RSV_11 >> 24)& 0xFF;
  OFST_LV_LO_CT_LO.PosStr_H = (TBL_LV_LO_CT_LO.FW_AICOLOR_RSV_11 >> 16)& 0xFF;
  OFST_LV_LO_CT_LO.NegStr_L = (TBL_LV_LO_CT_LO.FW_AICOLOR_RSV_11 >> 8)& 0xFF;
  OFST_LV_LO_CT_LO.NegStr_H =  TBL_LV_LO_CT_LO.FW_AICOLOR_RSV_11 & 0xFF;

  OFST_LV_LO_CT_UP.Ofst1_H = (TBL_LV_LO_CT_UP.FW_AICOLOR_RSV_08 >> 24) & 0xFF;
  OFST_LV_LO_CT_UP.Ofst2_H = (TBL_LV_LO_CT_UP.FW_AICOLOR_RSV_08 >> 16) & 0xFF;
  OFST_LV_LO_CT_UP.Ofst3_H =  TBL_LV_LO_CT_UP.FW_AICOLOR_H_W2_OFFSET;
  OFST_LV_LO_CT_UP.Ofst4_H = (TBL_LV_LO_CT_UP.FW_AICOLOR_RSV_08 >> 8) & 0xFF;;
  OFST_LV_LO_CT_UP.Ofst5_H =  TBL_LV_LO_CT_UP.FW_AICOLOR_RSV_08 & 0xFF;
  OFST_LV_LO_CT_UP.PosStr_L = (TBL_LV_LO_CT_UP.FW_AICOLOR_RSV_11 >> 24)& 0xFF;
  OFST_LV_LO_CT_UP.PosStr_H = (TBL_LV_LO_CT_UP.FW_AICOLOR_RSV_11 >> 16)& 0xFF;
  OFST_LV_LO_CT_UP.NegStr_L = (TBL_LV_LO_CT_UP.FW_AICOLOR_RSV_11 >> 8)& 0xFF;
  OFST_LV_LO_CT_UP.NegStr_H =  TBL_LV_LO_CT_UP.FW_AICOLOR_RSV_11 & 0xFF;

  OFST_LV_UP_CT_LO.Ofst1_H = (TBL_LV_UP_CT_LO.FW_AICOLOR_RSV_08 >> 24) & 0xFF;
  OFST_LV_UP_CT_LO.Ofst2_H = (TBL_LV_UP_CT_LO.FW_AICOLOR_RSV_08 >> 16) & 0xFF;
  OFST_LV_UP_CT_LO.Ofst3_H =  TBL_LV_UP_CT_LO.FW_AICOLOR_H_W2_OFFSET;
  OFST_LV_UP_CT_LO.Ofst4_H = (TBL_LV_UP_CT_LO.FW_AICOLOR_RSV_08 >> 8) & 0xFF;;
  OFST_LV_UP_CT_LO.Ofst5_H =  TBL_LV_UP_CT_LO.FW_AICOLOR_RSV_08 & 0xFF;
  OFST_LV_UP_CT_LO.PosStr_L = (TBL_LV_UP_CT_LO.FW_AICOLOR_RSV_11 >> 24)& 0xFF;
  OFST_LV_UP_CT_LO.PosStr_H = (TBL_LV_UP_CT_LO.FW_AICOLOR_RSV_11 >> 16)& 0xFF;
  OFST_LV_UP_CT_LO.NegStr_L = (TBL_LV_UP_CT_LO.FW_AICOLOR_RSV_11 >> 8)& 0xFF;
  OFST_LV_UP_CT_LO.NegStr_H =  TBL_LV_UP_CT_LO.FW_AICOLOR_RSV_11 & 0xFF;

  OFST_LV_UP_CT_UP.Ofst1_H = (TBL_LV_UP_CT_UP.FW_AICOLOR_RSV_08 >> 24) & 0xFF;
  OFST_LV_UP_CT_UP.Ofst2_H = (TBL_LV_UP_CT_UP.FW_AICOLOR_RSV_08 >> 16) & 0xFF;
  OFST_LV_UP_CT_UP.Ofst3_H =  TBL_LV_UP_CT_UP.FW_AICOLOR_H_W2_OFFSET;
  OFST_LV_UP_CT_UP.Ofst4_H = (TBL_LV_UP_CT_UP.FW_AICOLOR_RSV_08 >> 8) & 0xFF;;
  OFST_LV_UP_CT_UP.Ofst5_H =  TBL_LV_UP_CT_UP.FW_AICOLOR_RSV_08 & 0xFF;
  OFST_LV_UP_CT_UP.PosStr_L = (TBL_LV_UP_CT_UP.FW_AICOLOR_RSV_11 >> 24)& 0xFF;
  OFST_LV_UP_CT_UP.PosStr_H = (TBL_LV_UP_CT_UP.FW_AICOLOR_RSV_11 >> 16)& 0xFF;
  OFST_LV_UP_CT_UP.NegStr_L = (TBL_LV_UP_CT_UP.FW_AICOLOR_RSV_11 >> 8)& 0xFF;
  OFST_LV_UP_CT_UP.NegStr_H =  TBL_LV_UP_CT_UP.FW_AICOLOR_RSV_11 & 0xFF;

  Param_AIW2.Y_RATIO = AICOLOR_ParamInterpolation(
  ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_Y_W2_RATIO,
  TBL_LV_LO_CT_UP.FW_AICOLOR_Y_W2_RATIO, TBL_LV_UP_CT_LO.FW_AICOLOR_Y_W2_RATIO,
  TBL_LV_UP_CT_UP.FW_AICOLOR_Y_W2_RATIO);
  Param_AIW2.H_RATIO = AICOLOR_ParamInterpolation(
  ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_H_W2_RATIO,
  TBL_LV_LO_CT_UP.FW_AICOLOR_H_W2_RATIO, TBL_LV_UP_CT_LO.FW_AICOLOR_H_W2_RATIO,
  TBL_LV_UP_CT_UP.FW_AICOLOR_H_W2_RATIO);
  Param_AIW2.S_RATIO = AICOLOR_ParamInterpolation(
  ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_S_W2_RATIO,
  TBL_LV_LO_CT_UP.FW_AICOLOR_S_W2_RATIO, TBL_LV_UP_CT_LO.FW_AICOLOR_S_W2_RATIO,
  TBL_LV_UP_CT_UP.FW_AICOLOR_S_W2_RATIO);
  Param_AIW2.Y_RATIO_LO = AICOLOR_ParamInterpolation(
      ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_Y_W2_RATIO_LO,
      TBL_LV_LO_CT_UP.FW_AICOLOR_Y_W2_RATIO_LO,
      TBL_LV_UP_CT_LO.FW_AICOLOR_Y_W2_RATIO_LO,
      TBL_LV_UP_CT_UP.FW_AICOLOR_Y_W2_RATIO_LO);
  Param_AIW2.H_RATIO_LO = AICOLOR_ParamInterpolation(
      ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_H_W2_RATIO_LO,
      TBL_LV_LO_CT_UP.FW_AICOLOR_H_W2_RATIO_LO,
      TBL_LV_UP_CT_LO.FW_AICOLOR_H_W2_RATIO_LO,
      TBL_LV_UP_CT_UP.FW_AICOLOR_H_W2_RATIO_LO);
  Param_AIW2.S_RATIO_LO = AICOLOR_ParamInterpolation(
      ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_S_W2_RATIO_LO,
      TBL_LV_LO_CT_UP.FW_AICOLOR_S_W2_RATIO_LO,
      TBL_LV_UP_CT_LO.FW_AICOLOR_S_W2_RATIO_LO,
      TBL_LV_UP_CT_UP.FW_AICOLOR_S_W2_RATIO_LO);
  if (En_YHS_Target) {
    OFST_LV_LO_CT_LO.Tgt_Y = OFST_LV_LO_CT_UP.Tgt_Y =
    OFST_LV_UP_CT_LO.Tgt_Y = OFST_LV_UP_CT_UP.Tgt_Y =
    (W2_Y_Target < 255) ? W2_Y_Target : 255;
    OFST_LV_LO_CT_LO.Tgt_H = OFST_LV_LO_CT_UP.Tgt_H =
    OFST_LV_UP_CT_LO.Tgt_H = OFST_LV_UP_CT_UP.Tgt_H =
    (W2_H_Target < 360) ? W2_H_Target : 360;
    OFST_LV_LO_CT_LO.Tgt_S = OFST_LV_LO_CT_UP.Tgt_S =
    OFST_LV_UP_CT_LO.Tgt_S = OFST_LV_UP_CT_UP.Tgt_S =
    (W2_S_Target < 128) ? W2_S_Target : 128;
  } else {  // Assign Y Target from DB
    OFST_LV_LO_CT_LO.Tgt_Y = TBL_LV_LO_CT_LO.FW_AICOLOR_Y_TARGET_W2;
    OFST_LV_LO_CT_UP.Tgt_Y = TBL_LV_LO_CT_UP.FW_AICOLOR_Y_TARGET_W2;
    OFST_LV_UP_CT_LO.Tgt_Y = TBL_LV_UP_CT_LO.FW_AICOLOR_Y_TARGET_W2;
    OFST_LV_UP_CT_UP.Tgt_Y = TBL_LV_UP_CT_UP.FW_AICOLOR_Y_TARGET_W2;
    OFST_LV_LO_CT_LO.Tgt_H = TBL_LV_LO_CT_LO.FW_AICOLOR_H_TARGET_W2;
    OFST_LV_LO_CT_UP.Tgt_H = TBL_LV_LO_CT_UP.FW_AICOLOR_H_TARGET_W2;
    OFST_LV_UP_CT_LO.Tgt_H = TBL_LV_UP_CT_LO.FW_AICOLOR_H_TARGET_W2;
    OFST_LV_UP_CT_UP.Tgt_H = TBL_LV_UP_CT_UP.FW_AICOLOR_H_TARGET_W2;
    OFST_LV_LO_CT_LO.Tgt_S = TBL_LV_LO_CT_LO.FW_AICOLOR_S_TARGET_W2;
    OFST_LV_LO_CT_UP.Tgt_S = TBL_LV_LO_CT_UP.FW_AICOLOR_S_TARGET_W2;
    OFST_LV_UP_CT_LO.Tgt_S = TBL_LV_UP_CT_LO.FW_AICOLOR_S_TARGET_W2;
    OFST_LV_UP_CT_UP.Tgt_S = TBL_LV_UP_CT_UP.FW_AICOLOR_S_TARGET_W2;
  }

  y_max_ofst = AICOLOR_ParamInterpolation(
    ratio_list, 0, 0, 0, 0);  // TBL_LV_LO_CT_LO.FW_AICOLOR_Y_OFST_W2_MAX,
      // TBL_LV_LO_CT_UP.FW_AICOLOR_Y_OFST_W2_MAX,
      // TBL_LV_UP_CT_LO.FW_AICOLOR_Y_OFST_W2_MAX,
      // TBL_LV_UP_CT_UP.FW_AICOLOR_Y_OFST_W2_MAX);
  h_max_ofst = AICOLOR_ParamInterpolation(
    ratio_list, 5, 5, 5, 5);  // TBL_LV_LO_CT_LO.FW_AICOLOR_H_OFST_W2_MAX,
      // TBL_LV_LO_CT_UP.FW_AICOLOR_H_OFST_W2_MAX,
      // TBL_LV_UP_CT_LO.FW_AICOLOR_H_OFST_W2_MAX,
      // TBL_LV_UP_CT_UP.FW_AICOLOR_H_OFST_W2_MAX);
  s_max_ofst = AICOLOR_ParamInterpolation(
    ratio_list, 10, 10, 10, 10);  // TBL_LV_LO_CT_LO.FW_AICOLOR_S_OFST_W2_MAX,
      // TBL_LV_LO_CT_UP.FW_AICOLOR_S_OFST_W2_MAX,
      // TBL_LV_UP_CT_LO.FW_AICOLOR_S_OFST_W2_MAX,
      // TBL_LV_UP_CT_UP.FW_AICOLOR_S_OFST_W2_MAX);

  Calculate_YH_Offset(
    OFST_LV_LO_CT_LO.Tgt_Y, csmcs_out.w2_yhs_bound.SRC_Y, y_tgt_en, y_max_ofst,
    &OFST_LV_LO_CT_LO.Ofst_Y, TBL_LV_LO_CT_LO.FW_AICOLOR_Y_W2_OFFSET);
  Calculate_YH_Offset(
    OFST_LV_LO_CT_UP.Tgt_Y, csmcs_out.w2_yhs_bound.SRC_Y, y_tgt_en, y_max_ofst,
    &OFST_LV_LO_CT_UP.Ofst_Y, TBL_LV_LO_CT_UP.FW_AICOLOR_Y_W2_OFFSET);
  Calculate_YH_Offset(
    OFST_LV_UP_CT_LO.Tgt_Y, csmcs_out.w2_yhs_bound.SRC_Y, y_tgt_en, y_max_ofst,
    &OFST_LV_UP_CT_LO.Ofst_Y, TBL_LV_UP_CT_LO.FW_AICOLOR_Y_W2_OFFSET);
  Calculate_YH_Offset(
    OFST_LV_UP_CT_UP.Tgt_Y, csmcs_out.w2_yhs_bound.SRC_Y, y_tgt_en, y_max_ofst,
    &OFST_LV_UP_CT_UP.Ofst_Y, TBL_LV_UP_CT_UP.FW_AICOLOR_Y_W2_OFFSET);
  Calculate_YH_Offset(
    OFST_LV_LO_CT_LO.Tgt_H, csmcs_out.w2_yhs_bound.SRC_H, h_tgt_en, h_max_ofst,
    &OFST_LV_LO_CT_LO.Ofst3_H, TBL_LV_LO_CT_LO.FW_AICOLOR_H_W2_OFFSET);
  Calculate_YH_Offset(
    OFST_LV_LO_CT_UP.Tgt_H, csmcs_out.w2_yhs_bound.SRC_H, h_tgt_en, h_max_ofst,
    &OFST_LV_LO_CT_UP.Ofst3_H, TBL_LV_LO_CT_UP.FW_AICOLOR_H_W2_OFFSET);
  Calculate_YH_Offset(
    OFST_LV_UP_CT_LO.Tgt_H, csmcs_out.w2_yhs_bound.SRC_H, h_tgt_en, h_max_ofst,
    &OFST_LV_UP_CT_LO.Ofst3_H, TBL_LV_UP_CT_LO.FW_AICOLOR_H_W2_OFFSET);
  Calculate_YH_Offset(
    OFST_LV_UP_CT_UP.Tgt_H, csmcs_out.w2_yhs_bound.SRC_H, h_tgt_en, h_max_ofst,
    &OFST_LV_UP_CT_UP.Ofst3_H, TBL_LV_UP_CT_UP.FW_AICOLOR_H_W2_OFFSET);
  Calculate_S_Offset(
    OFST_LV_LO_CT_LO.Tgt_S, csmcs_out.w2_yhs_bound.SRC_S, s_tgt_en, s_max_ofst,
    &OFST_LV_LO_CT_LO, TBL_LV_LO_CT_LO.FW_AICOLOR_S_W2_OFFSET1,
    TBL_LV_LO_CT_LO.FW_AICOLOR_S_W2_OFFSET2,
    TBL_LV_LO_CT_LO.FW_AICOLOR_S_W2_OFFSET3);
  Calculate_S_Offset(
    OFST_LV_LO_CT_UP.Tgt_S, csmcs_out.w2_yhs_bound.SRC_S, s_tgt_en, s_max_ofst,
    &OFST_LV_LO_CT_UP, TBL_LV_LO_CT_UP.FW_AICOLOR_S_W2_OFFSET1,
    TBL_LV_LO_CT_UP.FW_AICOLOR_S_W2_OFFSET2,
    TBL_LV_LO_CT_UP.FW_AICOLOR_S_W2_OFFSET3);
  Calculate_S_Offset(
    OFST_LV_UP_CT_LO.Tgt_S, csmcs_out.w2_yhs_bound.SRC_S, s_tgt_en, s_max_ofst,
    &OFST_LV_UP_CT_LO, TBL_LV_UP_CT_LO.FW_AICOLOR_S_W2_OFFSET1,
    TBL_LV_UP_CT_LO.FW_AICOLOR_S_W2_OFFSET2,
    TBL_LV_UP_CT_LO.FW_AICOLOR_S_W2_OFFSET3);
  Calculate_S_Offset(
    OFST_LV_UP_CT_UP.Tgt_S, csmcs_out.w2_yhs_bound.SRC_S, s_tgt_en, s_max_ofst,
    &OFST_LV_UP_CT_UP, TBL_LV_UP_CT_UP.FW_AICOLOR_S_W2_OFFSET1,
    TBL_LV_UP_CT_UP.FW_AICOLOR_S_W2_OFFSET2,
    TBL_LV_UP_CT_UP.FW_AICOLOR_S_W2_OFFSET3);

  Param_AIW2.Y_OFFSET = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.Ofst_Y, OFST_LV_LO_CT_UP.Ofst_Y,
    OFST_LV_UP_CT_LO.Ofst_Y, OFST_LV_UP_CT_UP.Ofst_Y);
  Param_AIW2.H_OFFSET1 = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.Ofst1_H, OFST_LV_LO_CT_UP.Ofst1_H,
    OFST_LV_UP_CT_LO.Ofst1_H, OFST_LV_UP_CT_UP.Ofst1_H);
  Param_AIW2.H_OFFSET2 = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.Ofst2_H, OFST_LV_LO_CT_UP.Ofst2_H,
    OFST_LV_UP_CT_LO.Ofst2_H, OFST_LV_UP_CT_UP.Ofst2_H);
  Param_AIW2.H_OFFSET3 = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.Ofst3_H, OFST_LV_LO_CT_UP.Ofst3_H,
    OFST_LV_UP_CT_LO.Ofst3_H, OFST_LV_UP_CT_UP.Ofst3_H);
  Param_AIW2.H_OFFSET4 = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.Ofst4_H, OFST_LV_LO_CT_UP.Ofst4_H,
    OFST_LV_UP_CT_LO.Ofst4_H, OFST_LV_UP_CT_UP.Ofst4_H);
  Param_AIW2.H_OFFSET5 = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.Ofst5_H, OFST_LV_LO_CT_UP.Ofst5_H,
    OFST_LV_UP_CT_LO.Ofst5_H, OFST_LV_UP_CT_UP.Ofst5_H);
  Param_AIW2.Y_TARGET = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.Tgt_Y, OFST_LV_LO_CT_UP.Tgt_Y,
    OFST_LV_UP_CT_LO.Tgt_Y, OFST_LV_UP_CT_UP.Tgt_Y);
  Param_AIW2.H_TARGET = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.Tgt_H, OFST_LV_LO_CT_UP.Tgt_H,
    OFST_LV_UP_CT_LO.Tgt_H, OFST_LV_UP_CT_UP.Tgt_H);
  Param_AIW2.S_TARGET = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.Tgt_S, OFST_LV_LO_CT_UP.Tgt_S,
    OFST_LV_UP_CT_LO.Tgt_S, OFST_LV_UP_CT_UP.Tgt_S);

  Param_AIW2.POS_L = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.PosStr_L, OFST_LV_LO_CT_UP.PosStr_L,
    OFST_LV_UP_CT_LO.PosStr_L, OFST_LV_UP_CT_UP.PosStr_L);
  Param_AIW2.POS_H = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.PosStr_H, OFST_LV_LO_CT_UP.PosStr_H,
    OFST_LV_UP_CT_LO.PosStr_H, OFST_LV_UP_CT_UP.PosStr_H);
  Param_AIW2.NEG_L = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.NegStr_L, OFST_LV_LO_CT_UP.NegStr_L,
    OFST_LV_UP_CT_LO.NegStr_L, OFST_LV_UP_CT_UP.NegStr_L);
  Param_AIW2.NEG_H = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.NegStr_H, OFST_LV_LO_CT_UP.NegStr_H,
    OFST_LV_UP_CT_LO.NegStr_H, OFST_LV_UP_CT_UP.NegStr_H);
  Param_AIW2.S_OFFSET1 = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.Ofst1_S, OFST_LV_LO_CT_UP.Ofst1_S,
    OFST_LV_UP_CT_LO.Ofst1_S, OFST_LV_UP_CT_UP.Ofst1_S);
  Param_AIW2.S_OFFSET2 = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.Ofst2_S, OFST_LV_LO_CT_UP.Ofst2_S,
    OFST_LV_UP_CT_LO.Ofst2_S, OFST_LV_UP_CT_UP.Ofst2_S);
  Param_AIW2.S_OFFSET3 = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.Ofst3_S, OFST_LV_LO_CT_UP.Ofst3_S,
    OFST_LV_UP_CT_LO.Ofst3_S, OFST_LV_UP_CT_UP.Ofst3_S);
  Param_AIW2.Y_VALID_UP = AICOLOR_ParamInterpolation(
      ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_Y_W2_VALID_UP,
      TBL_LV_LO_CT_UP.FW_AICOLOR_Y_W2_VALID_UP,
      TBL_LV_UP_CT_LO.FW_AICOLOR_Y_W2_VALID_UP,
      TBL_LV_UP_CT_UP.FW_AICOLOR_Y_W2_VALID_UP);
  Param_AIW2.Y_VALID_LO = AICOLOR_ParamInterpolation(
      ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_Y_W2_VALID_LO,
      TBL_LV_LO_CT_UP.FW_AICOLOR_Y_W2_VALID_LO,
      TBL_LV_UP_CT_LO.FW_AICOLOR_Y_W2_VALID_LO,
      TBL_LV_UP_CT_UP.FW_AICOLOR_Y_W2_VALID_LO);
  Param_AIW2.H_VALID_UP = AICOLOR_ParamInterpolation(
      ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_H_W2_VALID_UP,
      TBL_LV_LO_CT_UP.FW_AICOLOR_H_W2_VALID_UP,
      TBL_LV_UP_CT_LO.FW_AICOLOR_H_W2_VALID_UP,
      TBL_LV_UP_CT_UP.FW_AICOLOR_H_W2_VALID_UP);
  Param_AIW2.H_VALID_LO = AICOLOR_ParamInterpolation(
      ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_H_W2_VALID_LO,
      TBL_LV_LO_CT_UP.FW_AICOLOR_H_W2_VALID_LO,
      TBL_LV_UP_CT_LO.FW_AICOLOR_H_W2_VALID_LO,
      TBL_LV_UP_CT_UP.FW_AICOLOR_H_W2_VALID_LO);
  Param_AIW2.S_TH1 = AICOLOR_ParamInterpolation(
    ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_S_W2_TH1,
    TBL_LV_LO_CT_UP.FW_AICOLOR_S_W2_TH1, TBL_LV_UP_CT_LO.FW_AICOLOR_S_W2_TH1,
    TBL_LV_UP_CT_UP.FW_AICOLOR_S_W2_TH1);
  Param_AIW2.S_TH2 = AICOLOR_ParamInterpolation(
    ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_S_W2_TH2,
    TBL_LV_LO_CT_UP.FW_AICOLOR_S_W2_TH2, TBL_LV_UP_CT_LO.FW_AICOLOR_S_W2_TH2,
    TBL_LV_UP_CT_UP.FW_AICOLOR_S_W2_TH2);
  Param_AIW2.Y_CONSTRAINT_DIST = AICOLOR_ParamInterpolation(
      ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_RSV_02,
      TBL_LV_LO_CT_UP.FW_AICOLOR_RSV_02, TBL_LV_UP_CT_LO.FW_AICOLOR_RSV_02,
      TBL_LV_UP_CT_UP.FW_AICOLOR_RSV_02);
  Param_AIW2.H_CONSTRAINT_DIST = AICOLOR_ParamInterpolation(
      ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_RSV_05,
      TBL_LV_LO_CT_UP.FW_AICOLOR_RSV_05, TBL_LV_UP_CT_LO.FW_AICOLOR_RSV_05,
      TBL_LV_UP_CT_UP.FW_AICOLOR_RSV_05);
  AICOLOR_LOG_IF(AICOLORdebug, "[%s()] AIW2 InOutGenerating\n", __FUNCTION__);
}

void InterFWAICOLOR_DB_W3(PARAM_AIWINDOW& Param_AIW3,
                              ISP_AICOLOR_CSMCS_OUT& csmcs_out,
                              const double* ratio_list,
                              const TARGET_MODE_EN* tgt_en,
                              const isp_fwaicolor_Param& TBL_LV_LO_CT_LO,
                              const isp_fwaicolor_Param& TBL_LV_LO_CT_UP,
                              const isp_fwaicolor_Param& TBL_LV_UP_CT_LO,
                              const isp_fwaicolor_Param& TBL_LV_UP_CT_UP) {
  YHS_OFFSET OFST_LV_LO_CT_LO = {};
  YHS_OFFSET OFST_LV_LO_CT_UP = {};
  YHS_OFFSET OFST_LV_UP_CT_LO = {};
  YHS_OFFSET OFST_LV_UP_CT_UP = {};

  int32_t y_tgt_en, h_tgt_en, s_tgt_en;
  int32_t y_max_ofst, h_max_ofst, s_max_ofst;
  y_tgt_en = Param_AIW3.TGT_EN_Y = tgt_en->w3_y_tgt_en;
  h_tgt_en = Param_AIW3.TGT_EN_H = tgt_en->w3_h_tgt_en;
  s_tgt_en = Param_AIW3.TGT_EN_S = tgt_en->w3_s_tgt_en;

  OFST_LV_LO_CT_LO.Ofst1_H = (TBL_LV_LO_CT_LO.FW_AICOLOR_RSV_09 >> 24) & 0xFF;
  OFST_LV_LO_CT_LO.Ofst2_H = (TBL_LV_LO_CT_LO.FW_AICOLOR_RSV_09 >> 16) & 0xFF;
  OFST_LV_LO_CT_LO.Ofst3_H =  TBL_LV_LO_CT_LO.FW_AICOLOR_H_W3_OFFSET;
  OFST_LV_LO_CT_LO.Ofst4_H = (TBL_LV_LO_CT_LO.FW_AICOLOR_RSV_09 >> 8) & 0xFF;;
  OFST_LV_LO_CT_LO.Ofst5_H =  TBL_LV_LO_CT_LO.FW_AICOLOR_RSV_09 & 0xFF;
  OFST_LV_LO_CT_LO.PosStr_L = (TBL_LV_LO_CT_LO.FW_AICOLOR_RSV_12 >> 24)& 0xFF;
  OFST_LV_LO_CT_LO.PosStr_H = (TBL_LV_LO_CT_LO.FW_AICOLOR_RSV_12 >> 16)& 0xFF;
  OFST_LV_LO_CT_LO.NegStr_L = (TBL_LV_LO_CT_LO.FW_AICOLOR_RSV_12 >> 8)& 0xFF;
  OFST_LV_LO_CT_LO.NegStr_H =  TBL_LV_LO_CT_LO.FW_AICOLOR_RSV_12 & 0xFF;

  OFST_LV_LO_CT_UP.Ofst1_H = (TBL_LV_LO_CT_UP.FW_AICOLOR_RSV_09 >> 24) & 0xFF;
  OFST_LV_LO_CT_UP.Ofst2_H = (TBL_LV_LO_CT_UP.FW_AICOLOR_RSV_09 >> 16) & 0xFF;
  OFST_LV_LO_CT_UP.Ofst3_H =  TBL_LV_LO_CT_UP.FW_AICOLOR_H_W3_OFFSET;
  OFST_LV_LO_CT_UP.Ofst4_H = (TBL_LV_LO_CT_UP.FW_AICOLOR_RSV_09 >> 8) & 0xFF;;
  OFST_LV_LO_CT_UP.Ofst5_H =  TBL_LV_LO_CT_UP.FW_AICOLOR_RSV_09 & 0xFF;
  OFST_LV_LO_CT_UP.PosStr_L = (TBL_LV_LO_CT_UP.FW_AICOLOR_RSV_12 >> 24)& 0xFF;
  OFST_LV_LO_CT_UP.PosStr_H = (TBL_LV_LO_CT_UP.FW_AICOLOR_RSV_12 >> 16)& 0xFF;
  OFST_LV_LO_CT_UP.NegStr_L = (TBL_LV_LO_CT_UP.FW_AICOLOR_RSV_12 >> 8)& 0xFF;
  OFST_LV_LO_CT_UP.NegStr_H =  TBL_LV_LO_CT_UP.FW_AICOLOR_RSV_12 & 0xFF;

  OFST_LV_UP_CT_LO.Ofst1_H = (TBL_LV_UP_CT_LO.FW_AICOLOR_RSV_09 >> 24) & 0xFF;
  OFST_LV_UP_CT_LO.Ofst2_H = (TBL_LV_UP_CT_LO.FW_AICOLOR_RSV_09 >> 16) & 0xFF;
  OFST_LV_UP_CT_LO.Ofst3_H =  TBL_LV_UP_CT_LO.FW_AICOLOR_H_W3_OFFSET;
  OFST_LV_UP_CT_LO.Ofst4_H = (TBL_LV_UP_CT_LO.FW_AICOLOR_RSV_09 >> 8) & 0xFF;;
  OFST_LV_UP_CT_LO.Ofst5_H =  TBL_LV_UP_CT_LO.FW_AICOLOR_RSV_09 & 0xFF;
  OFST_LV_UP_CT_LO.PosStr_L = (TBL_LV_UP_CT_LO.FW_AICOLOR_RSV_12 >> 24)& 0xFF;
  OFST_LV_UP_CT_LO.PosStr_H = (TBL_LV_UP_CT_LO.FW_AICOLOR_RSV_12 >> 16)& 0xFF;
  OFST_LV_UP_CT_LO.NegStr_L = (TBL_LV_UP_CT_LO.FW_AICOLOR_RSV_12 >> 8)& 0xFF;
  OFST_LV_UP_CT_LO.NegStr_H =  TBL_LV_UP_CT_LO.FW_AICOLOR_RSV_12 & 0xFF;

  OFST_LV_UP_CT_UP.Ofst1_H = (TBL_LV_UP_CT_UP.FW_AICOLOR_RSV_09 >> 24) & 0xFF;
  OFST_LV_UP_CT_UP.Ofst2_H = (TBL_LV_UP_CT_UP.FW_AICOLOR_RSV_09 >> 16) & 0xFF;
  OFST_LV_UP_CT_UP.Ofst3_H =  TBL_LV_UP_CT_UP.FW_AICOLOR_H_W3_OFFSET;
  OFST_LV_UP_CT_UP.Ofst4_H = (TBL_LV_UP_CT_UP.FW_AICOLOR_RSV_09 >> 8) & 0xFF;;
  OFST_LV_UP_CT_UP.Ofst5_H =  TBL_LV_UP_CT_UP.FW_AICOLOR_RSV_09 & 0xFF;
  OFST_LV_UP_CT_UP.PosStr_L = (TBL_LV_UP_CT_UP.FW_AICOLOR_RSV_12 >> 24)& 0xFF;
  OFST_LV_UP_CT_UP.PosStr_H = (TBL_LV_UP_CT_UP.FW_AICOLOR_RSV_12 >> 16)& 0xFF;
  OFST_LV_UP_CT_UP.NegStr_L = (TBL_LV_UP_CT_UP.FW_AICOLOR_RSV_12 >> 8)& 0xFF;
  OFST_LV_UP_CT_UP.NegStr_H =  TBL_LV_UP_CT_UP.FW_AICOLOR_RSV_12 & 0xFF;

  Param_AIW3.Y_RATIO = AICOLOR_ParamInterpolation(
  ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_Y_W3_RATIO,
  TBL_LV_LO_CT_UP.FW_AICOLOR_Y_W3_RATIO, TBL_LV_UP_CT_LO.FW_AICOLOR_Y_W3_RATIO,
  TBL_LV_UP_CT_UP.FW_AICOLOR_Y_W3_RATIO);
  Param_AIW3.H_RATIO = AICOLOR_ParamInterpolation(
  ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_H_W3_RATIO,
  TBL_LV_LO_CT_UP.FW_AICOLOR_H_W3_RATIO, TBL_LV_UP_CT_LO.FW_AICOLOR_H_W3_RATIO,
  TBL_LV_UP_CT_UP.FW_AICOLOR_H_W3_RATIO);
  Param_AIW3.S_RATIO = AICOLOR_ParamInterpolation(
  ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_S_W3_RATIO,
  TBL_LV_LO_CT_UP.FW_AICOLOR_S_W3_RATIO, TBL_LV_UP_CT_LO.FW_AICOLOR_S_W3_RATIO,
  TBL_LV_UP_CT_UP.FW_AICOLOR_S_W3_RATIO);
  Param_AIW3.Y_RATIO_LO = AICOLOR_ParamInterpolation(
      ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_Y_W3_RATIO_LO,
      TBL_LV_LO_CT_UP.FW_AICOLOR_Y_W3_RATIO_LO,
      TBL_LV_UP_CT_LO.FW_AICOLOR_Y_W3_RATIO_LO,
      TBL_LV_UP_CT_UP.FW_AICOLOR_Y_W3_RATIO_LO);
  Param_AIW3.H_RATIO_LO = AICOLOR_ParamInterpolation(
      ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_H_W3_RATIO_LO,
      TBL_LV_LO_CT_UP.FW_AICOLOR_H_W3_RATIO_LO,
      TBL_LV_UP_CT_LO.FW_AICOLOR_H_W3_RATIO_LO,
      TBL_LV_UP_CT_UP.FW_AICOLOR_H_W3_RATIO_LO);
  Param_AIW3.S_RATIO_LO = AICOLOR_ParamInterpolation(
      ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_S_W3_RATIO_LO,
      TBL_LV_LO_CT_UP.FW_AICOLOR_S_W3_RATIO_LO,
      TBL_LV_UP_CT_LO.FW_AICOLOR_S_W3_RATIO_LO,
      TBL_LV_UP_CT_UP.FW_AICOLOR_S_W3_RATIO_LO);
  if (En_YHS_Target) {
    OFST_LV_LO_CT_LO.Tgt_Y = OFST_LV_LO_CT_UP.Tgt_Y =
    OFST_LV_UP_CT_LO.Tgt_Y = OFST_LV_UP_CT_UP.Tgt_Y =
    (W3_Y_Target < 255) ? W3_Y_Target : 255;
    OFST_LV_LO_CT_LO.Tgt_H = OFST_LV_LO_CT_UP.Tgt_H =
    OFST_LV_UP_CT_LO.Tgt_H = OFST_LV_UP_CT_UP.Tgt_H =
    (W3_H_Target < 360) ? W3_H_Target : 360;
    OFST_LV_LO_CT_LO.Tgt_S = OFST_LV_LO_CT_UP.Tgt_S =
    OFST_LV_UP_CT_LO.Tgt_S = OFST_LV_UP_CT_UP.Tgt_S =
    (W3_S_Target < 128) ? W3_S_Target : 128;
  } else {  // Assign Y Target from DB
    OFST_LV_LO_CT_LO.Tgt_Y = TBL_LV_LO_CT_LO.FW_AICOLOR_Y_TARGET_W3;
    OFST_LV_LO_CT_UP.Tgt_Y = TBL_LV_LO_CT_UP.FW_AICOLOR_Y_TARGET_W3;
    OFST_LV_UP_CT_LO.Tgt_Y = TBL_LV_UP_CT_LO.FW_AICOLOR_Y_TARGET_W3;
    OFST_LV_UP_CT_UP.Tgt_Y = TBL_LV_UP_CT_UP.FW_AICOLOR_Y_TARGET_W3;
    OFST_LV_LO_CT_LO.Tgt_H = TBL_LV_LO_CT_LO.FW_AICOLOR_H_TARGET_W3;
    OFST_LV_LO_CT_UP.Tgt_H = TBL_LV_LO_CT_UP.FW_AICOLOR_H_TARGET_W3;
    OFST_LV_UP_CT_LO.Tgt_H = TBL_LV_UP_CT_LO.FW_AICOLOR_H_TARGET_W3;
    OFST_LV_UP_CT_UP.Tgt_H = TBL_LV_UP_CT_UP.FW_AICOLOR_H_TARGET_W3;
    OFST_LV_LO_CT_LO.Tgt_S = TBL_LV_LO_CT_LO.FW_AICOLOR_S_TARGET_W3;
    OFST_LV_LO_CT_UP.Tgt_S = TBL_LV_LO_CT_UP.FW_AICOLOR_S_TARGET_W3;
    OFST_LV_UP_CT_LO.Tgt_S = TBL_LV_UP_CT_LO.FW_AICOLOR_S_TARGET_W3;
    OFST_LV_UP_CT_UP.Tgt_S = TBL_LV_UP_CT_UP.FW_AICOLOR_S_TARGET_W3;
  }

  y_max_ofst = AICOLOR_ParamInterpolation(
    ratio_list, 0, 0, 0, 0);  // TBL_LV_LO_CT_LO.FW_AICOLOR_Y_OFST_W3_MAX,
      // TBL_LV_LO_CT_UP.FW_AICOLOR_Y_OFST_W3_MAX,
      // TBL_LV_UP_CT_LO.FW_AICOLOR_Y_OFST_W3_MAX,
      // TBL_LV_UP_CT_UP.FW_AICOLOR_Y_OFST_W3_MAX);
  h_max_ofst = AICOLOR_ParamInterpolation(
    ratio_list, 10, 10, 10, 10);  // TBL_LV_LO_CT_LO.FW_AICOLOR_H_OFST_W3_MAX,
      // TBL_LV_LO_CT_UP.FW_AICOLOR_H_OFST_W3_MAX,
      // TBL_LV_UP_CT_LO.FW_AICOLOR_H_OFST_W3_MAX,
      // TBL_LV_UP_CT_UP.FW_AICOLOR_H_OFST_W3_MAX);
  s_max_ofst = AICOLOR_ParamInterpolation(
    ratio_list, 20, 20, 20, 20);  // TBL_LV_LO_CT_LO.FW_AICOLOR_S_OFST_W3_MAX,
      // TBL_LV_LO_CT_UP.FW_AICOLOR_S_OFST_W3_MAX,
      // TBL_LV_UP_CT_LO.FW_AICOLOR_S_OFST_W3_MAX,
      // TBL_LV_UP_CT_UP.FW_AICOLOR_S_OFST_W3_MAX);

  Calculate_YH_Offset(
    OFST_LV_LO_CT_LO.Tgt_Y, csmcs_out.w3_yhs_bound.SRC_Y, y_tgt_en, y_max_ofst,
    &OFST_LV_LO_CT_LO.Ofst_Y, TBL_LV_LO_CT_LO.FW_AICOLOR_Y_W3_OFFSET);
  Calculate_YH_Offset(
    OFST_LV_LO_CT_UP.Tgt_Y, csmcs_out.w3_yhs_bound.SRC_Y, y_tgt_en, y_max_ofst,
    &OFST_LV_LO_CT_UP.Ofst_Y, TBL_LV_LO_CT_UP.FW_AICOLOR_Y_W3_OFFSET);
  Calculate_YH_Offset(
    OFST_LV_UP_CT_LO.Tgt_Y, csmcs_out.w3_yhs_bound.SRC_Y, y_tgt_en, y_max_ofst,
    &OFST_LV_UP_CT_LO.Ofst_Y, TBL_LV_UP_CT_LO.FW_AICOLOR_Y_W3_OFFSET);
  Calculate_YH_Offset(
    OFST_LV_UP_CT_UP.Tgt_Y, csmcs_out.w3_yhs_bound.SRC_Y, y_tgt_en, y_max_ofst,
    &OFST_LV_UP_CT_UP.Ofst_Y, TBL_LV_UP_CT_UP.FW_AICOLOR_Y_W3_OFFSET);
  Calculate_YH_Offset(
    OFST_LV_LO_CT_LO.Tgt_H, csmcs_out.w3_yhs_bound.SRC_H, h_tgt_en, h_max_ofst,
    &OFST_LV_LO_CT_LO.Ofst3_H, TBL_LV_LO_CT_LO.FW_AICOLOR_H_W3_OFFSET);
  Calculate_YH_Offset(
    OFST_LV_LO_CT_UP.Tgt_H, csmcs_out.w3_yhs_bound.SRC_H, h_tgt_en, h_max_ofst,
    &OFST_LV_LO_CT_UP.Ofst3_H, TBL_LV_LO_CT_UP.FW_AICOLOR_H_W3_OFFSET);
  Calculate_YH_Offset(
    OFST_LV_UP_CT_LO.Tgt_H, csmcs_out.w3_yhs_bound.SRC_H, h_tgt_en, h_max_ofst,
    &OFST_LV_UP_CT_LO.Ofst3_H, TBL_LV_UP_CT_LO.FW_AICOLOR_H_W3_OFFSET);
  Calculate_YH_Offset(
    OFST_LV_UP_CT_UP.Tgt_H, csmcs_out.w3_yhs_bound.SRC_H, h_tgt_en, h_max_ofst,
    &OFST_LV_UP_CT_UP.Ofst3_H, TBL_LV_UP_CT_UP.FW_AICOLOR_H_W3_OFFSET);
  Calculate_S_Offset(
    OFST_LV_LO_CT_LO.Tgt_S, csmcs_out.w3_yhs_bound.SRC_S, s_tgt_en, s_max_ofst,
    &OFST_LV_LO_CT_LO, TBL_LV_LO_CT_LO.FW_AICOLOR_S_W3_OFFSET1,
    TBL_LV_LO_CT_LO.FW_AICOLOR_S_W3_OFFSET2,
    TBL_LV_LO_CT_LO.FW_AICOLOR_S_W3_OFFSET3);
  Calculate_S_Offset(
    OFST_LV_LO_CT_UP.Tgt_S, csmcs_out.w3_yhs_bound.SRC_S, s_tgt_en, s_max_ofst,
    &OFST_LV_LO_CT_UP, TBL_LV_LO_CT_UP.FW_AICOLOR_S_W3_OFFSET1,
    TBL_LV_LO_CT_UP.FW_AICOLOR_S_W3_OFFSET2,
    TBL_LV_LO_CT_UP.FW_AICOLOR_S_W3_OFFSET3);
  Calculate_S_Offset(
    OFST_LV_UP_CT_LO.Tgt_S, csmcs_out.w3_yhs_bound.SRC_S, s_tgt_en, s_max_ofst,
    &OFST_LV_UP_CT_LO, TBL_LV_UP_CT_LO.FW_AICOLOR_S_W3_OFFSET1,
    TBL_LV_UP_CT_LO.FW_AICOLOR_S_W3_OFFSET2,
    TBL_LV_UP_CT_LO.FW_AICOLOR_S_W3_OFFSET3);
  Calculate_S_Offset(
    OFST_LV_UP_CT_UP.Tgt_S, csmcs_out.w3_yhs_bound.SRC_S, s_tgt_en, s_max_ofst,
    &OFST_LV_UP_CT_UP, TBL_LV_UP_CT_UP.FW_AICOLOR_S_W3_OFFSET1,
    TBL_LV_UP_CT_UP.FW_AICOLOR_S_W3_OFFSET2,
    TBL_LV_UP_CT_UP.FW_AICOLOR_S_W3_OFFSET3);

  Param_AIW3.Y_OFFSET = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.Ofst_Y, OFST_LV_LO_CT_UP.Ofst_Y,
    OFST_LV_UP_CT_LO.Ofst_Y, OFST_LV_UP_CT_UP.Ofst_Y);
  Param_AIW3.H_OFFSET1 = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.Ofst1_H, OFST_LV_LO_CT_UP.Ofst1_H,
    OFST_LV_UP_CT_LO.Ofst1_H, OFST_LV_UP_CT_UP.Ofst1_H);
  Param_AIW3.H_OFFSET2 = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.Ofst2_H, OFST_LV_LO_CT_UP.Ofst2_H,
    OFST_LV_UP_CT_LO.Ofst2_H, OFST_LV_UP_CT_UP.Ofst2_H);
  Param_AIW3.H_OFFSET3 = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.Ofst3_H, OFST_LV_LO_CT_UP.Ofst3_H,
    OFST_LV_UP_CT_LO.Ofst3_H, OFST_LV_UP_CT_UP.Ofst3_H);
  Param_AIW3.H_OFFSET4 = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.Ofst4_H, OFST_LV_LO_CT_UP.Ofst4_H,
    OFST_LV_UP_CT_LO.Ofst4_H, OFST_LV_UP_CT_UP.Ofst4_H);
  Param_AIW3.H_OFFSET5 = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.Ofst5_H, OFST_LV_LO_CT_UP.Ofst5_H,
    OFST_LV_UP_CT_LO.Ofst5_H, OFST_LV_UP_CT_UP.Ofst5_H);
  Param_AIW3.Y_TARGET = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.Tgt_Y, OFST_LV_LO_CT_UP.Tgt_Y,
    OFST_LV_UP_CT_LO.Tgt_Y, OFST_LV_UP_CT_UP.Tgt_Y);
  Param_AIW3.H_TARGET = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.Tgt_H, OFST_LV_LO_CT_UP.Tgt_H,
    OFST_LV_UP_CT_LO.Tgt_H, OFST_LV_UP_CT_UP.Tgt_H);
  Param_AIW3.S_TARGET = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.Tgt_S, OFST_LV_LO_CT_UP.Tgt_S,
    OFST_LV_UP_CT_LO.Tgt_S, OFST_LV_UP_CT_UP.Tgt_S);
  Param_AIW3.POS_L = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.PosStr_L, OFST_LV_LO_CT_UP.PosStr_L,
    OFST_LV_UP_CT_LO.PosStr_L, OFST_LV_UP_CT_UP.PosStr_L);
  Param_AIW3.POS_H = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.PosStr_H, OFST_LV_LO_CT_UP.PosStr_H,
    OFST_LV_UP_CT_LO.PosStr_H, OFST_LV_UP_CT_UP.PosStr_H);
  Param_AIW3.NEG_L = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.NegStr_L, OFST_LV_LO_CT_UP.NegStr_L,
    OFST_LV_UP_CT_LO.NegStr_L, OFST_LV_UP_CT_UP.NegStr_L);
  Param_AIW3.NEG_H = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.NegStr_H, OFST_LV_LO_CT_UP.NegStr_H,
    OFST_LV_UP_CT_LO.NegStr_H, OFST_LV_UP_CT_UP.NegStr_H);
  Param_AIW3.S_OFFSET1 = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.Ofst1_S, OFST_LV_LO_CT_UP.Ofst1_S,
    OFST_LV_UP_CT_LO.Ofst1_S, OFST_LV_UP_CT_UP.Ofst1_S);
  Param_AIW3.S_OFFSET2 = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.Ofst2_S, OFST_LV_LO_CT_UP.Ofst2_S,
    OFST_LV_UP_CT_LO.Ofst2_S, OFST_LV_UP_CT_UP.Ofst2_S);
  Param_AIW3.S_OFFSET3 = AICOLOR_ParamInterpolation(
    ratio_list, OFST_LV_LO_CT_LO.Ofst3_S, OFST_LV_LO_CT_UP.Ofst3_S,
    OFST_LV_UP_CT_LO.Ofst3_S, OFST_LV_UP_CT_UP.Ofst3_S);
  Param_AIW3.Y_VALID_UP = AICOLOR_ParamInterpolation(
      ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_Y_W3_VALID_UP,
      TBL_LV_LO_CT_UP.FW_AICOLOR_Y_W3_VALID_UP,
      TBL_LV_UP_CT_LO.FW_AICOLOR_Y_W3_VALID_UP,
      TBL_LV_UP_CT_UP.FW_AICOLOR_Y_W3_VALID_UP);
  Param_AIW3.Y_VALID_LO = AICOLOR_ParamInterpolation(
      ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_Y_W3_VALID_LO,
      TBL_LV_LO_CT_UP.FW_AICOLOR_Y_W3_VALID_LO,
      TBL_LV_UP_CT_LO.FW_AICOLOR_Y_W3_VALID_LO,
      TBL_LV_UP_CT_UP.FW_AICOLOR_Y_W3_VALID_LO);
  Param_AIW3.H_VALID_UP = AICOLOR_ParamInterpolation(
      ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_H_W3_VALID_UP,
      TBL_LV_LO_CT_UP.FW_AICOLOR_H_W3_VALID_UP,
      TBL_LV_UP_CT_LO.FW_AICOLOR_H_W3_VALID_UP,
      TBL_LV_UP_CT_UP.FW_AICOLOR_H_W3_VALID_UP);
  Param_AIW3.H_VALID_LO = AICOLOR_ParamInterpolation(
      ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_H_W3_VALID_LO,
      TBL_LV_LO_CT_UP.FW_AICOLOR_H_W3_VALID_LO,
      TBL_LV_UP_CT_LO.FW_AICOLOR_H_W3_VALID_LO,
      TBL_LV_UP_CT_UP.FW_AICOLOR_H_W3_VALID_LO);
  Param_AIW3.S_TH1 = AICOLOR_ParamInterpolation(
    ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_S_W3_TH1,
    TBL_LV_LO_CT_UP.FW_AICOLOR_S_W3_TH1, TBL_LV_UP_CT_LO.FW_AICOLOR_S_W3_TH1,
    TBL_LV_UP_CT_UP.FW_AICOLOR_S_W3_TH1);
  Param_AIW3.S_TH2 = AICOLOR_ParamInterpolation(
    ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_S_W3_TH2,
    TBL_LV_LO_CT_UP.FW_AICOLOR_S_W3_TH2, TBL_LV_UP_CT_LO.FW_AICOLOR_S_W3_TH2,
    TBL_LV_UP_CT_UP.FW_AICOLOR_S_W3_TH2);
  Param_AIW3.Y_CONSTRAINT_DIST = AICOLOR_ParamInterpolation(
      ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_RSV_03,
      TBL_LV_LO_CT_UP.FW_AICOLOR_RSV_03, TBL_LV_UP_CT_LO.FW_AICOLOR_RSV_03,
      TBL_LV_UP_CT_UP.FW_AICOLOR_RSV_03);
  Param_AIW3.H_CONSTRAINT_DIST = AICOLOR_ParamInterpolation(
      ratio_list, TBL_LV_LO_CT_LO.FW_AICOLOR_RSV_06,
      TBL_LV_LO_CT_UP.FW_AICOLOR_RSV_06, TBL_LV_UP_CT_LO.FW_AICOLOR_RSV_06,
      TBL_LV_UP_CT_UP.FW_AICOLOR_RSV_06);
  AICOLOR_LOG_IF(AICOLORdebug, "[%s()] AIW3 InOutGenerating\n", __FUNCTION__);
}

/*
 * This function do the interpolation in DB params of csmcso mode and calculate
 * the last hw registers.
 * Where input includes SmoothColor parameter, 4 color tbl , calculate result
 * and IIR_EN
 */
void InterFWAICOLOR_DB_CSMCSO(ISP_INTERPOLATION_AICOLOR_PARAM_T& Param,
                              ISP_AICOLOR_CSMCS_OUT& csmcs_out,
                              const isp_fwaicolor_Param& TBL_LV_LO_CT_LO,
                              const isp_fwaicolor_Param& TBL_LV_LO_CT_UP,
                              const isp_fwaicolor_Param& TBL_LV_UP_CT_LO,
                              const isp_fwaicolor_Param& TBL_LV_UP_CT_UP,
                              mtk_img_uapi_regmap_raw_csmc& rwAICOLOR_PRV,
                              bool IIR_EN, PARAM_AIWINDOW& Param_AIW1,
                              PARAM_AIWINDOW& Param_AIW2,
                              PARAM_AIWINDOW& Param_AIW3) {
  AICOLOR_LOG_IF(AICOLORdebug, "[%s()] Start! \n", __FUNCTION__);
  uint32_t i = 0;
  bool is_capture = (Param.is_capture | Param.is_first_time);
  uint32_t real_mired = Param.real_mired;       // Real Mired CT
  uint32_t upper_mired = Param.upper_mired;     // Upper Mired CT
  uint32_t lower_mired = Param.lower_mired;     // Lower Mired CT
  int32_t real_lv = Param.real_lv;              // Real LV
  int32_t upper_lv = Param.upper_lv;            // Upper LV
  int32_t lower_lv = Param.lower_lv;            // Lower LV
  uint32_t y_spd = Param.y_spd;                 // IIR LUMA SPEED
  uint32_t h_spd = Param.h_spd;                 // IIR HUE SPEED
  uint32_t s_spd = Param.s_spd;                 // IIR SAT SPEED
  uint32_t w1_interpolation_mode = Param.w1_interpolation_mode;
  uint32_t w2_interpolation_mode = Param.w2_interpolation_mode;
  uint32_t w3_interpolation_mode = Param.w3_interpolation_mode;
  WINDOW AIW1 = {};
  WINDOW AIW2 = {};
  WINDOW AIW3 = {};
  MIN_WGT *minwgt = &Param.min_wgt_param;

  TARGET_MODE_EN *tgt_en = &Param.tgt_en;
  VAICOLOR_TGT_OFST_INFO *tgt_ofst_prv = Param.tgt_ofst_prv;
  VAICOLOR_TGT_OFST_PARAM* tgt_ofst_param = &Param.tgt_ofst_param;

  AICOLOR_LOG_IF(AICOLORdebug,
      "[%s()] real_mired = %d, upper_mired = %d, "
      "lower_mired = %d, real_lv = %d, upper_lv = %d, lower_lv = %d\n",
      __FUNCTION__, real_mired, upper_mired, lower_mired, real_lv,
      upper_lv, lower_lv);
  double ratio_list[4] = {0};
  AICOLOR_RatioCalc(ratio_list, real_mired, upper_mired, lower_mired,
                    real_lv, upper_lv, lower_lv);
  if (w1_interpolation_mode == 1) {
    InterFWAICOLOR_DB_W1(Param_AIW1, csmcs_out, ratio_list, tgt_en,
                                  tgt_ofst_prv, tgt_ofst_param,
                                  TBL_LV_LO_CT_LO, TBL_LV_LO_CT_UP,
                                  TBL_LV_UP_CT_LO, TBL_LV_UP_CT_UP);
    In_Out_Generating_CSMCSO(AIW1, Param_AIW1, csmcs_out.w1_yhs_bound, minwgt);
  }

  if (w2_interpolation_mode == 1) {
    InterFWAICOLOR_DB_W2(Param_AIW2, csmcs_out, ratio_list, tgt_en,
                                  TBL_LV_LO_CT_LO, TBL_LV_LO_CT_UP,
                                  TBL_LV_UP_CT_LO, TBL_LV_UP_CT_UP);
    In_Out_Generating_CSMCSO(AIW2, Param_AIW2, csmcs_out.w2_yhs_bound, minwgt);
  }

  if (w3_interpolation_mode == 1) {
    InterFWAICOLOR_DB_W3(Param_AIW3, csmcs_out, ratio_list, tgt_en,
                                  TBL_LV_LO_CT_LO, TBL_LV_LO_CT_UP,
                                  TBL_LV_UP_CT_LO, TBL_LV_UP_CT_UP);
    In_Out_Generating_CSMCSO(AIW3, Param_AIW3, csmcs_out.w3_yhs_bound, minwgt);
  }
  // Write Final FWAICOLOR TBL to rwAICOLOR_PRV
  Write_Final_FWAICOLOR_TBL(w1_interpolation_mode, w2_interpolation_mode,
                            w3_interpolation_mode, 1, AIW1, AIW2, AIW3,
                            rwAICOLOR_PRV);
  AICOLOR_LOG_IF(AICOLORdebug, "[%s()] Finish! \n", __FUNCTION__);
}

/*
 * This function do Input points, Slope Generating
 * Step 1. H/Y/S WgtLS, WgtUS Interpolation
 * Step 2. H/Y/S Input[i] i=0~6 Interpolation
 * Step 3. Get wd H/Y/S Otput[i] i=1~5
 * Step 4. Get wd H/Y/S Slope[i] i=0~5
 */
void In_Slope_Generating_MANUAL(double* ratio_list, WINDOW& wd,
                                WINDOW& wd_LvLoMiredLo,
                                WINDOW& wd_LvLoMiredUp,
                                WINDOW& wd_LvUpMiredLo,
                                WINDOW& wd_LvUpMiredUp) {
  int32_t i = 0;
  // Step 1. H/Y/S WgtLS, WgtUS Interpolation
  wd.H.WgtLS = AICOLOR_ParamInterpolation(ratio_list, wd_LvLoMiredLo.H.WgtLS,
                                          wd_LvLoMiredUp.H.WgtLS,
                                          wd_LvUpMiredLo.H.WgtLS,
                                          wd_LvUpMiredUp.H.WgtLS);
  wd.Y.WgtLS = AICOLOR_ParamInterpolation(ratio_list, wd_LvLoMiredLo.Y.WgtLS,
                                          wd_LvLoMiredUp.Y.WgtLS,
                                          wd_LvUpMiredLo.Y.WgtLS,
                                          wd_LvUpMiredUp.Y.WgtLS);
  wd.S.WgtLS = AICOLOR_ParamInterpolation(ratio_list, wd_LvLoMiredLo.S.WgtLS,
                                          wd_LvLoMiredUp.S.WgtLS,
                                          wd_LvUpMiredLo.S.WgtLS,
                                          wd_LvUpMiredUp.S.WgtLS);
  // wd H/Y/S WgtUS Interpolation
  wd.H.WgtUS = AICOLOR_ParamInterpolation(ratio_list, wd_LvLoMiredLo.H.WgtUS,
                                          wd_LvLoMiredUp.H.WgtUS,
                                          wd_LvUpMiredLo.H.WgtUS,
                                          wd_LvUpMiredUp.H.WgtUS);
  wd.Y.WgtUS = AICOLOR_ParamInterpolation(ratio_list, wd_LvLoMiredLo.Y.WgtUS,
                                          wd_LvLoMiredUp.Y.WgtUS,
                                          wd_LvUpMiredLo.Y.WgtUS,
                                          wd_LvUpMiredUp.Y.WgtUS);
  wd.S.WgtUS = AICOLOR_ParamInterpolation(ratio_list, wd_LvLoMiredLo.S.WgtUS,
                                          wd_LvLoMiredUp.S.WgtUS,
                                          wd_LvUpMiredLo.S.WgtUS,
                                          wd_LvUpMiredUp.S.WgtUS);
  // Step 2. H/Y/S Input[i] i=0~6 Interpolation
  for (i = 0; i < 7; i++) {
    wd.H.Input[i] = AICOLOR_ParamInterpolation(ratio_list,
                        wd_LvLoMiredLo.H.Input[i], wd_LvLoMiredUp.H.Input[i],
                        wd_LvUpMiredLo.H.Input[i], wd_LvUpMiredUp.H.Input[i]);
    wd.Y.Input[i] = AICOLOR_ParamInterpolation(ratio_list,
                        wd_LvLoMiredLo.Y.Input[i], wd_LvLoMiredUp.Y.Input[i],
                        wd_LvUpMiredLo.Y.Input[i], wd_LvUpMiredUp.Y.Input[i]);
    wd.S.Input[i] = AICOLOR_ParamInterpolation(ratio_list,
                        wd_LvLoMiredLo.S.Input[i], wd_LvLoMiredUp.S.Input[i],
                        wd_LvUpMiredLo.S.Input[i], wd_LvUpMiredUp.S.Input[i]);
  }
  Fill_Start_End_Point_MANUAL(wd_LvLoMiredLo, wd_LvLoMiredUp, wd_LvUpMiredLo,
                              wd_LvUpMiredUp, wd);
  // Step 3. Get wd H/Y/S Otput[i] i=1~5
  for (i = 0; i < 5; i++) {
    // get 4 Otput[i] i=1~5 from Otput[i+1] = Otput[i] +
    // (Input[i+1]-Input[i])*Slope[i]/128, then interpolate unique Otput[i]
    // i=1~5
    wd_LvLoMiredLo.H.Otput[i + 1] = wd_LvLoMiredLo.H.Otput[i] +
        (((wd_LvLoMiredLo.H.Input[i + 1] - wd_LvLoMiredLo.H.Input[i]) *
              wd_LvLoMiredLo.H.Slope[i] + 64) >> 7);
    wd_LvLoMiredLo.Y.Otput[i + 1] = wd_LvLoMiredLo.Y.Otput[i] +
        (((wd_LvLoMiredLo.Y.Input[i + 1] - wd_LvLoMiredLo.Y.Input[i]) *
              wd_LvLoMiredLo.Y.Slope[i] + 64) >> 7);
    wd_LvLoMiredLo.S.Otput[i + 1] = wd_LvLoMiredLo.S.Otput[i] +
        (((wd_LvLoMiredLo.S.Input[i + 1] - wd_LvLoMiredLo.S.Input[i]) *
              wd_LvLoMiredLo.S.Slope[i] + 64) >> 7);

    wd_LvLoMiredUp.H.Otput[i + 1] = wd_LvLoMiredUp.H.Otput[i] +
        (((wd_LvLoMiredUp.H.Input[i + 1] - wd_LvLoMiredUp.H.Input[i]) *
              wd_LvLoMiredUp.H.Slope[i] + 64) >> 7);
    wd_LvLoMiredUp.Y.Otput[i + 1] = wd_LvLoMiredUp.Y.Otput[i] +
        (((wd_LvLoMiredUp.Y.Input[i + 1] - wd_LvLoMiredUp.Y.Input[i]) *
              wd_LvLoMiredUp.Y.Slope[i] + 64) >> 7);
    wd_LvLoMiredUp.S.Otput[i + 1] = wd_LvLoMiredUp.S.Otput[i] +
        (((wd_LvLoMiredUp.S.Input[i + 1] - wd_LvLoMiredUp.S.Input[i]) *
              wd_LvLoMiredUp.S.Slope[i] + 64) >> 7);

    wd_LvUpMiredLo.H.Otput[i + 1] = wd_LvUpMiredLo.H.Otput[i] +
        (((wd_LvUpMiredLo.H.Input[i + 1] - wd_LvUpMiredLo.H.Input[i]) *
              wd_LvUpMiredLo.H.Slope[i] + 64) >> 7);
    wd_LvUpMiredLo.Y.Otput[i + 1] = wd_LvUpMiredLo.Y.Otput[i] +
        (((wd_LvUpMiredLo.Y.Input[i + 1] - wd_LvUpMiredLo.Y.Input[i]) *
              wd_LvUpMiredLo.Y.Slope[i] + 64) >> 7);
    wd_LvUpMiredLo.S.Otput[i + 1] = wd_LvUpMiredLo.S.Otput[i] +
        (((wd_LvUpMiredLo.S.Input[i + 1] - wd_LvUpMiredLo.S.Input[i]) *
              wd_LvUpMiredLo.S.Slope[i] + 64) >> 7);

    wd_LvUpMiredUp.H.Otput[i + 1] = wd_LvUpMiredUp.H.Otput[i] +
        (((wd_LvUpMiredUp.H.Input[i + 1] - wd_LvUpMiredUp.H.Input[i]) *
              wd_LvUpMiredUp.H.Slope[i] + 64) >> 7);
    wd_LvUpMiredUp.Y.Otput[i + 1] = wd_LvUpMiredUp.Y.Otput[i] +
        (((wd_LvUpMiredUp.Y.Input[i + 1] - wd_LvUpMiredUp.Y.Input[i]) *
              wd_LvUpMiredUp.Y.Slope[i] + 64) >> 7);
    wd_LvUpMiredUp.S.Otput[i + 1] = wd_LvUpMiredUp.S.Otput[i] +
        (((wd_LvUpMiredUp.S.Input[i + 1] - wd_LvUpMiredUp.S.Input[i]) *
              wd_LvUpMiredUp.S.Slope[i] + 64) >> 7);

    wd.H.Otput[i + 1] = AICOLOR_ParamInterpolation(ratio_list,
        wd_LvLoMiredLo.H.Otput[i + 1], wd_LvLoMiredUp.H.Otput[i + 1],
        wd_LvUpMiredLo.H.Otput[i + 1], wd_LvUpMiredUp.H.Otput[i + 1]);
    wd.Y.Otput[i + 1] = AICOLOR_ParamInterpolation(ratio_list,
        wd_LvLoMiredLo.Y.Otput[i + 1], wd_LvLoMiredUp.Y.Otput[i + 1],
        wd_LvUpMiredLo.Y.Otput[i + 1], wd_LvUpMiredUp.Y.Otput[i + 1]);
    wd.S.Otput[i + 1] = AICOLOR_ParamInterpolation(ratio_list,
        wd_LvLoMiredLo.S.Otput[i + 1], wd_LvLoMiredUp.S.Otput[i + 1],
        wd_LvUpMiredLo.S.Otput[i + 1], wd_LvUpMiredUp.S.Otput[i + 1]);
  }
  // Step 4. Get wd H/Y/S Slope[i] i=0~5
  // -------------------------------------------------------------------------
  // We have    : Otput[i+1] = Otput[i] + (Input[i+1] - Input[i])*Slope[i]/128
  // This means : Slope[i] = (Otput[i+1]-Otput[i])*128/(Input[i+1] - Input[i])
  // -------------------------------------------------------------------------
  for (i = 0; i < 6; i++) {
    if (wd.H.Input[i + 1] == wd.H.Input[i]) {  // to avoid divide zero
      wd.H.Slope[i] = 128;
    } else if (wd.H.Otput[i + 1] == wd.H.Otput[i]) {
      wd.H.Slope[i] = 0;
    } else {  // ((wd.H.Input[i+1] - wd.H.Input[i])>>1) for rounding
      wd.H.Slope[i] = (((wd.H.Otput[i + 1] - wd.H.Otput[i]) << 7) +
                      ((wd.H.Input[i + 1] - wd.H.Input[i]) >> 1)) /
                      (wd.H.Input[i + 1] - wd.H.Input[i]);}

    if (wd.Y.Input[i + 1] == wd.Y.Input[i]) {  // to avoid divide zero
      wd.Y.Slope[i] = 128;
    } else if (wd.Y.Otput[i + 1] == wd.Y.Otput[i]) {
      wd.Y.Slope[i] = 0;
    } else {  // ((wd.Y.Input[i+1] - wd.Y.Input[i])>>1) for rounding
      wd.Y.Slope[i] = (((wd.Y.Otput[i + 1] - wd.Y.Otput[i]) << 7) +
                      ((wd.Y.Input[i + 1] - wd.Y.Input[i]) >> 1)) /
                      (wd.Y.Input[i + 1] - wd.Y.Input[i]);}

    if (wd.S.Input[i + 1] == wd.S.Input[i]) {  // to avoid divide zero
      wd.S.Slope[i] = 128;
    } else if (wd.S.Otput[i + 1] == wd.S.Otput[i]) {
      wd.S.Slope[i] = 0;
    } else {  // ((wd.S.Input[i+1] - wd.S.Input[i])>>1) for rounding
      wd.S.Slope[i] = (((wd.S.Otput[i + 1] - wd.S.Otput[i]) << 7) +
                      ((wd.S.Input[i + 1] - wd.S.Input[i]) >> 1)) /
                      (wd.S.Input[i + 1] - wd.S.Input[i]);
    }

    wd.H.Slope[i] = CLIP(wd.H.Slope[i], 0, 255);  // clip 0~255
    wd.Y.Slope[i] = CLIP(wd.Y.Slope[i], 0, 255);  // clip 0~255
    wd.S.Slope[i] = CLIP(wd.S.Slope[i], 0, 255);  // clip 0~255
  }
}

/*
 * This function do the interpolation in DB params of manual mode
 * Where input includes SmoothColor parameter, 4 color tbl , calculate result
 * and IIR_EN
 */
void InterFWAICOLOR_DB_MANUAL(ISP_INTERPOLATION_AICOLOR_PARAM_T& Param,
                              const isp_fwaicolor_Param& TBL_LV_LO_CT_LO,
                              const isp_fwaicolor_Param& TBL_LV_LO_CT_UP,
                              const isp_fwaicolor_Param& TBL_LV_UP_CT_LO,
                              const isp_fwaicolor_Param& TBL_LV_UP_CT_UP,
                              mtk_img_uapi_regmap_raw_csmc& rwAICOLOR_PRV,
                              bool IIR_EN) {
  AICOLOR_LOG_IF(AICOLORdebug, "[%s()] Start! \n", __FUNCTION__);

  /*--- Initialize Parameter ---*/
  uint32_t i = 0;
  // True if iS.capture or iS.first_time
  bool is_capture = (Param.is_capture | Param.is_first_time);
  uint32_t real_mired = Param.real_mired;       // Real Mired CT
  uint32_t upper_mired = Param.upper_mired;     // Upper Mired CT
  uint32_t lower_mired = Param.lower_mired;     // Lower Mired CT
  int32_t real_lv = Param.real_lv;              // Real LV
  int32_t upper_lv = Param.upper_lv;            // Upper LV
  int32_t lower_lv = Param.lower_lv;            // Lower LV
  uint32_t y_spd = Param.y_spd;                 // IIR LUMA SPEED
  uint32_t h_spd = Param.h_spd;                 // IIR HUE SPEED
  uint32_t s_spd = Param.s_spd;                 // IIR SAT SPEED
  uint32_t w1_interpolation_mode = Param.w1_interpolation_mode;
  uint32_t w2_interpolation_mode = Param.w2_interpolation_mode;
  uint32_t w3_interpolation_mode = Param.w3_interpolation_mode;
  bool w1_assign_default = Param.w1_use_default;
  bool w2_assign_default = Param.w2_use_default;
  bool w3_assign_default = Param.w3_use_default;

  // Force mode = 2 for Preview/Video mode CSMCS stability
  if (!Param.is_capture) {
    if (w1_assign_default == true) {
      w1_interpolation_mode = 2;
    }
    if (w2_assign_default == true) {
      w2_interpolation_mode = 2;
    }
    if (w3_assign_default == true) {
      w3_interpolation_mode = 2;
    }
  }

  // 4 input table, tmp and final W1
  WINDOW W1_LvLoMiredLo = {};
  WINDOW W1_LvLoMiredUp = {};
  WINDOW W1_LvUpMiredLo = {};
  WINDOW W1_LvUpMiredUp = {};
  WINDOW W1 = {};
  WINDOW Final_W1 = {};

  // 4 input table, tmp and final W2
  WINDOW W2_LvLoMiredLo = {};
  WINDOW W2_LvLoMiredUp = {};
  WINDOW W2_LvUpMiredLo = {};
  WINDOW W2_LvUpMiredUp = {};
  WINDOW W2 = {};
  WINDOW Final_W2 = {};

  // 4 input table, tmp and final W3
  WINDOW W3_LvLoMiredLo = {};
  WINDOW W3_LvLoMiredUp = {};
  WINDOW W3_LvUpMiredLo = {};
  WINDOW W3_LvUpMiredUp = {};
  WINDOW W3 = {};
  WINDOW Final_W3 = {};

  // Read Previous FWAICOLOR TBL from rwAICOLOR_PRV
  Read_FWAICOLOR_TBL_Prv(Final_W1, Final_W2, Final_W3, rwAICOLOR_PRV);
  AICOLOR_LOG_IF(AICOLORdebug, "[%s()] TBL_LV_LO_CT_LO\n", __FUNCTION__);
  // Read Table : LV Lower CT Lower
  Read_FWAICOLOR_TBL_DB(W1_LvLoMiredLo, W2_LvLoMiredLo, W3_LvLoMiredLo,
                    TBL_LV_LO_CT_LO);
  AICOLOR_LOG_IF(AICOLORdebug, "[%s()] TBL_LV_LO_CT_UP\n", __FUNCTION__);
  // Read Table : LV Lower CT Upper
  Read_FWAICOLOR_TBL_DB(W1_LvLoMiredUp, W2_LvLoMiredUp, W3_LvLoMiredUp,
                    TBL_LV_LO_CT_UP);
  AICOLOR_LOG_IF(AICOLORdebug, "[%s()] TBL_LV_UP_CT_LO\n", __FUNCTION__);
  // Read Table : LV Upper CT Lower
  Read_FWAICOLOR_TBL_DB(W1_LvUpMiredLo, W2_LvUpMiredLo, W3_LvUpMiredLo,
                    TBL_LV_UP_CT_LO);
  AICOLOR_LOG_IF(AICOLORdebug, "[%s()] TBL_LV_UP_CT_UP\n", __FUNCTION__);
  // Read Table : LV Upper CT Upper
  Read_FWAICOLOR_TBL_DB(W1_LvUpMiredUp, W2_LvUpMiredUp, W3_LvUpMiredUp,
                    TBL_LV_UP_CT_UP);
  // interpolation ratio of {LV_LO_CT_LO, LV_LO_CT_UP, LV_UP_CT_LO, LV_UP_CT_UP}
  double ratio_list[4] = {0};
  AICOLOR_RatioCalc(ratio_list, real_mired, upper_mired, lower_mired,
                 real_lv, upper_lv, lower_lv);

  if (w1_interpolation_mode == 2) {
    // Generate w1 Input points, Slope
    In_Slope_Generating_MANUAL(ratio_list, W1, W1_LvLoMiredLo, W1_LvLoMiredUp,
                               W1_LvUpMiredLo, W1_LvUpMiredUp);

    if ((is_capture == true) || (IIR_EN == false) ||
      (w1_assign_default == true)) {
      for (i = 0; i < 7; i++) {
        Final_W1.H.Input[i] = W1.H.Input[i];  // Final W1
        Final_W1.Y.Input[i] = W1.Y.Input[i];  // Final W1
        Final_W1.S.Input[i] = W1.S.Input[i];  // Final W1
      }
      for (i = 0; i < 6; i++) {
        Final_W1.H.Slope[i] = W1.H.Slope[i];  // Final W1
        Final_W1.Y.Slope[i] = W1.Y.Slope[i];  // Final W1
        Final_W1.S.Slope[i] = W1.S.Slope[i];  // Final W1
      }
      Final_W1.H.WgtLS = W1.H.WgtLS;  // Final W1
      Final_W1.Y.WgtLS = W1.Y.WgtLS;  // Final W1
      Final_W1.S.WgtLS = W1.S.WgtLS;  // Final W1

      Final_W1.H.WgtUS = W1.H.WgtUS;  // Final W1
      Final_W1.Y.WgtUS = W1.Y.WgtUS;  // Final W1
      Final_W1.S.WgtUS = W1.S.WgtUS;  // Final W1

      if (w1_assign_default == true) {
        // Assign YSH bound and src for default value
        Param.w1_csmc_ysh_bnd_default.Y_UP
        = (Final_W1.Y.Input[6] + 2) >> 2;
        Param.w1_csmc_ysh_bnd_default.Y_LO
          = (Final_W1.Y.Input[0] + 2) >> 2;
        Param.w1_csmc_ysh_bnd_default.H_UP
          = (Final_W1.H.Input[6] * 360 + 512) >> 10;
        Param.w1_csmc_ysh_bnd_default.H_LO
          = (Final_W1.H.Input[0] * 360 + 512) >> 10;
        Param.w1_csmc_ysh_bnd_default.S_UP = Final_W1.S.Input[6];
        Param.w1_csmc_ysh_bnd_default.S_LO = Final_W1.S.Input[0];
        Param.w1_csmc_ysh_bnd_default.SRC_Y
          = (Final_W1.Y.Input[3] + 2) >> 2;
        Param.w1_csmc_ysh_bnd_default.SRC_H
          = (Final_W1.H.Input[3] * 360 + 512) >> 10;
        Param.w1_csmc_ysh_bnd_default.SRC_S = Final_W1.S.Input[3];
      }

    } else {
      for (i = 0; i < 7; i++) {
        Final_W1.H.Input[i] = AICOLOR_ParamIIR(Final_W1.H.Input[i],
                                               W1.H.Input[i], h_spd);
        Final_W1.Y.Input[i] = AICOLOR_ParamIIR(Final_W1.Y.Input[i],
                                               W1.Y.Input[i], y_spd);
        Final_W1.S.Input[i] = AICOLOR_ParamIIR(Final_W1.S.Input[i],
                                               W1.S.Input[i], s_spd);
      }
      for (i = 0; i < 6; i++) {
        Final_W1.H.Slope[i] = AICOLOR_ParamIIR(Final_W1.H.Slope[i],
                                               W1.H.Slope[i], h_spd);
        Final_W1.Y.Slope[i] = AICOLOR_ParamIIR(Final_W1.Y.Slope[i],
                                               W1.Y.Slope[i], y_spd);
        Final_W1.S.Slope[i] = AICOLOR_ParamIIR(Final_W1.S.Slope[i],
                                               W1.S.Slope[i], s_spd);
      }
      Final_W1.H.WgtLS = AICOLOR_ParamIIR(Final_W1.H.WgtLS, W1.H.WgtLS, h_spd);
      Final_W1.Y.WgtLS = AICOLOR_ParamIIR(Final_W1.Y.WgtLS, W1.Y.WgtLS, y_spd);
      Final_W1.S.WgtLS = AICOLOR_ParamIIR(Final_W1.S.WgtLS, W1.S.WgtLS, s_spd);

      Final_W1.H.WgtUS = AICOLOR_ParamIIR(Final_W1.H.WgtUS, W1.H.WgtUS, h_spd);
      Final_W1.Y.WgtUS = AICOLOR_ParamIIR(Final_W1.Y.WgtUS, W1.Y.WgtUS, y_spd);
      Final_W1.S.WgtUS = AICOLOR_ParamIIR(Final_W1.S.WgtUS, W1.S.WgtUS, s_spd);
    }
  }

  if (w2_interpolation_mode == 2) {
    // Generate w2 Input points, Slope
    In_Slope_Generating_MANUAL(ratio_list, W2, W2_LvLoMiredLo, W2_LvLoMiredUp,
                               W2_LvUpMiredLo, W2_LvUpMiredUp);
    if ((is_capture == true) || (IIR_EN == false) ||
      (w2_assign_default == true)) {
      for (i = 0; i < 7; i++) {
        Final_W2.H.Input[i] = W2.H.Input[i];  // Final W2
        Final_W2.Y.Input[i] = W2.Y.Input[i];  // Final W2
        Final_W2.S.Input[i] = W2.S.Input[i];  // Final W2
      }
      for (i = 0; i < 6; i++) {
        Final_W2.H.Slope[i] = W2.H.Slope[i];  // Final W2
        Final_W2.Y.Slope[i] = W2.Y.Slope[i];  // Final W2
        Final_W2.S.Slope[i] = W2.S.Slope[i];  // Final W2
      }
      Final_W2.H.WgtLS = W2.H.WgtLS;  // Final W2
      Final_W2.Y.WgtLS = W2.Y.WgtLS;  // Final W2
      Final_W2.S.WgtLS = W2.S.WgtLS;  // Final W2

      Final_W2.H.WgtUS = W2.H.WgtUS;  // Final W2
      Final_W2.Y.WgtUS = W2.Y.WgtUS;  // Final W2
      Final_W2.S.WgtUS = W2.S.WgtUS;  // Final W2

      if (w2_assign_default == true) {
        // Assign YSH bound and src for default value
        Param.w2_csmc_ysh_bnd_default.Y_UP
        = (Final_W2.Y.Input[6] + 2) >> 2;
        Param.w2_csmc_ysh_bnd_default.Y_LO
          = (Final_W2.Y.Input[0] + 2) >> 2;
        Param.w2_csmc_ysh_bnd_default.H_UP
          = (Final_W2.H.Input[6] * 360 + 512) >> 10;
        Param.w2_csmc_ysh_bnd_default.H_LO
          = (Final_W2.H.Input[0] * 360 + 512) >> 10;
        Param.w2_csmc_ysh_bnd_default.S_UP = Final_W2.S.Input[6];
        Param.w2_csmc_ysh_bnd_default.S_LO = Final_W2.S.Input[0];
        Param.w2_csmc_ysh_bnd_default.SRC_Y
          = (Final_W2.Y.Input[3] + 2) >> 2;
        Param.w2_csmc_ysh_bnd_default.SRC_H
          = (Final_W2.H.Input[3] * 360 + 512) >> 10;
        Param.w2_csmc_ysh_bnd_default.SRC_S = Final_W2.S.Input[3];
      }
    } else {
      for (i = 0; i < 7; i++) {
        Final_W2.H.Input[i] = AICOLOR_ParamIIR(Final_W2.H.Input[i],
                                               W2.H.Input[i], h_spd);
        Final_W2.Y.Input[i] = AICOLOR_ParamIIR(Final_W2.Y.Input[i],
                                               W2.Y.Input[i], y_spd);
        Final_W2.S.Input[i] = AICOLOR_ParamIIR(Final_W2.S.Input[i],
                                               W2.S.Input[i], s_spd);
      }
      for (i = 0; i < 6; i++) {
        Final_W2.H.Slope[i] = AICOLOR_ParamIIR(Final_W2.H.Slope[i],
                                               W2.H.Slope[i], h_spd);
        Final_W2.Y.Slope[i] = AICOLOR_ParamIIR(Final_W2.Y.Slope[i],
                                               W2.Y.Slope[i], y_spd);
        Final_W2.S.Slope[i] = AICOLOR_ParamIIR(Final_W2.S.Slope[i],
                                               W2.S.Slope[i], s_spd);
      }
      Final_W2.H.WgtLS = AICOLOR_ParamIIR(Final_W2.H.WgtLS, W2.H.WgtLS, h_spd);
      Final_W2.Y.WgtLS = AICOLOR_ParamIIR(Final_W2.Y.WgtLS, W2.Y.WgtLS, y_spd);
      Final_W2.S.WgtLS = AICOLOR_ParamIIR(Final_W2.S.WgtLS, W2.S.WgtLS, s_spd);

      Final_W2.H.WgtUS = AICOLOR_ParamIIR(Final_W2.H.WgtUS, W2.H.WgtUS, h_spd);
      Final_W2.Y.WgtUS = AICOLOR_ParamIIR(Final_W2.Y.WgtUS, W2.Y.WgtUS, y_spd);
      Final_W2.S.WgtUS = AICOLOR_ParamIIR(Final_W2.S.WgtUS, W2.S.WgtUS, s_spd);
    }
  }
  if (w3_interpolation_mode == 2) {
    // Generate w3 Input points, Slope
    In_Slope_Generating_MANUAL(ratio_list, W3, W3_LvLoMiredLo, W3_LvLoMiredUp,
                               W3_LvUpMiredLo, W3_LvUpMiredUp);
    if ((is_capture == true) || (IIR_EN == false) ||
      (w3_assign_default == true)) {
      for (i = 0; i < 7; i++) {
        Final_W3.H.Input[i] = W3.H.Input[i];  // Final W3
        Final_W3.Y.Input[i] = W3.Y.Input[i];  // Final W3
        Final_W3.S.Input[i] = W3.S.Input[i];  // Final W3
      }
      for (i = 0; i < 6; i++) {
        Final_W3.H.Slope[i] = W3.H.Slope[i];  // Final W3
        Final_W3.Y.Slope[i] = W3.Y.Slope[i];  // Final W3
        Final_W3.S.Slope[i] = W3.S.Slope[i];  // Final W3
      }
      Final_W3.H.WgtLS = W3.H.WgtLS;  // Final W3
      Final_W3.Y.WgtLS = W3.Y.WgtLS;  // Final W3
      Final_W3.S.WgtLS = W3.S.WgtLS;  // Final W3

      Final_W3.H.WgtUS = W3.H.WgtUS;  // Final W3
      Final_W3.Y.WgtUS = W3.Y.WgtUS;  // Final W3
      Final_W3.S.WgtUS = W3.S.WgtUS;  // Final W3

      if (w3_assign_default == true) {
        // Assign YHS bound and src for default value
        Param.w3_csmc_ysh_bnd_default.Y_UP
        = (Final_W3.Y.Input[6] + 2) >> 2;
        Param.w3_csmc_ysh_bnd_default.Y_LO
          = (Final_W3.Y.Input[0] + 2) >> 2;
        Param.w3_csmc_ysh_bnd_default.H_UP
          = (Final_W3.H.Input[6] * 360 + 512) >> 10;
        Param.w3_csmc_ysh_bnd_default.H_LO
          = (Final_W3.H.Input[0] * 360 + 512) >> 10;
        Param.w3_csmc_ysh_bnd_default.S_UP = Final_W3.S.Input[6];
        Param.w3_csmc_ysh_bnd_default.S_LO = Final_W3.S.Input[0];
        Param.w3_csmc_ysh_bnd_default.SRC_Y
          = (Final_W3.Y.Input[3] + 2) >> 2;
        Param.w3_csmc_ysh_bnd_default.SRC_H
          = (Final_W3.H.Input[3] * 360 + 512) >> 10;
        Param.w3_csmc_ysh_bnd_default.SRC_S = Final_W3.S.Input[3];
      }
    } else {
      for (i = 0; i < 7; i++) {
        Final_W3.H.Input[i] = AICOLOR_ParamIIR(Final_W3.H.Input[i],
                                               W3.H.Input[i], h_spd);
        Final_W3.Y.Input[i] = AICOLOR_ParamIIR(Final_W3.Y.Input[i],
                                               W3.Y.Input[i], y_spd);
        Final_W3.S.Input[i] = AICOLOR_ParamIIR(Final_W3.S.Input[i],
                                               W3.S.Input[i], s_spd);
      }
      for (i = 0; i < 6; i++) {
        Final_W3.H.Slope[i] = AICOLOR_ParamIIR(Final_W3.H.Slope[i],
                                               W3.H.Slope[i], h_spd);
        Final_W3.Y.Slope[i] = AICOLOR_ParamIIR(Final_W3.Y.Slope[i],
                                               W3.Y.Slope[i], y_spd);
        Final_W3.S.Slope[i] = AICOLOR_ParamIIR(Final_W3.S.Slope[i],
                                               W3.S.Slope[i], s_spd);
      }
      Final_W3.H.WgtLS = AICOLOR_ParamIIR(Final_W3.H.WgtLS, W3.H.WgtLS, h_spd);
      Final_W3.Y.WgtLS = AICOLOR_ParamIIR(Final_W3.Y.WgtLS, W3.Y.WgtLS, y_spd);
      Final_W3.S.WgtLS = AICOLOR_ParamIIR(Final_W3.S.WgtLS, W3.S.WgtLS, s_spd);

      Final_W3.H.WgtUS = AICOLOR_ParamIIR(Final_W3.H.WgtUS, W3.H.WgtUS, h_spd);
      Final_W3.Y.WgtUS = AICOLOR_ParamIIR(Final_W3.Y.WgtUS, W3.Y.WgtUS, y_spd);
      Final_W3.S.WgtUS = AICOLOR_ParamIIR(Final_W3.S.WgtUS, W3.S.WgtUS, s_spd);
    }
  }

  // Write Final FWAICOLOR TBL to rwAICOLOR_PRV
  Write_Final_FWAICOLOR_TBL(w1_interpolation_mode, w2_interpolation_mode,
                            w3_interpolation_mode, 2, Final_W1, Final_W2,
                            Final_W3, rwAICOLOR_PRV);
  AICOLOR_LOG_IF(AICOLORdebug, "[%s()] Finish! \n", __FUNCTION__);
}

void CSMCS_Stability(ISP_AICOLOR_PRV_INFO *info_prv,
                             ISP_INTERPOLATION_AICOLOR_PARAM_T &Param,
                             ISP_AICOLOR_CSMCS_OUT *csmcs_out,
                             ISP_AICOLOR_CSMCS_STB_PARAM csmcs_stb_param) {
  int32_t W1_Temp_Step = (info_prv->w1_status == eObjStatusAppear) ?
    csmcs_stb_param.w1_step_u : csmcs_stb_param.w1_step_d;
  int32_t W2_Temp_Step = (info_prv->w1_status == eObjStatusAppear) ?
    csmcs_stb_param.w2_step_u : csmcs_stb_param.w2_step_d;
  int32_t W3_Temp_Step = (info_prv->w1_status == eObjStatusAppear) ?
    csmcs_stb_param.w3_step_u : csmcs_stb_param.w3_step_d;
  int32_t *W1_Count = &info_prv->w1_frame_count;
  int32_t *W2_Count = &info_prv->w2_frame_count;
  int32_t *W3_Count = &info_prv->w3_frame_count;
  int32_t W1_Count_Thr = (info_prv->w1_status == eObjStatusAppear) ?
    csmcs_stb_param.w1_delay_frame_u : csmcs_stb_param.w1_delay_frame_d;
  int32_t W2_Count_Thr = (info_prv->w2_status == eObjStatusAppear) ?
    csmcs_stb_param.w2_delay_frame_u : csmcs_stb_param.w2_delay_frame_d;
  int32_t W3_Count_Thr = (info_prv->w3_status == eObjStatusAppear) ?
    csmcs_stb_param.w3_delay_frame_u : csmcs_stb_param.w3_delay_frame_d;
  int32_t CSMCSO_Thr = csmcs_stb_param.csmcso_count_thr;

  AICOLOR_LOG_IF(AICOLORdebug,
    "[%s()] Step(%d/%d/%d), CountThr(%d/%d/%d), Count(%d/%d/%d), "
    "CSMCSO Count Thr(%d)\n",
    __FUNCTION__, W1_Temp_Step, W2_Temp_Step, W3_Temp_Step,
    W1_Count_Thr, W2_Count_Thr, W3_Count_Thr,
    *W1_Count, *W2_Count, *W3_Count, CSMCSO_Thr);

  // W1
  if (Param.w1_ai_sta_en) {
    // int32_t Color_Diff = 0;
    AICOLOR_YHS_BOUND Curr_YHS;
    AICOLOR_YHS_BOUND Prv_YHS;
    AICOLOR_YHS_BOUND Final_YHS;

    Prv_YHS.SRC_H = Curr_YHS.SRC_H = info_prv->w1_yhs_bound.SRC_H;
    Prv_YHS.SRC_S = Curr_YHS.SRC_S = info_prv->w1_yhs_bound.SRC_S;
    Prv_YHS.SRC_Y = Curr_YHS.SRC_Y = info_prv->w1_yhs_bound.SRC_Y;
    Prv_YHS.H_UP = Curr_YHS.H_UP = info_prv->w1_yhs_bound.H_UP;
    Prv_YHS.H_LO = Curr_YHS.H_LO = info_prv->w1_yhs_bound.H_LO;
    Prv_YHS.S_UP = Curr_YHS.S_UP = info_prv->w1_yhs_bound.S_UP;
    Prv_YHS.S_LO = Curr_YHS.S_LO = info_prv->w1_yhs_bound.S_LO;
    Prv_YHS.Y_UP = Curr_YHS.Y_UP = info_prv->w1_yhs_bound.Y_UP;
    Prv_YHS.Y_LO = Curr_YHS.Y_LO = info_prv->w1_yhs_bound.Y_LO;

    if (Param.w1_use_default) {
      Curr_YHS.SRC_H = Param.w1_csmc_ysh_bnd_default.SRC_H;
      Curr_YHS.SRC_S = Param.w1_csmc_ysh_bnd_default.SRC_S;
      Curr_YHS.SRC_Y = Param.w1_csmc_ysh_bnd_default.SRC_Y;
      Curr_YHS.H_UP = Param.w1_csmc_ysh_bnd_default.H_UP;
      Curr_YHS.H_LO = Param.w1_csmc_ysh_bnd_default.H_LO;
      Curr_YHS.S_UP = Param.w1_csmc_ysh_bnd_default.S_UP;
      Curr_YHS.S_LO = Param.w1_csmc_ysh_bnd_default.S_LO;
      Curr_YHS.Y_UP = Param.w1_csmc_ysh_bnd_default.Y_UP;
      Curr_YHS.Y_LO = Param.w1_csmc_ysh_bnd_default.Y_LO;
      info_prv->w1_db_index_flag = false;
    } else {
      if ((Param.w1_aicolor_wei >= csmcs_stb_param.w1_wei_thr) &&
          (csmcs_out->w1_yuv_bound.counter != CSMCSO_Thr)) {
        Curr_YHS.SRC_H = csmcs_out->w1_yhs_bound.SRC_H;
        Curr_YHS.SRC_S = csmcs_out->w1_yhs_bound.SRC_S;
        Curr_YHS.SRC_Y = csmcs_out->w1_yhs_bound.SRC_Y;
        Curr_YHS.H_UP = csmcs_out->w1_yhs_bound.H_UP;
        Curr_YHS.H_LO = csmcs_out->w1_yhs_bound.H_LO;
        Curr_YHS.S_UP = csmcs_out->w1_yhs_bound.S_UP;
        Curr_YHS.S_LO = csmcs_out->w1_yhs_bound.S_LO;
        Curr_YHS.Y_UP = csmcs_out->w1_yhs_bound.Y_UP;
        Curr_YHS.Y_LO = csmcs_out->w1_yhs_bound.Y_LO;
      }
    }

    // Color_Diff =
    //  (((Curr_H - Prv_H) > 0) ? (Curr_H - Prv_H) : (Prv_H - Curr_H)) +
    //  (((Curr_S - Prv_S) > 0) ? (Curr_S - Prv_S) : (Prv_S - Curr_S));

    if (abs(Prv_YHS.SRC_H - Curr_YHS.SRC_H) >= 180) {
      if (Prv_YHS.SRC_H > Curr_YHS.SRC_H) {
        Curr_YHS.SRC_H += 360;
      } else {
        Prv_YHS.SRC_H += 360;
      }
    }

    if (abs(Prv_YHS.H_UP - Curr_YHS.H_UP) >= 180) {
      if (Prv_YHS.H_UP > Curr_YHS.H_UP) {
        Curr_YHS.H_UP += 360;
      } else {
        Prv_YHS.H_UP += 360;
      }
    }

    if (abs(Prv_YHS.H_LO - Curr_YHS.H_LO) >= 180) {
      if (Prv_YHS.H_LO > Curr_YHS.H_LO) {
        Curr_YHS.H_LO += 360;
      } else {
        Prv_YHS.H_LO += 360;
      }
    }

    if (*W1_Count >= W1_Count_Thr) {
      TemporalSmooth(Curr_YHS.SRC_H, Prv_YHS.SRC_H, W1_Temp_Step,
      &Final_YHS.SRC_H);
      Final_YHS.SRC_H = CORRECTDEGREE(Final_YHS.SRC_H, 360);
      TemporalSmooth(Curr_YHS.SRC_S, Prv_YHS.SRC_S, W1_Temp_Step,
      &Final_YHS.SRC_S);
      TemporalSmooth(Curr_YHS.SRC_Y, Prv_YHS.SRC_Y, W1_Temp_Step,
      &Final_YHS.SRC_Y);

      TemporalSmooth(Curr_YHS.H_UP, Prv_YHS.H_UP, W1_Temp_Step,
      &Final_YHS.H_UP);
      Final_YHS.H_UP = CORRECTDEGREE(Final_YHS.H_UP, 360);
      TemporalSmooth(Curr_YHS.S_UP, Prv_YHS.S_UP, W1_Temp_Step,
      &Final_YHS.S_UP);
      TemporalSmooth(Curr_YHS.Y_UP, Prv_YHS.Y_UP, W1_Temp_Step,
      &Final_YHS.Y_UP);

      TemporalSmooth(Curr_YHS.H_LO, Prv_YHS.H_LO, W1_Temp_Step,
      &Final_YHS.H_LO);
      Final_YHS.H_LO = CORRECTDEGREE(Final_YHS.H_LO, 360);
      TemporalSmooth(Curr_YHS.S_LO, Prv_YHS.S_LO, W1_Temp_Step,
      &Final_YHS.S_LO);
      TemporalSmooth(Curr_YHS.Y_LO, Prv_YHS.Y_LO, W1_Temp_Step,
      &Final_YHS.Y_LO);
      *W1_Count = 0;
    } else {
      Final_YHS.SRC_H = Prv_YHS.SRC_H;
      Final_YHS.SRC_H = CORRECTDEGREE(Final_YHS.SRC_H, 360);
      Final_YHS.SRC_S = Prv_YHS.SRC_S;
      Final_YHS.SRC_Y = Prv_YHS.SRC_Y;

      Final_YHS.H_UP = Prv_YHS.H_UP;
      Final_YHS.H_UP = CORRECTDEGREE(Final_YHS.H_UP, 360);
      Final_YHS.S_UP = Prv_YHS.S_UP;
      Final_YHS.Y_UP = Prv_YHS.Y_UP;

      Final_YHS.H_LO = Prv_YHS.H_LO;
      Final_YHS.H_LO = CORRECTDEGREE(Final_YHS.H_LO, 360);
      Final_YHS.S_LO = Prv_YHS.S_LO;
      Final_YHS.Y_LO = Prv_YHS.Y_LO;
      *W1_Count += 1;
    }

    // Final_YHS.SRC_H = (Prv_YHS.SRC_H * (100 - Blend_Ratio) +
    //   Curr_YHS.SRC_H * Blend_Ratio + 50)/100;
    // Final_YHS.SRC_H = CORRECTDEGREE(Final_YHS.SRC_H, 360);
    // Final_YHS.SRC_S = (Prv_YHS.SRC_S * (100 - Blend_Ratio) +
    //   Curr_YHS.SRC_S * Blend_Ratio + 50)/100;
    // Final_YHS.SRC_Y = (Prv_YHS.SRC_Y * (100 - Blend_Ratio) +
    //   Curr_YHS.SRC_Y * Blend_Ratio + 50)/100;
    //
    // Final_YHS.H_UP = (Prv_YHS.H_UP * (100 - Blend_Ratio) +
    //   Curr_YHS.H_UP * Blend_Ratio + 50)/100;
    // Final_YHS.H_UP = CORRECTDEGREE(Final_YHS.H_UP, 360);
    // Final_YHS.S_UP = (Prv_YHS.S_UP * (100 - Blend_Ratio) +
    //   Curr_YHS.S_UP * Blend_Ratio + 50)/100;
    // Final_YHS.Y_UP = (Prv_YHS.Y_UP * (100 - Blend_Ratio) +
    //   Curr_YHS.Y_UP * Blend_Ratio + 50)/100;
    //
    // Final_YHS.H_LO = (Prv_YHS.H_LO * (100 - Blend_Ratio) +
    //   Curr_YHS.H_LO * Blend_Ratio + 50)/100;
    // Final_YHS.H_LO = CORRECTDEGREE(Final_YHS.H_LO, 360);
    // Final_YHS.S_LO = (Prv_YHS.S_LO * (100 - Blend_Ratio) +
    //   Curr_YHS.S_LO * Blend_Ratio + 50)/100;
    // Final_YHS.Y_LO = (Prv_YHS.Y_LO * (100 - Blend_Ratio) +
    //   Curr_YHS.Y_LO * Blend_Ratio + 50)/100;

    AICOLOR_LOG_IF(AICOLORdebug, "[%s()] W1 Curr(%d), Y(%d/%d/%d), "
      "H(%d/%d/%d), S(%d/%d/%d)\n", __FUNCTION__, Param.w1_use_default,
      Curr_YHS.SRC_Y, Curr_YHS.Y_UP, Curr_YHS.Y_LO,
      Curr_YHS.SRC_H, Curr_YHS.H_UP, Curr_YHS.H_LO,
      Curr_YHS.SRC_S, Curr_YHS.S_UP, Curr_YHS.S_LO);
    AICOLOR_LOG_IF(AICOLORdebug, "[%s()] W1 Prv, Y(%d/%d/%d), "
      "H(%d/%d/%d), S(%d/%d/%d)\n", __FUNCTION__,
      Prv_YHS.SRC_Y, Prv_YHS.Y_UP, Prv_YHS.Y_LO,
      Prv_YHS.SRC_H, Prv_YHS.H_UP, Prv_YHS.H_LO,
      Prv_YHS.SRC_S, Prv_YHS.S_UP, Prv_YHS.S_LO);
    AICOLOR_LOG_IF(AICOLORdebug, "[%s()] W1 Final, Y(%d/%d/%d), "
      "H(%d/%d/%d), S(%d/%d/%d)\n", __FUNCTION__,
      Final_YHS.SRC_Y, Final_YHS.Y_UP, Final_YHS.Y_LO,
      Final_YHS.SRC_H, Final_YHS.H_UP, Final_YHS.H_LO,
      Final_YHS.SRC_S, Final_YHS.S_UP, Final_YHS.S_LO);

    csmcs_out->w1_yhs_bound.SRC_H = info_prv->w1_yhs_bound.SRC_H
      = Final_YHS.SRC_H;
    csmcs_out->w1_yhs_bound.SRC_S = info_prv->w1_yhs_bound.SRC_S
      = Final_YHS.SRC_S;
    csmcs_out->w1_yhs_bound.SRC_Y = info_prv->w1_yhs_bound.SRC_Y
      = Final_YHS.SRC_Y;
    csmcs_out->w1_yhs_bound.H_UP = info_prv->w1_yhs_bound.H_UP
      = Final_YHS.H_UP;
    csmcs_out->w1_yhs_bound.H_LO = info_prv->w1_yhs_bound.H_LO
      = Final_YHS.H_LO;
    csmcs_out->w1_yhs_bound.S_UP = info_prv->w1_yhs_bound.S_UP
      = Final_YHS.S_UP;
    csmcs_out->w1_yhs_bound.S_LO = info_prv->w1_yhs_bound.S_LO
      = Final_YHS.S_LO;
    csmcs_out->w1_yhs_bound.Y_UP = info_prv->w1_yhs_bound.Y_UP
      = Final_YHS.Y_UP;
    csmcs_out->w1_yhs_bound.Y_LO = info_prv->w1_yhs_bound.Y_LO
      = Final_YHS.Y_LO;
  }

  // W2
  if (Param.w2_ai_sta_en) {
    // int32_t Color_Diff = 0;
    AICOLOR_YHS_BOUND Curr_YHS;
    AICOLOR_YHS_BOUND Prv_YHS;
    AICOLOR_YHS_BOUND Final_YHS;

    Prv_YHS.SRC_H = Curr_YHS.SRC_H = info_prv->w2_yhs_bound.SRC_H;
    Prv_YHS.SRC_S = Curr_YHS.SRC_S = info_prv->w2_yhs_bound.SRC_S;
    Prv_YHS.SRC_Y = Curr_YHS.SRC_Y = info_prv->w2_yhs_bound.SRC_Y;
    Prv_YHS.H_UP = Curr_YHS.H_UP = info_prv->w2_yhs_bound.H_UP;
    Prv_YHS.H_LO = Curr_YHS.H_LO = info_prv->w2_yhs_bound.H_LO;
    Prv_YHS.S_UP = Curr_YHS.S_UP = info_prv->w2_yhs_bound.S_UP;
    Prv_YHS.S_LO = Curr_YHS.S_LO = info_prv->w2_yhs_bound.S_LO;
    Prv_YHS.Y_UP = Curr_YHS.Y_UP = info_prv->w2_yhs_bound.Y_UP;
    Prv_YHS.Y_LO = Curr_YHS.Y_LO = info_prv->w2_yhs_bound.Y_LO;

    if (Param.w2_use_default) {
      Curr_YHS.SRC_H = Param.w2_csmc_ysh_bnd_default.SRC_H;
      Curr_YHS.SRC_S = Param.w2_csmc_ysh_bnd_default.SRC_S;
      Curr_YHS.SRC_Y = Param.w2_csmc_ysh_bnd_default.SRC_Y;
      Curr_YHS.H_UP = Param.w2_csmc_ysh_bnd_default.H_UP;
      Curr_YHS.H_LO = Param.w2_csmc_ysh_bnd_default.H_LO;
      Curr_YHS.S_UP = Param.w2_csmc_ysh_bnd_default.S_UP;
      Curr_YHS.S_LO = Param.w2_csmc_ysh_bnd_default.S_LO;
      Curr_YHS.Y_UP = Param.w2_csmc_ysh_bnd_default.Y_UP;
      Curr_YHS.Y_LO = Param.w2_csmc_ysh_bnd_default.Y_LO;
      info_prv->w2_db_index_flag = false;
    } else {
      if (Param.w2_aicolor_wei >= csmcs_stb_param.w2_wei_thr) {
        Curr_YHS.SRC_H = csmcs_out->w2_yhs_bound.SRC_H;
        Curr_YHS.SRC_S = csmcs_out->w2_yhs_bound.SRC_S;
        Curr_YHS.SRC_Y = csmcs_out->w2_yhs_bound.SRC_Y;
        Curr_YHS.H_UP = csmcs_out->w2_yhs_bound.H_UP;
        Curr_YHS.H_LO = csmcs_out->w2_yhs_bound.H_LO;
        Curr_YHS.S_UP = csmcs_out->w2_yhs_bound.S_UP;
        Curr_YHS.S_LO = csmcs_out->w2_yhs_bound.S_LO;
        Curr_YHS.Y_UP = csmcs_out->w2_yhs_bound.Y_UP;
        Curr_YHS.Y_LO = csmcs_out->w2_yhs_bound.Y_LO;
      }
    }

    // Color_Diff =
    //  (((Curr_H - Prv_H) > 0) ? (Curr_H - Prv_H) : (Prv_H - Curr_H)) +
    //  (((Curr_S - Prv_S) > 0) ? (Curr_S - Prv_S) : (Prv_S - Curr_S));

    if (abs(Prv_YHS.SRC_H - Curr_YHS.SRC_H) >= 180) {
      if (Prv_YHS.SRC_H > Curr_YHS.SRC_H) {
        Curr_YHS.SRC_H += 360;
      } else {
        Prv_YHS.SRC_H += 360;
      }
    }

    if (abs(Prv_YHS.H_UP - Curr_YHS.H_UP) >= 180) {
      if (Prv_YHS.H_UP > Curr_YHS.H_UP) {
        Curr_YHS.H_UP += 360;
      } else {
        Prv_YHS.H_UP += 360;
      }
    }

    if (abs(Prv_YHS.H_LO - Curr_YHS.H_LO) >= 180) {
      if (Prv_YHS.H_LO > Curr_YHS.H_LO) {
        Curr_YHS.H_LO += 360;
      } else {
        Prv_YHS.H_LO += 360;
      }
    }

    if (*W2_Count >= W2_Count_Thr) {
      TemporalSmooth(Curr_YHS.SRC_H, Prv_YHS.SRC_H, W2_Temp_Step,
      &Final_YHS.SRC_H);
      Final_YHS.SRC_H = CORRECTDEGREE(Final_YHS.SRC_H, 360);
      TemporalSmooth(Curr_YHS.SRC_S, Prv_YHS.SRC_S, W2_Temp_Step,
      &Final_YHS.SRC_S);
      TemporalSmooth(Curr_YHS.SRC_Y, Prv_YHS.SRC_Y, W2_Temp_Step,
      &Final_YHS.SRC_Y);

      TemporalSmooth(Curr_YHS.H_UP, Prv_YHS.H_UP, W2_Temp_Step,
      &Final_YHS.H_UP);
      Final_YHS.H_UP = CORRECTDEGREE(Final_YHS.H_UP, 360);
      TemporalSmooth(Curr_YHS.S_UP, Prv_YHS.S_UP, W2_Temp_Step,
      &Final_YHS.S_UP);
      TemporalSmooth(Curr_YHS.Y_UP, Prv_YHS.Y_UP, W2_Temp_Step,
      &Final_YHS.Y_UP);

      TemporalSmooth(Curr_YHS.H_LO, Prv_YHS.H_LO, W2_Temp_Step,
      &Final_YHS.H_LO);
      Final_YHS.H_LO = CORRECTDEGREE(Final_YHS.H_LO, 360);
      TemporalSmooth(Curr_YHS.S_LO, Prv_YHS.S_LO, W2_Temp_Step,
      &Final_YHS.S_LO);
      TemporalSmooth(Curr_YHS.Y_LO, Prv_YHS.Y_LO, W2_Temp_Step,
      &Final_YHS.Y_LO);
      *W2_Count = 0;
    } else {
      Final_YHS.SRC_H = Prv_YHS.SRC_H;
      Final_YHS.SRC_H = CORRECTDEGREE(Final_YHS.SRC_H, 360);
      Final_YHS.SRC_S = Prv_YHS.SRC_S;
      Final_YHS.SRC_Y = Prv_YHS.SRC_Y;

      Final_YHS.H_UP = Prv_YHS.H_UP;
      Final_YHS.H_UP = CORRECTDEGREE(Final_YHS.H_UP, 360);
      Final_YHS.S_UP = Prv_YHS.S_UP;
      Final_YHS.Y_UP = Prv_YHS.Y_UP;

      Final_YHS.H_LO = Prv_YHS.H_LO;
      Final_YHS.H_LO = CORRECTDEGREE(Final_YHS.H_LO, 360);
      Final_YHS.S_LO = Prv_YHS.S_LO;
      Final_YHS.Y_LO = Prv_YHS.Y_LO;
      *W2_Count += 1;
    }

    // Final_YHS.SRC_H = (Prv_YHS.SRC_H * (100 - Blend_Ratio) +
    //   Curr_YHS.SRC_H * Blend_Ratio + 50)/100;
    // Final_YHS.SRC_H = CORRECTDEGREE(Final_YHS.SRC_H, 360);
    // Final_YHS.SRC_S = (Prv_YHS.SRC_S * (100 - Blend_Ratio) +
    //   Curr_YHS.SRC_S * Blend_Ratio + 50)/100;
    // Final_YHS.SRC_Y = (Prv_YHS.SRC_Y * (100 - Blend_Ratio) +
    //   Curr_YHS.SRC_Y * Blend_Ratio + 50)/100;
    //
    // Final_YHS.H_UP = (Prv_YHS.H_UP * (100 - Blend_Ratio) +
    //   Curr_YHS.H_UP * Blend_Ratio + 50)/100;
    // Final_YHS.H_UP = CORRECTDEGREE(Final_YHS.H_UP, 360);
    // Final_YHS.S_UP = (Prv_YHS.S_UP * (100 - Blend_Ratio) +
    //   Curr_YHS.S_UP * Blend_Ratio + 50)/100;
    // Final_YHS.Y_UP = (Prv_YHS.Y_UP * (100 - Blend_Ratio) +
    //   Curr_YHS.Y_UP * Blend_Ratio + 50)/100;
    //
    // Final_YHS.H_LO = (Prv_YHS.H_LO * (100 - Blend_Ratio) +
    //   Curr_YHS.H_LO * Blend_Ratio + 50)/100;
    // Final_YHS.H_LO = CORRECTDEGREE(Final_YHS.H_LO, 360);
    // Final_YHS.S_LO = (Prv_YHS.S_LO * (100 - Blend_Ratio) +
    //   Curr_YHS.S_LO * Blend_Ratio + 50)/100;
    // Final_YHS.Y_LO = (Prv_YHS.Y_LO * (100 - Blend_Ratio) +
    //   Curr_YHS.Y_LO * Blend_Ratio + 50)/100;

    AICOLOR_LOG_IF(AICOLORdebug, "[%s()] W2 Curr(%d), Y(%d/%d/%d), "
      "H(%d/%d/%d), S(%d/%d/%d)\n", __FUNCTION__, Param.w2_use_default,
      Curr_YHS.SRC_Y, Curr_YHS.Y_UP, Curr_YHS.Y_LO,
      Curr_YHS.SRC_H, Curr_YHS.H_UP, Curr_YHS.H_LO,
      Curr_YHS.SRC_S, Curr_YHS.S_UP, Curr_YHS.S_LO);
    AICOLOR_LOG_IF(AICOLORdebug, "[%s()] W2 Prv, Y(%d/%d/%d), "
      "H(%d/%d/%d), S(%d/%d/%d)\n", __FUNCTION__,
      Prv_YHS.SRC_Y, Prv_YHS.Y_UP, Prv_YHS.Y_LO,
      Prv_YHS.SRC_H, Prv_YHS.H_UP, Prv_YHS.H_LO,
      Prv_YHS.SRC_S, Prv_YHS.S_UP, Prv_YHS.S_LO);
    AICOLOR_LOG_IF(AICOLORdebug, "[%s()] W2 Final, Y(%d/%d/%d), "
      "H(%d/%d/%d), S(%d/%d/%d)\n", __FUNCTION__,
      Final_YHS.SRC_Y, Final_YHS.Y_UP, Final_YHS.Y_LO,
      Final_YHS.SRC_H, Final_YHS.H_UP, Final_YHS.H_LO,
      Final_YHS.SRC_S, Final_YHS.S_UP, Final_YHS.S_LO);

    csmcs_out->w2_yhs_bound.SRC_H = info_prv->w2_yhs_bound.SRC_H
      = Final_YHS.SRC_H;
    csmcs_out->w2_yhs_bound.SRC_S = info_prv->w2_yhs_bound.SRC_S
      = Final_YHS.SRC_S;
    csmcs_out->w2_yhs_bound.SRC_Y = info_prv->w2_yhs_bound.SRC_Y
      = Final_YHS.SRC_Y;
    csmcs_out->w2_yhs_bound.H_UP = info_prv->w2_yhs_bound.H_UP
      = Final_YHS.H_UP;
    csmcs_out->w2_yhs_bound.H_LO = info_prv->w2_yhs_bound.H_LO
      = Final_YHS.H_LO;
    csmcs_out->w2_yhs_bound.S_UP = info_prv->w2_yhs_bound.S_UP
      = Final_YHS.S_UP;
    csmcs_out->w2_yhs_bound.S_LO = info_prv->w2_yhs_bound.S_LO
      = Final_YHS.S_LO;
    csmcs_out->w2_yhs_bound.Y_UP = info_prv->w2_yhs_bound.Y_UP
      = Final_YHS.Y_UP;
    csmcs_out->w2_yhs_bound.Y_LO = info_prv->w2_yhs_bound.Y_LO
      = Final_YHS.Y_LO;
  }

  // W3
  if (Param.w3_ai_sta_en) {
    // int32_t Color_Diff = 0;
    AICOLOR_YHS_BOUND Curr_YHS;
    AICOLOR_YHS_BOUND Prv_YHS;
    AICOLOR_YHS_BOUND Final_YHS;

    Prv_YHS.SRC_H = Curr_YHS.SRC_H = info_prv->w3_yhs_bound.SRC_H;
    Prv_YHS.SRC_S = Curr_YHS.SRC_S = info_prv->w3_yhs_bound.SRC_S;
    Prv_YHS.SRC_Y = Curr_YHS.SRC_Y = info_prv->w3_yhs_bound.SRC_Y;
    Prv_YHS.H_UP = Curr_YHS.H_UP = info_prv->w3_yhs_bound.H_UP;
    Prv_YHS.H_LO = Curr_YHS.H_LO = info_prv->w3_yhs_bound.H_LO;
    Prv_YHS.S_UP = Curr_YHS.S_UP = info_prv->w3_yhs_bound.S_UP;
    Prv_YHS.S_LO = Curr_YHS.S_LO = info_prv->w3_yhs_bound.S_LO;
    Prv_YHS.Y_UP = Curr_YHS.Y_UP = info_prv->w3_yhs_bound.Y_UP;
    Prv_YHS.Y_LO = Curr_YHS.Y_LO = info_prv->w3_yhs_bound.Y_LO;

    if (Param.w3_use_default) {
      Curr_YHS.SRC_H = Param.w3_csmc_ysh_bnd_default.SRC_H;
      Curr_YHS.SRC_S = Param.w3_csmc_ysh_bnd_default.SRC_S;
      Curr_YHS.SRC_Y = Param.w3_csmc_ysh_bnd_default.SRC_Y;
      Curr_YHS.H_UP = Param.w3_csmc_ysh_bnd_default.H_UP;
      Curr_YHS.H_LO = Param.w3_csmc_ysh_bnd_default.H_LO;
      Curr_YHS.S_UP = Param.w3_csmc_ysh_bnd_default.S_UP;
      Curr_YHS.S_LO = Param.w3_csmc_ysh_bnd_default.S_LO;
      Curr_YHS.Y_UP = Param.w3_csmc_ysh_bnd_default.Y_UP;
      Curr_YHS.Y_LO = Param.w3_csmc_ysh_bnd_default.Y_LO;
      info_prv->w3_db_index_flag = false;
    } else {
      if (Param.w3_aicolor_wei >= csmcs_stb_param.w3_wei_thr) {
        Curr_YHS.SRC_H = csmcs_out->w3_yhs_bound.SRC_H;
        Curr_YHS.SRC_S = csmcs_out->w3_yhs_bound.SRC_S;
        Curr_YHS.SRC_Y = csmcs_out->w3_yhs_bound.SRC_Y;
        Curr_YHS.H_UP = csmcs_out->w3_yhs_bound.H_UP;
        Curr_YHS.H_LO = csmcs_out->w3_yhs_bound.H_LO;
        Curr_YHS.S_UP = csmcs_out->w3_yhs_bound.S_UP;
        Curr_YHS.S_LO = csmcs_out->w3_yhs_bound.S_LO;
        Curr_YHS.Y_UP = csmcs_out->w3_yhs_bound.Y_UP;
        Curr_YHS.Y_LO = csmcs_out->w3_yhs_bound.Y_LO;
      }
    }

    // Color_Diff =
    //  (((Curr_H - Prv_H) > 0) ? (Curr_H - Prv_H) : (Prv_H - Curr_H)) +
    //  (((Curr_S - Prv_S) > 0) ? (Curr_S - Prv_S) : (Prv_S - Curr_S));

    if (abs(Prv_YHS.SRC_H - Curr_YHS.SRC_H) >= 180) {
      if (Prv_YHS.SRC_H > Curr_YHS.SRC_H) {
        Curr_YHS.SRC_H += 360;
      } else {
        Prv_YHS.SRC_H += 360;
      }
    }

    if (abs(Prv_YHS.H_UP - Curr_YHS.H_UP) >= 180) {
      if (Prv_YHS.H_UP > Curr_YHS.H_UP) {
        Curr_YHS.H_UP += 360;
      } else {
        Prv_YHS.H_UP += 360;
      }
    }

    if (abs(Prv_YHS.H_LO - Curr_YHS.H_LO) >= 180) {
      if (Prv_YHS.H_LO > Curr_YHS.H_LO) {
        Curr_YHS.H_LO += 360;
      } else {
        Prv_YHS.H_LO += 360;
      }
    }

    if (*W3_Count >= W3_Count_Thr) {
      TemporalSmooth(Curr_YHS.SRC_H, Prv_YHS.SRC_H, W3_Temp_Step,
      &Final_YHS.SRC_H);
      Final_YHS.SRC_H = CORRECTDEGREE(Final_YHS.SRC_H, 360);
      TemporalSmooth(Curr_YHS.SRC_S, Prv_YHS.SRC_S, W3_Temp_Step,
      &Final_YHS.SRC_S);
      TemporalSmooth(Curr_YHS.SRC_Y, Prv_YHS.SRC_Y, W3_Temp_Step,
      &Final_YHS.SRC_Y);

      TemporalSmooth(Curr_YHS.H_UP, Prv_YHS.H_UP, W3_Temp_Step,
      &Final_YHS.H_UP);
      Final_YHS.H_UP = CORRECTDEGREE(Final_YHS.H_UP, 360);
      TemporalSmooth(Curr_YHS.S_UP, Prv_YHS.S_UP, W3_Temp_Step,
      &Final_YHS.S_UP);
      TemporalSmooth(Curr_YHS.Y_UP, Prv_YHS.Y_UP, W3_Temp_Step,
      &Final_YHS.Y_UP);

      TemporalSmooth(Curr_YHS.H_LO, Prv_YHS.H_LO, W3_Temp_Step,
      &Final_YHS.H_LO);
      Final_YHS.H_LO = CORRECTDEGREE(Final_YHS.H_LO, 360);
      TemporalSmooth(Curr_YHS.S_LO, Prv_YHS.S_LO, W3_Temp_Step,
      &Final_YHS.S_LO);
      TemporalSmooth(Curr_YHS.Y_LO, Prv_YHS.Y_LO, W3_Temp_Step,
      &Final_YHS.Y_LO);
      *W3_Count = 0;
    } else {
      Final_YHS.SRC_H = Prv_YHS.SRC_H;
      Final_YHS.SRC_H = CORRECTDEGREE(Final_YHS.SRC_H, 360);
      Final_YHS.SRC_S = Prv_YHS.SRC_S;
      Final_YHS.SRC_Y = Prv_YHS.SRC_Y;

      Final_YHS.H_UP = Prv_YHS.H_UP;
      Final_YHS.H_UP = CORRECTDEGREE(Final_YHS.H_UP, 360);
      Final_YHS.S_UP = Prv_YHS.S_UP;
      Final_YHS.Y_UP = Prv_YHS.Y_UP;

      Final_YHS.H_LO = Prv_YHS.H_LO;
      Final_YHS.H_LO = CORRECTDEGREE(Final_YHS.H_LO, 360);
      Final_YHS.S_LO = Prv_YHS.S_LO;
      Final_YHS.Y_LO = Prv_YHS.Y_LO;
      *W3_Count += 1;
    }

    // Final_YHS.SRC_H = (Prv_YHS.SRC_H * (100 - Blend_Ratio) +
    //   Curr_YHS.SRC_H * Blend_Ratio + 50)/100;
    // Final_YHS.SRC_H = CORRECTDEGREE(Final_YHS.SRC_H, 360);
    // Final_YHS.SRC_S = (Prv_YHS.SRC_S * (100 - Blend_Ratio) +
    //   Curr_YHS.SRC_S * Blend_Ratio + 50)/100;
    // Final_YHS.SRC_Y = (Prv_YHS.SRC_Y * (100 - Blend_Ratio) +
    //   Curr_YHS.SRC_Y * Blend_Ratio + 50)/100;
    //
    // Final_YHS.H_UP = (Prv_YHS.H_UP * (100 - Blend_Ratio) +
    //   Curr_YHS.H_UP * Blend_Ratio + 50)/100;
    // Final_YHS.H_UP = CORRECTDEGREE(Final_YHS.H_UP, 360);
    // Final_YHS.S_UP = (Prv_YHS.S_UP * (100 - Blend_Ratio) +
    //   Curr_YHS.S_UP * Blend_Ratio + 50)/100;
    // Final_YHS.Y_UP = (Prv_YHS.Y_UP * (100 - Blend_Ratio) +
    //   Curr_YHS.Y_UP * Blend_Ratio + 50)/100;
    //
    // Final_YHS.H_LO = (Prv_YHS.H_LO * (100 - Blend_Ratio) +
    //   Curr_YHS.H_LO * Blend_Ratio + 50)/100;
    // Final_YHS.H_LO = CORRECTDEGREE(Final_YHS.H_LO, 360);
    // Final_YHS.S_LO = (Prv_YHS.S_LO * (100 - Blend_Ratio) +
    //   Curr_YHS.S_LO * Blend_Ratio + 50)/100;
    // Final_YHS.Y_LO = (Prv_YHS.Y_LO * (100 - Blend_Ratio) +
    //   Curr_YHS.Y_LO * Blend_Ratio + 50)/100;

    AICOLOR_LOG_IF(AICOLORdebug, "[%s()] W3 Curr(%d), Y(%d/%d/%d), "
      "H(%d/%d/%d), S(%d/%d/%d)\n", __FUNCTION__, Param.w3_use_default,
      Curr_YHS.SRC_Y, Curr_YHS.Y_UP, Curr_YHS.Y_LO,
      Curr_YHS.SRC_H, Curr_YHS.H_UP, Curr_YHS.H_LO,
      Curr_YHS.SRC_S, Curr_YHS.S_UP, Curr_YHS.S_LO);
    AICOLOR_LOG_IF(AICOLORdebug, "[%s()] W3 Prv, Y(%d/%d/%d), "
      "H(%d/%d/%d), S(%d/%d/%d)\n", __FUNCTION__,
      Prv_YHS.SRC_Y, Prv_YHS.Y_UP, Prv_YHS.Y_LO,
      Prv_YHS.SRC_H, Prv_YHS.H_UP, Prv_YHS.H_LO,
      Prv_YHS.SRC_S, Prv_YHS.S_UP, Prv_YHS.S_LO);
    AICOLOR_LOG_IF(AICOLORdebug, "[%s()] W3 Final, Y(%d/%d/%d), "
      "H(%d/%d/%d), S(%d/%d/%d)\n", __FUNCTION__,
      Final_YHS.SRC_Y, Final_YHS.Y_UP, Final_YHS.Y_LO,
      Final_YHS.SRC_H, Final_YHS.H_UP, Final_YHS.H_LO,
      Final_YHS.SRC_S, Final_YHS.S_UP, Final_YHS.S_LO);

    csmcs_out->w3_yhs_bound.SRC_H = info_prv->w3_yhs_bound.SRC_H
      = Final_YHS.SRC_H;
    csmcs_out->w3_yhs_bound.SRC_S = info_prv->w3_yhs_bound.SRC_S
      = Final_YHS.SRC_S;
    csmcs_out->w3_yhs_bound.SRC_Y = info_prv->w3_yhs_bound.SRC_Y
      = Final_YHS.SRC_Y;
    csmcs_out->w3_yhs_bound.H_UP = info_prv->w3_yhs_bound.H_UP
      = Final_YHS.H_UP;
    csmcs_out->w3_yhs_bound.H_LO = info_prv->w3_yhs_bound.H_LO
      = Final_YHS.H_LO;
    csmcs_out->w3_yhs_bound.S_UP = info_prv->w3_yhs_bound.S_UP
      = Final_YHS.S_UP;
    csmcs_out->w3_yhs_bound.S_LO = info_prv->w3_yhs_bound.S_LO
      = Final_YHS.S_LO;
    csmcs_out->w3_yhs_bound.Y_UP = info_prv->w3_yhs_bound.Y_UP
      = Final_YHS.Y_UP;
    csmcs_out->w3_yhs_bound.Y_LO = info_prv->w3_yhs_bound.Y_LO
      = Final_YHS.Y_LO;
  }
}

void FW_AICOLOR_CALCULATE(
  const AICOLOR_IN_STRUCT& aicolor_in_struct,     // read only
  AICOLOR_OUT_STRUCT& aicolor_out_struct,         // write
  AICOLOR_INOUT_STRUCT& aicolor_inout_struct) {   // read, write
  /*
   * SET ADB CMD
   */
  // Dump smoothcolor intermediate result debug info if debugDump is true
  AICOLORdebug = mtk::isphal::GET_PROP("vendor.debug.fwaicolor.dump",
             0);  // necessary log for intermediate steps
  AICOLORMinWgt = mtk::isphal::GET_PROP("vendor.debug.fwaicolor.minwgt",
             0);  // Minimum Weight
  AICOLOR_YRto = mtk::isphal::GET_PROP("vendor.debug.fwaicolor.minwgtY",
             0);  // Minimum Weight Refine Y
  AICOLOR_HSRto = mtk::isphal::GET_PROP("vendor.debug.fwaicolor.minwgtHS",
             0);  // Minimum Weight Refine H/S
  AICOLORInk = mtk::isphal::GET_PROP("vendor.debug.fwaicolor.ink",
             0);  // Ink Mode
  AICOLOROfstSmooth = mtk::isphal::GET_PROP("vendor.debug.fwaicolor.ofstsmooth",
             0);  // Race Mode
  MBOOL AICOLOR_IP_UnitTest = MFALSE;  // SmoothCOLOR Unit Test On/Off
  AICOLOR_IP_UnitTest = mtk::isphal::GET_PROP("vendor.debug.fwaicolor.ut", 0);
  AICOLORWinEn = mtk::isphal::GET_PROP("vendor.debug.fwaicolor.win.manual",
             0);  // Manual Mode for AI Color Window Enable
  En_YHS_Target = mtk::isphal::GET_PROP("vendor.debug.fwaicolor.yhstgt", 0);
  if (En_YHS_Target) {
  W1_Y_Target = mtk::isphal::GET_PROP("vendor.debug.fwaicolor.w1.ofst.y", 0);
  W1_H_Target = mtk::isphal::GET_PROP("vendor.debug.fwaicolor.w1.ofst.h", 0);
  W1_S_Target = mtk::isphal::GET_PROP("vendor.debug.fwaicolor.w1.ofst.s", 0);
  W2_Y_Target = mtk::isphal::GET_PROP("vendor.debug.fwaicolor.w2.ofst.y", 0);
  W2_H_Target = mtk::isphal::GET_PROP("vendor.debug.fwaicolor.w2.ofst.h", 0);
  W2_S_Target = mtk::isphal::GET_PROP("vendor.debug.fwaicolor.w2.ofst.s", 0);
  W3_Y_Target = mtk::isphal::GET_PROP("vendor.debug.fwaicolor.w3.ofst.y", 0);
  W3_H_Target = mtk::isphal::GET_PROP("vendor.debug.fwaicolor.w3.ofst.h", 0);
  W3_S_Target = mtk::isphal::GET_PROP("vendor.debug.fwaicolor.w3.ofst.s", 0);
  }

  /*
   * Initial readonly parameters AICOLOR_IN_STRUCT
   */
  const bool& ai_assisted_color_flag = aicolor_in_struct.AI_ASSISTED_COLOR_FLAG;
  const bool& aiseg_flag = aicolor_in_struct.AISEG_FLAG;
  const uint32_t* csmcso = aicolor_in_struct.CSMCSO;
  const bool& is_capture = aicolor_in_struct.IS_CAPTURE;
  const bool& is_simple_capture = aicolor_in_struct.IS_SIMPLE_CAPTURE;
  const uint32_t& upper_ct = aicolor_in_struct.UPPER_CT;
  const uint32_t& lower_ct = aicolor_in_struct.LOWER_CT;
  const int32_t& upper_lv = aicolor_in_struct.UPPER_LV;
  const int32_t& lower_lv = aicolor_in_struct.LOWER_LV;
  const AICOLOR_INFO& rAICOLOR_INFO = aicolor_in_struct.aicolor_info;
  const bool camera_switch_flag = rAICOLOR_INFO.Camera_Switch_Flag;
  // const mtk::isphal::CAMERA_TUNING_FD_INFO_T& FD_INFO =
  //  aicolor_in_struct.fd_info;
  const AICOLOR_ISP_DB_INDEX& rAICOLOR_DB_INDEX =
    aicolor_in_struct.aicolor_db_index;
  const isp_fwaicolor_Param& DB_FWAICOLOR_LV_LO_CT_LO =
    aicolor_in_struct.db_fwaicolor_lv_lo_ct_lo;
  const isp_fwaicolor_Param& DB_FWAICOLOR_LV_LO_CT_UP =
    aicolor_in_struct.db_fwaicolor_lv_lo_ct_up;
  const isp_fwaicolor_Param& DB_FWAICOLOR_LV_UP_CT_LO =
    aicolor_in_struct.db_fwaicolor_lv_up_ct_lo;
  const isp_fwaicolor_Param& DB_FWAICOLOR_LV_UP_CT_UP =
    aicolor_in_struct.db_fwaicolor_lv_up_ct_up;
  const isp_aicolorparam_Param& DB_AICOLOR_PARAM =
    aicolor_in_struct.db_aicolor_param;
  ISP_AICOLOR_PRV_INFO* info_prv = aicolor_inout_struct.info_prv;
  int32_t aicolor_conf_thr = DB_AICOLOR_PARAM.VAICOLOR_PARAM_TEMP_CONF;
  int32_t aicolor_conf_stable_thr = (aicolor_conf_thr + 1) >> 1;

  if (aicolor_out_struct.aicolor_tbl == NULL ||
     ((aicolor_inout_struct.aicolor_prv == NULL) && (is_capture)) ||
     ((aicolor_inout_struct.vaicolor_prv == NULL) && (!is_capture))) {
    AICOLOR_LOG_IF(AICOLORdebug, "[%s()] Pointer aicolor_tbl or "
                                 "aicolor_prv is NULL\n", __FUNCTION__);
    return;
  }

  /*
   * Initial read/write parameters AICOLOR_OUT_STRUCT
   */
  mtk_img_uapi_regmap_raw_csmc& wAICOLOR_TBL =
    *(aicolor_out_struct.aicolor_tbl);  // AICOLOR output for CSMC
  AICOLOR_EXIF_INFO* wEXIF_INFO = aicolor_out_struct.exif_info;

  /*
   * Initial read/write parameters AICOLOR_INOUT_STRUCT
   */
  mtk_img_uapi_regmap_raw_csmc& rwAICOLOR_PRV = (is_capture == true) ?
    (*(aicolor_inout_struct.aicolor_prv)) :
    (*(aicolor_inout_struct.vaicolor_prv));  // AICOLOR output of previousFrame
  bool& is_first_time = aicolor_inout_struct.IS_FIRST_TIME;

  if (!is_capture) {
    AICOLOR_LOG_IF(AICOLORdebug, "[%s()] YHS PRV Input, "
      "W1 Y(%d/%d/%d), H(%d/%d/%d), S(%d/%d/%d), "
      "W2 Y(%d/%d/%d), H(%d/%d/%d), S(%d/%d/%d), "
      "W3 Y(%d/%d/%d), H(%d/%d/%d), S(%d/%d/%d)\n",
      __FUNCTION__,
      info_prv->w1_yhs_bound.SRC_Y, info_prv->w1_yhs_bound.Y_UP,
      info_prv->w1_yhs_bound.Y_LO,
      info_prv->w1_yhs_bound.SRC_H, info_prv->w1_yhs_bound.H_UP,
      info_prv->w1_yhs_bound.H_LO,
      info_prv->w1_yhs_bound.SRC_S, info_prv->w1_yhs_bound.S_UP,
      info_prv->w1_yhs_bound.S_LO,
      info_prv->w2_yhs_bound.SRC_Y, info_prv->w2_yhs_bound.Y_UP,
      info_prv->w2_yhs_bound.Y_LO,
      info_prv->w2_yhs_bound.SRC_H, info_prv->w2_yhs_bound.H_UP,
      info_prv->w2_yhs_bound.H_LO,
      info_prv->w2_yhs_bound.SRC_S, info_prv->w2_yhs_bound.S_UP,
      info_prv->w2_yhs_bound.S_LO,
      info_prv->w3_yhs_bound.SRC_Y, info_prv->w3_yhs_bound.Y_UP,
      info_prv->w3_yhs_bound.Y_LO,
      info_prv->w3_yhs_bound.SRC_H, info_prv->w3_yhs_bound.H_UP,
      info_prv->w3_yhs_bound.H_LO,
      info_prv->w3_yhs_bound.SRC_S, info_prv->w3_yhs_bound.S_UP,
      info_prv->w3_yhs_bound.S_LO);
  }

  /*
   * Log to check infomation
   */
  AICOLOR_LOG_IF(AICOLORdebug, "[%s()] is_first_time = %d, "
                 "ai_assisted_color_flag = %d, aiseg_flag = %d, is_capture = %d"
                 ", is_simple_capture = %d, upper_ct = %d, lower_ct = %d, "
                 "upper_lv = %d, lower_lv = %d, rAICOLOR_INFO.FRAME_ID = %d, "
                 "rAICOLOR_INFO.RealLV = %d, rAICOLOR_INFO.NoPrefCCT = %d\n",
                 __FUNCTION__, is_first_time, ai_assisted_color_flag, aiseg_flag
                 , is_capture, is_simple_capture, upper_ct, lower_ct, upper_lv,
                 lower_lv, rAICOLOR_INFO.FRAME_ID, rAICOLOR_INFO.RealLV,
                 rAICOLOR_INFO.NoPrefCCT);

  /*
   * Assign parameter
   */
  ISP_INTERPOLATION_AICOLOR_PARAM_T AICOLOR_INTERP_PARAM;
  AICOLOR_INTERP_PARAM.is_first_time = is_first_time;
  AICOLOR_INTERP_PARAM.ai_assisted_color_flag = ai_assisted_color_flag;
  AICOLOR_INTERP_PARAM.is_capture = is_capture;
  AICOLOR_INTERP_PARAM.is_simple_capture = is_simple_capture;
  AICOLOR_INTERP_PARAM.y_spd = DB_AICOLOR_PARAM.AICOLOR_PARAM_LUM_SPD;
  AICOLOR_INTERP_PARAM.h_spd = DB_AICOLOR_PARAM.AICOLOR_PARAM_HUE_SPD;
  AICOLOR_INTERP_PARAM.s_spd = DB_AICOLOR_PARAM.AICOLOR_PARAM_SAT_SPD;
  AICOLOR_INTERP_PARAM.w1_ai_sta_en =
    DB_AICOLOR_PARAM.AICOLOR_PARAM_W1_AI_STA_EN;
  AICOLOR_INTERP_PARAM.w2_ai_sta_en =
    DB_AICOLOR_PARAM.AICOLOR_PARAM_W2_AI_STA_EN;
  AICOLOR_INTERP_PARAM.w3_ai_sta_en =
    DB_AICOLOR_PARAM.AICOLOR_PARAM_W3_AI_STA_EN;
  AICOLOR_INTERP_PARAM.w1_aicolor_wei =
    aicolor_inout_struct.VAICOLOR_WEIGHT.WEI_OBJ_PERSON;
  AICOLOR_INTERP_PARAM.w2_aicolor_wei =
    aicolor_inout_struct.VAICOLOR_WEIGHT.WEI_OBJ_PLANT;
  AICOLOR_INTERP_PARAM.w3_aicolor_wei =
    aicolor_inout_struct.VAICOLOR_WEIGHT.WEI_OBJ_SKY;
  AICOLOR_INTERP_PARAM.w1_aicolor_conf =
    aicolor_inout_struct.VAICOLOR_CONF->CONF_OBJ_CNT_PERSON;
  AICOLOR_INTERP_PARAM.w2_aicolor_conf =
    aicolor_inout_struct.VAICOLOR_CONF->CONF_OBJ_CNT_PLANT;
  AICOLOR_INTERP_PARAM.w3_aicolor_conf =
    aicolor_inout_struct.VAICOLOR_CONF->CONF_OBJ_CNT_SKY;
  AICOLOR_INTERP_PARAM.tgt_en.w1_y_tgt_en =  // 0;
    (DB_AICOLOR_PARAM.AICOLOR_PARAM_RSV_2 >> 24) & 0x07;
  AICOLOR_INTERP_PARAM.tgt_en.w1_h_tgt_en =  // 5;
    (DB_AICOLOR_PARAM.AICOLOR_PARAM_RSV_2 >> 21) & 0x07;
  AICOLOR_INTERP_PARAM.tgt_en.w1_s_tgt_en =  // 6;
    (DB_AICOLOR_PARAM.AICOLOR_PARAM_RSV_2 >> 18) & 0x07;
  AICOLOR_INTERP_PARAM.tgt_en.w2_y_tgt_en =  // 0;
    (DB_AICOLOR_PARAM.AICOLOR_PARAM_RSV_2 >> 15) & 0x07;
  AICOLOR_INTERP_PARAM.tgt_en.w2_h_tgt_en =  // 5;
    (DB_AICOLOR_PARAM.AICOLOR_PARAM_RSV_2 >> 12) & 0x07;
  AICOLOR_INTERP_PARAM.tgt_en.w2_s_tgt_en =  // 6;
    (DB_AICOLOR_PARAM.AICOLOR_PARAM_RSV_2 >> 9) & 0x07;
  AICOLOR_INTERP_PARAM.tgt_en.w3_y_tgt_en =  // 0;
    (DB_AICOLOR_PARAM.AICOLOR_PARAM_RSV_2 >> 6) & 0x07;
  AICOLOR_INTERP_PARAM.tgt_en.w3_h_tgt_en =  // 5;
    (DB_AICOLOR_PARAM.AICOLOR_PARAM_RSV_2 >> 3) & 0x07;
  AICOLOR_INTERP_PARAM.tgt_en.w3_s_tgt_en =  // 6;
    DB_AICOLOR_PARAM.AICOLOR_PARAM_RSV_2 & 0x07;

  if (AICOLOR_IP_UnitTest == true) {
    //--- if unit test, menu LV/CT for UT ---//
    AICOLOR_INTERP_PARAM.real_mired = 1000000 / 5000;   // Real Mired CT
    AICOLOR_INTERP_PARAM.upper_mired = 1000000 / 5500;  // Upper Mired CT
    AICOLOR_INTERP_PARAM.lower_mired = 1000000 / 4000;  // Lower Mired CT
    AICOLOR_INTERP_PARAM.real_lv = 60;    // Real LV
    AICOLOR_INTERP_PARAM.upper_lv = 100;  // Upper LV
    AICOLOR_INTERP_PARAM.lower_lv = 50;   // Lower LV
  } else {
    //--- else real phone setting ---//
    // Mired color temperature, and avoid divide to 0
    // Real Mired CT
    AICOLOR_INTERP_PARAM.real_mired = (rAICOLOR_INFO.NoPrefCCT == 0)
                            ? 1000000
                            : 1000000 / rAICOLOR_INFO.NoPrefCCT;
    AICOLOR_INTERP_PARAM.upper_mired = (upper_ct == 0)  // Upper Mired CT
                            ? 1000000
                            : (1000000 / upper_ct);
    AICOLOR_INTERP_PARAM.lower_mired = (lower_ct == 0)  // Lower Mired CT
                            ? 1000000
                            : (1000000 / lower_ct);
    AICOLOR_INTERP_PARAM.real_lv = rAICOLOR_INFO.RealLV;   // Real LV
    AICOLOR_INTERP_PARAM.upper_lv = upper_lv;  // Upper LV
    AICOLOR_INTERP_PARAM.lower_lv = lower_lv;  // Lower LV
  }

  /*
   * MinWgt mode
   */
  if (!(AICOLORMinWgt & 0x01)) {
    // Assign DB for MinWgt
    AICOLOR_INTERP_PARAM.min_wgt_param.MinWgt_Y_En =
      DB_AICOLOR_PARAM.VAICOLOR_PARAM_RSV_0 & 0x02;
    AICOLOR_INTERP_PARAM.min_wgt_param.MinWgt_H_En =
      DB_AICOLOR_PARAM.VAICOLOR_PARAM_RSV_0 & 0x04;
    AICOLOR_INTERP_PARAM.min_wgt_param.MinWgt_S_En =
      DB_AICOLOR_PARAM.VAICOLOR_PARAM_RSV_0 & 0x08;
  } else {
    AICOLOR_INTERP_PARAM.min_wgt_param.MinWgt_Y_En = AICOLORMinWgt & 0x02;
    AICOLOR_INTERP_PARAM.min_wgt_param.MinWgt_H_En = AICOLORMinWgt & 0x04;
    AICOLOR_INTERP_PARAM.min_wgt_param.MinWgt_S_En = AICOLORMinWgt & 0x08;
  }

  if (!((AICOLOR_YRto >> 16) & 0x01)) {
    // Assign DB for MinWgt
    AICOLOR_INTERP_PARAM.min_wgt_param.MinWgt_Adv_En =
      (DB_AICOLOR_PARAM.AICOLOR_PARAM_RSV_0 >> 16) & 0x01;
    AICOLOR_INTERP_PARAM.min_wgt_param.Y_pos_ratio =
      (DB_AICOLOR_PARAM.AICOLOR_PARAM_RSV_0 >> 8) & 0xFF;
    AICOLOR_INTERP_PARAM.min_wgt_param.Y_neg_ratio =
      DB_AICOLOR_PARAM.AICOLOR_PARAM_RSV_0 & 0xFF;
    AICOLOR_INTERP_PARAM.min_wgt_param.H_pos_ratio =
      (DB_AICOLOR_PARAM.AICOLOR_PARAM_RSV_1 >> 24) & 0xFF;
    AICOLOR_INTERP_PARAM.min_wgt_param.H_neg_ratio =
      (DB_AICOLOR_PARAM.AICOLOR_PARAM_RSV_1 >> 16) & 0xFF;
    AICOLOR_INTERP_PARAM.min_wgt_param.S_pos_ratio =
      (DB_AICOLOR_PARAM.AICOLOR_PARAM_RSV_1 >> 8) & 0xFF;
    AICOLOR_INTERP_PARAM.min_wgt_param.S_neg_ratio =
      DB_AICOLOR_PARAM.AICOLOR_PARAM_RSV_1 & 0xFF;
  } else {
    AICOLOR_INTERP_PARAM.min_wgt_param.MinWgt_Adv_En =
      (AICOLOR_YRto >> 16) & 0x01;
    AICOLOR_INTERP_PARAM.min_wgt_param.Y_pos_ratio =
      (AICOLOR_YRto >> 8) & 0xFF;
    AICOLOR_INTERP_PARAM.min_wgt_param.Y_neg_ratio =
      AICOLOR_YRto & 0xFF;
    AICOLOR_INTERP_PARAM.min_wgt_param.H_pos_ratio =
      (AICOLOR_HSRto >> 24) & 0xFF;
    AICOLOR_INTERP_PARAM.min_wgt_param.H_neg_ratio =
      (AICOLOR_HSRto >> 16) & 0xFF;
    AICOLOR_INTERP_PARAM.min_wgt_param.S_pos_ratio =
      (AICOLOR_HSRto >> 8) & 0xFF;
    AICOLOR_INTERP_PARAM.min_wgt_param.S_neg_ratio =
      AICOLOR_HSRto & 0xFF;
  }

  // set first frame to speed up IIR convergence
  if (is_first_time == true) {
    // if (!camera_switch_flag) {
      AICOLOR_LOG_IF(AICOLORdebug, "[%s()] Initialize as LL DB param "
                                 "when is_first_time\n", __FUNCTION__);
      ASSIGN_CSMC_PRV(rwAICOLOR_PRV, DB_FWAICOLOR_LV_LO_CT_LO);
    // }
    ASSIGN_YHS_BND_PRV(rwAICOLOR_PRV, info_prv);
    info_prv->w1_db_index_flag = false;
    info_prv->w2_db_index_flag = false;
    info_prv->w3_db_index_flag = false;
    info_prv->w1_status = eObjStatusAppear;
    info_prv->w2_status = eObjStatusAppear;
    info_prv->w3_status = eObjStatusAppear;
  }

  if (!is_capture) {
    int32_t w1_temp_conf = AICOLOR_INTERP_PARAM.w1_aicolor_conf;
    int32_t w2_temp_conf = AICOLOR_INTERP_PARAM.w2_aicolor_conf;
    int32_t w3_temp_conf = AICOLOR_INTERP_PARAM.w3_aicolor_conf;
    if (wEXIF_INFO) {
      // Assign Previous YHS to EXIF
      wEXIF_INFO->SW_AICOLOR_W1_PRV_Y =
        (info_prv->w1_yhs_bound.SRC_Y << 20)
        + (info_prv->w1_yhs_bound.Y_UP << 10)
        +  info_prv->w1_yhs_bound.Y_LO;
      wEXIF_INFO->SW_AICOLOR_W1_PRV_H =
        (info_prv->w1_yhs_bound.SRC_H << 20)
        + (info_prv->w1_yhs_bound.H_UP << 10)
        +  info_prv->w1_yhs_bound.H_LO;
      wEXIF_INFO->SW_AICOLOR_W1_PRV_S =
        (info_prv->w1_yhs_bound.SRC_S << 20)
        + (info_prv->w1_yhs_bound.S_UP << 10)
        +  info_prv->w1_yhs_bound.S_LO;
      wEXIF_INFO->SW_AICOLOR_W2_PRV_Y =
        (info_prv->w2_yhs_bound.SRC_Y << 20)
        + (info_prv->w2_yhs_bound.Y_UP << 10)
        +  info_prv->w2_yhs_bound.Y_LO;
      wEXIF_INFO->SW_AICOLOR_W2_PRV_H =
        (info_prv->w2_yhs_bound.SRC_H << 20)
        + (info_prv->w2_yhs_bound.H_UP << 10)
        +  info_prv->w2_yhs_bound.H_LO;
      wEXIF_INFO->SW_AICOLOR_W2_PRV_S =
        (info_prv->w2_yhs_bound.SRC_S << 20)
        + (info_prv->w2_yhs_bound.S_UP << 10)
        +  info_prv->w2_yhs_bound.S_LO;
      wEXIF_INFO->SW_AICOLOR_W3_PRV_Y =
        (info_prv->w3_yhs_bound.SRC_Y << 20)
        + (info_prv->w3_yhs_bound.Y_UP << 10)
        +  info_prv->w3_yhs_bound.Y_LO;
      wEXIF_INFO->SW_AICOLOR_W3_PRV_H =
        (info_prv->w3_yhs_bound.SRC_H << 20)
        + (info_prv->w3_yhs_bound.H_UP << 10)
        +  info_prv->w3_yhs_bound.H_LO;
      wEXIF_INFO->SW_AICOLOR_W3_PRV_S =
        (info_prv->w3_yhs_bound.SRC_S << 20)
        + (info_prv->w3_yhs_bound.S_UP << 10)
        +  info_prv->w3_yhs_bound.S_LO;
      wEXIF_INFO->SW_VAICOLOR_FINAL_TEMP_CONF_W1 =
        AICOLOR_INTERP_PARAM.w1_aicolor_conf;
      wEXIF_INFO->SW_VAICOLOR_FINAL_TEMP_CONF_W2 =
        AICOLOR_INTERP_PARAM.w2_aicolor_conf;
      wEXIF_INFO->SW_VAICOLOR_FINAL_TEMP_CONF_W3 =
        AICOLOR_INTERP_PARAM.w3_aicolor_conf;
    }

    AICOLOR_LOG_IF(AICOLORdebug, "[%s()] AI Color Weight(%d/%d/%d), "
                                 "AI Color Confidence input(%d/%d/%d)\n",
      __FUNCTION__, AICOLOR_INTERP_PARAM.w1_aicolor_wei,
                  AICOLOR_INTERP_PARAM.w2_aicolor_wei,
                  AICOLOR_INTERP_PARAM.w3_aicolor_wei,
                  AICOLOR_INTERP_PARAM.w1_aicolor_conf,
                  AICOLOR_INTERP_PARAM.w2_aicolor_conf,
                  AICOLOR_INTERP_PARAM.w3_aicolor_conf);

    uint32_t w1_dbidx_diff = 0;
    uint32_t w2_dbidx_diff = 0;
    uint32_t w3_dbidx_diff = 0;

    if (info_prv->w1_db_index_flag == true) {
      Calculate_DBIndex_Diff(info_prv, rAICOLOR_DB_INDEX, &w1_dbidx_diff);
    }
    if (info_prv->w2_db_index_flag == true) {
      Calculate_DBIndex_Diff(info_prv, rAICOLOR_DB_INDEX, &w2_dbidx_diff);
    }
    if (info_prv->w3_db_index_flag == true) {
      Calculate_DBIndex_Diff(info_prv, rAICOLOR_DB_INDEX, &w3_dbidx_diff);
    }

    // Calculate Temporal confidence by weighting
    if (AICOLOR_INTERP_PARAM.w1_aicolor_wei) {
      AICOLOR_INTERP_PARAM.w1_aicolor_conf =
        (AICOLOR_INTERP_PARAM.w1_aicolor_conf < aicolor_conf_thr) ?
        (AICOLOR_INTERP_PARAM.w1_aicolor_conf + 1) : aicolor_conf_thr;
    } else {
      if (w1_dbidx_diff >= 1) {
        AICOLOR_INTERP_PARAM.w1_aicolor_conf =
          (AICOLOR_INTERP_PARAM.w1_aicolor_conf > 0) ?
          (AICOLOR_INTERP_PARAM.w1_aicolor_conf - 1):0;
      }
    }

    if (AICOLOR_INTERP_PARAM.w2_aicolor_wei) {
      AICOLOR_INTERP_PARAM.w2_aicolor_conf =
        (AICOLOR_INTERP_PARAM.w2_aicolor_conf < aicolor_conf_thr) ?
        (AICOLOR_INTERP_PARAM.w2_aicolor_conf + 1) : aicolor_conf_thr;
    } else {
      if (w2_dbidx_diff >= 1) {
        AICOLOR_INTERP_PARAM.w2_aicolor_conf =
          (AICOLOR_INTERP_PARAM.w2_aicolor_conf > 0) ?
          (AICOLOR_INTERP_PARAM.w2_aicolor_conf - 1):0;
      }
    }

    if (AICOLOR_INTERP_PARAM.w3_aicolor_wei) {
      AICOLOR_INTERP_PARAM.w3_aicolor_conf =
        (AICOLOR_INTERP_PARAM.w3_aicolor_conf < aicolor_conf_thr) ?
        (AICOLOR_INTERP_PARAM.w3_aicolor_conf + 1) : aicolor_conf_thr;
    } else {
      if (w3_dbidx_diff >= 1) {
        AICOLOR_INTERP_PARAM.w3_aicolor_conf =
          (AICOLOR_INTERP_PARAM.w3_aicolor_conf > 0) ?
          (AICOLOR_INTERP_PARAM.w3_aicolor_conf - 1):0;
      }
    }
    aicolor_inout_struct.VAICOLOR_CONF->CONF_OBJ_CNT_PERSON =
    AICOLOR_INTERP_PARAM.w1_aicolor_conf;
    aicolor_inout_struct.VAICOLOR_CONF->CONF_OBJ_CNT_PLANT =
    AICOLOR_INTERP_PARAM.w2_aicolor_conf;
    aicolor_inout_struct.VAICOLOR_CONF->CONF_OBJ_CNT_SKY =
    AICOLOR_INTERP_PARAM.w3_aicolor_conf;

    // Check W1/W2/W3 object status
    if ((w1_temp_conf == 0) && (AICOLOR_INTERP_PARAM.w1_aicolor_conf == 1)) {
      info_prv->w1_status = eObjStatusAppear;
    }
    if ((w2_temp_conf == 0) && (AICOLOR_INTERP_PARAM.w2_aicolor_conf == 1)) {
      info_prv->w2_status = eObjStatusAppear;
    }
    if ((w3_temp_conf == 0) && (AICOLOR_INTERP_PARAM.w3_aicolor_conf == 1)) {
      info_prv->w3_status = eObjStatusAppear;
    }
    if ((w1_temp_conf == 1) && (AICOLOR_INTERP_PARAM.w1_aicolor_conf == 0)) {
      info_prv->w1_status = eObjStatusGone;
    }
    if ((w2_temp_conf == 1) && (AICOLOR_INTERP_PARAM.w2_aicolor_conf == 0)) {
      info_prv->w2_status = eObjStatusGone;
    }
    if ((w3_temp_conf == 1) && (AICOLOR_INTERP_PARAM.w3_aicolor_conf == 0)) {
      info_prv->w3_status = eObjStatusGone;
    }
    if (AICOLOR_INTERP_PARAM.w1_aicolor_conf >= aicolor_conf_stable_thr) {
      info_prv->w1_status = eObjStatusStable;
    }
    if (AICOLOR_INTERP_PARAM.w2_aicolor_conf >= aicolor_conf_stable_thr) {
      info_prv->w2_status = eObjStatusStable;
    }
    if (AICOLOR_INTERP_PARAM.w3_aicolor_conf >= aicolor_conf_stable_thr) {
      info_prv->w3_status = eObjStatusStable;
    }

    // Check W1/W2/W3 confidence
    // If confidence = conf_thr & wei != 0, record CT/LV Index
    if ((AICOLOR_INTERP_PARAM.w1_aicolor_conf == aicolor_conf_thr) &&
         (AICOLOR_INTERP_PARAM.w1_aicolor_wei)) {
      info_prv->w1_db_index.db_index_ll =
        rAICOLOR_DB_INDEX.INDEX_FWAICOLOR_LV_LO_CT_LO;
      info_prv->w1_db_index.db_index_lu =
        rAICOLOR_DB_INDEX.INDEX_FWAICOLOR_LV_LO_CT_UP;
      info_prv->w1_db_index.db_index_ul =
        rAICOLOR_DB_INDEX.INDEX_FWAICOLOR_LV_UP_CT_LO;
      info_prv->w1_db_index.db_index_uu =
        rAICOLOR_DB_INDEX.INDEX_FWAICOLOR_LV_UP_CT_UP;
      info_prv->w1_db_index_flag = true;
    }

    if ((AICOLOR_INTERP_PARAM.w2_aicolor_conf == aicolor_conf_thr) &&
         (AICOLOR_INTERP_PARAM.w2_aicolor_wei)) {
      info_prv->w2_db_index.db_index_ll =
        rAICOLOR_DB_INDEX.INDEX_FWAICOLOR_LV_LO_CT_LO;
      info_prv->w2_db_index.db_index_lu =
        rAICOLOR_DB_INDEX.INDEX_FWAICOLOR_LV_LO_CT_UP;
      info_prv->w2_db_index.db_index_ul =
        rAICOLOR_DB_INDEX.INDEX_FWAICOLOR_LV_UP_CT_LO;
      info_prv->w2_db_index.db_index_uu =
        rAICOLOR_DB_INDEX.INDEX_FWAICOLOR_LV_UP_CT_UP;
      info_prv->w2_db_index_flag = true;
    }

    if ((AICOLOR_INTERP_PARAM.w3_aicolor_conf == aicolor_conf_thr) &&
         (AICOLOR_INTERP_PARAM.w3_aicolor_wei)) {
      info_prv->w3_db_index.db_index_ll =
        rAICOLOR_DB_INDEX.INDEX_FWAICOLOR_LV_LO_CT_LO;
      info_prv->w3_db_index.db_index_lu =
        rAICOLOR_DB_INDEX.INDEX_FWAICOLOR_LV_LO_CT_UP;
      info_prv->w3_db_index.db_index_ul =
        rAICOLOR_DB_INDEX.INDEX_FWAICOLOR_LV_UP_CT_LO;
      info_prv->w3_db_index.db_index_uu =
        rAICOLOR_DB_INDEX.INDEX_FWAICOLOR_LV_UP_CT_UP;
      info_prv->w3_db_index_flag = true;
    }
  }

  // Initialize CSMCS Stability Parameter
  ISP_AICOLOR_CSMCS_STB_PARAM csmcs_stb_param;
  int32_t csmcso_countrto_thr = 30;  // 0-100
  csmcs_stb_param.csmcso_count_thr =
    (aicolor_inout_struct.VAICOLOR_FD.FD_W *
     aicolor_inout_struct.VAICOLOR_FD.FD_H * csmcso_countrto_thr) /
    (aicolor_inout_struct.VAICOLOR_FD.CSMCS_PIXEL_NUM * 100);
  csmcs_stb_param.w1_wei_thr =
    DB_AICOLOR_PARAM.VAICOLOR_PARAM_RSV_1 & 0xFF;
  csmcs_stb_param.w2_wei_thr =
    (DB_AICOLOR_PARAM.VAICOLOR_PARAM_RSV_1 >> 8) & 0xFF;
  csmcs_stb_param.w3_wei_thr =
    (DB_AICOLOR_PARAM.VAICOLOR_PARAM_RSV_1 >> 16) & 0xFF;
  // InterCSMCSOStabilityParam(AICOLOR_INTERP_PARAM, &csmcs_stb_param,
  //                       DB_FWAICOLOR_LV_LO_CT_LO, DB_FWAICOLOR_LV_LO_CT_UP,
  //                       DB_FWAICOLOR_LV_UP_CT_LO, DB_FWAICOLOR_LV_UP_CT_UP);
  csmcs_stb_param.w1_step_u = csmcs_stb_param.w2_step_u =
  csmcs_stb_param.w3_step_u = csmcs_stb_param.w1_step_d =
  csmcs_stb_param.w2_step_d = csmcs_stb_param.w3_step_d =
    DB_AICOLOR_PARAM.VAICOLOR_PARAM_CSMCS_BLD_RTO;
  csmcs_stb_param.w1_delay_frame_u =
    DB_AICOLOR_PARAM.VAICOLOR_PARAM_RSV_2 & 0xFF;
  csmcs_stb_param.w2_delay_frame_u =
    (DB_AICOLOR_PARAM.VAICOLOR_PARAM_RSV_2 >> 8) & 0xFF;
  csmcs_stb_param.w3_delay_frame_u =
    (DB_AICOLOR_PARAM.VAICOLOR_PARAM_RSV_2 >> 16) & 0xFF;
  csmcs_stb_param.w1_delay_frame_d =
    DB_AICOLOR_PARAM.VAICOLOR_PARAM_RSV_3 & 0xFF;
  csmcs_stb_param.w2_delay_frame_d =
    (DB_AICOLOR_PARAM.VAICOLOR_PARAM_RSV_3 >> 8) & 0xFF;
  csmcs_stb_param.w3_delay_frame_d =
    (DB_AICOLOR_PARAM.VAICOLOR_PARAM_RSV_3 >> 16) & 0xFF;

  // Initialize TargetOffset Stability Parameter
  AICOLOR_INTERP_PARAM.tgt_ofst_prv =
    aicolor_inout_struct.tgt_ofst_prv;
  AICOLOR_INTERP_PARAM.tgt_ofst_param.is_first_time =
    is_first_time;
  AICOLOR_INTERP_PARAM.tgt_ofst_param.is_capture =
    is_capture;
  if (info_prv->w1_status == eObjStatusAppear) {
    AICOLOR_INTERP_PARAM.tgt_ofst_param.step =
      csmcs_stb_param.w1_step_u;
    AICOLOR_INTERP_PARAM.tgt_ofst_param.count_thr =
      csmcs_stb_param.w1_delay_frame_u;
  } else {
    AICOLOR_INTERP_PARAM.tgt_ofst_param.step =
      csmcs_stb_param.w1_step_d;
    AICOLOR_INTERP_PARAM.tgt_ofst_param.count_thr =
      csmcs_stb_param.w1_delay_frame_d;
  }

  AICOLOR_LOG_IF(AICOLORdebug, "[%s()] w1_ai_sta_en = %d, w2_ai_sta_en = %d, "
                          "w3_ai_sta_en = %d, w1/w2/w3_status(%d/%d/%d)\n",
                   __FUNCTION__, AICOLOR_INTERP_PARAM.w1_ai_sta_en,
                   AICOLOR_INTERP_PARAM.w2_ai_sta_en,
                   AICOLOR_INTERP_PARAM.w3_ai_sta_en,
              info_prv->w1_status, info_prv->w2_status, info_prv->w3_status);

  ISP_AICOLOR_CSMCS_OUT csmcs_out = {0};
  if (csmcso && ai_assisted_color_flag && aiseg_flag) {
    // Unpack CSMCS output
    Unpack_CSMCS(csmcso, csmcs_out);
    // Transform YUV to YHS if csmcs_valid is valid
    if (csmcs_out.w1_yuv_bound.counter != 0) {
      csmcs_out.w1_csmcs_valid = true;
      AICOLOR_LOG_IF(AICOLORdebug, "[%s()] W1 do YUV2YHS_AICOLOR_BOUND!",
                   __FUNCTION__);
      YUV2YHS_AICOLOR_BOUND(csmcs_out.w1_yuv_bound,
        csmcs_out.w1_yhs_bound, eAISegPerson);
    }
    if (csmcs_out.w2_yuv_bound.counter != 0) {
      csmcs_out.w2_csmcs_valid = true;
      AICOLOR_LOG_IF(AICOLORdebug, "[%s()] W2 do YUV2YHS_AICOLOR_BOUND!",
                   __FUNCTION__);
      YUV2YHS_AICOLOR_BOUND(csmcs_out.w2_yuv_bound,
        csmcs_out.w2_yhs_bound, eAISegPlant);
    }
    if (csmcs_out.w3_yuv_bound.counter != 0) {
      csmcs_out.w3_csmcs_valid = true;
      AICOLOR_LOG_IF(AICOLORdebug, "[%s()] W3 do YUV2YHS_AICOLOR_BOUND!",
                   __FUNCTION__);
      YUV2YHS_AICOLOR_BOUND(csmcs_out.w3_yuv_bound,
        csmcs_out.w3_yhs_bound, eAISegSky);
    }
  } else {
    AICOLOR_LOG_IF(AICOLORdebug, "[%s()] Don't do Unpack_CSMCS!\n"
                                 "ai_assisted_color_flag = %d\n"
                                 "aiseg_flag = %d\n",
                   __FUNCTION__, ai_assisted_color_flag, aiseg_flag);
  }

  /*if (AICOLOR_IP_UnitTest == true) {
    //--- if unit test, menu LV/CT for UT ---//
    AICOLOR_INTERP_PARAM.real_mired = 1000000 / 5000;   // Real Mired CT
    AICOLOR_INTERP_PARAM.upper_mired = 1000000 / 5500;  // Upper Mired CT
    AICOLOR_INTERP_PARAM.lower_mired = 1000000 / 4000;  // Lower Mired CT
    AICOLOR_INTERP_PARAM.real_lv = 60;    // Real LV
    AICOLOR_INTERP_PARAM.upper_lv = 100;  // Upper LV
    AICOLOR_INTERP_PARAM.lower_lv = 50;   // Lower LV
  } else {
    //--- else real phone setting ---//
    // Mired color temperature, and avoid divide to 0
    // Real Mired CT
    AICOLOR_INTERP_PARAM.real_mired = (rAICOLOR_INFO.NoPrefCCT == 0)
                            ? 1000000
                            : 1000000 / rAICOLOR_INFO.NoPrefCCT;
    AICOLOR_INTERP_PARAM.upper_mired = (upper_ct == 0)  // Upper Mired CT
                            ? 1000000
                            : (1000000 / upper_ct);
    AICOLOR_INTERP_PARAM.lower_mired = (lower_ct == 0)  // Lower Mired CT
                            ? 1000000
                            : (1000000 / lower_ct);
    AICOLOR_INTERP_PARAM.real_lv = rAICOLOR_INFO.RealLV;   // Real LV
    AICOLOR_INTERP_PARAM.upper_lv = upper_lv;  // Upper LV
    AICOLOR_INTERP_PARAM.lower_lv = lower_lv;  // Lower LV
  }*/

  // decide which kind of params will be interpolated
  // Statistic from CSMCSO(CSMCSO Mode) / Statistic from DB param(Manual Mode)
  AICOLOR_INTERP_PARAM.w1_interpolation_mode = 0;
  AICOLOR_INTERP_PARAM.w2_interpolation_mode = 0;
  AICOLOR_INTERP_PARAM.w3_interpolation_mode = 0;
  AICOLOR_INTERP_PARAM.w1_use_default = false;
  AICOLOR_INTERP_PARAM.w2_use_default = false;
  AICOLOR_INTERP_PARAM.w3_use_default = false;
  if (AICOLOR_INTERP_PARAM.w1_ai_sta_en == 1) {
    // W1 Statistic from CSMCSO
    AICOLOR_INTERP_PARAM.w1_interpolation_mode = 1;
    if ((csmcso == nullptr) || ((csmcs_out.w1_csmcs_valid == false) &&
         (AICOLOR_INTERP_PARAM.w1_aicolor_wei == 0) &&
         (AICOLOR_INTERP_PARAM.w1_aicolor_conf == 0))) {
      AICOLOR_INTERP_PARAM.w1_use_default = true;
    }
  } else {
    // W1 from Manual Mode
    AICOLOR_INTERP_PARAM.w1_interpolation_mode = 2;
  }
  if (AICOLOR_INTERP_PARAM.w2_ai_sta_en == 1) {
    // W2 Statistic from CSMCSO
    AICOLOR_INTERP_PARAM.w2_interpolation_mode = 1;
    if ((csmcso == nullptr) || (csmcs_out.w2_csmcs_valid == false) ||
         (AICOLOR_INTERP_PARAM.w2_aicolor_conf == 0)) {
      AICOLOR_INTERP_PARAM.w2_use_default = true;
    }
  } else {
    // W2 from Manual Mode
    AICOLOR_INTERP_PARAM.w2_interpolation_mode = 2;
  }
  if (AICOLOR_INTERP_PARAM.w3_ai_sta_en == 1) {
    // W2 Statistic from CSMCSO
    AICOLOR_INTERP_PARAM.w3_interpolation_mode = 1;
    if ((csmcso == nullptr) || (csmcs_out.w3_csmcs_valid == false) ||
         (AICOLOR_INTERP_PARAM.w3_aicolor_conf == 0)) {
      AICOLOR_INTERP_PARAM.w3_use_default = true;
    }
  } else {
    // W3 from Manual Mode
    AICOLOR_INTERP_PARAM.w3_interpolation_mode = 2;
  }

  AICOLOR_LOG_IF(AICOLORdebug, "[%s()] InterMode W1/W2/W3 = (%d/%d/%d), "
                               "AIColor_Conf W1/W2/W3 = (%d/%d/%d), "
                               "Use default W1/W2/W3 = (%d/%d/%d)\n",
              __FUNCTION__, AICOLOR_INTERP_PARAM.w1_interpolation_mode,
                            AICOLOR_INTERP_PARAM.w2_interpolation_mode,
                            AICOLOR_INTERP_PARAM.w3_interpolation_mode,
                            AICOLOR_INTERP_PARAM.w1_aicolor_conf,
                            AICOLOR_INTERP_PARAM.w2_aicolor_conf,
                            AICOLOR_INTERP_PARAM.w3_aicolor_conf,
                            AICOLOR_INTERP_PARAM.w1_use_default,
                            AICOLOR_INTERP_PARAM.w2_use_default,
                            AICOLOR_INTERP_PARAM.w3_use_default);

  PARAM_AIWINDOW Param_AIW1 = {0};
  PARAM_AIWINDOW Param_AIW2 = {0};
  PARAM_AIWINDOW Param_AIW3 = {0};

  // manual mode
  InterFWAICOLOR_DB_MANUAL(AICOLOR_INTERP_PARAM,
                             DB_FWAICOLOR_LV_LO_CT_LO,
                             DB_FWAICOLOR_LV_LO_CT_UP,
                             DB_FWAICOLOR_LV_UP_CT_LO,
                             DB_FWAICOLOR_LV_UP_CT_UP,
                             rwAICOLOR_PRV, 1);

  // CSMCS stability for MCNR & AI-Color On
  if (!is_capture) {
    CSMCS_Stability(info_prv, AICOLOR_INTERP_PARAM,
      &csmcs_out, csmcs_stb_param);
  }

  if (((!ai_assisted_color_flag) || (!aiseg_flag) || is_simple_capture ||
      (rAICOLOR_INFO.RealLV < DB_AICOLOR_PARAM.AICOLOR_PARAM_LV_TH)) &&
      (is_capture)) {
    // --- if simple capture or the flag is invalid, don't do FW_AICOLOR ---//
    AICOLOR_LOG_IF(AICOLORdebug, "[%s()] Don't do InterFWAICOLOR_DB_CSMCSO! "
                                 "ai_assisted_color_flag = %d, "
                                 "aiseg_flag = %d, "
                                 "is_simple_capture = %d, "
                                 "RealLV = %d , AICOLOR_PARAM_LV_TH = %d\n",
                  __FUNCTION__, ai_assisted_color_flag, aiseg_flag,
                  is_simple_capture, rAICOLOR_INFO.RealLV,
                  DB_AICOLOR_PARAM.AICOLOR_PARAM_LV_TH);
  } else {
    // interpolation mode 1
    InterFWAICOLOR_DB_CSMCSO(AICOLOR_INTERP_PARAM, csmcs_out,
                              DB_FWAICOLOR_LV_LO_CT_LO,
                              DB_FWAICOLOR_LV_LO_CT_UP,
                              DB_FWAICOLOR_LV_UP_CT_LO,
                              DB_FWAICOLOR_LV_UP_CT_UP,
                              rwAICOLOR_PRV, 1,
                              Param_AIW1, Param_AIW2, Param_AIW3);
  }

  /*
   * Force some control registers to specific value
   */
  AICOLOR_LOG_IF(AICOLORdebug, "[%s()] Control Register for CSMC: \n",
                 __FUNCTION__);
  // FW Decide CSMC_W1_EN
  if (DB_AICOLOR_PARAM.AICOLOR_PARAM_W1_AI_STA_EN) {
    if (is_capture) {
      wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W1_EN =
        DB_AICOLOR_PARAM.CSMC_W1_EN
        && csmcs_out.w1_csmcs_valid && Param_AIW1.SRC_valid
        && ai_assisted_color_flag && aiseg_flag;
    } else {
      wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W1_EN =
        DB_AICOLOR_PARAM.CSMC_W1_EN;
    }
    AICOLOR_LOG_IF(AICOLORdebug, "[%s()] CSMC_W1_EN = %d, CSMC_W1_EN(DB) = %d, "
                   "w1_csmcs_valid = %d, SRC_valid(W1) = %d\n",
                   __FUNCTION__, wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W1_EN,
                   DB_AICOLOR_PARAM.CSMC_W1_EN, csmcs_out.w1_csmcs_valid,
                   Param_AIW1.SRC_valid);
  } else if (DB_AICOLOR_PARAM.AICOLOR_PARAM_W1_LOCAL_EN) {
    wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W1_EN = DB_AICOLOR_PARAM.CSMC_W1_EN
    && ai_assisted_color_flag && aiseg_flag;
    AICOLOR_LOG_IF(AICOLORdebug, "[%s()] CSMC_W1_EN = %d, CSMC_W1_EN(DB) = %d\n"
                   , __FUNCTION__, wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W1_EN,
                   DB_AICOLOR_PARAM.CSMC_W1_EN);
  } else {
    wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W1_EN = DB_AICOLOR_PARAM.CSMC_W1_EN;
    AICOLOR_LOG_IF(AICOLORdebug, "[%s()] CSMC_W1_EN = %d, CSMC_W1_EN(DB) = %d\n"
                   , __FUNCTION__, wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W1_EN,
                   DB_AICOLOR_PARAM.CSMC_W1_EN);
  }
  // FW Decide CSMC_W2_EN
  if (DB_AICOLOR_PARAM.AICOLOR_PARAM_W2_AI_STA_EN) {
    if (is_capture) {
      wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W2_EN =
        DB_AICOLOR_PARAM.CSMC_W2_EN
        && csmcs_out.w2_csmcs_valid && Param_AIW2.SRC_valid
        && ai_assisted_color_flag && aiseg_flag;
    } else {
      wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W2_EN =
        DB_AICOLOR_PARAM.CSMC_W2_EN;
    }
    AICOLOR_LOG_IF(AICOLORdebug, "[%s()] CSMC_W2_EN = %d, CSMC_W2_EN(DB) = %d, "
                   "w2_csmcs_valid = %d, SRC_valid(W2) = %d\n",
                   __FUNCTION__, wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W2_EN,
                   DB_AICOLOR_PARAM.CSMC_W2_EN, csmcs_out.w2_csmcs_valid,
                   Param_AIW2.SRC_valid);
  } else if (DB_AICOLOR_PARAM.AICOLOR_PARAM_W2_LOCAL_EN) {
    wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W2_EN = DB_AICOLOR_PARAM.CSMC_W2_EN
    && ai_assisted_color_flag && aiseg_flag;
    AICOLOR_LOG_IF(AICOLORdebug, "[%s()] CSMC_W2_EN = %d, CSMC_W2_EN(DB) = %d\n"
                   , __FUNCTION__, wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W2_EN,
                   DB_AICOLOR_PARAM.CSMC_W2_EN);
  } else {
    wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W2_EN = DB_AICOLOR_PARAM.CSMC_W2_EN;
    AICOLOR_LOG_IF(AICOLORdebug, "[%s()] CSMC_W2_EN = %d, CSMC_W2_EN(DB) = %d\n"
                   , __FUNCTION__, wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W2_EN,
                   DB_AICOLOR_PARAM.CSMC_W2_EN);
  }
  // FW Decide CSMC_W3_EN
  if (DB_AICOLOR_PARAM.AICOLOR_PARAM_W3_AI_STA_EN) {
    if (is_capture) {
      wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W3_EN =
        DB_AICOLOR_PARAM.CSMC_W3_EN
        && csmcs_out.w3_csmcs_valid && Param_AIW3.SRC_valid
        && ai_assisted_color_flag && aiseg_flag;
    } else {
      wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W3_EN =
        DB_AICOLOR_PARAM.CSMC_W3_EN;
    }
    AICOLOR_LOG_IF(AICOLORdebug, "[%s()] CSMC_W3_EN = %d, CSMC_W3_EN(DB) = %d, "
                   "w3_csmcs_valid = %d, SRC_valid(W3) = %d\n",
                   __FUNCTION__, wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W3_EN,
                   DB_AICOLOR_PARAM.CSMC_W3_EN, csmcs_out.w3_csmcs_valid,
                   Param_AIW3.SRC_valid);
  } else if (DB_AICOLOR_PARAM.AICOLOR_PARAM_W3_LOCAL_EN) {
    wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W3_EN = DB_AICOLOR_PARAM.CSMC_W3_EN
    && ai_assisted_color_flag && aiseg_flag;
    AICOLOR_LOG_IF(AICOLORdebug, "[%s()] CSMC_W3_EN = %d, CSMC_W3_EN(DB) = %d\n"
                   , __FUNCTION__, wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W3_EN,
                   DB_AICOLOR_PARAM.CSMC_W3_EN);
  } else {
    wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W3_EN = DB_AICOLOR_PARAM.CSMC_W3_EN;
    AICOLOR_LOG_IF(AICOLORdebug, "[%s()] CSMC_W3_EN = %d, CSMC_W3_EN(DB) = %d\n"
                   , __FUNCTION__, wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W3_EN,
                   DB_AICOLOR_PARAM.CSMC_W3_EN);
  }

  // FW Decide CSMC_W1_WGT_EN, CSMC_W2_WGT_EN, CSMC_W3_WGT_EN
  wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W1_WGT_EN =
    DB_AICOLOR_PARAM.AICOLOR_PARAM_W1_LOCAL_EN &&
    ai_assisted_color_flag && aiseg_flag &&
    (rAICOLOR_INFO.RealLV >= DB_AICOLOR_PARAM.AICOLOR_PARAM_LV_TH);
  wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W2_WGT_EN =
    DB_AICOLOR_PARAM.AICOLOR_PARAM_W2_LOCAL_EN &&
    ai_assisted_color_flag && aiseg_flag &&
    (rAICOLOR_INFO.RealLV >= DB_AICOLOR_PARAM.AICOLOR_PARAM_LV_TH);
  wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W3_WGT_EN =
    DB_AICOLOR_PARAM.AICOLOR_PARAM_W3_LOCAL_EN &&
    ai_assisted_color_flag && aiseg_flag &&
    (rAICOLOR_INFO.RealLV >= DB_AICOLOR_PARAM.AICOLOR_PARAM_LV_TH);
  // If not capture mode, do not open WGT_EN
  if (!is_capture) {
    wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W1_WGT_EN = 0;
    wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W2_WGT_EN = 0;
    wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W3_WGT_EN = 0;
  }
  AICOLOR_LOG_IF(AICOLORdebug, "[%s()] CSMC_W1_WGT_EN = %d, "
                 "CSMC_W2_WGT_EN = %d, CSMC_W3_WGT_EN = %d\n", __FUNCTION__,
                   wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W1_WGT_EN,
                   wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W2_WGT_EN,
                   wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W3_WGT_EN);

  /*
   * Assign CSMCS HW registers from rwAICOLOR_PRV
   */
  ASSIGN_CSMC(wAICOLOR_TBL, rwAICOLOR_PRV);

  /*
   * Assign Manual Setting for CSMCS HW registers
   */
  if (AICOLORInk & 0x01) {
    wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W1_INK_EN = 0;
    wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W2_INK_EN = 0;
    wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W3_INK_EN = 0;
    if (AICOLORInk & 0x02) {
      wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W1_INK_EN = 1;
    }
    if (AICOLORInk & 0x04) {
      wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W2_INK_EN = 1;
    }
    if (AICOLORInk & 0x08) {
      wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W3_INK_EN = 1;
    }
  }
  if (AICOLORWinEn & 0x01) {
    wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W1_EN = 0;
    wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W2_EN = 0;
    wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W3_EN = 0;
    if (AICOLORWinEn & 0x02) {
      wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W1_EN = 1;
    }
    if (AICOLORWinEn & 0x04) {
      wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W2_EN = 1;
    }
    if (AICOLORWinEn & 0x08) {
      wAICOLOR_TBL.CSMC_CM_CONTROL.bits.CSMC_W3_EN = 1;
    }
  }

  /*
   * Set some registers to new status
   */
  is_first_time = false;  // Clear initialize flag

  /*
   * Set sw_tag value
   */
  if (wEXIF_INFO) {
    ASSIGN_AICOLOR_EXIF(wEXIF_INFO, rAICOLOR_INFO, rAICOLOR_DB_INDEX,
                        AICOLOR_INTERP_PARAM, upper_ct, lower_ct, aiseg_flag,
                        DB_AICOLOR_PARAM, csmcs_out, Param_AIW1, Param_AIW2,
                        Param_AIW3, wAICOLOR_TBL);
  }
  AICOLOR_LOG_IF(AICOLORdebug, "[%s()] FW_AICOLOR_CALCULATE End!\n",
                 __FUNCTION__);
}
