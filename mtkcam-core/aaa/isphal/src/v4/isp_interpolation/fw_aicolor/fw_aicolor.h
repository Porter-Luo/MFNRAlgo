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

#ifndef AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_FW_AICOLOR_FW_AICOLOR_H_
#define AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_FW_AICOLOR_FW_AICOLOR_H_

#include <isphal/IspControls.h>
// #include <ispfeature.h>
#include <BasicModule/auto/isp/isp_db_Type.h>
// #include <ispif_fw_db.h>
#include <camsys/mtk_cam_metabuf.h>  // metabuffer
#include <imgsys/mtk_img_metabuf.h>  // metabuffer

#define CURRENT_WEIGHT_IDX (2)

struct AICOLOR_EXIF_INFO {
  int32_t SW_AICOLOR_CSMC_D1A_W1_EN;
  int32_t SW_AICOLOR_CSMC_D1A_W2_EN;
  int32_t SW_AICOLOR_CSMC_D1A_W3_EN;
  int32_t SW_AICOLOR_FRAME_ID;
  int32_t SW_AICOLOR_UPPER_LV_UPPER_CT_DB_IDX;
  int32_t SW_AICOLOR_LOWER_LV_UPPER_CT_DB_IDX;
  int32_t SW_AICOLOR_UPPER_LV_LOWER_CT_DB_IDX;
  int32_t SW_AICOLOR_LOWER_LV_LOWER_CT_DB_IDX;
  int32_t SW_AICOLOR_PARAM_DB_IDX;
  int32_t SW_AICOLOR_ALGO_VER;
  int32_t SW_AICOLOR_IS_CAPTURE;
  int32_t SW_AICOLOR_IS_SIMPLE_CAPTURE;
  int32_t SW_AICOLOR_UP_CT;
  int32_t SW_AICOLOR_LOW_CT;
  int32_t SW_AICOLOR_UP_LV;
  int32_t SW_AICOLOR_LOW_LV;
  int32_t SW_AICOLOR_NO_PREF_CCT;
  int32_t SW_AICOLOR_REAL_LV;
  int32_t SW_AICOLOR_DB_VER;
  int32_t SW_AICOLOR_LUM_SPEED;
  int32_t SW_AICOLOR_HUE_SPEED;
  int32_t SW_AICOLOR_SAT_SPEED;
  int32_t SW_AICOLOR_LV_TH;
  int32_t SW_AICOLOR_W1_AI_STA_EN;
  int32_t SW_AICOLOR_W1_LOCAL_EN;
  int32_t SW_AICOLOR_W2_AI_STA_EN;
  int32_t SW_AICOLOR_W2_LOCAL_EN;
  int32_t SW_AICOLOR_W3_AI_STA_EN;
  int32_t SW_AICOLOR_W3_LOCAL_EN;
  int32_t SW_AICOLOR_INPUT_AI_ASSISTED_COLOR_FLAG;
  int32_t SW_AICOLOR_INPUT_AISEG_FLAG;
  int32_t SW_AICOLOR_CSMCS_W1_VALID;
  int32_t SW_AICOLOR_CSMCS_W2_VALID;
  int32_t SW_AICOLOR_CSMCS_W3_VALID;
  int32_t SW_AICOLOR_W1_IN_Y_LO;
  int32_t SW_AICOLOR_W1_IN_Y_UP;
  int32_t SW_AICOLOR_W1_IN_Y_SOURCE;
  int32_t SW_AICOLOR_W1_IN_H_LO;
  int32_t SW_AICOLOR_W1_IN_H_UP;
  int32_t SW_AICOLOR_W1_IN_H_SOURCE;
  int32_t SW_AICOLOR_W1_IN_S_LO;
  int32_t SW_AICOLOR_W1_IN_S_UP;
  int32_t SW_AICOLOR_W1_IN_S_SOURCE;
  int32_t SW_AICOLOR_W2_IN_Y_LO;
  int32_t SW_AICOLOR_W2_IN_Y_UP;
  int32_t SW_AICOLOR_W2_IN_Y_SOURCE;
  int32_t SW_AICOLOR_W2_IN_H_LO;
  int32_t SW_AICOLOR_W2_IN_H_UP;
  int32_t SW_AICOLOR_W2_IN_H_SOURCE;
  int32_t SW_AICOLOR_W2_IN_S_LO;
  int32_t SW_AICOLOR_W2_IN_S_UP;
  int32_t SW_AICOLOR_W2_IN_S_SOURCE;
  int32_t SW_AICOLOR_W3_IN_Y_LO;
  int32_t SW_AICOLOR_W3_IN_Y_UP;
  int32_t SW_AICOLOR_W3_IN_Y_SOURCE;
  int32_t SW_AICOLOR_W3_IN_H_LO;
  int32_t SW_AICOLOR_W3_IN_H_UP;
  int32_t SW_AICOLOR_W3_IN_H_SOURCE;
  int32_t SW_AICOLOR_W3_IN_S_LO;
  int32_t SW_AICOLOR_W3_IN_S_UP;
  int32_t SW_AICOLOR_W3_IN_S_SOURCE;
  int32_t SW_AICOLOR_W1_OUT_Y_LO;
  int32_t SW_AICOLOR_W1_OUT_Y_UP;
  int32_t SW_AICOLOR_W1_OUT_Y_TARGET;
  int32_t SW_AICOLOR_W1_OUT_H_LO;
  int32_t SW_AICOLOR_W1_OUT_H_UP;
  int32_t SW_AICOLOR_W1_OUT_H_TARGET;
  int32_t SW_AICOLOR_W1_OUT_S_LO;
  int32_t SW_AICOLOR_W1_OUT_S_UP;
  int32_t SW_AICOLOR_W1_OUT_S_TARGET;
  int32_t SW_AICOLOR_W2_OUT_Y_LO;
  int32_t SW_AICOLOR_W2_OUT_Y_UP;
  int32_t SW_AICOLOR_W2_OUT_Y_TARGET;
  int32_t SW_AICOLOR_W2_OUT_H_LO;
  int32_t SW_AICOLOR_W2_OUT_H_UP;
  int32_t SW_AICOLOR_W2_OUT_H_TARGET;
  int32_t SW_AICOLOR_W2_OUT_S_LO;
  int32_t SW_AICOLOR_W2_OUT_S_UP;
  int32_t SW_AICOLOR_W2_OUT_S_TARGET;
  int32_t SW_AICOLOR_W3_OUT_Y_LO;
  int32_t SW_AICOLOR_W3_OUT_Y_UP;
  int32_t SW_AICOLOR_W3_OUT_Y_TARGET;
  int32_t SW_AICOLOR_W3_OUT_H_LO;
  int32_t SW_AICOLOR_W3_OUT_H_UP;
  int32_t SW_AICOLOR_W3_OUT_H_TARGET;
  int32_t SW_AICOLOR_W3_OUT_S_LO;
  int32_t SW_AICOLOR_W3_OUT_S_UP;
  int32_t SW_AICOLOR_W3_OUT_S_TARGET;
  int32_t SW_AICOLOR_W1_PRV_Y;
  int32_t SW_AICOLOR_W1_PRV_H;
  int32_t SW_AICOLOR_W1_PRV_S;
  int32_t SW_AICOLOR_W2_PRV_Y;
  int32_t SW_AICOLOR_W2_PRV_H;
  int32_t SW_AICOLOR_W2_PRV_S;
  int32_t SW_AICOLOR_W3_PRV_Y;
  int32_t SW_AICOLOR_W3_PRV_H;
  int32_t SW_AICOLOR_W3_PRV_S;
  int32_t SW_AICOLOR_RSV0;
  int32_t SW_AICOLOR_RSV1;
  int32_t SW_AICOLOR_RSV2;
  int32_t SW_AICOLOR_RSV3;
  int32_t SW_VAICOLOR_RSV0;
  int32_t SW_VAICOLOR_RSV1;
  int32_t SW_VAICOLOR_RSV2;
  int32_t SW_VAICOLOR_RSV3;
  int32_t SW_VAICOLOR_FINAL_TEMP_CONF_W1;
  int32_t SW_VAICOLOR_FINAL_TEMP_CONF_W2;
  int32_t SW_VAICOLOR_FINAL_TEMP_CONF_W3;
  int32_t SW_AICOLOR_Y_W1_RATIO;
  int32_t SW_AICOLOR_H_W1_RATIO;
  int32_t SW_AICOLOR_S_W1_RATIO;
  int32_t SW_AICOLOR_Y_W2_RATIO;
  int32_t SW_AICOLOR_H_W2_RATIO;
  int32_t SW_AICOLOR_S_W2_RATIO;
  int32_t SW_AICOLOR_Y_W3_RATIO;
  int32_t SW_AICOLOR_H_W3_RATIO;
  int32_t SW_AICOLOR_S_W3_RATIO;
  int32_t SW_AICOLOR_Y_W1_RATIO_LO;
  int32_t SW_AICOLOR_H_W1_RATIO_LO;
  int32_t SW_AICOLOR_S_W1_RATIO_LO;
  int32_t SW_AICOLOR_Y_W2_RATIO_LO;
  int32_t SW_AICOLOR_H_W2_RATIO_LO;
  int32_t SW_AICOLOR_S_W2_RATIO_LO;
  int32_t SW_AICOLOR_Y_W3_RATIO_LO;
  int32_t SW_AICOLOR_H_W3_RATIO_LO;
  int32_t SW_AICOLOR_S_W3_RATIO_LO;
  int32_t SW_AICOLOR_Y_W1_OFFSET;
  int32_t SW_AICOLOR_H_W1_OFFSET;
  int32_t SW_AICOLOR_S_W1_OFFSET1;
  int32_t SW_AICOLOR_S_W1_OFFSET2;
  int32_t SW_AICOLOR_S_W1_OFFSET3;
  int32_t SW_AICOLOR_Y_W2_OFFSET;
  int32_t SW_AICOLOR_H_W2_OFFSET;
  int32_t SW_AICOLOR_S_W2_OFFSET1;
  int32_t SW_AICOLOR_S_W2_OFFSET2;
  int32_t SW_AICOLOR_S_W2_OFFSET3;
  int32_t SW_AICOLOR_Y_W3_OFFSET;
  int32_t SW_AICOLOR_H_W3_OFFSET;
  int32_t SW_AICOLOR_S_W3_OFFSET1;
  int32_t SW_AICOLOR_S_W3_OFFSET2;
  int32_t SW_AICOLOR_S_W3_OFFSET3;
  int32_t SW_AICOLOR_Y_W1_VALID_UP;
  int32_t SW_AICOLOR_Y_W1_VALID_LO;
  int32_t SW_AICOLOR_H_W1_VALID_UP;
  int32_t SW_AICOLOR_H_W1_VALID_LO;
  int32_t SW_AICOLOR_S_W1_TH1;
  int32_t SW_AICOLOR_S_W1_TH2;
  int32_t SW_AICOLOR_Y_W2_VALID_UP;
  int32_t SW_AICOLOR_Y_W2_VALID_LO;
  int32_t SW_AICOLOR_H_W2_VALID_UP;
  int32_t SW_AICOLOR_H_W2_VALID_LO;
  int32_t SW_AICOLOR_S_W2_TH1;
  int32_t SW_AICOLOR_S_W2_TH2;
  int32_t SW_AICOLOR_Y_W3_VALID_UP;
  int32_t SW_AICOLOR_Y_W3_VALID_LO;
  int32_t SW_AICOLOR_H_W3_VALID_UP;
  int32_t SW_AICOLOR_H_W3_VALID_LO;
  int32_t SW_AICOLOR_S_W3_TH1;
  int32_t SW_AICOLOR_S_W3_TH2;
  int32_t SW_AICOLOR_RSV_00;
  int32_t SW_AICOLOR_RSV_01;
  int32_t SW_AICOLOR_RSV_02;
  int32_t SW_AICOLOR_RSV_03;
  int32_t SW_AICOLOR_RSV_04;
  int32_t SW_AICOLOR_RSV_05;
  int32_t SW_AICOLOR_RSV_06;
  int32_t SW_AICOLOR_RSV_07;
  int32_t SW_AICOLOR_RSV_08;
  int32_t SW_AICOLOR_RSV_09;
  int32_t SW_AICOLOR_RSV_10;
  int32_t SW_AICOLOR_RSV_11;
  int32_t SW_AICOLOR_RSV_12;
  int32_t SW_AICOLOR_RSV_13;
};

typedef struct {
  uint32_t FRAME_ID;           // frame id
  int32_t RealLV;              // i4RealLightValue_x10
  uint32_t NoPrefCCT;          // a_rAWBOutput.rAWBInfo.i4CCT
  bool Camera_Switch_Flag;
} AICOLOR_INFO;

typedef struct {
  uint32_t& INDEX_FWAICOLOR_LV_LO_CT_LO;  // DB INDEX FWAICOLOR_LV_LO_CT_LO
  uint32_t& INDEX_FWAICOLOR_LV_LO_CT_UP;  // DB INDEX FWAICOLOR_LV_LO_CT_UP
  uint32_t& INDEX_FWAICOLOR_LV_UP_CT_LO;  // DB INDEX FWAICOLOR_LV_UP_CT_LO
  uint32_t& INDEX_FWAICOLOR_LV_UP_CT_UP;  // DB INDEX FWAICOLOR_LV_UP_CT_UP
  uint32_t& INDEX_AICOLOR_PARAM;          // DB INDEX AICOLOR_PARAM
} AICOLOR_ISP_DB_INDEX;  // read only, index of the ISP_DB

typedef struct {
  int32_t db_index_ll;                    // DB Index Low LV Low CT
  int32_t db_index_lu;                    // DB Index Low LV Up CT
  int32_t db_index_ul;                    // DB Index Up LV Low CT
  int32_t db_index_uu;                    // DB Index Up LV Up CT
} AICOLOR_DB_INDEX;

typedef struct {
  int32_t Y_UP;                       // Y UPPER
  int32_t Y_LO;                       // Y LOWER
  int32_t H_UP;                       // H UPPER
  int32_t H_LO;                       // H LOWER
  int32_t S_UP;                       // S UPPER
  int32_t S_LO;                       // S LOWER
  int32_t SRC_Y;                      // SOURCE Y
  int32_t SRC_H;                      // SOURCE H
  int32_t SRC_S;                      // SOURCE S
} AICOLOR_YHS_BOUND;                  // YHS_BOUND struct

typedef struct {
  AICOLOR_YHS_BOUND w1_yhs_bound;     // W1 YHS_BOUND
  AICOLOR_YHS_BOUND w2_yhs_bound;     // W2 YHS_BOUND
  AICOLOR_YHS_BOUND w3_yhs_bound;     // W3 YHS_BOUND
  int32_t w1_frame_count;                 // W1 Frame Count for Smooth
  int32_t w2_frame_count;                 // W2 Frame Count for Smooth
  int32_t w3_frame_count;                 // W3 Frame Count for Smooth
  AICOLOR_DB_INDEX w1_db_index;       // W1 DB Index when conf is 64
  AICOLOR_DB_INDEX w2_db_index;       // W2 DB Index when conf is 64
  AICOLOR_DB_INDEX w3_db_index;       // W3 DB Index when conf is 64
  bool w1_db_index_flag;                // W1 DB Index flag
  bool w2_db_index_flag;                // W1 DB Index flag
  bool w3_db_index_flag;                // W1 DB Index flag
  int32_t w1_status;                       // W1 object status
  int32_t w2_status;                       // W2 object status
  int32_t w3_status;                       // W3 object status
} ISP_AICOLOR_PRV_INFO;

typedef struct {
  int32_t y_target;                     // W1 previous Y Target
  int32_t y_offset;                     // W1 previous Y Offset
  int32_t h_target;                     // W1 previous H Target
  int32_t h_offset1;                    // W1 previous H Offset1
  int32_t h_offset2;                    // W1 previous H Offset2
  int32_t h_offset3;                    // W1 previous H Offset3
  int32_t h_offset4;                    // W1 previous H Offset4
  int32_t h_offset5;                    // W1 previous H Offset5
  int32_t s_target;                     // W1 previous S Target
  int32_t s_offset1;                    // W1 previous S Offset1
  int32_t s_offset2;                    // W1 previous S Offset2
  int32_t s_offset3;                    // W1 previous S Offset3
  int32_t frame_count_tgt;            // W1 Frame Count for Target
  int32_t ratio_l;                      // W1 Race ratio L
  int32_t ratio_m;                      // W1 Race ratio M
  int32_t ratio_h;                      // W1 Race ratio H
  int32_t frame_count_rto;            // W1 Frame Count for RaceRatio
} VAICOLOR_TGT_OFST_INFO;

typedef struct {
  int32_t WEI_OBJ_SKY;         // AI Color weighting for Sky
  int32_t WEI_OBJ_PLANT;      // AI Color weighting for Plant
  int32_t WEI_OBJ_PERSON;     // AI Color weighting for Person
} VAICOLOR_WEI_INFO;

typedef struct {
  int32_t FD_ID;                    // FD ID
  int32_t RACE_LABEL;              // Race Label
  int32_t FD_W;                     // FD Window Width
  int32_t FD_H;                     // FD Window Height
  int32_t CSMCS_PIXEL_NUM;       // CSMCS MODE
} VAICOLOR_FD_INFO;  // FD Info

typedef struct {
  int32_t CONF_OBJ_CNT_SKY;           // AI Color Confidence for Sky
  int32_t CONF_OBJ_CNT_PLANT;        // AI Color Confidence for Plant
  int32_t CONF_OBJ_CNT_PERSON;       // AI Color Confidence for Person
} VAICOLOR_CONF_INFO;

typedef struct {
  const bool& AI_ASSISTED_COLOR_FLAG;   // True if AI_Assisted_Color is enable
  const bool& AISEG_FLAG;               // True if AI seg. map can be trust
  const uint32_t* CSMCSO;               // CSMCS output
  const bool& IS_CAPTURE;               // True if scenario is capture
  const bool& IS_SIMPLE_CAPTURE;        // True if scenario is single capture
  const uint32_t& UPPER_CT;
  const uint32_t& LOWER_CT;             // CT value of 2 end point
  const int32_t& UPPER_LV;
  const int32_t& LOWER_LV;              // LV value of 2 end point
  AICOLOR_INFO& aicolor_info;     // frame ID, CT, LV value of current frame
  mtk::isphal::CAMERA_TUNING_FD_INFO_T& fd_info;  // FD info
  AICOLOR_ISP_DB_INDEX& aicolor_db_index;         // index of the AICOLOR_ISP_DB
  isp_fwaicolor_Param& db_fwaicolor_lv_lo_ct_lo;
  isp_fwaicolor_Param& db_fwaicolor_lv_lo_ct_up;
  isp_fwaicolor_Param& db_fwaicolor_lv_up_ct_lo;
  isp_fwaicolor_Param& db_fwaicolor_lv_up_ct_up;  // DB FWAICOLOR[120] parameter
  isp_aicolorparam_Param& db_aicolor_param;    // DB AICOLOR_PARAM[1] parameter
} AICOLOR_IN_STRUCT;  // read only

typedef struct {
  mtk_img_uapi_regmap_raw_csmc* aicolor_tbl;  // AICOLOR output for CSMC
  AICOLOR_EXIF_INFO* exif_info;               // AICOLOR sw tag
} AICOLOR_OUT_STRUCT;  // write

typedef struct {
  mtk_img_uapi_regmap_raw_csmc* aicolor_prv;   // AICOLOR output of prevFrame
  mtk_img_uapi_regmap_raw_csmc* vaicolor_prv;  // VAICOLOR output of prevFrame
  bool& IS_FIRST_TIME;                        // True if it is first time
  VAICOLOR_WEI_INFO VAICOLOR_WEIGHT;     // AI Color Weighting
  VAICOLOR_CONF_INFO* VAICOLOR_CONF;     // AI Color Confidence
  ISP_AICOLOR_PRV_INFO* info_prv;  // AI Color YHS bound of prv frame
  VAICOLOR_TGT_OFST_INFO* tgt_ofst_prv;  // AI Color TargetOffset of prv frame
  VAICOLOR_FD_INFO VAICOLOR_FD;           // AI Color FD Info from aics
} AICOLOR_INOUT_STRUCT;  // read, write

void FW_AICOLOR_CALCULATE(
  const AICOLOR_IN_STRUCT& aicolor_in_struct,  // read only
  AICOLOR_OUT_STRUCT& aicolor_out_struct,      // write
  AICOLOR_INOUT_STRUCT& aicolor_inout_struct   // read, write
);  // FW for AI-Assisted Color CSMC

#endif  // AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_FW_AICOLOR_FW_AICOLOR_H_
