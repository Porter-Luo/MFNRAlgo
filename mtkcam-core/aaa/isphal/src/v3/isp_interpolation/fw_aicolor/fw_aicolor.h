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

#ifndef AAA_ISPHAL_SRC_V3_ISP_INTERPOLATION_FW_AICOLOR_FW_AICOLOR_H_
#define AAA_ISPHAL_SRC_V3_ISP_INTERPOLATION_FW_AICOLOR_FW_AICOLOR_H_

#include <isphal/IspControls.h>
// #include <ispfeature.h>
#include <BasicModule/auto/isp/isp_db_Type.h>
// #include <ispif_fw_db.h>
#include <camsys/mtk_cam_metabuf.h>  // metabuffer
#include <imgsys/mtk_img_metabuf.h>  // metabuffer

struct AICOLOR_EXIF_INFO {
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
  int32_t SW_AICOLOR_RSV0;
  int32_t SW_AICOLOR_RSV1;
  int32_t SW_AICOLOR_RSV2;
  int32_t SW_AICOLOR_RSV3;
  int32_t SW_AICOLOR_Y_W1_RATIO;
  int32_t SW_AICOLOR_H_W1_RATIO;
  int32_t SW_AICOLOR_S_W1_RATIO;
  int32_t SW_AICOLOR_Y_W2_RATIO;
  int32_t SW_AICOLOR_H_W2_RATIO;
  int32_t SW_AICOLOR_S_W2_RATIO;
  int32_t SW_AICOLOR_Y_W3_RATIO;
  int32_t SW_AICOLOR_H_W3_RATIO;
  int32_t SW_AICOLOR_S_W3_RATIO;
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
};

typedef struct {
  uint32_t FRAME_ID;           // frame id
  int32_t RealLV;              // i4RealLightValue_x10
  uint32_t NoPrefCCT;          // a_rAWBOutput.rAWBInfo.i4CCT
} AICOLOR_INFO;

typedef struct {
  uint32_t& INDEX_FWAICOLOR_LV_LO_CT_LO;  // DB INDEX FWAICOLOR_LV_LO_CT_LO
  uint32_t& INDEX_FWAICOLOR_LV_LO_CT_UP;  // DB INDEX FWAICOLOR_LV_LO_CT_UP
  uint32_t& INDEX_FWAICOLOR_LV_UP_CT_LO;  // DB INDEX FWAICOLOR_LV_UP_CT_LO
  uint32_t& INDEX_FWAICOLOR_LV_UP_CT_UP;  // DB INDEX FWAICOLOR_LV_UP_CT_UP
  uint32_t& INDEX_AICOLOR_PARAM;          // DB INDEX AICOLOR_PARAM
} AICOLOR_ISP_DB_INDEX;  // read only, index of the ISP_DB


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
  mtk_img_uapi_regmap_raw_csmc* aicolor_prv;  // AICOLOR output of previousFrame
  bool& IS_FIRST_TIME;                        // True if it is first time
} AICOLOR_INOUT_STRUCT;  // read, write


void FW_AICOLOR_CALCULATE(
  const AICOLOR_IN_STRUCT& aicolor_in_struct,  // read only
  AICOLOR_OUT_STRUCT& aicolor_out_struct,      // write
  AICOLOR_INOUT_STRUCT& aicolor_inout_struct   // read, write
);  // FW for AI-Assisted Color CSMC

#endif  // AAA_ISPHAL_SRC_V3_ISP_INTERPOLATION_FW_AICOLOR_FW_AICOLOR_H_
