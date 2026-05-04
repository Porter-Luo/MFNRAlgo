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

#ifndef AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_FW_AICS_FW_AICS_H_
#define AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_FW_AICS_FW_AICS_H_

#include <isphal/IspControls.h>
// #include <ispfeature.h>
#include <BasicModule/auto/isp/isp_db_Type.h>
// #include <ispif_fw_db.h>
#include <camsys/mtk_cam_metabuf.h>  // metabuffer
#include <imgsys/mtk_img_metabuf.h>  // metabuffer

#if EN_CSMCS_D1
struct AICS_EXIF_INFO {
  int32_t SW_AICS_FRAME_ID;
  int32_t SW_AICS_UPPER_LV_UPPER_CT_DB_IDX;
  int32_t SW_AICS_LOWER_LV_UPPER_CT_DB_IDX;
  int32_t SW_AICS_UPPER_LV_LOWER_CT_DB_IDX;
  int32_t SW_AICS_LOWER_LV_LOWER_CT_DB_IDX;
  int32_t SW_AICS_PARAM_DB_IDX;
  int32_t SW_AICS_ALGO_VER;
  int32_t SW_AICS_AICSMAP_ALGO_VER;
  int32_t SW_AICS_IS_CAPTURE;
  int32_t SW_AICS_IS_SIMPLE_CAPTURE;
  int32_t SW_AICS_UP_CT;
  int32_t SW_AICS_LOW_CT;
  int32_t SW_AICS_UP_LV;
  int32_t SW_AICS_LOW_LV;
  int32_t SW_AICS_NO_PREF_CCT;
  int32_t SW_AICS_REAL_LV;
  int32_t SW_AICS_DB_VER;
  int32_t SW_AICS_FD_REFINE_RATIO_W;
  int32_t SW_AICS_FD_REFINE_RATIO_H;
  int32_t SW_AICS_Y_SPD;
  int32_t SW_AICS_UV_SPD;
  int32_t SW_AICS_INPUT_FACE_X0;
  int32_t SW_AICS_INPUT_FACE_Y0;
  int32_t SW_AICS_INPUT_FACE_X1;
  int32_t SW_AICS_INPUT_FACE_Y1;
  int32_t SW_AICS_INPUT_AI_ASSISTED_COLOR_FLAG;
  int32_t SW_AICS_INPUT_AISEG_FLAG;
  int32_t SW_AICS_INPUT_AISEG_FRAME_ID;
  int32_t SW_AICS_RSV0;
  int32_t SW_AICS_RSV1;
  int32_t SW_AICS_RSV2;
  int32_t SW_AICS_RSV3;
  int32_t SW_AICS_PARAM_RSV_0;
  int32_t SW_AICS_PARAM_RSV_1;
  int32_t SW_AICS_PARAM_RSV_2;
  int32_t SW_AICS_PARAM_RSV_3;
  int32_t SW_VAICS_INFO_CONF_SKY;
  int32_t SW_VAICS_INFO_CONF_PLANT;
  int32_t SW_VAICS_INFO_CONF_PERSON;
  int32_t SW_VAICS_INFO_CNT_RTO_SKY;
  int32_t SW_VAICS_INFO_CNT_RTO_PLANT;
  int32_t SW_VAICS_INFO_CNT_RTO_PERSON;
  int32_t SW_VAICS_WEI_CONF_SKY;
  int32_t SW_VAICS_WEI_CONF_PLANT;
  int32_t SW_VAICS_WEI_CONF_PERSON;
  int32_t SW_VAICS_WEI_CNT_SKY;
  int32_t SW_VAICS_WEI_CNT_PLANT;
  int32_t SW_VAICS_WEI_CNT_PERSON;
  int32_t SW_VAICS_WEI_LV_SKY;
  int32_t SW_VAICS_WEI_LV_PLANT;
  int32_t SW_VAICS_WEI_LV_PERSON;
  int32_t SW_VAICS_WEI_BLD_SKY;
  int32_t SW_VAICS_WEI_BLD_PLANT;
  int32_t SW_VAICS_WEI_BLD_PERSON;
  int32_t SW_VAICS_WEI_FINAL_SKY;
  int32_t SW_VAICS_WEI_FINAL_PLANT;
  int32_t SW_VAICS_WEI_FINAL_PERSON;
  int32_t SW_VAICS_WEI_N_2_SKY;
  int32_t SW_VAICS_WEI_N_2_PLANT;
  int32_t SW_VAICS_WEI_N_2_PERSON;
  int32_t SW_VAICS_WEI_N_1_SKY;
  int32_t SW_VAICS_WEI_N_1_PLANT;
  int32_t SW_VAICS_WEI_N_1_PERSON;
  int32_t SW_VAICS_FINAL_TEMP_CONF;
};

typedef struct {
  uint32_t AISEG_FRAME_ID;           // AI segmentation map frame ID
  uint32_t AISEG_SIZE_W;             // AI segmentation map size width
  uint32_t AISEG_SIZE_H;             // AI segmentation map size height
  bool AISEG_FLAG;                   // True if AI seg map can be trust
  uint8_t* AISEG_MAP;                 // AI segmentation map
  uint8_t* AICFD_MAP;                 // AI segmentation confidence map
  uint32_t BUF_SIZE;                  // working buffer size
  uint32_t MAP_SIZE;                  // Total Map size e.g.400*400*5
} AISEG_INFO;


typedef struct {
  uint32_t FRAME_ID;                  // frame id
  int32_t RealLV;                     // i4RealLightValue_x10
  uint32_t NoPrefCCT;                 // a_rAWBOutput.rAWBInfo.i4CCT
} AICS_INFO;

typedef struct {
  uint32_t& INDEX_FWAICS_LV_LO_CT_LO;  // DB INDEX FWAICS_LV_LO_CT_LO
  uint32_t& INDEX_FWAICS_LV_LO_CT_UP;  // DB INDEX FWAICS_LV_LO_CT_UP
  uint32_t& INDEX_FWAICS_LV_UP_CT_LO;  // DB INDEX FWAICS_LV_UP_CT_LO
  uint32_t& INDEX_FWAICS_LV_UP_CT_UP;  // DB INDEX FWAICS_LV_UP_CT_UP
  uint32_t& INDEX_CSMCS;               // DB INDEX CSMCS
  uint32_t& INDEX_AICS_PARAM;          // DB INDEX AICS_PARAM
  uint32_t& INDEX_AICOLOR_PARAM;       // DB INDEX AICOLOR_PARAM
} AICS_ISP_DB_INDEX;  // read only , index of the ISP_DB


typedef struct {
  const bool& AI_ASSISTED_COLOR_FLAG;      // True if AI_AssistedColor is enable
  const bool& IS_CAPTURE;                  // True if scenario is capture
  const bool& IS_SIMPLE_CAPTURE;           // True if scenario is single capture
  const uint32_t& UPPER_CT;
  const uint32_t& LOWER_CT;                // CT value of 2 end point
  const int32_t& UPPER_LV;
  const int32_t& LOWER_LV;                 // LV value of 2 end point
  const AISEG_INFO& aiseg_info;            // aiseg info
  const AICS_INFO& aics_info;              // aics info
  const mtk::isphal::CAMERA_TUNING_FD_INFO_T& fd_info;  // FD info
  const uint32_t& RRZ_IN_W;                // rrz in width
  const uint32_t& RRZ_IN_H;                // rrz in height
  const AICS_ISP_DB_INDEX& aics_db_index;  // index of the AICS_ISP_DB
  const isp_fwaics_Param& db_fwaics_lv_lo_ct_lo;
  const isp_fwaics_Param& db_fwaics_lv_lo_ct_up;
  const isp_fwaics_Param& db_fwaics_lv_up_ct_lo;
  const isp_fwaics_Param& db_fwaics_lv_up_ct_up;    // DB FWAICS[120] param
  const isp_csmcs_Param& db_csmcs;                  // DB CSMCS[1] param
  const isp_aicsparam_Param& db_aics_param;         // DB AICS_PARAM[1] param
  const isp_aicolorparam_Param& db_aicolor_param;   // DB AICOLOR_PARAM[1] param
} AICS_IN_STRUCT;  // read only

typedef struct {
  mtk_img_uapi_regmap_raw_csmcs* aics_tbl;    // AICS output(FWAICS) for CSMCS
  uint8_t* AI_WEIGHT_MAP;     // AICS output for CSMC(w*h*3bytes)(ex: 400*400)
  AICS_EXIF_INFO* exif_info;  // AICS sw tag
} AICS_OUT_STRUCT;  // write

typedef struct {
  int32_t WEI_OBJ_SKY[3];         // AI Color weighting for Sky
  int32_t WEI_OBJ_PLANT[3];      // AI Color weighting for Plant
  int32_t WEI_OBJ_PERSON[3];     // AI Color weighting for Person
  int32_t CONF_OBJ_SKY;           // AI Color Confidence for Sky
  int32_t CONF_OBJ_PLANT;        // AI Color Confidence for Plant
  int32_t CONF_OBJ_PERSON;       // AI Color Confidence for Person
} VAICS_OBJ_WEI_INFO;  // Weighting & Confidence

typedef struct {
  int32_t FD_ID;                    // FD ID
  int32_t RACE_LABEL;              // Race Label
  int32_t COUNT;                    // Count for FD ID
  int32_t FD_W;                     // FD Window Width
  int32_t FD_H;                     // FD Window Height
  int32_t CSMCS_PIXEL_NUM;       // CSMCS MODE
} VAICS_FD_INFO;  // FD Info

typedef struct {
  mtk_img_uapi_regmap_raw_csmcs* aics_prv;   // AICS output of previous frame
  mtk_img_uapi_regmap_raw_csmcs* vaics_prv;  // VAICS output of previous frame
  bool& IS_FIRST_TIME;                      // True if it is first time
  uint8_t* BUFADDR;   // WorkBuffer(Tile=4,W=400,H=400)->(H/Tile+14)*W*3(Bytes)
  VAICS_OBJ_WEI_INFO& WEIGHT;  // AI Color Weighting & Confidence
  VAICS_FD_INFO& FINAL_FD_INFO;         // AI Color FD Info
} AICS_INOUT_STRUCT;  // read, write

// return buffer size(Byte)
uint32_t FW_AICS_BUFSIZE_QUERY(const AISEG_INFO& aiseg_info);

void FW_AICS_CALCULATE(
  const AICS_IN_STRUCT& aics_in_struct,  // read only
  AICS_OUT_STRUCT& aics_out_struct,      // write
  AICS_INOUT_STRUCT& aics_inout_struct   // read, write
);  // FW for AI-Assisted Color CSMCS
#endif

#endif  // AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_FW_AICS_FW_AICS_H_
