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
/* MediaTek Inc. (C) 2023. All rights reserved.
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

#ifndef AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_FW_CSSNR_FW_CSSNR_H_
#define AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_FW_CSSNR_FW_CSSNR_H_

#include <isphal/IspControls.h>
// #include <ispfeature.h>
#include <BasicModule/auto/isp/isp_db_Type.h>
// #include <ispif_fw_db.h>
#include <camsys/mtk_cam_metabuf.h>  // metabuffer
#include <imgsys/mtk_img_metabuf.h>  // metabuffer

struct CSSNR_EXIF_INFO {
  int32_t SW_CSSNR_EN;
  int32_t SW_CSSNR_VER;
  int32_t SW_CSSNR_GLOBAL_GAIN;
  int32_t SW_CSSNR_SEGM_CLASS1;
  int32_t SW_CSSNR_SEGM_GAIN1;
  int32_t SW_CSSNR_SEGM_CV_THH1;
  int32_t SW_CSSNR_SEGM_CV_THL1;
  int32_t SW_CSSNR_SEGM_CLASS2;
  int32_t SW_CSSNR_SEGM_GAIN2;
  int32_t SW_CSSNR_SEGM_CV_THH2;
  int32_t SW_CSSNR_SEGM_CV_THL2;
  int32_t SW_CSSNR_SEGM_CLASS3;
  int32_t SW_CSSNR_SEGM_GAIN3;
  int32_t SW_CSSNR_SEGM_CV_THH3;
  int32_t SW_CSSNR_SEGM_CV_THL3;
  int32_t SW_CSSNR_SEGM_CLASS4;
  int32_t SW_CSSNR_SEGM_GAIN4;
  int32_t SW_CSSNR_SEGM_CV_THH4;
  int32_t SW_CSSNR_SEGM_CV_THL4;
  int32_t SW_CSSNR_SEGM_CLASS5;
  int32_t SW_CSSNR_SEGM_GAIN5;
  int32_t SW_CSSNR_SEGM_CV_THH5;
  int32_t SW_CSSNR_SEGM_CV_THL5;
  int32_t SW_CSSNR_SEGM_CLASS6;
  int32_t SW_CSSNR_SEGM_GAIN6;
  int32_t SW_CSSNR_SEGM_CV_THH6;
  int32_t SW_CSSNR_SEGM_CV_THL6;
  int32_t SW_CSSNR_SEGM_CLASS7;
  int32_t SW_CSSNR_SEGM_GAIN7;
  int32_t SW_CSSNR_SEGM_CV_THH7;
  int32_t SW_CSSNR_SEGM_CV_THL7;
  int32_t SW_CSSNR_SEGM_CLASS8;
  int32_t SW_CSSNR_SEGM_GAIN8;
  int32_t SW_CSSNR_SEGM_CV_THH8;
  int32_t SW_CSSNR_SEGM_CV_THL8;
  int32_t SW_CSSNR_SEGM_CLASS9;
  int32_t SW_CSSNR_SEGM_GAIN9;
  int32_t SW_CSSNR_SEGM_CV_THH9;
  int32_t SW_CSSNR_SEGM_CV_THL9;
  int32_t SW_CSSNR_SEGM_CLASS10;
  int32_t SW_CSSNR_SEGM_GAIN10;
  int32_t SW_CSSNR_SEGM_CV_THH10;
  int32_t SW_CSSNR_SEGM_CV_THL10;
  int32_t SW_CSSNR_SEGM_CLASS11;
  int32_t SW_CSSNR_SEGM_GAIN11;
  int32_t SW_CSSNR_SEGM_CV_THH11;
  int32_t SW_CSSNR_SEGM_CV_THL11;
  int32_t SW_CSSNR_SEGM_CLASS12;
  int32_t SW_CSSNR_SEGM_GAIN12;
  int32_t SW_CSSNR_SEGM_CV_THH12;
  int32_t SW_CSSNR_SEGM_CV_THL12;
  int32_t SW_CSSNR_SEGM_CLASS13;
  int32_t SW_CSSNR_SEGM_GAIN13;
  int32_t SW_CSSNR_SEGM_CV_THH13;
  int32_t SW_CSSNR_SEGM_CV_THL13;
  int32_t SW_CSSNR_SEGM_CLASS14;
  int32_t SW_CSSNR_SEGM_GAIN14;
  int32_t SW_CSSNR_SEGM_CV_THH14;
  int32_t SW_CSSNR_SEGM_CV_THL14;
  int32_t SW_CSSNR_SEGM_CLASS15;
  int32_t SW_CSSNR_SEGM_GAIN15;
  int32_t SW_CSSNR_SEGM_CV_THH15;
  int32_t SW_CSSNR_SEGM_CV_THL15;
  int32_t SW_CSSNR_SEGM_CLASS16;
  int32_t SW_CSSNR_SEGM_GAIN16;
  int32_t SW_CSSNR_SEGM_CV_THH16;
  int32_t SW_CSSNR_SEGM_CV_THL16;
  int32_t SW_CSSNR_SEGM1_RSV1;
  int32_t SW_CSSNR_SEGM1_RSV2;
  int32_t SW_CSSNR_SEGM1_RSV3;
  int32_t SW_CSSNR_SEGM1_RSV4;
  int32_t SW_CSSNR_SEGM1_RSV5;
  int32_t SW_CSSNR_SEGM1_RSV6;
  int32_t SW_CSSNR_SEGM1_RSV7;
  int32_t SW_CSSNR_SEGM1_RSV8;
  int32_t SW_CSSNR_SEGM1_RSV9;
  int32_t SW_CSSNR_SEGM1_RSV10;
  int32_t SW_CSSNR_SEGM1_RSV11;
  int32_t SW_CSSNR_SEGM1_RSV12;
  int32_t SW_CSSNR_SEGM1_RSV13;
  int32_t SW_CSSNR_SEGM1_RSV14;
  int32_t SW_CSSNR_SEGM1_RSV15;
  int32_t SW_CSSNR_SEGM1_RSV16;
  int32_t SW_CSSNR_SEGM2_RSV1;
  int32_t SW_CSSNR_SEGM2_RSV2;
  int32_t SW_CSSNR_SEGM2_RSV3;
  int32_t SW_CSSNR_SEGM2_RSV4;
  int32_t SW_CSSNR_SEGM2_RSV5;
  int32_t SW_CSSNR_SEGM2_RSV6;
  int32_t SW_CSSNR_SEGM2_RSV7;
  int32_t SW_CSSNR_SEGM2_RSV8;
  int32_t SW_CSSNR_SEGM2_RSV9;
  int32_t SW_CSSNR_SEGM2_RSV10;
  int32_t SW_CSSNR_SEGM2_RSV11;
  int32_t SW_CSSNR_SEGM2_RSV12;
  int32_t SW_CSSNR_SEGM2_RSV13;
  int32_t SW_CSSNR_SEGM2_RSV14;
  int32_t SW_CSSNR_SEGM2_RSV15;
  int32_t SW_CSSNR_SEGM2_RSV16;
  int32_t SW_CSSNR_SEGM3_RSV1;
  int32_t SW_CSSNR_SEGM3_RSV2;
  int32_t SW_CSSNR_SEGM3_RSV3;
  int32_t SW_CSSNR_SEGM3_RSV4;
  int32_t SW_CSSNR_SEGM3_RSV5;
  int32_t SW_CSSNR_SEGM3_RSV6;
  int32_t SW_CSSNR_SEGM3_RSV7;
  int32_t SW_CSSNR_SEGM3_RSV8;
  int32_t SW_CSSNR_SEGM3_RSV9;
  int32_t SW_CSSNR_SEGM3_RSV10;
  int32_t SW_CSSNR_SEGM3_RSV11;
  int32_t SW_CSSNR_SEGM3_RSV12;
  int32_t SW_CSSNR_SEGM3_RSV13;
  int32_t SW_CSSNR_SEGM3_RSV14;
  int32_t SW_CSSNR_SEGM3_RSV15;
  int32_t SW_CSSNR_SEGM3_RSV16;
};


typedef struct {
  // AI segmentation map frame ID
  uint32_t AISEG_FRAME_ID;
  // AI segmentation map width in pixel
  uint32_t AISEG_SIZE_W;
  // AI segmentation map height in pixel
  uint32_t AISEG_SIZE_H;
  // AI input image width in pixel
  uint32_t AI_IMG_SIZE_W;
  // AI input image height in pixel
  uint32_t AI_IMG_SIZE_H;
  // true if AI segmentation map can be trust
  bool AISEG_FLAG;
  // AI segmentation map (w*h*1 byte), e.g.: 400x400
  const uint8_t* AISEG_MAP;
  // AI segmentation conf. map (w*h*1 byte), e.g.: 400x400
  const uint8_t* AICFD_MAP;
  // AI segmentation input image (w*h*yuv420), e.g.: 512x512
  const uint8_t* AI_IN_IMG;
} AISEG_SNR_INFO;


typedef struct {
  // control by middleware, true if CSSNR enabled.
  const bool& fw_cssnr_flag;
  // true if the given scenario is capture.
  const bool& is_capture;
  // ture if the given scenario is single capture.
  const bool& is_simple_capture;
  const AISEG_SNR_INFO& aiseg_info;
  const isp_fwcssnr_Param& db_cssnr;
} CSSNR_IN_STRUCT;


typedef struct {
  mtk_img_uapi_regmap_raw_snr* cssnr_hw_param;
  uint8_t* cssnr_strength_map;
  uint8_t* cssnr_strength_map_tmp;  // tmp buffer for CSSNR use
  // describe strength map width in bytes
  uint32_t cssnr_strength_map_width;
  // describe strength map height in bytes
  uint32_t cssnr_strength_map_height;
  CSSNR_EXIF_INFO* exif_info;
} CSSNR_OUT_STRUCT;


void FW_CSSNR_CALCULATE(
    const CSSNR_IN_STRUCT& cssnr_in_struct,  // read only
    CSSNR_OUT_STRUCT& cssnr_out_struct  // write
);

#endif  // AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_FW_CSSNR_FW_CSSNR_H_

