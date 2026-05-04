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

#ifndef AAA_ISPHAL_SRC_V2_0_ISP_INTERPOLATION_FW_RA_FW_RA_H_
#define AAA_ISPHAL_SRC_V2_0_ISP_INTERPOLATION_FW_RA_FW_RA_H_

#include <kd_camera_feature.h>
#include "BasicModule/auto/isp/isp_db_Type.h"

typedef enum {
  CamMode_Preview = 0,
  CamMode_Video = 1,
  CamMode_Capture = 2,
} CAMERA_MODE;

struct SW_RA_EXIF {
  int32_t SW_RA_AElock;
  int32_t SW_RA_SupernightRAMode;
  int32_t SW_RA_FlashRAMode;
  int32_t SW_RA_RASkipNFrames;
  int32_t SW_RA_RAfix;
  int32_t SW_RA_RAKeepLastFrame;
  int32_t SW_RA_LV_RA_en;
  int32_t SW_RA_RA_incremental_step;
  int32_t SW_RA_RASmoothKernel;  // useless
  int32_t SW_RA_init_mode;
  int32_t SW_RA_rto;
  int32_t SW_RA_reserved0;
  int32_t SW_RA_reserved1;
  int32_t SW_RA_reserved2;
  int32_t SW_RA_reserved3;
  int32_t SW_RA_reserved4;
  int32_t SW_RA_reserved5;
  int32_t SW_RA_reserved6;
  int32_t SW_RA_reserved7;
  int32_t SW_RA_reserved8;
  int32_t SW_RA_reserved9;
  int32_t SW_RA_reserved10;
  int32_t SW_RA_reserved11;
  int32_t SW_RA_reserved12;
  int32_t SW_RA_reserved13;
  int32_t SW_RA_reserved14;
  int32_t SW_RA_reserved15;
  int32_t SW_RA_reserved16;
  int32_t SW_RA_reserved17;
  int32_t SW_RA_reserved18;
  int32_t SW_RA_reserved19;
  int32_t SW_RA_reserved20;
  int32_t SW_RA_reserved21;
  int32_t SW_RA_reserved22;
  int32_t SW_RA_reserved23;
  int32_t SW_RA_reserved24;
  int32_t SW_RA_reserved25;
  int32_t SW_RA_reserved26;
  int32_t SW_RA_reserved27;
  int32_t SW_RA_reserved28;
  int32_t SW_RA_reserved29;
  int32_t SW_RA_reserved30;
  int32_t SW_RA_reserved31;
  int32_t SW_RA_reserved32;
  int32_t SW_RA_reserved33;
  int32_t SW_RA_reserved34;
  int32_t SW_RA_reserved35;
  int32_t SW_RA_reserved36;
  int32_t SW_RA_reserved37;
  int32_t SW_RA_reserved38;
  int32_t SW_RA_reserved39;
  int32_t SW_RA_reserved40;
  int32_t SW_RA_reserved41;
  int32_t SW_RA_reserved42;
  int32_t SW_RA_reserved43;
  int32_t SW_RA_reserved44;
  int32_t SW_RA_reserved45;
  int32_t SW_RA_reserved46;
  int32_t SW_RA_reserved47;
  int32_t SW_RA_reserved48;
  int32_t SW_RA_reserved49;
  int32_t SW_RA_reserved50;
  int32_t SW_RA_reserved51;
  int32_t SW_RA_reserved52;
  int32_t SW_RA_reserved53;
  int32_t SW_RA_reserved54;
  int32_t SW_RA_reserved55;
  int32_t SW_RA_reserved56;
  int32_t SW_RA_reserved57;
  int32_t SW_RA_reserved58;
};

struct FW_RA_INPUT_INFO_T {
  // From flow
  // scenario
  int AE_force_lock = -1;
  int is_flash = -1;
  int super_night_en = -1;
  int SensorMode = -1;

  // sensor info
  IMGSENSOR_SENSOR_IDX sensor_dev;

  // for supernight mode
  int ev = -1;
  CAMERA_MODE camera_mode;  // 0:preview, 1: cap, 2:video

  // From ATMs
  int tsf_en;
  int ATMs_index;
  isp_fwra_Param lv_inerp_setting;
  isp_fwra_Param iso_inerp_setting;
  isp_lscen_Param en_setting;

  uint8_t AVGY;
};

typedef struct {
  uint32_t sw_ra_val = 32;
  uint32_t hw_ra_val = 32;
} isp_fwra_out;

// external functions
isp_fwra_out get_ra_main(FW_RA_INPUT_INFO_T isp_info, SW_RA_EXIF* p_exif);

#endif  // AAA_ISPHAL_SRC_V2_0_ISP_INTERPOLATION_FW_RA_FW_RA_H_
