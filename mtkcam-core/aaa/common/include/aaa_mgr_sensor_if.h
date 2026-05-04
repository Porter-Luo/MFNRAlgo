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
/* MediaTek Inc. (C) 2020. All rights reserved.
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
/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
"AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE
ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
PRINCIPLES.
 ************************************************************************************************/
#ifndef AAA_COMMON_INCLUDE_AAA_MGR_SENSOR_IF_H_
#define AAA_COMMON_INCLUDE_AAA_MGR_SENSOR_IF_H_

#include <mgr_3a_adapter/MgrOutputCtrl.h>
#include <string>

//--- Sensor output result ---//
#define SENSOR_NAME_MAX 32

typedef enum {
  kSensorTypeALS = 0,
  kSensorTypeFlicker = 1,
  kSensorTypeColor = 2,
  kSensorTypeNumber = 3,
} SensorType;

typedef enum {
  kSensorFacingFront = 0,
  kSensorFacingBack = 1,
  kSensorFacingNumber = 2,
} SensorFacing;

struct sensor_setting {
  bool enable;
  bool pause;
  bool resume;
  int8_t data_interval_ms;
};

struct sensor_color_result {};

struct sensor_als_raw_data {
  float brightness;
};

struct sensor_als_info {
  bool enable;
  char name[SENSOR_NAME_MAX];
  int32_t sensor_ID;
  sensor_als_raw_data raw;
  sensor_flicker_result result;
};

struct sensor_flicker_raw_data {
  float flicker_freq_domain_freq1;
  float flicker_freq_domain_freq2;
  float flicker_freq_domain_mag1;
  float flicker_freq_domain_mag2;
  float flicker_time_domain_avg;
  float flicker_time_domain_max;
  float flicker_time_domain_min;
  float sampling_rate;
};

struct sensor_flicker_info {
  bool enable;
  char name[SENSOR_NAME_MAX];
  int32_t sensor_ID;
  sensor_flicker_raw_data raw;
  sensor_flicker_result result;
};

struct sensor_color_raw_data {
  float cct;
  float r;
  float g;
  float b;
  float clear;
  float wideband;
  float ir_ratio;
  float x;
  float y;
  float lux;
};

struct sensor_color_info {
  bool enable;
  char name[SENSOR_NAME_MAX];
  int32_t sensor_ID;
  sensor_color_raw_data raw;
  sensor_color_result result;
};

struct sensor_output_info {
  int8_t color_primary_facing;
  int8_t color_secondary_facing;
  int8_t flicker_primary_facing;
  int8_t flicker_primary_type;
  int8_t flicker_secondary_facing;
  int8_t flicker_secondary_type;
  sensor_als_info als_info[kSensorFacingNumber];
  sensor_flicker_info flicker_info[kSensorFacingNumber];
  sensor_color_info color_info[kSensorFacingNumber];
  sensor_setting setting[kSensorTypeNumber][kSensorFacingNumber];

  // Custom output, defined in sensor_custom.h
  void *sensor_output_info_custom = nullptr;  // sensor_output_info_custom_t
};

struct sensor_output_ctrl : public MgrOutputCtrl<sensor_output_info,
                                                 AAA_OUTPUT_CTRL_SIZE> {
  virtual std::string GetModuleName() const { return "Sensor"; }
};


#endif  // AAA_COMMON_INCLUDE_AAA_MGR_SENSOR_IF_H_

