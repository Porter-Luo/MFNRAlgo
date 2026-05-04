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
 * ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL
 * PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR
 * ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A
 * PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software")
 * have been modified by MediaTek Inc. All revisions are subject to any
 * receiver's
 * applicable license agreements with MediaTek Inc.
 */
#ifndef AAA_AAAHAL_INCLUDE_PUBLIC_AAA_HAL_COMMON_H_
#define AAA_AAAHAL_INCLUDE_PUBLIC_AAA_HAL_COMMON_H_

// C
#include <stdint.h>

// C++
#include <array>

// Other
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "isp_tuning/isp_tuning.h"

static const uint32_t kMax3ARegionsCount = 9;

namespace mtk {
namespace hal3a {

/**
 * To present special case of request id, this id must to be ensured no conflict
 * with AOSP request id
 * @see RequestId
 */
enum RequestId : uint64_t {
  kUseDefaultId = 0x00000000FFF12345,  /// The initial id use in the beginning
  kUseOfflineSyncId =
      0x00000000FFF23456,  /// The offline sync id use in offline sync timing
  kUseReConfigId = 0x00000000FFF34567,  /// The initial id use in the beginning
  kUse3AInfoId = 0x00000000FFF45678,  /// The initial id use in the beginning
};

enum Mtk3ABitMode {
  kBitMode_10Bit = 0,
  kBitMode_12Bit,
  kBitMode_14Bit,
  kBitMode_16Bit
};

struct ori {
  int32_t sensor_orientation;
  uint8_t facing;
};

struct mtk_3a_area {
  int32_t left;
  int32_t top;
  int32_t right;
  int32_t bottom;
  int32_t weight;
  mtk_3a_area() : left(0), top(0), right(0), bottom(0), weight(0) {}
};

struct mtk_3a_regions {
  mtk_3a_area areas[kMax3ARegionsCount];
  uint32_t count;
};

struct mtk_3a_exif {
  int32_t f_number;            // Format: F2.8 = 28
  int32_t focal_length;        // Format: FL 3.5 = 350
  int32_t awb_mode;            // White balance mode
  int32_t light_source;        // Light Source mode
  int32_t exposure_program;    // Exposure Program
  int32_t scene_cap_type;      // Scene Capture Type
  int32_t flashlight_time_us;  // Strobe on/off
  int32_t ae_meter_mode;       // Exposure metering mode
  int32_t ae_exp_bias;         // Exposure index*10
  int64_t exposure_time;       // Exposure time
  int32_t iso_speed;           // ISO value
  int32_t ae_brightness_value;
};

struct shadingConfig_T {
  MUINT32 AAOstrideSize;
  MUINT32 AAOBlockW;
  MUINT32 AAOBlockH;

  MUINT32 u4HBinWidth;
  MUINT32 u4HBinHeight;

  MINT32 i4BinWidth;
  MINT32 i4BinHight;
};

};      // namespace hal3a
};      // namespace mtk
#endif  // AAA_AAAHAL_INCLUDE_PUBLIC_AAA_HAL_COMMON_H_
