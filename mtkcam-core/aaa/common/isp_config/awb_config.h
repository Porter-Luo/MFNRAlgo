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
/**
 * @file awb_hw_config.h
 * @brief AWB isp hardware config.
 */
#ifndef AAA_COMMON_ISP_CONFIG_AWB_CONFIG_H_
#define AAA_COMMON_ISP_CONFIG_AWB_CONFIG_H_
// #include <isp_config/isp_awb_config.h>

/* AWB HW configure*/
/*
typedef struct
{
        AWB_GAIN_T	rIspAWBPreGain1; // 1x = 512
    MUINT32 u4AAOmode;
        MUINT32 imgW;
        MUINT32 imgH;
        MUINT32 blkW;
        MUINT32 blkH;

} AWB_CONFIG_INFO_T;
*/

// AWB statistics config
typedef struct {
  MINT32 i4StatEnable;

  // Main stat window size
  // [1] must be even
  // [2] max number of pixels in a single window must <= 256K
  // [3] max number of pixels of any single color per window must <= 128K
  MINT32 i4WindowSizeX;  // Main stat window horizontal size: min = 4
  MINT32 i4WindowSizeY;  // Main stat window vertical size: min = 2

  // Main stat window pitch
  MINT32 i4WindowPitchX;  // Main stat window horizontal pitch
  MINT32 i4WindowPitchY;  // Main stat window vertical pitch

  // Start coordinate of the first window (upper left)
  MINT32 i4WindowOriginX;  // Horizontal origin 1st main stat window
  MINT32 i4WindowOriginY;  // Vertical origin of 1st main stat window

  // Number of AWB windows: 1x1 ~ 128x128
  MINT32 i4WindowNumX;  // Number of horizontal AWB windows
  MINT32 i4WindowNumY;  // Number of vertical AWB windows

  // Thresholds
  MINT32 i4LowThresholdR;   // Error pixel low threshold of R (8-bit)
  MINT32 i4LowThresholdG;   // Error pixel low threshold of G (8-bit)
  MINT32 i4LowThresholdB;   // Error pixel lowthreshold of B (8-bit)
  MINT32 i4HighThresholdR;  // Error pixel high threshold of R (8-bit)
  MINT32 i4HighThresholdG;  // Error pixel high threshold of G (8-bit)
  MINT32 i4HighThresholdB;  // Error pixel high threshold of B (8-bit)

  // Thresholds
  MINT32 i4LightSrcLowThresholdR;   // Error pixel low threshold of R for light
                                    // source estimation
  MINT32 i4LightSrcLowThresholdG;   // Error pixel low threshold of G for light
                                    // source estimation
  MINT32 i4LightSrcLowThresholdB;   // Error pixel lowthreshold of B for light
                                    // source estimation
  MINT32 i4LightSrcHighThresholdR;  // Error pixel high threshold of R for light
                                    // source estimation
  MINT32 i4LightSrcHighThresholdG;  // Error pixel high threshold of G for light
                                    // source estimation
  MINT32 i4LightSrcHighThresholdB;  // Error pixel high threshold of B for light
                                    // source estimation

  // Pixel count
  MINT32 i4PixelCountR;  // ROUND((1<<24)/number of red pixels in a window)
  MINT32 i4PixelCountG;  // ROUND((1<<24)/number of green pixels in a window)
  MINT32 i4PixelCountB;  // ROUND((1<<24)/number of blue pixels in a window)

  // Pre-gain maximum limit clipping
  MINT32 i4PreGainLimitR;  // Maximum limit clipping for R color (12-bit: 0xFFF)
  MINT32 i4PreGainLimitG;  // Maximum limit clipping for G color (12-bit: 0xFFF)
  MINT32 i4PreGainLimitB;  // Maximum limit clipping for B color (12-bit: 0xFFF)

  // Pre-gain values
  MINT32 i4PreGainR;  // Pre-gain Value for R color (format: 4.9; 1x = 512)
  MINT32 i4PreGainG;  // Pre-gain Value for G color (format: 4.9; 1x = 512)
  MINT32 i4PreGainB;  // Pre-gain Value for B color (format: 4.9; 1x = 512)

  // Post-gain values
  MINT32 i4PostGainR;  // Post-gain Value for R color (format: 4.9; 1x = 512)
  MINT32 i4PostGainG;  // Post-gain Value for G color (format: 4.9; 1x = 512)
  MINT32 i4PostGainB;  // Post-gain Value for B color (format: 4.9; 1x = 512)

  // Valid data width
  MINT32 i4ValidDataWidth;

  MINT32 i4HdrSupportEn;

  // Linear mode select
  MINT32 i4StatMode;  // Output format select 1: Linear mode, 0: non-linear mode

  MINT32 i4OutputFormatShift;

  // AWB error threshold
  MINT32 i4ErrorThreshold;  // error pixel threshold for the allowed total

  // AWB Motion error threshold
  // MINT32 i4MoErrorThreshold; // motion error pixel threshold for the allowed
  // total
  // over-exposed and under-exposed pixels in one main stat window

  // AWB error count shift bits
  MINT32 i4ErrorShiftBits;  // Programmable error count shift bits: 0 ~ 7
  // Note: AWB statistics provide 4-bits error count output only

  // AWB rotation matrix
  MINT32 i4Cos;  // COS x 256
  MINT32 i4Sin;  // SIN x 256

  // AWB light area
  MINT32 i4AWBXY_WINR[AWB_LIGHT_AREA_NUM];  // Right bound
  MINT32 i4AWBXY_WINL[AWB_LIGHT_AREA_NUM];  // Left bound
  MINT32 i4AWBXY_WIND[AWB_LIGHT_AREA_NUM];  // Lower bound
  MINT32 i4AWBXY_WINU[AWB_LIGHT_AREA_NUM];  // Upper bound

  // AWB FORMAT SHIFT
  MINT32 i4FormatShift;

  // AE Pregain2
  MINT32 i4PreGain2R;
  MINT32 i4PreGain2G;
  MINT32 i4PreGain2B;
} AWB_STAT_CFG_T;

typedef class ISP_AWB_CONFIG {
  typedef ISP_AWB_CONFIG MyType;

 private:
 protected:
  ISP_AWB_CONFIG(MINT32 const eSensorDev) {}

  virtual ~ISP_AWB_CONFIG() {}

 public:
  static MyType& getInstance(MINT32 const eSensorDev);

 public:  // Interfaces
  MVOID AWBConfig(AWB_STAT_CFG_T* a_sAWBConfig,
                  AWBResultConfig_T* p_sAWBRegInfo);
  MVOID AWBConfig_update(AWB_STAT_CFG_T* a_sAWBConfig,
                         AWBResultConfig_T* p_sAWBRegInfo);
} ISP_AWB_CONFIG_T;

template <MINT32 const eSensorDev>
class ISP_AWB_CONFIG_DEV : public ISP_AWB_CONFIG_T {
 public:
  static ISP_AWB_CONFIG_T& getInstance() {
    static ISP_AWB_CONFIG_DEV<eSensorDev> singleton;
    return singleton;
  }
  virtual MVOID destroyInstance() {}

  ISP_AWB_CONFIG_DEV() : ISP_AWB_CONFIG_T(eSensorDev) {}

  virtual ~ISP_AWB_CONFIG_DEV() {}
};

#endif  // AAA_COMMON_ISP_CONFIG_AWB_CONFIG_H_
