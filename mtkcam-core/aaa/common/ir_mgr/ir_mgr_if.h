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
#ifndef AAA_COMMON_IR_MGR_IR_MGR_IF_H_
#define AAA_COMMON_IR_MGR_IR_MGR_IF_H_

#include <stdint.h>
#include <vector>
#include "include/aaa_mgr_public_if.h"

/*******************************************************************************
 *
 *******************************************************************************/
// Set from Camera APK
typedef enum {
    IR_AUTO  = 0,
    IR_DAY,
    IR_NIGHT
} IR_MODE_T;

// Set from Camera APK (ON: ISP switch to MONO in IR status night)
typedef enum {
    IR_BW_MODE_OFF = 0,
    IR_BW_MODE_ON
} IR_BW_MODE_T;

typedef enum {
    IR_INIT  =   0,
    IR_UNINIT,
    IR_GET_IR_MODE,
    IR_SET_IR_MODE,
    IR_GET_SENSITIVITY,
    IR_SET_SENSITIVITY,
    IR_GET_IR_BW_MODE,
    IR_SET_IR_BW_MODE,
    IR_DO_CALC_IR,
    IR_GET_IR_STATUS
} IR_ProcessEnum_T;

typedef struct {
    int32_t  uiWDRMode;              // 0: WDR on, 1: WDR off
    uint32_t uiMinRatio;             // WDR ratio base = 1000,
                                     // ex: 4x = 4*1000 = 4000
    uint32_t uiCurrExpNumber;        // Current ExpTime Number,
                                     // ex: 2:2x, 3:3x, 4:4x
    uint32_t uiCurrExpTime[4];       // microseconds
    uint32_t uiCurrGain[4];          // sensor gain*isp gain
    uint32_t uiCurrFn;               // Fn*1000
    uint32_t uiMaxGain;              // max gain that can use for AE
    uint32_t uiMaxExpTime;           // max shutter that can use for AE
    uint32_t uiMinFn;                // Fn*1000
    uint32_t uiYTarget;              // Current AE Y Target value
    uint32_t uiYAvg;                 // Current AE Y value
    uint32_t uiFrame_Rate;           // sensor frame rate
    uint32_t uiISP_AEWB_Win_Row;     // ISP statistic block data width
    uint32_t uiISP_AEWB_Win_Column;  // ISP statistic block data hight
    uint32_t ucBitDepth;             // 8:8bit, 10:10bit, 12:12bit, 14:16bit
    void     *pWTb;                  // weighting table(ROI)
    void     *pImage_R;              // ISP statistic data address, including R
    void     *pImage_G;              // ISP statistic data address, including G
    void     *pImage_B;              // ISP statistic data address, including B
    void     *pImage_Y;              // ISP statistic data address, including Y
} IR_ALGO_INPUT_INFO_T;


struct ir_init_info_t {
    bool            ir_supported;
    uint32_t        mock_mode;
};

struct ir_uninit_info_t {
};

struct ir_start_info_t {
};

struct ir_stop_info_t {
};

struct ir_config_info_t {
    IR_MODE_T       ir_mode;
    IR_BW_MODE_T    ir_bw_mode;
    int32_t         ir_sensitivity;
};

struct ir_input_info_t {
    IR_MODE_T       ir_mode;
    IR_BW_MODE_T    ir_bw_mode;
    int32_t         ir_sensitivity;
};

struct ir_calc_info_t {
    IR_ALGO_INPUT_INFO_T    ir_algo_input_info;
};



class IIrMgr {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //    Ctor/Dtor.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:  ////    Disallowed.
  //   Copy constructor is disallowed.
  IIrMgr(IIrMgr const&);
  //   Copy-assignment operator is disallowed.
  IIrMgr& operator=(IIrMgr const&);

 public:  ////
  IIrMgr() {}
  virtual ~IIrMgr() {}

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //    Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  static IIrMgr& getInstance();

  // =====Init===== //
  virtual int32_t Init(uint32_t sensor_idx,
                       const struct ir_init_info_t& init_data);
  virtual int32_t Config(uint32_t sensor_idx,
                         const struct ir_config_info_t& config_data);
  virtual int32_t Start(uint32_t sensor_idx,
                        const struct ir_start_info_t& start_data);
  // =====Per-frame===== //
  virtual int32_t SetParam(uint32_t sensor_idx,
                           const struct ir_input_info_t& input_data);
  virtual int32_t DoCalculation(uint32_t sensor_idx,
                                const struct ir_calc_info_t& calc_data);
  virtual int32_t GetInfo(uint32_t sensor_idx,
                          std::vector<uint8_t>* const output);
  // =====Uninit===== //
  virtual int32_t Stop(uint32_t sensor_idx);
  virtual int32_t Uninit(uint32_t sensor_idx);
};

#endif  // AAA_COMMON_IR_MGR_IR_MGR_IF_H_
