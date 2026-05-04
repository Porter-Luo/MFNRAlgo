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

#ifndef AAA_ISPHAL_SRC_V2_0_ISP_INTERPOLATION_FW_TRIPOD_DETECTION_FW_TRIPOD_DETECT_H_
#define AAA_ISPHAL_SRC_V2_0_ISP_INTERPOLATION_FW_TRIPOD_DETECTION_FW_TRIPOD_DETECT_H_

#include <MediaTypes.h>
#include <aaahal/source/Hal3A/utils/property_utils.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include "BasicModule/auto/isp/isp_db_Type.h"

#define TRP_LOG_IF(cond, ...) \
    do { if ( (cond) ) { CAM_ULOGMD(__VA_ARGS__); } } \
while(0) \

struct FW_TRP_GYRO_INFO {
    MUINT8* mv = 0;
    MUINT32 mvWidth = 0;
    MUINT32 mvHeight = 0;
};

struct FW_TRP_OUTPUT_STA {
    bool tripod_flag = 0;
    bool smooth_flag = 0;
    bool storeMeta_flag = 0;
    double alpha = 0;
};

typedef union {
    struct {
        MUINT32 magicNum;
        MUINT32 mock_en;
    };
    MUINT32 set[10];
} fwtrp_system_info;

typedef struct _TAG_FW_TRP_EXIF {
    int TRP_TRIPOD_EN          = 0;
    int TRP_TMP_SMOOTH_EN      = 0;
    int TRP_TRP_LATENCY_01     = 0;
    int TRP_TRP_LATENCY_10     = 0;
    int TRP_GYRO_STILL_THD     = 0;
    int TRP_SMOOTHING_DURATION = 0;
    int TRP_TRIPOD_FLAG        = 0;
    int TRP_SMOOTH_FLAG        = 0;
    int TRP_STOREMETA_FLAG     = 0;
    int TRP_TEMPORAL_SMOOTHING_ALPHA10000 = 0;
    int max_gyro_mv            = 0;
    int trp_counter            = 0;
    fwtrp_system_info system_info;
} FW_TRP_EXIF;

typedef struct _TRP_SET_PROC_INFO_STRUCT {
    // Input: Gyro info. struct
    FW_TRP_GYRO_INFO const gyro_info;
    // Input: Tripod detection tuning param. ptr
    const isp_swmcnr_Param* const pNVRAM_SWMCNR;
    // Input: System info. ptr
    const fwtrp_system_info* const pfwtrp_system_info;
    FW_TRP_OUTPUT_STA status;  // Output: Tripod detection result struct
    FW_TRP_EXIF *pEXIF;        // Output: Tripod detection EXIF ptr
} TRP_SET_PROC_INFO_STRUCT;

class IspFWTRP {
 public:
    void *pTrpHandle;
    static IspFWTRP* getInstance();
    virtual void destroyInstance();

    IspFWTRP();
    virtual ~IspFWTRP();

    void fwtrp_core(TRP_SET_PROC_INFO_STRUCT& sSetProcInfo);
    void test_smoothing_status(FW_TRP_OUTPUT_STA& status);

 private:
    // parameters
    bool trp_en;
    bool tmp_smooth_en;
    unsigned int trp_latency_01;
    unsigned int trp_latency_10;
    unsigned int gyro_still_thd;
    unsigned int smoothing_duration;

    // status
    int trp_counter;
    int trp_status;
    int max_gyro_mv;

    bool prev_trp_status;
    bool converging;
    int converge_step;

    // output
    void update_tuning_param(const isp_swmcnr_Param* const pNVRAM_SWMCNR);
    void update_tripod_status(const FW_TRP_GYRO_INFO& gyro_info);
    void set_smoothing_status(FW_TRP_OUTPUT_STA& status);

    // Debug log
    int log_en;
    int adb_en;
};

#endif  // AAA_ISPHAL_SRC_V2_0_ISP_INTERPOLATION_FW_TRIPOD_DETECTION_FW_TRIPOD_DETECT_H_
