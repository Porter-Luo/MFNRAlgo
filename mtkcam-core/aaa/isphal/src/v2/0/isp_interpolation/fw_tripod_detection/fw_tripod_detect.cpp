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

#define LOG_TAG "FW_Tripod"

#include <fw_tripod_detection/fw_tripod_detect.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

#define FW_TRP_CLIP(in, lw, up) ((in < lw) ? lw : ((in > up) ? up : in))
CAM_ULOG_DECLARE_MODULE_ID(MOD_HALISP_QUALITY)


IspFWTRP* IspFWTRP::getInstance() {
    IspFWTRP* pIspFwtrp = NULL;
    pIspFwtrp = new IspFWTRP();
    pIspFwtrp->pTrpHandle = reinterpret_cast<void *>(pIspFwtrp);

    return pIspFwtrp;
}

void IspFWTRP::destroyInstance() {
    TRP_LOG_IF(log_en, "Tripod destroyInstance: pTrpHandle(%p)\n", pTrpHandle);
    if (pTrpHandle) {
        delete reinterpret_cast<IspFWTRP *>(pTrpHandle);
    }
}

IspFWTRP::IspFWTRP() {
    int temp;

    // params
    trp_latency_01 = 10;   // 2 -> 10
    trp_latency_10 = 5;    // 2 -> 10 -> 5
    gyro_still_thd = 256;  // .7b 128 -> 32 -> 128
    smoothing_duration = 30;

    // initial status
    IspFWTRP::pTrpHandle = NULL;
    trp_status = 0;
    prev_trp_status = 0;
    trp_counter = 0;
    max_gyro_mv = -1;
    converging = 0;
    converge_step = 0;

    trp_en = 1;        /* For Alg. OA simulation */
    tmp_smooth_en = 1; /* For Alg. OA simulation */

    // adb
    log_en = 1; /* For Alg. OA simulation */
    adb_en = 0; /* For Alg. OA simulation */

    ::getPropInt("vendor.debug.fwtrp.log_en", &log_en, 0);
    ::getPropInt("vendor.debug.fwtrp.debug_en", &adb_en, 0);

    if (adb_en) {
        ::getPropInt("vendor.debug.fwtrp.trp_en",
            &temp, 1);
        trp_en = FW_TRP_CLIP(temp, 0, 1);

        ::getPropInt("vendor.debug.fwtrp.tmp_smooth_en",
            &temp, 1);
        tmp_smooth_en = FW_TRP_CLIP(temp, 0, 1);

        ::getPropInt("vendor.debug.fwtrp.trp_latency_01",
            &temp, trp_latency_01);
        trp_latency_01 = FW_TRP_CLIP(temp, 0, 100);

        ::getPropInt("vendor.debug.fwtrp.trp_latency_10",
            &temp, trp_latency_10);
        trp_latency_10 = FW_TRP_CLIP(temp, 0, 100);

        ::getPropInt("vendor.debug.fwtrp.gyro_still_thd",
            &temp, gyro_still_thd);
        gyro_still_thd = FW_TRP_CLIP(temp, 0, 32767);

        ::getPropInt("vendor.debug.fwtrp.smoothing_duration",
            &temp, smoothing_duration);
        smoothing_duration = FW_TRP_CLIP(temp, 0, 100);
    }

    TRP_LOG_IF(log_en, "Tripod init\n");
}

IspFWTRP::~IspFWTRP() {}

void IspFWTRP::fwtrp_core(TRP_SET_PROC_INFO_STRUCT& sSetProcInfo) {
    if (sSetProcInfo.pNVRAM_SWMCNR != NULL) {
        update_tuning_param(sSetProcInfo.pNVRAM_SWMCNR);
    }

    if ((sSetProcInfo.gyro_info.mv == NULL) || (trp_en == 0) || (sSetProcInfo
        .pfwtrp_system_info->mock_en == 1)) {
        trp_status = 0;
        trp_counter = 0;
        max_gyro_mv = -1;
    } else {
        update_tripod_status(sSetProcInfo.gyro_info);
    }

    /* Disable for now, waiting for temporal smoothing implementation */
    set_smoothing_status(sSetProcInfo.status);

    prev_trp_status = trp_status;

    // set EXIF data
    if (sSetProcInfo.pEXIF != NULL) {
        sSetProcInfo.pEXIF->TRP_TRIPOD_EN          = trp_en;
        sSetProcInfo.pEXIF->TRP_TMP_SMOOTH_EN      = tmp_smooth_en;
        sSetProcInfo.pEXIF->TRP_TRP_LATENCY_01     = trp_latency_01;
        sSetProcInfo.pEXIF->TRP_TRP_LATENCY_10     = trp_latency_10;
        sSetProcInfo.pEXIF->TRP_GYRO_STILL_THD     = gyro_still_thd;
        sSetProcInfo.pEXIF->TRP_SMOOTHING_DURATION = smoothing_duration;

        if (&(sSetProcInfo.status) != NULL) {
            sSetProcInfo.pEXIF->TRP_TRIPOD_FLAG
                = sSetProcInfo.status.tripod_flag;
            sSetProcInfo.pEXIF->TRP_SMOOTH_FLAG
                = sSetProcInfo.status.smooth_flag;
            sSetProcInfo.pEXIF->TRP_STOREMETA_FLAG
                = sSetProcInfo.status.storeMeta_flag;
            sSetProcInfo.pEXIF->TRP_TEMPORAL_SMOOTHING_ALPHA10000
                = static_cast<int>(sSetProcInfo.status.alpha * 10000);
        }

        sSetProcInfo.pEXIF->max_gyro_mv = max_gyro_mv;
        sSetProcInfo.pEXIF->trp_counter = trp_counter;

        if (sSetProcInfo.pfwtrp_system_info != NULL) {
            memcpy(&(sSetProcInfo.pEXIF->system_info),
                sSetProcInfo.pfwtrp_system_info,
                sizeof(fwtrp_system_info));
            TRP_LOG_IF(log_en, "magicNum: %d\n",
            sSetProcInfo.pfwtrp_system_info->magicNum);
        }
    }
}

void IspFWTRP::test_smoothing_status(FW_TRP_OUTPUT_STA& status) {
    bool tripod_signal[40] = { 0, 0, 1, 1, 1, 1, 1, 1, 1, 1,
                               1, 1, 1, 1, 1, 1, 0, 0, 0, 0,
                               0, 0, 1, 1, 1, 1, 1, 1, 1, 1 };

    for (int i = 0; i < 40; i++) {
        trp_status = tripod_signal[i];
        set_smoothing_status(status);
        prev_trp_status = trp_status;
    }
}

void IspFWTRP::update_tuning_param(
    const isp_swmcnr_Param* const pNVRAM_SWMCNR) {
    if (adb_en == 0) {
        // [0:0] sw class 4, no interpolation
        trp_en             = pNVRAM_SWMCNR->MCNR_DBG_1 & 0x0001;
        // [1:1] sw class 4, no interpolation
        tmp_smooth_en      = pNVRAM_SWMCNR->MCNR_DBG_1 & 0x0002;
        // sw class 4, no interpolation, range: [0, 1023]
        trp_latency_01     = pNVRAM_SWMCNR->MCNR_DBG_2;
        // sw class 4, no interpolation, range: [0, 1023]
        trp_latency_10     = pNVRAM_SWMCNR->MCNR_DBG_3;
        // sw class 4, no interpolation, range: [0, 1023]
        gyro_still_thd     = pNVRAM_SWMCNR->MCNR_DBG_4;
        // sw class 4, no interpolation, range: [0, 1023]
        smoothing_duration = pNVRAM_SWMCNR->MCNR_DBG_5;
    }
    TRP_LOG_IF(log_en, "Tripod tuning param: " \
        "trp_en = %d, tmp_smooth_en = %d, trp_latency_01 = %d, " \
        "trp_latency_10 = %d, gyro_still_thd = %d, smoothing_duration = %d\n", \
        trp_en, tmp_smooth_en, trp_latency_01,
        trp_latency_10, gyro_still_thd, smoothing_duration);
}

void IspFWTRP::update_tripod_status(const FW_TRP_GYRO_INFO& gyro_info) {
    // gyro MV analysis
    int max_mv_l1 = 0;
    MUINT8* mv_ptr = gyro_info.mv;

    for (int i = 0; i < gyro_info.mvHeight; ++i) {
        for (int j = 0; j < gyro_info.mvWidth; ++j) {
            int mvx = (*(mv_ptr) << 8) + *(mv_ptr + 1);
            int mvy = (*(mv_ptr + 2) << 8) + *(mv_ptr + 3);

            if ((mvx & 0x8000) != 0)
                mvx = mvx - 0x10000;  // s8.7b
            if ((mvy & 0x8000) != 0)
                mvy = mvy - 0x10000;  // s8.7b

            int mv_l1 = abs(mvx) + abs(mvy);

            max_mv_l1 = (mv_l1 > max_mv_l1) ? mv_l1 : max_mv_l1;

            mv_ptr += 4;
        }
    }

    // check tripod status
    max_gyro_mv = max_mv_l1;  // for EXIF
    bool still = max_mv_l1 < gyro_still_thd;

    if (trp_status) {
        if (!still)
            trp_counter += 1;
        else
            trp_counter = 0;

        if (trp_counter >= trp_latency_10) {
            trp_status = 0;
            trp_counter = 0;
        }
    } else {
        if (still)
            trp_counter += 1;
        else
            trp_counter = 0;

        if (trp_counter >= trp_latency_01) {
            trp_status = 1;
            trp_counter = 0;
        }
    }
    TRP_LOG_IF(log_en,
    "Max gyro mv = %d, Still_thd = %d, Trp status = %d, Trp counter = %d\n",
    max_mv_l1, gyro_still_thd, trp_status, trp_counter);
}

void IspFWTRP::set_smoothing_status(FW_TRP_OUTPUT_STA& status) {
    int n = smoothing_duration;

#if 0
    // ATMS take tripod on/off
    if (prev_trp_status != trp_status) {
        if (!converging) {
            converging = 1;
            converge_step = 1;
            status.smooth_flag = 1;
            status.alpha = static_cast<double>(converge_step) / n;
        } else {
            converging = 1;
            converge_step = n - converge_step + 1;
            status.smooth_flag = 1;
            status.alpha = static_cast<double>(converge_step) / n;
        }
    } else {
        if (converging) {
            converge_step += 1;
            if (converge_step > n) {
                converging = 0;
                converge_step = 0;
                status.smooth_flag = 0;
                status.alpha = 0;
            } else {
                status.smooth_flag = 1;
                status.alpha = static_cast<double>(converge_step) / n;
            }
        } else {
            status.smooth_flag = 0;
            status.alpha = 0;
        }
    }

#else
    if (trp_en && tmp_smooth_en) {
        // store meta of previous frame
        if (prev_trp_status != trp_status) {
            converging = 1;
            converge_step = 0;
            status.tripod_flag = prev_trp_status;
            status.storeMeta_flag = 1;
            status.smooth_flag = 0;
            status.alpha = 0;
        } else {
            if (converging) {
                converge_step += 1;
                if (converge_step > n) {
                    converging = 0;
                    converge_step = 0;
                    status.tripod_flag = trp_status;
                    status.storeMeta_flag = 0;
                    status.smooth_flag = 0;
                    status.alpha = 0;
                } else {
                    status.tripod_flag = trp_status;
                    status.storeMeta_flag = 1;
                    status.smooth_flag = 1;
                    status.alpha = 1. / (n - converge_step + 1);
                }
            } else {
                status.tripod_flag = trp_status;
                status.storeMeta_flag = 0;
                status.smooth_flag = 0;
                status.alpha = 0;
            }
        }
    } else {
        status.tripod_flag = trp_status;
        status.storeMeta_flag = 0;
        status.smooth_flag = 0;
        status.alpha = 0;
    }
#endif

    TRP_LOG_IF(log_en,
    "status: %d->%d, converging=%d, step=%d, " \
    "trp_flag=%d, store_flag=%d, smth_flag=%d, alpha=%f\n",
    prev_trp_status, trp_status, converging, converge_step, status.tripod_flag,
    status.storeMeta_flag, status.smooth_flag, status.alpha);
}
