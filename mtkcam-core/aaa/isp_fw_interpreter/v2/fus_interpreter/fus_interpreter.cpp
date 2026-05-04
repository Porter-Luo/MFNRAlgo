/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly prohibited.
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
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek Software")
 * have been modified by MediaTek Inc. All revisions are subject to any receiver's
 * applicable license agreements with MediaTek Inc.
 */

#define LOG_TAG "fus_interpreter"

#ifndef ENABLE_MY_LOG
    #define ENABLE_MY_LOG       (1)
#endif

#include <aaahal/source/Hal3A/utils/property_utils.h>
#include <stdlib.h>
// #include <cutils/log.h>
#include <math.h>
#include <aaa_types.h>
#include <aaa_log.h>
#include <camera_custom_nvram.h>
#include <fus_interpreter.h>
#include <utilSystrace.h>

namespace mtk {
namespace isphal {
namespace v1_0 {

MVOID pack_fus2reg(FUS_OUTPUT_STRUCT* fw_output,      // input
                        mtk_cam_uapi_regmap_raw_fus* pFUSReg) {    // output
    pFUSReg->FUS_TUNE_1.bits.FUS_ALIGN_LP_TH_0 =
        fw_output->FUS_R1A_ALIGN_LP_TH_0;
    pFUSReg->FUS_TUNE_1.bits.FUS_ALIGN_LP_TH_1 =
        fw_output->FUS_R1A_ALIGN_LP_TH_1;
    pFUSReg->FUS_TUNE_1.bits.FUS_ALIGN_LP_TH_2 =
        fw_output->FUS_R1A_ALIGN_LP_TH_2;
    pFUSReg->FUS_TUNE_1.bits.FUS_ALIGN_LP_TH_3 =
        fw_output->FUS_R1A_ALIGN_LP_TH_3;
    pFUSReg->FUS_TUNE_1.bits.FUS_MOSE_RATIO_0  =
        fw_output->FUS_R1A_MOSE_RATIO_0;
    pFUSReg->FUS_TUNE_1.bits.FUS_MOSE_RATIO_1  =
        fw_output->FUS_R1A_MOSE_RATIO_1;
    pFUSReg->FUS_TUNE_1.bits.FUS_MOSE_RATIO_2  =
        fw_output->FUS_R1A_MOSE_RATIO_2;
    pFUSReg->FUS_TUNE_2.bits.FUS_MO_BLDWD      = fw_output->FUS_R1A_MO_BLDWD;
    pFUSReg->FUS_TUNE_2.bits.FUS_OSC_BLDWD     = fw_output->FUS_R1A_OSC_BLDWD;
    pFUSReg->FUS_TUNE_2.bits.FUS_MO_TH         = fw_output->FUS_R1A_MO_TH;
    pFUSReg->FUS_TUNE_2.bits.FUS_MO_EN         = fw_output->FUS_R1A_MO_EN;
    pFUSReg->FUS_TUNE_2.bits.FUS_OSC_COUNT     = fw_output->FUS_R1A_OSC_COUNT;
    pFUSReg->FUS_TUNE_2.bits.FUS_OSC_TH        = fw_output->FUS_R1A_OSC_TH;
    pFUSReg->FUS_PFUS0.bits.FUS_PFUS_0_0       = fw_output->FUS_R1A_PFUS_0_0;
    pFUSReg->FUS_PFUS0.bits.FUS_PFUS_0_1       = fw_output->FUS_R1A_PFUS_0_1;
    pFUSReg->FUS_PFUS1.bits.FUS_PFUS_0_2       = fw_output->FUS_R1A_PFUS_0_2;
    pFUSReg->FUS_PFUS1.bits.FUS_PFUS_0_3       = fw_output->FUS_R1A_PFUS_0_3;
    pFUSReg->FUS_PFUS2.bits.FUS_PFUS_1_1       = fw_output->FUS_R1A_PFUS_1_1;
    pFUSReg->FUS_PFUS2.bits.FUS_PFUS_1_2       = fw_output->FUS_R1A_PFUS_1_2;
    pFUSReg->FUS_PFUS3.bits.FUS_PFUS_1_3       = fw_output->FUS_R1A_PFUS_1_3;
    pFUSReg->FUS_PFUS3.bits.FUS_PFUS_2_2       = fw_output->FUS_R1A_PFUS_2_2;
    pFUSReg->FUS_PFUS4.bits.FUS_PFUS_2_3       = fw_output->FUS_R1A_PFUS_2_3;
    pFUSReg->FUS_PFUS4.bits.FUS_PFUS_0_ACC     = fw_output->FUS_R1A_PFUS_0_ACC;
    pFUSReg->FUS_PFUS5.bits.FUS_PFUS_1_ACC     = fw_output->FUS_R1A_PFUS_1_ACC;
    pFUSReg->FUS_PFUS5.bits.FUS_PFUS_2_ACC     = fw_output->FUS_R1A_PFUS_2_ACC;

    pFUSReg->FUS_NR_TUNE_0.bits.FUS_NR_E0_RAT = fw_output->FUS_R1A_NR_E0_RAT;
    pFUSReg->FUS_NR_NM_0.bits.FUS_NR_E0_NM_SL = fw_output->FUS_R1A_NR_E0_NM_SL;
    pFUSReg->FUS_NR_NM_0.bits.FUS_NR_E0_NM_OFST =
        fw_output->FUS_R1A_NR_E0_NM_OFST;
    pFUSReg->FUS_NR_TUNE_0.bits.FUS_NR_E0_STD_GAIN =
        fw_output->FUS_R1A_NR_E0_STD_GAIN;
    pFUSReg->FUS_NR_TUNE_0.bits.FUS_NR_E0_PRE_RAT =
        fw_output->FUS_R1A_NR_E0_PRE_RAT;

    pFUSReg->FUS_NR_TUNE_1.bits.FUS_NR_E1_RAT = fw_output->FUS_R1A_NR_E1_RAT;
    pFUSReg->FUS_NR_NM_1.bits.FUS_NR_E1_NM_SL = fw_output->FUS_R1A_NR_E1_NM_SL;
    pFUSReg->FUS_NR_NM_1.bits.FUS_NR_E1_NM_OFST =
        fw_output->FUS_R1A_NR_E1_NM_OFST;
    pFUSReg->FUS_NR_TUNE_1.bits.FUS_NR_E1_STD_GAIN =
        fw_output->FUS_R1A_NR_E1_STD_GAIN;
    pFUSReg->FUS_NR_TUNE_1.bits.FUS_NR_E1_PRE_RAT =
        fw_output->FUS_R1A_NR_E1_PRE_RAT;

    pFUSReg->FUS_NR_TUNE_2.bits.FUS_NR_E2_RAT = fw_output->FUS_R1A_NR_E2_RAT;
    pFUSReg->FUS_NR_NM_2.bits.FUS_NR_E2_NM_SL = fw_output->FUS_R1A_NR_E2_NM_SL;
    pFUSReg->FUS_NR_NM_2.bits.FUS_NR_E2_NM_OFST =
        fw_output->FUS_R1A_NR_E2_NM_OFST;
    pFUSReg->FUS_NR_TUNE_2.bits.FUS_NR_E2_STD_GAIN =
        fw_output->FUS_R1A_NR_E2_STD_GAIN;
    pFUSReg->FUS_NR_TUNE_2.bits.FUS_NR_E2_PRE_RAT =
        fw_output->FUS_R1A_NR_E2_PRE_RAT;

    pFUSReg->FUS_CONFIG.bits.FUS_FRNR_EN      = fw_output->FUS_R1A_FRNR_EN;
    pFUSReg->FUS_CONFIG.bits.FUS_REFINE_TYPE  = fw_output->FUS_R1A_REFINE_TYPE;
    pFUSReg->FUS_CONFIG.bits.FUS_SRC_USE      = fw_output->FUS_R1A_SRC_USE;
    pFUSReg->FUS_CONFIG.bits.FUS_MO_FUNC      = fw_output->FUS_R1A_MO_FUNC;
    pFUSReg->FUS_CONFIG.bits.FUS_MO_BLDWD_RAT = fw_output->FUS_R1A_MO_BLDWD_RAT;

    pFUSReg->FUS_MO_TH_0.bits.FUS_MO_TH_E01_0 = fw_output->FUS_R1A_MO_TH_E01_0;
    pFUSReg->FUS_MO_TH_1.bits.FUS_MO_TH_E01_1 = fw_output->FUS_R1A_MO_TH_E01_1;
    pFUSReg->FUS_MO_TH_2.bits.FUS_MO_TH_E01_2 = fw_output->FUS_R1A_MO_TH_E01_2;
    pFUSReg->FUS_MO_TH_3.bits.FUS_MO_TH_E01_3 = fw_output->FUS_R1A_MO_TH_E01_3;
    pFUSReg->FUS_MO_TH_4.bits.FUS_MO_TH_E01_4 = fw_output->FUS_R1A_MO_TH_E01_4;
    pFUSReg->FUS_MO_TH_5.bits.FUS_MO_TH_E01_5 = fw_output->FUS_R1A_MO_TH_E01_5;
    pFUSReg->FUS_MO_TH_6.bits.FUS_MO_TH_E01_6 = fw_output->FUS_R1A_MO_TH_E01_6;
    pFUSReg->FUS_MO_TH_7.bits.FUS_MO_TH_E01_7 = fw_output->FUS_R1A_MO_TH_E01_7;
    pFUSReg->FUS_MO_TH_8.bits.FUS_MO_TH_E01_8 = fw_output->FUS_R1A_MO_TH_E01_8;
    pFUSReg->FUS_MO_TH_9.bits.FUS_MO_TH_E01_9 = fw_output->FUS_R1A_MO_TH_E01_9;

    pFUSReg->FUS_MO_TH_0.bits.FUS_MO_TH_E12_0 = fw_output->FUS_R1A_MO_TH_E12_0;
    pFUSReg->FUS_MO_TH_1.bits.FUS_MO_TH_E12_1 = fw_output->FUS_R1A_MO_TH_E12_1;
    pFUSReg->FUS_MO_TH_2.bits.FUS_MO_TH_E12_2 = fw_output->FUS_R1A_MO_TH_E12_2;
    pFUSReg->FUS_MO_TH_3.bits.FUS_MO_TH_E12_3 = fw_output->FUS_R1A_MO_TH_E12_3;
    pFUSReg->FUS_MO_TH_4.bits.FUS_MO_TH_E12_4 = fw_output->FUS_R1A_MO_TH_E12_4;
    pFUSReg->FUS_MO_TH_5.bits.FUS_MO_TH_E12_5 = fw_output->FUS_R1A_MO_TH_E12_5;
    pFUSReg->FUS_MO_TH_6.bits.FUS_MO_TH_E12_6 = fw_output->FUS_R1A_MO_TH_E12_6;
    pFUSReg->FUS_MO_TH_7.bits.FUS_MO_TH_E12_7 = fw_output->FUS_R1A_MO_TH_E12_7;
    pFUSReg->FUS_MO_TH_8.bits.FUS_MO_TH_E12_8 = fw_output->FUS_R1A_MO_TH_E12_8;
    pFUSReg->FUS_MO_TH_9.bits.FUS_MO_TH_E12_9 = fw_output->FUS_R1A_MO_TH_E12_9;
}

}  // namespace v1_0
}  // namespace isphal
}  // namespace mtk

