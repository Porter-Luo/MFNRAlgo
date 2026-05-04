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

#define SET_REG(PFUS_REG, FUS_OUT, REG, FIELD) \
    PFUS_REG->REG.bits.FIELD = FUS_OUT->FIELD;
#define SET_PARAM(PFUS_PARAM, FUS_OUT, PARAM, FIELD) \
    PFUS_PARAM->PARAM = FUS_OUT->FIELD;

MVOID pack_fus2reg(FUS_OUTPUT_STRUCT* fw_output,      // input
                   mtk_cam_uapi_regmap_raw_fus* pFUSReg) {    // output
    SET_REG(pFUSReg, fw_output, FUS_REF_SFT, FUS_REF_BIT_SFT_0);
    SET_REG(pFUSReg, fw_output, FUS_REF_SFT, FUS_REF_BIT_SFT_1);
    SET_REG(pFUSReg, fw_output, FUS_REF_SFT, FUS_REF_BIT_SFT_2);
    SET_REG(pFUSReg, fw_output, FUS_REF_SFT, FUS_REF_BIT_SFT_LST);

    SET_REG(pFUSReg, fw_output, FUS_TUNE_OS0, FUS_OSC_TH_0);
    SET_REG(pFUSReg, fw_output, FUS_TUNE_OS0, FUS_OSC_TH_1);

    SET_REG(pFUSReg, fw_output, FUS_TUNE_OS1, FUS_OSC_TH_2);

    SET_REG(pFUSReg, fw_output, FUS_TUNE_OS2, FUS_OSC_MASK_TYPE);
    SET_REG(pFUSReg, fw_output, FUS_TUNE_OS2, FUS_OSC_COUNT);
    SET_REG(pFUSReg, fw_output, FUS_TUNE_OS2, FUS_OSC_BLDWD_0);
    SET_REG(pFUSReg, fw_output, FUS_TUNE_OS2, FUS_OSC_BLDWD_1);
    SET_REG(pFUSReg, fw_output, FUS_TUNE_OS2, FUS_OSC_BLDWD_2);

    SET_REG(pFUSReg, fw_output, FUS_TUNE_MO, FUS_MO_EN);
    SET_REG(pFUSReg, fw_output, FUS_TUNE_MO, FUS_MO_TH);
    SET_REG(pFUSReg, fw_output, FUS_TUNE_MO, FUS_MOSE_DYM_RATIO);
    SET_REG(pFUSReg, fw_output, FUS_TUNE_MO, FUS_MO_BLDWD);
    SET_REG(pFUSReg, fw_output, FUS_TUNE_MO, FUS_MOSE_RATIO_0);
    SET_REG(pFUSReg, fw_output, FUS_TUNE_MO, FUS_MOSE_RATIO_1);

    SET_REG(pFUSReg, fw_output, FUS_MO_TH_S, FUS_MO_TH_E01_S);
    SET_REG(pFUSReg, fw_output, FUS_MO_TH_S, FUS_MO_TH_E12_S);

    SET_REG(pFUSReg, fw_output, FUS_MO_TH_0, FUS_MO_TH_E01_0);
    SET_REG(pFUSReg, fw_output, FUS_MO_TH_0, FUS_MO_TH_E12_0);

    SET_REG(pFUSReg, fw_output, FUS_MO_TH_1, FUS_MO_TH_E01_1);
    SET_REG(pFUSReg, fw_output, FUS_MO_TH_1, FUS_MO_TH_E12_1);

    SET_REG(pFUSReg, fw_output, FUS_MO_TH_2, FUS_MO_TH_E01_2);
    SET_REG(pFUSReg, fw_output, FUS_MO_TH_2, FUS_MO_TH_E12_2);

    SET_REG(pFUSReg, fw_output, FUS_MO_TH_3, FUS_MO_TH_E01_3);
    SET_REG(pFUSReg, fw_output, FUS_MO_TH_3, FUS_MO_TH_E12_3);

    SET_REG(pFUSReg, fw_output, FUS_MO_TH_4, FUS_MO_TH_E01_4);
    SET_REG(pFUSReg, fw_output, FUS_MO_TH_4, FUS_MO_TH_E12_4);

    SET_REG(pFUSReg, fw_output, FUS_MO_TH_5, FUS_MO_TH_E01_5);
    SET_REG(pFUSReg, fw_output, FUS_MO_TH_5, FUS_MO_TH_E12_5);

    SET_REG(pFUSReg, fw_output, FUS_MO_TH_6, FUS_MO_TH_E01_6);
    SET_REG(pFUSReg, fw_output, FUS_MO_TH_6, FUS_MO_TH_E12_6);

    SET_REG(pFUSReg, fw_output, FUS_MO_TH_7, FUS_MO_TH_E01_7);
    SET_REG(pFUSReg, fw_output, FUS_MO_TH_7, FUS_MO_TH_E12_7);

    SET_REG(pFUSReg, fw_output, FUS_MO_TH_8, FUS_MO_TH_E01_8);
    SET_REG(pFUSReg, fw_output, FUS_MO_TH_8, FUS_MO_TH_E12_8);

    SET_REG(pFUSReg, fw_output, FUS_MO_TH_9, FUS_MO_TH_E01_9);
    SET_REG(pFUSReg, fw_output, FUS_MO_TH_9, FUS_MO_TH_E12_9);

    SET_REG(pFUSReg, fw_output, FUS_PFUS0, FUS_PFUS_0_0);
    SET_REG(pFUSReg, fw_output, FUS_PFUS0, FUS_PFUS_0_1);

    SET_REG(pFUSReg, fw_output, FUS_PFUS1, FUS_PFUS_0_2);
    SET_REG(pFUSReg, fw_output, FUS_PFUS1, FUS_PFUS_1_1);

    SET_REG(pFUSReg, fw_output, FUS_PFUS2, FUS_PFUS_1_2);
    SET_REG(pFUSReg, fw_output, FUS_PFUS2, FUS_PFUS_0_ACC);
    SET_REG(pFUSReg, fw_output, FUS_PFUS2, FUS_PFUS_1_ACC);
    SET_REG(pFUSReg, fw_output, FUS_PFUS2, FUS_PFUS_SRC);

    SET_REG(pFUSReg, fw_output, FUS_NR_TUNE_0, FUS_NR_E0_RAT);
    SET_REG(pFUSReg, fw_output, FUS_NR_TUNE_0, FUS_NR_E0_PRE_RAT);
    SET_REG(pFUSReg, fw_output, FUS_NR_TUNE_0, FUS_NR_E0_STD_GAIN);

    SET_REG(pFUSReg, fw_output, FUS_NR_NM_0, FUS_NR_E0_NM_SL);
    SET_REG(pFUSReg, fw_output, FUS_NR_NM_0, FUS_NR_E0_NM_OFST);

    SET_REG(pFUSReg, fw_output, FUS_NR_TUNE_1, FUS_NR_E1_RAT);
    SET_REG(pFUSReg, fw_output, FUS_NR_TUNE_1, FUS_NR_E1_PRE_RAT);
    SET_REG(pFUSReg, fw_output, FUS_NR_TUNE_1, FUS_NR_E1_STD_GAIN);

    SET_REG(pFUSReg, fw_output, FUS_NR_NM_1, FUS_NR_E1_NM_SL);
    SET_REG(pFUSReg, fw_output, FUS_NR_NM_1, FUS_NR_E1_NM_OFST);

    SET_REG(pFUSReg, fw_output, FUS_NR_TUNE_2, FUS_NR_E2_RAT);
    SET_REG(pFUSReg, fw_output, FUS_NR_TUNE_2, FUS_NR_E2_PRE_RAT);
    SET_REG(pFUSReg, fw_output, FUS_NR_TUNE_2, FUS_NR_E2_STD_GAIN);

    SET_REG(pFUSReg, fw_output, FUS_NR_NM_2, FUS_NR_E2_NM_SL);
    SET_REG(pFUSReg, fw_output, FUS_NR_NM_2, FUS_NR_E2_NM_OFST);

    SET_REG(pFUSReg, fw_output, FUS_NR_ANC_0, FUS_NR_E0_NM_ANC);
    SET_REG(pFUSReg, fw_output, FUS_NR_ANC_0, FUS_NR_E0_NM_BLDWD);

    SET_REG(pFUSReg, fw_output, FUS_NR_ANC_1, FUS_NR_E1_NM_ANC);
    SET_REG(pFUSReg, fw_output, FUS_NR_ANC_1, FUS_NR_E1_NM_BLDWD);

    SET_REG(pFUSReg, fw_output, FUS_NR_ANC_2, FUS_NR_E2_NM_ANC);
    SET_REG(pFUSReg, fw_output, FUS_NR_ANC_2, FUS_NR_E2_NM_BLDWD);

    SET_REG(pFUSReg, fw_output, FUS_NR_NMH_0, FUS_NR_E0_NM_SL2);
    SET_REG(pFUSReg, fw_output, FUS_NR_NMH_0, FUS_NR_E0_NM_OFST2);

    SET_REG(pFUSReg, fw_output, FUS_NR_NMH_1, FUS_NR_E1_NM_SL2);
    SET_REG(pFUSReg, fw_output, FUS_NR_NMH_1, FUS_NR_E1_NM_OFST2);

    SET_REG(pFUSReg, fw_output, FUS_NR_NMH_2, FUS_NR_E2_NM_SL2);
    SET_REG(pFUSReg, fw_output, FUS_NR_NMH_2, FUS_NR_E2_NM_OFST2);

    SET_REG(pFUSReg, fw_output, FUS_CONFIG, FUS_SRC_USE);
    SET_REG(pFUSReg, fw_output, FUS_CONFIG, FUS_FRNR_EN);
    SET_REG(pFUSReg, fw_output, FUS_CONFIG, FUS_MO_FUNC);
    SET_REG(pFUSReg, fw_output, FUS_CONFIG, FUS_MO_BLDWD_RAT);
}
}  // namespace v1_0
}  // namespace isphal
}  // namespace mtk

