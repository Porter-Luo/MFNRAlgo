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

#ifndef AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V4_MODULE_CONTROL_H_
#define AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V4_MODULE_CONTROL_H_

namespace NSIspTuning {
// for module control
// 0~56 : top control of all module
// 57~  : customize variables which can be added at will
typedef enum {
    M_RAW_START = 0,     // 0
    M_LTM = M_RAW_START,
    M_DGN,
    M_LSC,
    M_CAC,
    M_WB,
    M_HLR,               // 5
    M_QRM,
    M_QBPC,
    M_OBC,
    M_BPC,
    M_CT,                // 10
    M_PDC,
    M_RNR,
    M_RGBWM,
    M_RAW_END,
    M_DM = M_RAW_END,
    M_RGB_START,
    M_CCM = M_RGB_START,
    M_GGM,
    M_RGB_END,           // 15
    M_G2C = M_RGB_END,
    M_G2CX,
    M_YUV_START,
    M_CNR = M_YUV_START,
    M_CNT,
    M_ABF,
    M_BOK,               // 20
    M_TNC,
    M_SNR,
    M_SNR_SKIN_LINK,
    M_EE,
    M_AKS,               // 25
    M_COLOR,
    M_SNRS,
    M_TNC_START,
    M_C3D = M_TNC_START,
    M_LMC,
    M_GTM,               // 30
    M_BCE,
    M_LME,
    M_TNC_END,
    M_HFE = M_TNC_END,
    M_TCYS,
    M_TCY,
    M_CGN,
    M_TDSHP,             // 35
    M_C2G,
    M_NDG,
    M_ME,
    M_MM,
    M_IGGM,              // 40
    M_WPE,
    M_YUV_END,
    M_TCC = M_YUV_END,
    M_FUS,
    M_LTMS,
    M_TNCS,              // 45
    M_TNR,
    M_REC,
    M_HPX,
    M_RZH4N6T,
    M_HFG,               // 50
    M_SLK,
    M_DRZH2N,
    M_DRZS4N,
    M_DRZS8T,
    M_DRZ8T,             // 55
    M_URZ6T,
    M_TEST1,
    M_HDBPC,
    M_NBPC,
    M_FEATURE_NUM
} eISP_MOUDLE_CONTORL;
};  // namespace NSIspTuning

#endif  // AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V4_MODULE_CONTROL_H_
