/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly prohibited.
 */
/* MediaTek Inc. (C) 2021. All rights reserved.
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

/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE") RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN "AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY, FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT MEDIATEK'S OPTION,
TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS PRINCIPLES.
 ************************************************************************************************/

#include <mtkcam-interfaces/feature/mcnr/MCNRPlatform.h>
#include <stdlib.h>

namespace NSCam {
namespace MCNR {

#define VAR_4K_60_MCNR_WPE_COST_THRESHOLD 25
#define VAR_4K_60_MCNR_WPE_COST_INTERVAL0 16000
#define VAR_4K_60_MCNR_WPE_COST_INTERVAL1 100000
#define VAR_4K_60_MCNR_WPE_COST_INTERVAL2 VAR_MCNR_WPE_COST_INTERVAL_MAX

#define VAR_FHD_60_MCNR_WPE_COST_THRESHOLD 25
#define VAR_FHD_60_MCNR_WPE_COST_INTERVAL0 32000
#define VAR_FHD_60_MCNR_WPE_COST_INTERVAL1 256000
#define VAR_FHD_60_MCNR_WPE_COST_INTERVAL2 VAR_MCNR_WPE_COST_INTERVAL_MAX

#define VAR_4K_30_MCNR_WPE_COST_THRESHOLD 25
#define VAR_4K_30_MCNR_WPE_COST_INTERVAL0 16000
#define VAR_4K_30_MCNR_WPE_COST_INTERVAL1 128000
#define VAR_4K_30_MCNR_WPE_COST_INTERVAL2 VAR_MCNR_WPE_COST_INTERVAL_MAX

#define VAR_FHD_30_MCNR_WPE_COST_THRESHOLD 25
#define VAR_FHD_30_MCNR_WPE_COST_INTERVAL0 32000
#define VAR_FHD_30_MCNR_WPE_COST_INTERVAL1 256000
#define VAR_FHD_30_MCNR_WPE_COST_INTERVAL2 VAR_MCNR_WPE_COST_INTERVAL_MAX

#define VAR_8K_MCNR_WPE_COST_THRESHOLD 11
#define VAR_8K_MCNR_WPE_COST_INTERVAL0 32000
#define VAR_8K_MCNR_WPE_COST_INTERVAL1 256000
#define VAR_8K_MCNR_WPE_COST_INTERVAL2 VAR_MCNR_WPE_COST_INTERVAL_MAX

#define VAR_SMVR_MCNR_WPE_COST_THRESHOLD 25
#define VAR_SMVR_MCNR_WPE_COST_INTERVAL0 16000
#define VAR_SMVR_MCNR_WPE_COST_INTERVAL1 128000
#define VAR_SMVR_MCNR_WPE_COST_INTERVAL2 VAR_MCNR_WPE_COST_INTERVAL_MAX

#define HWME_FST_BW_BYTES 44

MCNRCustParam MCNRPlatform::getMCNRCustParam(const MCNRCostKey& key) {
  if (key.is8K) {
    return MCNRCustParam(WpeCustParam(VAR_8K_MCNR_WPE_COST_THRESHOLD,
                                      VAR_8K_MCNR_WPE_COST_INTERVAL0,
                                      VAR_8K_MCNR_WPE_COST_INTERVAL1,
                                      VAR_8K_MCNR_WPE_COST_INTERVAL2,
                                      HWME_FST_BW_BYTES));
  } else if (key.is4K && key.fps > 30 && key.fps <= 60) {
    return MCNRCustParam(WpeCustParam(VAR_4K_60_MCNR_WPE_COST_THRESHOLD,
                                      VAR_4K_60_MCNR_WPE_COST_INTERVAL0,
                                      VAR_4K_60_MCNR_WPE_COST_INTERVAL1,
                                      VAR_4K_60_MCNR_WPE_COST_INTERVAL2,
                                      HWME_FST_BW_BYTES));
  } else if (!key.is4K && key.fps > 30 && key.fps <= 60) {
    return MCNRCustParam(WpeCustParam(VAR_FHD_60_MCNR_WPE_COST_THRESHOLD,
                                      VAR_FHD_60_MCNR_WPE_COST_INTERVAL0,
                                      VAR_FHD_60_MCNR_WPE_COST_INTERVAL1,
                                      VAR_FHD_60_MCNR_WPE_COST_INTERVAL2,
                                      HWME_FST_BW_BYTES));
  } else if (key.is4K && key.fps <= 30) {
    return MCNRCustParam(WpeCustParam(VAR_4K_30_MCNR_WPE_COST_THRESHOLD,
                                      VAR_4K_30_MCNR_WPE_COST_INTERVAL0,
                                      VAR_4K_30_MCNR_WPE_COST_INTERVAL1,
                                      VAR_4K_30_MCNR_WPE_COST_INTERVAL2,
                                      HWME_FST_BW_BYTES));
  } else if (!key.is4K && key.fps <= 30) {
    return MCNRCustParam(WpeCustParam(VAR_FHD_30_MCNR_WPE_COST_THRESHOLD,
                                      VAR_FHD_30_MCNR_WPE_COST_INTERVAL0,
                                      VAR_FHD_30_MCNR_WPE_COST_INTERVAL1,
                                      VAR_FHD_30_MCNR_WPE_COST_INTERVAL2,
                                      HWME_FST_BW_BYTES));
  } else if (key.fps >= 120) {
    return MCNRCustParam(WpeCustParam(VAR_SMVR_MCNR_WPE_COST_THRESHOLD,
                                      VAR_SMVR_MCNR_WPE_COST_INTERVAL0,
                                      VAR_SMVR_MCNR_WPE_COST_INTERVAL1,
                                      VAR_SMVR_MCNR_WPE_COST_INTERVAL2,
                                      HWME_FST_BW_BYTES));
  } else {
    return MCNRCustParam();
  }
}

PathengineHint MCNRPlatform::getPathengineHint() {
  PathengineHint hint;
  hint.min1 = MSize(6, 4);
  hint.min2 = MSize(30, 20);
  hint.useNRX = true;
  hint.useZeroTNRWO = false;
  hint.supportTNROff = true;
  hint.supportSS = true;
  hint.supportHWCost = true;
  return hint;
}

const size_t MCNRPlatform::FD_MIN_W = 640;
const size_t MCNRPlatform::ME_MIN_W = 576;
const size_t MCNRPlatform::DOWN4_MIN_F0_W = 0;
const size_t MCNRPlatform::DOWN4_MIN_F1_W = 0;

const bool MCNRPlatform::supportPFT = true;
const bool MCNRPlatform::supportAISeg = true;
const bool MCNRPlatform::supportAIColor = true;
const bool MCNRPlatform::supportCsmcsoN1For60Fps = false;
const bool MCNRPlatform::supportILBokeh = true;

};  //  namespace MCNR
};  //  namespace NSCam

