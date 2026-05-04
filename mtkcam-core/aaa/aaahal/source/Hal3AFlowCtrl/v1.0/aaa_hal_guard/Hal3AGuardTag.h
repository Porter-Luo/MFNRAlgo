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

#ifndef AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_AAA_HAL_GUARD_HAL3AGUARDTAG_H_
#define AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_AAA_HAL_GUARD_HAL3AGUARDTAG_H_

namespace mtk {
namespace hal3a {

enum Tag3AEnum {
  k3ACalcNone = 0,
  /* SetParam */
  kStart3A = 1,
  kSttS,
  kAeS,
  kAwbS,
  kLscS,
  kFlashS,
  kFlkS,
  kAfAS,
  kToneS,
  kAi3aS,
  kSenS,
  kIrS,
  kAfG,
  kMgrS_E,
  /* Calculate */
  kAfAC,
  kSttC,
  kFlashPreC,
  kSenC,
  kFlkC,
  kAeC,
  kToneC,
  kIrC,
  kAwbC,
  kLscC,
  kFlashC,
  kAi3aC,
  kAwbPostC,
  kMgrC_E,
  /* streamOn */
  kStartStreamOn,
  kSttStart,
  kAeStart,
  kAwbStart,
  kAfStart,
  kLscStart,
  kFlashStart,
  kFlkStart,
  kAfAStart,
  kToneStart,
  kAi3aStart,
  kSensorStart,
  kIrStart,
  kMgrStreamOn_E,
  /* Init */
  kStartInit,
  kSttInit,
  kAeInit,
  kAwbInit,
  kLscInit,
  kFlashInit,
  kFlkInit,
  kAfAInit,
  kToneInit,
  kAi3aInit,
  kSensorInit,
  kIrInit,
  kAfInit,
  kMgrInit_E,
  /* Config */
  kStartCf,
  kSyncFlowCf,
  kDBKeyCf,
  kMgrCf_B1,
  kAfCf,
  kLscCf,
  kFlkCf,
  kAfACf,
  kAi3aCf,
  kSensorCf,
  kIrCf,
  kMgrCf_E1,
  kCfGetInfo,
  kMgrCf_E,
  kMgrCf_B2,
  kAwbPreCf,
  kAePreCf,
  kSttCf,
  kAeCf,
  kAwbCf,
  kToneCf,
  kFlashCf,
  kMgrCf_E2,
  /* Uninit */
  kStartUninit,
  kSttUninit,
  kAeUninit,
  kAwbUninit,
  kAfUninit,
  kLscUninit,
  kFlashUninit,
  kFlkUninit,
  kAfAUninit,
  kToneUninit,
  kAi3aUninit,
  kSensorUninit,
  kIrUninit,
  kMgrUninit_E,
  /* streamOff */
  kStartStreamOff,
  kAeStop,
  kAwbStop,
  kAfStop,
  kLscStop,
  kFlashStop,
  kFlkStop,
  kAfAStop,
  kToneStop,
  kAi3aStop,
  kSensorStop,
  kIrStop,
  kSttStop,
  kMgrStop_E,
  kModuleNum,
};

};  // namespace hal3a
};  // namespace mtk

#endif  // AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_AAA_HAL_GUARD_HAL3AGUARDTAG_H_
