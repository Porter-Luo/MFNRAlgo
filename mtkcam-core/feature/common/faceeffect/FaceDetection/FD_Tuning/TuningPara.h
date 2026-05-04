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
 * MediaTek Inc. (C) 2010. All rights reserved.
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

#ifndef FEATURE_COMMON_FACEEFFECT_FACEDETECTION_FD_TUNING_TUNINGPARA_H_
#define FEATURE_COMMON_FACEEFFECT_FACEDETECTION_FD_TUNING_TUNINGPARA_H_

#include "MTKDetectionType.h"

struct tuning_para {
  MUINT32 FDThreshold;   // default 256, suggest range: 100~400 bigger is harder
  MUINT32 DisLimit;      // default 4, suggest range: 1 ~ 4
  MUINT32 DecreaseStep;  // default 48, suggest range: 0 ~ 384
  MUINT32 FDMINSZ;
  MUINT32 DelayThreshold;  // default 20, under this goes to median reliability,
                           // above goes high
  MUINT32 DelayCount;  // default 2, for median reliability face, should have
                       // deteced in continous frame
  MUINT32 MajorFaceDecision;  // default 1, 0: Size fist.  1: Center first.   2:
                              // Size first perframe. 3: Center first per frame
  MUINT8 OTBndOverlap;        // default 8, suggest range: 6 ~ 9
  MUINT32 OTRatio;            // default 960, suggest range: 400~1200
  MUINT32 OTds;               // default 2, suggest range: 1~2
  MUINT32 OTtype;             // default 1, suggest range: 0~1
  MUINT32 SmoothLevel;        // default 8, suggest range: 0~16
  MUINT32 Momentum;           // default 2819,
  MUINT32 SmoothLevelUI;      // default 8, suggest range: 0~16
  MUINT32 MomentumUI;         // default 2818
  MUINT32 MaxTrackCount;      // default 10, suggest range: 0~120
  MUINT8 SilentModeFDSkipNum;  // default 0, suggest range: 0~2
  MUINT8 HistUpdateSkipNum;    // default 1, suggest range: 0~5
  MUINT32 FDSkipStep;          // default 2, suggest range: 2~6
  MUINT32 FDRectify;  // default 10000000 means disable and 0 means disable as
                      // well. suggest range: 5~10
  MUINT32 FDRefresh;  // default 3, suggest range: 30~120
};

static struct tuning_para tuning_35 = {
    256,   // FDThreshold;
    4,     // DisLimit;
    384,   // DecreaseStep;
    0,     // FDMINSZ;
    127,   // DelayThreshold;
    3,     // DelayCount;
    1,     // MajorFaceDecision;
    8,     // OTBndOverlap;
    1088,  // OTRatio;
    2,     // OTds;
    1,     // OTtype;
    8,     // SmoothLevel;
    0,     // Momentum;
    0,     // SmoothLevelUI;
    0,     // MomentumUI;
    10,    // MaxTrackCount;
    0,     // SilentModeFDSkipNum;
    1,     // HistUpdateSkipNum;
    2,     // FDSkipStep;
    10,    // FDRectify;
    3      // FDRefresh;
};

static struct tuning_para tuning_40 = {
    200,   // FDThreshold;
    4,     // DisLimit;
    192,   // DecreaseStep;
    0,     // FDMINSZ;
    50,    // DelayThreshold;
    2,     // DelayCount;
    14,    // MajorFaceDecision;
    8,     // OTBndOverlap;
    1088,  // OTRatio;
    2,     // OTds;
    1,     // OTtype;
    8,     // SmoothLevel;
    0,     // Momentum;
    0,     // SmoothLevelUI;
    0,     // MomentumUI;
    10,    // MaxTrackCount;
    0,     // SilentModeFDSkipNum;
    1,     // HistUpdateSkipNum;
    2,     // FDSkipStep;
    10,    // FDRectify;
    3      // FDRefresh;
};

static struct tuning_para tuning_50 = {
    293,   // FDThreshold;
    1,     // DisLimit;
    48,    // DecreaseStep;
    0,     // FDMINSZ;
    293,   // DelayThreshold;
    2,     // DelayCount;
    1,     // MajorFaceDecision;
    8,     // OTBndOverlap;
    800,   // OTRatio;
    2,     // OTds;
    1,     // OTtype;
    8,     // SmoothLevel;
    2821,  // Momentum;
    0,     // SmoothLevelUI;
    0,     // MomentumUI;
    10,    // MaxTrackCount;
    0,     // SilentModeFDSkipNum;
    1,     // HistUpdateSkipNum;
    2,     // FDSkipStep;
    10,    // FDRectify;
    3      // FDRefresh;
};

static struct tuning_para tuning_51 = {
    232,   // FDThreshold;
    1,     // DisLimit;
    20,    // DecreaseStep;
    0,     // FDMINSZ;
    295,   // DelayThreshold;
    2,     // DelayCount;
    14,    // MajorFaceDecision;
    8,     // OTBndOverlap;
    800,   // OTRatio;
    2,     // OTds;
    1,     // OTtype;
    8,     // SmoothLevel;
    2819,  // Momentum;
    8,     // SmoothLevelUI;
    2818,  // MomentumUI;
    6,     // MaxTrackCount;
    0,     // SilentModeFDSkipNum;
    1,     // HistUpdateSkipNum;
    2,     // FDSkipStep;
    10,    // FDRectify;
    3      // FDRefresh;
};

static struct tuning_para tuning_52 = {
    283,   // FDThreshold;
    1,     // DisLimit;
    40,    // DecreaseStep;
    0,     // FDMINSZ;
    295,   // DelayThreshold;
    2,     // DelayCount;
    14,    // MajorFaceDecision;
    8,     // OTBndOverlap;
    800,   // OTRatio;
    2,     // OTds;
    1,     // OTtype;
    8,     // SmoothLevel;
    2819,  // Momentum;
    8,     // SmoothLevelUI;
    2818,  // MomentumUI;
    10,    // MaxTrackCount;
    0,     // SilentModeFDSkipNum;
    1,     // HistUpdateSkipNum;
    2,     // FDSkipStep;
    10,    // FDRectify;
    1      // FDRefresh;
};

static struct tuning_para tuning_53 = {
    283,   // FDThreshold;
    1,     // DisLimit;
    40,    // DecreaseStep;
    0,     // FDMINSZ;
    295,   // DelayThreshold;
    2,     // DelayCount;
    14,    // MajorFaceDecision;
    8,     // OTBndOverlap;
    800,   // OTRatio;
    2,     // OTds;
    1,     // OTtype;
    8,     // SmoothLevel;
    2819,  // Momentum;
    8,     // SmoothLevelUI;
    2818,  // MomentumUI;
    10,    // MaxTrackCount;
    0,     // SilentModeFDSkipNum;
    1,     // HistUpdateSkipNum;
    2,     // FDSkipStep;
    10,    // FDRectify;
    1      // FDRefresh;
};

static struct tuning_para tuning_531 = {
    250,   // FDThreshold;
    1,     // DisLimit;
    20,    // DecreaseStep;
    0,     // FDMINSZ;
    265,   // DelayThreshold;
    2,     // DelayCount;
    14,    // MajorFaceDecision;
    8,     // OTBndOverlap;
    800,   // OTRatio;
    2,     // OTds;
    1,     // OTtype;
    8,     // SmoothLevel;
    2819,  // Momentum;
    8,     // SmoothLevelUI;
    2818,  // MomentumUI;
    10,    // MaxTrackCount;
    0,     // SilentModeFDSkipNum;
    1,     // HistUpdateSkipNum;
    2,     // FDSkipStep;
    10,    // FDRectify;
    1      // FDRefresh;
};

static struct tuning_para tuning_533 = {
    260,   // FDThreshold;  Model 2138
    1,     // DisLimit;
    60,    // DecreaseStep;
    0,     // FDMINSZ;
    300,   // DelayThreshold;
    2,     // DelayCount;
    14,    // MajorFaceDecision;
    8,     // OTBndOverlap;
    800,   // OTRatio;
    2,     // OTds;
    1,     // OTtype;
    8,     // SmoothLevel;
    2819,  // Momentum;
    8,     // SmoothLevelUI;
    2818,  // MomentumUI;
    10,    // MaxTrackCount;
    0,     // SilentModeFDSkipNum;
    1,     // HistUpdateSkipNum;
    2,     // FDSkipStep;
    10,    // FDRectify;
    1      // FDRefresh;
};

#endif  // FEATURE_COMMON_FACEEFFECT_FACEDETECTION_FD_TUNING_TUNINGPARA_H_
