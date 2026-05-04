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
 * MediaTek Inc. (C) 2022. All rights reserved.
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

/*
**
** Copyright 2008, The Android Open Source Project
**
** Licensed under the Apache License, Version 2.0 (the "License");
** you may not use this file except in compliance with the License.
** You may obtain a copy of the License at
**
**     http://www.apache.org/licenses/LICENSE-2.0
**
** Unless required by applicable law or agreed to in writing, software
** distributed under the License is distributed on an "AS IS" BASIS,
** WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
** See the License for the specific language governing permissions and
** limitations under the License.
*/

#ifndef AAA_COMMON_AITRACKING_MGR_PARAMETERS_MGR_DEFAULT_MTKAIOTPARAM_H_
#define AAA_COMMON_AITRACKING_MGR_PARAMETERS_MGR_DEFAULT_MTKAIOTPARAM_H_

#include <stdint.h>

#ifndef AITRACKINGOT_VERSION
#define AITRACKINGOT_VERSION 22283001
#endif
#ifndef GROUPAITRACKING_HEADER
#define GROUPAITRACKING_HEADER 12348765
#endif

struct pipeline_aitrackingot_Param {
    uint32_t header                          = 12348765;
    uint32_t size                            = 948;
    uint32_t version                         = 22283001;
    uint32_t minimumVersion                  = 0;
    uint32_t reservedHeader00[4]             = {0, 0, 0, 0};
    uint16_t u2APUPowerBoost                 = 15;
    uint16_t u2APUPowerDeadline              = 100;
    uint16_t u2APUPowerAbortTime             = 0;
    uint16_t u2ReservedMDLA00                = 0;
    uint16_t u2ReservedMDLA01                = 0;
    uint16_t u2ReservedMDLA02                = 0;
    uint16_t u2ReservedMDLA03                = 0;
    uint16_t u2ReservedMDLA04                = 0;
    uint16_t u2DisableAIOT                   = 0;
    uint16_t u2DisableOnlineClassifier       = 0;
    uint16_t u2DisableAIMOT                  = 0;
    uint16_t u2ReservedDisable00             = 0;
    uint16_t u2ReservedDisable01             = 0;
    uint16_t u2ReservedDisable02             = 0;
    uint16_t u2ReservedDisable03             = 0;
    uint16_t u2ReservedDisable04             = 0;
    uint16_t u2TargetObjNum                  = 1;
    uint16_t u2TargetObjList[9]              = {0, 0, 0, 0, 0, 0, 0, 0, 0};
    int32_t  i4ZoomRatioAmendModeAIOT        = 1;
    int32_t  i4ZoomRatioAmendModeAIMOT       = 1;
    float    fZoomRatioMaxChange             = 1.5;
    uint32_t reservedCtrl[8]                 = {0, 0, 0, 0, 0, 0, 0, 0};
    int32_t  i4SearchCtrlL2GShowFrames       = 2;
    int32_t  i4OnlineClassifierCompressedDim = 32;
    int32_t  i4SearchCtrlL2GFrames           = 32;
    float    fSearchCtrlL2GConf              = 0.4;
    int32_t  i4SearchCtrlG2LFrames           = 4;
    float    fSearchCtrlG2LConfGlobal        = 0.4;
    float    fSearchCtrlG2LConfLocal         = 0.75;
    int32_t  i4SearchCtrlG2LSmoothFrames     = 8;
    float    fSearchCtrlG2LSmoothConf        = 0.6;
    float    fSearchCtrlG2LSmoothLastConf    = 0.7;
    float    fAIOTKalmanSTDWeightPosition    = 0.05;
    float    fAIOTKalmanSTDWeightVelocity    = 0.025;
    float    fAIOTSkipFrames                 = 1.0;
    int32_t  i4OCInit_CG_ITER                = 60;
    int32_t  i4OCInit_GN_ITER                = 6;
    int32_t  i4OCFLETCHER_REEVES             = 0;
    float    fOCMEMORY_UPDATE_THRESHOLD      = 0.5;
    float    fOCLEARNING_RATE                = 0.01;
    float    fOCINIT_SAMPLES_MINIMUM_WEIGHT  = 0.25;
    int32_t  i4OCHARD_NEGATIVE_CG_ITER       = 5;
    int32_t  i4OCMEMORY_SKIPPING             = 2;
    int32_t  i4OCTRAIN_SKIPPING              = 10;
    int32_t  i4OCCG_ITER                     = 5;
    int32_t  i4OCADVANCED_LOCALIZATION       = 1;
    float    fOCTARGET_NOT_FOUND_THRESHOLD   = 0.25;
    float    fOCDISTRACTOR_THRESHOLD         = 0.8;
    float    fOCHARD_NEGATIVE_THRESHOLD      = 0.5;
    float    fOCTARGET_NEIGHBORHOOD_SCALE    = 2.2;
    float    fOCDISPLACEMENT_SCALE           = 0.8;
    float    fOCHARD_NEGATIVE_LEARNING_RATE  = 0.02;
    uint32_t reservedAIOT[16]
        = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    uint32_t u4ApuPreProcSize                = 480;
    uint32_t reservedCtrlFeature[16]
        = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    float    fDetectPadS                     = 0.15;
    float    fDetectPadB                     = 0.9;
    float    fDetectPadT                     = 0.3;
    float    fDetectThresholdInitMinIOU      = 0.3;
    float    fDetectThresholdLocal           = 0.3;
    float    fDetectThresholdGlobal          = 0.5;
    float    fNMSThreshold                   = 0.45;
    uint16_t u2DetectionMode                 = 0;
    uint16_t u2NumberOfResults               = 20;
    uint32_t reservedDetFeature[16]
        = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    uint32_t u4IsEnableHalfFps               = 1;
    uint32_t u4IsEnableDynamicReID           = 1;
    int32_t  i4ReIDPeriod                    = 5;
    int32_t  i4LastReIDUpdate                = 0;
    float    fSlightlyThreshold              = 0.0;
    float    fStronglyThreshold              = 0.35;
    float    fExpandIOUThresh                = 1.2;
    int32_t  i4SkipS1Thresh                  = 2;
    int32_t  i4StrongOccThresh               = 2;
    float    fOccIOUThreshold                = 0.5;
    float    fOccFootThreshold               = 0.1;
    uint32_t u4IsEnableBT                    = 1;
    float    fCmpBTIouThreshold[4]           = {0.85, 0.75, 0.0, 0.0};
    float    fCmpBTFootThreshold             = 0.1;
    uint32_t i4IsFilterRegion                = 1;
    float    fFilterRegionRatio              = 0.1;
    float    fPenaltyThreshold               = 0.4;
    float    fBoxfilterSizeThresh            = 0.005;
    float    fWinInf                         = 0.5;
    float    fConfInfPow                     = 0.5;
    uint32_t u4FilterNumThreshold            = 3;
    uint32_t u4IsEnableLenConfWeight         = 1;
    float    fCmpTrack0FirstThreshold[4]     = {0.3, 0.2, 0.0, 0.0};
    float    fCmpTrack0CurrentThreshold[4]   = {0.3, 0.2, 0.0, 0.0};
    float    fCmpAllTrackCurrentThreshold[4] = {0.7, 0.5, 0.0, 0.0};
    float    fCmpIOUThreshold                = 0.5;
    int32_t  i4MarkLossTrackerFrames[4]      = {30, 15, 0, 0};
    int32_t  i4MarkLossTrackerFramesT0[4]    = {10, 5, 0, 0};
    int32_t  i4RemoveTrackerFrames           = 15;
    int32_t  i4RemoveTrackerFramesT0         = 30;
    float    fSTrackAlpha                    = 0.9;
    uint32_t i4IsEnableStep1CmpAllFirstFeat  = 0;
    float    fPickyUpdateThreshold           = 0.0;
    uint32_t i4IsEnableUpdateBBox2           = 0;
    uint32_t i4IsEnableInitCheck             = 1;
    float    fInitOverlayThreshold           = 0.7;
    float    fInitDetConfThreshold           = 0.7;
    float    fSTrackAlphaBox2                = 0.9;
    float    fConfWeightPow                  = 0.25;
    float    fLenWeightTable[30]
        = {0.0, 0.6321, 0.7569, 0.8231, 0.8647, 0.8931,
           0.9137, 0.929, 0.9409, 0.9502, 0.9577, 0.9637,
           0.9687, 0.9728, 0.9763, 0.9792, 0.9817, 0.9838,
           0.9856, 0.9872, 0.9886, 0.9898, 0.9908, 0.9917,
           0.9925, 0.9933, 0.9939, 0.9945, 0.995, 0.9954};
    uint32_t u4IsEnableKalmanFilter          = 1;
    uint32_t u4IsEnableKalmanMiss            = 1;
    float    fKalmanMissThreshold            = 0.25;
    float    fKalmanSTDWeightPosition        = 0.05;
    float    fKalmanSTDWeightVelocity        = 0.025;
    float    fFuseIOUTracker0                = 0.35;
    float    fFuseIOUTrackerOthers           = 0.05;
    float    fFuseIOUKalmanFilter            = 0.25;
    int32_t  i4RecoveryTrackerFrames         = 10;
    float    fCmpTrack0RecoveryThreshold     = 0.2;
    uint32_t u4IsEnableHalfBodyRecovery      = 1;
    float    vHalfBodyRatio[4]               = {0.25, 0.5, 0.75, 0.0};
    uint32_t reservedAIMOTFeature[16]
        = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
};  // pipeline_aitrackingot_Param
static_assert(sizeof(pipeline_aitrackingot_Param) == 948,
    "struct pipeline_aitrackingot_Param size should be 948 bytes");



#ifndef AITRACKING_MERGE_PARAM_UTILS
#define AITRACKING_MERGE_PARAM_UTILS

enum pipeline_aitracking_Errors {
    AIOT_NO_ERROR                      = 0,
    AIOT_ERROR_NULL                    = -1,
    AIOT_ERROR_HEADER                  = -2,
    AIOT_ERROR_SIZE                    = -3,
    AIOT_ERROR_VERSION                 = -4,
    AIOT_ERROR_NOT_BACKWARD_COMPATIBLE = -5,
    AIOT_WARNING_SIZE_NOT_MATCHED      = 1
};

#include <string.h>
template<class T> int AITrackingMergeParam(T* param, int32_t* inputParam) {
    if (inputParam == nullptr) return AIOT_ERROR_NULL;
    if (inputParam[0] != GROUPAITRACKING_HEADER)
        return AIOT_ERROR_HEADER;  // check header
    if (inputParam[1] == 0)
        return AIOT_ERROR_SIZE;  // check size and version
    if (inputParam[2] == 0)
        return AIOT_ERROR_VERSION;  // check size and version
    if (inputParam[1] >= sizeof(uint32_t)*4) {  // check the minimumVersion
        if (inputParam[3] != 0 && param->version < inputParam[3])
            return AIOT_ERROR_NOT_BACKWARD_COMPATIBLE;
    }
    uint32_t minSize = (uint32_t)sizeof(T);
    if (minSize > inputParam[1])
        minSize = inputParam[1];
    memcpy(param, inputParam, minSize);

    return sizeof(T) == inputParam[1] ?
        AIOT_NO_ERROR : AIOT_WARNING_SIZE_NOT_MATCHED;
}

#endif  // AITRACKING_MERGE_PARAM_UTILS


#endif  // AAA_COMMON_AITRACKING_MGR_PARAMETERS_MGR_DEFAULT_MTKAIOTPARAM_H_
