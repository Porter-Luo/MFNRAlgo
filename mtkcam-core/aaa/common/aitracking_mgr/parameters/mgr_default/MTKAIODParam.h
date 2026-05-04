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

#ifndef AAA_COMMON_AITRACKING_MGR_PARAMETERS_MGR_DEFAULT_MTKAIODPARAM_H_
#define AAA_COMMON_AITRACKING_MGR_PARAMETERS_MGR_DEFAULT_MTKAIODPARAM_H_

#include <stdint.h>

#ifndef AITRACKINGOD_VERSION
#define AITRACKINGOD_VERSION 22301001
#endif
#ifndef GROUPAITRACKING_HEADER
#define GROUPAITRACKING_HEADER 12348765
#endif

struct pipeline_aitrackingod_Param {
    uint32_t header                       = 12348765;
    uint32_t size                         = 320;
    uint32_t version                      = 22301001;
    uint32_t minimumVersion               = 0;
    uint32_t reservedHeader00[4]          = {0, 0, 0, 0};
    uint16_t u2APUPowerBoost              = 50;
    uint16_t u2APUPowerDeadline           = 200;
    uint16_t u2APUPowerAbortTime          = 0;
    uint16_t u2ReservedMDLA00             = 0;
    uint16_t u2ReservedMDLA01             = 0;
    uint16_t u2ReservedMDLA02             = 0;
    uint16_t u2ReservedMDLA03             = 0;
    uint16_t u2ReservedMDLA04             = 0;
    float    fDetectThreshold             = 0.5;
    float    fNMSThreshold                = 0.45;
    uint16_t u2DetectionMode              = 0;
    uint16_t u2NumberOfResults            = 20;
    uint32_t u4ReservedAlgo[16]
        = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    float    fCategoryThresholdPerson     = 1.0;
    float    fCategoryThresholdVehicle    = 1.0;
    float    fCategoryThresholdOutdoor    = 0.0;
    float    fCategoryThresholdAnimal     = 1.0;
    float    fCategoryThresholdAccessory  = 0.5;
    float    fCategoryThresholdSports     = 1.0;
    float    fCategoryThresholdKitchen    = 1.0;
    float    fCategoryThresholdFood       = 1.0;
    float    fCategoryThresholdFurniture  = 0.0;
    float    fCategoryThresholdElectronic = 0.5;
    float    fCategoryThresholdAppliance  = 0.0;
    float    fCategoryThresholdIndoor     = 1.0;
    float    fReservedCategory[16]
        = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
           0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    float    fObjectThresholdCat          = 1.0;
    float    fObjectThresholdDog          = 1.0;
    float    fReservedObject[15]
        = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
           0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    float    fNoiseRatio                  = 0.03;
    uint16_t u2UniformAreaColor[3]        = {0, 0, 0};
    uint16_t u2UniformAreaGrad[3]         = {16, 400, 0};
};  // pipeline_aitrackingod_Param
static_assert(sizeof(pipeline_aitrackingod_Param) == 320,
    "struct pipeline_aitrackingod_Param size should be 320 bytes");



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

#endif  // AAA_COMMON_AITRACKING_MGR_PARAMETERS_MGR_DEFAULT_MTKAIODPARAM_H_
