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

#ifndef AAA_COMMON_AITRACKING_MGR_AI_TRACKINGAF_LOG_H_
#define AAA_COMMON_AITRACKING_MGR_AI_TRACKINGAF_LOG_H_

#ifndef LOG_TAG
#error Please define LOG_TAG before including this header
#endif

#if ENABLE_ULOG
#include "mtkcam-interfaces/utils/std/ULog.h"
#define CAM_ULOG_MOD \
  NSCam::Utils::ULog::ModuleIdEnum::MOD_P2_STREAMING_TRACKING_RESULT
#define LOGD(...)  \
  do { CAM_ULOGD(CAM_ULOG_MOD, ##__VA_ARGS__); }while(0)
#define LOGE(...)  \
  do { CAM_ULOGE(CAM_ULOG_MOD, ##__VA_ARGS__); }while(0)
#define LOGW(...)  \
  do { CAM_ULOGW(CAM_ULOG_MOD, ##__VA_ARGS__); }while(0)
#define LOGD_IF(cond, ...) \
  do { \
    if ( (cond) ) { \
      CAM_ULOGD(CAM_ULOG_MOD, __VA_ARGS__); } \
    }while(0)
#define LOGE_IF(cond, ...) \
  do { \
    if ( (cond) ) { \
      CAM_ULOGE(CAM_ULOG_MOD, __VA_ARGS__); } \
    }while(0)
#define LOGW_IF(cond, ...) \
  do { \
    if ( (cond) ) { \
      CAM_ULOGW(CAM_ULOG_MOD, __VA_ARGS__); } \
    }while(0)

#else  // ENABLE_ULOG
#include <android/log.h>
#define LOGD(...)  \
  do { __android_log_print(ANDROID_LOG_DEBUG, LOG_TAG, ##__VA_ARGS__); }while(0)
#define LOGE(...)  \
  do { __android_log_print(ANDROID_LOG_ERROR, LOG_TAG, ##__VA_ARGS__); }while(0)
#define LOGW(...)  \
  do { __android_log_print(ANDROID_LOG_WARN, LOG_TAG, ##__VA_ARGS__); }while(0)
#define LOGD_IF(cond, ...) \
  do { \
    if ( (cond) ) { \
      __android_log_print(ANDROID_LOG_DEBUG, LOG_TAG, __VA_ARGS__); } \
    }while(0)
#define LOGE_IF(cond, ...) \
  do { \
    if ( (cond) ) { \
      __android_log_print(ANDROID_LOG_ERROR, LOG_TAG, __VA_ARGS__); } \
    }while(0)
#define LOGW_IF(cond, ...) \
  do { \
    if ( (cond) ) { \
      __android_log_print(ANDROID_LOG_WARN, LOG_TAG, __VA_ARGS__); } \
    }while(0)
#endif  // ENABLE_ULOG

#endif  // AAA_COMMON_AITRACKING_MGR_AI_TRACKINGAF_LOG_H_
