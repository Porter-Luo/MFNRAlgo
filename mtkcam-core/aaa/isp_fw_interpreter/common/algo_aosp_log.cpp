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

#ifndef LOG_TAG
#define LOG_TAG "algo_log"
#endif

#include <algo_aosp_log.h>
CAM_ULOG_DECLARE_MODULE_ID(MOD_HALISP_BASIC);

int algo_log_print(int cond, const char* log_tag, const char* format, ...) {
  int err = 0;
  if (cond) {
    va_list args;
    va_start(args, format);
    ALGO_LOGD(log_tag, format, args);
    va_end(args);
  }
  return err;
}

int algo_logi_print(int cond, const char* log_tag, const char* format, ...) {
  int err = 0;
  if (cond) {
    va_list args;
    va_start(args, format);
    ALGO_LOGI(log_tag, format, args);
    va_end(args);
  }
  return err;
}

int ltm_log_print(const char* format, ...) {
  int err = 0;
  va_list args;
  va_start(args, format);
  ALGO_LOGD("ltm_algo", format, args);
  va_end(args);
  return err;
}

int ltm_logi_print(const char* format, ...) {
  int err = 0;
  va_list args;
  va_start(args, format);
  ALGO_LOGI("ltm_algo", format, args);
  va_end(args);
  return err;
}

int hlr_log_print(int cond, const char* format, ...) {
  int err = 0;
  if (cond) {
    va_list args;
    va_start(args, format);
    ALGO_LOGD("hlr_algo", format, args);
    va_end(args);
  }
  return err;
}

int hlr_logi_print(int cond, const char* format, ...) {
  int err = 0;
  if (cond) {
    va_list args;
    va_start(args, format);
    ALGO_LOGI("hlr_algo", format, args);
    va_end(args);
  }
  return err;
}

