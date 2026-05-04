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

#define LOG_TAG "imgstream-Aee"

#include "ImgS-Aee.h"

#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <future>
#include <string>
#include <thread>
#include <utility>

#include "mtkcam-interfaces/utils/std/Aee.h"

#include "ImgS-Compiler.h"
#include "ImgS-Logs.h"
#include "ImgS-MyLogs.h"

namespace NSCam {
namespace NSImgStream {


/******************************************************************************
 *
 ******************************************************************************/
void imgstream_aee_trigger_exception(
        const char* module,
        const char* format,
        ...) {
  char buffer[512];  // max length.
  va_list args;
  va_start(args, format);
  int n = ::vsnprintf(buffer, sizeof(buffer), format, args);
  if (cc_unlikely(n < 0)) {
    buffer[0] = '\0';
  }
  va_end(args);
  buffer[sizeof(buffer) - 1] = '\0';

  MY_LOGI("+ %s", buffer);
  NSCam::Utils::Aee::triggerTracePause();  // ref. to change 2561181
  NSCam::Utils::Aee::triggerAeeException(module, NULL, buffer);
  MY_LOGI("- %s", buffer);
}

/******************************************************************************
 *
 ******************************************************************************/
void imgstream_aee_trigger_warning(
        const char* module,
        const char* format,
        ...) {
  char buffer[512];  // max length.
  va_list args;
  va_start(args, format);
  int n = ::vsnprintf(buffer, sizeof(buffer), format, args);
  if (cc_unlikely(n < 0)) {
    buffer[0] = '\0';
  }
  va_end(args);
  buffer[sizeof(buffer) - 1] = '\0';

  MY_LOGI("+ %s", buffer);
  NSCam::Utils::Aee::triggerTracePause();  // ref. to change 2561181
  NSCam::Utils::Aee::triggerAeeWarning(module, NULL, buffer);
  MY_LOGI("- %s", buffer);
}


};  // namespace NSImgStream
};  // namespace NSCam
