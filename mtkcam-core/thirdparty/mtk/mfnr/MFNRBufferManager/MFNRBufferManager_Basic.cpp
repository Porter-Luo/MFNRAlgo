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
 * MediaTek Inc. (C) 2018. All rights reserved.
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
#define LOG_TAG "MFNRBufferManager_Basic"
static const char* __CALLERNAME__ = LOG_TAG;

#include <MFNRBufferManager/MFNRBufferManager_Basic.h>

#include <mtkcam-interfaces/utils/std/Time.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <stdlib.h>

#include <memory>
#include <string>
#include <utility>

using NSCam::MSize;
using NSCam::plugin::MFNRBufferManager_Basic;
using std::string;
/******************************************************************************
 *
 ******************************************************************************/
CAM_ULOG_DECLARE_MODULE_ID(MOD_LIB_MFNR);
#define MY_LOGV(fmt, arg...) \
  CAM_ULOGMV("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) \
  CAM_ULOGMD("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) \
  CAM_ULOGMI("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGD3(...)       \
  do {                      \
    if (m_dbgLevel >= 3)     \
      MY_LOGD(__VA_ARGS__); \
  } while (0)

#define __DEBUG  // enable debug

#ifdef __DEBUG
#include <mtkcam-interfaces/utils/std/Trace.h>
#define FUNCTION_TRACE() CAM_ULOGM_FUNCLIFE()
#define FUNCTION_TRACE_NAME(name) CAM_ULOGM_TAGLIFE(name)
#define FUNCTION_TRACE_BEGIN(name) CAM_ULOGM_TAG_BEGIN(name)
#define FUNCTION_TRACE_END() CAM_ULOGM_TAG_END()
#define FUNCTION_TRACE_ASYNC_BEGIN(name, cookie) \
  CAM_TRACE_ASYNC_BEGIN(name, cookie)
#define FUNCTION_TRACE_ASYNC_END(name, cookie) CAM_TRACE_ASYNC_END(name, cookie)
#else
#define FUNCTION_TRACE()
#define FUNCTION_TRACE_NAME(name)
#define FUNCTION_TRACE_BEGIN(name)
#define FUNCTION_TRACE_END()
#define FUNCTION_TRACE_ASYNC_BEGIN(name, cookie)
#define FUNCTION_TRACE_ASYNC_END(name, cookie)
#endif

#ifdef __DEBUG
#define FUNCTION_SCOPE                                                       \
  auto __scope_logger__ = [](char const* f) -> std::shared_ptr<const char> { \
    CAM_ULOGMD("(%d)[%s] + ", ::gettid(), f);                                \
    return std::shared_ptr<const char>(                                      \
        f, [](char const* p) { CAM_ULOGMD("(%d)[%s] -", ::gettid(), p); });  \
  }(__FUNCTION__)
#else
#define FUNCTION_SCOPE
#endif

MFNRBufferManager_Basic::MFNRBufferManager_Basic() {
  FUNCTION_SCOPE;
  m_dbgLevel = mfll::MfllProperty::getDebugLevel();
}

MFNRBufferManager_Basic::~MFNRBufferManager_Basic() {
  FUNCTION_SCOPE;
}



string MFNRBufferManager_Basic::BUFFER_NAME(const char* name, int i) {
  char index = ('0' + i);
  string s(name);
  s = s + index;
  MY_LOGD("buffer name:%s, index:%c", s.c_str(), index);
  return s;
}

string
MFNRBufferManager_Basic::PYRAMID_NAME(const char* name, int i, int sc) {
  char index = ('0' + i);
  char scale = ('0' + sc);
  string s(name);
  s = s + index + string(".") + scale;
  MY_LOGD("buffer name:%s, index:%c, scale:%c", s.c_str(), index, scale);
  return s;
}
