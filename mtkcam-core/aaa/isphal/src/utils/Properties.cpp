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

// public headers
#include <mtkcam-interfaces/utils/debug/Properties.h>  // property_get
#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY

// private headers
#define LOG_TAG "halisp-Properties"
#include <isphalimp/utils/Log.h>
#include <isphalimp/utils/Properties.h>

#include <errno.h>  // EINVAL
#include <ctype.h>
#include <cstdint>  // int32_t
#include <cstring>  // strlen
#include <string>
#include <algorithm>  // std::min

#define PROPERTY_VALUE_MAX (128)

namespace mtk {
namespace isphal {

static int isInt(const char* s) {
  bool isInt = true;
  int slen;
  slen = strlen(s);
  for (int i = 0; i < slen; i++) {
    if (!isdigit(s[i])) {
      isInt = false;
      break;
    }
  }

  return 1;
}


static bool g_prop_enable = 0;

int32_t CHECK_PROP_EN() {
    constexpr size_t MAX_VAL_LENGTH = static_cast<size_t>(
            PROPERTY_VALUE_MAX);

    int32_t default_value = 0;
    char key[MAX_VAL_LENGTH] = "vendor.debug.aaa.perframe_prop.enable";
    char sValue[MAX_VAL_LENGTH] = {'\0'};

    if (!NSCam::Utils::Properties::property_get(key, sValue, NULL))
      return default_value;

    if (!isInt(sValue))
    return default_value;

    int32_t retVal = 0;
    retVal = atoi(sValue);

    if (retVal == 0 || retVal == 1)
        g_prop_enable = retVal;

    return retVal;
}

/*
 * GET_PROP:
 *   Get property with checking vendor.debug.aaa.perframe_prop.enable
*/

int32_t GET_PROP(const char *key, int32_t default_value) {
  /* verify arguments */
  if (!key || !g_prop_enable) {
    return default_value;
  } else  {
    constexpr size_t MAX_VAL_LENGTH = static_cast<size_t>(
          PROPERTY_VALUE_MAX);
    char sValue[MAX_VAL_LENGTH] = {'\0'};

    if (!NSCam::Utils::Properties::property_get(key, sValue, NULL))
      return default_value;

    if (!isInt(sValue))
      return default_value;

    int32_t retVal = 0;
    retVal = atoi(sValue);

    return retVal;
  }
}

/*
 * FORCE_GET_PROP:
 *   Get property without checking vendor.debug.aaa.perframe_prop.enable
*/

int32_t FORCE_GET_PROP(const char *key, int32_t default_value) {
  /* verify arguments */
  if (!key) {
    return default_value;
  } else {
    constexpr size_t MAX_VAL_LENGTH = static_cast<size_t>(
            PROPERTY_VALUE_MAX);

    char sValue[MAX_VAL_LENGTH] = {'\0'};

    if (!NSCam::Utils::Properties::property_get(key, sValue, NULL))
      return default_value;

    if (!isInt(sValue))
      return default_value;

    int32_t retVal = 0;
    retVal = atoi(sValue);

    return retVal;
  }
}

/*
 * FORCE_GET_PROP_STRING:
 *   Get string property without checking vendor.debug.aaa.perframe_prop.enable
*/

std::string FORCE_GET_PROP_STRING(const char *key) {
  std::string result = "";
  /* verify arguments */
  if (key) {
    constexpr size_t MAX_VAL_LENGTH =
      static_cast<size_t>(PROPERTY_VALUE_MAX);

    char sValue[MAX_VAL_LENGTH] = {'\0'};

    if (NSCam::Utils::Properties::property_get(key, sValue, NULL)) {
      result = sValue;
    }
  }
  return result;
}

};  // namespace isphal
};  // namespace mtk

