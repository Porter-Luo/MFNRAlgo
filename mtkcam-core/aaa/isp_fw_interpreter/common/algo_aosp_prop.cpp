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

#include <algo_aosp_prop.h>

#include <stdlib.h>  // atoi
#include <ctype.h>   // isdigit
#include <cstdint>   // int32_t
#include <cstring>   // strlen

#include "mtkcam-interfaces/utils/debug/Properties.h"  // property_get

#define PROPERTY_VALUE_MAX (128)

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

/*
 * GET_PROP_AOSP:
 *   Get property for algo aosp decoupling
*/
int32_t GET_PROP_AOSP(const char *key, char* default_value) {
    constexpr size_t MAX_VAL_LENGTH = static_cast<size_t>(
            PROPERTY_VALUE_MAX);

    char sValue[MAX_VAL_LENGTH] = {'\0'};
    int32_t retVal = 0;

    /* verify arguments */
    if (!key)
      return atoi(default_value);

    if (!NSCam::Utils::Properties::property_get(key, sValue, default_value))
      return atoi(default_value);

    if (!isInt(sValue))
      return atoi(default_value);

    retVal = atoi(sValue);

    return retVal;
}

/*
 * SET_PROP_AOSP:
 *   Set property for algo aosp decoupling
*/
int32_t SET_PROP_AOSP(const char *key, const char* default_value) {
    return NSCam::Utils::Properties::property_set(key, default_value);
}

