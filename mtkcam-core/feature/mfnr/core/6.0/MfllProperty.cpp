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
#define LOG_TAG "MfllCore/Prop"

#include <mtkcam-core/feature/mfnr/MfllLog.h>
#include <mtkcam-core/feature/mfnr/MfllProperty.h>
#include "MfllCore.h"

// NSCam::Utils::Properties::property_get_int32
#include <mtkcam-interfaces/utils/debug/Properties.h>

#include <stdlib.h>  // atoi
#include <string>    // std::string, std::stoi
#include <vector>

#ifndef PROPERTY_VALUE_MAX
#define PROPERTY_VALUE_MAX 32
#endif

#ifndef PROPERTY_STRING_MAX
#define PROPERTY_STRING_MAX 256
#endif

namespace mfll_property {
static int _dbgLevel =
    mfll::MfllProperty::readProperty(mfll::Property_LogLevel);
#ifdef MFLL_OMCMFB_P2_DIRECT_LINK
static int _mfbP2DL =
    mfll::MfllProperty::readProperty(mfll::Property_MfbP2DirectLink,
                                     MFLL_OMCMFB_P2_DIRECT_LINK);
#else
static int _mfbP2DL =
    mfll::MfllProperty::readProperty(mfll::Property_MfbP2DirectLink, 0);
#endif
}  // namespace mfll_property

using std::string;
using std::vector;

namespace mfll {

MfllProperty::MfllProperty(void) {
  for (size_t i = 0; i < (size_t)Property_Size; i++) {
    int v = readProperty((Property_t)i);
    m_propValue[i] = v;

    /* If dump all is set ... */
    if (Property_DumpAll == i && v == MFLL_PROPERTY_ON) {
      for (int j = static_cast<int>(Property_DumpRaw);
           j < static_cast<int>(Property_Size); j++) {
        setProperty((Property_t)j, MFLL_PROPERTY_ON);
      }
      break;
    }
  }
}

MfllProperty::~MfllProperty(void) {}

int MfllProperty::readProperty(const Property_t& t) {
  return readProperty(t, -1);
}

int MfllProperty::readProperty(const Property_t& t, int defaultVal) {
  return NSCam::Utils::Properties::property_get_int32(PropertyString[(size_t)t],
                                                      defaultVal);
}

int MfllProperty::isForceMfll(void) {
  return readProperty(Property_ForceMfll);
}

int MfllProperty::getFullSizeMc(void) {
  return readProperty(Property_FullSizeMc);
}

int MfllProperty::getCaptureNum(void) {
  return readProperty(Property_CaptureNum);
}

int MfllProperty::getBlendNum(void) {
  return readProperty(Property_BlendNum);
}

int MfllProperty::getDropNum(void) {
  return readProperty(Property_DropNum);
}

int MfllProperty::getExposure(void) {
  return readProperty(Property_Exposure);
}

int MfllProperty::getIso(void) {
  return readProperty(Property_Iso);
}

int MfllProperty::getBss(void) {
  int r = readProperty(Property_Bss);
  if (r == -1)
    r = 1;
  return r;
}

bool MfllProperty::getForceBssOrder(vector<int>& bssOrder) {
  char str[PROPERTY_STRING_MAX];
  NSCam::Utils::Properties::property_get(
      PropertyString[(size_t)Property_ForceBssOrder], str, "-1");
  if (0 == strcmp(str, "-1")) {
    return false;
  } else {
    size_t framesCount = bssOrder.size();
    for (size_t i = 0; i < framesCount; i++) {
      mfllLogD("%s: original bss order[%zu]=%d", __FUNCTION__, i, bssOrder[i]);
    }
    // force bss order
    string bssStr(str);

    uint32_t forcedBssOrderByHex = std::stoi(bssStr, 0, 16);
    mfllLogD("%s: forced bss order by hex:0x%X", __FUNCTION__,
             forcedBssOrderByHex);

#define BSS_ORDER_MAX_FRAMES_COUNT 8
    /*
     * BSS order for top 8 frames (MSB -> LSB)
     *
     *  |     4       |     4       | ... |     4       |
     *  | bssOrder[0] | bssOrder[1] | ... | bssOrder[7] |
     */

    size_t forcedOrderFramesCount = 0;
    vector<int> forcedBssOrder;
    forcedBssOrder.resize(BSS_ORDER_MAX_FRAMES_COUNT);
    for (int i = (BSS_ORDER_MAX_FRAMES_COUNT - 1); i >= 0; i--) {
      int indexNum = forcedBssOrderByHex & 0xf;
      forcedBssOrder[i] = indexNum;
      mfllLogD("%s: forcedBssOrder[%d]:%X", __FUNCTION__, i, indexNum);

      if (indexNum != 0xf) {
        forcedOrderFramesCount++;
      }

      forcedBssOrderByHex = forcedBssOrderByHex >> 4;
    }

    if (forcedOrderFramesCount != framesCount) {
      mfllLogW(
          "%s: forcedOrderFramesCount(%zu) is not equal to original frames "
          "count(%zu)",
          __FUNCTION__, forcedOrderFramesCount, framesCount);
    }

    // check if forced bss order is valid or not.
    for (size_t i = 0; i < framesCount; i++) {
      if (forcedBssOrder[i] >= framesCount) {
        mfllLogE("%s: forcedBssOrder(%d) is out of original frames count(%zu)",
                 __FUNCTION__, forcedBssOrder[i], framesCount);
        return false;
      }
    }

    for (size_t i = 0; i < framesCount; i++) {
      bssOrder[i] = forcedBssOrder[i];
      mfllLogD("%s: forced bss order[%zu]=%d", __FUNCTION__, i, bssOrder[i]);
    }

    return true;
  }
}

int MfllProperty::getForceGmvZero(void) {
  return readProperty(Property_ForceGmvZero);
}

bool MfllProperty::getForceGmv(
    MfllMotionVector_t (&globalMv)[MFLL_MAX_FRAMES]) {
  char str[PROPERTY_STRING_MAX];
  NSCam::Utils::Properties::property_get(
      PropertyString[(size_t)Property_ForceGmv], str, "-1");
  if (0 == strcmp(str, "-1")) {
    return false;
  } else {
    // Rest force setting to default
    for (int i = 0; i < MFLL_MAX_FRAMES; i++) {
      mfllLogD("%s: original GMV[%d] (x,y) = (%d,%d)", __FUNCTION__, i,
               globalMv[i].x, globalMv[i].y);
      globalMv[i].x = 0;
      globalMv[i].y = 0;
    }
    // Apply GMV force setting
    int setting_count = 0;
    unsigned int frame_count = 0;

    char* delim = " ),(;";
    char* rest_of_str = NULL;
    char* pch;
    mfllLogD("%s: Force GMV setting: \"%s\"", __FUNCTION__, str);
    pch = strtok_r(str, delim, &rest_of_str);
    while (pch != NULL) {
      setting_count++;
      int value = atoi(pch);
      if (setting_count % 2 != 0) {
        mfllLogD("%s: GMV[%u].x=%d", __FUNCTION__, frame_count, value);
        globalMv[frame_count].x = value;
      } else {
        mfllLogD("%s: GMV[%u].y=%d", __FUNCTION__, frame_count, value);
        globalMv[frame_count].y = value;

        frame_count++;
        if (frame_count >= MFLL_MAX_FRAMES) {
          mfllLogW("%s: out of globalMv's MFLL_MAX_FRAMES:%u", __FUNCTION__,
                   frame_count);
          break;
        }
      }
      pch = strtok_r(rest_of_str, delim, &rest_of_str);
    }

    return true;
  }
}

int MfllProperty::getForceMmdvfsOff(void) {
  return readProperty(Property_ForceMmdvfsOff);
}

int MfllProperty::getDebugLevel(void) {
  return mfll_property::_dbgLevel;
}

int MfllProperty::getMfbP2DirectLink(void) {
  return 1;
}

bool MfllProperty::isDump(void) {
  std::unique_lock<std::mutex> _l(m_mutex);
  bool is_dump = false;
  for (int i = static_cast<int>(Property_DumpRaw);
       i < static_cast<int>(Property_Size); i++) {
    if (m_propValue[i] == MFLL_PROPERTY_ON) {
      is_dump = true;
      break;
    }
  }
  return is_dump;
}

bool MfllProperty::isFeed(void) {
  std::unique_lock<std::mutex> _l(m_mutex);
  bool is_feed = false;
  for (int i = static_cast<int>(Property_FeedBfbld);
       i < static_cast<int>(Property_DumpAll); i++) {
    if (m_propValue[i] == MFLL_PROPERTY_ON) {
      is_feed = true;
      break;
    }
  }
  return is_feed;
}

int MfllProperty::getProperty(const Property_t& t) {
  std::unique_lock<std::mutex> _l(m_mutex);
  return m_propValue[(size_t)t];
}

void MfllProperty::setProperty(const Property_t& t, const int& v) {
  std::unique_lock<std::mutex> _l(m_mutex);
  char value[PROPERTY_VALUE_MAX] = {'\0'};
  int n = snprintf(value, PROPERTY_VALUE_MAX, "%d", v);
  if (n < 0)
    mfllLogE("%s:snprintf(%d) failed!!", __FUNCTION__, n);
  NSCam::Utils::Properties::property_set(PropertyString[(size_t)t], value);
  m_propValue[(size_t)t] = v;
}
}  // namespace mfll
