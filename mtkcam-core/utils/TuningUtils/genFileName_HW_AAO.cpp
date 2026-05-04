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

#include <mtkcam-interfaces/utils/TuningUtils/CommonRule.h>
#include <mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h>

namespace NSCam {
namespace TuningUtils {

void genFileName_HW_AAO(char* pFilename,
                        int nFilename,
                        const FILE_DUMP_NAMING_HINT* pHint,
                        const char* pUserString) {
  if (pUserString == NULL)
    pUserString = "";
  int t;
  char* ptr = pFilename;
  if (NSCam::Utils::Properties::property_get_int32(
          "vendor.debug.enable.normalAEB", 0))
    t = MakePrefix(ptr, nFilename, pHint->UniqueKey, pHint->FrameNo,
                   pHint->RequestNo, pHint->EvValue);
  else
    t = MakePrefix(ptr, nFilename, pHint->UniqueKey, pHint->FrameNo,
                   pHint->RequestNo);
  ptr += t;
  nFilename -= t;

  t = snprintf(ptr, nFilename, "-%s", SENSOR_DEV_TO_STRING(pHint->SensorDev));
  if (t >= 0 && t < nFilename) {
    ptr += t;
    nFilename -= t;
  }

  if (*(pHint->additStr) != '\0') {
    t = snprintf(ptr, nFilename, "-%s", pHint->additStr);
    if (t >= 0 && t < nFilename) {
      ptr += t;
      nFilename -= t;
    }
  }

  if (*(pHint->additStr) != '\0') {
    t = snprintf(ptr, nFilename, "-%s", pHint->additStr);
    if (t >= 0 && t < nFilename) {
      ptr += t;
      nFilename -= t;
    }
  }

  if (*pUserString != '\0') {
    t = snprintf(ptr, nFilename, "-%s", pUserString);
    if (t >= 0 && t < nFilename) {
      ptr += t;
      nFilename -= t;
    }
  }

  t = snprintf(ptr, nFilename, ".hw_aao");
  if (t >= 0 && t < nFilename) {
    ptr += t;
    nFilename -= t;
  }
}

void genFileName_HW_AAHO(char* pFilename,
                         int nFilename,
                         const FILE_DUMP_NAMING_HINT* pHint,
                         const char* pUserString) {
  if (pUserString == NULL)
    pUserString = "";
  int t;
  char* ptr = pFilename;
  if (NSCam::Utils::Properties::property_get_int32(
          "vendor.debug.enable.normalAEB", 0))
    t = MakePrefix(ptr, nFilename, pHint->UniqueKey, pHint->FrameNo,
                   pHint->RequestNo, pHint->EvValue);
  else
    t = MakePrefix(ptr, nFilename, pHint->UniqueKey, pHint->FrameNo,
                   pHint->RequestNo);
  ptr += t;
  nFilename -= t;

  t = snprintf(ptr, nFilename, "-%s", SENSOR_DEV_TO_STRING(pHint->SensorDev));
  if (t >= 0 && t < nFilename) {
    ptr += t;
    nFilename -= t;
  }

  if (*(pHint->additStr) != '\0') {
    t = snprintf(ptr, nFilename, "-%s", pHint->additStr);
    if (t >= 0 && t < nFilename) {
      ptr += t;
      nFilename -= t;
    }
  }

  if (*pUserString != '\0') {
    t = snprintf(ptr, nFilename, "-%s", pUserString);
    if (t >= 0 && t < nFilename) {
      ptr += t;
      nFilename -= t;
    }
  }

  t = snprintf(ptr, nFilename, ".hw_aaho");
  if (t >= 0 && t < nFilename) {
    ptr += t;
    nFilename -= t;
  }
}

}  // namespace TuningUtils
}  // namespace NSCam
