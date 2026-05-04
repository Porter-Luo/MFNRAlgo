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

void genFileName_YUV(char* pFilename,
                     int nFilename,
                     const FILE_DUMP_NAMING_HINT* pHint,
                     YUV_PORT type,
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

  if (pHint->SensorDev >= 0) {
    t = snprintf(ptr, nFilename, "-%s", SENSOR_DEV_TO_STRING(pHint->SensorDev));
    if (t >= 0 && t < nFilename) {
      ptr += t;
      nFilename -= t;
    }
  }

  if (type != YUV_PORT_NULL) {
    if (type == YUV_PORT_IMG2O) {
      t = snprintf(ptr, nFilename, "-img2o");
    } else if (type == YUV_PORT_IMG3O) {
      t = snprintf(ptr, nFilename, "-img3o");
    } else if (type == YUV_PORT_WROTO) {
      t = snprintf(ptr, nFilename, "-wroto");
    } else if (type == YUV_PORT_WDMAO) {
      t = snprintf(ptr, nFilename, "-wdmao");
    } else if (type == YUV_PORT_TIMGO) {
      t = snprintf(ptr, nFilename, "-timgo");
    } else if (type == YUV_PORT_DP0) {
      t = snprintf(ptr, nFilename, "-dp0");
    } else if (type == YUV_PORT_DP1) {
      t = snprintf(ptr, nFilename, "-dp1");
    } else if (type == YUV_PORT_CRZO1) {
      t = snprintf(ptr, nFilename, "-crzor1");
    } else if (type == YUV_PORT_VNRO) {
      t = snprintf(ptr, nFilename, "-vnro");
    } else if (type == YUV_PORT_IMGI) {
      t = snprintf(ptr, nFilename, "-imgi");
    } else if (type == YUV_PORT_YUVO) {
      t = snprintf(ptr, nFilename, "-yuvo");
    } else if (type == YUV_PORT_YUV2O) {
      t = snprintf(ptr, nFilename, "-yuv2o");
    } else if (type == YUV_PORT_YUV3O) {
      t = snprintf(ptr, nFilename, "-yuv3o");
    } else if (type == YUV_PORT_YUV4O) {
      t = snprintf(ptr, nFilename, "-yuv4o");
    } else if (type == YUV_PORT_RECDSI) {
      t = snprintf(ptr, nFilename, "-recsdi");
    } else {
      t = snprintf(ptr, nFilename, "-undef");
    }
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

  t = snprintf(ptr, nFilename, "-PW%d-PH%d-BW%d", pHint->BufWidth,
               pHint->BufHeight, pHint->BufStride);
  if (t >= 0 && t < nFilename) {
    ptr += t;
    nFilename -= t;
  }

  t = snprintf(ptr, nFilename, "__%dx%d_%s_s0", pHint->ImgWidth,
               pHint->ImgHeight, IMAGE_FORMAT_TO_BITS(pHint->ImgFormat));
  if (t >= 0 && t < nFilename) {
    ptr += t;
    nFilename -= t;
  }

  t = snprintf(ptr, nFilename, ".%s",
               IMAGE_FORMAT_TO_FILE_EXT(pHint->ImgFormat));
  if (t >= 0 && t < nFilename) {
    ptr += t;
    nFilename -= t;
  }
}

}  // namespace TuningUtils
}  // namespace NSCam
