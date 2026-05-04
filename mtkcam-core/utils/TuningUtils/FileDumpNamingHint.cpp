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

#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>
#include <mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <string.h>

namespace NSCam {
namespace TuningUtils {

FILE_DUMP_NAMING_HINT::FILE_DUMP_NAMING_HINT() {
  ImgWidth = 0;
  ImgHeight = 0;
  BufWidth = 0;
  BufHeight = 0;
  BufStride = 0;
  ImgFormat = -1;
  IspProfile = -1;
  SensorFormatOrder = -1;
  SensorType = -1;
  SensorOpenId = -1;
  SensorDev = -1;
  UniqueKey = -1;
  FrameNo = -1;
  RequestNo = -1;
  EvValue = -1;
  memset(additStr, '\0', 32);
  memset(StrAeExpLevel, '\0', 32);
}

static void calBufDimen(const mcam::IImageBuffer* buffer, int& outW, int& outH) {
  MUINT32 strideB, pbpp, ibpp;
  MINT format = buffer->getImgFormat();
  strideB = buffer->getBufStridesInBytes(0);
  pbpp = buffer->getPlaneBitsPerPixel(0);
  ibpp = buffer->getImgBitsPerPixel();
  pbpp = pbpp ? pbpp : 8;
  ibpp = ibpp ? ibpp : 8;
  outW = strideB * 8 / pbpp;
  outW = outW ? outW : 1;
  outH = buffer->getBufScanlines(0);
}

bool extract(FILE_DUMP_NAMING_HINT* pHint, const IMetadata* pMetadata) {
  bool ret = true;
  int t;

  if (pMetadata == NULL) {
    return false;
  }

  ret &= IMetadata::getEntry<int>(pMetadata, MTK_PIPELINE_UNIQUE_KEY,
                                  pHint->UniqueKey);
  ret &= IMetadata::getEntry<int>(pMetadata, MTK_PIPELINE_FRAME_NUMBER,
                                  pHint->FrameNo);
  ret &= IMetadata::getEntry<int>(pMetadata, MTK_PIPELINE_REQUEST_NUMBER,
                                  pHint->RequestNo);
  ret &= IMetadata::getEntry<int>(pMetadata, MTK_PIPELINE_EV_VALUE,
                                  pHint->EvValue);

  // parse MStreamHDR mode
  MINT32 i4MStreamHDRMode = 0;
  MINT32 i4AEExpLevel = MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NONE;
  IMetadata::getEntry<int>(pMetadata, MTK_HDR_FEATURE_HDR_HAL_MODE,
                           i4MStreamHDRMode);
  IMetadata::getEntry<int>(pMetadata, MTK_3A_FEATURE_AE_EXPOSURE_LEVEL,
                           i4AEExpLevel);

  if (i4MStreamHDRMode >= MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE &&
      i4MStreamHDRMode <=
          MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW) {
    int err = 0;
    switch (i4AEExpLevel) {
      case MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_SHORT: {
        err = snprintf(pHint->StrAeExpLevel,
            sizeof(pHint->StrAeExpLevel), "ShtExp");
      } break;
      case MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NORMAL: {
        err = snprintf(pHint->StrAeExpLevel,
            sizeof(pHint->StrAeExpLevel), "NorExp");
      } break;
      case MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_LONG: {
        err = snprintf(pHint->StrAeExpLevel,
            sizeof(pHint->StrAeExpLevel), "LongExp");
      } break;
      default:
        break;
    }
    if (err < 0) {
      return false;
    }
  }

  return true;
}

bool extract(FILE_DUMP_NAMING_HINT* pHint, const mcam::IImageBuffer* pImgBuf) {
  pHint->ImgWidth = pImgBuf->getImgSize().w;
  pHint->ImgHeight = pImgBuf->getImgSize().h;
  pHint->ImgFormat = pImgBuf->getImgFormat();
  calBufDimen(pImgBuf, pHint->BufWidth, pHint->BufHeight);
  pHint->BufStride = pImgBuf->getBufStridesInBytes(0);
  return true;
}

bool extract_by_SensorDev(FILE_DUMP_NAMING_HINT* pHint, int sensorDev) {
  MUINT sensorFormatOrder = SENSOR_FORMAT_ORDER_NONE;
  pHint->SensorDev = sensorDev;
  IHalSensorList* const pIHalSensorList = IHalSensorList::get();
  if (pIHalSensorList) {
    NSCam::SensorStaticInfo sensorStaticInfo;
    memset(&sensorStaticInfo, 0, sizeof(NSCam::SensorStaticInfo));
    pIHalSensorList->querySensorStaticInfo((MUINT)sensorDev, &sensorStaticInfo);
    pHint->SensorFormatOrder = sensorStaticInfo.sensorFormatOrder;
    return true;
  } else {
    pHint->SensorFormatOrder = -1;
  }
  return false;
}

bool extract_by_SensorOpenId(FILE_DUMP_NAMING_HINT* pHint, int openId) {
  pHint->SensorOpenId = openId;
  MUINT sensorDev = 0;
  IHalSensorList* const pIHalSensorList = IHalSensorList::get();
  if (pIHalSensorList) {
    sensorDev = (MUINT32)pIHalSensorList->querySensorDevIdx(openId);
    pHint->SensorDev = sensorDev;
    NSCam::SensorStaticInfo sensorStaticInfo;
    memset(&sensorStaticInfo, 0, sizeof(NSCam::SensorStaticInfo));
    pIHalSensorList->querySensorStaticInfo(sensorDev, &sensorStaticInfo);
    pHint->SensorFormatOrder = sensorStaticInfo.sensorFormatOrder;
    return true;
  } else {
    pHint->SensorFormatOrder = -1;
  }
  return false;
}

}  // namespace TuningUtils
}  // namespace NSCam
