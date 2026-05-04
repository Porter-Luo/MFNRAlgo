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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#define LOG_TAG "CaptureNddProvider"

#include <string>
#include <algorithm>

#include "mtkcam-core/feature/featurePipe/CaptureNddProvider.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/odt/IOnDeviceTuning.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"

#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)

#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGF_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGF(__VA_ARGS__);   \
    }                         \
  } while (0)

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_UTILS);

using NSCam::TuningUtils::eCategory;
using NSCam::TuningUtils::eModule;
using NSCam::TuningUtils::eSensorId;
using NSCam::TuningUtils::eSensorExp;
using NSCam::TuningUtils::INdd;
using NSCam::TuningUtils::NddData;

namespace {  // anonymous namespace for MACRO function
  inline MUINT32 getLogLevel() {
    return ::NSCam::Utils::Properties::property_get_int32(
                "vendor.debug.camera.capture.log", 0);
  }
}  // anonymous namespace

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSCapture {


MBOOL CaptureNddProvider::prepareNDDData(
    const IMetadata& inHalMeta,
    const DumpData& dumpData,
    eCategory& category,
    NddData& nddData) {
  TuningUtils::INdd* ins = TuningUtils::INdd::getInstance();
  if (ins != nullptr) {
    int ret = ins->query_ndd_info(inHalMeta, category, nddData);
    if (ret != 0) {
      MY_LOGW("query_ndd_info failed!");
      return MFALSE;
    }
  } else {
    MY_LOGW("ndd(%p) or inHalMeta(%p) is nullptr!", ins, &inHalMeta);
    return MFALSE;
  }

  // update from dumpData to nddData
  nddData.stage = dumpData.mStage;
  nddData.sensorId = static_cast<eSensorId>(dumpData.mSensorId);
  if (dumpData.mSensorExp != -1) {  // check if HDR usecase
    nddData.sensorExp = static_cast<eSensorExp>(dumpData.mSensorExp);
  }

  if (dumpData.mRawCell != (-1)) {
    nddData.cell = dumpData.mRawCell;
  }

  if (dumpData.mLayer != (-1)) {
    nddData.layer = dumpData.mLayer;
  }

  std::string str = "";
  if (dumpData.mIsMainImg) {
    str += "MainImg";
  }
  if (!dumpData.mDebugStr.empty()) {
    str += (str.empty()) ? dumpData.mDebugStr : ("-" + dumpData.mDebugStr);
  }
  nddData.userstring = str;

  return MTRUE;
}

MVOID CaptureNddProvider::dump(
    const char* log,
    const IMetadata& inHalMeta,
    const void* pBuf,
    int size,
    DumpData& dumpData) {
  MBOOL ret = MTRUE;

  NddData data;
  eCategory category = NSCam::TuningUtils::eCategory::kCAPTURE;
  ret = prepareNDDData(inHalMeta, dumpData, category, data);

  if (ret) {
    dumpNDD(log, category, dumpData.mPort, data, pBuf, size);
  }
}

MVOID CaptureNddProvider::dumpNDD(
    const char* log,
    eCategory& category,
    eModule& port,
    NddData& data,
    const void* pBuf,
    int size) {
  MY_LOGD_IF(getLogLevel(),
      "%s DumpNDD eModule:%d, "
      "buf(%p), NDDData(sensorId:%d, stage:%d, cell:%d, "
      "feature:%d, requestNo:%d, frameNo:%d, timestamp:%d)",
      log, port, pBuf,
      data.sensorId, data.stage, data.cell, data.feature,
      data.requestNo, data.frameNo, data.timestamp);
  NDD_DUMP(category, port, data, pBuf, size);
}

MVOID CaptureNddProvider::dump(
    const char* log,
    const IMetadata& inHalMeta,
    mcam::IImageBuffer* pImgBuf,
    DumpData& dumpData) {
  MBOOL ret = MTRUE;

  NddData data;
  eCategory category = NSCam::TuningUtils::eCategory::kCAPTURE;
  ret = prepareNDDData(inHalMeta, dumpData, category, data);

  if (ret) {
    dumpNDD(log, category, dumpData.mPort, data, pImgBuf);
  }

  checkValue(log, pImgBuf);
}

MVOID CaptureNddProvider::dumpNDD(
    const char* log,
    eCategory& category,
    eModule& port,
    NddData& data,
    mcam::IImageBuffer* pImgBuf) {
  MY_LOGD_IF(getLogLevel(),
      "%s DumpNDD eModule:%d, "
      "buf VA(%#" PRIxPTR "), NDDData(sensorId:%d, stage:%d, cell:%d, "
      "feature:%d, requestNo:%d, frameNo:%d, timestamp:%d)",
      log, port, pImgBuf->getBufVA(0),
      data.sensorId, data.stage, data.cell, data.feature,
      data.requestNo, data.frameNo, data.timestamp);
  NDD_DUMP(category, port, data, pImgBuf);
}

MBOOL CaptureNddProvider::checkDumpEnable(
    const char* log,
    const IMetadata& inHalMeta,
    DumpData& dumpData) {
  NddData data;
  eCategory category = NSCam::TuningUtils::eCategory::kCAPTURE;
  MBOOL ret = prepareNDDData(inHalMeta, dumpData, category, data);
  if (!ret) {
    MY_LOGW("%s prepareNDDData fail!", log);
    return MFALSE;
  }

  TuningUtils::INdd* ins = TuningUtils::INdd::getInstance();
  if (ins != nullptr) {
    int enable = ins->is_enable_dump(data, category, dumpData.mPort);
    if (enable == 0) {
      return MFALSE;
    } else if (enable == 1) {
      return MTRUE;
    } else {
      MY_LOGW("%s Module(%d)'s enable value(%d) is illegal!",
               log, dumpData.mPort, enable);
      return MFALSE;
    }
  } else {
    MY_LOGW("%s ndd(%p) is nullptr!", log, ins);
    return MFALSE;
  }
  return MFALSE;
}

CAPTURE_SW_DUMP_DATA CaptureNddProvider::readSwData(const MUINT32& sensorId,
    const EStage_T& stage, const IMetadata* inHalMeta) {
  eModule module = eModule::kSWDATA;
  CAPTURE_SW_DUMP_DATA swDataODT {};
  auto odtUtil = NSCam::TuningUtils::IOdtUtils::getInstance(sensorId);

  if (!odtUtil || !odtUtil->is_enable(module, stage)) {
    MY_LOGE("odtUtil error, or file is not enabled");
    return swDataODT;
  }
  MINT32 index = 0;
  IMetadata::getEntry<MINT32>(inHalMeta, MTK_HAL_REQUEST_INDEX_BSS, index);

  bool isReadSuccess = true;
  auto info = odtUtil->get_cfg_info(module, stage, index);
  const char* filePath = info.file_path.c_str();
  FILE* pFile = fopen(filePath, "rb");
  if (pFile == NULL) {
    isReadSuccess = false;
    MY_LOGE("Can not fopen %s for ODT!", filePath);
  } else if (!(fread(static_cast<void*>(&swDataODT), sizeof(swDataODT), 1,
      pFile) == 1)) {
    isReadSuccess = false;
    MY_LOGE("Fail to read CAPTURE_SW_DUMP_DATA!");
  }

  if (pFile != NULL && fclose(pFile) != 0) {
    isReadSuccess = false;
    MY_LOGE("Fail to close file: %s", filePath);
  }

  if (isReadSuccess) {
    swDataODT.isReadSuccess = true;
  }
  return swDataODT;
}

MVOID CaptureNddProvider::checkValue(const char* log,
                                    mcam::IImageBuffer* pImgBuf) {
  int checkBuf = ::NSCam::Utils::Properties::property_get_int32(
                    "vendor.debug.camera.capture.checkBuf", 0);
  if (checkBuf == 0 || pImgBuf->getImgSize().h == 1)
    return;

  pImgBuf->syncCache(mcam::eCACHECTRL_INVALID);
  if (pImgBuf->getBufVA(0) == 0) {
    MY_LOGE("%s getBufVA fail!", log);
    return;
  }

  if (checkBuf > pImgBuf->getImgSize().h)
    checkBuf = pImgBuf->getImgSize().h;

  size_t stride = pImgBuf->getBufStridesInBytes(0);
  for (int next_line = 1 ; next_line < checkBuf; next_line++) {
    for (int offset = 0; offset < pImgBuf->getImgSize().w; offset++) {
      if (*reinterpret_cast<char*>(pImgBuf->getBufVA(0) + offset) !=
          *reinterpret_cast<char*>(pImgBuf->getBufVA(0) +
            offset + (stride * next_line))) {
        MY_LOGI("%s:%p line%d[%d]:%d differ from first line",
                log, (void*)pImgBuf->getBufVA(0), next_line, offset,
                *reinterpret_cast<char*>
                (pImgBuf->getBufVA(0) + offset + (stride * next_line)));
        return;
      }
    }
  }
  MY_LOGE("%s:first %d lines all same!!", log, checkBuf);
}

};  // namespace NSCapture
};  // namespace NSFeaturePipe
};  // namespace NSCamFeature
};  // namespace NSCam
