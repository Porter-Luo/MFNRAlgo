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

#define LOG_TAG "MtkCam/BSSengine"

#include "coredev/CoreDeviceBSSImpl.h"

#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>
#include <mtkcam-interfaces/utils/hw/HwTransform.h>
#include <tuning_mapping/cam_idx_struct_ext.h>

namespace NSCam {
namespace v3 {
namespace CoreDev {
namespace model {

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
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
#define MY_LOGA_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGA(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGF_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGF(__VA_ARGS__);   \
    }                         \
  } while (0)

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_LIB_BSS);
#define FD_SKIP_NUM (0)
#define DUMP_SENSOR_LOG (0)
#define DUMP_IMAGE (0)
#define LANDMARK_NUM (5)

#define Core_OK 0
#define Core_Fail -1

/******************************************************************************
 *
 ******************************************************************************/
CoreDeviceBSSImpl::CoreDeviceBSSImpl(int32_t id) {
  MY_LOGI("Create CoreDeviceBSSImpl");
  DevName = "BssEng";
  mLogLevel = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.log.BSSengine", 0);
}
/******************************************************************************
 *
 ******************************************************************************/
CoreDeviceBSSImpl::~CoreDeviceBSSImpl() {
  CAM_ULOGM_APILIFE();
}
/******************************************************************************
 *
 ******************************************************************************/
MERROR
CoreDeviceBSSImpl::closeCore() {
  CAM_ULOGM_APILIFE();
  std::lock_guard<std::mutex> _l(mRequestLock);
  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
MERROR
CoreDeviceBSSImpl::configureCore(InternalStreamConfig const& config __unused,
                                 ConfigResult& result __unused) {
  CAM_ULOGM_APILIFE();
  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
MERROR
CoreDeviceBSSImpl::processBssReq(
    const std::vector<std::shared_ptr<RequestData>>& request) {
  CAM_ULOGM_APILIFE();

  std::lock_guard<std::mutex> _l(mRequestLock);

  std::shared_ptr<BSScore::IBssCore> spBssCore = initBssCore(request[0]);
  if (spBssCore == nullptr) {
    MY_LOGE("create IBssCore instance failed");
    ResultData result;
    result.bCompleted = true;
    result.requestNo = request[0]->mRequestNo;
    performCallback(result);
    return 0;
  }

  vector<std::shared_ptr<IImageBuffer>> vInBuffer = getInputBuffer(request);
  std::vector<std::shared_ptr<BSScore::BssRequest>> vpBssRequests;
  MINT32 uniqueKey =
    static_cast<MINT32>(NSCam::Utils::TimeTool::getReadableTime());
  vpBssRequests = prepareBssRequest(request, vInBuffer, uniqueKey);
  if (vpBssRequests.size() != request.size()) {
    MY_LOGE("Bss Requests Size(%zu) is not equal to Capture Request Size(%zu)",
            vpBssRequests.size(), request.size());
  }

  // execute BSS
  std::vector<MUINT32> BSSOrder;
  int frameNumToSkip = 0;
  bool ret = spBssCore->doBss(vpBssRequests, BSSOrder, frameNumToSkip);

  releaseInputBuffer(vInBuffer);

  // set result meta base on BSS result
  ResultData result;
  IMetadata pOutMetadataResult;
  if (ret) {
    MY_LOGD("set golden index:%d", BSSOrder[0]);
    IMetadata::setEntry<MINT32>(&pOutMetadataResult,
                                MTK_MFNR_FEATURE_BSS_GOLDEN_INDEX,
                                BSSOrder[0]);
  } else {
    MY_LOGE("doBss fail, cannot set MTK_MFNR_FEATURE_BSS_GOLDEN_INDEX!!");
  }
  IMetadata::setEntry<MINT32>(&pOutMetadataResult,
                              MTK_POSTPROCDEV_CAPTURE_HINT_MULTIFRAME_FEATURE,
                              MTK_POSTPROCDEV_CAPTURE_HINT_MULTIFRAME_BSS);
  result.pMetaRet = std::make_shared<IMetadata>(pOutMetadataResult);
  result.bCompleted = true;
  result.requestNo = request[0]->mRequestNo;

  IMetadata pOutMetadataHal;
  IMetadata::setEntry<MINT32>(&pOutMetadataHal,
                              MTK_FEATURE_MULTIFRAME_UNIQUE_KEY,
                              uniqueKey);
  result.pMetaHal = std::make_shared<IMetadata>(pOutMetadataHal);;

  performCallback(result);
  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
vector<std::shared_ptr<IImageBuffer>> CoreDeviceBSSImpl::getInputBuffer(
    const vector<std::shared_ptr<RequestData>>& vpRequest) {
  vector<std::shared_ptr<IImageBuffer>> yuvo;
  yuvo.resize(vpRequest.size());

  for (size_t i = 0; i < vpRequest.size(); i++) {
    auto req = vpRequest[i];
    MY_LOGD("request[%zu] input buffer size:%zu", i, req->mInBufs.size());

    yuvo[i] = req->mInBufs.begin()->second->createImageBuffer();  // input image
    if (yuvo[i] != nullptr) {
      MY_LOGD("request[%zu] input buffer:%p", i, yuvo[i].get());
      MUINT const usage = mcam::eBUFFER_USAGE_SW_READ_OFTEN;
      yuvo[i]->lockBuf(DevName.c_str(), usage);
    } else {
      MY_LOGE("pInpImageBufferYuvoR1 == NULL");
      continue;
    }
  }

  return yuvo;
}
/******************************************************************************
 *
 ******************************************************************************/
void CoreDeviceBSSImpl::releaseInputBuffer(
    const vector<std::shared_ptr<IImageBuffer>>& vpInBuffer) {
  for (std::shared_ptr<IImageBuffer> imgBuf : vpInBuffer) {
    if (imgBuf != NULL) {
      imgBuf->unlockBuf(DevName.c_str());
    }
  }
}
/******************************************************************************
 *
 ******************************************************************************/
vector<std::shared_ptr<BssRequest>> CoreDeviceBSSImpl::prepareBssRequest(
    const vector<std::shared_ptr<RequestData>>& vpRequest,
    const vector<std::shared_ptr<IImageBuffer>>& vpInBuffer,
    MINT32& uniqueKey) {
  CAM_ULOGM_APILIFE();
  std::vector<std::shared_ptr<BSScore::BssRequest>> vpBssRequest;

  for (size_t i = 0; i < vpRequest.size(); i++) {
    auto req = vpRequest[i];
    MY_LOGD("BSS request[%zu] private Meta size:%zu", i,
            req->mvPrivateMeta.size());

    IMetadata* pHalMeta = nullptr;
    if (req->mvPrivateMeta.size() != 0 &&
        req->mvPrivateMeta.begin()->second != nullptr) {
      pHalMeta = req->mvPrivateMeta.begin()->second.get();
      MY_LOGD("BSS request[%zu] Hal Meta:%p", i, pHalMeta);
    }

    IMetadata* pAppMeta = nullptr;
    if (req->mpAppControl != nullptr) {
      pAppMeta = req->mpAppControl.get();
      MY_LOGD("BSS request[%zu] App Meta:%p", i, pAppMeta);
    }

    setFeatureMeta(pHalMeta, pAppMeta, uniqueKey);

    mcam::IImageBuffer* pInBufRsz = nullptr;
    if (vpInBuffer[i] != nullptr) {
      pInBufRsz = vpInBuffer[i].get();
      MY_LOGD("BSS request[%zu] input buffer:%p", i, pInBufRsz);
    } else {
      MY_LOGE("vpInBuffer == NULL");
      continue;
    }

    MINT32 requestNo = req->mRequestNo;
    MINT32 frameNo = requestNo + i;
    std::shared_ptr<BSScore::BssRequest> bssrequest =
        std::make_shared<BSScore::BssRequest>(pHalMeta, pAppMeta, pInBufRsz,
                                              requestNo, frameNo);
    vpBssRequest.push_back(bssrequest);
  }

  return vpBssRequest;
}
/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<BSScore::IBssCore> CoreDeviceBSSImpl::initBssCore(
    std::shared_ptr<RequestData> req) {
  std::shared_ptr<BSScore::IBssCore> spBssCore =
      BSScore::IBssCore::createInstance();

  if (spBssCore.get() == NULL) {
    MY_LOGE("create IBssCore instance failed");
    return nullptr;
  }

  int32_t sensorId = -1;
  if (req->mvPrivateMeta.size() != 0 &&
      req->mvPrivateMeta.begin()->second != nullptr) {
    if (IMetadata::getEntry<int32_t>(req->mvPrivateMeta.begin()->second.get(),
                                     MTK_HAL_REQUEST_SENSOR_ID,
                                     sensorId) != true) {
      MY_LOGE("get MTK_HAL_REQUEST_SENSOR_ID Fail");
    }
    MY_LOGD("BSS request %d sensorId: %d", req->mRequestNo, sensorId);
  }

  spBssCore->Init(sensorId);
  return spBssCore;
}
/******************************************************************************
 *
 ******************************************************************************/
void CoreDeviceBSSImpl::setFeatureMeta(IMetadata* pHalMeta,
                                       IMetadata* pAppMeta,
                                       MINT32& uniqueKey) {
  if (!IMetadata::getEntry<MINT32>(pHalMeta,
                                   MTK_FEATURE_MULTIFRAME_UNIQUE_KEY,
                                   uniqueKey)) {
    MY_LOGD("MTK_FEATURE_MULTIFRAME_UNIQUE_KEY is empty, "
            "set to %d", uniqueKey);
    IMetadata::setEntry<MINT32>(pHalMeta,
                                MTK_FEATURE_MULTIFRAME_UNIQUE_KEY,
                                uniqueKey);
  } else {
    MY_LOGD("MTK_FEATURE_MULTIFRAME_UNIQUE_KEY:%d", uniqueKey);
  }

  MINT64 feature = 0;
  MINT32 isphidl_feature = 0;
  if (!IMetadata::getEntry<MINT32>(pAppMeta,
                            MTK_POSTPROCDEV_CAPTURE_HINT_MULTIFRAME_FEATURE,
                            isphidl_feature)) {
    MY_LOGE("get MTK_POSTPROCDEV_CAPTURE_HINT_MULTIFRAME_FEATURE Fail!!");
  } else {
    MY_LOGD("MTK_POSTPROCDEV_CAPTURE_HINT_MULTIFRAME_FEATURE:%d",
            isphidl_feature);
    mapIspTuningToFeature(isphidl_feature, feature);
    MY_LOGD("set MTK_TUNING_FEATURE_CAPTURE_HINT:%" PRIi64, feature);
    IMetadata::setEntry<MINT64>(pHalMeta,
                                MTK_TUNING_FEATURE_CAPTURE_HINT,
                                feature);
  }
  IMetadata::setEntry<MINT32>(pAppMeta,
            MTK_POSTPROCDEV_CAPTURE_HINT_MULTIFRAME_FEATURE,
            MTK_POSTPROCDEV_CAPTURE_HINT_MULTIFRAME_BSS);
  IMetadata::setEntry<MINT32>(pHalMeta,
                              MTK_NDD_ACTION_VALUE,
                              NSIspTuning::EAction_Capture);
}
/******************************************************************************
 *
 ******************************************************************************/
void CoreDeviceBSSImpl::mapIspTuningToFeature(const int32_t& ispTuning,
                                              int64_t& feature) {
  switch (ispTuning) {
    case MTK_POSTPROCDEV_CAPTURE_HINT_MULTIFRAME_MFNR:
      feature = NSIspTuning::EFeature_Capture_mfnr;
      break;
    case MTK_POSTPROCDEV_CAPTURE_HINT_MULTIFRAME_AINR:
      feature =  NSIspTuning::EFeature_Capture_ainr;
      break;
    case MTK_POSTPROCDEV_CAPTURE_HINT_MULTIFRAME_AIHDR:
      feature = NSIspTuning::EFeature_Capture_aihdr;
      break;
    default:
      MY_LOGW("IspTuning Hint:%d out of default", ispTuning);
      break;
  }
}
/******************************************************************************
 *
 ******************************************************************************/
/******************************************************************************
 *
 ******************************************************************************/
int32_t CoreDeviceBSSImpl::processReqCore(
    int32_t reqNo __unused,
    std::vector<std::shared_ptr<RequestData>> reqs) {
  CAM_ULOGM_APILIFE();

  processBssReq(reqs);
  return Core_OK;
}

};  // namespace model
};  // namespace CoreDev
};  // namespace v3
};  // namespace NSCam
