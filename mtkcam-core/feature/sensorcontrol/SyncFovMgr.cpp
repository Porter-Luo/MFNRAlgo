/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2021. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#define LOG_TAG "mtkcam-SyncFovMgr"

#include "feature/sensorcontrol/SyncFovMgr.h"

#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/metadata/IMetadata.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/hw/IGenericContainer.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

#include <algorithm>
#include <memory>
#include <string>
#include <vector>

#include "pipeline/hwnode/MyUtils.h"
#include "feature/sensorcontrol/SyncFovAlign.h"
#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/ISync3AData.h"
#include "mtkcam-interfaces/feature/sensorcontrol/ISyncFovMgr.h"

/******************************************************************************
 *
 ******************************************************************************/
CAM_ULOG_DECLARE_MODULE_ID(MOD_CAMERA_DEVICE);

#define MY_DEBUG(level, fmt, arg...)                                       \
  do {                                                                     \
    CAM_ULOGM##level("[%s::%s] " fmt, mInstanceName.c_str(), __FUNCTION__, \
                     ##arg);                                               \
  } while (0)

#define MY_WARN(level, fmt, arg...)                                        \
  do {                                                                     \
    CAM_ULOGM##level("[%s::%s] " fmt, mInstanceName.c_str(), __FUNCTION__, \
                     ##arg);                                               \
  } while (0)

#define MY_ERROR_ULOG(level, fmt, arg...)                                  \
  do {                                                                     \
    CAM_ULOGM##level("[%s::%s] " fmt, mInstanceName.c_str(), __FUNCTION__, \
                     ##arg);                                               \
  } while (0)

#define MY_ERROR(level, fmt, arg...)                                     \
  do {                                                                   \
    CAM_LOG##level("[%s::%s] " fmt, mInstanceName.c_str(), __FUNCTION__, \
                   ##arg);                                               \
  } while (0)

#define MY_LOGV(...) MY_DEBUG(V, __VA_ARGS__)
#define MY_LOGD(...) MY_DEBUG(D, __VA_ARGS__)
#define MY_LOGI(...) MY_DEBUG(I, __VA_ARGS__)
#define MY_LOGW(...) MY_WARN(W, __VA_ARGS__)
#define MY_LOGE(...) MY_ERROR_ULOG(E, __VA_ARGS__)
#define MY_LOGA(...) MY_ERROR(A, __VA_ARGS__)
#define MY_LOGF(...) MY_ERROR(F, __VA_ARGS__)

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
/******************************************************************************
 *
 ******************************************************************************/
#ifdef __cplusplus
#define CC_LIKELY_SC(exp) (__builtin_expect(!!(exp), true))
#define CC_UNLIKELY_SC(exp) (__builtin_expect(!!(exp), false))
#else
#define CC_LIKELY_SC(exp) (__builtin_expect(!!(exp), 1))
#define CC_UNLIKELY_SC(exp) (__builtin_expect(!!(exp), 0))
#endif

#define CHECK_NOT_NULLPTR(_x_, _errmsg_)  \
  do {                                    \
    if (CC_UNLIKELY_SC(_x_ == nullptr)) { \
      MY_LOGE("%s", _errmsg_);            \
      return -1;                          \
    }                                     \
  } while (0);

#define CHECK_OK(_x_, _errmsg_)        \
  do {                                 \
    auto result = _x_;                 \
    if (CC_UNLIKELY_SC(result != 0)) { \
      MY_LOGE("%s", _errmsg_);         \
      return result;                   \
    }                                  \
  } while (0);

namespace NSCam {
namespace sensorcontrol {

/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<ISyncFovMgr> ISyncFovMgr::getInstance(void) {
  static std::mutex gLock;
  //
  std::lock_guard<std::mutex> _lk(gLock);
  static std::shared_ptr<ISyncFovMgr> gpSyncFovMgr;

  if (gpSyncFovMgr == nullptr) {
    auto p = std::make_shared<SyncFovMgr>();
    gpSyncFovMgr = std::dynamic_pointer_cast<ISyncFovMgr>(p);
    CAM_ULOGM_ASSERT(!(gpSyncFovMgr == nullptr), "create SyncFovMgr fail");
  }

  return gpSyncFovMgr;
}
/******************************************************************************
 *
 ******************************************************************************/
SyncFovMgr::SyncFovMgr() {
  fIsUseCustomROI = false;
  fIsSlaveStreaming = false;
  fAfDistance = .0f;
  fSlaveStartStreamingReqNo = 0;
  pCustFov = nullptr;

  mpCustFovReader =
    NSCam::IGenericContainer<
      std::shared_ptr<Customer_FOV_Sync_Data>>::makeReader(
              LOG_TAG,
              static_cast<uint64_t>(IGenericContainerKey::VENDOR_FOV_SYNC),
              static_cast<uint32_t>(IGenericContainerKey::VENDOR_FOV_SYNC));
  if (mpCustFovReader == nullptr) {
    MY_LOGD("cust reader is null!!");
  }

  mpSyncFov3AReader =
    NSCam::IGenericContainer<
      std::shared_ptr<SyncFovMgr3AData>>::makeReader(
              LOG_TAG,
              static_cast<uint64_t>(IGenericContainerKey::VENDOR_FOV_SYNC),
              static_cast<uint32_t>(IGenericContainerKey::VENDOR_FOV_SYNC));
  if (mpSyncFov3AReader == nullptr) {
    MY_LOGD("afDist reader is null!!");
  }
}
/******************************************************************************
 *
 ******************************************************************************/
SyncFovMgr::~SyncFovMgr() {}

/******************************************************************************
 *
 ******************************************************************************/
auto SyncFovMgr::queryFovAlign(
    SyncFovMgrConfigParams const& input,
    std::shared_ptr<PhysicalCropControlInfo> pPhysicalCropControlInfo) -> bool {
  std::lock_guard<std::mutex> lock(mLock);

  if (input.streamingSensorNum < 2) {
    if (fIsSlaveStreaming) {
      MY_LOGD("streaming num is %d, clear fov roi data!!",
               input.streamingSensorNum);
      /* no slave sensor streaming */
      fIsSlaveStreaming = false;
      pCustFov = nullptr;
      fIsUseCustomROI = false;
    }
    /* return when only master is streaming*/
    return true;
  }

  /* slave sensor start streaming */
  if (input.streamingSensorNum > 1 && (!fIsSlaveStreaming)) {
    fSlaveStartStreamingReqNo = input.reqNum;
    fIsSlaveStreaming = true;
    MY_LOGD("streaming num is %d, reqNum %d!!",
    input.streamingSensorNum, fSlaveStartStreamingReqNo);
  }

  auto& output = pPhysicalCropControlInfo;
  // fAfDistance = input.focusDistance;
  auto sId = input.slaveId;

  auto mIter = smSensorSize.find(input.masterId);
  if (mIter == smSensorSize.end()) {
    MY_LOGE("cannot get master sensor full size");
    return false;
  }
  auto masterSensorFullSize = mIter->second;

  auto mfIter = smSensorFOV_H.find(input.masterId);
  if (mfIter == smSensorFOV_H.end()) {
    MY_LOGE("cannot get master sensor fov");
    return false;
  }
  auto masterSensorFOV_H = mfIter->second;

  auto sIter = smSensorSize.find(sId);
  if (sIter == smSensorSize.end()) {
    MY_LOGE("cannot get sensor full size");
    return false;
  }
  auto sensorFullSize = sIter->second;

  auto fIter = smSensorFOV_H.find(sId);
  if (fIter == smSensorFOV_H.end()) {
    MY_LOGE("cannot get sensor fov");
    return false;
  }
  auto sensorFOV_H = fIter->second;

  if (mpSyncFov3AReader) {
    MY_LOGD("afData: reader try get af data!!");
    std::shared_ptr<SyncFovMgr3AData> afData;
    if (mpSyncFov3AReader->cloneBack(afData)) {
      fAfDistance = afData->focusDistance;
        MY_LOGD("afData: reqNum(%d) info_size(%.2f)",
          afData->reqNum, afData->focusDistance);
    } else {
      MY_LOGD("afData: reader return no af data!!");
    }
  }

  fov_align_input fov_input{
      .masterId = input.masterId,
      .zoom_ratio = input.zoomRatio,  // for debg
      .af_master_ROI_LTx = static_cast<uint32_t>(input.roiTgRect.leftTop().x),
      .af_master_ROI_LTy = static_cast<uint32_t>(input.roiTgRect.leftTop().y),
      .af_master_ROI_RDx =
          static_cast<uint32_t>(input.roiTgRect.rightBottom().x),
      .af_master_ROI_RDy =
          static_cast<uint32_t>(input.roiTgRect.rightBottom().y),
      .af_distance = fAfDistance};

  fov_input.bUseCusROI = getCustROI(fov_input.cust_fov);

  sensor_info info_m{
      .sensor_id = input.masterId,
      .sensor_width = static_cast<uint32_t>(masterSensorFullSize.w),
      .sensor_height = static_cast<uint32_t>(masterSensorFullSize.h),
      .sensor_opt_FOV = masterSensorFOV_H,
      .magic_num = input.reqNum};
  fov_input.sensorInfo.push_back(info_m);

  sensor_info info{.sensor_id = sId,
                   .sensor_width = static_cast<uint32_t>(sensorFullSize.w),
                   .sensor_height = static_cast<uint32_t>(sensorFullSize.h),
                   .sensor_opt_FOV = sensorFOV_H,
                   .magic_num = input.reqNum};
  fov_input.sensorInfo.push_back(info);

  std::shared_ptr<fov_align_resultT> pFovOutput =
      std::make_shared<fov_align_resultT>();
  MY_LOGD(
      "SyncFovInput: M:%d, S:%d, AF_M_ROI(%d/%d/%d/%d), "
      "fov(%.2f/%.2f), req (%d/%d)!!",
      input.masterId, sId, fov_input.af_master_ROI_LTx,
      fov_input.af_master_ROI_LTy, fov_input.af_master_ROI_RDx,
      fov_input.af_master_ROI_RDy, info_m.sensor_opt_FOV, info.sensor_opt_FOV,
      info_m.magic_num, info.magic_num);
#ifdef SYNC_FOV_FUNC
  fov_align_resultT* output_data = pFovOutput.get();
  sync_fov_alignment(&fov_input, output_data);
#endif

  auto fov_output(*pFovOutput);

  // update AfTgRegions with fov_output
  MRect af_tg_fov_rect(MPoint(fov_output.ROI_left, fov_output.ROI_top),
                       MPoint(fov_output.ROI_right, fov_output.ROI_bottom));

  std::vector<MINT32> vTgRegion;
  vTgRegion.push_back(fov_output.ROI_left);
  vTgRegion.push_back(fov_output.ROI_top);
  vTgRegion.push_back(fov_output.ROI_right);
  vTgRegion.push_back(fov_output.ROI_bottom);
  vTgRegion.push_back(input.slave_roi_weight);

  MY_LOGD(
      "SyncFovOutput: idx(%d, %d), M_PV(%d, %d, %d, %d), "
      "ROI(%d %d %d %d), en_cust %d, zoom_ratio %d!!",
      pFovOutput->master_idx, pFovOutput->slave_idx, pFovOutput->master_PV_left,
      pFovOutput->master_PV_top, pFovOutput->master_PV_right,
      pFovOutput->master_PV_bottom, pFovOutput->ROI_left, pFovOutput->ROI_top,
      pFovOutput->ROI_right, pFovOutput->ROI_bottom, pFovOutput->en_third_party,
      pFovOutput->zoom_ratio);

  output->AfTgRegions.emplace(sId, vTgRegion);

  // result for AE/AWB
  output->vFovResults.emplace_back(pFovOutput);

  return true;
}

auto SyncFovMgr::configCustROI(CustFovConfig const& custFov) -> bool {
  std::lock_guard<std::mutex> lock(mLock);

  std::shared_ptr<cust_sync_fov_result> pFovInfo =
      std::make_shared<cust_sync_fov_result>();

  vCustFOV.clear();
  vCustFOV.push_back(custFov);

  fIsUseCustomROI = true;  // custFov.en_cust_fov_align;

  // 1st level (cust_sync_fov_result)
  pFovInfo->master_idx = custFov.master_idx;
  pFovInfo->slave_num = custFov.sensorFovInfo.size();

  // 2nd level (fov_align_cust_info)
  auto mIter = smSensorSize.find(pFovInfo->master_idx);
  if (mIter == smSensorSize.end()) {
    MY_LOGE("cannot get master sensor full size");
    return false;
  }
  auto masterSize = mIter->second;
  uint32_t mSensorWidth = static_cast<uint32_t>(masterSize.w);
  uint32_t mSensorHeight = static_cast<uint32_t>(masterSize.h);
  uint32_t count = 0;
  for (auto& fovInfo : custFov.sensorFovInfo) {
    auto& cust_info = pFovInfo->cust_info[count++];
    auto sIter = smSensorSize.find(fovInfo.sensor_idx);
    if (sIter == smSensorSize.end()) {
      MY_LOGE("cannot get slave sensor full size");
      return false;
    }
    auto slaveSize = sIter->second;
    uint32_t sSensorWidth = static_cast<uint32_t>(slaveSize.w);
    uint32_t sSensorHeight = static_cast<uint32_t>(slaveSize.h);
    MRect sTgRect, mTgRect;
    cust_info.sensor_idx = fovInfo.sensor_idx;
    cust_info.master_mag_num = fovInfo.master_reqNum;
    cust_info.slave_mag_num = fovInfo.sensor_reqNum;

    convertToTgDomain(pFovInfo->master_idx, fovInfo.master_roi, mTgRect);
    convertToTgDomain(fovInfo.sensor_idx, fovInfo.sensor_roi, sTgRect);

    // cust_info.master_roi
    cust_info.master_roi.left = static_cast<uint32_t>(mTgRect.leftTop().x);
    cust_info.master_roi.top = static_cast<uint32_t>(mTgRect.leftTop().y);
    cust_info.master_roi.right =
                           static_cast<uint32_t>(mTgRect.rightBottom().x);
    cust_info.master_roi.bottom =
                           static_cast<uint32_t>(mTgRect.rightBottom().y);
    cust_info.master_roi.full_width = mSensorWidth;
    cust_info.master_roi.full_height = mSensorHeight;

    // cust_info.slave_roi
    cust_info.slave_roi.left = static_cast<uint32_t>(sTgRect.leftTop().x);
    cust_info.slave_roi.top = static_cast<uint32_t>(sTgRect.leftTop().y);
    cust_info.slave_roi.right = static_cast<uint32_t>(sTgRect.rightBottom().x);
    cust_info.slave_roi.bottom = static_cast<uint32_t>(sTgRect.rightBottom().y);
    cust_info.slave_roi.full_width = sSensorWidth;
    cust_info.slave_roi.full_height = sSensorHeight;
  }
  pCustFovInfo = pFovInfo;

  return true;
}

auto SyncFovMgr::configSensorInfo(std::vector<int32_t> const& sensorIdList,
                        CameraInfoMapT const& vCameraInfos,
                        SensorMap<MRect> const& vActiveArrayRegion,
                        SensorMap<MSize> const& vSensorSize) -> bool {
  std::lock_guard<std::mutex> lock(mLock);
  vSensorId = sensorIdList;
  mvActiveArrayRegion = vActiveArrayRegion;
  mvSensorSize = vSensorSize;
  for (auto sensorId : sensorIdList) {
    auto iter = vCameraInfos.find(sensorId);
    if (iter != vCameraInfos.end()) {
      auto& cameraInfo = iter->second;
      auto focalLength = cameraInfo.focalLength;
      float fPhysicalSize_h = cameraInfo.sensorPhysicalSize[0];
      float fPhysicalSize_v = cameraInfo.sensorPhysicalSize[1];
      MSize fullSensorSize(cameraInfo.activeArray[2],
                           cameraInfo.activeArray[3]);

      // compute fov
      float fov_h =
          (2.0) * atan(fPhysicalSize_h / ((2.0) * focalLength)) * 180 / M_PI;
      // fov_v =
      // (2.0) * atan(fPhysicalSize_v/((2.0) * focalLength)) * 180 / M_PI;

      auto iter_r = mvActiveArrayRegion.find(sensorId);
      auto iter_s = mvSensorSize.find(sensorId);

      if (iter_r != mvActiveArrayRegion.end() &&
          iter_s != mvSensorSize.end()) {
        auto& activeArrayRegion = iter_r->second;
        auto& sensorSize = iter_s->second;
        auto tranActiveToSensor = NSCam::v3::simpleTransform(
                                  MPoint(0, 0),
                                  activeArrayRegion.s,
                                  sensorSize);
        mvSimpleTransform.insert({sensorId, tranActiveToSensor});
      } else {
        MY_LOGE("Invalid mvActiveArrayRegion/mvSensorSize(%d)", sensorId);
      }
      MY_LOGD("configSensorInfo: Idx(%d), fullSize(%d, %d), fov_h(%.2f)!!",
              sensorId, cameraInfo.activeArray[2], cameraInfo.activeArray[3],
              fov_h);
      smSensorSize.emplace(sensorId, fullSensorSize);
      smSensorFOV_H.emplace(sensorId, fov_h);
    } else {
      MY_LOGE("Invalid sensorId(%d)", sensorId);
      return false;
    }
  }
  return true;
}

auto SyncFovMgr::configAfInfo(float afDistance) -> bool {
  std::lock_guard<std::mutex> lock(mLock);

  fAfDistance = afDistance;

  return true;
}


/******************************************************************************
 *
 ******************************************************************************/
auto SyncFovMgr::convertToTgDomain(
  int32_t sensorId,
  MRect const &srcRect,
  MRect &dstRect) -> bool {
  // use simple transform that converts active domain to sensor mode domain.
  auto iter = mvSimpleTransform.find(sensorId);
  if (iter != mvSimpleTransform.end()) {
    auto matrix = iter->second;
    auto sensorOrigin = matrix.tarOrigin;
    auto sensorSize = matrix.newScale;

    dstRect.p = transform(matrix, srcRect.p);
    dstRect.s = transform(matrix, srcRect.s);

    // tg alignment for width and height
    auto r = dstRect.s.w % 2;
    dstRect.s.w = r ? dstRect.s.w + (2 - r) : dstRect.s.w;
    r = dstRect.s.h % 2;
    dstRect.s.h = r ? dstRect.s.h + (2 - r) : dstRect.s.h;

    //  if (!isValidCropToSensorSize(sensorId, dstRect)) {
    //    MY_LOGE(
    //    "[crop error] crop(%d,%d, %dx%d) >
    //      sensor size(%dx%d), use sensor size",
    //    dstRect.p.x, dstRect.p.y, dstRect.s.w, dstRect.s.h,
    //    matrix.newScale.w, matrix.newScale.h);
    //    dstRect = MRect(sensorOrigin, sensorSize);
    //  }

    //  MY_LOGD_IF(mStaticInfo->logLevel >= 3,
    //    "[%d] transform done (align):
    //      src(%d, %d, %dx%d) dst(%d, %d, %dx%d)",
    //    sensorId,
    //    srcRect.p.x, srcRect.p.y, srcRect.s.w, srcRect.s.h,
    //    dstRect.p.x, dstRect.p.y, dstRect.s.w, dstRect.s.h);
    return true;

  } else {
    MY_LOGE("cannot get transform matrix");
    return false;
  }
}


auto SyncFovMgr::getCustROI(cust_sync_fov_result& fovResult) -> bool {
  std::shared_ptr<Customer_FOV_Sync_Data> custData;
  if (mpCustFovReader) {
    MY_LOGD("cust: reader try get cust fov data!!");
    if (mpCustFovReader->cloneBack(custData)) {
      if (custData->sensorFovInfo.size() >= 1 &&
        fSlaveStartStreamingReqNo < custData->sensorFovInfo[0].sensor_reqNum) {
        pCustFov = custData;
        fIsUseCustomROI = true;
        MY_LOGD("cust: master(%d) info_size(%d)",
          custData->master_idx, (uint32_t)custData->sensorFovInfo.size());
      }
    } else {
      MY_LOGD("cust: reader return no custom FOV data!!");
    }
  } else {
    MY_LOGD("cust: custom reader is null!!");
  }
  if (pCustFov == nullptr) {
    MY_LOGD("cust: no custom fov data!!");
    return false;
  }

  // 1st level (cust_sync_fov_result)
  fovResult.master_idx = pCustFov->master_idx;
  fovResult.slave_num = pCustFov->sensorFovInfo.size();

  // 2nd level (fov_align_cust_info)
  auto mIter = smSensorSize.find(fovResult.master_idx);
  if (mIter == smSensorSize.end()) {
    MY_LOGE("cannot get master sensor full size");
    return false;
  }
  auto masterSize = mIter->second;
  uint32_t mSensorWidth = static_cast<uint32_t>(masterSize.w);
  uint32_t mSensorHeight = static_cast<uint32_t>(masterSize.h);
  uint32_t count = 0;
  for (auto& fovInfo : pCustFov->sensorFovInfo) {
    auto& cust_info = fovResult.cust_info[count++];
    auto sIter = smSensorSize.find(fovInfo.sensor_idx);
    if (sIter == smSensorSize.end()) {
      MY_LOGE("cannot get slave sensor full size");
      return false;
    }
    auto slaveSize = sIter->second;
    uint32_t sSensorWidth = static_cast<uint32_t>(slaveSize.w);
    uint32_t sSensorHeight = static_cast<uint32_t>(slaveSize.h);
    MRect sTgRect, mTgRect;
    cust_info.sensor_idx = fovInfo.sensor_idx;
    cust_info.master_mag_num = fovInfo.master_reqNum;
    cust_info.slave_mag_num = fovInfo.sensor_reqNum;

    convertToTgDomain(fovResult.master_idx, fovInfo.master_roi, mTgRect);
    convertToTgDomain(fovInfo.sensor_idx, fovInfo.sensor_roi, sTgRect);

    // cust_info.master_roi
    cust_info.master_roi.left = static_cast<uint32_t>(mTgRect.leftTop().x);
    cust_info.master_roi.top = static_cast<uint32_t>(mTgRect.leftTop().y);
    cust_info.master_roi.right =
                           static_cast<uint32_t>(mTgRect.rightBottom().x);
    cust_info.master_roi.bottom =
                           static_cast<uint32_t>(mTgRect.rightBottom().y);
    cust_info.master_roi.full_width = mSensorWidth;
    cust_info.master_roi.full_height = mSensorHeight;

    // cust_info.slave_roi
    cust_info.slave_roi.left = static_cast<uint32_t>(sTgRect.leftTop().x);
    cust_info.slave_roi.top = static_cast<uint32_t>(sTgRect.leftTop().y);
    cust_info.slave_roi.right = static_cast<uint32_t>(sTgRect.rightBottom().x);
    cust_info.slave_roi.bottom = static_cast<uint32_t>(sTgRect.rightBottom().y);
    cust_info.slave_roi.full_width = sSensorWidth;
    cust_info.slave_roi.full_height = sSensorHeight;
  }

  return true;
}



/******************************************************************************
 *
 ******************************************************************************/
};  // namespace sensorcontrol
};  // namespace NSCam
