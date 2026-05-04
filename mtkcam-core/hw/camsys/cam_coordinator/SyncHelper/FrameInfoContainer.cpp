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

#define LOG_TAG "MtkCam/FrameInfoContainer"
//
#include "hw/camsys/cam_coordinator/SyncHelper/FrameInfoContainer.h"
//
#include <vector>
//
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P1_SYNCHELPER);

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) \
  CAM_ULOGMV("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) \
  CAM_ULOGMD("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) \
  CAM_ULOGMI("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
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

namespace NSCam {
namespace camsys {
namespace camcoordinator {
/******************************************************************************
 *
 ******************************************************************************/
FrameInfoContainer::~FrameInfoContainer() {
  std::lock_guard<std::mutex> lock(mLock);
  mFrameInfoMap.clear();
}
/******************************************************************************
 *
 ******************************************************************************/
auto FrameInfoContainer::initFrameInfo(FrameInfoParam const& infoParam)
-> void {
  std::lock_guard<std::mutex> _lk(mLock);
  if (!isFrameInfoExist(infoParam.frameNo)) {
    for (auto const& camId : infoParam.camIdList) {
      mFrameInfoMap[infoParam.frameNo][camId] = CamInfo();
      MY_LOGD_IF(mLogLevel, "Frame(%u): Add CamId(%u) to mFrameInfoMap",
                 infoParam.frameNo, camId);
      // capture
      mFrameInfoMap[infoParam.frameNo][camId].isCapture = infoParam.isCapture;
    }
    // master
    CAM_ULOGM_ASSERT(isCamInfoExist(infoParam.frameNo, infoParam.masterId),
                     "CamInfo for frameNo(%u), masterId(%u) not exist, check!",
                     infoParam.frameNo, infoParam.masterId);
    mFrameInfoMap[infoParam.frameNo][infoParam.masterId].isMaster = true;
    MY_LOGD_IF(mLogLevel, "Frame(%u): Set CamId(%u) as master",
               infoParam.frameNo, infoParam.masterId);
    // sync
    if (infoParam.syncList.size() > 1) {
      for (auto const& syncId : infoParam.syncList) {
        CAM_ULOGM_ASSERT(isCamInfoExist(infoParam.frameNo, syncId),
                        "CamInfo for frameNo(%u), syncId(%u) not exist, check!",
                        infoParam.frameNo, syncId);
        mFrameInfoMap[infoParam.frameNo][syncId].needSync = true;
        MY_LOGD_IF(mLogLevel, "Frame(%u): Set CamId(%d) as needSync",
                  infoParam.frameNo, syncId);
      }
    }
  } else {
    MY_LOGW("frameNo(%u) already exists, skip init", infoParam.frameNo);
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto FrameInfoContainer::isFrameDone(uint32_t const& frameNo) -> bool {
  std::lock_guard<std::mutex> _lk(mLock);
  bool done = true;
  if (isFrameInfoExist(frameNo)) {
    for (auto const& [id, camInfo] : mFrameInfoMap[frameNo]) {
      MY_LOGD_IF(mLogLevel, "FrameNo(%u), CamId(%u): isUpdated(%d)",
                 frameNo, id, camInfo.isUpdated);
      done &= camInfo.isUpdated;
    }
    // clear mFrameInfoMap if frameNo is finished (all arrived)
    if (done) {
      mFrameInfoMap.erase(frameNo);
      MY_LOGD("FrameNo(%u) is done, erase it", frameNo);
    }
  } else {
    MY_LOGW("FrameNo(%u) is not found! Unexpected call, check!", frameNo);
  }
  return done;
}
/******************************************************************************
 *
 ******************************************************************************/
auto FrameInfoContainer::getOngoingSyncFrames(
    uint32_t const& camId) -> std::vector<uint32_t> {
  std::lock_guard<std::mutex> _lk(mLock);
  std::vector<uint32_t> syncFrames;
  for (auto const& [frameNo, infoMap] : mFrameInfoMap) {
    if (infoMap.find(camId) != infoMap.end() && infoMap.at(camId).needSync) {
      syncFrames.push_back(frameNo);
    }
  }
  return syncFrames;
}
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
