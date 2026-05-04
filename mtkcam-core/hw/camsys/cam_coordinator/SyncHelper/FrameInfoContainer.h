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

#ifndef HW_CAMSYS_CAM_COORDINATOR_SYNCHELPER_FRAMEINFOCONTAINER_H_
#define HW_CAMSYS_CAM_COORDINATOR_SYNCHELPER_FRAMEINFOCONTAINER_H_

#include <mutex>
#include <vector>
#include <unordered_map>

#include "mtkcam-interfaces/def/SensorMap.h"

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace camsys {
namespace camcoordinator {

/******************************************************************************
 *
 ******************************************************************************/
class FrameInfoContainer {
 public:
  explicit FrameInfoContainer(int32_t logLevel) : mLogLevel(logLevel) {}
  virtual ~FrameInfoContainer();

 public:
  struct CamInfo {
    bool isMaster = false;
    bool needSync = false;
    bool isUpdated = false;
    bool isCapture = false;
  };

  struct FrameInfoParam {
    uint32_t frameNo = 0;
    uint32_t masterId = 0;
    bool isCapture = false;
    std::vector<uint32_t> camIdList;
    std::vector<uint32_t> syncList;
  };

 public:
  // init FrameInfo for frameNo
  auto initFrameInfo(FrameInfoParam const& infoParam) -> void;

  // check if (frameNo, camId) need sync
  auto isNeedSync(
    uint32_t const& frameNo,
    uint32_t const& camId)
  -> bool {
    std::lock_guard<std::mutex> _lk(mLock);
    if (isCamInfoExist(frameNo, camId)) {
      return mFrameInfoMap[frameNo][camId].needSync;
    }
    return false;
  }

  // check if frameNo is capture frame
  auto isCapture(
    uint32_t const& frameNo,
    uint32_t const& camId)
  -> bool {
    std::lock_guard<std::mutex> _lk(mLock);
    if (isCamInfoExist(frameNo, camId)) {
      return mFrameInfoMap[frameNo][camId].isCapture;
    }
    return false;
  }

  // check if camId is the master cam of frameNo
  auto isMasterCam(
    uint32_t const& frameNo,
    uint32_t const& camId)
  -> bool {
    std::lock_guard<std::mutex> _lk(mLock);
    if (isCamInfoExist(frameNo, camId)) {
      return mFrameInfoMap[frameNo][camId].isMaster;
    }
    return false;
  }

  // set isUpdated = true for (frameNo, camId)
  auto setUpdated(
    uint32_t const& frameNo,
    uint32_t const& camId)
  -> bool {
    std::lock_guard<std::mutex> _lk(mLock);
    if (isCamInfoExist(frameNo, camId)) {
      mFrameInfoMap[frameNo][camId].isUpdated = true;
      return true;
    }
    return false;
  }

  // check if (frameNo, camId) is found in mFrameInfoMap
  auto checkCamInfoExist(
    uint32_t const& frameNo,
    uint32_t const& camId)
  -> bool {
    std::lock_guard<std::mutex> _lk(mLock);
    return isCamInfoExist(frameNo, camId);
  }

  // check if frameNo is found in mFrameInfoMap
  auto checkFrameInfoExist(uint32_t const& frameNo) -> bool {
    std::lock_guard<std::mutex> _lk(mLock);
    return isFrameInfoExist(frameNo);
  }

  // get ongoing frames containing camId
  auto getOngoingSyncFrames(uint32_t const& camId) -> std::vector<uint32_t>;

  // check if all CamInfos in frameNo are updated
  auto isFrameDone(uint32_t const& frameNo) -> bool;

 private:
  auto isCamInfoExist(
    uint32_t const& frameNo,
    uint32_t const& camId)
  -> bool {
    return mFrameInfoMap.find(frameNo) != mFrameInfoMap.end() &&
           mFrameInfoMap[frameNo].find(camId) != mFrameInfoMap[frameNo].end();
  }

  auto isFrameInfoExist(uint32_t const& frameNo) -> bool {
    return mFrameInfoMap.find(frameNo) != mFrameInfoMap.end();
  }

 private:
  int32_t mLogLevel = 0;
  std::mutex mLock;
  std::unordered_map<uint32_t, SensorMap<CamInfo>> mFrameInfoMap;
};
/******************************************************************************
 *
 ******************************************************************************/
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
/******************************************************************************
 *
 ******************************************************************************/

#endif  // HW_CAMSYS_CAM_COORDINATOR_SYNCHELPER_FRAMEINFOCONTAINER_H_
