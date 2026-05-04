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

#include "hw/camsys/utility/CamDataReceiver.h"

#include <memory>
#include <mutex>
#include <utility>
#include <vector>

#include "Log.h"
#include "mtkcam-core/hw/camsys/cam_controller/ICamController.h"
#include "mtkcam-interfaces/hw/utility/ICamsysSensorInfoHelper.h"
#include "mtkcam-core/hw/camsys/dma_map/dma_map.h"

namespace NSCam {
namespace camsys {
namespace utility {

CamDataReceiver::CamDataReceiver() = default;
CamDataReceiver::~CamDataReceiver() = default;

CamDataReceiver::Status CamDataReceiver::config(const CamDataCfg& cfg) {
  MY_LOGD("%s +", __func__);
  std::lock_guard lock(mMtx);
  if (mStage != Stage::stop) {
    return Status::FAIL;
  }

  mpCamController = camctrl::ICamController::createInstance();
  if (mpCamController == nullptr) {
    return Status::FAIL;
  }
  auto&& pCamsysSensorInfoHelper
      = NSCam::utility::ICamsysSensorInfoHelper::getInstance();
  if (pCamsysSensorInfoHelper == nullptr) {
    return Status::FAIL;
  }
  {
    using camsys::camcoordinator::P1ConfigureParams;
    using camsys::camcoordinator::StreamInfo;
    using camsys::camcoordinator::SensorInfo;
    auto pConfigParams = std::make_shared<P1ConfigureParams>();
    pConfigParams->sensorSetting = std::make_shared<SensorInfo>();
    auto& sensorSetting = *pConfigParams->sensorSetting;
    sensorSetting.sensorId = cfg.openId;
    sensorSetting.scenario = cfg.scenario;
    pCamsysSensorInfoHelper->getSensorSize(
        cfg.openId, cfg.scenario, sensorSetting.size);
    int32_t fps = 0;
    pCamsysSensorInfoHelper->getSensorFps(
        cfg.openId, cfg.scenario, fps);
    sensorSetting.fps = fps;
    pConfigParams->privateNodeEnableList = 0;
    auto& streamInfoMap = pConfigParams->vStreamInfoList;
    for (const auto& [portId, imageInfo] : cfg.imageInfoMap) {
      auto pStreamInfo = std::make_shared<StreamInfo>();
      pStreamInfo->size = imageInfo.size;
      pStreamInfo->format = imageInfo.format;
      pStreamInfo->stride = imageInfo.stride;
      streamInfoMap.emplace(portId, std::move(pStreamInfo));
    }
    camsys::camcoordinator::AgentParams agentParams;
    agentParams.p1ParamsContainer[cfg.openId][cfg.scenario] =
        std::move(pConfigParams);
    agentParams.defaultModeMap.emplace(cfg.openId, cfg.scenario);
    agentParams.bNoCamsys = true;
    auto agentKey = camsys::camctrl::ICamController::registerForAgentKey(
        agentParams);
    mpCamController->setupAgent(agentKey);
  }
  {
    camctrl::CamCtrlParam param;
    param.mOpenId = cfg.openId;
    param.mMode = static_cast<std::uint32_t>(
        camsys::camctrl::CAM_CTRL_MODE_SIMPLE);
    mpCamController->open(param);
  }
  mpCamController->init(camctrl::CamCtrlInit{});
  {
    camctrl::CamCtrlCfg cfg;
    cfg.mwpNotify = weak_from_this();
    mpCamController->config(cfg);
  }
  mStage = Stage::config;
  MY_LOGD("%s -", __func__);
  return Status::OK;
}

CamDataReceiver::Status CamDataReceiver::start() {
  MY_LOGD("%s +", __func__);
  std::lock_guard lock(mMtx);
  if (mStage != Stage::config) {
    MY_LOGW("not config yet");
    return Status::FAIL;
  }
  mpCamController->start(camctrl::CamCtrlStart{});
  {
    std::lock_guard l(mJobQueueMtx);
    mIsDequeueDone = false;
  }
  mStage = Stage::start;
  MY_LOGD("%s -", __func__);
  return Status::OK;
}

CamDataReceiver::Status CamDataReceiver::stop() {
  MY_LOGD("%s +", __func__);
  std::lock_guard lock(mMtx);
  if (mStage != Stage::start) {
    MY_LOGD("not start yet");
  }

  mpCamController->stop(camctrl::CamCtrlStop{});
  {
    std::lock_guard l(mJobQueueMtx);
    mIsDequeueDone = true;
  }
  mJobQueueCV.notify_one();
  mpCamController->uninit();
  mpCamController->close();
  {
    std::lock_guard lock(mJobQueueMtx);
    mJobQueue.clear();
  }
  mStage = Stage::stop;
  MY_LOGD("%s -", __func__);
  return Status::OK;
}

CamDataReceiver::Status CamDataReceiver::enqueue(
    const std::shared_ptr<CamDataJob>& pJob) {
  if ([this]() { std::lock_guard lock(mMtx); return mStage; }()
      != Stage::start) {
    MY_LOGW("not start yet");
    return Status::FAIL;
  }
  if (pJob == nullptr) {
    MY_LOGW("enqueue null job");
    return Status::FAIL;
  }
  auto frameNo = pJob->frameNo;
  auto spJobber = camsys::camctrl::ICamCtrlJobber::createJobber();
  auto spJob = std::make_shared<camsys::camctrl::CamCtrlJob>(frameNo);
  spJob->mFrameSet = std::vector<MINT32>{static_cast<MINT32>(frameNo)};
  for (const auto& [portId, pImageBuffer] : pJob->bufferMap) {
    if (pImageBuffer == nullptr) {
      continue;
    }
    pipemgr::isp7::DataInfo info;
    info.id = p1dma::mapStreamPort(portId);
    info.img_buf = pImageBuffer.get();
    info.dst_size = pImageBuffer->getImgSize();
    info.crop_region = MRect(MPoint(0, 0), info.dst_size);
    spJob->mInfoSet.push_back(std::move(info));
  }
  spJobber->assign(spJob);
  spJobber->releaseJobUnlock(spJob);
  // preEnQ
  if (mpCamController->preEnQ(spJobber)) {
    std::lock_guard lock(mJobQueueMtx);
    mJobQueue.emplace_back(pJob);
  } else {
    MY_LOGE("preEnQ fail");
    return Status::FAIL;
  }
  return Status::OK;
}

std::shared_ptr<CamDataReceiver::CamDataJob> CamDataReceiver::dequeue() {
  if ([this]() { std::lock_guard lock(mMtx); return mStage; }()
      != Stage::start) {
    MY_LOGW("not start yet");
    return {};
  }
  {
    std::unique_lock l(mJobQueueMtx);
    mJobQueueCV.wait(l,
        [this]() { return (!mJobQueue.empty() && mJobQueue.front()->isDone)
        || mIsDequeueDone; });
    if (!mJobQueue.empty() && mJobQueue.front()->isDone) {
      auto pJob = std::move(mJobQueue.front());
      mJobQueue.pop_front();
      return pJob;
    } else {
      MY_LOGW("already stopped");
      return {};
    }
  }
}

void CamDataReceiver::dequeSubmission(
    std::shared_ptr<camctrl::ICamCtrlJobber>& spJobber) {
  if (spJobber == nullptr) {
    MY_LOGW("spJobber == nullptr");
    return;
  }
  std::uint32_t frameNo = spJobber->id();
  {
    std::lock_guard lock(mJobQueueMtx);
    if (auto it = std::find_if(mJobQueue.begin(), mJobQueue.end(),
          [frameNo](const auto& pJob) { return pJob->frameNo == frameNo; });
        it != mJobQueue.end()) {
      (*it)->isDone = true;
    } else {
      MY_LOGE("no frameNo:%" PRIu32 " in queue", frameNo);
      return;
    }
  }
  mJobQueueCV.notify_one();
}

}  // namespace utility

// static
std::shared_ptr<ICamDataReceiver> ICamDataReceiver::create() {
  return std::make_shared<utility::CamDataReceiver>();
}

}  // namespace camsys
}  // namespace NSCam
