/*
 * Copyright (C) 2021 MediaTek Inc.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#define LOG_TAG "MtkCam/CamsysDeployment"

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/CamsysDeployment.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/utils/Log.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/PipelineDeployment.h>

#include <mtkcam-interfaces/utils/std/Trace.h>

#include <memory>
#include <string>
#include <vector>

CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPEMGR_BASIC)

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

CamsysDeployment::CamsysDeployment(uint32_t sensorAmount)
    : sensorAmount_(sensorAmount), uid_(0) {
}

CamsysDeployment::~CamsysDeployment() {
  DLOGD("%s", __FUNCTION__);
}

/**
 * Retrieve sensor total amount of this camsys deployment
 *
 * @return sensor amount
 */
uint32_t CamsysDeployment::getSensorAmount() const {
  return sensorAmount_;
}

/**
 * Retrieve total pipeline amount of this camsys deployment
 *
 * @return sensor amount
 */
uint32_t CamsysDeployment::getPipelineAmount() const {
  return pipelineDeployment_.size();
}

std::shared_ptr<CamsysDeployment> CamsysDeployment::dyna_cast() {
  std::shared_ptr<CamsysDeployment> camsysDeploy = shared_from_this();
  return camsysDeploy;
}

/**
 * dump camsys deployment information
 */
void CamsysDeployment::dump() {
  const auto& pipes = getPipelines();

  for (const auto& pipe : pipes) {
    pipe->dump();
  }
}

/**
 * sort pipeline deployments in camsys
 */
void CamsysDeployment::sort() {
  CAM_TRACE_CALL();

  auto& pipes = getPipelines();

  for (auto front = pipes.begin(); front != pipes.end() - 1; front++) {
    for (auto rear = front + 1; rear != pipes.end(); rear++) {
      if (((*front)->getSensorId() > (*rear)->getSensorId()) ||
          (((*front)->getSensorId() == (*rear)->getSensorId()) &&
         ((*front)->getChannelId() > (*rear)->getChannelId())))
        std::iter_swap(front, rear);
    }
  }
}

std::vector<std::shared_ptr<PipelineDeployment>>&
CamsysDeployment::getPipelines() {
  return pipelineDeployment_;
}

std::shared_ptr<IPipelineDeployment>
CamsysDeployment::getM2mPipeline(uint32_t mid) {
  std::shared_ptr<PipelineDeployment> pipeDeploy =
    searchM2mPipeline(mid);
  if (pipeDeploy)
    return pipeDeploy;

  // create a new one an d set it
  pipeDeploy = std::make_shared<PipelineDeployment>();
  pipeDeploy->setUid(uid_);
  uid_++;
  pipeDeploy->setM2mId(mid);

  CAM_ULOGM_ASSERT(userTid_ == 0 ||
                   userTid_ == static_cast<uint32_t>(gettid()),
                   "Address(%p): expect tid(%d) but get tid(%d) ",
                   this, userTid_.load(), static_cast<uint32_t>(gettid()));
  pipelineDeployment_.push_back(pipeDeploy);
  // sensor's source pad and seninf's sink pad would be set only by
  // CHANNEL_ID_IMG0 do sort to make sure this would be done first
  sort();

  return pipeDeploy;
}

std::shared_ptr<IPipelineDeployment>
CamsysDeployment::tryGetM2mPipeline(uint32_t mid) const {
  return searchM2mPipeline(mid);
}

/**
 * Retrieve specific pipeline from this camsys deployment by sensor id
 *
 * @param[in] sensorId: sensor id of the pipeline it binds to
 * @return the pipeline deployment
 */
std::shared_ptr<IPipelineDeployment> CamsysDeployment::getPipeline(
    uint32_t sensorId, uint32_t channelId) {
  std::shared_ptr<PipelineDeployment> pipeDeploy =
    searchPipeline(sensorId, channelId);
  if (pipeDeploy)
    return pipeDeploy;

  // create a new one of not find
  pipeDeploy = std::make_shared<PipelineDeployment>();
  pipeDeploy->setUid(uid_);
  uid_++;
  SensorInfo info = {};
  info.id = sensorId;
  pipeDeploy->setSensor(info);
  pipeDeploy->setChannelId(static_cast<ChannelId>(channelId));

  CAM_ULOGM_ASSERT(userTid_ == 0 ||
                   userTid_ == static_cast<uint32_t>(gettid()),
                   "Address(%p): expect tid(%d) but get tid(%d) ",
                   this, userTid_.load(), static_cast<uint32_t>(gettid()));
  pipelineDeployment_.push_back(pipeDeploy);
  // sensor's source pad and seninf's sink pad would be set only by
  // CHANNEL_ID_IMG0 do sort to make sure this would be done first
  sort();

  return pipeDeploy;
}

std::shared_ptr<IPipelineDeployment> CamsysDeployment::tryGetPipeline(
    uint32_t sensorId, uint32_t channelId) const {
  return searchPipeline(sensorId, channelId);
}

/**
 * Get the set of sensor pipeline in this camsys deployment
 *
 * @return: all sensor IDs
 */
std::vector<uint32_t> CamsysDeployment::getConfigureSensor() {
  sensorSet_.clear();

  for (auto const& pipeline : pipelineDeployment_) {
    uint32_t sensorId = pipeline->getSensorId();
    auto result = std::find(
      sensorSet_.begin(), sensorSet_.end(), sensorId);
    if (result == sensorSet_.end()) {
        sensorSet_.push_back(pipeline->getSensorId());
    }
  }
  return sensorSet_;
}

/**
 * Gathering information of each pipelineDeployment into a single string
 * Only contains basic information compared to dump()
 *
 * @return: string with information
 */
std::string CamsysDeployment::briefDump() {
  auto toStr = [](const auto& container) {
    std::string s;
    for (const auto& item : container) {
      s = s + std::to_string(item) + " ";
    }
    return s;
  };

  std::string ret;
  ret = ret + "SEN[" + toStr(sensorSet_) + "] PIPE[";

  const auto& pipes = getPipelines();

  for (const auto& pipe : pipes) {
    uint32_t sensorId = pipe->getSensorId();
    if (sensorId == NO_SENSOR)
      continue;

    ret = ret + " sen:" + std::to_string(sensorId) + "_chn:"
        + std::to_string(pipe->getChannelId()) + "_";

    if (pipe->isKeep()) {
      ret += "isKeep/";
      continue;
    }

    if (pipe->getStreamInfo().size() == 0) {
      ret += "sensorOnly/";
      continue;
    } else {
      ret += "stream:" + std::to_string(pipe->getStreamInfo().size()) + "/";
    }
  }
  ret += "]";
  return ret;
}

std::shared_ptr<PipelineDeployment>
CamsysDeployment::searchM2mPipeline(uint32_t mid) const {
  // try to find the target pipeline by m2mId
  for (auto& pipeline : pipelineDeployment_) {
    if (pipeline->getM2mId() == mid) {
      DLOGD("found pipeline mid:%d", mid);
      return pipeline;
    }
  }

  return nullptr;
}

/**
 * Retrieve specific pipeline from this camsys deployment by sensor id
 *
 * @param[in] sensorId: sensor id of the pipeline it binds to
 * @return the pipeline deployment
 */
std::shared_ptr<PipelineDeployment> CamsysDeployment::searchPipeline(
    uint32_t sensorId, uint32_t channelId)  const {

  for (auto& pipeline : pipelineDeployment_) {
    if (pipeline->getSensorId() == sensorId &&
        pipeline->getChannelId() == channelId) {
      DLOGD("found pipeline:%d", sensorId);
      return pipeline;
    }
  }

  return nullptr;
}

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam
