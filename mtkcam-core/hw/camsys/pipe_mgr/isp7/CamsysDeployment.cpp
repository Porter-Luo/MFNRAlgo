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

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7/CamsysDeployment.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/utils/Log.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7/PipelineDeployment.h>

#include <mtkcam-interfaces/utils/std/Trace.h>

#include <memory>
#include <vector>

CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPEMGR_BASIC)

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

CamsysDeployment::CamsysDeployment(uint32_t sensorAmount,
                                  uint32_t piplineAmount)
    : sensorAmount_(sensorAmount), pipelineAmount_(piplineAmount) {
}

CamsysDeployment::~CamsysDeployment() {
  LOGD("%s", __FUNCTION__);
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
  return pipelineAmount_;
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
    uint32_t sensorId = pipe->getSensorId();
    if (sensorId == NO_SENSOR)
      continue;

    pipe->dump();
  }
}

/**
 * sort pipeline deployments in camsys
 */
void CamsysDeployment::sort() {
  CAM_TRACE_CALL();

  auto& pipes = getPipelines();

  if (UNLIKELY(DynamicLog::level() > 0))
    dump();

  for (auto front = pipes.begin(); front != pipes.end() - 1; front++) {
    for (auto rear = front + 1; rear != pipes.end(); rear++) {
      if (((*front)->getSensorId() > (*rear)->getSensorId()) ||
          (((*front)->getSensorId() == (*rear)->getSensorId()) &&
         ((*front)->getChannelId() > (*rear)->getChannelId())))
        std::iter_swap(front, rear);
    }
  }

  if (UNLIKELY(DynamicLog::level() > 0))
    dump();
}

/**
 * Add a pipeline deployment to the camsys deployment
 *
 * @param[in] pipeline: the pipeline deployment class instance pointer
 */
void CamsysDeployment::addPipeline(
    std::shared_ptr<PipelineDeployment> const& pipeline) {
  if (pipelineDeployment_.size() == pipelineAmount_) {
    LOGW("pipeline deployment is full: %d, do nothing", pipelineAmount_);
    return;
  }

  auto result = std::find(
    sensorSet_.begin(), sensorSet_.end(), pipeline->getSensorId());
  if (result == sensorSet_.end()) {
      sensorSet_.push_back(pipeline->getSensorId());
  }

  pipelineDeployment_.push_back(pipeline);
}

std::vector<std::shared_ptr<PipelineDeployment>>&
CamsysDeployment::getPipelines() {
  return pipelineDeployment_;
}

std::shared_ptr<IPipelineDeployment>
CamsysDeployment::getM2mPipeline(uint32_t mid) {
  std::shared_ptr<PipelineDeployment> emptyPipe;

  for (auto& pipeline : pipelineDeployment_) {
    if (pipeline->getM2mId() == mid) {
      DLOGD("found pipeline mid:%d", mid);
      return pipeline;
    }
  }

  LOGE("Not found specific or any empty pipe !!!");
  return nullptr;
}

std::shared_ptr<IPipelineDeployment>
CamsysDeployment::tryGetM2mPipeline(uint32_t mid) const {
  // no implementation
  return nullptr;
}

/**
 * Retrieve specific pipeline from this camsys deployment by sensor id
 *
 * @param[in] sensorId: sensor id of the pipeline it binds to
 * @return the pipeline deployment
 */
std::shared_ptr<IPipelineDeployment> CamsysDeployment::getPipeline(
    uint32_t sensorId, uint32_t channelId) {
  std::shared_ptr<PipelineDeployment> emptyPipe;

  for (auto& pipeline : pipelineDeployment_) {
    if (pipeline->getSensorId() == sensorId &&
        pipeline->getChannelId() == channelId) {
      LOGV("found pipeline:%d", sensorId);
      return pipeline;
    } else if (pipeline->getSensorId() == NO_SENSOR &&
               pipeline->getChannelId() == CHANNEL_ID_UNKNOWN) {
      emptyPipe = pipeline;
    }
  }

  if (emptyPipe)
    return emptyPipe;

  LOGE("Not found specific or any empty pipe !!!");
  return nullptr;
}

std::shared_ptr<IPipelineDeployment> CamsysDeployment::tryGetPipeline(
    uint32_t sensorId, uint32_t channelId) const {
  // no implementation
  return nullptr;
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

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam
