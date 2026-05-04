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

#define LOG_TAG "MtkCam/PipelineDeployment"

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/utils/Log.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7s/PipelineDeployment.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7s/StringProvider.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7s/ISPVersionAdaptor.h>

#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/IPipeMgr.h>

#include <algorithm>
#include <memory>
#include <string>
#include <utility>
#include <vector>

CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPEMGR_BASIC)

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

/**
 * Retrieve pure m2m pipeline deployment id
 *
 * @return the pure m2m pipeline deployment id
 */
int32_t PipelineDeployment::getM2mId() const {
  return m2mId_;
}

/**
 * Retrieve the raw resource information
 *
 * @return the raw resource information of the pipelineDeployment
 */
RawResourceV2 PipelineDeployment::getRawResourceV2() const {
  return rawResourceV2_;
}

/**
 * Retrieve pipeline deployment unique id
 *
 * @return the pipeline deployment unique id
 */
uint32_t PipelineDeployment::getUid() const {
  return uniqueId_;
}

/**
 * Retrieve sensor id the pipeline it binds to
 *
 * @return the sensor id
 */
uint32_t PipelineDeployment::getSensorId() const {
  return sensorId_;
}

/**
 * Retrieve channel id the pipeline it binds to
 *
 * @return the channel id
 */
ChannelId PipelineDeployment::getChannelId(void) const {
  return channelId_;
}

/**
 * Retrieve current sensor configuration of the pipeline deployment
 *
 * @return current sensor configuration
 */
SensorInfo& PipelineDeployment::getSensorInfo() {
  return sensorInfo_;
}

/**
 * Retrieve current RawPipe source sensor configuration of the
 * pipeline deployment
 *
 * @return current sensor configuration
 */
SensorInfo& PipelineDeployment::getSourceSensorInfo() {
  return sourceSensorInfo_;
}

/**
 * Retrieve current DMA relevant configuration of the pipeline deployment
 *
 * @return a list of current DMA configuration
 */
std::vector<StreamInfo>& PipelineDeployment::getStreamInfo() {
  return streamInfo_;
}

/**
 * Retrieve current engine type preference
 *
 * @return current bit-masked engine type preference
 */
EngineType PipelineDeployment::getEngineType() const {
  return engineType_;
}

std::pair<uint8_t, uint8_t> PipelineDeployment::getRawNum() const {
  LOGW("deprecated IPipelineDeployment API(%s)", __FUNCTION__);
  return {0, 0};
}

uint8_t PipelineDeployment::getRawUsedNum() const {
  LOGW("deprecated IPipelineDeployment API(%s)", __FUNCTION__);
  return 0;
}

/**
 * Retrieve current binary split on/off of the pipeline deployment
 *
 * @return current binary split on/off
 */
int PipelineDeployment::getBinSwitch() const {
  return binSwitch_;
}

/**
 * Retrieve current frontal resizer ratio of this pipeline deployment
 *
 * @return current frontal resizer ration
 */
uint32_t PipelineDeployment::getFrzRatio() const {
  LOGW("deprecated IPipelineDeployment API(%s)", __FUNCTION__);
  return FRZ_RATIO_AUTO;
}

/**
 * Retrieve current PDE module setting and information
 *
 * @return current PDE module state information
 */
PDEInfo& PipelineDeployment::getPDEUsage() {
  return pdeInfo_;
}

/**
 * Retrieve current FPS of this M2M pipeline deployment
 *
 * @return current M2M frame rate
 */
uint32_t PipelineDeployment::getM2mFps() const {
  return m2mFps_;
}

/**
 * set pure m2m pipeline deployment id
 *
 * @param[in] mid: m2m id
 */
void PipelineDeployment::setM2mId(int32_t mid) {
  m2mId_ = mid;
}

/**
 * set pipeline deployment unique id
 *
 * @param[in] uid: unique id
 */
void PipelineDeployment::setUid(uint32_t uid) {
  uniqueId_ = uid;
}

/**
 * Retrieve current resource strategy of the pipeline deployment
 *
 * @return current resource strategy
 */
ResourceStrategy PipelineDeployment::getResourceStrategy() const {
  LOGW("deprecated IPipelineDeployment API(%s)", __FUNCTION__);
  return STRAT_DEFAULT;
}

PixelMode PipelineDeployment::getPixelMode() const {
  return PixelMode(rawResourceV2_.raw_pixel_mode);
}

uint64_t PipelineDeployment::getBufferedPixelRate() const {
  LOGW("deprecated IPipelineDeployment API(%s)", __FUNCTION__);
  return 0;
}

/**
 * Retrieve current pipeline schema of the pipeline deployment
 *
 * @return current pipeline schema
 */
uint32_t PipelineDeployment::getPipelineSchema() const {
  return pipelineSchema_;
}

/**
 * Retrieve current kernel working buffer size of the pipeline deployment
 *
 * @return current kernel working buffer size
 */
uint64_t PipelineDeployment::getKernelWorkingBufferSize() const {
  return kernelWorkingBufferSize_;
}

/**
 * Retrieve current dynamic meta params of the pipeline deployment
 *
 * @return current dynamic meta params
 */
DynamicMetaParams& PipelineDeployment::getDynamicMetaParams() {
  return dynamicMetaParams_;
}

/**
 * Setup snesor relevant configuration to the pipeline deployment (must)
 *
 * @param[in] info: sensor configuration
 */
void PipelineDeployment::setSensor(const SensorInfo& info) {
  sensorInfo_ = info;
  sensorId_ = info.id;
}

/**
 * Setup RawPipe source sensor relevant configuration to the
 * pipeline deployment
 *
 * @param[in] info: sensor configuration
 */
void PipelineDeployment::setSourceSensor(const SensorInfo& info) {
  sourceSensorInfo_ = info;
}

/**
 * Setup DMA relevant configuration of the pipeline deployment (must)
 *
 * @param[in] info: a list that stores each DMA configuration
 */
void PipelineDeployment::setStream(const std::vector<StreamInfo>& info) {
  streamInfo_ = info;

  // NOTE: in order to conform with the camsys's format negotiation protocol,
  // we sort the stream information set by node id in non-descending order.
  std::sort(streamInfo_.begin(), streamInfo_.end(),
    [](auto&& lhs, auto&& rhs) { return lhs.nodeId < rhs.nodeId; });
}

/**
 * Setup engine type preference of this pipeline deployment to use (optional)
 *
 * The engine type can be presented in a bit-masked integer.
 * For example, (1<<RAW) | (1<<MRAW) means preference to use 1 x RAW + 1 x MRAW.
 *
 * Default type is RAW only.
 *
 * @param[in] type: bit-masked engine type
 */
void PipelineDeployment::setEngine(EngineType type) {
  engineType_ = type;

  // raw engine use 'CHANNEL_ID_IMG0' only
  if (engineType_ == RAW)
    channelId_ = CHANNEL_ID_IMG0;
}

/**
 * Setup channel id preference of this pipeline deployment to use (optional)
 *
 * @param[in] channelId: refer to channel id definition
 */
void PipelineDeployment::setChannelId(ChannelId channelId) {
  channelId_ = channelId;
}

void PipelineDeployment::setRawNum(
  uint8_t min __attribute__((unused)),
  uint8_t max __attribute__((unused))) {
  LOGW("deprecated IPipelineDeployment API(%s)", __FUNCTION__);
}

/**
 * Setup binary split of this pipeline deployment (optional)
 *
 * @param[in] sw: binary split on/off
 */
void PipelineDeployment::setBinSwitch(int sw) {
  binSwitch_ = sw;
}

void PipelineDeployment::setFrzRatio(uint32_t ratio __attribute__((unused))) {
  LOGW("deprecated IPipelineDeployment API(%s)", __FUNCTION__);
}

/**
 * Setup PDE module information of this pipeline deployment (optional)
 *
 * @param[in] pdeInfo: PDE module information
 */
void PipelineDeployment::setPDEUsage(PDEInfo pdeInfo) {
  pdeInfo_ = pdeInfo;
}

/**
 * Setup FPS of this M2M pipeline deployment (optional)
 *
 * @param[in] usage: M2M process frame rate
 */
void PipelineDeployment::setM2mFps(uint32_t fps) {
  m2mFps_ = fps;
}

void PipelineDeployment::setResourceStrategy(
  const ResourceStrategy strategy __attribute__((unused))) {
  LOGW("deprecated IPipelineDeployment API(%s), do nothing", __FUNCTION__);
}

void PipelineDeployment::setPixelMode(const PixelMode mode) {
  rawResourceV2_.raw_pixel_mode = mode;
}

/**
 * Setup the pipeline schema of this pipeline deployment (optional)
 * NOTE: The default pipeline schema is
 * (PipelineSchema::IMAGER | PipelineSchema::AP_MIPI_DATA_RAW).
 *
 * @param[in] schema: pipeline schema
 */
void PipelineDeployment::setPipelineSchema(uint32_t schema) {
  pipelineSchema_ = schema;
}

/**
 * Setup camsys's kernel driver raw resource information to the pipeline
 * deployment
 *
 * @param[in] resource: raw resource information
 */
void PipelineDeployment::setRawResourceV2(const RawResourceV2& resource) {
  rawResourceV2_ = resource;
}

/**
 * Setup kernel working buffer size to the pipeline deployment
 *
 * @param[in] size: kernel working buffer size
 */
void PipelineDeployment::setKernelWorkingBufferSize(const uint64_t size) {
  kernelWorkingBufferSize_ = size;
}

/**
 * Setup dynamic meta params to the pipeline deployment
 *
 * @param[in] size: dynamic meta params
 */
void PipelineDeployment::setDynamicMetaParams(const DynamicMetaParams& params) {
  dynamicMetaParams_ = params;
}

std::shared_ptr<PipelineDeployment> PipelineDeployment::dyna_cast() {
  return shared_from_this();
}

void PipelineDeployment::setBufferedPixelRate(
  const uint64_t rate __attribute__((unused))) {
  LOGW("deprecated IPipelineDeployment API(%s)", __FUNCTION__);
}

/**
 * Check if the deployment is set to keep-no-change
 * Only useful for configure() operation.
 *
 * Because configure() is normally going to change to a whole new pipeline
 * deployment, one must call keep() if the deployment is just a snapshot and
 * don't want to affect running/streaming pipeline.
 *
 * @return true or false
 */
bool PipelineDeployment::isKeep() {
  return keepNoConfig_;
}

/**
 * Raise to keep the pipeline not to configure to driver
 */
void PipelineDeployment::keep() {
  keepNoConfig_ = true;
}

/**
 * dump pipeline deployment information
 */
void PipelineDeployment::dump() {
  // uninitialized pipelineDeployment should not be dumped
  if (getSensorId() == NO_SENSOR && getM2mId() < 0)
    return;

  std::string msg;

  msg.append("sensorId(").append(std::to_string(getSensorId()));
  msg.append(") channelId(").append(std::to_string(getChannelId()));
  msg.append(") isKeep(").append(isKeep() ? "yes" : "no");
  msg.append(") ");

  std::string title;
  title.append("[").append(std::to_string(uniqueId_)).append("]");

  // sensor information
  const SensorInfo& sensorInfo(getSensorId() == NO_SENSOR ?
                               getSourceSensorInfo() : getSensorInfo());
  msg.append("sensorMode(").append(
    StringProvider::toString(sensorInfo.sensorMode));
  msg.append(") sensorBypass(").append(sensorInfo.bypass ? "yes" : "no")
     .append(") size(")
     .append(std::to_string(sensorInfo.size.w))
     .append("x")
     .append(std::to_string(sensorInfo.size.h))
     .append(") scenario(")
     .append(std::to_string(sensorInfo.sensorScenario))
     .append(") worstScenario(")
     .append(std::to_string(sensorInfo.worstSensorScenario))
     .append(") fps(").append(std::to_string(sensorInfo.fps))
     .append(") batchNum(").append(std::to_string(sensorInfo.batchNum))
     .append(") hsf_en(").append(std::to_string(sensorInfo.hsf_en))
     .append(") mstream(")
     .append(StringProvider::toString(sensorInfo.mstreamMode))
     .append(") hardwareMode(")
     .append(StringProvider::toString(sensorInfo.hwMode))
     .append(") ");

  if (!sensorInfo.seamlessScenarios.empty()) {
    msg.append("seamlessScenarios( ");
    for (const auto& item : sensorInfo.seamlessScenarios)
    msg.append(std::to_string(item)).append(" ");
    msg.append(") ");
  }

  // PD engine
  const auto pdeInfo = getPDEUsage();
  if (pdeInfo.supported) {
    msg.append("PDE: support/pdo/pdi/offset/metacfg/meta0:")
       .append(std::to_string(pdeInfo.supported))
       .append("/")
       .append(std::to_string(pdeInfo.pdo_max_size))
       .append("/")
       .append(std::to_string(pdeInfo.pdi_max_size))
       .append("/")
       .append(std::to_string(pdeInfo.table_offset))
       .append("/")
       .append(std::to_string(pdeInfo.meta_cfg_size))
       .append("/")
       .append(std::to_string(pdeInfo.meta_0_size));
  }

  // source part dump
  LOGD("%s-SRC %s", title.c_str(), msg.c_str());

  // hardware engine
  const uint32_t pipelineSchema = getPipelineSchema();
  const auto& streamInfo(getStreamInfo());

  std::ostringstream ss;
    ss << "0x" << std::hex << pipelineSchema;
  msg.clear();
  msg.append("engine(").append(StringProvider::toString(getEngineType()))
     .append(") bin(").append(std::to_string(getBinSwitch()))
     .append(") schema(").append(ss.str())
     .append(") streamInfo size(").append(std::to_string(streamInfo.size()))
     .append(") kwBufferSize(").append(std::to_string(kernelWorkingBufferSize_))
     .append(") ").append(StringProvider::toString(
                          ISPVersionAdaptor::toISP(rawResourceV2_.scen)));

  // engine part dump
  LOGD("%s-EGN %s", title.c_str(), msg.c_str());

  // stream information
  const int32_t num_line = 900;  // for printing
  if (!streamInfo.empty()) {
    msg.clear();
    for (const auto& info : streamInfo) {
      msg.append(std::to_string(info.nodeId))
         .append("/").append(StringProvider::toString(info.nodeId))
         .append(": imageFormat(").append(std::to_string(info.imageFormat))
         .append(") rawFormat(").append(std::to_string(info.rawFormat))
         .append(") size(").append(std::to_string(info.size.w))
         .append("x").append(std::to_string(info.size.h))
         .append(") stride(").append(std::to_string(info.stride))
         .append(") sizeImage(").append(std::to_string(info.sizeImage))
         .append(") | ");
      if (msg.length() > num_line) {  // format part dump
        LOGD("%s-FMT %s", title.c_str(), msg.c_str());
        msg.clear();
      }
    }
    if (!msg.empty())  // format part dump
      LOGD("%s-FMT %s", title.c_str(), msg.c_str());
  }
}

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam
