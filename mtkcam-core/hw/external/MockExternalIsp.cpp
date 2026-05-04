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

#define LOG_TAG "MtkCam/ExternalIspLoader"

#include <mtkcam-interfaces/utils/std/ULog.h>
#include "hw/external/MockExternalIsp.h"

extern "C" {
NSCam::external::MockExternalIsp externalIspInstance;
}

#define DEPTH_DEFAULT 0

#define LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)

CAM_ULOG_DECLARE_MODULE_ID(MOD_DRV_COMMON)

namespace NSCam {
namespace external {

void MockExternalIsp::startService() {
}
bool MockExternalIsp::open(uint32_t cameraId) {
  return true;
}
bool MockExternalIsp::close(uint32_t cameraId) {
  return true;
}
bool MockExternalIsp::initPipeline(
    const ConfigParams& rParams, uint32_t cameraId) {
  return true;
}
bool MockExternalIsp::deinitPipeline(uint32_t cameraId) {
  return true;
}
bool MockExternalIsp::waitSensorStreamOn(uint32_t cameraId,
                                         int32_t sensorMode) {
  return true;
}
bool MockExternalIsp::waitIspStreamOff(uint32_t cameraId) {
  return true;
}
void MockExternalIsp::prepareCmdParams(
    uint32_t cameraId, uint32_t requestId, std::shared_ptr<FrameJob>& job) {
}
bool MockExternalIsp::sendCmdParams(uint32_t cameraId, uint32_t requestId) {
  return true;
}
void MockExternalIsp::prepare3aResult(
    uint32_t cameraId, uint32_t requestId,
    mtk_3a_result* p_hal3a_setting,
    mtk_cam_custom_3a_setting* custom_setting) {
}
bool MockExternalIsp::send3aResult(
    camsys::pipemgr::isp7::SensorId sensorId, int64_t jobId,
    const camsys::pipemgr::isp7::SensorPipeJob& job) {
  return true;
}
bool MockExternalIsp::send3aResult(
    uint32_t cameraId,
    const camsys::pipemgr::isp7::SensorPipeJob& job) {
  return true;
}
bool MockExternalIsp::parseCompactedStats(
    uint32_t requestId, uint32_t buffersize,
    void* bufferAddr, aaa_stat_raw_data* raw_stats) {
  return true;
}
void MockExternalIsp::getIspResult(
    uint32_t cameraId, uint32_t requestId, IspDataResult& ispData) {
}
void MockExternalIsp::InitStatsParser(uint32_t cameraId,
    const stt_init_info& stt_init_info, void* caller) {
}
void MockExternalIsp::UninitStatsParser(uint32_t cameraId) {
}
bool MockExternalIsp::StartStatsParser(uint32_t cameraId,
    const stt_start_info& stt_start_info) {
  return true;
}
bool MockExternalIsp::StopStatsParser(uint32_t cameraId,
    const stt_stop_info& stt_stop_info) {
  return true;
}
bool MockExternalIsp::ConfigStatsParser(uint32_t cameraId,
    const stt_config_info& stt_config_info) {
  return true;
}
bool MockExternalIsp::SetExplorerStatsPtr(uint32_t cameraId, void* pStatBuf,
    uint32_t dataSize) {
  return true;
}
bool MockExternalIsp::CalculateExplorerStats(uint32_t cameraId,
    uint64_t requestId, const stt_calc_info& stt_calc_info, bool skipParse,
    aaa_stat_raw_data* out_raw_stat) {
  return true;
}
void MockExternalIsp::SDIO(const camsys::pipemgr::isp7::SensorPipeJob& job) {
}
bool MockExternalIsp::isJobAccepted(uint64_t requestId) {
  return true;
}
int32_t MockExternalIsp::queryAdditionalBufDepth(uint32_t cameraId) {
  return DEPTH_DEFAULT;
}
void MockExternalIsp::flush(int32_t option) {
}
void MockExternalIsp::sensorStreamOffDone(uint32_t cameraId) {
}

void MockExternalIsp::triggerExplorerStreamCtrl(
  uint32_t cameraId, uint32_t sensorMode) {
}

}  // namespace external
}  // namespace NSCam
