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

#ifndef HW_EXTERNAL_MOCKEXTERNALISP_H_
#define HW_EXTERNAL_MOCKEXTERNALISP_H_

#include <stdint.h>

#include <mtkcam-core/hw/external/IExternalIsp.h>

#include <memory>

namespace NSCam {
namespace external {

class MockExternalIsp : public IExternalIsp {
 public:
  void startService() override;
  bool open(uint32_t cameraId) override;
  bool close(uint32_t cameraId) override;
  bool initPipeline(
    const ConfigParams& rParams, uint32_t cameraId) override;
  bool deinitPipeline(uint32_t cameraId) override;
  bool waitSensorStreamOn(uint32_t cameraId, int32_t sensorMode) override;
  bool waitIspStreamOff(uint32_t cameraId) override;
  void prepareCmdParams(
    uint32_t cameraId, uint32_t requestId, std::shared_ptr<FrameJob>& job)
    override;
  bool sendCmdParams(uint32_t cameraId, uint32_t requestId) override;
  void prepare3aResult(
    uint32_t cameraId, uint32_t requestId,
    mtk_3a_result* p_hal3a_setting,
    mtk_cam_custom_3a_setting* custom_setting) override;
  bool send3aResult(
    camsys::pipemgr::isp7::SensorId sensorId, int64_t jobId,
    const camsys::pipemgr::isp7::SensorPipeJob& job) override;
  bool send3aResult(
    uint32_t cameraId,
    const camsys::pipemgr::isp7::SensorPipeJob& job) override;
  bool parseCompactedStats(
    uint32_t requestId, uint32_t buffersize,
    void* bufferAddr, aaa_stat_raw_data* raw_stats) override;
  void getIspResult(
    uint32_t cameraId, uint32_t requestId, IspDataResult& ispData) override;
  void InitStatsParser(uint32_t cameraId,
      const stt_init_info& stt_init_info, void* caller) override;
  void UninitStatsParser(uint32_t cameraId) override;
  bool StartStatsParser(uint32_t cameraId,
      const stt_start_info& stt_start_info) override;
  bool StopStatsParser(uint32_t cameraId,
      const stt_stop_info& stt_stop_info) override;
  bool ConfigStatsParser(uint32_t cameraId,
      const stt_config_info& stt_config_info) override;
  bool SetExplorerStatsPtr(uint32_t cameraId, void* pStatBuf,
      uint32_t dataSize) override;
  bool CalculateExplorerStats(uint32_t cameraId, uint64_t requestId,
      const stt_calc_info& stt_calc_info, bool skipParse,
      aaa_stat_raw_data* out_raw_stat) override;
  void SDIO(const camsys::pipemgr::isp7::SensorPipeJob& job) override;
  bool isJobAccepted(uint64_t requestId) override;
  int32_t queryAdditionalBufDepth(uint32_t cameraId) override;
  void flush(int32_t option) override;
  void sensorStreamOffDone(uint32_t cameraId) override;
  void triggerExplorerStreamCtrl(
    uint32_t cameraId, uint32_t sensorMode) override;
};

}  // namespace external
}  // namespace NSCam

#endif  // HW_EXTERNAL_MOCKEXTERNALISP_H_
