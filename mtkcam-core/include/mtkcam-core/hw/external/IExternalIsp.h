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

#ifndef INCLUDE_MTKCAM_CORE_HW_EXTERNAL_IEXTERNALISP_H_
#define INCLUDE_MTKCAM_CORE_HW_EXTERNAL_IEXTERNALISP_H_

#include <stdint.h>

#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/PipeConfig.h>

#include <memory>

#include "mtkcam-interfaces/hw/external/ExternalIspDefs.h"
#include "mtkcam-interfaces/hw/external/ExternalIsp3ADefs.h"
#include "mtkcam-interfaces/pipeline/hwnode/P1Node.h"

class mtk_cam_custom_3a_setting;
class aaa_stat_raw_data;
class stt_init_info;
class stt_start_info;
class stt_stop_info;
class stt_config_info;
class stt_calc_info;

namespace mtk {
namespace hal3a {
namespace v1_0 {
class mtk_3a_result;
}  // namespace v1_0
}  // namespace hal3a
}  // namespace mtk

namespace NSCam {
namespace camsys {
namespace pipemgr {
struct SensorPipeJob;
}  // namespace pipemgr
}  // namespace camsys

namespace v3 {
namespace pipeline {
namespace NSP1Node {
class FrameJob;
}  // namespace NSP1Node
}  // namespace pipeline
}  // namespace v3

namespace external {

using v3::pipeline::NSP1Node::FrameJob;
using mtk::hal3a::v1_0::mtk_3a_result;
using ConfigParams = v3::pipeline::P1Node::ConfigParams;

// ExternalIsp provides dynamic linking mechanism that load a
// shared library implementing the IExternalIsp interface.
class IExternalIsp {
 public:
  virtual ~IExternalIsp() = default;
  /**
   * Load externalIsp module.
   *
   * @return successful if the externalIsp module exists.
   * Otherwise return nullptr.
   * The module is only loaded for the first invocation for the same process.
   */
  static IExternalIsp* loadModule();

  /**
   * A convenience helper that is semantic equivalence to
   * the statement IExternalIsp::loadModule() != nullptr
   */
  static bool isExternalIspSupported();

  /**
   * Register service when the camera hal server process starts.
   */
  virtual void startService() = 0;

  /**
   * Power on the external ISP.
   *
   * @param[in] cameraId: the physical cameraId which is opened by
   * the camera hal server.
   */
  virtual bool open(uint32_t cameraId) = 0;

  /**
   * Power off the external ISP.
   *
   * @param[in] cameraId: the physical cameraId which is opened by
   * the camera hal server.
   */
  virtual bool close(uint32_t cameraId) = 0;

  virtual bool initPipeline(
    const ConfigParams& rParams, uint32_t cameraId) = 0;
  virtual bool deinitPipeline(uint32_t cameraId) = 0;

  virtual bool waitSensorStreamOn(uint32_t cameraId, int32_t sensorMode) = 0;

  virtual bool waitIspStreamOff(uint32_t cameraId) = 0;

  virtual void prepareCmdParams(
    uint32_t cameraId, uint32_t requestId, std::shared_ptr<FrameJob>& job) = 0;

  virtual bool sendCmdParams(uint32_t cameraId, uint32_t requestId) = 0;

  virtual void prepare3aResult(
    uint32_t cameraId, uint32_t requestId,
    mtk_3a_result* p_hal3a_setting,
    mtk_cam_custom_3a_setting* custom_setting) = 0;

  /**
   * send 3A result to external ISP
   * @version ISP7
   * @deprecated since ISP7S
   */
  virtual bool send3aResult(
    camsys::pipemgr::isp7::SensorId sensorId, int64_t jobId,
    const camsys::pipemgr::isp7::SensorPipeJob& job) = 0;
  /**
   * send 3A result to external ISP
   * @version ISP7S
   */
  virtual bool send3aResult(
    uint32_t cameraId, const camsys::pipemgr::isp7::SensorPipeJob& job) = 0;

  virtual bool parseCompactedStats(
    uint32_t requestId, uint32_t buffersize,
    void* bufferAddr, aaa_stat_raw_data* raw_stats) = 0;

  virtual void getIspResult(
    uint32_t cameraId, uint32_t requestId, IspDataResult& ispData) = 0;

  /*
   *this function is used to init explorer stats parser
   *input:
   *   physical cameraId, ExplorerEngine interface, stt init Info, and caller
   *output:
   *   none
   */
  virtual void InitStatsParser(uint32_t cameraId,
      const stt_init_info& stt_init_info, void* caller) = 0;
  /*
   *this function is used to uninit explorer stats parser
   *input:
   *   physical cameraId
   *output:
   *   none
   */
  virtual void UninitStatsParser(uint32_t cameraId) = 0;
  /*
   *this function is used to start explorer stats parser
   *input:
   *   physical cameraId, stt start info
   *output:
   *   none
   */
  virtual bool StartStatsParser(uint32_t cameraId,
      const stt_start_info& stt_start_info) = 0;
  /*
   *this function is used to stop explorer stats parser
   *input:
   *   physical cameraId, stt stop info
   *output:
   *   none
   */
  virtual bool StopStatsParser(uint32_t cameraId,
      const stt_stop_info& stt_stop_info) = 0;
  /*
   *this function is used to config explorer stats parser
   *input:
   *   physical cameraId, stt config info
   *output:
   *   none
   */
  virtual bool ConfigStatsParser(uint32_t cameraId,
      const stt_config_info& stt_config_info) = 0;
  /*
   *this function is used to set explorer stats raw ptr
   *input:
   *   physical cameraId, raw ptr and buffer size
   *output:
   *   none
   */
  virtual bool SetExplorerStatsPtr(uint32_t cameraId, void* pStatBuf,
      uint32_t dataSize) = 0;
  /*
   *this function is used to calculate explorer stats and trasnform into custom stats structure
   *input:
   *   physical cameraId, request Id, calc info and whether skipparse or not
   *output:
   *   out_raw_stat
   */
  virtual bool CalculateExplorerStats(uint32_t cameraId, uint64_t requestId,
      const stt_calc_info& stt_calc_info, bool skipParse,
      aaa_stat_raw_data* out_raw_stat) = 0;

  virtual bool isJobAccepted(uint64_t requestId) = 0;
  virtual int32_t queryAdditionalBufDepth(uint32_t cameraId) = 0;
  virtual void flush(int32_t option) = 0;
  virtual void sensorStreamOffDone(uint32_t cameraId) = 0;

  /**
   * trigger external ISP to stream
   * @version ISP7S
   */
  virtual void triggerExplorerStreamCtrl(
    uint32_t cameraId, uint32_t sensorMode) = 0;
};

}  // namespace external
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_HW_EXTERNAL_IEXTERNALISP_H_
