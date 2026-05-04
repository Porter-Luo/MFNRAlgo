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
#ifndef INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_ISENSORPIPE_H_
#define INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_ISENSORPIPE_H_

#include <stdint.h>

#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/Event.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/FrameJob.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/IRawPipe.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/IRequestLicenseOperator.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/PipeConfig.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/IPipeJobListener.h>

#include <mtkcam-interfaces/hw/camsys/pipe_mgr/PipeMgrDefs.h>

#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

using isp7::MetaFormat;
using isp7::mtk_sensor_driver_control;

typedef IPipeJobListener<SensorPipeJob&> SensorPipeJobListener_T;

class IEventListener;
class IRequestLicense;

enum SENSOR_STREAM_MODE : int32_t {
    SENSOR_STREAM_MODE_NORMAL = stream_mode::NORMAL_CAMERA,
    SENSOR_STREAM_MODE_AOV_REAL = stream_mode::AOV_REAL_SENSOR,
    SENSOR_STREAM_MODE_AOV_TEST = stream_mode::AOV_TEST_MODEL,
};

class ISensorPipe : public virtual IRequestLicenseOperator {
 public:
  virtual ~ISensorPipe() = default;

  virtual uint32_t getId() = 0;
  virtual int32_t startSensor(SENSOR_STREAM_MODE mode =
                              SENSOR_STREAM_MODE_NORMAL) = 0;
  virtual int32_t stopSensor(SENSOR_STREAM_MODE mode =
                             SENSOR_STREAM_MODE_NORMAL) = 0;
  virtual int32_t start() = 0;  // TO BE REMOVED
  virtual int32_t start(std::shared_ptr<IEventListener> listener,
            std::shared_ptr<SensorPipeJobListener_T> jobListener) = 0;
  virtual int32_t stop(StopOption opt = RELEASE_ALL) = 0;
  virtual int32_t setSensorControl(mtk_sensor_driver_control setting,
                                   int32_t requestFd = -1) = 0;
  virtual int32_t drain() = 0;
  virtual int32_t waitUntilDrain() = 0;
  virtual EPipeMgr signalLastEnqueDone() = 0;
  virtual EPipeMgr signalLastDequeDone() = 0;
  virtual int32_t enque(SensorPipeJob& job,
                        std::unique_ptr<IRequestLicense>&& requestLicense) = 0;
  virtual int32_t deque(SensorPipeJob& job) = 0;
  // TO BE REMOVED +++
  virtual bool waitSof(int64_t& message, SofEvent& event) = 0;
  virtual bool waitRequestDue(int64_t& message) = 0;
  virtual void signalSof(int64_t const& message) = 0;
  virtual void signalRequestDue(int64_t const& message) = 0;
  // TO BE REMOVED ---
  virtual int32_t queryCoreInputSize(uint32_t& width, uint32_t& height) = 0;
  virtual int32_t queryPixelMode(uint32_t& pixelMode) = 0;
  virtual void cleanBufferCache(uint64_t nodeIds) = 0;
};  // class ISensorPipe

class ISensorPipeProvider {
 public:
  virtual ~ISensorPipeProvider() = default;
  // openId is also known as cameraId, used by external isp only
  virtual std::shared_ptr<ISensorPipe> createSensorPipe(
      uint32_t sensorId,
      uint32_t pipelineSchema = SENSOR_RAW_PIPELINE,
      int32_t openId = -1) = 0;
  virtual void destroySensorPipe(
      uint32_t sensorId,
      uint32_t pipelineSchema = SENSOR_RAW_PIPELINE) = 0;
};  // ISensorPipeProvider

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_ISENSORPIPE_H_
