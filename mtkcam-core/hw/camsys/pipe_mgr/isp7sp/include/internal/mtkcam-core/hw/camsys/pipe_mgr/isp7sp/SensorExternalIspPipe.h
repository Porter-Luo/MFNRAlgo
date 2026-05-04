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

#ifndef HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_SENSOREXTERNALISPPIPE_H_
#define HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_SENSOREXTERNALISPPIPE_H_

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/PipeMgr.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/SensorPipe.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/Types.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/Error.h>
#include <mtkcam-core/hw/external/ExternalIspEventListener.h>

#include <stdint.h>
#include <memory>
#include <queue>
#include <utility>

namespace NSCam {
namespace external {
class IExternalIsp;
}  // namespace external
namespace camsys {
namespace pipemgr {
namespace isp7 {

class SensorExternalIspPipe final : public SensorPipe {
 public:
  SensorExternalIspPipe(
      isp7::SensorId sensorId, int32_t openId,
      SensorToSensorInterfacePair sensorToSeninf,
      std::shared_ptr<PipeMgr> pipeMgr);
  SensorExternalIspPipe(SensorExternalIspPipe&& sensorPipe);
  ~SensorExternalIspPipe();

  /**
   * ISensorPipe
   */
  int32_t startSensor(SENSOR_STREAM_MODE mode) override;
  int32_t stopSensor(SENSOR_STREAM_MODE mode) override;
  int32_t start(std::shared_ptr<IEventListener> listener,
                std::shared_ptr<SensorPipeJobListener_T> jobListener) override;
  int32_t stop(StopOption opt = RELEASE_ALL) override;
  int32_t enque(SensorPipeJob& job,
                std::unique_ptr<IRequestLicense>&& requestLicense) override;

 private:
  void handleSensorTriggered(const mtk_cam_event_sensor_trigger& event);
  void handleExtIspCamsysReady();

  class ExtIspEventListenerImpl final
    : public ::NSCam::external::ExternalIspEventListener {
   public:
      explicit ExtIspEventListenerImpl(SensorExternalIspPipe& parent);
      ~ExtIspEventListenerImpl() = default;

      void onSensorTriggered(
        const mtk_cam_event_sensor_trigger& event) override;
      void onExtIspCamsysReady() override;

   private:
      SensorExternalIspPipe& parent_;
  };  // class ExtIspEventListenerImpl

  external::IExternalIsp* mExternalIsp;
  std::queue<std::pair<SensorPipeJob, std::unique_ptr<IRequestLicense>>> mJobQ;
  std::condition_variable mCV;
  mutable std::mutex mMtx;
  bool mStop = false;

  std::condition_variable mExtIspCamsysReadyCV;
  mutable std::mutex mExtIspCamsysReadyMtx;
  bool mExtIspCamsysReady = false;

  void task();

  // thread should be last member
  std::thread mThread = std::thread(&SensorExternalIspPipe::task, this);
  bool firstQueue = true;
};

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_SENSOREXTERNALISPPIPE_H_
