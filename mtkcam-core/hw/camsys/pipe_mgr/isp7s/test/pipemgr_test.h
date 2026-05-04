/*
 * Copyright (C) 2020 MediaTek Inc.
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
#ifndef HW_CAMSYS_PIPE_MGR_ISP7S_TEST_PIPEMGR_TEST_H_
#define HW_CAMSYS_PIPE_MGR_ISP7S_TEST_PIPEMGR_TEST_H_

#define LOG_TAG "PipeMgrTest"
#define CAM_ULOG_MODULE_ID "MOD_ULOG"

#include <dlfcn.h>
#include <sys/mman.h>
#include <time.h>

#include <hw/utility/CamsysSensorInfoHelper.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/utils/Log.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/IPipeMgr.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/ImageFormatExt.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/PipeConfig.h>
#include <mtkcam-interfaces/def/UITypes.h>

#include <kd_imgsensor_define_v4l2_vnd.h>

#include <memory>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>
#include <condition_variable>

#include "gtest/gtest.h"
#include "linux/media-bus-format.h"
#include "linux/videodev2.h"

// TODO(MTK): define a meaningful MOD name
CAM_ULOG_DECLARE_MODULE_ID(MOD_PHASED_OUT)

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

/*======================================================================*/

enum State { negotiate, result, config };
enum PipeType { sensor, raw };
enum M2mType { notM2m, m2m };
enum Comparator { GE, EQ, NE };

struct p1_requestFD {
  std::unique_ptr<NSCam::camsys::pipemgr::isp7::IRequestLicense> license;
  bool in_use;
};

struct p1_requestFD_pool {
  std::vector<p1_requestFD> requestFDs;
  int requestFD_index;
  pthread_mutex_t request_lock;
};

/**
 * pipeline deployment to be configured
 *
 * @m2mType: specify whether the pipeline is m2m
 * @sensorId: sensor used by the pipeline
 * @rawId: raw pipe used by the pipeline
 * @byPassTryBuildNodes: nodes which not engage in tryBuild process but
 *    will be config
 * @value: expected control value
 */
struct pipelineDeplyment {
  M2mType m2mType;
  SensorId sensorId;
  int rawId;
  bool enPDE = false;

  EngineType engineType;
  SensorInfo sensorInfo;
  std::vector<StreamInfo> streamInfos;
  std::vector<NodeId> byPassTryBuildNodes;
  std::vector<std::vector<int>> imgoFdPools;
  std::vector<std::vector<std::shared_ptr<mcam::IImageBuffer>>>
    imgoMappedBufPools;
  uint32_t pipelineSchema = SENSOR_RAW_PIPELINE;
};

struct LiteralConstant {
  static constexpr int kHWBufferUsage = mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE;
  static constexpr int kSWBufferUsage =
      mcam::eBUFFER_USAGE_SW_READ_OFTEN | mcam::eBUFFER_USAGE_SW_WRITE_OFTEN;
  static constexpr int kHybridBufferUsage = kHWBufferUsage | kSWBufferUsage;
};  // struct LiteralConstant

class PipeMgrTest : public testing::Test {
 public:
  friend class PipeMgrOperatorHelper;
  static void SetUpTestCase() { LOGD("test start"); }
  static void TearDownTestCase() { LOGD("test end"); }

  PipeMgrTest();
  virtual ~PipeMgrTest();

  void TimerStart();
  void TimerStop();
  void SetTimerTimeout(int delay);

  void GetTestModelSize(int& w, int& h) {
    w = 4000;
    h = 3000;
  }

  // TODO(MTK): should be deprecated
  // IMX214
  void GetSensorSize(int& w, int& h) {
    w = 4000;
    h = 3000;
  }

  bool GetSensorSize(pipemgr::isp7::SensorId sensorId,
                     SENSOR_SCENARIO_ID_ENUM sensorScenarioId, MSize& size) {
    return m_SensorInfoHelper->getSensorSize(sensorId, sensorScenarioId, size);
  }

  inline bool isQualBayerSupported(pipemgr::isp7::SensorId sensorId) {
    return m_SensorInfoHelper->get4CellSensorSupported(sensorId);
  }

  //  S5K3M5SX
  void GetMstreamSensorSize(int& w, int& h) {
    w = 3840;
    h = 2160;
  }

  void GetImgOutputSize(int& w, int& h) { GetTestModelSize(w, h); }

 protected:
  bool timer_clear;
  bool timer_timeout;
  const char* testCaseName_{nullptr};

  std::shared_ptr<NSCam::camsys::pipemgr::isp7::IPipeMgr> m_pipemgr;
  std::shared_ptr<NSCam::utility::ICamsysSensorInfoHelper> m_SensorInfoHelper;
  NSCam::IHalSensorList* m_sensorList;
  std::unordered_map<SensorId, NSCam::IHalSensor*> m_SensorMap;

  bool m_hasTuning;
  bool m_hasRRZO;
  uint8_t m_num_buffers;
  struct p1_requestFD_pool requestfd_pool;
  int m_ionDrvFd;
  int m_ionHandle;
  int m_max_exp_num;

  // an overload version
  void SetUp() override;
  void TearDown() override;

  int32_t prepareStreamBuf(
      char const* testCaseName, PipeMgrTest* pTEST, StreamInfo& info,
      std::vector<int>& fdPool,
      std::vector<std::shared_ptr<mcam::IImageBuffer>>& mappedBufPool,
      uint32_t& buf_size) {
    uint32_t i;
    int32_t status = (int32_t)isp7::EPipeMgr::NO_ERROR;
    const auto bufferName = std::to_string(info.nodeId);

    // for non-META buffer, buf_size is replaced by info.sizeImage
    if (info.nodeId != NODE_ID_META_STATS_CFG &&
        info.nodeId != NODE_ID_META_STATS_0 &&
        info.nodeId != NODE_ID_META_STATS_1 &&
        info.nodeId != NODE_ID_META_STATS_2) {
      buf_size = info.sizeImage;
    }
    LOGD("info.nodeId:%d, sizeimage:%d buf_size:%d", info.nodeId,
         info.sizeImage, buf_size);

    for (i = 0; i < info.pool.bufNum; i++) {
      mcam::IImageBufferAllocator::ImgParam imgParam(
          eImgFmt_BAYER12, NSCam::MSize(info.size.w, info.size.h),
          LiteralConstant::kHybridBufferUsage);

      auto buffer = mcam::IImageBufferAllocator::alloc(
          testCaseName_, bufferName.c_str(), imgParam, true /*enableLog*/);

      if (!buffer) {
        EXPECT_TRUE(buffer) << "alloc buffer failed";
        return (int32_t)isp7::EPipeMgr::ERROR;
      }

      EXPECT_TRUE(
          buffer->lockBuf(testCaseName_, LiteralConstant::kHybridBufferUsage));

      int bufferFd = buffer->getFD();
      auto ptr = buffer->getBufVA(0);

      // store to a pool for management
      LOGD("store ionhandlefd:%d, ptr:%p\n", bufferFd, &ptr);
      fdPool.push_back(bufferFd);
      info.pool.dmaFdPool.push_back(bufferFd);
      info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
      mappedBufPool.push_back(std::move(buffer));
    }
    return status;
  }

  void unlockBuf(const std::string bufName,
                 std::vector<std::shared_ptr<mcam::IImageBuffer>> bufPool) {
    for (auto& buf : bufPool) {
      if (buf) {
        LOGD("free %s va(0x%lx)", bufName.c_str(), buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
  }

 private:
  void TestBody() { LOGD("test body"); }

  enum class SensorPowerState {
    OFF,
    ON,
  };
  void turnSensorPower(SensorPowerState state);
};  // class PipeMgrTest

class PipeMgrOperatorHelper {
 private:
  PipeMgrTest* pTEST_;

  std::shared_ptr<IPipeMgr> pipeMgr_;
  std::shared_ptr<ICamsysDeploymentBuilder> camsysDeployBuilder_;
  std::shared_ptr<ICamsysDeployment> resultCamsysDeploy_;
  std::shared_ptr<ICamsysDeployment> configCamsysDeploy_;
  std::shared_ptr<ISensorPipeProvider> sensorPipeMgr_;
  std::shared_ptr<IRawPipeProvider> rawPipeMgr_;
  std::shared_ptr<IPipeCapability> pipeCap_;

  const int gainControlBase_ = 64;
  const int gainControlStepValue_ = 96 / 10;
  const int exposureControlBase_ = 20000;
  const int exposureControlStepValue_ = 6550 / 10;

  int32_t status_;

 public:
  PipeMgrOperatorHelper(std::shared_ptr<IPipeMgr> pipeMgr,
                         PipeMgrTest* pTEST);
  int32_t tryBuild(std::vector<struct pipelineDeplyment>& camdp);
  bool bufferAllocate(
    StreamInfo& info,
    std::vector<StreamInfo>& streamInfo,
    std::vector<int>& imgoFdPool,
    std::vector<std::shared_ptr<mcam::IImageBuffer>>& imgoMappedBufPool,
    uint32_t buffer_size = 0);
  bool setConfigure(std::vector<struct pipelineDeplyment>& camDp,
                    const int bufferNum = 0);
  bool configure();
  void dumpCurrentDeployment();
  bool getSensorPipe(const uint32_t sensorId,
                     std::shared_ptr<ISensorPipe>& sensorPipe,
                     uint32_t pipelineSchema = SENSOR_RAW_PIPELINE);
  bool getRawPipe(const uint32_t rawId,
                  std::shared_ptr<IRawPipe>& rawPipe);
  void useDefaultSensorCtrl(
    std::shared_ptr<SensorPipeJob> job, int controlStep);
  void setPerFrameNode(std::shared_ptr<SensorPipeJob> job,
                       std::vector<struct DataInfo>& dataInfos);
  bool deque(std::shared_ptr<ISensorPipe> sensorPipe,
             std::shared_ptr<SensorPipeJob> job);
  bool dequeRawPipe(std::shared_ptr<IRawPipe> rawPipe,
                    std::shared_ptr<RawPipeJob> job);
  bool waitSof(std::shared_ptr<ISensorPipe> sensorPipe, int64_t& msg);
  void streamOffSensorPipes(
    std::vector<std::shared_ptr<ISensorPipe>>& sensorPipes);
  void streamOffRawPipes(std::vector<std::shared_ptr<IRawPipe>>& rawPipes);
  void freeMappedBuffer(std::vector<struct pipelineDeplyment>& camDp);
  const std::shared_ptr<ICamsysDeployment> getCamsysDeployment(
    const State state);
  bool getPDEInfoResult(PDEInfo& pdeInfo, const uint32_t sensorId);
};  // class PipeMgrOperatorHelper

class AutoTimer {
 public:
  explicit AutoTimer(PipeMgrTest* pipeMgrTest) : pipeMgrTest_(pipeMgrTest) {
    pipeMgrTest_->TimerStart();
  }
  ~AutoTimer() {
    threadCounter--;
    if (threadCounter == 0) pipeMgrTest_->TimerStop();
  }
  static std::atomic<int> threadCounter;

 private:
  PipeMgrTest* pipeMgrTest_;
};

class semaphore {
 public:
  void release() {
      std::lock_guard<decltype(mutex_)> lock(mutex_);
      ++count_;
      condition_.notify_one();
  }

  void acquire() {
    std::unique_lock<decltype(mutex_)> lock(mutex_);
    while (!count_)
        condition_.wait(lock);
    --count_;
  }

  bool try_acquire() {
    std::lock_guard<decltype(mutex_)> lock(mutex_);
    if (count_) {
        --count_;
        return true;
    }
    return false;
  }

 private:
  std::mutex mutex_;
  std::condition_variable condition_;
  uint64_t count_ = 0;
};

class SensorPipeJobListener final : public SensorPipeJobListener_T {
 public:
  SensorPipeJobListener();
  int32_t deque(pipemgr::isp7::SensorPipeJob& job) override;

 public:
  std::vector<pipemgr::isp7::SensorPipeJob> doneJobs;
};

class RawPipeJobListener final : public RawPipeJobListener_T {
 public:
  RawPipeJobListener();
  int32_t deque(pipemgr::isp7::RawPipeJob& job) override;

 public:
  std::vector<pipemgr::isp7::RawPipeJob> doneJobs;
};

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // HW_CAMSYS_PIPE_MGR_ISP7S_TEST_PIPEMGR_TEST_H_
