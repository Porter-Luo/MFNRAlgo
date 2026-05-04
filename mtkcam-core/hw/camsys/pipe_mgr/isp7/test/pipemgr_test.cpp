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

#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>
#include <mtkcam-interfaces/utils/std/TypeTraits.h>

#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>
#include <queue>

#include "./pipemgr_test.h"

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

using NSCam::MSize;
using NSCam::utility::ICamsysSensorInfoHelper;
std::atomic<int> AutoTimer::threadCounter;

inline std::string FormatToString(int32_t format) {
  return std::string(reinterpret_cast<char*>(&format), 4);
}

template <typename T>
bool compare(Comparator cmp, const std::string& msg, T x, T y) {
  switch (cmp) {
    case Comparator::GE:
      if (x < y) {
        EXPECT_GE(x, y) << msg;
        return false;
      }
      break;
    case Comparator::EQ:
      if (x != y) {
        EXPECT_EQ(x, y) << msg;
        return false;
      }
      break;
    case Comparator::NE:
      if (x == y) {
        EXPECT_NE(x, y) << msg;
        return false;
      }
      break;
    default:
      return false;
  }

  return true;
}

void dumpSensorInfo(const SensorInfo& sensorInfo) {
  const float aspectRatio =
      sensorInfo.size.w / static_cast<float>(sensorInfo.size.h);
  LOGD("size(%dx%d) sensorMode(%u) aspectRatio(%.2f)", sensorInfo.size.w,
       sensorInfo.size.h, sensorInfo.sensorMode, aspectRatio);
}

void setStreamInfo(StreamInfo& info, const NodeId& nodeId, const uint32_t width,
                   const uint32_t height, uint32_t imageFormat,
                   const RawFormat& rawFormat, const uint32_t num_buffers = 16,
                   const uint32_t stride = 0) {
  info.nodeId = nodeId;
  info.size.w = width;
  info.size.h = height;
  info.imageFormat = imageFormat;
  info.rawFormat = rawFormat;
  info.pool.bufNum = num_buffers;
  info.stride = stride;
}

void setSensorInfo(SensorInfo& sensorInfo, const uint32_t id,
                   const SensorMode& sensorMode, const uint32_t sensorScenario,
                   const uint32_t fps, PipeMgrTest* pTEST,
                   const bool setBySensorHelper = true, const int w = 0,
                   const int h = 0) {
  sensorInfo.id = id;
  sensorInfo.sensorMode = sensorMode;
  sensorInfo.sensorScenario = sensorScenario;
  sensorInfo.fps = fps;

  if (setBySensorHelper) {
    ASSERT_TRUE(pTEST->GetSensorSize(
        isp7::SensorId(sensorInfo.id),
        SENSOR_SCENARIO_ID_ENUM(sensorInfo.sensorScenario), sensorInfo.size));
  } else {
    sensorInfo.size.w = w;
    sensorInfo.size.h = h;
  }
}

PipeMgrOperatorHelper::PipeMgrOperatorHelper(
    const std::shared_ptr<IPipeMgr> pipeMgr,
    PipeMgrTest* pTEST) {

  pipeMgr_ = pipeMgr;
  pTEST_ = pTEST;
  camsysDeployBuilder_ = IPipeMgr::getInstance()->getDeploymentBuilder();
  status_ = (int32_t)isp7::EPipeMgr::NO_ERROR;
}

/**
 * pipeline deployment tryBuild
 *
 * set pipeline deployment according to camDp and then tryBuild
 *
 * @param[in] camDp: the camsys deployment to be built
 * @return true if no error occur during the whole process else false
 */
int32_t PipeMgrOperatorHelper::tryBuild(
  std::vector<struct pipelineDeplyment>& camDp) {
  /* create camsysDeployment and set it*/
  std::shared_ptr<ICamsysDeployment> camsysDeploy =
    camsysDeployBuilder_->createCamsysDeployment();
  std::vector<std::shared_ptr<IPipelineDeployment>> pipelineDeploys =
    std::vector<std::shared_ptr<IPipelineDeployment>>(camDp.size(), nullptr);

  for (int i = 0; i < camDp.size(); i++) {
    if (camDp[i].m2mType == M2mType::notM2m) {
      pipelineDeploys[i] = camsysDeploy->getPipeline();
      pipelineDeploys[i]->setSensor(camDp[i].sensorInfo);
      pipelineDeploys[i]->setStream(camDp[i].streamInfos);
      pipelineDeploys[i]->setEngine(camDp[i].engineType);
      if (camDp[i].engineType != RAW)
        pipelineDeploys[i]->setChannelId(CHANNEL_ID_PDAF1);
    } else {
      pipelineDeploys[i] = camsysDeploy->getM2mPipeline(camDp[i].rawId);
      pipelineDeploys[i]->setM2mFps(30);
      pipelineDeploys[i]->setStream(camDp[i].streamInfos);
      pipelineDeploys[i]->setEngine(camDp[i].engineType);
    }

    // PDE
    struct PDEInfo pdeInfo;
    pdeInfo.supported = camDp[i].enPDE;
    if (pdeInfo.supported)
      LOGD("PDE: ASK the PDEUsage\n");
    else
      LOGD("PDE: no PDEUsage\n");
    pipelineDeploys[i]->setPDEUsage(pdeInfo);
  }

  /* tryBuild */
  resultCamsysDeploy_ = camsysDeployBuilder_->createCamsysDeployment();
  IPipeMgr::PipelineDeployStatus buildStatus =
    pipeMgr_->tryBuild(camsysDeploy, resultCamsysDeploy_);
  status_ = std::get<2>(buildStatus.begin()->second);
  return status_;
}

bool PipeMgrOperatorHelper::bufferAllocate(
    StreamInfo& info,
    std::vector<StreamInfo>& streamInfo,
    std::vector<int>& imgoFdPool,
    std::vector<std::shared_ptr<mcam::IImageBuffer>>& imgoMappedBufPool,
    uint32_t buffer_size) {
  LOGD("result streamInfo: node(%d) size(%dx%d)", info.nodeId, info.size.w,
       info.size.h);
  switch (info.nodeId) {
    case NODE_ID_MAIN_STREAM:
      // allocate imgo buffer
      // buffer_size = info.sizeImage;
      if (pTEST_->prepareStreamBuf(pTEST_->testCaseName_, pTEST_, info,
                                   imgoFdPool, imgoMappedBufPool,
                                   buffer_size) !=
          (int32_t)isp7::EPipeMgr::NO_ERROR)
        return false;
      // put imgo info in streamInfos
      streamInfo.push_back(info);
      break;
    case NODE_ID_RAWI_2:
      buffer_size = info.sizeImage;
      if (pTEST_->prepareStreamBuf(pTEST_->testCaseName_, pTEST_, info,
                                   imgoFdPool, imgoMappedBufPool,
                                   buffer_size) !=
          (int32_t)isp7::EPipeMgr::NO_ERROR)
        return false;
      streamInfo.push_back(info);
      break;
    case NODE_ID_META_STATS_CFG:
      if (pTEST_->prepareStreamBuf(pTEST_->testCaseName_, pTEST_, info,
                                   imgoFdPool, imgoMappedBufPool,
                                   buffer_size) !=
          (int32_t)isp7::EPipeMgr::NO_ERROR)
        return false;
      streamInfo.push_back(info);
      break;
    case NODE_ID_META_STATS_0:
      if (pTEST_->prepareStreamBuf(pTEST_->testCaseName_, pTEST_, info,
                                   imgoFdPool, imgoMappedBufPool,
                                   buffer_size) !=
          (int32_t)isp7::EPipeMgr::NO_ERROR)
        return false;
      streamInfo.push_back(info);
      break;
    case NODE_ID_META_STATS_1:
      if (pTEST_->prepareStreamBuf(pTEST_->testCaseName_, pTEST_, info,
                                   imgoFdPool, imgoMappedBufPool,
                                   buffer_size) !=
          (int32_t)isp7::EPipeMgr::NO_ERROR)
        return false;
      streamInfo.push_back(info);
      break;
    case NODE_ID_META_STATS_2:
      if (pTEST_->prepareStreamBuf(pTEST_->testCaseName_, pTEST_, info,
                                   imgoFdPool, imgoMappedBufPool,
                                   buffer_size) !=
          (int32_t)isp7::EPipeMgr::NO_ERROR)
        return false;
      streamInfo.push_back(info);
      break;
    case NODE_ID_SV_MAIN_STREAM:
      if (pTEST_->prepareStreamBuf(pTEST_->testCaseName_, pTEST_, info,
                                   imgoFdPool, imgoMappedBufPool,
                                   buffer_size) !=
          (int32_t)isp7::EPipeMgr::NO_ERROR)
        return false;
      streamInfo.push_back(info);
      break;
    default:
      break;
  }
  return true;
}

/**
 * prepare for incoming configure
 *
 * Set pipeline deployment accroding to tryBuild result and camDp
 * parameter.
 *
 * The function does following setting for each pipeline
 * 1. get config pipeline depolyment (can be m2m)
 * 2. allocate buffer for node passed tryBuild process
 * 3. allocate buffer for node bypassed tryBuild process
 * 4. set config pipeline deployment
 * 5. PDE setting
 *
 * @param[in] camDp: the camsys deployment to be config
 * @param[in] bufferNum: the number of buffer for PDE
 * @return true if no error occur during the whole process else false
 */
bool PipeMgrOperatorHelper::setConfigure(
  std::vector<struct pipelineDeplyment>& camDp, const int bufferNum) {
  configCamsysDeploy_ = camsysDeployBuilder_->createCamsysDeployment();
  std::vector<std::shared_ptr<IPipelineDeployment>>
    configPipelineDeploys(camDp.size(), nullptr);
  pipeCap_ = IPipeMgr::getInstance()->getCapabilityConsultant();
  std::shared_ptr<MetaFormat> metaFormat;

  /* allocate buffer and set config pipeline deployment */
  for (int i = 0; i < camDp.size(); i++) {
    camDp[i].streamInfos.clear();
    std::shared_ptr<IPipelineDeployment> pipe;
    if (camDp[i].m2mType == M2mType::notM2m) {
      if (camDp[i].engineType == RAW)
        pipe = resultCamsysDeploy_->getPipeline(camDp[i].sensorInfo.id);
      else
        pipe = resultCamsysDeploy_->getPipeline(camDp[i].sensorInfo.id,
                                                CHANNEL_ID_PDAF1);
    } else {
      pipe = resultCamsysDeploy_->getM2mPipeline(camDp[i].rawId);
    }
    camDp[i].sensorInfo = pipe->getSensorInfo();
    auto& resultInfos = pipe->getStreamInfo();
    uint32_t imgo_buffer_size;

    int j = 0;
    // allocate buffer for node passed tryBuild process
    for (StreamInfo& info : resultInfos) {
      LOGD("result streamInfo: node(%d) size(%dx%d)", info.nodeId, info.size.w,
          info.size.h);
      if (!bufferAllocate(info, camDp[i].streamInfos, camDp[i].imgoFdPools[j],
                          camDp[i].imgoMappedBufPools[j]))
        return false;
      j++;
    }

    // allocate buffer for node bypassed tryBuild process
    if (!camDp[i].enPDE) {
      for (NodeId nodeId : camDp[i].byPassTryBuildNodes) {
        metaFormat = pipeCap_->queryMetaFormat(nodeId);
        if (metaFormat == nullptr) {
          LOGE("queryMetaFormat(%d) fail", nodeId);
          return false;
        }

        StreamInfo streamInfo;
        streamInfo.nodeId = nodeId;

        LOGD("result streamInfo: node(%d)", streamInfo.nodeId);
        if (!bufferAllocate(streamInfo, camDp[i].streamInfos,
                            camDp[i].imgoFdPools[j],
                            camDp[i].imgoMappedBufPools[j],
                            metaFormat->buffersize))
          return false;
        j++;
      }
    } else {
      PDEInfo pdeinforesult;
      getPDEInfoResult(pdeinforesult, camDp[i].sensorId);
      for (NodeId nodeId : camDp[i].byPassTryBuildNodes) {
        StreamInfo streamInfo;
        streamInfo.nodeId = nodeId;
        streamInfo.pool.bufNum = bufferNum;

        // NODE_ID_META_STATS_CFG
        if (streamInfo.nodeId == NODE_ID_META_STATS_CFG) {
          if (!bufferAllocate(streamInfo, camDp[i].streamInfos,
                              camDp[i].imgoFdPools[j],
                              camDp[i].imgoMappedBufPools[j],
                              pdeinforesult.meta_cfg_size))
            return false;
        }
        // NODE_ID_META_STATS_0
        if (streamInfo.nodeId == NODE_ID_META_STATS_0) {
          if (!bufferAllocate(streamInfo, camDp[i].streamInfos,
                              camDp[i].imgoFdPools[j],
                              camDp[i].imgoMappedBufPools[j],
                              pdeinforesult.meta_0_size))
            return false;
        }
        j++;
      }
    }

    // set config pipeline
    if (camDp[i].m2mType == M2mType::notM2m) {
      configPipelineDeploys[i] = configCamsysDeploy_->getPipeline();
      configPipelineDeploys[i]->setSensor(camDp[i].sensorInfo);
      configPipelineDeploys[i]->setStream(camDp[i].streamInfos);
      configPipelineDeploys[i]->setEngine(camDp[i].engineType);
      if (camDp[i].engineType != RAW)
        configPipelineDeploys[i]->setChannelId(CHANNEL_ID_PDAF1);
    } else {
      configPipelineDeploys[i] =
        configCamsysDeploy_->getM2mPipeline(camDp[i].rawId);
      configPipelineDeploys[i]->setStream(camDp[i].streamInfos);
      configPipelineDeploys[i]->setEngine(camDp[i].engineType);
    }

    // set PDE
    auto pdeready = pipe->getPDEUsage();  // resultpipe
    if (camDp[i].enPDE) {
      if (pdeready.supported) {
        LOGD("PDE: ENABLE pde Usage\n");
      } else {
        LOGD("PDE: trybuild failed\n");
        return false;
      }
    } else {
      if (pdeready.supported) {
        LOGE("PDE: wrong setting\n");
        return false;
      } else {
        LOGD("PDE:%s NO PDEUsage\n", __func__);
      }
    }
    configPipelineDeploys[i]->setPDEUsage(pdeready);
  }

  return true;
}

/**
 * configure
 *
 * configure pipeline deployments set by setConfigure
 *
 * @return true if no error occur during the whole process else false
 */
bool PipeMgrOperatorHelper::configure() {
  IPipeMgr::PipelineDeployStatus configureStatus =
      pipeMgr_->configure(configCamsysDeploy_, nullptr);
  status_ = std::get<2>(configureStatus.begin()->second);
  return compare(Comparator::EQ, "camsys deployment configure fail", status_,
                 (int32_t)isp7::EPipeMgr::NO_ERROR);
}

void PipeMgrOperatorHelper::dumpCurrentDeployment() {
  std::shared_ptr<ICamsysDeployment> camsysDeploy =
    pipeMgr_->getCurrentDeployment();
  camsysDeploy->dump();
}

bool PipeMgrOperatorHelper::getSensorPipe(
  const uint32_t sensorId,
  std::shared_ptr<ISensorPipe>& sensorPipe,
  uint32_t pipelineSchema) {
  if (!sensorPipeMgr_)
    sensorPipeMgr_ = pipeMgr_->getSensorPipeProvider();

  sensorPipe = sensorPipeMgr_->createSensorPipe(sensorId, pipelineSchema);

  return sensorPipe != nullptr;
}

bool PipeMgrOperatorHelper::getRawPipe(const uint32_t rawId,
                                        std::shared_ptr<IRawPipe>& rawPipe) {
  if (!rawPipeMgr_)
    rawPipeMgr_ = pipeMgr_->getRawPipeProvider();

  rawPipe = rawPipeMgr_->createRawPipe(rawId);

  return rawPipe != nullptr;
}

void PipeMgrOperatorHelper::useDefaultSensorCtrl(
  std::shared_ptr<SensorPipeJob> job,
  int controlStep) {
  int shutter = exposureControlBase_ + exposureControlStepValue_ * controlStep;
  int gain = gainControlBase_ + gainControlStepValue_ * controlStep;

  job->front_end_data.sensor_setting.exposure.cnt = 1;
  job->front_end_data.sensor_setting.exposure.table[0].mode = 1;
  job->front_end_data.sensor_setting.exposure.table[0].exposure_line =
      shutter;
  job->front_end_data.sensor_setting.exposure.table[0].afe_gain = gain;
  return;
}

void PipeMgrOperatorHelper::setPerFrameNode(
  std::shared_ptr<SensorPipeJob> job,
  std::vector<struct DataInfo>& dataInfos) {
  for (auto dataInfo : dataInfos) {
    job->node_data.push_back(dataInfo);
  }
  return;
}

bool PipeMgrOperatorHelper::deque(std::shared_ptr<ISensorPipe> sensorPipe,
                                   std::shared_ptr<SensorPipeJob> job) {
  status_ = sensorPipe->deque(*job);
  return compare(Comparator::GE, "deque fail", status_,
                 (int32_t)isp7::EPipeMgr::NO_ERROR);
}

bool PipeMgrOperatorHelper::dequeRawPipe(std::shared_ptr<IRawPipe> rawPipe,
                                          std::shared_ptr<RawPipeJob> job) {
  status_ = rawPipe->deque(*job);
  return compare(Comparator::GE, "deque fail", status_,
                 (int32_t)isp7::EPipeMgr::NO_ERROR);
}

bool PipeMgrOperatorHelper::waitSof(std::shared_ptr<ISensorPipe> sensorPipe,
                                     int64_t& msg) {
  SofEvent event;
  status_ = sensorPipe->waitSof(msg, event);

  return compare(Comparator::GE, "waitSof fail", status_,
                 (int32_t)isp7::EPipeMgr::NO_ERROR);
}

void PipeMgrOperatorHelper::streamOffSensorPipes(
  std::vector<std::shared_ptr<ISensorPipe>>& sensorPipes) {
  for (auto& sensorPipe : sensorPipes) {
    if (sensorPipe) {
      sensorPipe->stop();
      sensorPipeMgr_->destroySensorPipe(sensorPipe->getId());
    }
  }
}

void PipeMgrOperatorHelper::streamOffRawPipes(
  std::vector<std::shared_ptr<IRawPipe>>& rawPipes) {
  for (auto& rawPipe : rawPipes) {
    if (rawPipe) {
      rawPipe->stop();
      rawPipeMgr_->destroyRawPipe(rawPipe->getId());
    }
  }
}

void PipeMgrOperatorHelper::freeMappedBuffer(
  std::vector<struct pipelineDeplyment>& camDp) {
  for (auto& pipelineDeplyment : camDp) {
      for (auto& imgoMappedBufPool : pipelineDeplyment.imgoMappedBufPools) {
        for (auto& buf : imgoMappedBufPool) {
          if (buf) {
            LOGD("Free imgo va:0x%x", buf->getBufVA(0));
            buf->unlockBuf(pTEST_->testCaseName_);
          }
        }
    }
  }
}

const std::shared_ptr<ICamsysDeployment>
  PipeMgrOperatorHelper::getCamsysDeployment(const State state) {
  switch (state) {
    case State::result:
      return resultCamsysDeploy_;
    case State::config:
      return configCamsysDeploy_;
    default:
      break;
  }

  return nullptr;
}

bool PipeMgrOperatorHelper::getPDEInfoResult(PDEInfo& pdeInfo,
                                             const uint32_t sensorId) {
  if (resultCamsysDeploy_) {
    std::shared_ptr<IPipelineDeployment> resultpipe =
        resultCamsysDeploy_->getPipeline(sensorId);
    pdeInfo = resultpipe->getPDEUsage();
    return true;
  }
  return false;
}

void pushNodeJob(int round,
                 struct DataInfo& info,
                 NodeId nodeId,
                 std::vector<int>& fdPool,
                 SensorPipeJob* job,
                 uint32_t width,
                 uint32_t height) {
  info.id = nodeId;
  info.fd = fdPool.at(round);
  info.crop_region.p.x = 0;
  info.crop_region.p.y = 0;
  info.crop_region.s.w = width;
  info.crop_region.s.h = height;
  job->node_data.push_back(info);
}

PipeMgrTest::PipeMgrTest() {
  LOGD("%s", __FUNCTION__);

  m_SensorInfoHelper = ICamsysSensorInfoHelper::getInstance();
  m_hasRRZO = false;
  m_hasTuning = true;
  m_ionDrvFd = 0;
  m_max_exp_num = 10;
  m_pipemgr = IPipeMgr::getInstance();
  testCaseName_ =
      ::testing::UnitTest::GetInstance()->current_test_info()->test_case_name();

  // one-shot searching
  m_sensorList = NSCam::IHalSensorList::get();
  m_sensorList->searchSensors();

  // power on sensor
  turnSensorPower(SensorPowerState::ON);
}

PipeMgrTest::~PipeMgrTest() {
  LOGD("%s", __FUNCTION__);
  m_pipemgr->cleanInstance();

  // power off sensor
  turnSensorPower(SensorPowerState::OFF);

  // destroy sensor instance created from IHalsensorList::createSensor()
  for (auto& [_, sensor] : m_SensorMap) sensor->destroyInstance(testCaseName_);
}

void PipeMgrTest::TimerStart() { this->timer_clear = false; }

void PipeMgrTest::SetUp() { LOGD("test setup"); }

void PipeMgrTest::TearDown() { LOGD("test teardown"); }

void PipeMgrTest::TimerStop() { this->timer_clear = true; }

void PipeMgrTest::SetTimerTimeout(int delay) {
  clock_t start;
  clock_t end;
  timer_timeout = false;

  start = clock();
  LOGD("Timer start to run\n");
  do {
    if (this->timer_clear) {
      LOGD("Timer stop normally \n");
      return;
    }
    end = clock();
  } while (((end - start) / (CLOCKS_PER_SEC / 1000)) < delay);

  timer_timeout = true;
  LOGD("Timer timeout \n");
  ASSERT_FALSE(timer_timeout) << " test timeout";
}

void PipeMgrTest::turnSensorPower(SensorPowerState state) {
  // FIXME(MTK): pass sensorId or turn all available sensors on/off
  std::vector<isp7::SensorId> sensorIds = {
    SensorId::MAIN_CAM,
    SensorId::SUB_CAM,
    SensorId::MAIN2_CAM,
    SensorId::SUB2_CAM,
    SensorId::MAIN3_CAM,
  };

  for (isp7::SensorId sensorId : sensorIds) {
    // const auto sensorId(SensorId::MAIN_CAM);

    auto& sensor(m_SensorMap[sensorId]);

    if (state == SensorPowerState::ON) {
      // create sensor if not exists
      if (!sensor) sensor = m_sensorList->createSensor(testCaseName_, sensorId);
      sensor->powerOn(testCaseName_, 1,
                      reinterpret_cast<const unsigned int*>(&sensorId));
    } else {
      CAM_ULOGM_ASSERT(sensor, "invalid sensor instance of sensorId(%d)",
                      sensorId);
      sensor->powerOff(testCaseName_, 1,
                      reinterpret_cast<const unsigned int*>(&sensorId));
    }
  }
}

#if 0
TEST_F(PipeMgrTest, EmptyCase) {
    TimerStart();

    // case start
    //...
    // case stop
    TimerStop();

    // case timeout if timer is not stopped normally, i.e. abnormal case
    SetTimerTimeout(8000);
}
#endif

TEST_F(PipeMgrTest, PipeMgrLifeCycle) {
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;

  TimerStart();

  if (pipeMgr == nullptr) {
    EXPECT_NE(pipeMgr, nullptr) << "PipeMgr init error";
    TimerStop();
    return;
  }

  pipeMgr->cleanInstance();
  pipeMgr->getInstance();

  pipeMgr->reset();
  pipeMgr->cleanInstance();

  TimerStop();
}

TEST_F(PipeMgrTest, PipeMgrSingletonTest) {
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;

  TimerStart();

  if (pipeMgr == nullptr) {
    EXPECT_NE(pipeMgr, nullptr) << "PipeMgr init error";
    TimerStop();
    return;
  }

  m_pipemgr = pipeMgr->getInstance();
  pipeMgr->getInstance();
  pipeMgr->getInstance();
  pipeMgr->getInstance();
  pipeMgr->getInstance();
  EXPECT_EQ(m_pipemgr.get(), pipeMgr->getInstance().get());

  TimerStop();
}

TEST_F(PipeMgrTest, PipeMgrMultipleReset) {
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;

  TimerStart();

  if (pipeMgr == nullptr) {
    EXPECT_NE(pipeMgr, nullptr) << "PipeMgr init error";
    TimerStop();
    return;
  }

  pipeMgr->reset();
  pipeMgr->reset();
  pipeMgr->reset();
  pipeMgr->reset();
  pipeMgr->reset();
  pipeMgr->reset();
  pipeMgr->reset();
  pipeMgr->reset();
  pipeMgr->reset();
  pipeMgr->reset();
  pipeMgr->reset();
  pipeMgr->reset();
  pipeMgr->reset();
  pipeMgr->reset();
  pipeMgr->reset();
  pipeMgr->reset();

  pipeMgr->cleanInstance();

  TimerStop();
}

TEST_F(PipeMgrTest, StaticQueryFormat) {
  std::shared_ptr<IPipeCapability> pipeCap =
      IPipeMgr::getInstance()->getCapabilityConsultant();
  std::vector<uint32_t> format;

  TimerStart();

  format = pipeCap->queryFormat(NODE_ID_MAIN_STREAM);

  if (format.size() == 0) {
    EXPECT_GT(format.size(), 0) << "static query format error";
    TimerStop();
    return;
  }

  LOGD("fmt:\n");
  for (auto& fmt : format) {
    LOGD("0x%x ", fmt);
  }
  LOGD("\n");

  TimerStop();
}

TEST_F(PipeMgrTest, StaticQueryMaxWidth) {
  std::shared_ptr<IPipeCapability> pipeCap =
      IPipeMgr::getInstance()->getCapabilityConsultant();
  uint32_t maxSize = 0;

  TimerStart();

  maxSize = pipeCap->queryMaxWidth(NODE_ID_MAIN_STREAM, NSCam::eImgFmt_BAYER10);
  LOGD("maxSize:%d\n", maxSize);

  if (maxSize == 0) {
    EXPECT_GT(maxSize, 0) << "query main stream max size fail";
    TimerStop();
    return;
  }

  TimerStop();
}

TEST_F(PipeMgrTest, StaticQueryMetaFormat) {
  std::shared_ptr<IPipeCapability> pipeCap =
      IPipeMgr::getInstance()->getCapabilityConsultant();
  std::shared_ptr<MetaFormat> metaFormat;

  TimerStart();

  metaFormat = pipeCap->queryMetaFormat(NODE_ID_META_STATS_CFG);

  if (metaFormat == nullptr) {
    EXPECT_NE(metaFormat, nullptr) << "query meta stats cfg node format error";
    TimerStop();
    return;
  }

  LOGD("meta stats cfg node dataformat:0x%x, buffersize:%d\n",
       metaFormat->dataformat, metaFormat->buffersize);

  TimerStop();
}

TEST_F(PipeMgrTest, StaticQueryMaxRawNum) {
  std::shared_ptr<IPipeCapability> pipeCap =
      IPipeMgr::getInstance()->getCapabilityConsultant();

  TimerStart();

  uint8_t maxRawNum = pipeCap->queryMaxRawNum();
  LOGD("maxRawNum:%u", maxRawNum);

  EXPECT_GT(maxRawNum, 0) << "query platform's max raw number failed";

  TimerStop();
}

TEST_F(PipeMgrTest, QuerySensorExtMetaSize) {
  std::shared_ptr<IPipeCapability> pipeCap =
      IPipeMgr::getInstance()->getCapabilityConsultant();

  TimerStart();

  EXPECT_GE(pipeCap->querySensorExtMetaSize(
    SensorId::MAIN_CAM,
    SENSOR_SCENARIO_ID_NORMAL_CAPTURE,
    SENSOR_RAW_PIPELINE), 0) << "query sensor ext meta size failed";

  EXPECT_GE(pipeCap->querySensorExtMetaSize(
    SensorId::MAIN_CAM,
    SENSOR_SCENARIO_ID_NORMAL_CAPTURE,
    SENSOR_YUV_PIPELINE), 0) << "query sensor ext meta size failed";

  TimerStop();
}

TEST_F(PipeMgrTest, SingleStreamWithSensor1NoAvailablePipeBuildFailure) {
  m_num_buffers = 3;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;
  AutoTimer::threadCounter = 1;

  std::thread main([=]() {
    AutoTimer timer(this);
    PipeMgrOperatorHelper pmoh(m_pipemgr, this);

    std::vector<struct pipelineDeplyment> camDp1;

    int32_t status;

    /* set pipelines for tryBuild */
    int numPipeline = 1;
    camDp1 = std::vector<struct pipelineDeplyment>(numPipeline);

    // set sensor for each pipeline ()
    camDp1[0].sensorId = SensorId::MAIN_CAM;
    camDp1[0].engineType = RAW;
    camDp1[0].m2mType = notM2m;

    /* tryBuild */
    status = pmoh.tryBuild(camDp1);
    ASSERT_TRUE(compare(Comparator::EQ, "camsys deployment build error", status,
                -EINVAL)) << "tryBuild should fail.";
  });
  main.detach();
  SetTimerTimeout(8000);
}

TEST_F(PipeMgrTest, SingleStreamWithSensor1NoEnoughPipeBuildFailure) {
  TimerStart();
  m_num_buffers = 3;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;

  std::thread main([=]() {
    int32_t status = (int32_t)isp7::EPipeMgr::NO_ERROR;
    int media_index;
    uint32_t sensorAmount = pipeMgr->getSupportStreamAmount();
    int i;
    std::unique_ptr<IRequestLicense> license;
    std::shared_ptr<ICamsysDeployment> camsysDeploy;
    std::shared_ptr<ICamsysDeployment> resultCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> pipelineDeploy;

    SensorInfo sensorInfo;
    std::vector<StreamInfo> streamInfos;
    StreamInfo imgoInfo;
    EngineType engineType;

    // config pipeline by the order:
    // 1. sensor
    // 2. dma output
    // 3. engine type constraint
    // 4. raw resource usage limit
    // 5. bin split on/off
    // 6. frz on/off
    std::shared_ptr<ICamsysDeploymentBuilder> camsysDeployBuilder =
        IPipeMgr::getInstance()->getDeploymentBuilder();

    camsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    sensorInfo.id = MAIN_CAM;
    sensorInfo.size.w = 4000;
    sensorInfo.size.h = 3000;
    sensorInfo.sensorMode = NORMAL;

    sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
    sensorInfo.fps = 30;

    imgoInfo.nodeId = NODE_ID_MAIN_STREAM;
    imgoInfo.size.w = 2328;
    imgoInfo.size.h = 1748;
    imgoInfo.imageFormat = eImgFmt_BAYER10_BGGR;
    imgoInfo.rawFormat = PURE_RAW;
    imgoInfo.pool.bufNum = m_num_buffers;
    streamInfos.push_back(imgoInfo);

    engineType = RAW;

    pipelineDeploy = camsysDeploy->getPipeline();
    pipelineDeploy->setSensor(sensorInfo);
    pipelineDeploy->setStream(streamInfos);
    pipelineDeploy->setEngine(engineType);

    // tryBuild fail due to the resultCamsysDeploy is nullptr
    IPipeMgr::PipelineDeployStatus buildStatus =
        pipeMgr->tryBuild(camsysDeploy, resultCamsysDeploy);
    status = std::get<2>(buildStatus.begin()->second);
    LOGD("20220421 status(%d) EINVAL(%d)", status, EINVAL);
    if (status != -EINVAL) {
      EXPECT_EQ(status, -EINVAL) << "camsys deployment build error";
      TimerStop();
      return;
    }

    TimerStop();
  });
  main.detach();
  SetTimerTimeout(8000);
  pipeMgr->cleanInstance();
}

TEST_F(PipeMgrTest, SingleStreamWithSensor1FormatChangeByResourceController) {
  m_num_buffers = 3;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;
  AutoTimer::threadCounter = 1;

  std::thread main([=]() {
    AutoTimer timer(this);
    PipeMgrOperatorHelper pmoh(m_pipemgr, this);

    std::vector<struct pipelineDeplyment> camDp1;

    bool operationResult;
    int32_t status;
    StreamInfo imgoInfo;

    /* set pipelines for tryBuild */
    int numPipeline = 1;
    camDp1 = std::vector<struct pipelineDeplyment>(numPipeline);

    // set sensor for each pipeline ()
    camDp1[0].sensorId = SensorId::MAIN_CAM;
    camDp1[0].engineType = RAW;
    camDp1[0].m2mType = notM2m;

    // set sensorInfo and streamInfos for each pipeline
    for (int i = 0; i < camDp1.size(); i++) {
      setSensorInfo(camDp1[i].sensorInfo, camDp1[i].sensorId, NORMAL,
                    SENSOR_SCENARIO_ID_NORMAL_CAPTURE, 30, this, false,
                    16000, 12000);

      dumpSensorInfo(camDp1[i].sensorInfo);

      setStreamInfo(imgoInfo, NODE_ID_MAIN_STREAM, 2328, 1748,
                    eImgFmt_BAYER10_BGGR, PURE_RAW, m_num_buffers);

      camDp1[i].streamInfos.push_back(imgoInfo);
    }

    /* tryBuild */
    status = pmoh.tryBuild(camDp1);
    ASSERT_TRUE(compare(Comparator::NE,
                        "camsys deployment shall build with change", status,
                        (int32_t)isp7::EPipeMgr::NO_ERROR));

    /* check result */
    if (status > (int32_t)isp7::EPipeMgr::NO_ERROR) {
      const std::shared_ptr<ICamsysDeployment> resultCamsysDeployment =
        pmoh.getCamsysDeployment(State::result);
      std::shared_ptr<IPipelineDeployment> resultPipe =
          resultCamsysDeployment->getPipeline(camDp1[0].sensorId);
      SensorInfo& resultInfo = resultPipe->getSensorInfo();
      auto& nodeInfos = resultPipe->getStreamInfo();

      for (auto& info : nodeInfos) {
        if (info.nodeId == NODE_ID_MAIN_STREAM) {
          LOGD("main stream w:%d, h:%d\n", info.size.w, info.size.h);
        }
      }

      if (resultInfo.size.w == camDp1[0].sensorInfo.size.w) {
        EXPECT_NE(resultInfo.size.w, camDp1[0].sensorInfo.size.w)
            << "resource control format not change when overspec";
        TimerStop();
        return;
      }
    }
  });
  main.detach();
  SetTimerTimeout(8000);
}

TEST_F(PipeMgrTest, SingleStreamWithSensor1TryBuildPass) {
  m_num_buffers = 3;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;
  AutoTimer::threadCounter = 1;

  std::thread main([=]() {
    AutoTimer timer(this);
    PipeMgrOperatorHelper pmoh(m_pipemgr, this);
    std::unique_ptr<IRequestLicense> license;

    std::vector<struct pipelineDeplyment> camDp1;

    bool operationResult;
    int32_t status;
    StreamInfo imgoInfo;

    /* set pipelines for tryBuild */
    int numPipeline = 1;
    camDp1 = std::vector<struct pipelineDeplyment>(numPipeline);

    // set sensor for each pipeline ()
    camDp1[0].sensorId = SensorId::MAIN_CAM;
    camDp1[0].engineType = RAW;
    camDp1[0].m2mType = notM2m;

    // set sensorInfo and streamInfos for each pipeline
    setSensorInfo(camDp1[0].sensorInfo, camDp1[0].sensorId, NORMAL,
                  SENSOR_SCENARIO_ID_NORMAL_CAPTURE, 30, this, false,
                  4000, 3000);
    dumpSensorInfo(camDp1[0].sensorInfo);

    setStreamInfo(imgoInfo, NODE_ID_MAIN_STREAM, 2328, 1748,
                  eImgFmt_BAYER10_BGGR, PURE_RAW, m_num_buffers);
    camDp1[0].streamInfos.push_back(imgoInfo);


    /* tryBuild */
    status = pmoh.tryBuild(camDp1);
    ASSERT_TRUE(compare(Comparator::NE,
                        "camsys deployment shall build with error",
                        status, (int32_t)isp7::EPipeMgr::NO_ERROR))
                << "tryBuild should fail.";

    /* check result */
    const std::shared_ptr<ICamsysDeployment> resultCamsysDeployment =
      pmoh.getCamsysDeployment(State::result);
    std::shared_ptr<IPipelineDeployment> resultPipe =
        resultCamsysDeployment->getPipeline(camDp1[0].sensorId);
    SensorInfo& resultInfo = resultPipe->getSensorInfo();
    auto& nodeInfos = resultPipe->getStreamInfo();

    for (auto& info : nodeInfos) {
      if (info.nodeId == NODE_ID_MAIN_STREAM) {
        LOGD("main stream w:%d, h:%d, stride:%d\n", info.size.w, info.size.h,
                info.stride);
        if (info.stride != imgoInfo.stride) {
          EXPECT_NE(info.stride, imgoInfo.stride) << "stride shall not change";
          TimerStop();
          return;
        }
        imgoInfo.stride = info.stride;
      }
    }

    /* set pipeline infos for 2-nd tryBuild */
    camDp1[0].sensorInfo = resultInfo;
    camDp1[0].streamInfos.push_back(imgoInfo);

    /* 2-nd tryBuild */
    status = pmoh.tryBuild(camDp1);
    ASSERT_TRUE(compare(Comparator::EQ, "camsys deployment shall build success",
                status, (int32_t)isp7::EPipeMgr::NO_ERROR)) << "tryBuild fail.";
  });
  main.detach();
  SetTimerTimeout(8000);
}

TEST_F(PipeMgrTest, AcquireRequestLicense) {
  TimerStart();
  IRequestLicenseOperator* licenseOperator = m_pipemgr.get();

  std::thread main([=]() {
    int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);

    auto license1 = licenseOperator->acquire();
    int32_t fd1 = license1->getFD();
    ASSERT_NE(license1, nullptr) << "acquire request failed";
    ASSERT_GT(fd1, -1) << "acquire request fd failed";

    auto license2 = licenseOperator->acquire();
    int32_t fd2 = license2->getFD();
    ASSERT_NE(license2, nullptr) << "acquire request failed";
    ASSERT_GT(fd2, -1) << "acquire request fd failed";

    auto license3 = licenseOperator->acquire();
    int32_t fd3 = license3->getFD();
    ASSERT_NE(license3, nullptr) << "acquire request failed";
    ASSERT_GT(fd3, -1) << "acquire request fd failed";

    ASSERT_NE(fd3, fd2) << "acquire error with same request fd (3 and 2)";
    ASSERT_NE(fd3, fd1) << "acquire error with same request fd (3 and 1)";

    licenseOperator->release(std::move(license1));
    licenseOperator->release(std::move(license2));
    licenseOperator->release(std::move(license3));
    ASSERT_EQ(license1, nullptr) << "release request failed";
    ASSERT_EQ(license2, nullptr) << "release request failed";
    ASSERT_EQ(license3, nullptr) << "release request failed";

    bool notComplete = false;
    const int32_t maxFd = 1000;
    std::vector<std::unique_ptr<IRequestLicense>> requestLicensePool(maxFd);

    for (int32_t i = 0; i < maxFd; i++) {
      auto license = licenseOperator->acquire();

      if (!license) {
        notComplete = true;
        for (auto&& license : requestLicensePool)
          licenseOperator->release(std::move(license));
        requestLicensePool.clear();
        break;
      }

      requestLicensePool.push_back(std::move(license));
    }

    ASSERT_EQ(notComplete, false) << "shall acquire all licenses successfully";

    for (int32_t i = 0; i < maxFd; i++) {
      auto license = licenseOperator->acquire();
      ASSERT_NE(license, nullptr) << "acquire request failed";
      licenseOperator->release(std::move(license));
    }

    TimerStop();
  });
  main.detach();
  SetTimerTimeout(800000);
  m_pipemgr->cleanInstance();
}

TEST_F(PipeMgrTest, DuplicateRequestLicense) {
  TimerStart();
  IRequestLicenseOperator* licenseOperator = m_pipemgr.get();

  std::thread main([=]() {
    int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);

    auto license1 = licenseOperator->acquire();
    auto license2 = licenseOperator->duplicate(license1->getFD());

    if (license2 == nullptr) {
      EXPECT_NE(license2, nullptr) << "duplicate request license failed";
      TimerStop();
      return;
    }

    int32_t fd = license2->getFD();
    if (fd < 0) {
      EXPECT_NE(fd, 0) << "duplicate request fd failed";
      TimerStop();
      return;
    }

    auto license3 = licenseOperator->duplicate(INT32_MIN);
    if (license3 != nullptr) {
      EXPECT_EQ(license3, nullptr) << "duplicate non exist request error";
      TimerStop();
      return;
    }

    // queue request
    licenseOperator->release(std::move(license1));
    licenseOperator->release(std::move(license2));

    EXPECT_TRUE(!license1);
    EXPECT_TRUE(!license2);

    TimerStop();
  });
  main.detach();
  SetTimerTimeout(8000);
  m_pipemgr->cleanInstance();
}

TEST_F(PipeMgrTest, ReleaseRequestLicense100) {
  TimerStart();
  IRequestLicenseOperator* licenseOperator = m_pipemgr.get();

  auto stressLicenseOperator = [&] {
    int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
    std::unique_ptr<IRequestLicense> license;

    for (int i = 0; i < 50; i++) {
      license = licenseOperator->acquire();
      licenseOperator->release(std::move(license));
    }

    licenseOperator->release(std::move(license));
    licenseOperator->release(std::move(license));
    licenseOperator->release(std::move(license));
    if (license) {
      EXPECT_EQ(license, nullptr) << "license shall be totally released";
      TimerStop();
      return;
    }
  };

  std::vector<std::thread> workers;
  for (size_t i = 0; i < 4; i++)
    workers.push_back(std::move(std::thread(stressLicenseOperator)));

  for (auto&& worker : workers)
    if (worker.joinable()) worker.join();

  TimerStop();

  SetTimerTimeout(8000);
  m_pipemgr->cleanInstance();
  SetTimerTimeout(2000);
}

// SingleStream on raw-0 with seninf-0 test pattern
TEST_F(PipeMgrTest, SingleStream1) {
  TimerStart();
  m_num_buffers = 4;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;

  std::thread main([=]() {
    int32_t status = (int32_t)isp7::EPipeMgr::NO_ERROR;
    int media_index;
    int i;
    int sensorWidth;
    int sensorHeight;
    int outputWidth;
    int outputHeight;

    std::vector<int> imgoFdPool;
    std::unique_ptr<IRequestLicense> license;
    std::shared_ptr<ICamsysDeployment> camsysDeploy;
    std::shared_ptr<ICamsysDeployment> resultCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> pipelineDeploy;
    std::shared_ptr<ICamsysDeployment> configCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> configPipelineDeploy;
    std::shared_ptr<ISensorPipe> sensorPipe;

    SensorInfo sensorInfo;
    std::vector<StreamInfo> streamInfos;
    StreamInfo imgoInfo;
    EngineType engineType;

    GetTestModelSize(sensorWidth, sensorHeight);
    GetImgOutputSize(outputWidth, outputHeight);

    // config pipeline by the order:
    // 1. sensor
    // 2. dma output
    // 3. engine type constraint
    // 4. raw resource usage limit
    // 5. bin split on/off
    // 6. frz on/off
    std::shared_ptr<ICamsysDeploymentBuilder> camsysDeployBuilder =
        IPipeMgr::getInstance()->getDeploymentBuilder();

    camsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    sensorInfo.id = MAIN_CAM;
    sensorInfo.size.w = sensorWidth;
    sensorInfo.size.h = sensorHeight;
    sensorInfo.sensorMode = TEST_PATTERN;

    sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
    sensorInfo.fps = 30;

    imgoInfo.nodeId = NODE_ID_MAIN_STREAM;
    imgoInfo.size.w = outputWidth;
    imgoInfo.size.h = outputHeight;
    imgoInfo.imageFormat = eImgFmt_BAYER10_BGGR;
    imgoInfo.rawFormat = PURE_RAW;
    imgoInfo.pool.bufNum = m_num_buffers;
    streamInfos.push_back(imgoInfo);
    engineType = RAW;

    pipelineDeploy = camsysDeploy->getPipeline();
    pipelineDeploy->setSensor(sensorInfo);
    pipelineDeploy->setStream(streamInfos);
    pipelineDeploy->setEngine(engineType);

    resultCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    IPipeMgr::PipelineDeployStatus buildStatus =
        pipeMgr->tryBuild(camsysDeploy, resultCamsysDeploy);
    status = std::get<2>(buildStatus.begin()->second);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment build error";
      TimerStop();
      return;
    }

    streamInfos.clear();

    // check IMGO sizeimage and allocate dma buffer
    std::shared_ptr<IPipelineDeployment> pipe =
        resultCamsysDeploy->getPipeline(sensorInfo.id);

    if (pipe->getSensorId() != sensorInfo.id) {
      EXPECT_EQ(pipe->getSensorId(), sensorInfo.id)
          << "result deployment not found";
      TimerStop();
      return;
    }
    uint32_t imgo_buffer_size;
    auto& resultInfos = pipe->getStreamInfo();

    std::vector<std::shared_ptr<mcam::IImageBuffer>> imgoMappedBufPool;

    for (StreamInfo& info : resultInfos) {
      switch (info.nodeId) {
        case NODE_ID_MAIN_STREAM:
          // allocate imgo buffer
          if (prepareStreamBuf(testCaseName_, this, info, imgoFdPool,
                               imgoMappedBufPool, imgo_buffer_size) !=
              (int32_t)isp7::EPipeMgr::NO_ERROR)
            return;
          // put imgo info in streamInfos
          streamInfos.push_back(info);
          break;
        default:
          break;
      }
    }

    configCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    configPipelineDeploy = configCamsysDeploy->getPipeline();

    configPipelineDeploy->setSensor(sensorInfo);
    configPipelineDeploy->setStream(streamInfos);
    configPipelineDeploy->setEngine(engineType);

    if (configPipelineDeploy->getSensorId() != sensorInfo.id) {
      EXPECT_EQ(configPipelineDeploy->getSensorId(), sensorInfo.id)
          << "config pipeline sensor info error";
      TimerStop();
      return;
    }

    // acquire request
    license = pipeMgr->acquire();
    if (license == nullptr) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "acquire request license error";
      TimerStop();
      return;
    }

    IPipeMgr::PipelineDeployStatus configureStatus =
        pipeMgr->configure(configCamsysDeploy, license);
    status = std::get<2>(configureStatus.begin()->second);
    if (status != (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment configure fail";
      TimerStop();
      return;
    }

    requestfd_pool.requestFD_index = 0;
    int request_index = requestfd_pool.requestFD_index;

    // check current camsys deployment
    camsysDeploy = pipeMgr->getCurrentDeployment();
    camsysDeploy->dump();

    std::shared_ptr<ISensorPipeProvider> sensorPipeMgr =
        pipeMgr->getSensorPipeProvider();

    // create sensor pipe
    sensorPipe = sensorPipeMgr->createSensorPipe(sensorInfo.id);
    if (sensorPipe == NULL) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "create sensor pipe fail:" << sensorInfo.id;
      TimerStop();
      return;
    }

    int round = 0;
    SensorPipeJob* job = new SensorPipeJob(round);

    // no sensor so no need to set sensor ctrl

    /* Enqueue buffers */
    // enqueue
    ASSERT_GT(imgoFdPool.size(), 0) << "imgo buffer fd pool is empty";
    struct DataInfo imgoData = {
        .id = NODE_ID_MAIN_STREAM,
        .fd = imgoFdPool.at(round),
    };
    job->node_data.push_back(imgoData);
    sensorPipe->enque(*job, std::move(license));

    /* Stream on */
    // start
    sensorPipe->start();

    for (i = 1; i < m_num_buffers; i++) {
      /* Dequeue buffers */
      // dequeue
      status = sensorPipe->deque(*job);
      if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
        EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "deque fail";
        TimerStop();
        return;
      }

      /* SOF event waiting */
      // listen to event
      SofEvent event;
      int64_t msg = 0;
      status = sensorPipe->waitSof(msg, event);
      if (status != true) {
        EXPECT_EQ(status, true) << "listen to event fail";
        TimerStop();
        return;
      }

      // acquire request
      license = pipeMgr->acquire();

      round++;
      job = new SensorPipeJob(round);

      struct DataInfo imgoData = {
          .id = NODE_ID_MAIN_STREAM,
          .fd = imgoFdPool.at(round),
      };
      job->node_data.push_back(imgoData);
      sensorPipe->enque(*job, std::move(license));
    }

    /* Dequeue buffers */
    // dequeue
    status = sensorPipe->deque(*job);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "deque fail";
      TimerStop();
      return;
    }

    /* Stream off */
    // stop
    sensorPipe->stop();
    sensorPipeMgr->destroySensorPipe(sensorInfo.id);

    /* ION buffer post process */
    // free ION buffer
    for (auto& buf : imgoMappedBufPool) {
      if (buf) {
        LOGD("Free imgo va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // case end
    TimerStop();
  });
  main.detach();
  SetTimerTimeout(8000);
  pipeMgr->cleanInstance();
}

TEST_F(PipeMgrTest,  StreamOnOff) {
  m_num_buffers = 4;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;
  AutoTimer::threadCounter = 1;

  std::thread main([=]() {
    AutoTimer timer(this);
    PipeMgrOperatorHelper pmoh(m_pipemgr, this);

    std::vector<struct pipelineDeplyment> camDp1;
    std::vector<SensorId> sensorPipeIds;

    std::unique_ptr<IRequestLicense> license;

    bool operationResult;
    int32_t status;
    StreamInfo imgoInfo;
    int64_t msg = 0;

    /* set pipelines for tryBuild */
    int numPipeline = 1;
    camDp1 = std::vector<struct pipelineDeplyment>(numPipeline);

    // set sensor for each pipeline ()
    camDp1[0].sensorId = SensorId::MAIN_CAM;
    sensorPipeIds = {MAIN_CAM};
    camDp1[0].engineType = RAW;
    camDp1[0].m2mType = notM2m;

    // set sensorInfo and streamInfos for each pipeline
    setSensorInfo(camDp1[0].sensorInfo, camDp1[0].sensorId, NORMAL,
                  SENSOR_SCENARIO_ID_NORMAL_PREVIEW, 30, this, true);
    dumpSensorInfo(camDp1[0].sensorInfo);

    setStreamInfo(imgoInfo, NODE_ID_MAIN_STREAM, camDp1[0].sensorInfo.size.w,
                  camDp1[0].sensorInfo.size.h, eImgFmt_BAYER10_BGGR, PURE_RAW,
                  m_num_buffers);
    camDp1[0].streamInfos.push_back(imgoInfo);

    /* tryBuild */
    status = pmoh.tryBuild(camDp1);
    ASSERT_TRUE(compare(Comparator::GE, "camsys deployment build error", status,
                 (int32_t)isp7::EPipeMgr::NO_ERROR)) << "tryBuild fail.";

    /* allocate buffers and set pipeline info for configure */
    for (int i = 0; i < camDp1.size(); i++) {
      camDp1[i].imgoFdPools =
        std::vector<std::vector<int>>(camDp1[i].streamInfos.size(),
        std::vector<int>(0));
      camDp1[i].imgoMappedBufPools =
        std::vector<std::vector<std::shared_ptr<mcam::IImageBuffer>>>(
        camDp1[i].streamInfos.size(),
        std::vector<std::shared_ptr<mcam::IImageBuffer>>(0));
    }

    operationResult = pmoh.setConfigure(camDp1);
    ASSERT_TRUE(operationResult) << "setConfig fail.";

    /* configure */
    operationResult = pmoh.configure();
    ASSERT_TRUE(operationResult) << "configure fail.";

    /* dump current camsysDeployment */
    pmoh.dumpCurrentDeployment();

    // /* create sensor pipes */
    std::vector<std::shared_ptr<ISensorPipe>>
      sensorPipes(sensorPipeIds.size(), nullptr);
    for (int i = 0; i < sensorPipeIds.size(); i++) {
      operationResult = pmoh.getSensorPipe(sensorPipeIds[i], sensorPipes[i]);
      ASSERT_TRUE(operationResult) << "get sensorPipe fail.";
    }

    /* Stream On */
    std::shared_ptr<SensorPipeJob> job;
    int round = 0;
    int controlStep = 0;
    sensorPipes[0]->start();


    job.reset(new SensorPipeJob(round));

    /* set per-frame sensor control */
    pmoh.useDefaultSensorCtrl(job, controlStep);

    /* set per-frame stream node */
    std::vector<struct DataInfo> dataInfos;
    // for each pipeline belong to a specific sensor
    for (int pd = 0; pd < camDp1.size(); pd++) {
      if (camDp1[pd].sensorId == sensorPipeIds[0]) {
        // for each stream belong to the pipeline
        for (int nodeIdx = 0; nodeIdx < camDp1[pd].imgoFdPools.size();
          nodeIdx++) {
          ASSERT_GT(camDp1[pd].imgoFdPools[nodeIdx].size(), 0)
            << "imgo buffer fd pool is empty";
          struct DataInfo imgoData = {
              .id = camDp1[pd].streamInfos[nodeIdx].nodeId,
              .fd = camDp1[pd].imgoFdPools[nodeIdx].at(round),
          };
          dataInfos.push_back(imgoData);
        }
      }
    }

    pmoh.setPerFrameNode(job, dataInfos);

    license = pipeMgr->acquire();
    sensorPipes[0]->enque(*job, std::move(license));

    operationResult = pmoh.waitSof(sensorPipes[0], msg);
    ASSERT_TRUE(operationResult) << "waitSof fail.";

    sensorPipes[0]->stop(StopOption::KEEP_LINK_AND_BUF);
    sensorPipes[0]->start();

    license = pipeMgr->acquire();
    sensorPipes[0]->enque(*job, std::move(license));

    sensorPipes[0]->stop();

#if 1
    bool gotdue = sensorPipes[0]->waitRequestDue(msg);
    std::cerr << "wait request due is complete" << std::endl;
    EXPECT_EQ(gotdue, false) << "eventloop is not stopped";
#else
    bool gotdue = sensorPipes[0]->waitSof(msg, event);
    std::cerr << "wait sof is complete" << std::endl;
    EXPECT_EQ(gotdue, false) << "eventloop is not stopped";
#endif

    /* streamOff */
    pmoh.streamOffSensorPipes(sensorPipes);
    pmoh.freeMappedBuffer(camDp1);
  });

  std::thread slave([=]() {
    std::shared_ptr<ISensorPipeProvider> sensorPipeMgr =
        pipeMgr->getSensorPipeProvider();
    std::shared_ptr<ISensorPipe> sensorPipe;
    int64_t msg = 0;

    sensorPipe = sensorPipeMgr->createSensorPipe(SensorId::MAIN_CAM);
    usleep(2000000);
    /* expect the eventloop not stop */
#if 1
    sensorPipe->signalRequestDue(msg);
    std::cerr << "signal request due" << std::endl;
#else
    sensorPipe->signalSof(msg);
    std::cerr << "signal sof" << std::endl;
#endif
  });

  main.detach();
  slave.detach();
  SetTimerTimeout(8000);
}

TEST_F(PipeMgrTest, SingleStreamWithSensor1) {
  m_num_buffers = 4;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;
  AutoTimer::threadCounter = 1;

  std::thread main([=]() {
    AutoTimer timer(this);
    PipeMgrOperatorHelper pmoh(m_pipemgr, this);

    std::vector<struct pipelineDeplyment> camDp1;
    std::vector<SensorId> sensorPipeIds;

    std::unique_ptr<IRequestLicense> license;

    bool operationResult;
    int32_t status;
    StreamInfo imgoInfo;
    int64_t msg = 0;

    /* set pipelines for tryBuild */
    int numPipeline = 1;
    camDp1 = std::vector<struct pipelineDeplyment>(numPipeline);

    // set sensor for each pipeline ()
    camDp1[0].sensorId = SensorId::MAIN_CAM;
    sensorPipeIds = {MAIN_CAM};
    camDp1[0].engineType = RAW;
    camDp1[0].m2mType = notM2m;

    // set sensorInfo and streamInfos for each pipeline
    for (int i = 0; i < camDp1.size(); i++) {
      setSensorInfo(camDp1[i].sensorInfo, camDp1[i].sensorId, NORMAL,
                    SENSOR_SCENARIO_ID_NORMAL_PREVIEW, 30, this, true);
      dumpSensorInfo(camDp1[i].sensorInfo);

      setStreamInfo(imgoInfo, NODE_ID_MAIN_STREAM, camDp1[i].sensorInfo.size.w,
                    camDp1[i].sensorInfo.size.h, eImgFmt_BAYER10_BGGR, PURE_RAW,
                    m_num_buffers);

      camDp1[i].streamInfos.push_back(imgoInfo);
    }

    /* tryBuild */
    status = pmoh.tryBuild(camDp1);
    ASSERT_TRUE(compare(Comparator::GE, "camsys deployment build error", status,
                 (int32_t)isp7::EPipeMgr::NO_ERROR)) << "tryBuild fail.";

    /* allocate buffers and set pipeline info for configure */
    for (int i = 0; i < camDp1.size(); i++) {
      camDp1[i].imgoFdPools =
        std::vector<std::vector<int>>(camDp1[i].streamInfos.size(),
        std::vector<int>(0));
      camDp1[i].imgoMappedBufPools =
        std::vector<std::vector<std::shared_ptr<mcam::IImageBuffer>>>(
        camDp1[i].streamInfos.size(),
        std::vector<std::shared_ptr<mcam::IImageBuffer>>(0));
    }

    operationResult = pmoh.setConfigure(camDp1);
    ASSERT_TRUE(operationResult) << "setConfig fail.";

    // /* configure */
    operationResult = pmoh.configure();
    ASSERT_TRUE(operationResult) << "configure fail.";

    /* dump current camsysDeployment */
    pmoh.dumpCurrentDeployment();

    /* create sensor pipes */
    std::vector<std::shared_ptr<ISensorPipe>>
      sensorPipes(sensorPipeIds.size(), nullptr);
    for (int i = 0; i < sensorPipeIds.size(); i++) {
      operationResult = pmoh.getSensorPipe(sensorPipeIds[i], sensorPipes[i]);
      ASSERT_TRUE(operationResult) << "get sensorPipe fail.";
    }

    /* Stream On */
    std::shared_ptr<SensorPipeJob> job;
    for (int i = 0; i < sensorPipeIds.size(); i++) {
      int round = 0;
      int controlStep = 0;
      sensorPipes[i]->start();

      for (int bufferIdx = 0; bufferIdx < m_num_buffers; ++bufferIdx) {
        job.reset(new SensorPipeJob(round));

        /* set per-frame sensor control */
        pmoh.useDefaultSensorCtrl(job, controlStep);

        /* set per-frame stream node */
        std::vector<struct DataInfo> dataInfos;
        // for each pipeline belong to a specific sensor
        for (int pd = 0; pd < camDp1.size(); pd++) {
          if (camDp1[pd].sensorId == sensorPipeIds[i]) {
            // for each stream belong to the pipeline
            for (int nodeIdx = 0; nodeIdx < camDp1[pd].imgoFdPools.size();
              nodeIdx++) {
              ASSERT_GT(camDp1[pd].imgoFdPools[nodeIdx].size(), 0)
                << "imgo buffer fd pool is empty";
              struct DataInfo imgoData = {
                  .id = camDp1[pd].streamInfos[nodeIdx].nodeId,
                  .fd = camDp1[pd].imgoFdPools[nodeIdx].at(round),
              };
              dataInfos.push_back(imgoData);
            }
          }
        }

        pmoh.setPerFrameNode(job, dataInfos);

        license = pipeMgr->acquire();
        sensorPipes[i]->enque(*job, std::move(license));

        operationResult = pmoh.deque(sensorPipes[i], job);
        ASSERT_TRUE(operationResult) << "deque fail.";

        operationResult = pmoh.waitSof(sensorPipes[i], msg);
        ASSERT_TRUE(operationResult) << "waitSof fail.";

        ++round;
        ++controlStep;
      }
    }

    /* streamOff */
    pmoh.streamOffSensorPipes(sensorPipes);
    pmoh.freeMappedBuffer(camDp1);
  });
  main.detach();
  SetTimerTimeout(8000);
}

TEST_F(PipeMgrTest, SingleStreamWithSensor1SUBCAM) {
  TimerStart();
  m_num_buffers = 4;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;

  std::thread main([=]() {
    {
      int32_t status = (int32_t)isp7::EPipeMgr::NO_ERROR;
      int media_index;
      int i;
      MSize sensorSize;

      std::vector<int> imgoFdPool;
      std::unique_ptr<IRequestLicense> license;
      std::shared_ptr<ICamsysDeployment> camsysDeploy;
      std::shared_ptr<ICamsysDeployment> resultCamsysDeploy;
      std::shared_ptr<IPipelineDeployment> pipelineDeploy;
      std::shared_ptr<ICamsysDeployment> configCamsysDeploy;
      std::shared_ptr<IPipelineDeployment> configPipelineDeploy;
      std::shared_ptr<ISensorPipe> sensorPipe;

      SensorInfo sensorInfo;
      std::vector<StreamInfo> streamInfos;
      StreamInfo imgoInfo;
      EngineType engineType;

      // config pipeline by the order:
      // 1. sensor
      // 2. dma output
      // 3. engine type constraint
      // 4. raw resource usage limit
      // 5. bin split on/off
      // 6. frz on/off
      std::shared_ptr<ICamsysDeploymentBuilder> camsysDeployBuilder =
          IPipeMgr::getInstance()->getDeploymentBuilder();

      camsysDeploy = camsysDeployBuilder->createCamsysDeployment();

      // TODO(MTK): test all available sensors
      sensorInfo.id = SensorId::SUB_CAM;
      sensorInfo.sensorMode = NORMAL;
      sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_NORMAL_PREVIEW;
      // sensorInfo.size.w = 2320;
      // sensorInfo.size.h = 1744;
      ASSERT_TRUE(GetSensorSize(
        isp7::SensorId(sensorInfo.id),
        SENSOR_SCENARIO_ID_ENUM(sensorInfo.sensorScenario),
        sensorInfo.size));
      sensorInfo.fps = 30;

      const float aspectRatio =
        sensorInfo.size.w / static_cast<float>(sensorInfo.size.h);

      LOGD("size(%dx%d) sensorMode(%u) aspectRatio(%.2f)",
        sensorInfo.size.w, sensorInfo.size.h,
        sensorInfo.sensorMode, aspectRatio);

      imgoInfo.nodeId = NODE_ID_MAIN_STREAM;
      imgoInfo.size.w = sensorInfo.size.w;
      imgoInfo.size.h = sensorInfo.size.h;
      imgoInfo.imageFormat = eImgFmt_BAYER10_BGGR;
      imgoInfo.rawFormat = PURE_RAW;
      imgoInfo.pool.bufNum = m_num_buffers;
      streamInfos.push_back(imgoInfo);
      engineType = RAW;

      pipelineDeploy = camsysDeploy->getPipeline();
      pipelineDeploy->setSensor(sensorInfo);
      pipelineDeploy->setStream(streamInfos);
      pipelineDeploy->setEngine(engineType);

      resultCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
      IPipeMgr::PipelineDeployStatus buildStatus =
          pipeMgr->tryBuild(camsysDeploy, resultCamsysDeploy);
      status = std::get<2>(buildStatus.begin()->second);
      if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
        EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "camsys deployment build error";
        TimerStop();
        return;
      }

      streamInfos.clear();

      // check IMGO sizeimage and allocate dma buffer
      std::shared_ptr<IPipelineDeployment> pipe =
          resultCamsysDeploy->getPipeline(sensorInfo.id);
      sensorInfo = pipe->getSensorInfo();
      auto& resultInfos = pipe->getStreamInfo();
      uint32_t imgo_buffer_size;
      std::vector<std::shared_ptr<mcam::IImageBuffer>> imgoMappedBufPool;

      for (StreamInfo& info : resultInfos) {
        LOGD("result streamInfo: node(%d) size(%dx%d)",
          info.nodeId, info.size.w, info.size.h);
        const auto bufferName = std::to_string(info.nodeId);
        switch (info.nodeId) {
          case NODE_ID_MAIN_STREAM:
            // allocate imgo buffer
            if (prepareStreamBuf(testCaseName_, this, info, imgoFdPool,
                                imgoMappedBufPool, imgo_buffer_size) !=
                (int32_t)isp7::EPipeMgr::NO_ERROR)
              return;
            // put imgo info in streamInfos
            streamInfos.push_back(info);
            break;
          default:
            break;
        }
      }

      configCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
      configPipelineDeploy = configCamsysDeploy->getPipeline();

      configPipelineDeploy->setSensor(sensorInfo);
      configPipelineDeploy->setStream(streamInfos);
      configPipelineDeploy->setEngine(engineType);

      IPipeMgr::PipelineDeployStatus configureStatus =
          pipeMgr->configure(configCamsysDeploy, license);
      status = std::get<2>(configureStatus.begin()->second);
      if (status != (int32_t)isp7::EPipeMgr::NO_ERROR) {
        EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "camsys deployment configure";
        TimerStop();
        return;
      }

      // acquire request
      license = pipeMgr->acquire();
      if (license == nullptr) {
        status = -1;
        EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "acquire request license error";
        TimerStop();
        return;
      }

      // check current camsys deployment
      camsysDeploy = pipeMgr->getCurrentDeployment();
      camsysDeploy->dump();

      std::shared_ptr<ISensorPipeProvider> sensorPipeMgr =
          pipeMgr->getSensorPipeProvider();

      // create sensor pipe
      sensorPipe = sensorPipeMgr->createSensorPipe(sensorInfo.id);
      if (sensorPipe == NULL) {
        status = -1;
        EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "create sensor pipe fail:" << sensorInfo.id;
        TimerStop();
        return;
      }
      LOGD("20220331 sensorPipeID(%d)", sensorPipe->getId());
      // prior start sensor
      status = sensorPipe->startSensor();
      ASSERT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "prior start sensor fail:" << sensorInfo.id;

      // create SensorJob
      std::unique_ptr<SensorPipeJob> job;

      // set sensor ctrl
      const int gainControlBase = 64;
      const int gainControlStepValue = 96 / 10;
      const int exposureControlBase = 20000;
      const int exposureControlStepValue = 6550 / 10;
      int round = 0;
      int controlStep = 0;

      /* Stream on */
      // start
      sensorPipe->start();

      for (i = 0; i < m_num_buffers; ++i) {
        job.reset(new SensorPipeJob(round));

        int shutter =
          exposureControlBase + exposureControlStepValue * controlStep;
        int gain = gainControlBase + gainControlStepValue * controlStep;

        job->front_end_data.sensor_setting.exposure.cnt = 1;
        job->front_end_data.sensor_setting.exposure.table[0].mode = 0;
        job->front_end_data.sensor_setting.exposure.table[0].exposure_line = 0;
        job->front_end_data.sensor_setting.exposure.table[0].afe_gain = 0;

        /* Enqueue buffers */
        // enqueue
        ASSERT_GT(imgoFdPool.size(), 0) << "imgo buffer fd pool is empty";
        struct DataInfo imgoData = {
            .id = NODE_ID_MAIN_STREAM,
            .fd = imgoFdPool.at(round),
        };
        job->node_data.push_back(imgoData);
        sensorPipe->enque(*job, std::move(license));

        /* Dequeue buffers */
        // dequeue
        status = sensorPipe->deque(*job);
        if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
          EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
              << "deque fail";
          TimerStop();
          return;
        }

        /* SOF event waiting */
        // listen to event
        SofEvent event;
        int64_t msg = 0;
        status = sensorPipe->waitSof(msg, event);
        if (status != true) {
          EXPECT_EQ(status, true) << "listen to event fail";
          TimerStop();
          return;
        }

        // acquire request
        license = pipeMgr->acquire();

        ++round;
        ++controlStep;
      }

      /* Stream off */
      // stop
      sensorPipe->stop();
      sensorPipeMgr->destroySensorPipe(sensorInfo.id);

      /* ION buffer post process */
      // free ION buffer
      for (auto& buf : imgoMappedBufPool) {
        if (buf) {
          LOGD("Free imgo va:0x%x", buf->getBufVA(0));
          buf->unlockBuf(testCaseName_);
        }
      }
    }
    // case end
    TimerStop();
  });
  main.detach();
  SetTimerTimeout(10000);
}

TEST_F(PipeMgrTest, SingleStreamWithSensor12OfflineSwitch) {
  TimerStart();
  m_num_buffers = 4;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;

  std::thread main([=]() {
    int32_t status = (int32_t)isp7::EPipeMgr::NO_ERROR;
    int media_index;
    int i;
    MSize sensorSize;

    std::vector<int> imgoFdPool;
    std::unique_ptr<IRequestLicense> license;
    std::shared_ptr<ICamsysDeployment> camsysDeploy;
    std::shared_ptr<ICamsysDeployment> resultCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> pipelineDeploy;
    std::shared_ptr<ICamsysDeployment> configCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> configPipelineDeploy;
    std::shared_ptr<ISensorPipe> sensorPipe;

    SensorInfo sensorInfo;
    std::vector<StreamInfo> streamInfos;
    StreamInfo imgoInfo;
    EngineType engineType;

    // config pipeline by the order:
    // 1. sensor
    // 2. dma output
    // 3. engine type constraint
    // 4. raw resource usage limit
    // 5. bin split on/off
    // 6. frz on/off
    std::shared_ptr<ICamsysDeploymentBuilder> camsysDeployBuilder =
        IPipeMgr::getInstance()->getDeploymentBuilder();

    camsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    // TODO(MTK): test all available sensors
    sensorInfo.id = SensorId::MAIN_CAM;
    sensorInfo.sensorMode = NORMAL;
    sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_NORMAL_PREVIEW;
    ASSERT_TRUE(GetSensorSize(
      isp7::SensorId(sensorInfo.id),
      SENSOR_SCENARIO_ID_ENUM(sensorInfo.sensorScenario),
      sensorInfo.size));
    sensorInfo.fps = 30;

    const float aspectRatio =
      sensorInfo.size.w / static_cast<float>(sensorInfo.size.h);

    LOGD("size(%dx%d) sensorMode(%u) aspectRatio(%.2f)",
      sensorInfo.size.w, sensorInfo.size.h,
      sensorInfo.sensorMode, aspectRatio);

    imgoInfo.nodeId = NODE_ID_MAIN_STREAM;
    imgoInfo.size.w = sensorInfo.size.w;
    imgoInfo.size.h = sensorInfo.size.h;
    imgoInfo.imageFormat = eImgFmt_BAYER10_BGGR;
    imgoInfo.rawFormat = PURE_RAW;
    imgoInfo.pool.bufNum = m_num_buffers;
    streamInfos.push_back(imgoInfo);
    engineType = RAW;

    pipelineDeploy = camsysDeploy->getPipeline();
    pipelineDeploy->setSensor(sensorInfo);
    pipelineDeploy->setStream(streamInfos);
    pipelineDeploy->setEngine(engineType);

    resultCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    IPipeMgr::PipelineDeployStatus buildStatus =
        pipeMgr->tryBuild(camsysDeploy, resultCamsysDeploy);
    status = std::get<2>(buildStatus.begin()->second);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment build error";
      TimerStop();
      return;
    }

    streamInfos.clear();

    // check IMGO sizeimage and allocate dma buffer
    std::shared_ptr<IPipelineDeployment> pipe =
        resultCamsysDeploy->getPipeline(sensorInfo.id);
    sensorInfo = pipe->getSensorInfo();
    auto& resultInfos = pipe->getStreamInfo();
    uint32_t imgo_buffer_size;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> imgoMappedBufPool;

    for (StreamInfo& info : resultInfos) {
      LOGD("result streamInfo: node(%d) size(%dx%d)",
        info.nodeId, info.size.w, info.size.h);
      const auto bufferName = std::to_string(info.nodeId);
      switch (info.nodeId) {
        case NODE_ID_MAIN_STREAM:
          // allocate imgo buffer
          if (prepareStreamBuf(testCaseName_, this, info, imgoFdPool,
                              imgoMappedBufPool, imgo_buffer_size) !=
              (int32_t)isp7::EPipeMgr::NO_ERROR)
            return;
          // put imgo info in streamInfos
          streamInfos.push_back(info);
          break;
        default:
          break;
      }
    }

    configCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    configPipelineDeploy = configCamsysDeploy->getPipeline();

    // first configure sensor only
    configPipelineDeploy->setSensor(sensorInfo);
    IPipeMgr::PipelineDeployStatus configureStatus =
        pipeMgr->configure(configCamsysDeploy, nullptr);
    status = std::get<2>(configureStatus.begin()->second);
    ASSERT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
        << "sensor-only deployment configure fail";

    // check current camsys deployment
    camsysDeploy = pipeMgr->getCurrentDeployment();
    camsysDeploy->dump();
    // create sensor pipe
    std::shared_ptr<ISensorPipeProvider> sensorPipeMgr =
        pipeMgr->getSensorPipeProvider();
    sensorPipe = sensorPipeMgr->createSensorPipe(sensorInfo.id);
    if (sensorPipe == NULL) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "create sensor pipe fail:" << sensorInfo.id;
      TimerStop();
      return;
    }

    // prior start sensor
    status = sensorPipe->startSensor();
    ASSERT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
        << "prior start sensor fail:" << sensorInfo.id;

    // configure camsys-only part
    sensorInfo.bypass = true;
    configPipelineDeploy->setSensor(sensorInfo);
    configPipelineDeploy->setStream(streamInfos);
    configPipelineDeploy->setEngine(engineType);
    configureStatus = pipeMgr->configure(configCamsysDeploy, nullptr);
    status = std::get<2>(configureStatus.begin()->second);
    if (status != (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment configure";
      TimerStop();
      return;
    }

    // acquire request
    license = pipeMgr->acquire();
    if (license == nullptr) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "acquire request license error";
      TimerStop();
      return;
    }

    // create SensorJob
    std::unique_ptr<SensorPipeJob> job;

    // set sensor ctrl
    const int gainControlBase = 64;
    const int gainControlStepValue = 96 / 10;
    const int exposureControlBase = 20000;
    const int exposureControlStepValue = 6550 / 10;
    int round = 0;
    int controlStep = 0;

    /* Stream on */
    // start
    sensorPipe->start();

    for (i = 0; i < m_num_buffers; ++i) {
      job.reset(new SensorPipeJob(round));

      int shutter =
        exposureControlBase + exposureControlStepValue * controlStep;
      int gain = gainControlBase + gainControlStepValue * controlStep;

      job->front_end_data.sensor_setting.exposure.cnt = 1;
      job->front_end_data.sensor_setting.exposure.table[0].mode = 0;
      job->front_end_data.sensor_setting.exposure.table[0].exposure_line = 0;
      job->front_end_data.sensor_setting.exposure.table[0].afe_gain = 0;

      /* Enqueue buffers */
      // enqueue
      ASSERT_GT(imgoFdPool.size(), 0) << "imgo buffer fd pool is empty";
      struct DataInfo imgoData = {
          .id = NODE_ID_MAIN_STREAM,
          .fd = imgoFdPool.at(round),
      };
      job->node_data.push_back(imgoData);
      sensorPipe->enque(*job, std::move(license));

      /* Dequeue buffers */
      // dequeue
      status = sensorPipe->deque(*job);
      if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
        EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "deque fail";
        TimerStop();
        return;
      }

      /* SOF event waiting */
      // listen to event
      SofEvent event;
      int64_t msg = 0;
      status = sensorPipe->waitSof(msg, event);
      if (status != true) {
        EXPECT_EQ(status, true) << "listen to event fail";
        TimerStop();
        return;
      }

      // acquire request
      license = pipeMgr->acquire();

      ++round;
      ++controlStep;
    }

    /* Stream off */
    // stop
    sensorPipe->stopSensor();
    sensorPipe->stop();
    sensorPipeMgr->destroySensorPipe(sensorInfo.id);

    /* Sensor2 */


    camsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    // TODO(MTK): test all available sensors
    sensorInfo.id = SensorId::SUB_CAM;
    sensorInfo.sensorMode = NORMAL;
    sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_NORMAL_PREVIEW;
    ASSERT_TRUE(GetSensorSize(
      isp7::SensorId(sensorInfo.id),
      SENSOR_SCENARIO_ID_ENUM(sensorInfo.sensorScenario),
      sensorInfo.size));
    sensorInfo.fps = 30;
    sensorInfo.bypass = false;

    imgoInfo.nodeId = NODE_ID_MAIN_STREAM;
    imgoInfo.size.w = sensorInfo.size.w;
    imgoInfo.size.h = sensorInfo.size.h;
    imgoInfo.imageFormat = eImgFmt_BAYER10_BGGR;
    imgoInfo.rawFormat = PURE_RAW;
    imgoInfo.pool.bufNum = m_num_buffers;
    streamInfos.push_back(imgoInfo);
    engineType = RAW;

    pipelineDeploy = camsysDeploy->getPipeline();
    pipelineDeploy->setSensor(sensorInfo);
    pipelineDeploy->setStream(streamInfos);
    pipelineDeploy->setEngine(engineType);

    resultCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    buildStatus = pipeMgr->tryBuild(camsysDeploy, resultCamsysDeploy);
    status = std::get<2>(buildStatus.begin()->second);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment build error";
      TimerStop();
      return;
    }

    streamInfos.clear();

    resultCamsysDeploy->dump();
    // check IMGO sizeimage and allocate dma buffer
    pipe = resultCamsysDeploy->getPipeline(sensorInfo.id);

    sensorInfo = pipe->getSensorInfo();

    auto& resultInfos2 = pipe->getStreamInfo();

    // free ION buffer
    for (auto& buf : imgoMappedBufPool) {
      if (buf) {
        LOGD("Free imgo va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    imgoMappedBufPool.clear();

    for (StreamInfo& info : resultInfos2) {
      switch (info.nodeId) {
        case NODE_ID_MAIN_STREAM:
          // allocate imgo buffer
          if (prepareStreamBuf(testCaseName_, this, info, imgoFdPool,
                               imgoMappedBufPool, imgo_buffer_size) !=
              (int32_t)isp7::EPipeMgr::NO_ERROR)
            return;
          // put imgo info in streamInfos
          streamInfos.push_back(info);
          break;
        default:
          break;
      }
    }

    configCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    configPipelineDeploy = configCamsysDeploy->getPipeline();

    // first configure sensor only
    configPipelineDeploy->setSensor(sensorInfo);

    configCamsysDeploy->dump();
    configureStatus = pipeMgr->configure(configCamsysDeploy, nullptr);
    status = std::get<2>(configureStatus.begin()->second);
    ASSERT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
        << "sensor-only deployment configure fail";

    std::shared_ptr<ISensorPipe> sensorPipe2;
    sensorPipe2 = sensorPipeMgr->createSensorPipe(sensorInfo.id);
    ASSERT_NE(sensorPipe2, nullptr)
        << "create sensor pipe fail:" << sensorInfo.id;

    // prior start sensor
    status = sensorPipe2->startSensor();
    ASSERT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
        << "prior start sensor fail:" << sensorInfo.id;

    // configure camsys-only part
    sensorInfo.bypass = true;
    configPipelineDeploy->setSensor(sensorInfo);
    configPipelineDeploy->setStream(streamInfos);
    configPipelineDeploy->setEngine(engineType);
    configureStatus = pipeMgr->configure(configCamsysDeploy, nullptr);
    status = std::get<2>(configureStatus.begin()->second);
    ASSERT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
        << "camsys-only deployment configure fail";

    // enque
    // acquire request
    license = pipeMgr->acquire();
    ASSERT_NE(license, nullptr) << "acquire request license error";

    round = 0;
    job.reset(new SensorPipeJob(round));

    // set sensor ctrl
    controlStep = 0;
    /* Stream on */
    // start
    sensorPipe2->start();

    for (i = 0; i < m_num_buffers; ++i) {
      job.reset(new SensorPipeJob(round));

      int shutter =
        exposureControlBase + exposureControlStepValue * controlStep;
      int gain = gainControlBase + gainControlStepValue * controlStep;

      job->front_end_data.sensor_setting.exposure.cnt = 1;
      job->front_end_data.sensor_setting.exposure.table[0].mode = 0;
      job->front_end_data.sensor_setting.exposure.table[0].exposure_line = 0;
      job->front_end_data.sensor_setting.exposure.table[0].afe_gain = 0;

      /* Enqueue buffers */
      // enqueue
      ASSERT_GT(imgoFdPool.size(), 0) << "imgo buffer fd pool is empty";
      struct DataInfo imgoData = {
          .id = NODE_ID_MAIN_STREAM,
          .fd = imgoFdPool.at(round),
      };
      job->node_data.push_back(imgoData);
      sensorPipe2->enque(*job, std::move(license));

      /* Dequeue buffers */
      // dequeue
      status = sensorPipe2->deque(*job);
      if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
        EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "deque fail";
        TimerStop();
        return;
      }

      /* SOF event waiting */
      // listen to event
      SofEvent event;
      int64_t msg = 0;
      status = sensorPipe2->waitSof(msg, event);
      if (status != true) {
        EXPECT_EQ(status, true) << "listen to event fail";
        TimerStop();
        return;
      }

      // acquire request
      license = pipeMgr->acquire();

      ++round;
      ++controlStep;
    }

    /* Stream off */
    // stop
    sensorPipe2->stop();
    sensorPipeMgr->destroySensorPipe(sensorInfo.id);

    /* ION buffer post process */
    // free ION buffer
    for (auto& buf : imgoMappedBufPool) {
      if (buf) {
        LOGD("Free imgo va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // case end
    TimerStop();
  });
  main.detach();
  SetTimerTimeout(10000);
}

TEST_F(PipeMgrTest, SingleStreamYUVO1GRBWithSensor1) {
  TimerStart();
  m_num_buffers = 4;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;

  std::thread main([=]() {
    int32_t status = (int32_t)isp7::EPipeMgr::NO_ERROR;
    int media_index;
    int i;
    MSize sensorSize;
    int outputWidth;
    int outputHeight;

    std::vector<int> imgoFdPool;
    std::vector<int> yuvo1FdPool;
    std::unique_ptr<IRequestLicense> license;
    std::shared_ptr<ICamsysDeployment> camsysDeploy;
    std::shared_ptr<ICamsysDeployment> resultCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> pipelineDeploy;
    std::shared_ptr<ICamsysDeployment> configCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> configPipelineDeploy;
    std::shared_ptr<ISensorPipe> sensorPipe;

    SensorInfo sensorInfo;
    std::vector<StreamInfo> streamInfos;
    StreamInfo imgoInfo;
    StreamInfo yuvo1Info;
    EngineType engineType;

    // config pipeline by the order:
    // 1. sensor
    // 2. dma output
    // 3. engine type constraint
    // 4. raw resource usage limit
    // 5. bin split on/off
    // 6. frz on/off
    std::shared_ptr<ICamsysDeploymentBuilder> camsysDeployBuilder =
        IPipeMgr::getInstance()->getDeploymentBuilder();

    camsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    // TODO(MTK): test all available sensors
    sensorInfo.id = SensorId::MAIN_CAM;
    sensorInfo.sensorMode = NORMAL;
    sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_NORMAL_PREVIEW;
    ASSERT_TRUE(GetSensorSize(
        isp7::SensorId(sensorInfo.id),
        SENSOR_SCENARIO_ID_ENUM(sensorInfo.sensorScenario), sensorInfo.size));
    sensorInfo.fps = 30;

    outputWidth = sensorInfo.size.w;
    outputHeight = sensorInfo.size.h;

    const float aspectRatio =
        sensorInfo.size.w / static_cast<float>(sensorInfo.size.h);

    LOGD("size(%dx%d) sensorMode(%u) aspectRatio(%.2f)", sensorInfo.size.w,
         sensorInfo.size.h, sensorInfo.sensorMode, aspectRatio);

    imgoInfo.nodeId = NODE_ID_MAIN_STREAM;
    imgoInfo.size.w = sensorInfo.size.w;
    imgoInfo.size.h = sensorInfo.size.h;
    imgoInfo.imageFormat = eImgFmt_BAYER10_BGGR;
    imgoInfo.rawFormat = PURE_RAW;
    imgoInfo.pool.bufNum = m_num_buffers;
    streamInfos.push_back(imgoInfo);

    setStreamInfo(yuvo1Info, NODE_ID_YUVO_1, outputWidth, outputHeight,
                  eImgFmt_FG_BAYER12_PAK_3PLANE, PURE_RAW,
                  m_num_buffers);
    streamInfos.push_back(yuvo1Info);

    engineType = RAW;

    pipelineDeploy = camsysDeploy->getPipeline();
    pipelineDeploy->setSensor(sensorInfo);
    pipelineDeploy->setStream(streamInfos);
    pipelineDeploy->setEngine(engineType);

    resultCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    IPipeMgr::PipelineDeployStatus buildStatus =
        pipeMgr->tryBuild(camsysDeploy, resultCamsysDeploy);
    status = std::get<2>(buildStatus.begin()->second);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment build error";
      TimerStop();
      return;
    }

    streamInfos.clear();

    // check IMGO sizeimage and allocate dma buffer
    std::shared_ptr<IPipelineDeployment> pipe =
        resultCamsysDeploy->getPipeline(sensorInfo.id);
    sensorInfo = pipe->getSensorInfo();
    auto& resultInfos = pipe->getStreamInfo();

    uint32_t imgo_buffer_size;
    uint32_t yuvo1_buffer_size;

    std::vector<std::shared_ptr<mcam::IImageBuffer>> imgoMappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> yuvo1MappedBufPool;

    const auto testCaseName = ::testing::UnitTest::GetInstance()
                                  ->current_test_info()
                                  ->test_case_name();

    for (StreamInfo& info : resultInfos) {
      LOGD("result streamInfo: node(%d) size(%dx%d)", info.nodeId, info.size.w,
           info.size.h);
      const auto bufferName = std::to_string(info.nodeId);
      switch (info.nodeId) {
        case NODE_ID_MAIN_STREAM:
          // allocate imgo buffer
          if (prepareStreamBuf(testCaseName, this, info, imgoFdPool,
                               imgoMappedBufPool, imgo_buffer_size) !=
              (int32_t)isp7::EPipeMgr::NO_ERROR)
            return;
          // put imgo info in streamInfos
          streamInfos.push_back(info);
          break;
        case NODE_ID_YUVO_1:
          if (prepareStreamBuf(testCaseName, this, info, yuvo1FdPool,
                               yuvo1MappedBufPool, yuvo1_buffer_size) !=
              (int32_t)isp7::EPipeMgr::NO_ERROR)
            return;
          streamInfos.push_back(info);
          break;
        default:
          break;
      }
    }

    configCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    configPipelineDeploy = configCamsysDeploy->getPipeline();

    configPipelineDeploy->setSensor(sensorInfo);
    configPipelineDeploy->setStream(streamInfos);
    configPipelineDeploy->setEngine(engineType);

    IPipeMgr::PipelineDeployStatus configureStatus =
        pipeMgr->configure(configCamsysDeploy, license);
    status = std::get<2>(configureStatus.begin()->second);
    if (status != (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment configure";
      TimerStop();
      return;
    }

    // acquire request
    license = pipeMgr->acquire();
    if (license == nullptr) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "acquire request license error";
      TimerStop();
      return;
    }

    // check current camsys deployment
    camsysDeploy = pipeMgr->getCurrentDeployment();
    camsysDeploy->dump();

    std::shared_ptr<ISensorPipeProvider> sensorPipeMgr =
        pipeMgr->getSensorPipeProvider();

    // create sensor pipe
    sensorPipe = sensorPipeMgr->createSensorPipe(sensorInfo.id);
    if (sensorPipe == NULL) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "create sensor pipe fail:" << sensorInfo.id;
      TimerStop();
      return;
    }

    // create SensorJob
    std::unique_ptr<SensorPipeJob> job;

    // set sensor ctrl
    const int gainControlBase = 64;
    const int gainControlStepValue = 96 / 10;
    const int exposureControlBase = 20000;
    const int exposureControlStepValue = 6550 / 10;
    int round = 0;
    int controlStep = 0;

    /* Stream on */
    // start
    sensorPipe->start();

    for (i = 0; i < m_num_buffers; ++i) {
      job.reset(new SensorPipeJob(round));

      int shutter =
          exposureControlBase + exposureControlStepValue * controlStep;
      int gain = gainControlBase + gainControlStepValue * controlStep;

      job->front_end_data.sensor_setting.exposure.cnt = 1;
      job->front_end_data.sensor_setting.exposure.table[0].mode = 1;
      job->front_end_data.sensor_setting.exposure.table[0].exposure_line =
          shutter;
      job->front_end_data.sensor_setting.exposure.table[0].afe_gain = gain;

      /* Enqueue buffers */
      // enqueue
      ASSERT_GT(imgoFdPool.size(), 0) << "imgo buffer fd pool is empty";
      struct DataInfo imgoData = {
          .id = NODE_ID_MAIN_STREAM,
          .fd = imgoFdPool.at(round),
      };
      job->node_data.push_back(imgoData);

      ASSERT_GT(yuvo1FdPool.size(), 0) << "yuvo1 buffer fd pool is empty";
      struct DataInfo yuvo1Data = {
          .id = NODE_ID_YUVO_1,
          .fd = yuvo1FdPool.at(round),
      };
      job->node_data.push_back(yuvo1Data);

      sensorPipe->enque(*job, std::move(license));

      /* Dequeue buffers */
      // dequeue
      status = sensorPipe->deque(*job);
      if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
        EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "deque fail";
        TimerStop();
        return;
      }

      /* SOF event waiting */
      // listen to event
      SofEvent event;
      int64_t msg = 0;
      status = sensorPipe->waitSof(msg, event);
      if (status != true) {
        EXPECT_EQ(status, true) << "listen to event fail";
        TimerStop();
        return;
      }

      /* Get newly acquired RequestLicense from SOF event */
      license = pipeMgr->acquire();

      ++round;
      ++controlStep;
    }

    /* Stream off */
    // stop
    sensorPipe->stop();
    sensorPipeMgr->destroySensorPipe(sensorInfo.id);

    /* ION buffer post process */
    // free ION buffer
    for (auto& buf : imgoMappedBufPool) {
      if (buf) {
        LOGD("Free imgo va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName);
      }
    }

    for (auto& buf : yuvo1MappedBufPool) {
      if (buf) {
        LOGD("Free yuvo1 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName);
      }
    }
    // case end
    TimerStop();
  });
  main.detach();
  SetTimerTimeout(8000);
  pipeMgr->cleanInstance();
}

TEST_F(PipeMgrTest, SingleStreamWithSensor1RequestDue) {
  TimerStart();
  m_num_buffers = 3;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;

  std::thread main([=]() {
    int32_t status = (int32_t)isp7::EPipeMgr::NO_ERROR;
    int media_index;
    int i;
    MSize sensorSize;

    std::vector<int> imgoFdPool;
    std::unique_ptr<IRequestLicense> license;
    std::shared_ptr<ICamsysDeployment> camsysDeploy;
    std::shared_ptr<ICamsysDeployment> resultCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> pipelineDeploy;
    std::shared_ptr<ICamsysDeployment> configCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> configPipelineDeploy;
    std::shared_ptr<ISensorPipe> sensorPipe;

    SensorInfo sensorInfo;
    std::vector<StreamInfo> streamInfos;
    StreamInfo imgoInfo;
    EngineType engineType;

    // config pipeline by the order:
    // 1. sensor
    // 2. dma output
    // 3. engine type constraint
    // 4. raw resource usage limit
    // 5. bin split on/off
    // 6. frz on/off
    std::shared_ptr<ICamsysDeploymentBuilder> camsysDeployBuilder =
        IPipeMgr::getInstance()->getDeploymentBuilder();

    camsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    // TODO(MTK): test all available sensors
    sensorInfo.id = SensorId::MAIN_CAM;
    sensorInfo.sensorMode = NORMAL;
    sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
    ASSERT_TRUE(GetSensorSize(
      isp7::SensorId(sensorInfo.id),
      SENSOR_SCENARIO_ID_ENUM(sensorInfo.sensorScenario),
      sensorInfo.size));
    sensorInfo.fps = 30;

    const float aspectRatio =
      sensorInfo.size.w / static_cast<float>(sensorInfo.size.h);

    LOGD("size(%dx%d) sensorMode(%u) aspectRatio(%.2f)",
      sensorInfo.size.w, sensorInfo.size.h,
      sensorInfo.sensorMode, aspectRatio);

    imgoInfo.nodeId = NODE_ID_MAIN_STREAM;
    imgoInfo.size.w = sensorInfo.size.w;
    imgoInfo.size.h = sensorInfo.size.h;
    imgoInfo.imageFormat = eImgFmt_BAYER10_BGGR;
    imgoInfo.rawFormat = PURE_RAW;
    imgoInfo.pool.bufNum = m_num_buffers;
    streamInfos.push_back(imgoInfo);
    engineType = RAW;

    pipelineDeploy = camsysDeploy->getPipeline();
    pipelineDeploy->setSensor(sensorInfo);
    pipelineDeploy->setStream(streamInfos);
    pipelineDeploy->setEngine(engineType);

    resultCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    IPipeMgr::PipelineDeployStatus buildStatus =
        pipeMgr->tryBuild(camsysDeploy, resultCamsysDeploy);
    status = std::get<2>(buildStatus.begin()->second);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment build error";
      TimerStop();
      return;
    }

    streamInfos.clear();

    // check IMGO sizeimage and allocate dma buffer
    std::shared_ptr<IPipelineDeployment> pipe =
        resultCamsysDeploy->getPipeline(sensorInfo.id);
    sensorInfo = pipe->getSensorInfo();
    auto& resultInfos = pipe->getStreamInfo();
    uint32_t imgo_buffer_size;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> imgoMappedBufPool;

    for (StreamInfo& info : resultInfos) {
      LOGD("result streamInfo: node(%d) size(%dx%d)",
        info.nodeId, info.size.w, info.size.h);
      const auto bufferName = std::to_string(info.nodeId);
      switch (info.nodeId) {
        case NODE_ID_MAIN_STREAM:
          // allocate imgo buffer
          if (prepareStreamBuf(testCaseName_, this, info, imgoFdPool,
                               imgoMappedBufPool, imgo_buffer_size) !=
              (int32_t)isp7::EPipeMgr::NO_ERROR)
            return;
          // put imgo info in streamInfos
          streamInfos.push_back(info);
          break;
        default:
          break;
      }
    }

    configCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    configPipelineDeploy = configCamsysDeploy->getPipeline();

    configPipelineDeploy->setSensor(sensorInfo);
    configPipelineDeploy->setStream(streamInfos);
    configPipelineDeploy->setEngine(engineType);

    IPipeMgr::PipelineDeployStatus configureStatus =
        pipeMgr->configure(configCamsysDeploy, license);
    status = std::get<2>(configureStatus.begin()->second);
    if (status != (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment configure";
      TimerStop();
      return;
    }

    // acquire request
    license = pipeMgr->acquire();
    if (license == nullptr) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "acquire request license error";
      TimerStop();
      return;
    }

    // check current camsys deployment
    camsysDeploy = pipeMgr->getCurrentDeployment();
    camsysDeploy->dump();

    std::shared_ptr<ISensorPipeProvider> sensorPipeMgr =
        pipeMgr->getSensorPipeProvider();

    // create sensor pipe
    sensorPipe = sensorPipeMgr->createSensorPipe(sensorInfo.id);
    if (sensorPipe == NULL) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "create sensor pipe fail:" << sensorInfo.id;
      TimerStop();
      return;
    }

    // create SensorJob
    std::unique_ptr<SensorPipeJob> job;

    // set sensor ctrl
    const int gainControlBase = 64;
    const int gainControlStepValue = 96 / 10;
    const int exposureControlBase = 20000;
    const int exposureControlStepValue = 6550 / 10;
    int round = 0;
    int controlStep = 0;

    /* Stream on */
    // start
    sensorPipe->start();

    for (i = 0; i < m_num_buffers; ++i) {
      job.reset(new SensorPipeJob(round));

      int shutter =
        exposureControlBase + exposureControlStepValue * controlStep;
      int gain = gainControlBase + gainControlStepValue * controlStep;

      job->front_end_data.sensor_setting.exposure.cnt = 1;
      job->front_end_data.sensor_setting.exposure.table[0].mode = 1;
      job->front_end_data.sensor_setting.exposure.table[0].exposure_line =
          shutter;
      job->front_end_data.sensor_setting.exposure.table[0].afe_gain = gain;

      /* Enqueue buffers */
      // enqueue
      ASSERT_GT(imgoFdPool.size(), 0) << "imgo buffer fd pool is empty";
      struct DataInfo imgoData = {
          .id = NODE_ID_MAIN_STREAM,
          .fd = imgoFdPool.at(round),
      };
      job->node_data.push_back(imgoData);
      sensorPipe->enque(*job, std::move(license));

      /* Dequeue buffers */
      // dequeue
      status = sensorPipe->deque(*job);
      if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
        EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "deque fail";
        TimerStop();
        return;
      }

      /* SOF event waiting */
      // listen to event
      SofEvent event;
      int64_t msg = 0;
      status = sensorPipe->waitSof(msg, event);
      if (status != true) {
        EXPECT_EQ(status, true) << "listen to event fail";
        TimerStop();
        return;
      }

      // acquire request
      license = pipeMgr->acquire();

      usleep(25000);

      // listen to Request due
      msg += 2;
      status = sensorPipe->waitRequestDue(msg);
      if (status != true) {
        EXPECT_EQ(status, true) << "listen to request due event fail";
        TimerStop();
        return;
      }

      ++round;
      ++controlStep;
    }

    /* Stream off */
    // stop
    sensorPipe->stop();
    sensorPipeMgr->destroySensorPipe(sensorInfo.id);

    /* ION buffer post process */
    // free ION buffer
    for (auto& buf : imgoMappedBufPool) {
      if (buf) {
        LOGD("Free imgo va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // case end
    TimerStop();
  });
  main.detach();
  SetTimerTimeout(8000);
}

TEST_F(PipeMgrTest, SingleStreamWithSensor1AllDmaBuf) {
  TimerStart();
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;

  std::thread main([=]() {
    int32_t status = (int32_t)isp7::EPipeMgr::NO_ERROR;
    int media_index;
    int i;
    MSize sensorSize;

    std::vector<int> imgoFdPool;
    std::vector<int> metaCfgFdPool;
    std::vector<int> meta0FdPool;
    std::vector<int> meta1FdPool;
    std::vector<int> meta2FdPool;

    std::unique_ptr<IRequestLicense> license;
    std::shared_ptr<ICamsysDeployment> camsysDeploy;
    std::shared_ptr<ICamsysDeployment> resultCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> pipelineDeploy;
    std::shared_ptr<ICamsysDeployment> configCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> configPipelineDeploy;
    std::shared_ptr<ISensorPipe> sensorPipe;

    SensorInfo sensorInfo;
    std::vector<StreamInfo> streamInfos;
    StreamInfo imgoInfo;
    StreamInfo metaStatCfgInfo;
    StreamInfo metaStat0Info;
    StreamInfo metaStat1Info;
    StreamInfo metaStat2Info;
    EngineType engineType;

    // config pipeline by the order:
    // 1. sensor
    // 2. dma output
    // 3. engine type constraint
    // 4. raw resource usage limit
    // 5. bin split on/off
    // 6. frz on/off
    std::shared_ptr<ICamsysDeploymentBuilder> camsysDeployBuilder =
        IPipeMgr::getInstance()->getDeploymentBuilder();

    camsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    // TODO(MTK): test all available sensors
    sensorInfo.id = SensorId::MAIN_CAM;
    sensorInfo.sensorMode = NORMAL;
    sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
    ASSERT_TRUE(GetSensorSize(
      isp7::SensorId(sensorInfo.id),
      SENSOR_SCENARIO_ID_ENUM(sensorInfo.sensorScenario),
      sensorInfo.size));
    sensorInfo.fps = 30;

    const float aspectRatio =
      sensorInfo.size.w / static_cast<float>(sensorInfo.size.h);

    LOGD("size(%dx%d) sensorMode(%u) aspectRatio(%.2f)",
      sensorInfo.size.w, sensorInfo.size.h,
      sensorInfo.sensorMode, aspectRatio);

    imgoInfo.nodeId = NODE_ID_MAIN_STREAM;
    imgoInfo.size.w = sensorInfo.size.w;
    imgoInfo.size.h = sensorInfo.size.h;
    imgoInfo.imageFormat = eImgFmt_BAYER10_BGGR;
    imgoInfo.rawFormat = PURE_RAW;
    streamInfos.push_back(imgoInfo);
    engineType = RAW;

    pipelineDeploy = camsysDeploy->getPipeline();
    pipelineDeploy->setSensor(sensorInfo);
    pipelineDeploy->setStream(streamInfos);
    pipelineDeploy->setEngine(engineType);

    resultCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    IPipeMgr::PipelineDeployStatus buildStatus =
        pipeMgr->tryBuild(camsysDeploy, resultCamsysDeploy);
    status = std::get<2>(buildStatus.begin()->second);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment build error";
      TimerStop();
      return;
    }

    streamInfos.clear();

    // check IMGO sizeimage and allocate dma buffer
    std::shared_ptr<IPipelineDeployment> pipe =
        resultCamsysDeploy->getPipeline(sensorInfo.id);
    sensorInfo = pipe->getSensorInfo();
    auto& resultInfos = pipe->getStreamInfo();
    uint32_t imgo_buffer_size;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> imgoMappedBufPool;

    for (StreamInfo& info : resultInfos) {
      LOGD("result streamInfo: node(%d) size(%dx%d)",
        info.nodeId, info.size.w, info.size.h);
      const auto bufferName = std::to_string(info.nodeId);
      switch (info.nodeId) {
        case NODE_ID_MAIN_STREAM:
          // allocate imgo buffer
          if (prepareStreamBuf(testCaseName_, this, info, imgoFdPool,
                               imgoMappedBufPool, imgo_buffer_size) !=
              (int32_t)isp7::EPipeMgr::NO_ERROR)
            return;
          // put imgo info in streamInfos
          streamInfos.push_back(info);
          break;
        default:
          break;
      }
    }

    /* Meta statistics buffer preparation by ION framework */
    // meta stats info
    std::shared_ptr<IPipeCapability> pipeCap =
        IPipeMgr::getInstance()->getCapabilityConsultant();
    std::shared_ptr<MetaFormat> metaFormat;
    uint32_t metaCfgBufferSize;
    uint32_t meta0BufferSize;
    uint32_t meta1BufferSize;
    uint32_t meta2BufferSize;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> metaCfgMappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> meta0MappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> meta1MappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> meta2MappedBufPool;

    // meta stats cfg
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_META_STATS_CFG);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr)
          << "query meta stats cfg node format error";
      TimerStop();
      return;
    }
    metaCfgBufferSize = metaFormat->buffersize;
    metaStatCfgInfo.nodeId = NODE_ID_META_STATS_CFG;
    if (prepareStreamBuf(testCaseName_, this, metaStatCfgInfo, metaCfgFdPool,
                         metaCfgMappedBufPool, metaCfgBufferSize) !=
        (int32_t)isp7::EPipeMgr::NO_ERROR)
      return;
    streamInfos.push_back(metaStatCfgInfo);

    // meta stats0
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_META_STATS_0);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr) << "query meta stats 0 node format error";
      TimerStop();
      return;
    }
    meta0BufferSize = metaFormat->buffersize;
    metaStat0Info.nodeId = NODE_ID_META_STATS_0;
    if (prepareStreamBuf(testCaseName_, this, metaStat0Info, meta0FdPool,
                         meta0MappedBufPool, meta0BufferSize) !=
        (int32_t)isp7::EPipeMgr::NO_ERROR)
      return;
    streamInfos.push_back(metaStat0Info);

    // meta stats1
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_META_STATS_1);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr) << "query meta stats 1 node format error";
      TimerStop();
      return;
    }
    meta1BufferSize = metaFormat->buffersize;
    metaStat1Info.nodeId = NODE_ID_META_STATS_1;
    if (prepareStreamBuf(testCaseName_, this, metaStat1Info, meta1FdPool,
                         meta1MappedBufPool, meta1BufferSize) !=
        (int32_t)isp7::EPipeMgr::NO_ERROR)
      return;
    streamInfos.push_back(metaStat1Info);

    // meta stats2
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_META_STATS_2);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr) << "query meta stats 2 node format error";
      TimerStop();
      return;
    }
    meta2BufferSize = metaFormat->buffersize;
    metaStat2Info.nodeId = NODE_ID_META_STATS_2;
    if (prepareStreamBuf(testCaseName_, this, metaStat2Info, meta2FdPool,
                         meta2MappedBufPool, meta2BufferSize) !=
        (int32_t)isp7::EPipeMgr::NO_ERROR)
      return;
    streamInfos.push_back(metaStat2Info);

    configCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    configPipelineDeploy = configCamsysDeploy->getPipeline();

    configPipelineDeploy->setSensor(sensorInfo);
    configPipelineDeploy->setStream(streamInfos);
    configPipelineDeploy->setEngine(engineType);

    IPipeMgr::PipelineDeployStatus configureStatus =
        pipeMgr->configure(configCamsysDeploy, license);
    status = std::get<2>(configureStatus.begin()->second);
    if (status != (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment configure";
      TimerStop();
      return;
    }

    // acquire request
    license = pipeMgr->acquire();
    if (license == nullptr) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "acquire request license error";
      TimerStop();
      return;
    }

    // check current camsys deployment
    camsysDeploy = pipeMgr->getCurrentDeployment();
    camsysDeploy->dump();

    std::shared_ptr<ISensorPipeProvider> sensorPipeMgr =
        pipeMgr->getSensorPipeProvider();

    // create sensor pipe
    sensorPipe = sensorPipeMgr->createSensorPipe(sensorInfo.id);
    if (sensorPipe == NULL) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "create sensor pipe fail:" << sensorInfo.id;
      TimerStop();
      return;
    }

    // create SensorJob
    std::unique_ptr<SensorPipeJob> job;

    // set sensor ctrl
    const int gainControlBase = 64;
    const int gainControlStepValue = 96 / 10;
    const int exposureControlBase = 20000;
    const int exposureControlStepValue = 6550 / 10;
    int round = 0;
    int controlStep = 0;

    /* Stream on */
    // start
    sensorPipe->start();

    for (i = 1; i < metaStatCfgInfo.pool.bufNum; ++i) {
      job.reset(new SensorPipeJob(round));

      int shutter =
        exposureControlBase + exposureControlStepValue * controlStep;
      int gain = gainControlBase + gainControlStepValue * controlStep;

      // for (int j = 0; j < m_max_exp_num; j++) {
      //   job->front_end_data.sensor_setting.exposure.table[j].exposure_line =
      //       shutter;
      //   job->front_end_data.sensor_setting.exposure.table[j].afe_gain = gain;
      // }
      job->front_end_data.sensor_setting.exposure.cnt = 1;
      job->front_end_data.sensor_setting.exposure.table[0].mode = 1;
      job->front_end_data.sensor_setting.exposure.table[0].exposure_line =
          shutter;
      job->front_end_data.sensor_setting.exposure.table[0].afe_gain = gain;

      /* Enqueue buffers */
      // enqueue
      ASSERT_GT(imgoFdPool.size(), 0) << "imgo buffer fd pool is empty";
      ASSERT_GT(metaCfgFdPool.size(), 0) << "metaCfg buffer fd pool is empty";
      ASSERT_GT(meta0FdPool.size(), 0) << "meta0 buffer fd pool is empty";
      ASSERT_GT(meta1FdPool.size(), 0) << "meta1 buffer fd pool is empty";
      ASSERT_GT(meta2FdPool.size(), 0) << "meta2 buffer fd pool is empty";

      struct DataInfo imgoData = {
          .id = NODE_ID_MAIN_STREAM,
          .fd = imgoFdPool.at(round),
      };
      struct DataInfo metaCfgData = {
          .id = NODE_ID_META_STATS_CFG,
          .fd = metaCfgFdPool.at(round),
      };
      struct DataInfo meta0Data = {
          .id = NODE_ID_META_STATS_0,
          .fd = meta0FdPool.at(round),
      };
      struct DataInfo meta1Data = {
          .id = NODE_ID_META_STATS_1,
          .fd = meta1FdPool.at(round),
      };
      struct DataInfo meta2Data = {
          .id = NODE_ID_META_STATS_2,
          .fd = meta2FdPool.at(round),
      };
      job->node_data.push_back(imgoData);
      job->node_data.push_back(metaCfgData);
      job->node_data.push_back(meta0Data);
      job->node_data.push_back(meta1Data);
      job->node_data.push_back(meta2Data);

      sensorPipe->enque(*job, std::move(license));

      /* Dequeue buffers */
      // dequeue
      status = sensorPipe->deque(*job);
      for (DataInfo datainfo : job->node_data) {
        LOGD("is bad buffer(%d)", datainfo.frame_done == FRAME_DONE_NO_ERROR);
      }
      while (status == -(int32_t)EAGAIN)
        status = sensorPipe->deque(*job);
      if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
        EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "deque fail";
        TimerStop();
        return;
      }

      /* SOF event waiting */
      // listen to event
      SofEvent event;
      int64_t msg = 0;
      status = sensorPipe->waitSof(msg, event);
      if (status != true) {
        EXPECT_EQ(status, true) << "listen to event fail";
        TimerStop();
        return;
      }

      // acquire request
      license = pipeMgr->acquire();

      ++round;
      ++controlStep;
    }

    /* Stream off */
    // stop
    sensorPipe->stop();
    sensorPipeMgr->destroySensorPipe(sensorInfo.id);

    /* ION buffer post process */
    // free ION buffer
    for (auto& buf : imgoMappedBufPool) {
      if (buf) {
        LOGD("Free imgo va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    for (auto& buf : metaCfgMappedBufPool) {
      if (buf) {
        LOGD("Free meta cfg va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // meta stats0
    for (auto& buf : meta0MappedBufPool) {
      if (buf) {
        LOGD("Free meta0 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // meta stats1
    for (auto& buf : meta1MappedBufPool) {
      if (buf) {
        LOGD("Free meta1 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // meta stats2
    for (auto& buf : meta2MappedBufPool) {
      if (buf) {
        LOGD("Free meta2 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // case end
    TimerStop();
  });
  main.detach();
  SetTimerTimeout(80000);
}

TEST_F(PipeMgrTest, SingleStream1Crop) {
  TimerStart();
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;

  std::thread main([=]() {
    int32_t status = (int32_t)isp7::EPipeMgr::NO_ERROR;
    int media_index;
    int sensorWidth;
    int sensorHeight;
    int outputWidth;
    int outputHeight;

    GetImgOutputSize(sensorWidth, sensorHeight);
    outputWidth = sensorWidth;
    outputHeight = sensorHeight;

    std::vector<int> imgoFdPool;
    std::vector<int> metaCfgFdPool;
    std::vector<int> meta0FdPool;
    std::vector<int> meta1FdPool;
    std::vector<int> meta2FdPool;
    int i;
    std::unique_ptr<IRequestLicense> license;
    std::shared_ptr<ICamsysDeployment> camsysDeploy;
    std::shared_ptr<ICamsysDeployment> resultCamsysDeploy;
    std::shared_ptr<ICamsysDeployment> configCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> pipelineDeploy;
    std::shared_ptr<IPipelineDeployment> configPipelineDeploy;
    std::shared_ptr<ISensorPipe> sensorPipe;

    SensorInfo sensorInfo;
    std::vector<StreamInfo> streamInfos;
    StreamInfo imgoInfo;
    StreamInfo metaStatCfgInfo;
    StreamInfo metaStat0Info;
    StreamInfo metaStat1Info;
    StreamInfo metaStat2Info;
    EngineType engineType;

    /* Pipeline deployment preparation */
    // config pipeline by the order:
    // 1. sensor
    // 2. dma output
    // 3. engine type constraint
    // 4. raw resource usage limit
    // 5. bin split on/off
    // 6. frz on/off
    std::shared_ptr<ICamsysDeploymentBuilder> camsysDeployBuilder =
        IPipeMgr::getInstance()->getDeploymentBuilder();

    camsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    sensorInfo.id = MAIN_CAM;
    sensorInfo.size.w = sensorWidth;
    sensorInfo.size.h = sensorHeight;
    sensorInfo.sensorMode = TEST_PATTERN;

    sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
    sensorInfo.fps = 30;

    imgoInfo.nodeId = NODE_ID_MAIN_STREAM;
    imgoInfo.size.w = outputWidth;
    imgoInfo.size.h = outputHeight;
    imgoInfo.imageFormat = eImgFmt_BAYER10_BGGR;
    imgoInfo.rawFormat = PURE_RAW;
    streamInfos.push_back(imgoInfo);

    engineType = RAW;

    pipelineDeploy = camsysDeploy->getPipeline();
    pipelineDeploy->setSensor(sensorInfo);
    pipelineDeploy->setStream(streamInfos);
    pipelineDeploy->setEngine(engineType);

    /* try build */
    resultCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    IPipeMgr::PipelineDeployStatus buildStatus =
        pipeMgr->tryBuild(camsysDeploy, resultCamsysDeploy);
    status = std::get<2>(buildStatus.begin()->second);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment build error";
      TimerStop();
      return;
    }

    streamInfos.clear();

    // check IMGO/RRZO sizeimage and allocate dma buffer
    std::shared_ptr<IPipelineDeployment> pipe =
        resultCamsysDeploy->getPipeline(0);
    auto& resultInfos = pipe->getStreamInfo();
    uint32_t imgo_buffer_size;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> imgoMappedBufPool;

    for (StreamInfo& info : resultInfos) {
      switch (info.nodeId) {
        case NODE_ID_MAIN_STREAM:
          // allocate imgo buffer
          if (prepareStreamBuf(testCaseName_, this, info, imgoFdPool,
                               imgoMappedBufPool, imgo_buffer_size) !=
              (int32_t)isp7::EPipeMgr::NO_ERROR)
            return;
          // put imgo info in streamInfos
          streamInfos.push_back(info);
          break;
        default:
          break;
      }
    }

    /* Meta statistics buffer preparation by ION framework */
    // meta stats info

    // 2. query for buffer size
    std::shared_ptr<IPipeCapability> pipeCap =
        IPipeMgr::getInstance()->getCapabilityConsultant();
    std::shared_ptr<MetaFormat> metaFormat;
    uint32_t metaCfgBufferSize;
    uint32_t meta0BufferSize;
    uint32_t meta1BufferSize;
    uint32_t meta2BufferSize;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> metaCfgMappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> meta0MappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> meta1MappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> meta2MappedBufPool;

    // meta stats cfg
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_META_STATS_CFG);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr)
          << "query meta stats cfg node format error";
      TimerStop();
      return;
    }
    metaCfgBufferSize = metaFormat->buffersize;
    metaStatCfgInfo.nodeId = NODE_ID_META_STATS_CFG;
    if (prepareStreamBuf(testCaseName_, this, metaStatCfgInfo, metaCfgFdPool,
                         metaCfgMappedBufPool, metaCfgBufferSize) !=
        (int32_t)isp7::EPipeMgr::NO_ERROR)
      return;
    streamInfos.push_back(metaStatCfgInfo);

    // meta stats0
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_META_STATS_0);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr) << "query meta stats 0 node format error";
      TimerStop();
      return;
    }
    meta0BufferSize = metaFormat->buffersize;
    metaStat0Info.nodeId = NODE_ID_META_STATS_0;
    if (prepareStreamBuf(testCaseName_, this, metaStat0Info, meta0FdPool,
                         meta0MappedBufPool, meta0BufferSize) !=
        (int32_t)isp7::EPipeMgr::NO_ERROR)
      return;
    streamInfos.push_back(metaStat0Info);

    // meta stats1
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_META_STATS_1);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr) << "query meta stats 1 node format error";
      TimerStop();
      return;
    }
    meta1BufferSize = metaFormat->buffersize;
    metaStat1Info.nodeId = NODE_ID_META_STATS_1;
    if (prepareStreamBuf(testCaseName_, this, metaStat1Info, meta1FdPool,
                         meta1MappedBufPool, meta1BufferSize) !=
        (int32_t)isp7::EPipeMgr::NO_ERROR)
      return;
    streamInfos.push_back(metaStat1Info);

    // meta stats2
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_META_STATS_2);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr) << "query meta stats 2 node format error";
      TimerStop();
      return;
    }
    meta2BufferSize = metaFormat->buffersize;
    metaStat2Info.nodeId = NODE_ID_META_STATS_2;
    if (prepareStreamBuf(testCaseName_, this, metaStat2Info, meta2FdPool,
                         meta2MappedBufPool, meta2BufferSize) !=
        (int32_t)isp7::EPipeMgr::NO_ERROR)
      return;
    streamInfos.push_back(metaStat2Info);

    configCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    configPipelineDeploy = configCamsysDeploy->getPipeline();

    configPipelineDeploy->setSensor(sensorInfo);
    configPipelineDeploy->setStream(streamInfos);
    configPipelineDeploy->setEngine(engineType);

    /* RequestLicense preparation */
    // acquire request
    license = pipeMgr->acquire();
    if (license == nullptr) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "acquire request license error";
      TimerStop();
      return;
    }

    IPipeMgr::PipelineDeployStatus configureStatus =
        pipeMgr->configure(configCamsysDeploy, license);
    status = std::get<2>(configureStatus.begin()->second);
    if (status != (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment configure";
      TimerStop();
      return;
    }

    requestfd_pool.requestFD_index = 0;
    int request_index = requestfd_pool.requestFD_index;

    camsysDeploy = pipeMgr->getCurrentDeployment();

    std::shared_ptr<ISensorPipeProvider> sensorPipeMgr =
        pipeMgr->getSensorPipeProvider();

    // create sensor pipe
    sensorPipe = sensorPipeMgr->createSensorPipe(sensorInfo.id);
    if (sensorPipe == NULL) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "create sensor pipe fail:" << sensorInfo.id;
      TimerStop();
      return;
    }

    int round = 0;
    SensorPipeJob* job = new SensorPipeJob(round);

    /* Sensor control setting */
    // set sensor ctrl
    int controlStep = 0;
    int gainControlBase = 64;
    int gainControlStepValue = 96 / 10;
    int exposureControlBase = 20000;
    int exposureControlStepValue = 6550 / 10;

    int shutter = exposureControlBase + exposureControlStepValue * controlStep;
    int gain = gainControlBase + gainControlStepValue * controlStep;
    for (int i = 0; i < m_max_exp_num; i++) {
      job->front_end_data.sensor_setting.exposure.table[i].exposure_line =
          shutter;
      job->front_end_data.sensor_setting.exposure.table[i].afe_gain = gain;
    }
    /* Enqueue buffers */
    // enqueue
    EXPECT_GT(imgoFdPool.size(), 0) << "imgo buffer fd pool is empty";
    EXPECT_GT(metaCfgFdPool.size(), 0) << "metaCfg buffer fd pool is empty";
    EXPECT_GT(meta0FdPool.size(), 0) << "meta0 buffer fd pool is empty";
    EXPECT_GT(meta1FdPool.size(), 0) << "meta1 buffer fd pool is empty";
    EXPECT_GT(meta2FdPool.size(), 0) << "meta2 buffer fd pool is empty";

    struct DataInfo imgoData = {
        .id = NODE_ID_MAIN_STREAM,
        .fd = imgoFdPool.at(round),
    };
    struct DataInfo metaCfgData = {
        .id = NODE_ID_META_STATS_CFG,
        .fd = metaCfgFdPool.at(round),
    };
    struct DataInfo meta0Data = {
        .id = NODE_ID_META_STATS_0,
        .fd = meta0FdPool.at(round),
    };
    struct DataInfo meta1Data = {
        .id = NODE_ID_META_STATS_1,
        .fd = meta1FdPool.at(round),
    };
    struct DataInfo meta2Data = {
        .id = NODE_ID_META_STATS_2,
        .fd = meta2FdPool.at(round),
    };

    job->node_data.push_back(imgoData);
    job->node_data.push_back(metaCfgData);
    job->node_data.push_back(meta0Data);
    job->node_data.push_back(meta1Data);
    job->node_data.push_back(meta2Data);

    sensorPipe->enque(*job, std::move(license));

    /* Stream on */
    // start
    sensorPipe->start();

    for (i = 1; i < metaStatCfgInfo.pool.bufNum; i++) {
      /* Dequeue buffers */
      // dequeue
      status = sensorPipe->deque(*job);
      if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
        EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "deque fail";
        TimerStop();
        return;
      }

      /* SOF event waiting */
      // listen to event
      SofEvent event;
      int64_t msg = 0;
      status = sensorPipe->waitSof(msg, event);
      if (status != true) {
        EXPECT_EQ(status, true) << "listen to event fail";
        TimerStop();
        return;
      }

      // acquire request
      license = pipeMgr->acquire();

      round++;
      job = new SensorPipeJob(round);

      /* Sensor control setting */
      controlStep++;
      shutter = exposureControlBase + exposureControlStepValue * controlStep;
      gain = gainControlBase + gainControlStepValue * controlStep;
      for (int i = 0; i < m_max_exp_num; i++) {
        job->front_end_data.sensor_setting.exposure.table[i].exposure_line =
            shutter;
        job->front_end_data.sensor_setting.exposure.table[i].afe_gain = gain;
      }
      struct DataInfo imgoData = {
          .id = NODE_ID_MAIN_STREAM,
          .fd = imgoFdPool.at(round),
      };

      int zoomWidth = outputWidth;
      int zoomHeight = outputHeight;

      if (round > 2) {
        zoomWidth = outputWidth / (round + 1);
        zoomHeight = outputHeight / (round + 1);

        EXPECT_NE(zoomWidth, outputWidth)
            << "zoom width not changed:" << zoomWidth;
      }

      struct DataInfo metaCfgData = {
          .id = NODE_ID_META_STATS_CFG,
          .fd = metaCfgFdPool.at(round),
      };
      struct DataInfo meta0Data = {
          .id = NODE_ID_META_STATS_0,
          .fd = meta0FdPool.at(round),
      };
      struct DataInfo meta1Data = {
          .id = NODE_ID_META_STATS_1,
          .fd = meta1FdPool.at(round),
      };
      struct DataInfo meta2Data = {
          .id = NODE_ID_META_STATS_2,
          .fd = meta2FdPool.at(round),
      };

      job->node_data.push_back(imgoData);
      job->node_data.push_back(metaCfgData);
      job->node_data.push_back(meta0Data);
      job->node_data.push_back(meta1Data);
      job->node_data.push_back(meta2Data);

      sensorPipe->enque(*job, std::move(license));
    }

    /* Dequeue buffers */
    // dequeue
    status = sensorPipe->deque(*job);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "deque fail";
      TimerStop();
      return;
    }

    /* Stream off */
    // stop
    sensorPipe->stop();
    sensorPipeMgr->destroySensorPipe(sensorInfo.id);

    /* ION buffer post process */
    // free ION buffer
    for (auto& buf : imgoMappedBufPool) {
      if (buf) {
        LOGD("Free imgo va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }

    // meta stats cfg
    for (auto& buf : metaCfgMappedBufPool) {
      if (buf) {
        LOGD("Free meta cfg va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // meta stats0
    for (auto& buf : meta0MappedBufPool) {
      if (buf) {
        LOGD("Free meta0 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // meta stats1
    for (auto& buf : meta1MappedBufPool) {
      if (buf) {
        LOGD("Free meta1 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // meta stats2
    for (auto& buf : meta2MappedBufPool) {
      if (buf) {
        LOGD("Free meta2 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }

    // case end
    TimerStop();
  });
  main.detach();
  SetTimerTimeout(8000);
  pipeMgr->cleanInstance();
}

TEST_F(PipeMgrTest, SingleStreamWithSensor1MultipleThread) {
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;
  AutoTimer::threadCounter = 2;

  std::thread main([=]() {
    AutoTimer timer(this);
    std::cerr << "thread 1 start" << std::endl;
    PipeMgrOperatorHelper pmoh(m_pipemgr, this);

    std::shared_ptr<ISensorPipe> sensorPipe;
    bool operationResult;

    operationResult = pmoh.getSensorPipe(MAIN_CAM, sensorPipe);
    ASSERT_TRUE(operationResult) << "get sensorPipe fail.";
  });
  main.detach();

  std::thread slave([=]() {
    AutoTimer timer(this);
    std::cerr << "thread 2 start" << std::endl;
    PipeMgrOperatorHelper pmoh(m_pipemgr, this);

    // create sensor pipe
    std::cerr << "thread 2 create sensorpipe" << std::endl;
    std::vector<std::shared_ptr<ISensorPipe>> sensorPipes(1, nullptr);
    bool operationResult;
    operationResult = pmoh.getSensorPipe(MAIN_CAM, sensorPipes[0]);
    ASSERT_TRUE(operationResult) << "get sensorPipe fail.";

    /* Stream on */
    std::cerr << "thread 2 start sensorpipe" << std::endl;
    sensorPipes[0]->start();

    usleep(25000);

    /* Stream off */
    pmoh.streamOffSensorPipes(sensorPipes);
    std::cerr << "thread 2 stop and streamOff sensorpipe" << std::endl;
  });
  slave.detach();

  SetTimerTimeout(8000);
}

TEST_F(PipeMgrTest, SingleStreamWithSensor1Yuvo) {
  TimerStart();
  m_num_buffers = 4;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;

  std::thread main([=]() {
    int32_t status = (int32_t)isp7::EPipeMgr::NO_ERROR;
    int media_index;
    int i;
    int sensorWidth;
    int sensorHeight;
    int outputWidth;
    int outputHeight;

#define YUVO4
#define YUVO5
#define DRZS4NO3
#define RZH1N2TO1
#define RZH1N2TO3

#define RZH1N2TO2
#define DRZS4NO2
#define DRZS4NO1

    std::vector<int> imgoFdPool;
    std::vector<int> rrzoFdPool;
    std::vector<int> yuvo1FdPool;
    std::vector<int> yuvo2FdPool;
    std::vector<int> yuvo3FdPool;
    std::vector<int> yuvo4FdPool;
    std::vector<int> yuvo5FdPool;
    std::vector<int> drzs4no1FdPool;
    std::vector<int> drzs4no2FdPool;
    std::vector<int> drzs4no3FdPool;
    std::vector<int> rzh1n2to1FdPool;
    std::vector<int> rzh1n2to2FdPool;
    std::vector<int> rzh1n2to3FdPool;

    std::unique_ptr<IRequestLicense> license;
    std::shared_ptr<ICamsysDeployment> camsysDeploy;
    std::shared_ptr<ICamsysDeployment> resultCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> pipelineDeploy;
    std::shared_ptr<ICamsysDeployment> configCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> configPipelineDeploy;
    std::shared_ptr<ISensorPipe> sensorPipe;

    SensorInfo sensorInfo;
    std::vector<StreamInfo> streamInfos;
    StreamInfo imgoInfo;
    StreamInfo rrzoInfo;
    StreamInfo yuvo1Info;
    StreamInfo yuvo2Info;
    StreamInfo yuvo3Info;
    StreamInfo yuvo4Info;
    StreamInfo yuvo5Info;
    StreamInfo drzs4no1Info;
    StreamInfo drzs4no2Info;
    StreamInfo drzs4no3Info;
    StreamInfo rzh1n2to1Info;
    StreamInfo rzh1n2to2Info;
    StreamInfo rzh1n2to3Info;

    EngineType engineType;

    GetSensorSize(sensorWidth, sensorHeight);
    GetImgOutputSize(outputWidth, outputHeight);

    // config pipeline by the order:
    // 1. sensor
    // 2. dma output
    // 3. engine type constraint
    // 4. raw resource usage limit
    // 5. bin split on/off
    // 6. frz on/off
    std::shared_ptr<ICamsysDeploymentBuilder> camsysDeployBuilder =
        IPipeMgr::getInstance()->getDeploymentBuilder();

    camsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    // TODO(MTK): test all available sensors
    sensorInfo.id = MAIN_CAM;
    sensorInfo.size.w = sensorWidth;
    sensorInfo.size.h = sensorHeight;
    sensorInfo.sensorMode = NORMAL;

    sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
    sensorInfo.fps = 30;

    const float aspectRatio =
      sensorInfo.size.w / static_cast<float>(sensorInfo.size.h);

    LOGD("size(%dx%d) sensorMode(%u) aspectRatio(%.2f)",
      sensorInfo.size.w, sensorInfo.size.h,
      sensorInfo.sensorMode, aspectRatio);

    setStreamInfo(imgoInfo, NODE_ID_MAIN_STREAM, outputWidth, outputHeight,
                  eImgFmt_BAYER10_GRBG, PURE_RAW, m_num_buffers);
    streamInfos.push_back(imgoInfo);
    setStreamInfo(yuvo1Info, NODE_ID_YUVO_1, outputWidth, outputHeight,
                  NSCam::eImgFmt_NV12, PURE_RAW, m_num_buffers);
    streamInfos.push_back(yuvo1Info);
    setStreamInfo(yuvo2Info, NODE_ID_YUVO_2, outputWidth / 2, outputHeight / 2,
                  NSCam::eImgFmt_NV12, PURE_RAW, m_num_buffers);
    streamInfos.push_back(yuvo2Info);
    setStreamInfo(yuvo3Info, NODE_ID_YUVO_3, outputWidth, outputHeight,
                  NSCam::eImgFmt_NV12, PURE_RAW, m_num_buffers);
    streamInfos.push_back(yuvo3Info);

#ifdef YUVO4
    setStreamInfo(yuvo4Info, NODE_ID_YUVO_4, outputWidth / 2, outputHeight / 2,
                  NSCam::eImgFmt_NV12, PURE_RAW, m_num_buffers);
    streamInfos.push_back(yuvo4Info);
#endif
#ifdef YUVO5
    setStreamInfo(yuvo5Info, NODE_ID_YUVO_5, outputWidth / 4,
                  outputHeight / 4 - 1, NSCam::eImgFmt_NV12, PURE_RAW,
                  m_num_buffers);
    streamInfos.push_back(yuvo5Info);
#endif
#ifdef DRZS4NO1
    setStreamInfo(drzs4no1Info, NODE_ID_DRZS4NO_1, 576, 432, NSCam::eImgFmt_Y8,
                  PURE_RAW, m_num_buffers);
    streamInfos.push_back(drzs4no1Info);
#endif
#ifdef DRZS4NO2
    setStreamInfo(drzs4no2Info, NODE_ID_DRZS4NO_2, 576, 432, NSCam::eImgFmt_Y8,
                  PURE_RAW, m_num_buffers);
    streamInfos.push_back(drzs4no2Info);
#endif
#ifdef DRZS4NO3
    setStreamInfo(drzs4no3Info, NODE_ID_DRZS4NO_3, 576, 432, NSCam::eImgFmt_Y8,
                  PURE_RAW, m_num_buffers);
    streamInfos.push_back(drzs4no3Info);
#endif
#ifdef RZH1N2TO1
    setStreamInfo(rzh1n2to1Info, NODE_ID_RZH1N2TO_1, 1280, 960,
                  NSCam::eImgFmt_NV12, PURE_RAW, m_num_buffers);
    streamInfos.push_back(rzh1n2to1Info);
#endif
#ifdef RZH1N2TO2
    setStreamInfo(rzh1n2to1Info, NODE_ID_RZH1N2TO_2, 512, 512,
                  NSCam::eImgFmt_NV12, PURE_RAW, m_num_buffers);
    streamInfos.push_back(rzh1n2to1Info);
#endif
#ifdef RZH1N2TO3
    setStreamInfo(rzh1n2to3Info, NODE_ID_RZH1N2TO_3, 1280, 960,
                  NSCam::eImgFmt_NV12, PURE_RAW, m_num_buffers);
    streamInfos.push_back(rzh1n2to3Info);
#endif

    engineType = RAW;

    pipelineDeploy = camsysDeploy->getPipeline();
    pipelineDeploy->setSensor(sensorInfo);
    pipelineDeploy->setStream(streamInfos);
    pipelineDeploy->setEngine(engineType);

    resultCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    IPipeMgr::PipelineDeployStatus buildStatus =
        pipeMgr->tryBuild(camsysDeploy, resultCamsysDeploy);
    status = std::get<2>(buildStatus.begin()->second);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment build error";
      TimerStop();
      return;
    }

    streamInfos.clear();

    // check IMGO sizeimage and allocate dma buffer
    std::shared_ptr<IPipelineDeployment> pipe =
        resultCamsysDeploy->getPipeline(sensorInfo.id);
    sensorInfo = pipe->getSensorInfo();
    uint32_t imgo_buffer_size;
    uint32_t rrzo_buffer_size;
    uint32_t yuvo1_buffer_size;
    uint32_t yuvo2_buffer_size;
    uint32_t yuvo3_buffer_size;
    uint32_t yuvo4_buffer_size;
    uint32_t yuvo5_buffer_size;
    uint32_t drzs4no1_buffer_size;
    uint32_t drzs4no2_buffer_size;
    uint32_t drzs4no3_buffer_size;
    uint32_t rzh1n2to1_buffer_size;
    uint32_t rzh1n2to2_buffer_size;
    uint32_t rzh1n2to3_buffer_size;

    auto& resultInfos = pipe->getStreamInfo();

    std::vector<std::shared_ptr<mcam::IImageBuffer>> imgoMappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> rrzoMappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> yuvo1MappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> yuvo2MappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> yuvo3MappedBufPool;
#ifdef YUVO4
    std::vector<std::shared_ptr<mcam::IImageBuffer>> yuvo4MappedBufPool;
#endif
#ifdef YUVO5
    std::vector<std::shared_ptr<mcam::IImageBuffer>> yuvo5MappedBufPool;
#endif
#ifdef DRZS4NO1
    std::vector<std::shared_ptr<mcam::IImageBuffer>> drzs4no1MappedBufPool;
#endif
#ifdef DRZS4NO2
    std::vector<std::shared_ptr<mcam::IImageBuffer>> drzs4no2MappedBufPool;
#endif
#ifdef DRZS4NO3
    std::vector<std::shared_ptr<mcam::IImageBuffer>> drzs4no3MappedBufPool;
#endif
#ifdef RZH1N2TO1
    std::vector<std::shared_ptr<mcam::IImageBuffer>> rzh1n2to1MappedBufPool;
#endif
#ifdef RZH1N2TO2
    std::vector<std::shared_ptr<mcam::IImageBuffer>> rzh1n2to2MappedBufPool;
#endif
#ifdef RZH1N2TO3
    std::vector<std::shared_ptr<mcam::IImageBuffer>> rzh1n2to3MappedBufPool;
#endif

    for (StreamInfo& info : resultInfos) {
      switch (info.nodeId) {
        case NODE_ID_MAIN_STREAM:
          // allocate imgo buffer
          if (prepareStreamBuf(testCaseName_, this, info, imgoFdPool,
                               imgoMappedBufPool, imgo_buffer_size) !=
              (int32_t)isp7::EPipeMgr::NO_ERROR)
            return;
          // put imgo info in streamInfos
          streamInfos.push_back(info);
          break;
        case NODE_ID_YUVO_1:
          if (prepareStreamBuf(testCaseName_, this, info, yuvo1FdPool,
                               yuvo1MappedBufPool, yuvo1_buffer_size) !=
              (int32_t)isp7::EPipeMgr::NO_ERROR)
            return;
          streamInfos.push_back(info);
          break;
        case NODE_ID_YUVO_2:
          if (prepareStreamBuf(testCaseName_, this, info, yuvo2FdPool,
                               yuvo2MappedBufPool, yuvo2_buffer_size) !=
              (int32_t)isp7::EPipeMgr::NO_ERROR)
            return;
          streamInfos.push_back(info);
          break;
        case NODE_ID_YUVO_3:
          if (prepareStreamBuf(testCaseName_, this, info, yuvo3FdPool,
                               yuvo3MappedBufPool, yuvo3_buffer_size) !=
              (int32_t)isp7::EPipeMgr::NO_ERROR)
            return;
          streamInfos.push_back(info);
          break;
#ifdef YUVO4
        case NODE_ID_YUVO_4:
          if (prepareStreamBuf(testCaseName_, this, info, yuvo4FdPool,
                               yuvo4MappedBufPool, yuvo4_buffer_size) !=
              (int32_t)isp7::EPipeMgr::NO_ERROR)
            return;
          streamInfos.push_back(info);
          break;
#endif
#ifdef YUVO5
        case NODE_ID_YUVO_5:
          if (prepareStreamBuf(testCaseName_, this, info, yuvo5FdPool,
                               yuvo5MappedBufPool, yuvo5_buffer_size) !=
              (int32_t)isp7::EPipeMgr::NO_ERROR)
            return;
          streamInfos.push_back(info);
          break;
#endif
#ifdef DRZS4NO1
        case NODE_ID_DRZS4NO_1:
          if (prepareStreamBuf(testCaseName_, this, info, drzs4no1FdPool,
                               drzs4no1MappedBufPool, drzs4no1_buffer_size) !=
              (int32_t)isp7::EPipeMgr::NO_ERROR)
            return;
          streamInfos.push_back(info);
          break;
#endif
#ifdef DRZS4NO2
        case NODE_ID_DRZS4NO_2:
          if (prepareStreamBuf(testCaseName_, this, info, drzs4no2FdPool,
                               drzs4no2MappedBufPool, drzs4no2_buffer_size) !=
              (int32_t)isp7::EPipeMgr::NO_ERROR)
            return;
          streamInfos.push_back(info);
          break;
#endif
#ifdef DRZS4NO3
        case NODE_ID_DRZS4NO_3:
          if (prepareStreamBuf(testCaseName_, this, info, drzs4no3FdPool,
                               drzs4no3MappedBufPool, drzs4no3_buffer_size) !=
              (int32_t)isp7::EPipeMgr::NO_ERROR)
            return;
          streamInfos.push_back(info);
          break;
#endif
#ifdef RZH1N2TO1
        case NODE_ID_RZH1N2TO_1:
          if (prepareStreamBuf(testCaseName_, this, info, rzh1n2to1FdPool,
                               rzh1n2to1MappedBufPool, rzh1n2to1_buffer_size) !=
              (int32_t)isp7::EPipeMgr::NO_ERROR)
            return;
          streamInfos.push_back(info);
          break;
#endif
#ifdef RZH1N2TO2
        case NODE_ID_RZH1N2TO_2:
          if (prepareStreamBuf(testCaseName_, this, info, rzh1n2to2FdPool,
                               rzh1n2to2MappedBufPool, rzh1n2to2_buffer_size) !=
              (int32_t)isp7::EPipeMgr::NO_ERROR)
            return;
          streamInfos.push_back(info);
          break;
#endif
#ifdef RZH1N2TO3
        case NODE_ID_RZH1N2TO_3:
          if (prepareStreamBuf(testCaseName_, this, info, rzh1n2to3FdPool,
                               rzh1n2to3MappedBufPool, rzh1n2to3_buffer_size) !=
              (int32_t)isp7::EPipeMgr::NO_ERROR)
            return;
          streamInfos.push_back(info);
          break;
#endif
        default:
          break;
      }
    }

    configCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    configPipelineDeploy = configCamsysDeploy->getPipeline();

    configPipelineDeploy->setSensor(sensorInfo);
    configPipelineDeploy->setStream(streamInfos);
    configPipelineDeploy->setEngine(engineType);

    IPipeMgr::PipelineDeployStatus configureStatus =
        pipeMgr->configure(configCamsysDeploy, license);
    status = std::get<2>(configureStatus.begin()->second);
    if (status != (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment configure";
      TimerStop();
      return;
    }

    // acquire request
    license = pipeMgr->acquire();
    if (license == nullptr) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "acquire request license error";
      TimerStop();
      return;
    }

    // check current camsys deployment
    camsysDeploy = pipeMgr->getCurrentDeployment();
    camsysDeploy->dump();

    std::shared_ptr<ISensorPipeProvider> sensorPipeMgr =
        pipeMgr->getSensorPipeProvider();

    // create sensor pipe
    sensorPipe = sensorPipeMgr->createSensorPipe(sensorInfo.id);
    if (sensorPipe == NULL) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "create sensor pipe fail:" << sensorInfo.id;
      TimerStop();
      return;
    }

    // create SensorJob
    std::unique_ptr<SensorPipeJob> job;

    // set sensor ctrl
    const int gainControlBase = 64;
    const int gainControlStepValue = 96 / 10;
    const int exposureControlBase = 20000;
    const int exposureControlStepValue = 6550 / 10;
    int round = 0;
    int controlStep = 0;

    /* Stream on */
    // start
    sensorPipe->start();

    for (i = 0; i < m_num_buffers; ++i) {
      job.reset(new SensorPipeJob(round));

      int shutter =
        exposureControlBase + exposureControlStepValue * controlStep;
      int gain = gainControlBase + gainControlStepValue * controlStep;

      for (int j = 0; j < m_max_exp_num; j++) {
        job->front_end_data.sensor_setting.exposure.table[j].exposure_line =
            shutter;
        job->front_end_data.sensor_setting.exposure.table[j].afe_gain = gain;
      }

      /* Enqueue buffers */
      // enqueue
      ASSERT_GT(imgoFdPool.size(), 0) << "imgo buffer fd pool is empty";
      ASSERT_GT(yuvo1FdPool.size(), 0) << "yuvo1 buffer fd pool is empty";
      ASSERT_GT(yuvo2FdPool.size(), 0) << "yuvo2 buffer fd pool is empty";
      ASSERT_GT(yuvo3FdPool.size(), 0) << "yuvo3 buffer fd pool is empty";
#ifdef YUVO4
    ASSERT_GT(yuvo4FdPool.size(), 0) << "yuvo4 buffer fd pool is empty";
#endif
#ifdef YUVO5
    ASSERT_GT(yuvo5FdPool.size(), 0) << "yuvo5 buffer fd pool is empty";
#endif
#ifdef DRZS4NO1
    ASSERT_GT(drzs4no1FdPool.size(), 0) << "drzs4no1 buffer fd pool is empty";
#endif
#ifdef DRZS4NO2
    ASSERT_GT(drzs4no2FdPool.size(), 0) << "drzs4no2 buffer fd pool is empty";
#endif
#ifdef DRZS4NO3
    ASSERT_GT(drzs4no3FdPool.size(), 0) << "drzs4no3 buffer fd pool is empty";
#endif
#ifdef RZH1N2TO1
    ASSERT_GT(rzh1n2to1FdPool.size(), 0) << "rzh1n2to1 buffer fd pool is empty";
#endif
#ifdef RZH1N2TO2
    ASSERT_GT(rzh1n2to2FdPool.size(), 0) << "rzh1n2to2 buffer fd pool is empty";
#endif
#ifdef RZH1N2TO3
    ASSERT_GT(rzh1n2to3FdPool.size(), 0) << "rzh1n2to3 buffer fd pool is empty";
#endif

    struct DataInfo imgoData;
    imgoData.id = NODE_ID_MAIN_STREAM;
    imgoData.fd = imgoFdPool.at(round);
    imgoData.crop_region.p.x = 0;
    imgoData.crop_region.p.y = 0;
    imgoData.crop_region.s.w = outputWidth;
    imgoData.crop_region.s.h = outputHeight;
    job->node_data.push_back(imgoData);

    struct DataInfo yuvo1Data;
    yuvo1Data.id = NODE_ID_YUVO_1;
    yuvo1Data.fd = yuvo1FdPool.at(round);
    yuvo1Data.crop_region.p.x = 0;
    yuvo1Data.crop_region.p.y = 0;
    yuvo1Data.crop_region.s.w = outputWidth;
    yuvo1Data.crop_region.s.h = outputHeight;
    job->node_data.push_back(yuvo1Data);

    struct DataInfo yuvo2Data;
    yuvo2Data.id = NODE_ID_YUVO_2;
    yuvo2Data.fd = yuvo2FdPool.at(round);
    yuvo2Data.crop_region.p.x = 0;
    yuvo2Data.crop_region.p.y = 0;
    yuvo2Data.crop_region.s.w = outputWidth;
    yuvo2Data.crop_region.s.h = outputHeight;
    job->node_data.push_back(yuvo2Data);

    struct DataInfo yuvo3Data;
    yuvo3Data.id = NODE_ID_YUVO_3;
    yuvo3Data.fd = yuvo3FdPool.at(round);
    yuvo3Data.crop_region.p.x = 0;
    yuvo3Data.crop_region.p.y = 0;
    yuvo3Data.crop_region.s.w = outputWidth;
    yuvo3Data.crop_region.s.h = outputHeight;
    job->node_data.push_back(yuvo3Data);

#ifdef YUVO4
    struct DataInfo yuvo4Data;
    yuvo4Data.id = NODE_ID_YUVO_4;
    yuvo4Data.fd = yuvo4FdPool.at(round);
    yuvo4Data.crop_region.p.x = 0;
    yuvo4Data.crop_region.p.y = 0;
    yuvo4Data.crop_region.s.w = outputWidth;
    yuvo4Data.crop_region.s.h = outputHeight;
    job->node_data.push_back(yuvo4Data);
#endif
#ifdef YUVO5
    struct DataInfo yuvo5Data;
    yuvo5Data.id = NODE_ID_YUVO_5;
    yuvo5Data.fd = yuvo5FdPool.at(round);
    yuvo5Data.crop_region.p.x = 0;
    yuvo5Data.crop_region.p.y = 0;
    yuvo5Data.crop_region.s.w = outputWidth;
    yuvo5Data.crop_region.s.h = outputHeight;
    job->node_data.push_back(yuvo5Data);
#endif
#ifdef DRZS4NO1
    struct DataInfo drzs4no1Data;
    drzs4no1Data.id = NODE_ID_DRZS4NO_1;
    drzs4no1Data.fd = drzs4no1FdPool.at(round);
    drzs4no1Data.crop_region.p.x = 0;
    drzs4no1Data.crop_region.p.y = 0;
    drzs4no1Data.crop_region.s.w = outputWidth;
    drzs4no1Data.crop_region.s.h = outputHeight;
    job->node_data.push_back(drzs4no1Data);
#endif
#ifdef DRZS4NO2
    struct DataInfo drzs4no2Data;
    drzs4no2Data.id = NODE_ID_DRZS4NO_2;
    drzs4no2Data.fd = drzs4no2FdPool.at(round);
    drzs4no2Data.crop_region.p.x = 0;
    drzs4no2Data.crop_region.p.y = 0;
    drzs4no2Data.crop_region.s.w = outputWidth;
    drzs4no2Data.crop_region.s.h = outputHeight;
    job->node_data.push_back(drzs4no2Data);
#endif
#ifdef DRZS4NO3
    struct DataInfo drzs4no3Data;
    drzs4no3Data.id = NODE_ID_DRZS4NO_3;
    drzs4no3Data.fd = drzs4no3FdPool.at(round);
    drzs4no3Data.crop_region.p.x = 0;
    drzs4no3Data.crop_region.p.y = 0;
    drzs4no3Data.crop_region.s.w = outputWidth;
    drzs4no3Data.crop_region.s.h = outputHeight;
    job->node_data.push_back(drzs4no3Data);
#endif
#ifdef RZH1N2TO1
    struct DataInfo rzh1n2to1Data;
    rzh1n2to1Data.id = NODE_ID_RZH1N2TO_1;
    rzh1n2to1Data.fd = rzh1n2to1FdPool.at(round);
    rzh1n2to1Data.crop_region.p.x = 0;
    rzh1n2to1Data.crop_region.p.y = 0;
    rzh1n2to1Data.crop_region.s.w = outputWidth;
    rzh1n2to1Data.crop_region.s.h = outputHeight;
    job->node_data.push_back(rzh1n2to1Data);
#endif
#ifdef RZH1N2TO2
    struct DataInfo rzh1n2to2Data;
    rzh1n2to2Data.id = NODE_ID_RZH1N2TO_2;
    rzh1n2to2Data.fd = rzh1n2to2FdPool.at(round);
    rzh1n2to2Data.crop_region.p.x = 0;
    rzh1n2to2Data.crop_region.p.y = 0;
    rzh1n2to2Data.crop_region.s.w = outputWidth;
    rzh1n2to2Data.crop_region.s.h = outputHeight;
    job->node_data.push_back(rzh1n2to2Data);
#endif
#ifdef RZH1N2TO3
    struct DataInfo rzh1n2to3Data;
    rzh1n2to3Data.id = NODE_ID_RZH1N2TO_3;
    rzh1n2to3Data.fd = rzh1n2to3FdPool.at(round);
    rzh1n2to3Data.crop_region.p.x = 0;
    rzh1n2to3Data.crop_region.p.y = 0;
    rzh1n2to3Data.crop_region.s.w = outputWidth;
    rzh1n2to3Data.crop_region.s.h = outputHeight;
    job->node_data.push_back(rzh1n2to3Data);
#endif

      sensorPipe->enque(*job, std::move(license));

      /* Dequeue buffers */
      // dequeue
      status = sensorPipe->deque(*job);
      if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
        EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "deque fail";
        TimerStop();
        return;
      }

      /* SOF event waiting */
      // listen to event
      SofEvent event;
      int64_t msg = 0;
      status = sensorPipe->waitSof(msg, event);
      if (status != true) {
        EXPECT_EQ(status, true) << "listen to event fail";
        TimerStop();
        return;
      }

      // acquire request
      license = pipeMgr->acquire();

      ++round;
      ++controlStep;
    }

    /* Stream off */
    // stop
    sensorPipe->stop();
    sensorPipeMgr->destroySensorPipe(sensorInfo.id);

    /* ION buffer post process */
    // free ION buffer
    for (auto& buf : imgoMappedBufPool) {
      if (buf) {
        LOGD("Free imgo va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    for (auto& buf : yuvo1MappedBufPool) {
      if (buf) {
        LOGD("Free yuvo1 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    for (auto& buf : yuvo2MappedBufPool) {
      if (buf) {
        LOGD("Free yuvo2 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    for (auto& buf : yuvo3MappedBufPool) {
      if (buf) {
        LOGD("Free yuvo3 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
#ifdef YUVO4
    for (auto& buf : yuvo4MappedBufPool) {
      if (buf) {
        LOGD("Free yuvo4 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
#endif
#ifdef YUVO5
    for (auto& buf : yuvo5MappedBufPool) {
      if (buf) {
        LOGD("Free yuvo5 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
#endif
#ifdef DRZS4NO1
    for (auto& buf : drzs4no1MappedBufPool) {
      if (buf) {
        LOGD("Free drzs4no1 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
#endif
#ifdef DRZS4NO2
    for (auto& buf : drzs4no2MappedBufPool) {
      if (buf) {
        LOGD("Free drzs4no2 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
#endif
#ifdef DRZS4NO3
    for (auto& buf : drzs4no3MappedBufPool) {
      if (buf) {
        LOGD("Free drzs4no3 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
#endif
#ifdef RZH1N2TO1
    for (auto& buf : rzh1n2to1MappedBufPool) {
      if (buf) {
        LOGD("Free rzh1n2to1 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
#endif
#ifdef RZH1N2TO2
    for (auto& buf : rzh1n2to2MappedBufPool) {
      if (buf) {
        LOGD("Free rzh1n2to2 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
#endif
#ifdef RZH1N2TO3
    for (auto& buf : rzh1n2to3MappedBufPool) {
      if (buf) {
        LOGD("Free rzh1n2to3 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
#endif
    // case end
    TimerStop();
  });
  main.detach();
  SetTimerTimeout(8000);
}

TEST_F(PipeMgrTest, SingleSvStreamWithSensor1) {
  TimerStart();
  m_num_buffers = 4;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;

  std::thread main([=]() {
    int32_t status = (int32_t)isp7::EPipeMgr::NO_ERROR;
    int media_index;
    int i;
    int sensorWidth;
    int sensorHeight;
    int outputWidth;
    int outputHeight;

    std::vector<int> imgoFdPool;
    std::unique_ptr<IRequestLicense> license;
    std::shared_ptr<ICamsysDeployment> camsysDeploy;
    std::shared_ptr<ICamsysDeployment> resultCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> pipelineDeploy;
    std::shared_ptr<ICamsysDeployment> configCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> configPipelineDeploy;
    std::shared_ptr<ISensorPipe> sensorPipe;

    SensorInfo sensorInfo;
    std::vector<StreamInfo> streamInfos;
    StreamInfo imgoInfo;
    EngineType engineType;
    ChannelId channelId;

    GetSensorSize(sensorWidth, sensorHeight);
    GetImgOutputSize(outputWidth, outputHeight);

    // config pipeline by the order:
    // 1. sensor
    // 2. dma output
    // 3. engine type constraint
    // 4. raw resource usage limit
    // 5. bin split on/off
    // 6. frz on/off
    std::shared_ptr<ICamsysDeploymentBuilder> camsysDeployBuilder =
        IPipeMgr::getInstance()->getDeploymentBuilder();

    camsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    sensorInfo.id = MAIN_CAM;
    sensorInfo.size.w = sensorWidth;
    sensorInfo.size.h = sensorHeight;
    sensorInfo.sensorMode = NORMAL;

    sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
    sensorInfo.fps = 30;

    imgoInfo.nodeId = NODE_ID_SV_MAIN_STREAM;
    imgoInfo.size.w = outputWidth;
    imgoInfo.size.h = outputHeight;
    imgoInfo.imageFormat = eImgFmt_BAYER10_BGGR;
    imgoInfo.rawFormat = PURE_RAW;
    imgoInfo.pool.bufNum = m_num_buffers;
    streamInfos.push_back(imgoInfo);

    engineType = CAMSV;
    channelId = CHANNEL_ID_IMG0;

    pipelineDeploy = camsysDeploy->getPipeline(sensorInfo.id, channelId);
    pipelineDeploy->setSensor(sensorInfo);
    pipelineDeploy->setStream(streamInfos);
    pipelineDeploy->setEngine(engineType);
    pipelineDeploy->setChannelId(channelId);

    resultCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    IPipeMgr::PipelineDeployStatus buildStatus =
        pipeMgr->tryBuild(camsysDeploy, resultCamsysDeploy);
    status = std::get<2>(buildStatus.begin()->second);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment build error";
      TimerStop();
      return;
    }

    streamInfos.clear();

    // check IMGO sizeimage and allocate dma buffer
    std::shared_ptr<IPipelineDeployment> pipe =
        resultCamsysDeploy->getPipeline(sensorInfo.id, channelId);
    auto& resultInfos = pipe->getStreamInfo();

    std::vector<std::shared_ptr<mcam::IImageBuffer>> imgoMappedBufPool;

    for (StreamInfo& info : resultInfos) {
      const auto bufferName = std::to_string(info.nodeId);
      switch (info.nodeId) {
        case NODE_ID_SV_MAIN_STREAM:
          // allocate imgo buffer
          for (i = 0; i < info.pool.bufNum; i++) {
            mcam::IImageBufferAllocator::ImgParam imgParam(
                eImgFmt_BLOB, NSCam::MSize(info.sizeImage, 1),
                LiteralConstant::kHybridBufferUsage);

            auto buffer = mcam::IImageBufferAllocator::alloc(
                testCaseName_, bufferName.c_str(), imgParam,
                true /*enableLog*/);

            if (!buffer) {
              EXPECT_TRUE(buffer) << "alloc buffer failed";
              TimerStop();
              return;
            }

            EXPECT_TRUE(buffer->lockBuf(testCaseName_,
                                        LiteralConstant::kHybridBufferUsage));

            int bufferFd = buffer->getFD();
            auto ptr = buffer->getBufVA(0);

            // store to a pool for management
            LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);
            imgoFdPool.push_back(bufferFd);
            info.pool.dmaFdPool.push_back(bufferFd);
            info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
            imgoMappedBufPool.push_back(std::move(buffer));
          }
          // put imgo info in streamInfos
          streamInfos.push_back(info);
          break;
        default:
          break;
      }
    }

    configCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    configPipelineDeploy =
        configCamsysDeploy->getPipeline(sensorInfo.id, channelId);

    configPipelineDeploy->setSensor(sensorInfo);
    configPipelineDeploy->setStream(streamInfos);
    configPipelineDeploy->setEngine(engineType);
    configPipelineDeploy->setChannelId(channelId);

    // acquire request
    license = pipeMgr->acquire();
    if (license == nullptr) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "acquire request license error";
      TimerStop();
      return;
    }

    IPipeMgr::PipelineDeployStatus configureStatus =
        pipeMgr->configure(configCamsysDeploy, license);
    status = std::get<2>(configureStatus.begin()->second);
    if (status != (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment configure";
      TimerStop();
      return;
    }

    requestfd_pool.requestFD_index = 0;
    int request_index = requestfd_pool.requestFD_index;

    // check current camsys deployment
    camsysDeploy = pipeMgr->getCurrentDeployment();
    camsysDeploy->dump();

    std::shared_ptr<ISensorPipeProvider> sensorPipeMgr =
        pipeMgr->getSensorPipeProvider();

    // create sensor pipe
    sensorPipe = sensorPipeMgr->createSensorPipe(sensorInfo.id);
    if (sensorPipe == NULL) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "create sensor pipe fail:" << sensorInfo.id;
      TimerStop();
      return;
    }

    /* Stream on */
    // start
    sensorPipe->start();

    int round = 0;
    SensorPipeJob* job = new SensorPipeJob(round);

    // set sensor ctrl
    int controlStep = 0;
    int gainControlBase = 64;
    int gainControlStepValue = 96 / 10;
    int exposureControlBase = 20000;
    int exposureControlStepValue = 6550 / 10;

    int shutter = exposureControlBase + exposureControlStepValue * controlStep;
    int gain = gainControlBase + gainControlStepValue * controlStep;
    for (int i = 0; i < m_max_exp_num; i++) {
      job->front_end_data.sensor_setting.exposure.table[i].exposure_line =
          shutter;
      job->front_end_data.sensor_setting.exposure.table[i].afe_gain = gain;
    }
    /* Enqueue buffers */
    // enqueue
    ASSERT_GT(imgoFdPool.size(), 0) << "imgo buffer fd pool is empty";

    struct DataInfo imgoData = {
        .id = NODE_ID_SV_MAIN_STREAM,
        .channelId = CHANNEL_ID_IMG0,
        .fd = imgoFdPool.at(round),
    };
    job->node_data.push_back(imgoData);

    sensorPipe->enque(*job, std::move(license));

    for (i = 1; i < m_num_buffers; i++) {
      /* Dequeue buffers */
      // dequeue
      status = sensorPipe->deque(*job);
      if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
        EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "deque fail";
        TimerStop();
        return;
      }

      /* SOF event waiting */
      // listen to event
      SofEvent event;
      int64_t msg = 0;
      status = sensorPipe->waitSof(msg, event);
      if (status != true) {
        EXPECT_EQ(status, true) << "listen to event fail";
        TimerStop();
        return;
      }

      // acquire request
      license = pipeMgr->acquire();

      round++;
      job = new SensorPipeJob(round);

      controlStep++;
      shutter = exposureControlBase + exposureControlStepValue * controlStep;
      gain = gainControlBase + gainControlStepValue * controlStep;
      for (int i = 0; i < m_max_exp_num; i++) {
        job->front_end_data.sensor_setting.exposure.table[i].exposure_line =
            shutter;
        job->front_end_data.sensor_setting.exposure.table[i].afe_gain = gain;
      }

      struct DataInfo imgoData = {
          .id = NODE_ID_SV_MAIN_STREAM,
          .channelId = CHANNEL_ID_IMG0,
          .fd = imgoFdPool.at(round),
      };

      job->node_data.push_back(imgoData);

      sensorPipe->enque(*job, std::move(license));
    }

    /* Dequeue buffers */
    // dequeue
    status = sensorPipe->deque(*job);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "deque fail";
      TimerStop();
      return;
    }

    /* Stream off */
    // stop
    sensorPipe->stop();
    sensorPipeMgr->destroySensorPipe(sensorInfo.id);

    /* ION buffer post process */
    // free ION buffer
    for (auto& buf : imgoMappedBufPool) {
      if (buf) {
        LOGD("Free imgo va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }

    // case end
    TimerStop();
  });
  main.detach();
  SetTimerTimeout(8000);
  pipeMgr->cleanInstance();
}

TEST_F(PipeMgrTest, SingleStream1WithPDAF) {
  TimerStart();
  m_num_buffers = 4;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;

  std::thread main([=]() {
    int32_t status = (int32_t)isp7::EPipeMgr::NO_ERROR;
    int media_index;
    int i;
    int sensorWidth;
    int sensorHeight;
    int outputWidth;
    int outputHeight;
    uint32_t enPdaf = 1;

    std::vector<int> imgoFdPool;
    std::vector<int> pdafFdPool;
    std::unique_ptr<IRequestLicense> license;
    std::shared_ptr<ICamsysDeployment> camsysDeploy;
    std::shared_ptr<ICamsysDeployment> resultCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> pipelineDeploy;
    std::shared_ptr<ICamsysDeployment> configCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> configPipelineDeploy;
    std::shared_ptr<ISensorPipe> sensorPipe;

    SensorInfo sensorInfo;
    std::vector<StreamInfo> streamInfos;
    StreamInfo imgoInfo;
    StreamInfo pdafInfo;
    EngineType engineType;
    ChannelId channelId;

    GetSensorSize(sensorWidth, sensorHeight);
    GetImgOutputSize(outputWidth, outputHeight);

    // config pipeline by the order:
    // 1. sensor
    // 2. dma output
    // 3. engine type constraint
    // 4. raw resource usage limit
    // 5. bin split on/off
    // 6. frz on/off
    std::shared_ptr<ICamsysDeploymentBuilder> camsysDeployBuilder =
        IPipeMgr::getInstance()->getDeploymentBuilder();

    camsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    sensorInfo.id = MAIN_CAM;
    sensorInfo.size.w = sensorWidth;
    sensorInfo.size.h = sensorHeight;
    sensorInfo.metaSize[CHANNEL_ID_PDAF3].w = 1240;
    sensorInfo.metaSize[CHANNEL_ID_PDAF3].h = 1488;
    sensorInfo.sensorMode = PDAF_TEST_PATTERN;

    sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
    sensorInfo.fps = 30;

    // imgo
    pipelineDeploy = camsysDeploy->getPipeline(sensorInfo.id, CHANNEL_ID_IMG0);

    imgoInfo.nodeId = NODE_ID_MAIN_STREAM;
    imgoInfo.size.w = outputWidth;
    imgoInfo.size.h = outputHeight;
    imgoInfo.imageFormat = eImgFmt_BAYER10_BGGR;
    imgoInfo.rawFormat = PURE_RAW;
    imgoInfo.pool.bufNum = m_num_buffers;
    streamInfos.push_back(imgoInfo);

    engineType = RAW;
    channelId = CHANNEL_ID_IMG0;

    pipelineDeploy->setSensor(sensorInfo);
    pipelineDeploy->setStream(streamInfos);
    pipelineDeploy->setEngine(engineType);
    pipelineDeploy->setChannelId(channelId);

    // pdaf
    streamInfos.clear();
    pipelineDeploy = camsysDeploy->getPipeline(sensorInfo.id, CHANNEL_ID_PDAF3);

    pdafInfo.nodeId = NODE_ID_SV_MAIN_STREAM;
    pdafInfo.size.w = 1240;
    pdafInfo.size.h = 1488;
    pdafInfo.imageFormat = eImgFmt_BAYER10_BGGR;
    pdafInfo.rawFormat = PURE_RAW;
    pdafInfo.pool.bufNum = m_num_buffers;
    streamInfos.push_back(pdafInfo);

    engineType = CAMSV;
    channelId = CHANNEL_ID_PDAF3;

    pipelineDeploy->setSensor(sensorInfo);
    pipelineDeploy->setStream(streamInfos);
    pipelineDeploy->setEngine(engineType);
    pipelineDeploy->setChannelId(channelId);

    resultCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    IPipeMgr::PipelineDeployStatus buildStatus =
        pipeMgr->tryBuild(camsysDeploy, resultCamsysDeploy);
    status = std::get<2>(buildStatus.begin()->second);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment build error";
      TimerStop();
      return;
    }

    streamInfos.clear();

    // check IMGO/PDAF sizeimage and allocate dma buffer
    std::shared_ptr<IPipelineDeployment> pipe;
    std::vector<StreamInfo> resultInfos;

    std::vector<std::shared_ptr<mcam::IImageBuffer>> imgoMappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> pdafMappedBufPool;

    pipe = resultCamsysDeploy->getPipeline(sensorInfo.id, CHANNEL_ID_IMG0);
    resultInfos = pipe->getStreamInfo();
    for (StreamInfo& info : resultInfos) {
      const auto bufferName = std::to_string(info.nodeId);
      switch (info.nodeId) {
        case NODE_ID_MAIN_STREAM:
          // allocate imgo buffer
          for (i = 0; i < info.pool.bufNum; i++) {
            mcam::IImageBufferAllocator::ImgParam imgParam(
                eImgFmt_BLOB, NSCam::MSize(info.sizeImage, 1),
                LiteralConstant::kHybridBufferUsage);

            auto buffer = mcam::IImageBufferAllocator::alloc(
                testCaseName_, bufferName.c_str(), imgParam,
                true /*enableLog*/);

            if (!buffer) {
              EXPECT_TRUE(buffer) << "alloc buffer failed";
              TimerStop();
              return;
            }

            EXPECT_TRUE(buffer->lockBuf(testCaseName_,
                                        LiteralConstant::kHybridBufferUsage));

            int bufferFd = buffer->getFD();
            auto ptr = buffer->getBufVA(0);

            // store to a pool for management
            LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);
            imgoFdPool.push_back(bufferFd);
            info.pool.dmaFdPool.push_back(bufferFd);
            info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
            imgoMappedBufPool.push_back(std::move(buffer));
          }
          // put imgo info in streamInfos
          streamInfos.push_back(info);
          imgoInfo = info;
          break;
        default:
          break;
      }
    }

    pipe = resultCamsysDeploy->getPipeline(sensorInfo.id, CHANNEL_ID_PDAF3);
    resultInfos = pipe->getStreamInfo();
    for (StreamInfo& info : resultInfos) {
      const auto bufferName = std::to_string(info.nodeId);
      switch (info.nodeId) {
        case NODE_ID_SV_MAIN_STREAM:
          if (enPdaf) {
            // allocate sv imgo buffer
            for (i = 0; i < info.pool.bufNum; i++) {
              mcam::IImageBufferAllocator::ImgParam imgParam(
                  eImgFmt_BLOB, NSCam::MSize(info.sizeImage, 1),
                  LiteralConstant::kHybridBufferUsage);

              auto buffer = mcam::IImageBufferAllocator::alloc(
                  testCaseName_, bufferName.c_str(), imgParam,
                  true /*enableLog*/);

              if (!buffer) {
                EXPECT_TRUE(buffer) << "alloc buffer failed";
                TimerStop();
                return;
              }

              EXPECT_TRUE(buffer->lockBuf(testCaseName_,
                                          LiteralConstant::kHybridBufferUsage));

              int bufferFd = buffer->getFD();
              auto ptr = buffer->getBufVA(0);

              // store to a pool for management
              LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);
              pdafFdPool.push_back(bufferFd);
              info.pool.dmaFdPool.push_back(bufferFd);
              info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
              pdafMappedBufPool.push_back(std::move(buffer));
            }
            // put imgo info in streamInfos
            streamInfos.push_back(info);
            pdafInfo = info;
          }
          break;
        default:
          break;
      }
    }

    configCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    // imgo
    configPipelineDeploy =
        configCamsysDeploy->getPipeline(sensorInfo.id, CHANNEL_ID_IMG0);

    engineType = RAW;

    streamInfos.clear();
    streamInfos.push_back(imgoInfo);

    configPipelineDeploy->setSensor(sensorInfo);
    configPipelineDeploy->setStream(streamInfos);
    configPipelineDeploy->setEngine(engineType);
    configPipelineDeploy->setChannelId(CHANNEL_ID_IMG0);

    // pdaf
    configPipelineDeploy =
        configCamsysDeploy->getPipeline(sensorInfo.id, CHANNEL_ID_PDAF3);

    engineType = CAMSV;

    streamInfos.clear();
    streamInfos.push_back(pdafInfo);

    configPipelineDeploy->setSensor(sensorInfo);
    configPipelineDeploy->setStream(streamInfos);
    configPipelineDeploy->setEngine(engineType);
    configPipelineDeploy->setChannelId(CHANNEL_ID_PDAF3);

    // acquire request
    license = pipeMgr->acquire();
    if (license == nullptr) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "acquire request license error";
      TimerStop();
      return;
    }

    IPipeMgr::PipelineDeployStatus configureStatus =
        pipeMgr->configure(configCamsysDeploy, license);
    status = std::get<2>(configureStatus.begin()->second);
    if (status != (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment configure";
      TimerStop();
      return;
    }

    requestfd_pool.requestFD_index = 0;
    int request_index = requestfd_pool.requestFD_index;

    // check current camsys deployment
    camsysDeploy = pipeMgr->getCurrentDeployment();
    camsysDeploy->dump();

    std::shared_ptr<ISensorPipeProvider> sensorPipeMgr =
        pipeMgr->getSensorPipeProvider();

    // create sensor pipe
    sensorPipe = sensorPipeMgr->createSensorPipe(sensorInfo.id);
    if (sensorPipe == NULL) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "create sensor pipe fail:" << sensorInfo.id;
      TimerStop();
      return;
    }

    /* Stream on */
    // start
    sensorPipe->start();

    int round = 0;
    SensorPipeJob* job = new SensorPipeJob(round);

    // set sensor ctrl
    int controlStep = 0;
    int gainControlBase = 64;
    int gainControlStepValue = 96 / 10;
    int exposureControlBase = 20000;
    int exposureControlStepValue = 6550 / 10;

    int shutter = exposureControlBase + exposureControlStepValue * controlStep;
    int gain = gainControlBase + gainControlStepValue * controlStep;
    for (int i = 0; i < m_max_exp_num; i++) {
      job->front_end_data.sensor_setting.exposure.table[i].exposure_line =
          shutter;
      job->front_end_data.sensor_setting.exposure.table[i].afe_gain = gain;
    }

    /* Enqueue buffers */
    // enqueue
    ASSERT_GT(imgoFdPool.size(), 0) << "imgo buffer fd pool is empty";
    if (enPdaf)
      ASSERT_GT(pdafFdPool.size(), 0) << "pdaf buffer fd pool is empty";

    struct DataInfo imgoData = {
        .id = NODE_ID_MAIN_STREAM,
        .channelId = CHANNEL_ID_IMG0,
        .fd = imgoFdPool.at(round),
    };
    struct DataInfo pdafData = {
        .id = NODE_ID_SV_MAIN_STREAM,
        .channelId = CHANNEL_ID_PDAF3,
        .fd = (enPdaf) ? pdafFdPool.at(round) : 0,
    };

    job->node_data.push_back(imgoData);
    if (enPdaf) job->node_data.push_back(pdafData);

    sensorPipe->enque(*job, std::move(license));

    for (i = 1; i < m_num_buffers; i++) {
      /* Dequeue buffers */
      // dequeue
      status = sensorPipe->deque(*job);
      if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
        EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "deque fail";
        TimerStop();
        return;
      }

      /* SOF event waiting */
      // listen to event
      SofEvent event;
      int64_t msg = 0;
      status = sensorPipe->waitSof(msg, event);
      if (status != true) {
        EXPECT_EQ(status, true) << "listen to event fail";
        TimerStop();
        return;
      }

      // acquire request
      license = pipeMgr->acquire();

      round++;
      job = new SensorPipeJob(round);

      controlStep++;
      shutter = exposureControlBase + exposureControlStepValue * controlStep;
      gain = gainControlBase + gainControlStepValue * controlStep;
      for (int i = 0; i < m_max_exp_num; i++) {
        job->front_end_data.sensor_setting.exposure.table[i].exposure_line =
            shutter;
        job->front_end_data.sensor_setting.exposure.table[i].afe_gain = gain;
      }
      struct DataInfo imgoData = {
          .id = NODE_ID_MAIN_STREAM,
          .channelId = CHANNEL_ID_IMG0,
          .fd = imgoFdPool.at(round),
      };
      struct DataInfo pdafData = {
          .id = NODE_ID_SV_MAIN_STREAM,
          .channelId = CHANNEL_ID_PDAF3,
          .fd = (enPdaf) ? pdafFdPool.at(round) : 0,
      };

      job->node_data.push_back(imgoData);
      if (enPdaf) job->node_data.push_back(pdafData);

      sensorPipe->enque(*job, std::move(license));
    }

    /* Dequeue buffers */
    // dequeue
    status = sensorPipe->deque(*job);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "deque fail";
      TimerStop();
      return;
    }

    /* Stream off */
    // stop
    sensorPipe->stop();
    sensorPipeMgr->destroySensorPipe(sensorInfo.id);

    /* ION buffer post process */
    // free ION buffer
    for (auto& buf : imgoMappedBufPool) {
      if (buf) {
        LOGD("Free imgo va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }

    if (enPdaf) {
      for (auto& buf : pdafMappedBufPool) {
        if (buf) {
          LOGD("Free pdaf va:0x%x", buf->getBufVA(0));
          buf->unlockBuf(testCaseName_);
        }
      }
    }
    // case end
    TimerStop();
  });
  main.detach();
  SetTimerTimeout(80000);
  pipeMgr->cleanInstance();
}

TEST_F(PipeMgrTest, SingleStreamRawiReinjectWithTestPattern) {
  TimerStart();
  m_num_buffers = 4;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;

  std::thread main([=]() {
    int32_t status = (int32_t)isp7::EPipeMgr::NO_ERROR;
    int media_index;
    int i;
    int sensorWidth;
    int sensorHeight;
    int outputWidth;
    int outputHeight;

    std::vector<int> imgoFdPool;
    std::vector<int> rawi2FdPool;
    std::vector<int> metaCfgFdPool;
    std::vector<int> meta0FdPool;
    std::vector<int> meta1FdPool;
    std::vector<int> meta2FdPool;

    std::unique_ptr<IRequestLicense> license;
    std::shared_ptr<ICamsysDeployment> camsysDeploy;
    std::shared_ptr<ICamsysDeployment> resultCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> pipelineDeploy;
    std::shared_ptr<ICamsysDeployment> configCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> configPipelineDeploy;
    std::shared_ptr<ISensorPipe> sensorPipe;

    SensorInfo sensorInfo;
    std::vector<StreamInfo> streamInfos;
    StreamInfo imgoInfo;
    StreamInfo rawi2Info;
    StreamInfo metaStatCfgInfo;
    StreamInfo metaStat0Info;
    StreamInfo metaStat1Info;
    StreamInfo metaStat2Info;

    EngineType engineType;

    GetSensorSize(sensorWidth, sensorHeight);
    GetImgOutputSize(outputWidth, outputHeight);

    // config pipeline by the order:
    // 1. sensor
    // 2. dma output
    // 3. engine type constraint
    // 4. raw resource usage limit
    // 5. bin split on/off
    // 6. frz on/off
    std::shared_ptr<ICamsysDeploymentBuilder> camsysDeployBuilder =
        IPipeMgr::getInstance()->getDeploymentBuilder();

    camsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    sensorInfo.id = MAIN_CAM;
    sensorInfo.size.w = sensorWidth;
    sensorInfo.size.h = sensorHeight;
    sensorInfo.sensorMode = TEST_PATTERN;

    sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
    sensorInfo.fps = 30;

    imgoInfo = {
        .nodeId = NODE_ID_MAIN_STREAM,
        .size.w = outputWidth,
        .size.h = outputHeight,
        .imageFormat = eImgFmt_BAYER10_BGGR,
        .rawFormat = PURE_RAW,
        .pool.bufNum = m_num_buffers,
    };
    streamInfos.push_back(imgoInfo);

    rawi2Info = {
        .nodeId = NODE_ID_RAWI_2,
        .size.w = outputWidth,
        .size.h = outputHeight,
        .imageFormat = eImgFmt_BAYER10_BGGR,
        .rawFormat = PURE_RAW,
        .pool.bufNum = m_num_buffers,
    };
    streamInfos.push_back(rawi2Info);

    engineType = RAW;

    pipelineDeploy = camsysDeploy->getPipeline();
    pipelineDeploy->setSensor(sensorInfo);
    pipelineDeploy->setStream(streamInfos);
    pipelineDeploy->setEngine(engineType);

    resultCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    IPipeMgr::PipelineDeployStatus buildStatus =
        pipeMgr->tryBuild(camsysDeploy, resultCamsysDeploy);
    status = std::get<2>(buildStatus.begin()->second);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment build error";
      TimerStop();
      return;
    }

    streamInfos.clear();

    // check IMGO/RRZO sizeimage and allocate dma buffer
    std::shared_ptr<IPipelineDeployment> pipe =
        resultCamsysDeploy->getPipeline(sensorInfo.id);

    if (pipe->getSensorId() != sensorInfo.id) {
      EXPECT_EQ(pipe->getSensorId(), sensorInfo.id)
          << "result deployment not found";
      TimerStop();
      return;
    }

    auto& resultInfos = pipe->getStreamInfo();

    std::vector<std::shared_ptr<mcam::IImageBuffer>> imgoMappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> raw2iMappedBufPool;

    for (StreamInfo& info : resultInfos) {
      const auto bufferName = std::to_string(info.nodeId);
      switch (info.nodeId) {
        case NODE_ID_MAIN_STREAM:
          // allocate imgo buffer
          for (i = 0; i < info.pool.bufNum; i++) {
            mcam::IImageBufferAllocator::ImgParam imgParam(
                eImgFmt_BLOB, NSCam::MSize(info.sizeImage, 1),
                LiteralConstant::kHybridBufferUsage);

            auto buffer = mcam::IImageBufferAllocator::alloc(
                testCaseName_, bufferName.c_str(), imgParam,
                true /*enableLog*/);

            if (!buffer) {
              EXPECT_TRUE(buffer) << "alloc buffer failed";
              TimerStop();
              return;
            }

            EXPECT_TRUE(buffer->lockBuf(testCaseName_,
                                        LiteralConstant::kHybridBufferUsage));

            int bufferFd = buffer->getFD();
            auto ptr = buffer->getBufVA(0);

            // store to a pool for management
            LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);
            imgoFdPool.push_back(bufferFd);
            info.pool.dmaFdPool.push_back(bufferFd);
            info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
            imgoMappedBufPool.push_back(std::move(buffer));
          }
          // put imgo info in streamInfos
          streamInfos.push_back(info);
          break;
        case NODE_ID_RAWI_2:
          // allocate rrzo buffer
          for (i = 0; i < info.pool.bufNum; i++) {
            mcam::IImageBufferAllocator::ImgParam imgParam(
                eImgFmt_BLOB, NSCam::MSize(info.sizeImage, 1),
                LiteralConstant::kHybridBufferUsage);

            auto buffer = mcam::IImageBufferAllocator::alloc(
                testCaseName_, bufferName.c_str(), imgParam,
                true /*enableLog*/);

            if (!buffer) {
              EXPECT_TRUE(buffer) << "alloc buffer failed";
              TimerStop();
              return;
            }

            EXPECT_TRUE(buffer->lockBuf(testCaseName_,
                                        LiteralConstant::kHybridBufferUsage));

            int bufferFd = buffer->getFD();
            auto ptr = buffer->getBufVA(0);

            // store to a pool for management
            LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);
            rawi2FdPool.push_back(bufferFd);
            info.pool.dmaFdPool.push_back(bufferFd);
            info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
            raw2iMappedBufPool.push_back(std::move(buffer));
          }
          // put rrzo info in streamInfos
          streamInfos.push_back(info);
          break;
        default:
          break;
      }
    }

    /* Meta statistics buffer preparation by ION framework */
    // meta stats info

    // 2. query for buffer size
    std::shared_ptr<IPipeCapability> pipeCap =
        IPipeMgr::getInstance()->getCapabilityConsultant();
    std::shared_ptr<MetaFormat> metaFormat;
    uint32_t metaCfgBufferSize;
    uint32_t meta0BufferSize;
    uint32_t meta1BufferSize;
    uint32_t meta2BufferSize;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> metaCfgMappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> meta0MappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> meta1MappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> meta2MappedBufPool;
    std::string bufferName;

    // meta stats cfg
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_META_STATS_CFG);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr)
          << "query meta stats cfg node format error";
      TimerStop();
      return;
    }

    metaCfgBufferSize = metaFormat->buffersize;
    metaStatCfgInfo.nodeId = NODE_ID_META_STATS_CFG;
    bufferName = std::to_string(metaStatCfgInfo.nodeId);
    for (i = 0; i < metaStatCfgInfo.pool.bufNum; i++) {
      mcam::IImageBufferAllocator::ImgParam imgParam(
          eImgFmt_BLOB, NSCam::MSize(metaCfgBufferSize, 1),
          LiteralConstant::kHybridBufferUsage);

      auto buffer = mcam::IImageBufferAllocator::alloc(
          testCaseName_, bufferName.c_str(), imgParam, true /*enableLog*/);

      if (!buffer) {
        EXPECT_TRUE(buffer) << "alloc buffer failed";
        TimerStop();
        return;
      }

      EXPECT_TRUE(
          buffer->lockBuf(testCaseName_, LiteralConstant::kHybridBufferUsage));

      int bufferFd = buffer->getFD();
      auto ptr = buffer->getBufVA(0);

      // store to a pool for management
      LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);
      metaCfgFdPool.push_back(bufferFd);
      metaStatCfgInfo.pool.dmaFdPool.push_back(bufferFd);
      metaStatCfgInfo.pool.mappedBufPool.push_back(
          reinterpret_cast<void*>(ptr));
      metaCfgMappedBufPool.push_back(std::move(buffer));
    }
    streamInfos.push_back(metaStatCfgInfo);

    // meta stats0
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_META_STATS_0);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr) << "query meta stats 0 node format error";
      TimerStop();
      return;
    }

    meta0BufferSize = metaFormat->buffersize;
    metaStat0Info.nodeId = NODE_ID_META_STATS_0;
    bufferName = std::to_string(metaStat0Info.nodeId);
    for (i = 0; i < metaStat0Info.pool.bufNum; i++) {
      mcam::IImageBufferAllocator::ImgParam imgParam(
          eImgFmt_BLOB, NSCam::MSize(meta0BufferSize, 1),
          LiteralConstant::kHybridBufferUsage);

      auto buffer = mcam::IImageBufferAllocator::alloc(
          testCaseName_, bufferName.c_str(), imgParam, true /*enableLog*/);

      if (!buffer) {
        EXPECT_TRUE(buffer) << "alloc buffer failed";
        TimerStop();
        return;
      }

      EXPECT_TRUE(
          buffer->lockBuf(testCaseName_, LiteralConstant::kHybridBufferUsage));

      int bufferFd = buffer->getFD();
      auto ptr = buffer->getBufVA(0);

      // store to a pool for management
      LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);
      meta0FdPool.push_back(bufferFd);
      metaStat0Info.pool.dmaFdPool.push_back(bufferFd);
      metaStat0Info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
      meta0MappedBufPool.push_back(std::move(buffer));
    }
    streamInfos.push_back(metaStat0Info);

    // meta stats1
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_META_STATS_1);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr) << "query meta stats 1 node format error";
      TimerStop();
      return;
    }

    meta1BufferSize = metaFormat->buffersize;
    metaStat1Info.nodeId = NODE_ID_META_STATS_1;
    bufferName = std::to_string(metaStat1Info.nodeId);
    for (i = 0; i < metaStat1Info.pool.bufNum; i++) {
      mcam::IImageBufferAllocator::ImgParam imgParam(
          eImgFmt_BLOB, NSCam::MSize(meta1BufferSize, 1),
          LiteralConstant::kHybridBufferUsage);

      auto buffer = mcam::IImageBufferAllocator::alloc(
          testCaseName_, bufferName.c_str(), imgParam, true /*enableLog*/);

      if (!buffer) {
        EXPECT_TRUE(buffer) << "alloc buffer failed";
        TimerStop();
        return;
      }

      EXPECT_TRUE(
          buffer->lockBuf(testCaseName_, LiteralConstant::kHybridBufferUsage));

      int bufferFd = buffer->getFD();
      auto ptr = buffer->getBufVA(0);

      // store to a pool for management
      LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);

      meta1FdPool.push_back(bufferFd);
      metaStat1Info.pool.dmaFdPool.push_back(bufferFd);
      metaStat1Info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
      meta1MappedBufPool.push_back(std::move(buffer));
    }
    streamInfos.push_back(metaStat1Info);

    // meta stats2
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_META_STATS_2);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr) << "query meta stats 2 node format error";
      TimerStop();
      return;
    }

    meta2BufferSize = metaFormat->buffersize;
    metaStat2Info.nodeId = NODE_ID_META_STATS_2;
    bufferName = std::to_string(metaStat2Info.nodeId);
    for (i = 0; i < metaStat2Info.pool.bufNum; i++) {
      mcam::IImageBufferAllocator::ImgParam imgParam(
          eImgFmt_BLOB, NSCam::MSize(meta2BufferSize, 1),
          LiteralConstant::kHybridBufferUsage);

      auto buffer = mcam::IImageBufferAllocator::alloc(
          testCaseName_, bufferName.c_str(), imgParam, true /*enableLog*/);

      if (!buffer) {
        EXPECT_TRUE(buffer) << "alloc buffer failed";
        TimerStop();
        return;
      }

      EXPECT_TRUE(
          buffer->lockBuf(testCaseName_, LiteralConstant::kHybridBufferUsage));

      int bufferFd = buffer->getFD();
      auto ptr = buffer->getBufVA(0);

      // store to a pool for management
      LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);
      meta2FdPool.push_back(bufferFd);
      metaStat2Info.pool.dmaFdPool.push_back(bufferFd);
      metaStat2Info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
      meta2MappedBufPool.push_back(std::move(buffer));
    }
    streamInfos.push_back(metaStat2Info);

    configCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    configPipelineDeploy = configCamsysDeploy->getPipeline();

    configPipelineDeploy->setSensor(sensorInfo);
    configPipelineDeploy->setStream(streamInfos);
    configPipelineDeploy->setEngine(engineType);

    if (configPipelineDeploy->getSensorId() != sensorInfo.id) {
      EXPECT_EQ(configPipelineDeploy->getSensorId(), sensorInfo.id)
          << "config pipeline sensor info error";
      TimerStop();
      return;
    }

    // acquire request
    license = pipeMgr->acquire();
    if (license == nullptr) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "acquire request license error";
      TimerStop();
      return;
    }

    IPipeMgr::PipelineDeployStatus configureStatus =
        pipeMgr->configure(configCamsysDeploy, license);
    status = std::get<2>(configureStatus.begin()->second);
    if (status != (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment configure fail";
      TimerStop();
      return;
    }

    requestfd_pool.requestFD_index = 0;
    int request_index = requestfd_pool.requestFD_index;

    // check current camsys deployment
    camsysDeploy = pipeMgr->getCurrentDeployment();
    camsysDeploy->dump();

    std::shared_ptr<ISensorPipeProvider> sensorPipeMgr =
        pipeMgr->getSensorPipeProvider();

    // create sensor pipe
    sensorPipe = sensorPipeMgr->createSensorPipe(sensorInfo.id);
    if (sensorPipe == NULL) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "create sensor pipe fail:" << sensorInfo.id;
      TimerStop();
      return;
    }

    int round = 0;
    SensorPipeJob* job = new SensorPipeJob(round);

    // no sensor so no need to set sensor ctrl

    /* Enqueue buffers */
    // enqueue
    ASSERT_GT(imgoFdPool.size(), 0) << "imgo buffer fd pool is empty";
    ASSERT_GT(metaCfgFdPool.size(), 0) << "metaCfg buffer fd pool is empty";
    ASSERT_GT(meta0FdPool.size(), 0) << "meta0 buffer fd pool is empty";
    ASSERT_GT(meta1FdPool.size(), 0) << "meta1 buffer fd pool is empty";
    ASSERT_GT(meta2FdPool.size(), 0) << "meta2 buffer fd pool is empty";

    struct DataInfo imgoData = {
        .id = NODE_ID_MAIN_STREAM,
        .fd = imgoFdPool.at(round),
    };
    struct DataInfo metaCfgData = {
        .id = NODE_ID_META_STATS_CFG,
        .fd = metaCfgFdPool.at(round),
    };
    struct DataInfo meta0Data = {
        .id = NODE_ID_META_STATS_0,
        .fd = meta0FdPool.at(round),
    };
    struct DataInfo meta1Data = {
        .id = NODE_ID_META_STATS_1,
        .fd = meta1FdPool.at(round),
    };
    struct DataInfo meta2Data = {
        .id = NODE_ID_META_STATS_2,
        .fd = meta2FdPool.at(round),
    };

    job->node_data.push_back(imgoData);
    job->node_data.push_back(metaCfgData);
    job->node_data.push_back(meta0Data);
    job->node_data.push_back(meta1Data);
    job->node_data.push_back(meta2Data);

    sensorPipe->enque(*job, std::move(license));

    /* Stream on */
    // start
    sensorPipe->start();

    for (i = 1; i < m_num_buffers; i++) {
      /* Dequeue buffers */
      // dequeue
      status = sensorPipe->deque(*job);
      if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
        EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "deque fail";
        TimerStop();
        return;
      }

      /* SOF event waiting */
      // listen to event
      SofEvent event;
      int64_t msg = 0;
      status = sensorPipe->waitSof(msg, event);
      if (status != true) {
        EXPECT_EQ(status, true) << "listen to event fail";
        TimerStop();
        return;
      }

      // acquire request
      license = pipeMgr->acquire();

      job = new SensorPipeJob(round);

      /* use already deque imgo buffer to reinject */
      struct DataInfo rawi2Data = {
          .id = NODE_ID_RAWI_2,
          .fd = imgoFdPool.at(0),
      };
      job->node_data.push_back(rawi2Data);

      round++;

      struct DataInfo imgoData = {
          .id = NODE_ID_MAIN_STREAM,
          .fd = imgoFdPool.at(round),
      };
      struct DataInfo metaCfgData = {
          .id = NODE_ID_META_STATS_CFG,
          .fd = metaCfgFdPool.at(round),
      };
      struct DataInfo meta0Data = {
          .id = NODE_ID_META_STATS_0,
          .fd = meta0FdPool.at(round),
      };
      struct DataInfo meta1Data = {
          .id = NODE_ID_META_STATS_1,
          .fd = meta1FdPool.at(round),
      };
      struct DataInfo meta2Data = {
          .id = NODE_ID_META_STATS_2,
          .fd = meta2FdPool.at(round),
      };

      job->node_data.push_back(imgoData);
      job->node_data.push_back(metaCfgData);
      job->node_data.push_back(meta0Data);
      job->node_data.push_back(meta1Data);
      job->node_data.push_back(meta2Data);

      sensorPipe->enque(*job, std::move(license));
    }

    /* Dequeue buffers */
    // dequeue
    status = sensorPipe->deque(*job);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "deque fail";
      TimerStop();
      return;
    }

    /* Stream off */
    // stop
    sensorPipe->stop();
    sensorPipeMgr->destroySensorPipe(sensorInfo.id);

    /* ION buffer post process */
    // free ION buffer
    for (auto& buf : imgoMappedBufPool) {
      if (buf) {
        LOGD("Free imgo va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    for (auto& buf : raw2iMappedBufPool) {
      if (buf) {
        LOGD("Free raw2i va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // meta stats cfg
    for (auto& buf : metaCfgMappedBufPool) {
      if (buf) {
        LOGD("Free meta cfg va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // meta stats0
    for (auto& buf : meta0MappedBufPool) {
      if (buf) {
        LOGD("Free meta0 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // meta stats1
    for (auto& buf : meta1MappedBufPool) {
      if (buf) {
        LOGD("Free meta1 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // meta stats2
    for (auto& buf : meta2MappedBufPool) {
      if (buf) {
        LOGD("Free meta2 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }

    // case end
    TimerStop();
  });
  main.detach();
  SetTimerTimeout(8000);
  pipeMgr->cleanInstance();
}

TEST_F(PipeMgrTest, SingleStreamWithStaggerPattern) {
  TimerStart();
  m_num_buffers = 4;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;

  std::thread main([=]() {
    int32_t status = (int32_t)isp7::EPipeMgr::NO_ERROR;
    int media_index;
    uint32_t sensorAmount = 1;
    int i;
    int sensorWidth;
    int sensorHeight;
    int outputWidth;
    int outputHeight;

    std::vector<int> imgoFdPool;
    std::vector<int> yuvo1FdPool;
    std::vector<int> metaCfgFdPool;
    std::vector<int> meta0FdPool;
    std::vector<int> meta1FdPool;
    std::vector<int> meta2FdPool;

    std::unique_ptr<IRequestLicense> license;
    std::shared_ptr<ICamsysDeployment> camsysDeploy;
    std::shared_ptr<ICamsysDeployment> resultCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> pipelineDeploy;
    std::shared_ptr<ICamsysDeployment> configCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> configPipelineDeploy;
    std::shared_ptr<ISensorPipe> sensorPipe;

    SensorInfo sensorInfo;
    std::vector<StreamInfo> streamInfos;
    StreamInfo imgoInfo;
    StreamInfo yuvo1Info;
    StreamInfo metaStatCfgInfo;
    StreamInfo metaStat0Info;
    StreamInfo metaStat1Info;
    StreamInfo metaStat2Info;

    EngineType engineType;

    GetSensorSize(sensorWidth, sensorHeight);
    GetImgOutputSize(outputWidth, outputHeight);

    // config pipeline by the order:
    // 1. sensor
    // 2. dma output
    // 3. engine type constraint
    // 4. raw resource usage limit
    // 5. bin split on/off
    // 6. frz on/off
    std::shared_ptr<ICamsysDeploymentBuilder> camsysDeployBuilder =
        IPipeMgr::getInstance()->getDeploymentBuilder();

    camsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    sensorInfo.id = MAIN_CAM;
    sensorInfo.size.w = sensorWidth;
    sensorInfo.size.h = sensorHeight;
    sensorInfo.sensorMode = STAGGER_TEST_PATTERN;

    sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
    sensorInfo.fps = 30;

    imgoInfo = {
        .nodeId = NODE_ID_MAIN_STREAM,
        .size.w = outputWidth,
        .size.h = outputHeight,
        .imageFormat = eImgFmt_BAYER10_BGGR,
        .rawFormat = PURE_RAW,
        .pool.bufNum = m_num_buffers,
    };
    streamInfos.push_back(imgoInfo);

    yuvo1Info = {
        .nodeId = NODE_ID_YUVO_1,
        .size.w = outputWidth,
        .size.h = outputHeight,
        .imageFormat = eImgFmt_MTK_YUV_P010,
        .pool.bufNum = m_num_buffers,
    };
    streamInfos.push_back(yuvo1Info);

    engineType = RAW;

    pipelineDeploy = camsysDeploy->getPipeline();
    pipelineDeploy->setSensor(sensorInfo);
    pipelineDeploy->setStream(streamInfos);
    pipelineDeploy->setEngine(engineType);

    resultCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    IPipeMgr::PipelineDeployStatus buildStatus =
        pipeMgr->tryBuild(camsysDeploy, resultCamsysDeploy);
    status = std::get<2>(buildStatus.begin()->second);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment build error";
      TimerStop();
      return;
    }

    streamInfos.clear();

    // check IMGO sizeimage and allocate dma buffer
    std::shared_ptr<IPipelineDeployment> pipe =
        resultCamsysDeploy->getPipeline(0);
    uint32_t imgo_buffer_size;
    uint32_t yuvo1_buffer_size;
    std::vector<StreamInfo> resultInfos = pipe->getStreamInfo();

    std::vector<std::shared_ptr<mcam::IImageBuffer>> imgoMappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> yuvo1MappedBufPool;

    for (StreamInfo& info : resultInfos) {
      const auto bufferName = std::to_string(info.nodeId);
      switch (info.nodeId) {
        case NODE_ID_MAIN_STREAM: {
          // allocate imgo buffer
          imgo_buffer_size = info.sizeImage * 2;
          LOGD("sizeImage:%d, imgo_buffer_size:%d", info.sizeImage,
               imgo_buffer_size);
          for (i = 0; i < info.pool.bufNum; i++) {
            mcam::IImageBufferAllocator::ImgParam imgParam(
                eImgFmt_BLOB, NSCam::MSize(imgo_buffer_size, 1),
                LiteralConstant::kHybridBufferUsage);

            auto buffer = mcam::IImageBufferAllocator::alloc(
                testCaseName_, bufferName.c_str(), imgParam,
                true /*enableLog*/);

            if (!buffer) {
              EXPECT_TRUE(buffer) << "alloc buffer failed";
              TimerStop();
              return;
            }

            EXPECT_TRUE(buffer->lockBuf(testCaseName_,
                                        LiteralConstant::kHybridBufferUsage));

            int bufferFd = buffer->getFD();
            auto ptr = buffer->getBufVA(0);

            // store to a pool for management
            LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);

            imgoFdPool.push_back(bufferFd);
            info.pool.dmaFdPool.push_back(bufferFd);
            info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
            imgoMappedBufPool.push_back(std::move(buffer));
          }
          // put imgo info in streamInfos
          streamInfos.push_back(info);
          break;
        }
        case NODE_ID_YUVO_1: {
          // allocate imgo buffer
          yuvo1_buffer_size = info.sizeImage;
          LOGD("sizeImage:%d, yuvo1_buffer_size:%d", info.sizeImage,
               yuvo1_buffer_size);
          for (i = 0; i < info.pool.bufNum; i++) {
            mcam::IImageBufferAllocator::ImgParam imgParam(
                eImgFmt_BLOB, NSCam::MSize(yuvo1_buffer_size, 1),
                LiteralConstant::kHybridBufferUsage);

            auto buffer = mcam::IImageBufferAllocator::alloc(
                testCaseName_, bufferName.c_str(), imgParam,
                true /*enableLog*/);

            if (!buffer) {
              EXPECT_TRUE(buffer) << "alloc buffer failed";
              TimerStop();
              return;
            }

            EXPECT_TRUE(buffer->lockBuf(testCaseName_,
                                        LiteralConstant::kHybridBufferUsage));

            int bufferFd = buffer->getFD();
            auto ptr = buffer->getBufVA(0);

            // store to a pool for management
            LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);
            yuvo1FdPool.push_back(bufferFd);
            info.pool.dmaFdPool.push_back(bufferFd);
            info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
            yuvo1MappedBufPool.push_back(std::move(buffer));
          }
          // put imgo info in streamInfos
          streamInfos.push_back(info);
          break;
        }
        default:
          break;
      }
    }

    // TODO(meta): add prepare meta buffer API with different meta config set
    std::shared_ptr<IPipeCapability> pipeCap =
        IPipeMgr::getInstance()->getCapabilityConsultant();
    std::shared_ptr<MetaFormat> metaFormat;
    uint32_t metaCfgBufferSize;
    uint32_t meta0BufferSize;
    uint32_t meta1BufferSize;
    uint32_t meta2BufferSize;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> metaCfgMappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> meta0MappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> meta1MappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> meta2MappedBufPool;
    std::string bufferName;

    // meta stats cfg
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_META_STATS_CFG);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr)
          << "query meta stats cfg node format error";
      TimerStop();
      return;
    }

    metaCfgBufferSize = metaFormat->buffersize;
    metaStatCfgInfo.nodeId = NODE_ID_META_STATS_CFG;
    bufferName = std::to_string(metaStatCfgInfo.nodeId);
    for (i = 0; i < metaStatCfgInfo.pool.bufNum; i++) {
      mcam::IImageBufferAllocator::ImgParam imgParam(
          eImgFmt_BLOB, NSCam::MSize(metaCfgBufferSize, 1),
          LiteralConstant::kHybridBufferUsage);

      auto buffer = mcam::IImageBufferAllocator::alloc(
          testCaseName_, bufferName.c_str(), imgParam, true /*enableLog*/);

      if (!buffer) {
        EXPECT_TRUE(buffer) << "alloc buffer failed";
        TimerStop();
        return;
      }

      EXPECT_TRUE(
          buffer->lockBuf(testCaseName_, LiteralConstant::kHybridBufferUsage));

      int bufferFd = buffer->getFD();
      auto ptr = buffer->getBufVA(0);

      // store to a pool for management
      LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);
      metaCfgFdPool.push_back(bufferFd);
      metaStatCfgInfo.pool.dmaFdPool.push_back(bufferFd);
      metaStatCfgInfo.pool.mappedBufPool.push_back(
          reinterpret_cast<void*>(ptr));
      metaCfgMappedBufPool.push_back(std::move(buffer));
    }
    streamInfos.push_back(metaStatCfgInfo);

    // meta stats0
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_META_STATS_0);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr) << "query meta stats 0 node format error";
      TimerStop();
      return;
    }

    meta0BufferSize = metaFormat->buffersize;
    metaStat0Info.nodeId = NODE_ID_META_STATS_0;
    bufferName = std::to_string(metaStat0Info.nodeId);
    for (i = 0; i < metaStat0Info.pool.bufNum; i++) {
      mcam::IImageBufferAllocator::ImgParam imgParam(
          eImgFmt_BLOB, NSCam::MSize(meta0BufferSize, 1),
          LiteralConstant::kHybridBufferUsage);

      auto buffer = mcam::IImageBufferAllocator::alloc(
          testCaseName_, bufferName.c_str(), imgParam, true /*enableLog*/);

      if (!buffer) {
        EXPECT_TRUE(buffer) << "alloc buffer failed";
        TimerStop();
        return;
      }

      EXPECT_TRUE(
          buffer->lockBuf(testCaseName_, LiteralConstant::kHybridBufferUsage));

      int bufferFd = buffer->getFD();
      auto ptr = buffer->getBufVA(0);

      // store to a pool for management
      LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);
      meta0FdPool.push_back(bufferFd);
      metaStat0Info.pool.dmaFdPool.push_back(bufferFd);
      metaStat0Info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
      meta0MappedBufPool.push_back(std::move(buffer));
    }

    streamInfos.push_back(metaStat0Info);

    // meta stats1
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_META_STATS_1);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr) << "query meta stats 1 node format error";
      TimerStop();
      return;
    }

    meta1BufferSize = metaFormat->buffersize;
    metaStat1Info.nodeId = NODE_ID_META_STATS_1;
    bufferName = std::to_string(metaStat1Info.nodeId);
    for (i = 0; i < metaStat1Info.pool.bufNum; i++) {
      mcam::IImageBufferAllocator::ImgParam imgParam(
          eImgFmt_BLOB, NSCam::MSize(meta1BufferSize, 1),
          LiteralConstant::kHybridBufferUsage);

      auto buffer = mcam::IImageBufferAllocator::alloc(
          testCaseName_, bufferName.c_str(), imgParam, true /*enableLog*/);

      if (!buffer) {
        EXPECT_TRUE(buffer) << "alloc buffer failed";
        TimerStop();
        return;
      }

      EXPECT_TRUE(
          buffer->lockBuf(testCaseName_, LiteralConstant::kHybridBufferUsage));

      int bufferFd = buffer->getFD();
      auto ptr = buffer->getBufVA(0);

      // store to a pool for management
      LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);

      meta1FdPool.push_back(bufferFd);
      metaStat1Info.pool.dmaFdPool.push_back(bufferFd);
      metaStat1Info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
      meta1MappedBufPool.push_back(std::move(buffer));
    }
    streamInfos.push_back(metaStat1Info);

    // meta stats2
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_META_STATS_2);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr) << "query meta stats 2 node format error";
      TimerStop();
      return;
    }

    meta2BufferSize = metaFormat->buffersize;
    metaStat2Info.nodeId = NODE_ID_META_STATS_2;
    bufferName = std::to_string(metaStat2Info.nodeId);
    for (i = 0; i < metaStat2Info.pool.bufNum; i++) {
      mcam::IImageBufferAllocator::ImgParam imgParam(
          eImgFmt_BLOB, NSCam::MSize(meta2BufferSize, 1),
          LiteralConstant::kHybridBufferUsage);

      auto buffer = mcam::IImageBufferAllocator::alloc(
          testCaseName_, bufferName.c_str(), imgParam, true /*enableLog*/);

      if (!buffer) {
        EXPECT_TRUE(buffer) << "alloc buffer failed";
        TimerStop();
        return;
      }

      EXPECT_TRUE(
          buffer->lockBuf(testCaseName_, LiteralConstant::kHybridBufferUsage));

      int bufferFd = buffer->getFD();
      auto ptr = buffer->getBufVA(0);

      // store to a pool for management
      LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);
      meta2FdPool.push_back(bufferFd);
      metaStat2Info.pool.dmaFdPool.push_back(bufferFd);
      metaStat2Info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
      meta2MappedBufPool.push_back(std::move(buffer));
    }
    streamInfos.push_back(metaStat2Info);

    // acquire request
    license = pipeMgr->acquire();
    if (license == nullptr) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "acquire request license error";
      TimerStop();
      return;
    }

    configCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    configPipelineDeploy = configCamsysDeploy->getPipeline();

    configPipelineDeploy->setSensor(sensorInfo);
    configPipelineDeploy->setStream(streamInfos);
    configPipelineDeploy->setEngine(engineType);
    configCamsysDeploy->dump();

    IPipeMgr::PipelineDeployStatus configureStatus =
        pipeMgr->configure(configCamsysDeploy, license);
    status = std::get<2>(configureStatus.begin()->second);
    if (status != (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment configure";
      TimerStop();
      return;
    }

    requestfd_pool.requestFD_index = 0;
    int request_index = requestfd_pool.requestFD_index;

    // check current camsys deployment
    camsysDeploy = pipeMgr->getCurrentDeployment();
    camsysDeploy->dump();

    std::shared_ptr<ISensorPipeProvider> sensorPipeMgr =
        pipeMgr->getSensorPipeProvider();

    // create sensor pipe
    sensorPipe = sensorPipeMgr->createSensorPipe(sensorInfo.id);
    if (sensorPipe == NULL) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "create sensor pipe fail:" << sensorInfo.id;
      TimerStop();
      return;
    }

    int round = 0;
    SensorPipeJob* job = new SensorPipeJob(round);

    /* Enqueue buffers */
    // enqueue
    ASSERT_GT(imgoFdPool.size(), 0) << "imgo buffer fd pool is empty";
    ASSERT_GT(metaCfgFdPool.size(), 0) << "metaCfg buffer fd pool is empty";
    ASSERT_GT(meta0FdPool.size(), 0) << "meta0 buffer fd pool is empty";
    ASSERT_GT(meta1FdPool.size(), 0) << "meta1 buffer fd pool is empty";
    ASSERT_GT(meta2FdPool.size(), 0) << "meta2 buffer fd pool is empty";

    struct DataInfo imgoData = {
        .id = NODE_ID_MAIN_STREAM,
        .fd = imgoFdPool.at(round),
    };
    struct DataInfo yuvo1Data = {
        .id = NODE_ID_YUVO_1,
        .fd = yuvo1FdPool.at(round),
    };
    struct DataInfo metaCfgData = {
        .id = NODE_ID_META_STATS_CFG,
        .fd = metaCfgFdPool.at(round),
    };
    struct DataInfo meta0Data = {
        .id = NODE_ID_META_STATS_0,
        .fd = meta0FdPool.at(round),
    };
    struct DataInfo meta1Data = {
        .id = NODE_ID_META_STATS_1,
        .fd = meta1FdPool.at(round),
    };
    struct DataInfo meta2Data = {
        .id = NODE_ID_META_STATS_2,
        .fd = meta2FdPool.at(round),
    };

    // 3exp stagger test pattern
    job->node_data.push_back(imgoData);
    job->node_data.push_back(imgoData);
    job->node_data.push_back(imgoData);

    job->node_data.push_back(yuvo1Data);

    job->node_data.push_back(metaCfgData);
    job->node_data.push_back(meta0Data);
    job->node_data.push_back(meta1Data);
    job->node_data.push_back(meta2Data);

    /* Stream on */
    // start
    sensorPipe->start();

    sensorPipe->enque(*job, std::move(license));

    for (i = 1; i < m_num_buffers; i++) {
      /* Dequeue buffers */
      // dequeue
      status = sensorPipe->deque(*job);
      if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
        EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "deque fail";
        TimerStop();
        return;
      }

      /* SOF event waiting */
      // listen to event
      SofEvent event;
      int64_t msg = 0;
      status = sensorPipe->waitSof(msg, event);
      if (status != true) {
        EXPECT_EQ(status, true) << "listen to event fail";
        TimerStop();
        return;
      }

      // acquire request
      license = pipeMgr->acquire();

      round++;
      job = new SensorPipeJob(round);

      struct DataInfo imgoData = {
          .id = NODE_ID_MAIN_STREAM,
          .fd = imgoFdPool.at(round),
      };
      struct DataInfo yuvo1Data = {
          .id = NODE_ID_YUVO_1,
          .fd = yuvo1FdPool.at(round),
      };
      struct DataInfo metaCfgData = {
          .id = NODE_ID_META_STATS_CFG,
          .fd = metaCfgFdPool.at(round),
      };
      struct DataInfo meta0Data = {
          .id = NODE_ID_META_STATS_0,
          .fd = meta0FdPool.at(round),
      };
      struct DataInfo meta1Data = {
          .id = NODE_ID_META_STATS_1,
          .fd = meta1FdPool.at(round),
      };
      struct DataInfo meta2Data = {
          .id = NODE_ID_META_STATS_2,
          .fd = meta2FdPool.at(round),
      };

      // 3exp stagger test pattern
      job->node_data.push_back(imgoData);
      job->node_data.push_back(imgoData);
      job->node_data.push_back(imgoData);
      job->node_data.push_back(yuvo1Data);
      job->node_data.push_back(metaCfgData);
      job->node_data.push_back(meta0Data);
      job->node_data.push_back(meta1Data);
      job->node_data.push_back(meta2Data);

      sensorPipe->enque(*job, std::move(license));
    }

    /* Dequeue buffers */
    // dequeue
    status = sensorPipe->deque(*job);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "deque fail";
      TimerStop();
      return;
    }

    /* Stream off */
    // stop
    sensorPipe->stop();
    sensorPipeMgr->destroySensorPipe(sensorInfo.id);

    /* ION buffer post process */
    // free ION buffer
    for (auto& buf : imgoMappedBufPool) {
      if (buf) {
        LOGD("Free imgo va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    for (auto& buf : yuvo1MappedBufPool) {
      if (buf) {
        LOGD("Free yuvo1 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // meta stats cfg
    for (auto& buf : metaCfgMappedBufPool) {
      if (buf) {
        LOGD("Free meta cfg va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // meta stats0
    for (auto& buf : meta0MappedBufPool) {
      if (buf) {
        LOGD("Free meta0 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // meta stats1
    for (auto& buf : meta1MappedBufPool) {
      if (buf) {
        LOGD("Free meta1 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // meta stats2
    for (auto& buf : meta2MappedBufPool) {
      if (buf) {
        LOGD("Free meta2 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }

    // case end
    TimerStop();
  });
  main.detach();
  SetTimerTimeout(8000);
  pipeMgr->cleanInstance();
}

TEST_F(PipeMgrTest, SingleStreamWithPreISPPattern) {
  TimerStart();
  m_num_buffers = 5;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;

  std::thread main([=]() {
    int32_t status = (int32_t)isp7::EPipeMgr::NO_ERROR;
    int media_index;
    uint32_t sensorAmount = 1;
    int i;
    int sensorWidth;
    int sensorHeight;
    int outputWidth;
    int outputHeight;

    std::vector<int> imgoFdPool;
    std::vector<int> yuvo1FdPool;
    std::vector<int> metaCfgFdPool;
    std::vector<int> meta0FdPool;
    std::vector<int> svimgo1FdPool;
    std::vector<int> svimgo2FdPool;
    std::vector<int> extmeta0FdPool;
    std::vector<int> extmeta1FdPool;
    std::vector<int> extmeta2FdPool;

    std::unique_ptr<IRequestLicense> license;
    std::shared_ptr<ICamsysDeployment> camsysDeploy;
    std::shared_ptr<ICamsysDeployment> resultCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> pipelineDeploy;
    std::shared_ptr<ICamsysDeployment> configCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> configPipelineDeploy;
    std::shared_ptr<ISensorPipe> sensorPipe;

    SensorInfo sensorInfo;
    std::vector<StreamInfo> streamInfos;
    StreamInfo imgoInfo;
    StreamInfo yuvo1Info;
    StreamInfo svimgo1Info;
    StreamInfo svimgo2Info;
    StreamInfo metaStatCfgInfo;
    StreamInfo metaStat0Info;
    StreamInfo extmetaStat0Info;
    StreamInfo extmetaStat1Info;
    StreamInfo extmetaStat2Info;
    EngineType engineType;

    GetTestModelSize(sensorWidth, sensorHeight);
    GetImgOutputSize(outputWidth, outputHeight);

    // config pipeline by the order:
    // 1. sensor
    // 2. dma output
    // 3. engine type constraint
    // 4. raw resource usage limit
    // 5. bin split on/off
    // 6. frz on/off
    std::shared_ptr<ICamsysDeploymentBuilder> camsysDeployBuilder =
        IPipeMgr::getInstance()->getDeploymentBuilder();

    camsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    sensorInfo.id = MAIN_CAM;
    sensorInfo.size.w = sensorWidth;
    sensorInfo.size.h = sensorHeight;
    sensorInfo.sensorMode = EXT_ISP_TEST_PATTERN;

    sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
    sensorInfo.fps = 30;

    imgoInfo = {
        .nodeId = NODE_ID_MAIN_STREAM,
        .size.w = outputWidth,
        .size.h = outputHeight,
        .imageFormat = eImgFmt_BAYER10_BGGR,
        .rawFormat = PURE_RAW,
        .pool.bufNum = m_num_buffers,
    };
    streamInfos.push_back(imgoInfo);

    yuvo1Info = {
        .nodeId = NODE_ID_YUVO_1,
        .size.w = outputWidth,
        .size.h = outputHeight,
        .imageFormat = eImgFmt_MTK_YUV_P010,
        .pool.bufNum = m_num_buffers,
    };
    streamInfos.push_back(yuvo1Info);

    svimgo1Info = {
        .nodeId = NODE_ID_SVIMGO_1,
        .size.w = outputWidth,
        .size.h = outputHeight,
        .imageFormat = eImgFmt_BAYER10_BGGR,
        .rawFormat = PURE_RAW,
        .pool.bufNum = m_num_buffers,
    };
    streamInfos.push_back(svimgo1Info);

    svimgo2Info = {
        .nodeId = NODE_ID_SVIMGO_2,
        .size.w = outputWidth,
        .size.h = outputHeight,
        .imageFormat = eImgFmt_BAYER10_BGGR,
        .rawFormat = PURE_RAW,
        .pool.bufNum = m_num_buffers,
    };
    streamInfos.push_back(svimgo2Info);
    engineType = RAW;

    pipelineDeploy = camsysDeploy->getPipeline();
    pipelineDeploy->setSensor(sensorInfo);
    pipelineDeploy->setStream(streamInfos);
    pipelineDeploy->setEngine(engineType);

    resultCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    IPipeMgr::PipelineDeployStatus buildStatus =
        pipeMgr->tryBuild(camsysDeploy, resultCamsysDeploy);
    status = std::get<2>(buildStatus.begin()->second);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment build error";
      TimerStop();
      return;
    }

    streamInfos.clear();

    // check IMGO sizeimage and allocate dma buffer
    std::shared_ptr<IPipelineDeployment> pipe =
        resultCamsysDeploy->getPipeline(0);
    uint32_t imgo_buffer_size;
    uint32_t yuvo1_buffer_size;
    uint32_t svimgo1_buffer_size;
    uint32_t svimgo2_buffer_size;
    std::vector<StreamInfo> resultInfos = pipe->getStreamInfo();

    std::vector<std::shared_ptr<mcam::IImageBuffer>> imgoMappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> yuvo1MappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> svimgo1MappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> svimgo2MappedBufPool;
    for (StreamInfo& info : resultInfos) {
      const auto bufferName = std::to_string(info.nodeId);
      switch (info.nodeId) {
        case NODE_ID_MAIN_STREAM: {
          // allocate imgo buffer
          imgo_buffer_size = info.sizeImage;
          LOGD("sizeImage:%d, imgo_buffer_size:%d", info.sizeImage,
               imgo_buffer_size);
          for (i = 0; i < info.pool.bufNum; i++) {
            mcam::IImageBufferAllocator::ImgParam imgParam(
                eImgFmt_BLOB, NSCam::MSize(imgo_buffer_size, 1),
                LiteralConstant::kHybridBufferUsage);

            auto buffer = mcam::IImageBufferAllocator::alloc(
                testCaseName_, bufferName.c_str(), imgParam,
                true /*enableLog*/);

            if (!buffer) {
              EXPECT_TRUE(buffer) << "alloc buffer failed";
              TimerStop();
              return;
            }

            EXPECT_TRUE(buffer->lockBuf(testCaseName_,
                                        LiteralConstant::kHybridBufferUsage));

            int bufferFd = buffer->getFD();
            auto ptr = buffer->getBufVA(0);

            // store to a pool for management
            LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);

            imgoFdPool.push_back(bufferFd);
            info.pool.dmaFdPool.push_back(bufferFd);
            info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
            imgoMappedBufPool.push_back(std::move(buffer));
          }
          // put imgo info in streamInfos
          streamInfos.push_back(info);
          break;
        }
        case NODE_ID_YUVO_1: {
          // allocate imgo buffer
          yuvo1_buffer_size = info.sizeImage;
          LOGD("sizeImage:%d, yuvo1_buffer_size:%d", info.sizeImage,
               yuvo1_buffer_size);
          for (i = 0; i < info.pool.bufNum; i++) {
            mcam::IImageBufferAllocator::ImgParam imgParam(
                eImgFmt_BLOB, NSCam::MSize(yuvo1_buffer_size, 1),
                LiteralConstant::kHybridBufferUsage);

            auto buffer = mcam::IImageBufferAllocator::alloc(
                testCaseName_, bufferName.c_str(), imgParam,
                true /*enableLog*/);

            if (!buffer) {
              EXPECT_TRUE(buffer) << "alloc buffer failed";
              TimerStop();
              return;
            }

            EXPECT_TRUE(buffer->lockBuf(testCaseName_,
                                        LiteralConstant::kHybridBufferUsage));

            int bufferFd = buffer->getFD();
            auto ptr = buffer->getBufVA(0);

            // store to a pool for management
            LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);
            yuvo1FdPool.push_back(bufferFd);
            info.pool.dmaFdPool.push_back(bufferFd);
            info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
            yuvo1MappedBufPool.push_back(std::move(buffer));
          }
          // put imgo info in streamInfos
          streamInfos.push_back(info);
          break;
        }
        case NODE_ID_SVIMGO_1: {
          // allocate svimgo1 buffer
          svimgo1_buffer_size = info.sizeImage;
          LOGD("sizeImage:%d, svimgo1_buffer_size:%d",
               info.sizeImage, svimgo1_buffer_size);
          for (i = 0; i < info.pool.bufNum; i++) {
            mcam::IImageBufferAllocator::ImgParam imgParam(
                eImgFmt_BLOB, NSCam::MSize(svimgo1_buffer_size, 1),
                LiteralConstant::kHybridBufferUsage);

            auto buffer = mcam::IImageBufferAllocator::alloc(
                testCaseName_, bufferName.c_str(), imgParam,
                true /*enableLog*/);

            if (!buffer) {
              EXPECT_TRUE(buffer) << "alloc buffer failed";
              TimerStop();
              return;
            }

            EXPECT_TRUE(buffer->lockBuf(testCaseName_,
                                        LiteralConstant::kHybridBufferUsage));

            int bufferFd = buffer->getFD();
            auto ptr = buffer->getBufVA(0);

            // store to a pool for management
            LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);

            svimgo1FdPool.push_back(bufferFd);
            info.pool.dmaFdPool.push_back(bufferFd);
            info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
            svimgo1MappedBufPool.push_back(std::move(buffer));
          }
          // put imgo info in streamInfos
          streamInfos.push_back(info);
          break;
        }
        case NODE_ID_SVIMGO_2: {
          // allocate svimgo2 buffer
          svimgo2_buffer_size = info.sizeImage;
          LOGD("sizeImage:%d, svimgo2_buffer_size:%d",
               info.sizeImage, svimgo2_buffer_size);
          for (i = 0; i < info.pool.bufNum; i++) {
            mcam::IImageBufferAllocator::ImgParam imgParam(
                eImgFmt_BLOB, NSCam::MSize(svimgo2_buffer_size, 1),
                LiteralConstant::kHybridBufferUsage);

            auto buffer = mcam::IImageBufferAllocator::alloc(
                testCaseName_, bufferName.c_str(), imgParam,
                true /*enableLog*/);

            if (!buffer) {
              EXPECT_TRUE(buffer) << "alloc buffer failed";
              TimerStop();
              return;
            }

            EXPECT_TRUE(buffer->lockBuf(testCaseName_,
                                        LiteralConstant::kHybridBufferUsage));

            int bufferFd = buffer->getFD();
            auto ptr = buffer->getBufVA(0);

            // store to a pool for management
            LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);

            svimgo2FdPool.push_back(bufferFd);
            info.pool.dmaFdPool.push_back(bufferFd);
            info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
            svimgo2MappedBufPool.push_back(std::move(buffer));
          }
          // put imgo info in streamInfos
          streamInfos.push_back(info);
          break;
        }
        default:
          break;
      }
    }

    // TODO(meta): add prepare meta buffer API with different meta config set
    std::shared_ptr<IPipeCapability> pipeCap =
        IPipeMgr::getInstance()->getCapabilityConsultant();
    std::shared_ptr<MetaFormat> metaFormat;
    uint32_t metaCfgBufferSize;
    uint32_t meta0BufferSize;
    uint32_t extmeta0BufferSize;
    uint32_t extmeta1BufferSize;
    uint32_t extmeta2BufferSize;

    std::vector<std::shared_ptr<mcam::IImageBuffer>> metaCfgMappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> meta0MappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> extmeta0MappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> extmeta1MappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> extmeta2MappedBufPool;
    std::string bufferName;

    // meta stats cfg
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_META_STATS_CFG);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr)
          << "query meta stats cfg node format error";
      TimerStop();
      return;
    }

    metaCfgBufferSize = metaFormat->buffersize;
    metaStatCfgInfo.nodeId = NODE_ID_META_STATS_CFG;
    bufferName = std::to_string(metaStatCfgInfo.nodeId);
    for (i = 0; i < metaStatCfgInfo.pool.bufNum; i++) {
      mcam::IImageBufferAllocator::ImgParam imgParam(
          eImgFmt_BLOB, NSCam::MSize(metaCfgBufferSize, 1),
          LiteralConstant::kHybridBufferUsage);

      auto buffer = mcam::IImageBufferAllocator::alloc(
          testCaseName_, bufferName.c_str(), imgParam, true /*enableLog*/);

      if (!buffer) {
        EXPECT_TRUE(buffer) << "alloc buffer failed";
        TimerStop();
        return;
      }

      EXPECT_TRUE(
          buffer->lockBuf(testCaseName_, LiteralConstant::kHybridBufferUsage));

      int bufferFd = buffer->getFD();
      auto ptr = buffer->getBufVA(0);

      // store to a pool for management
      LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);
      metaCfgFdPool.push_back(bufferFd);
      metaStatCfgInfo.pool.dmaFdPool.push_back(bufferFd);
      metaStatCfgInfo.pool.mappedBufPool.push_back(
          reinterpret_cast<void*>(ptr));
      metaCfgMappedBufPool.push_back(std::move(buffer));
    }
    streamInfos.push_back(metaStatCfgInfo);

    // meta stats0
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_META_STATS_0);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr) << "query meta stats 0 node format error";
      TimerStop();
      return;
    }

    meta0BufferSize = metaFormat->buffersize;
    metaStat0Info.nodeId = NODE_ID_META_STATS_0;
    bufferName = std::to_string(metaStat0Info.nodeId);
    for (i = 0; i < metaStat0Info.pool.bufNum; i++) {
      mcam::IImageBufferAllocator::ImgParam imgParam(
          eImgFmt_BLOB, NSCam::MSize(meta0BufferSize, 1),
          LiteralConstant::kHybridBufferUsage);

      auto buffer = mcam::IImageBufferAllocator::alloc(
          testCaseName_, bufferName.c_str(), imgParam, true /*enableLog*/);

      if (!buffer) {
        EXPECT_TRUE(buffer) << "alloc buffer failed";
        TimerStop();
        return;
      }

      EXPECT_TRUE(
          buffer->lockBuf(testCaseName_, LiteralConstant::kHybridBufferUsage));

      int bufferFd = buffer->getFD();
      auto ptr = buffer->getBufVA(0);

      // store to a pool for management
      LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);
      meta0FdPool.push_back(bufferFd);
      metaStat0Info.pool.dmaFdPool.push_back(bufferFd);
      metaStat0Info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
      meta0MappedBufPool.push_back(std::move(buffer));
    }

    streamInfos.push_back(metaStat0Info);

    // ext meta stats0
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_EXTMETA_STATS_0);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr) << "query meta stats 0 node format error";
      TimerStop();
      return;
    }

    extmeta0BufferSize = metaFormat->buffersize;
    extmetaStat0Info.nodeId = NODE_ID_EXTMETA_STATS_0;
    bufferName = std::to_string(extmetaStat0Info.nodeId);
    for (i = 0; i < extmetaStat0Info.pool.bufNum; i++) {
      mcam::IImageBufferAllocator::ImgParam imgParam(
          eImgFmt_BLOB, NSCam::MSize(extmeta0BufferSize, 1),
          LiteralConstant::kHybridBufferUsage);

      auto buffer = mcam::IImageBufferAllocator::alloc(
          testCaseName_, bufferName.c_str(), imgParam, true /*enableLog*/);

      if (!buffer) {
        EXPECT_TRUE(buffer) << "alloc buffer failed";
        TimerStop();
        return;
      }

      EXPECT_TRUE(
          buffer->lockBuf(testCaseName_, LiteralConstant::kHybridBufferUsage));

      int bufferFd = buffer->getFD();
      auto ptr = buffer->getBufVA(0);

      // store to a pool for management
      LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);
      extmeta0FdPool.push_back(bufferFd);
      extmetaStat0Info.pool.dmaFdPool.push_back(bufferFd);
      extmetaStat0Info.pool.mappedBufPool.push_back(
          reinterpret_cast<void*>(ptr));
      extmeta0MappedBufPool.push_back(std::move(buffer));
    }

    streamInfos.push_back(extmetaStat0Info);
    // ext meta stats1
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_EXTMETA_STATS_1);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr) << "query meta stats 0 node format error";
      TimerStop();
      return;
    }

    extmeta1BufferSize = metaFormat->buffersize;
    extmetaStat1Info.nodeId = NODE_ID_EXTMETA_STATS_1;
    bufferName = std::to_string(extmetaStat1Info.nodeId);
    for (i = 0; i < extmetaStat1Info.pool.bufNum; i++) {
      mcam::IImageBufferAllocator::ImgParam imgParam(
          eImgFmt_BLOB, NSCam::MSize(extmeta1BufferSize, 1),
          LiteralConstant::kHybridBufferUsage);

      auto buffer = mcam::IImageBufferAllocator::alloc(
          testCaseName_, bufferName.c_str(), imgParam, true /*enableLog*/);

      if (!buffer) {
        EXPECT_TRUE(buffer) << "alloc buffer failed";
        TimerStop();
        return;
      }

      EXPECT_TRUE(
          buffer->lockBuf(testCaseName_, LiteralConstant::kHybridBufferUsage));

      int bufferFd = buffer->getFD();
      auto ptr = buffer->getBufVA(0);

      // store to a pool for management
      LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);
      extmeta1FdPool.push_back(bufferFd);
      extmetaStat1Info.pool.dmaFdPool.push_back(bufferFd);
      extmetaStat1Info.pool.mappedBufPool.push_back(
          reinterpret_cast<void*>(ptr));
      extmeta1MappedBufPool.push_back(std::move(buffer));
    }

    streamInfos.push_back(extmetaStat1Info);
    // ext meta stats2
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_EXTMETA_STATS_2);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr) << "query meta stats 0 node format error";
      TimerStop();
      return;
    }

    extmeta2BufferSize = metaFormat->buffersize;
    extmetaStat2Info.nodeId = NODE_ID_EXTMETA_STATS_2;
    bufferName = std::to_string(extmetaStat0Info.nodeId);
    for (i = 0; i < extmetaStat2Info.pool.bufNum; i++) {
      mcam::IImageBufferAllocator::ImgParam imgParam(
          eImgFmt_BLOB, NSCam::MSize(extmeta2BufferSize, 1),
          LiteralConstant::kHybridBufferUsage);

      auto buffer = mcam::IImageBufferAllocator::alloc(
          testCaseName_, bufferName.c_str(), imgParam, true /*enableLog*/);

      if (!buffer) {
        EXPECT_TRUE(buffer) << "alloc buffer failed";
        TimerStop();
        return;
      }

      EXPECT_TRUE(
          buffer->lockBuf(testCaseName_, LiteralConstant::kHybridBufferUsage));

      int bufferFd = buffer->getFD();
      auto ptr = buffer->getBufVA(0);

      // store to a pool for management
      LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);
      extmeta2FdPool.push_back(bufferFd);
      extmetaStat2Info.pool.dmaFdPool.push_back(bufferFd);
      extmetaStat2Info.pool.mappedBufPool.push_back(
          reinterpret_cast<void*>(ptr));
      extmeta2MappedBufPool.push_back(std::move(buffer));
    }

    streamInfos.push_back(extmetaStat2Info);
    // acquire request
    license = pipeMgr->acquire();
    if (license == nullptr) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "acquire request license error";
      TimerStop();
      return;
    }

    configCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    configPipelineDeploy = configCamsysDeploy->getPipeline();

    configPipelineDeploy->setSensor(sensorInfo);
    configPipelineDeploy->setStream(streamInfos);
    configPipelineDeploy->setEngine(engineType);
    configCamsysDeploy->dump();
    IPipeMgr::PipelineDeployStatus configureStatus =
        pipeMgr->configure(configCamsysDeploy, license);
    status = std::get<2>(configureStatus.begin()->second);
    if (status != (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment configure";
      TimerStop();
      return;
    }

    requestfd_pool.requestFD_index = 0;
    int request_index = requestfd_pool.requestFD_index;

    // check current camsys deployment
    camsysDeploy = pipeMgr->getCurrentDeployment();
    camsysDeploy->dump();

    std::shared_ptr<ISensorPipeProvider> sensorPipeMgr =
        pipeMgr->getSensorPipeProvider();

    // create sensor pipe
    sensorPipe = sensorPipeMgr->createSensorPipe(sensorInfo.id);
    if (sensorPipe == NULL) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "create sensor pipe fail:" << sensorInfo.id;
      TimerStop();
      return;
    }

    int round = 0;
    SensorPipeJob* job = new SensorPipeJob(round);

    /* Enqueue buffers */
    // enqueue
    ASSERT_GT(imgoFdPool.size(), 0) << "imgo buffer fd pool is empty";
    ASSERT_GT(svimgo1FdPool.size(), 0) << "svimgo1 buffer fd pool is empty";
    ASSERT_GT(svimgo2FdPool.size(), 0) << "svimgo2 buffer fd pool is empty";
    ASSERT_GT(metaCfgFdPool.size(), 0) << "metaCfg buffer fd pool is empty";
    ASSERT_GT(meta0FdPool.size(), 0) << "meta0 buffer fd pool is empty";
    ASSERT_GT(extmeta0FdPool.size(), 0) << "extmeta0 buffer fd pool is empty";
    ASSERT_GT(extmeta1FdPool.size(), 0) << "extmeta1 buffer fd pool is empty";
    ASSERT_GT(extmeta2FdPool.size(), 0) << "extmeta2 buffer fd pool is empty";
    struct DataInfo imgoData = {
        .id = NODE_ID_MAIN_STREAM,
        .fd = imgoFdPool.at(round),
    };
    struct DataInfo yuvo1Data = {
        .id = NODE_ID_YUVO_1,
        .fd = yuvo1FdPool.at(round),
    };
    struct DataInfo svimgo1Data = {
        .id = NODE_ID_SVIMGO_1,
        .fd = svimgo1FdPool.at(round),
    };
    struct DataInfo svimgo2Data = {
        .id = NODE_ID_SVIMGO_2,
        .fd = svimgo2FdPool.at(round),
    };
    struct DataInfo metaCfgData = {
        .id = NODE_ID_META_STATS_CFG,
        .fd = metaCfgFdPool.at(round),
    };
    struct DataInfo meta0Data = {
        .id = NODE_ID_META_STATS_0,
        .fd = meta0FdPool.at(round),
    };
    struct DataInfo extmeta0Data = {
        .id = NODE_ID_EXTMETA_STATS_0,
        .fd = extmeta0FdPool.at(round),
    };
    struct DataInfo extmeta1Data = {
        .id = NODE_ID_EXTMETA_STATS_1,
        .fd = extmeta1FdPool.at(round),
    };
    struct DataInfo extmeta2Data = {
        .id = NODE_ID_EXTMETA_STATS_2,
        .fd = extmeta2FdPool.at(round),
    };
    // 3exp stagger test pattern
    job->node_data.push_back(imgoData);
    job->node_data.push_back(svimgo1Data);
    job->node_data.push_back(svimgo2Data);

    job->node_data.push_back(yuvo1Data);

    job->node_data.push_back(metaCfgData);
    job->node_data.push_back(meta0Data);
    job->node_data.push_back(extmeta0Data);
    job->node_data.push_back(extmeta1Data);
    job->node_data.push_back(extmeta2Data);
    /* Stream on */
    // start
    sensorPipe->start();

    sensorPipe->enque(*job, std::move(license));

    for (i = 1; i < m_num_buffers; i++) {
      /* Dequeue buffers */
      // dequeue
      status = sensorPipe->deque(*job);
      if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
        EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "deque fail";
        TimerStop();
        return;
      }

      /* SOF event waiting */
      // listen to event
      SofEvent event;
      int64_t msg = 0;
      status = sensorPipe->waitSof(msg, event);
      if (status != true) {
        EXPECT_EQ(status, true) << "listen to event fail";
        TimerStop();
        return;
      }

      // acquire request
      license = pipeMgr->acquire();

      round++;
      job = new SensorPipeJob(round);

      struct DataInfo imgoData = {
          .id = NODE_ID_MAIN_STREAM,
          .fd = imgoFdPool.at(round),
      };
      struct DataInfo yuvo1Data = {
          .id = NODE_ID_YUVO_1,
          .fd = yuvo1FdPool.at(round),
      };
      struct DataInfo svimgo1Data = {
          .id = NODE_ID_SVIMGO_1,
          .fd = svimgo1FdPool.at(round),
      };
      struct DataInfo svimgo2Data = {
          .id = NODE_ID_SVIMGO_2,
          .fd = svimgo2FdPool.at(round),
      };
      struct DataInfo metaCfgData = {
          .id = NODE_ID_META_STATS_CFG,
          .fd = metaCfgFdPool.at(round),
      };
      struct DataInfo meta0Data = {
          .id = NODE_ID_META_STATS_0,
          .fd = meta0FdPool.at(round),
      };
      struct DataInfo extmeta0Data = {
          .id = NODE_ID_EXTMETA_STATS_0,
          .fd = extmeta0FdPool.at(round),
      };
      struct DataInfo extmeta1Data = {
          .id = NODE_ID_EXTMETA_STATS_1,
          .fd = extmeta1FdPool.at(round),
      };
      struct DataInfo extmeta2Data = {
          .id = NODE_ID_EXTMETA_STATS_2,
          .fd = extmeta2FdPool.at(round),
      };
      // 3exp stagger test pattern
      job->node_data.push_back(imgoData);
      job->node_data.push_back(svimgo1Data);
      job->node_data.push_back(svimgo2Data);
      job->node_data.push_back(yuvo1Data);
      job->node_data.push_back(metaCfgData);
      job->node_data.push_back(meta0Data);
      job->node_data.push_back(extmeta0Data);
      job->node_data.push_back(extmeta1Data);
      job->node_data.push_back(extmeta2Data);
      sensorPipe->enque(*job, std::move(license));
    }

    /* Dequeue buffers */
    // dequeue
    status = sensorPipe->deque(*job);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "deque fail";
      TimerStop();
      return;
    }

    /* Stream off */
    // stop
    sensorPipe->stop();
    sensorPipeMgr->destroySensorPipe(sensorInfo.id);

    /* ION buffer post process */
    // free ION buffer
    for (auto& buf : imgoMappedBufPool) {
      if (buf) {
        LOGD("Free imgo va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    for (auto& buf : yuvo1MappedBufPool) {
      if (buf) {
        LOGD("Free yuvo1 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    for (auto& buf : svimgo1MappedBufPool) {
      if (buf) {
        LOGD("Free svimgo1 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    for (auto& buf : svimgo2MappedBufPool) {
      if (buf) {
        LOGD("Free svimgo2 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // meta stats cfg
    for (auto& buf : metaCfgMappedBufPool) {
      if (buf) {
        LOGD("Free meta cfg va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // meta stats0
    for (auto& buf : meta0MappedBufPool) {
      if (buf) {
        LOGD("Free meta0 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // extmeta stats0
    for (auto& buf : extmeta0MappedBufPool) {
      if (buf) {
        LOGD("Free extmeta0 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // extmeta stats1
    for (auto& buf : extmeta1MappedBufPool) {
      if (buf) {
        LOGD("Free extmeta1 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // extmeta stats2
    for (auto& buf : extmeta2MappedBufPool) {
      if (buf) {
        LOGD("Free extmeta2 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // case end
    TimerStop();
  });
  main.detach();
  SetTimerTimeout(15000);
  pipeMgr->cleanInstance();
}

TEST_F(PipeMgrTest, SingleStreamStagger1) {
  TimerStart();
  m_num_buffers = 4;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;

  std::thread main([=]() {
    int32_t status = (int32_t)isp7::EPipeMgr::NO_ERROR;
    int media_index;
    uint32_t sensorAmount = 1;
    int i;
    int sensorWidth;
    int sensorHeight;
    int outputWidth;
    int outputHeight;

    std::vector<int> imgoFdPool;
    std::vector<int> yuvo1FdPool;
    std::vector<int> metaCfgFdPool;
    std::vector<int> meta0FdPool;
    std::vector<int> meta1FdPool;
    std::vector<int> meta2FdPool;

    std::unique_ptr<IRequestLicense> license;
    std::shared_ptr<ICamsysDeployment> camsysDeploy;
    std::shared_ptr<ICamsysDeployment> resultCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> pipelineDeploy;
    std::shared_ptr<ICamsysDeployment> configCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> configPipelineDeploy;
    std::shared_ptr<ISensorPipe> sensorPipe;

    SensorInfo sensorInfo;
    std::vector<StreamInfo> streamInfos;
    StreamInfo imgoInfo;
    StreamInfo yuvo1Info;
    StreamInfo metaStatCfgInfo;
    StreamInfo metaStat0Info;
    StreamInfo metaStat1Info;
    StreamInfo metaStat2Info;

    EngineType engineType;

    GetSensorSize(sensorWidth, sensorHeight);
    GetImgOutputSize(outputWidth, outputHeight);

    // config pipeline by the order:
    // 1. sensor
    // 2. dma output
    // 3. engine type constraint
    // 4. raw resource usage limit
    // 5. bin split on/off
    // 6. frz on/off
    std::shared_ptr<ICamsysDeploymentBuilder> camsysDeployBuilder =
        IPipeMgr::getInstance()->getDeploymentBuilder();

    camsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    sensorInfo.id = MAIN_CAM;
    sensorInfo.size.w = sensorWidth;
    sensorInfo.size.h = sensorHeight;
    sensorInfo.sensorMode = NORMAL;

    // sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_CUSTOM2;
    sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_CUSTOM4;  // IMX766
    sensorInfo.fps = 30;

    imgoInfo = {
        .nodeId = NODE_ID_MAIN_STREAM,
        .size.w = outputWidth,
        .size.h = outputHeight,
        .imageFormat = eImgFmt_BAYER10_BGGR,
        .rawFormat = PURE_RAW,
        .pool.bufNum = m_num_buffers,
    };
    streamInfos.push_back(imgoInfo);

    yuvo1Info = {
        .nodeId = NODE_ID_YUVO_1,
        .size.w = outputWidth,
        .size.h = outputHeight,
        .imageFormat = eImgFmt_MTK_YUV_P010,
        .pool.bufNum = m_num_buffers,
    };
    streamInfos.push_back(yuvo1Info);

    engineType = RAW;

    // TODO(sensor): add prepare sensor API
    // TODO(camsys): add prepare stream API

    pipelineDeploy = camsysDeploy->getPipeline(sensorInfo.id);
    pipelineDeploy->setSensor(sensorInfo);
    pipelineDeploy->setStream(streamInfos);
    pipelineDeploy->setEngine(engineType);

    resultCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    IPipeMgr::PipelineDeployStatus buildStatus =
        pipeMgr->tryBuild(camsysDeploy, resultCamsysDeploy);
    status = std::get<2>(buildStatus.begin()->second);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment build error";
      TimerStop();
      return;
    }

    streamInfos.clear();

    // check IMGO sizeimage and allocate dma buffer
    std::shared_ptr<IPipelineDeployment> pipe =
        resultCamsysDeploy->getPipeline(0);
    uint32_t imgo_buffer_size;
    uint32_t yuvo1_buffer_size;
    std::vector<StreamInfo> resultInfos = pipe->getStreamInfo();

    std::vector<std::shared_ptr<mcam::IImageBuffer>> imgoMappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> yuvo1MappedBufPool;

    for (StreamInfo& info : resultInfos) {
      const auto bufferName = std::to_string(info.nodeId);
      switch (info.nodeId) {
        case NODE_ID_MAIN_STREAM: {  // allocate imgo buffer
          imgo_buffer_size = info.sizeImage * 2;
          LOGD("sizeImage:%d, imgo_buffer_size:%d", info.sizeImage,
               imgo_buffer_size);
          for (i = 0; i < info.pool.bufNum; i++) {
            mcam::IImageBufferAllocator::ImgParam imgParam(
                eImgFmt_BLOB, NSCam::MSize(imgo_buffer_size, 1),
                LiteralConstant::kHybridBufferUsage);

            auto buffer = mcam::IImageBufferAllocator::alloc(
                testCaseName_, bufferName.c_str(), imgParam,
                true /*enableLog*/);

            if (!buffer) {
              EXPECT_TRUE(buffer) << "alloc buffer failed";
              TimerStop();
              return;
            }

            EXPECT_TRUE(buffer->lockBuf(testCaseName_,
                                        LiteralConstant::kHybridBufferUsage));

            int bufferFd = buffer->getFD();
            auto ptr = buffer->getBufVA(0);

            // store to a pool for management
            LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);
            imgoFdPool.push_back(bufferFd);
            info.pool.dmaFdPool.push_back(bufferFd);
            info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
            imgoMappedBufPool.push_back(std::move(buffer));
          }
          // put imgo info in streamInfos
          streamInfos.push_back(info);
          break;
        }
        case NODE_ID_YUVO_1: {
          // allocate imgo buffer
          yuvo1_buffer_size = info.sizeImage * 2;
          LOGD("sizeImage:%d, yuvo1_buffer_size:%d", info.sizeImage,
               yuvo1_buffer_size);
          for (i = 0; i < info.pool.bufNum; i++) {
            mcam::IImageBufferAllocator::ImgParam imgParam(
                eImgFmt_BLOB, NSCam::MSize(yuvo1_buffer_size, 1),
                LiteralConstant::kHybridBufferUsage);

            auto buffer = mcam::IImageBufferAllocator::alloc(
                testCaseName_, bufferName.c_str(), imgParam,
                true /*enableLog*/);

            if (!buffer) {
              EXPECT_TRUE(buffer) << "alloc buffer failed";
              TimerStop();
              return;
            }

            EXPECT_TRUE(buffer->lockBuf(testCaseName_,
                                        LiteralConstant::kHybridBufferUsage));

            int bufferFd = buffer->getFD();
            auto ptr = buffer->getBufVA(0);

            // store to a pool for management
            LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);
            yuvo1FdPool.push_back(bufferFd);
            info.pool.dmaFdPool.push_back(bufferFd);
            info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
            yuvo1MappedBufPool.push_back(std::move(buffer));
          }
          // put imgo info in streamInfos
          streamInfos.push_back(info);
          break;
        }
        default:
          break;
      }
    }

    // 2. query for buffer size
    // TODO(meta): add prepare meta buffer API with different meta config set
    std::shared_ptr<IPipeCapability> pipeCap =
        IPipeMgr::getInstance()->getCapabilityConsultant();
    std::shared_ptr<MetaFormat> metaFormat;
    uint32_t metaCfgBufferSize;
    uint32_t meta0BufferSize;
    uint32_t meta1BufferSize;
    uint32_t meta2BufferSize;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> metaCfgMappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> meta0MappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> meta1MappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> meta2MappedBufPool;
    std::string bufferName;

    // meta stats cfg
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_META_STATS_CFG);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr)
          << "query meta stats cfg node format error";
      TimerStop();
      return;
    }

    metaCfgBufferSize = metaFormat->buffersize;
    metaStatCfgInfo.nodeId = NODE_ID_META_STATS_CFG;
    bufferName = std::to_string(metaStatCfgInfo.nodeId);
    for (i = 0; i < metaStatCfgInfo.pool.bufNum; i++) {
      mcam::IImageBufferAllocator::ImgParam imgParam(
          eImgFmt_BLOB, NSCam::MSize(metaCfgBufferSize, 1),
          LiteralConstant::kHybridBufferUsage);

      auto buffer = mcam::IImageBufferAllocator::alloc(
          testCaseName_, bufferName.c_str(), imgParam, true /*enableLog*/);

      if (!buffer) {
        EXPECT_TRUE(buffer) << "alloc buffer failed";
        TimerStop();
        return;
      }

      EXPECT_TRUE(
          buffer->lockBuf(testCaseName_, LiteralConstant::kHybridBufferUsage));

      int bufferFd = buffer->getFD();
      auto ptr = buffer->getBufVA(0);

      // store to a pool for management
      LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);
      metaCfgFdPool.push_back(bufferFd);
      metaStatCfgInfo.pool.dmaFdPool.push_back(bufferFd);
      metaStatCfgInfo.pool.mappedBufPool.push_back(
          reinterpret_cast<void*>(ptr));
      metaCfgMappedBufPool.push_back(std::move(buffer));
    }
    streamInfos.push_back(metaStatCfgInfo);

    // meta stats0
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_META_STATS_0);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr) << "query meta stats 0 node format error";
      TimerStop();
      return;
    }

    meta0BufferSize = metaFormat->buffersize;
    metaStat0Info.nodeId = NODE_ID_META_STATS_0;
    bufferName = std::to_string(metaStat0Info.nodeId);
    for (i = 0; i < metaStat0Info.pool.bufNum; i++) {
      mcam::IImageBufferAllocator::ImgParam imgParam(
          eImgFmt_BLOB, NSCam::MSize(meta0BufferSize, 1),
          LiteralConstant::kHybridBufferUsage);

      auto buffer = mcam::IImageBufferAllocator::alloc(
          testCaseName_, bufferName.c_str(), imgParam, true /*enableLog*/);

      if (!buffer) {
        EXPECT_TRUE(buffer) << "alloc buffer failed";
        TimerStop();
        return;
      }

      EXPECT_TRUE(
          buffer->lockBuf(testCaseName_, LiteralConstant::kHybridBufferUsage));

      int bufferFd = buffer->getFD();
      auto ptr = buffer->getBufVA(0);

      // store to a pool for management
      LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);
      meta0FdPool.push_back(bufferFd);
      metaStat0Info.pool.dmaFdPool.push_back(bufferFd);
      metaStat0Info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
      meta0MappedBufPool.push_back(std::move(buffer));
    }
    streamInfos.push_back(metaStat0Info);

    // meta stats1
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_META_STATS_1);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr) << "query meta stats 1 node format error";
      TimerStop();
      return;
    }

    meta1BufferSize = metaFormat->buffersize;
    metaStat1Info.nodeId = NODE_ID_META_STATS_1;
    bufferName = std::to_string(metaStat1Info.nodeId);
    for (i = 0; i < metaStat1Info.pool.bufNum; i++) {
      mcam::IImageBufferAllocator::ImgParam imgParam(
          eImgFmt_BLOB, NSCam::MSize(meta1BufferSize, 1),
          LiteralConstant::kHybridBufferUsage);

      auto buffer = mcam::IImageBufferAllocator::alloc(
          testCaseName_, bufferName.c_str(), imgParam, true /*enableLog*/);

      if (!buffer) {
        EXPECT_TRUE(buffer) << "alloc buffer failed";
        TimerStop();
        return;
      }

      EXPECT_TRUE(
          buffer->lockBuf(testCaseName_, LiteralConstant::kHybridBufferUsage));

      int bufferFd = buffer->getFD();
      auto ptr = buffer->getBufVA(0);

      // store to a pool for management
      LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);

      meta1FdPool.push_back(bufferFd);
      metaStat1Info.pool.dmaFdPool.push_back(bufferFd);
      metaStat1Info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
      meta1MappedBufPool.push_back(std::move(buffer));
    }
    streamInfos.push_back(metaStat1Info);

    // meta stats2
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_META_STATS_2);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr) << "query meta stats 2 node format error";
      TimerStop();
      return;
    }

    meta2BufferSize = metaFormat->buffersize;
    metaStat2Info.nodeId = NODE_ID_META_STATS_2;
    bufferName = std::to_string(metaStat2Info.nodeId);
    for (i = 0; i < metaStat2Info.pool.bufNum; i++) {
      mcam::IImageBufferAllocator::ImgParam imgParam(
          eImgFmt_BLOB, NSCam::MSize(meta2BufferSize, 1),
          LiteralConstant::kHybridBufferUsage);

      auto buffer = mcam::IImageBufferAllocator::alloc(
          testCaseName_, bufferName.c_str(), imgParam, true /*enableLog*/);

      if (!buffer) {
        EXPECT_TRUE(buffer) << "alloc buffer failed";
        TimerStop();
        return;
      }

      EXPECT_TRUE(
          buffer->lockBuf(testCaseName_, LiteralConstant::kHybridBufferUsage));

      int bufferFd = buffer->getFD();
      auto ptr = buffer->getBufVA(0);

      // store to a pool for management
      LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);
      meta2FdPool.push_back(bufferFd);
      metaStat2Info.pool.dmaFdPool.push_back(bufferFd);
      metaStat2Info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
      meta2MappedBufPool.push_back(std::move(buffer));
    }
    streamInfos.push_back(metaStat2Info);

    configCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    configPipelineDeploy = configCamsysDeploy->getPipeline(sensorInfo.id);

    configPipelineDeploy->setSensor(sensorInfo);
    configPipelineDeploy->setStream(streamInfos);
    configPipelineDeploy->setEngine(engineType);

    // acquire request
    license = pipeMgr->acquire();
    if (license == nullptr) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "acquire request license error";
      TimerStop();
      return;
    }

    IPipeMgr::PipelineDeployStatus configureStatus =
        pipeMgr->configure(configCamsysDeploy, license);
    status = std::get<2>(configureStatus.begin()->second);
    if (status != (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment configure";
      TimerStop();
      return;
    }

    requestfd_pool.requestFD_index = 0;
    int request_index = requestfd_pool.requestFD_index;

    // check current camsys deployment
    camsysDeploy = pipeMgr->getCurrentDeployment();
    camsysDeploy->dump();

    std::shared_ptr<ISensorPipeProvider> sensorPipeMgr =
        pipeMgr->getSensorPipeProvider();

    // create sensor pipe
    sensorPipe = sensorPipeMgr->createSensorPipe(sensorInfo.id);
    if (sensorPipe == NULL) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "create sensor pipe fail:" << sensorInfo.id;
      TimerStop();
      return;
    }

    int round = 0;
    SensorPipeJob* job = new SensorPipeJob(round);

    // set sensor ctrl
    int controlStep = 0;
    int gainControlBase = 64;
    int gainControlStepValue = 96 / 10;
    int exposureControlBase = 20000;
    int exposureControlStepValue = 6550 / 10;

    int shutter = exposureControlBase + exposureControlStepValue * controlStep;
    int gain = gainControlBase + gainControlStepValue * controlStep;
    for (int i = 0; i < m_max_exp_num; i++) {
      job->front_end_data.sensor_setting.exposure.table[i].exposure_line =
          shutter;
      job->front_end_data.sensor_setting.exposure.table[i].afe_gain = gain;
    }
    /* Enqueue buffers */
    // enqueue
    ASSERT_GT(imgoFdPool.size(), 0) << "imgo buffer fd pool is empty";
    ASSERT_GT(metaCfgFdPool.size(), 0) << "metaCfg buffer fd pool is empty";
    ASSERT_GT(meta0FdPool.size(), 0) << "meta0 buffer fd pool is empty";
    ASSERT_GT(meta1FdPool.size(), 0) << "meta1 buffer fd pool is empty";
    ASSERT_GT(meta2FdPool.size(), 0) << "meta2 buffer fd pool is empty";

    struct DataInfo imgoData = {
        .id = NODE_ID_MAIN_STREAM,
        .fd = imgoFdPool.at(round),
    };
    struct DataInfo yuvo1Data = {
        .id = NODE_ID_YUVO_1,
        .fd = yuvo1FdPool.at(round),
    };
    struct DataInfo metaCfgData = {
        .id = NODE_ID_META_STATS_CFG,
        .fd = metaCfgFdPool.at(round),
    };
    struct DataInfo meta0Data = {
        .id = NODE_ID_META_STATS_0,
        .fd = meta0FdPool.at(round),
    };
    struct DataInfo meta1Data = {
        .id = NODE_ID_META_STATS_1,
        .fd = meta1FdPool.at(round),
    };
    struct DataInfo meta2Data = {
        .id = NODE_ID_META_STATS_2,
        .fd = meta2FdPool.at(round),
    };

    // 3exp stagger test pattern
    job->node_data.push_back(imgoData);
    job->node_data.push_back(imgoData);
    job->node_data.push_back(imgoData);

    job->node_data.push_back(yuvo1Data);

    job->node_data.push_back(metaCfgData);
    job->node_data.push_back(meta0Data);
    job->node_data.push_back(meta1Data);
    job->node_data.push_back(meta2Data);

    /* Stream on */
    // start
    sensorPipe->start();
    sensorPipe->enque(*job, std::move(license));

    for (i = 1; i < m_num_buffers; i++) {
      /* Dequeue buffers */
      // dequeue
      status = sensorPipe->deque(*job);
      if (status == -EAGAIN) {
        status = sensorPipe->deque(*job);
      }
      if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
        EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "deque fail";
        TimerStop();
        return;
      }

      /* SOF event waiting */
      // listen to event
      SofEvent event;
      int64_t msg = 0;
      status = sensorPipe->waitSof(msg, event);
      if (status != true) {
        EXPECT_EQ(status, true) << "listen to event fail";
        TimerStop();
        return;
      }

      // acquire request
      license = pipeMgr->acquire();

      round++;
      job = new SensorPipeJob(round);

      controlStep++;

      shutter = exposureControlBase + exposureControlStepValue * controlStep;
      gain = gainControlBase + gainControlStepValue * controlStep;
      for (int i = 0; i < m_max_exp_num; i++) {
        job->front_end_data.sensor_setting.exposure.table[i].exposure_line =
            shutter;
        job->front_end_data.sensor_setting.exposure.table[i].afe_gain = gain;
      }
      struct DataInfo imgoData = {
          .id = NODE_ID_MAIN_STREAM,
          .fd = imgoFdPool.at(round),
      };
      struct DataInfo yuvo1Data = {
          .id = NODE_ID_YUVO_1,
          .fd = yuvo1FdPool.at(round),
      };
      struct DataInfo metaCfgData = {
          .id = NODE_ID_META_STATS_CFG,
          .fd = metaCfgFdPool.at(round),
      };
      struct DataInfo meta0Data = {
          .id = NODE_ID_META_STATS_0,
          .fd = meta0FdPool.at(round),
      };
      struct DataInfo meta1Data = {
          .id = NODE_ID_META_STATS_1,
          .fd = meta1FdPool.at(round),
      };
      struct DataInfo meta2Data = {
          .id = NODE_ID_META_STATS_2,
          .fd = meta2FdPool.at(round),
      };

      job->node_data.push_back(imgoData);
      job->node_data.push_back(imgoData);
      job->node_data.push_back(imgoData);
      job->node_data.push_back(yuvo1Data);
      job->node_data.push_back(metaCfgData);
      job->node_data.push_back(meta0Data);
      job->node_data.push_back(meta1Data);
      job->node_data.push_back(meta2Data);

      sensorPipe->enque(*job, std::move(license));
    }

    /* Dequeue buffers */
    // dequeue
    status = sensorPipe->deque(*job);
    if (status == -EAGAIN) {
      status = sensorPipe->deque(*job);
    }
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "deque fail";
      TimerStop();
      return;
    }

    /* Stream off */
    // stop
    sensorPipe->stop();
    sensorPipeMgr->destroySensorPipe(sensorInfo.id);

    /* ION buffer post process */
    // free ION buffer
    for (auto& buf : imgoMappedBufPool) {
      if (buf) {
        LOGD("Free imgo va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    for (auto& buf : yuvo1MappedBufPool) {
      if (buf) {
        LOGD("Free yuvo1 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // meta stats cfg
    for (auto& buf : metaCfgMappedBufPool) {
      if (buf) {
        LOGD("Free meta cfg va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // meta stats0
    for (auto& buf : meta0MappedBufPool) {
      if (buf) {
        LOGD("Free meta0 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // meta stats1
    for (auto& buf : meta1MappedBufPool) {
      if (buf) {
        LOGD("Free meta1 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // meta stats2
    for (auto& buf : meta2MappedBufPool) {
      if (buf) {
        LOGD("Free meta2 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }

    // case end
    TimerStop();
  });
  main.detach();
  SetTimerTimeout(8000);
  pipeMgr->cleanInstance();
}

TEST_F(PipeMgrTest, StaggerM2MWithWithSensor1) {
  m_num_buffers = 4;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;
  AutoTimer::threadCounter = 1;

  std::thread main([=]() {
    AutoTimer timer(this);
    PipeMgrOperatorHelper pmoh(m_pipemgr, this);

    std::vector<struct pipelineDeplyment> camDp1;
    std::vector<SensorId> sensorPipeIds;

    std::unique_ptr<IRequestLicense> license;

    bool operationResult;
    int32_t status;
    StreamInfo imgoInfo;
    int64_t msg = 0;

    /* set pipelines for tryBuild */
    int numPipeline = 1;
    camDp1 = std::vector<struct pipelineDeplyment>(numPipeline);

    // set sensor for each pipeline ()
    camDp1[0].sensorId = SensorId::MAIN_CAM;
    sensorPipeIds = {MAIN_CAM};
    camDp1[0].engineType = RAW;
    camDp1[0].m2mType = notM2m;
    camDp1[0].byPassTryBuildNodes = {
      NODE_ID_META_STATS_CFG,
      NODE_ID_META_STATS_0,
      NODE_ID_META_STATS_1,
      NODE_ID_META_STATS_2
    };

    // set sensorInfo and streamInfos for each pipeline
    for (int i = 0; i < camDp1.size(); i++) {
      setSensorInfo(camDp1[i].sensorInfo, camDp1[i].sensorId, NORMAL,
                    SENSOR_SCENARIO_ID_NORMAL_PREVIEW, 30, this, true);
      dumpSensorInfo(camDp1[i].sensorInfo);

      setStreamInfo(imgoInfo, NODE_ID_MAIN_STREAM, camDp1[i].sensorInfo.size.w,
                    camDp1[i].sensorInfo.size.h, eImgFmt_BAYER10_BGGR, PURE_RAW,
                    m_num_buffers);
      camDp1[i].streamInfos.push_back(imgoInfo);

      setStreamInfo(imgoInfo, NODE_ID_RAWI_2, camDp1[i].sensorInfo.size.w,
                    camDp1[i].sensorInfo.size.h, eImgFmt_BAYER10_BGGR, PURE_RAW,
                    m_num_buffers);
      camDp1[i].streamInfos.push_back(imgoInfo);
    }

    /* tryBuild */
    status = pmoh.tryBuild(camDp1);
    ASSERT_TRUE(compare(Comparator::GE, "camsys deployment build error", status,
                 (int32_t)isp7::EPipeMgr::NO_ERROR)) << "tryBuild fail.";

    /* allocate buffers and set pipeline info for configure */
    for (int i = 0; i < camDp1.size(); i++) {
      camDp1[i].imgoFdPools = std::vector<std::vector<int>>(
        camDp1[i].streamInfos.size() + camDp1[i].byPassTryBuildNodes.size(),
        std::vector<int>(0));
      camDp1[i].imgoMappedBufPools =
        std::vector<std::vector<std::shared_ptr<mcam::IImageBuffer>>>(
          camDp1[i].streamInfos.size() + camDp1[i].byPassTryBuildNodes.size(),
          std::vector<std::shared_ptr<mcam::IImageBuffer>>(0));
    }

    operationResult = pmoh.setConfigure(camDp1);
    ASSERT_TRUE(operationResult) << "setConfig fail.";

    /* configure */
    operationResult = pmoh.configure();
    ASSERT_TRUE(operationResult) << "configure fail.";

    /* dump current camsysDeployment */
    pmoh.dumpCurrentDeployment();

    /* create sensor pipes */
    std::vector<std::shared_ptr<ISensorPipe>>
      sensorPipes(sensorPipeIds.size(), nullptr);
    for (int i = 0; i < sensorPipeIds.size(); i++) {
      operationResult = pmoh.getSensorPipe(sensorPipeIds[i], sensorPipes[i]);
      ASSERT_TRUE(operationResult) << "get sensorPipe fail.";
    }

    /* Stream On */
    std::shared_ptr<SensorPipeJob> job;
    for (int i = 0; i < sensorPipeIds.size(); i++) {
      int round = 0;
      int controlStep = 0;
      sensorPipes[i]->start();

      for (int bufferIdx = 0; bufferIdx < m_num_buffers; ++bufferIdx) {
        job.reset(new SensorPipeJob(round));

        /* set per-frame sensor control */
        pmoh.useDefaultSensorCtrl(job, controlStep);

        /* set per-frame stream node */
        std::vector<struct DataInfo> dataInfos;
        // for each pipeline belong to a specific sensor
        for (int pd = 0; pd < camDp1.size(); pd++) {
          if (camDp1[pd].sensorId == sensorPipeIds[i]) {
            // for each stream belong to the pipeline
            for (int nodeIdx = 0; nodeIdx < camDp1[pd].imgoFdPools.size();
              nodeIdx++) {
              ASSERT_GT(camDp1[pd].imgoFdPools[nodeIdx].size(), 0)
                << "imgo buffer fd pool is empty";
              struct DataInfo imgoData = {
                  .id = camDp1[pd].streamInfos[nodeIdx].nodeId,
                  .fd = camDp1[pd].imgoFdPools[nodeIdx].at(round),
              };

              if (camDp1[pd].streamInfos[nodeIdx].nodeId
                  == NODE_ID_MAIN_STREAM ||
                  camDp1[pd].streamInfos[nodeIdx].nodeId
                  == NODE_ID_RAWI_2) {
                for (int c = 0; c < 2; c++) {
                  dataInfos.push_back(imgoData);
                }
              } else {
                dataInfos.push_back(imgoData);
              }
            }
          }
        }

        pmoh.setPerFrameNode(job, dataInfos);

        license = pipeMgr->acquire();
        sensorPipes[i]->enque(*job, std::move(license));

        status = sensorPipes[i]->deque(*job);
        if (status == -EAGAIN) {
          status = sensorPipes[i]->deque(*job);
        }
        // operationResult = pmoh.deque(sensorPipes[i], job);
        // ASSERT_TRUE(operationResult) << "deque fail.";

        operationResult = pmoh.waitSof(sensorPipes[i], msg);
        ASSERT_TRUE(operationResult) << "waitSof fail.";

        ++round;
        ++controlStep;
      }
    }

    /* streamOff */
    pmoh.streamOffSensorPipes(sensorPipes);
    pmoh.freeMappedBuffer(camDp1);
  });
  main.detach();
  SetTimerTimeout(8000);
}

TEST_F(PipeMgrTest, SingleStreamStagger1FusOnly) {
  TimerStart();
  m_num_buffers = 4;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;

  std::thread main([=]() {
    int32_t status = (int32_t)isp7::EPipeMgr::NO_ERROR;
    int media_index;
    uint32_t sensorAmount = 1;
    int i;
    int sensorWidth;
    int sensorHeight;
    int outputWidth;
    int outputHeight;

    std::vector<int> imgoFdPool;
    std::vector<int> yuvo1FdPool;
    std::vector<int> metaCfgFdPool;
    std::vector<int> meta0FdPool;
    std::vector<int> meta1FdPool;
    std::vector<int> meta2FdPool;

    std::unique_ptr<IRequestLicense> license;
    std::shared_ptr<ICamsysDeployment> camsysDeploy;
    std::shared_ptr<ICamsysDeployment> resultCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> pipelineDeploy;
    std::shared_ptr<ICamsysDeployment> configCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> configPipelineDeploy;
    std::shared_ptr<ISensorPipe> sensorPipe;

    SensorInfo sensorInfo;
    std::vector<StreamInfo> streamInfos;
    StreamInfo imgoInfo;
    StreamInfo yuvo1Info;
    StreamInfo metaStatCfgInfo;
    StreamInfo metaStat0Info;
    StreamInfo metaStat1Info;
    StreamInfo metaStat2Info;

    EngineType engineType;

    GetSensorSize(sensorWidth, sensorHeight);
    GetImgOutputSize(outputWidth, outputHeight);

    // config pipeline by the order:
    // 1. sensor
    // 2. dma output
    // 3. engine type constraint
    // 4. raw resource usage limit
    // 5. bin split on/off
    // 6. frz on/off
    std::shared_ptr<ICamsysDeploymentBuilder> camsysDeployBuilder =
        IPipeMgr::getInstance()->getDeploymentBuilder();

    camsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    sensorInfo.id = MAIN_CAM;
    sensorInfo.size.w = sensorWidth;
    sensorInfo.size.h = sensorHeight;
    sensorInfo.sensorMode = NORMAL;

    // sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_CUSTOM2;
    sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_CUSTOM4;  // IMX766
    sensorInfo.fps = 30;

    imgoInfo = {
        .nodeId = NODE_ID_MAIN_STREAM,
        .size.w = outputWidth,
        .size.h = outputHeight,
        .imageFormat = eImgFmt_BAYER10_BGGR,
        .rawFormat = PURE_RAW,
        .pool.bufNum = m_num_buffers,
    };
    streamInfos.push_back(imgoInfo);

    yuvo1Info = {
        .nodeId = NODE_ID_YUVO_1,
        .size.w = outputWidth,
        .size.h = outputHeight,
        .imageFormat = eImgFmt_MTK_YUV_P010,
        .pool.bufNum = m_num_buffers,
    };
    streamInfos.push_back(yuvo1Info);

    engineType = RAW;

    // TODO(sensor): add prepare sensor API
    // TODO(camsys): add prepare stream API

    pipelineDeploy = camsysDeploy->getPipeline(sensorInfo.id);
    pipelineDeploy->setSensor(sensorInfo);
    pipelineDeploy->setStream(streamInfos);
    pipelineDeploy->setEngine(engineType);

    resultCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    IPipeMgr::PipelineDeployStatus buildStatus =
        pipeMgr->tryBuild(camsysDeploy, resultCamsysDeploy);
    status = std::get<2>(buildStatus.begin()->second);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment build error";
      TimerStop();
      return;
    }

    streamInfos.clear();

    // check IMGO sizeimage and allocate dma buffer
    std::shared_ptr<IPipelineDeployment> pipe =
        resultCamsysDeploy->getPipeline(0);
    uint32_t imgo_buffer_size;
    uint32_t yuvo1_buffer_size;
    std::vector<StreamInfo> resultInfos = pipe->getStreamInfo();

    std::vector<std::shared_ptr<mcam::IImageBuffer>> imgoMappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> yuvo1MappedBufPool;

    for (StreamInfo& info : resultInfos) {
      const auto bufferName = std::to_string(info.nodeId);
      switch (info.nodeId) {
        case NODE_ID_MAIN_STREAM: {  // allocate imgo buffer
          imgo_buffer_size = info.sizeImage * 2;
          LOGD("sizeImage:%d, imgo_buffer_size:%d", info.sizeImage,
               imgo_buffer_size);
          for (i = 0; i < info.pool.bufNum; i++) {
            mcam::IImageBufferAllocator::ImgParam imgParam(
                eImgFmt_BLOB, NSCam::MSize(imgo_buffer_size, 1),
                LiteralConstant::kHybridBufferUsage);

            auto buffer = mcam::IImageBufferAllocator::alloc(
                testCaseName_, bufferName.c_str(), imgParam,
                true /*enableLog*/);

            if (!buffer) {
              EXPECT_TRUE(buffer) << "alloc buffer failed";
              TimerStop();
              return;
            }

            EXPECT_TRUE(buffer->lockBuf(testCaseName_,
                                        LiteralConstant::kHybridBufferUsage));

            int bufferFd = buffer->getFD();
            auto ptr = buffer->getBufVA(0);

            // store to a pool for management
            LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);
            imgoFdPool.push_back(bufferFd);
            info.pool.dmaFdPool.push_back(bufferFd);
            info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
            imgoMappedBufPool.push_back(std::move(buffer));
          }
          // put imgo info in streamInfos
          streamInfos.push_back(info);
          break;
        }
        case NODE_ID_YUVO_1: {
          // allocate imgo buffer
          yuvo1_buffer_size = info.sizeImage * 2;
          LOGD("sizeImage:%d, yuvo1_buffer_size:%d", info.sizeImage,
               yuvo1_buffer_size);
          for (i = 0; i < info.pool.bufNum; i++) {
            mcam::IImageBufferAllocator::ImgParam imgParam(
                eImgFmt_BLOB, NSCam::MSize(yuvo1_buffer_size, 1),
                LiteralConstant::kHybridBufferUsage);

            auto buffer = mcam::IImageBufferAllocator::alloc(
                testCaseName_, bufferName.c_str(), imgParam,
                true /*enableLog*/);

            if (!buffer) {
              EXPECT_TRUE(buffer) << "alloc buffer failed";
              TimerStop();
              return;
            }

            EXPECT_TRUE(buffer->lockBuf(testCaseName_,
                                        LiteralConstant::kHybridBufferUsage));

            int bufferFd = buffer->getFD();
            auto ptr = buffer->getBufVA(0);

            // store to a pool for management
            LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);
            yuvo1FdPool.push_back(bufferFd);
            info.pool.dmaFdPool.push_back(bufferFd);
            info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
            yuvo1MappedBufPool.push_back(std::move(buffer));
          }
          // put imgo info in streamInfos
          streamInfos.push_back(info);
          break;
        }
        default:
          break;
      }
    }

    // 2. query for buffer size
    // TODO(meta): add prepare meta buffer API with different meta config set
    std::shared_ptr<IPipeCapability> pipeCap =
        IPipeMgr::getInstance()->getCapabilityConsultant();
    std::shared_ptr<MetaFormat> metaFormat;
    uint32_t metaCfgBufferSize;
    uint32_t meta0BufferSize;
    uint32_t meta1BufferSize;
    uint32_t meta2BufferSize;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> metaCfgMappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> meta0MappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> meta1MappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> meta2MappedBufPool;
    std::string bufferName;

    // meta stats cfg
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_META_STATS_CFG);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr)
          << "query meta stats cfg node format error";
      TimerStop();
      return;
    }

    metaCfgBufferSize = metaFormat->buffersize;
    metaStatCfgInfo.nodeId = NODE_ID_META_STATS_CFG;
    bufferName = std::to_string(metaStatCfgInfo.nodeId);
    for (i = 0; i < metaStatCfgInfo.pool.bufNum; i++) {
      mcam::IImageBufferAllocator::ImgParam imgParam(
          eImgFmt_BLOB, NSCam::MSize(metaCfgBufferSize, 1),
          LiteralConstant::kHybridBufferUsage);

      auto buffer = mcam::IImageBufferAllocator::alloc(
          testCaseName_, bufferName.c_str(), imgParam, true /*enableLog*/);

      if (!buffer) {
        EXPECT_TRUE(buffer) << "alloc buffer failed";
        TimerStop();
        return;
      }

      EXPECT_TRUE(
          buffer->lockBuf(testCaseName_, LiteralConstant::kHybridBufferUsage));

      int bufferFd = buffer->getFD();
      auto ptr = buffer->getBufVA(0);

      // store to a pool for management
      LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);
      metaCfgFdPool.push_back(bufferFd);
      metaStatCfgInfo.pool.dmaFdPool.push_back(bufferFd);
      metaStatCfgInfo.pool.mappedBufPool.push_back(
          reinterpret_cast<void*>(ptr));
      metaCfgMappedBufPool.push_back(std::move(buffer));
    }
    streamInfos.push_back(metaStatCfgInfo);

    // meta stats0
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_META_STATS_0);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr) << "query meta stats 0 node format error";
      TimerStop();
      return;
    }

    meta0BufferSize = metaFormat->buffersize;
    metaStat0Info.nodeId = NODE_ID_META_STATS_0;
    bufferName = std::to_string(metaStat0Info.nodeId);
    for (i = 0; i < metaStat0Info.pool.bufNum; i++) {
      mcam::IImageBufferAllocator::ImgParam imgParam(
          eImgFmt_BLOB, NSCam::MSize(meta0BufferSize, 1),
          LiteralConstant::kHybridBufferUsage);

      auto buffer = mcam::IImageBufferAllocator::alloc(
          testCaseName_, bufferName.c_str(), imgParam, true /*enableLog*/);

      if (!buffer) {
        EXPECT_TRUE(buffer) << "alloc buffer failed";
        TimerStop();
        return;
      }

      EXPECT_TRUE(
          buffer->lockBuf(testCaseName_, LiteralConstant::kHybridBufferUsage));

      int bufferFd = buffer->getFD();
      auto ptr = buffer->getBufVA(0);

      // store to a pool for management
      LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);
      meta0FdPool.push_back(bufferFd);
      metaStat0Info.pool.dmaFdPool.push_back(bufferFd);
      metaStat0Info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
      meta0MappedBufPool.push_back(std::move(buffer));
    }
    streamInfos.push_back(metaStat0Info);

    // meta stats1
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_META_STATS_1);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr) << "query meta stats 1 node format error";
      TimerStop();
      return;
    }

    meta1BufferSize = metaFormat->buffersize;
    metaStat1Info.nodeId = NODE_ID_META_STATS_1;
    bufferName = std::to_string(metaStat1Info.nodeId);
    for (i = 0; i < metaStat1Info.pool.bufNum; i++) {
      mcam::IImageBufferAllocator::ImgParam imgParam(
          eImgFmt_BLOB, NSCam::MSize(meta1BufferSize, 1),
          LiteralConstant::kHybridBufferUsage);

      auto buffer = mcam::IImageBufferAllocator::alloc(
          testCaseName_, bufferName.c_str(), imgParam, true /*enableLog*/);

      if (!buffer) {
        EXPECT_TRUE(buffer) << "alloc buffer failed";
        TimerStop();
        return;
      }

      EXPECT_TRUE(
          buffer->lockBuf(testCaseName_, LiteralConstant::kHybridBufferUsage));

      int bufferFd = buffer->getFD();
      auto ptr = buffer->getBufVA(0);

      // store to a pool for management
      LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);

      meta1FdPool.push_back(bufferFd);
      metaStat1Info.pool.dmaFdPool.push_back(bufferFd);
      metaStat1Info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
      meta1MappedBufPool.push_back(std::move(buffer));
    }
    streamInfos.push_back(metaStat1Info);

    // meta stats2
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_META_STATS_2);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr) << "query meta stats 2 node format error";
      TimerStop();
      return;
    }

    meta2BufferSize = metaFormat->buffersize;
    metaStat2Info.nodeId = NODE_ID_META_STATS_2;
    bufferName = std::to_string(metaStat2Info.nodeId);
    for (i = 0; i < metaStat2Info.pool.bufNum; i++) {
      mcam::IImageBufferAllocator::ImgParam imgParam(
          eImgFmt_BLOB, NSCam::MSize(meta2BufferSize, 1),
          LiteralConstant::kHybridBufferUsage);

      auto buffer = mcam::IImageBufferAllocator::alloc(
          testCaseName_, bufferName.c_str(), imgParam, true /*enableLog*/);

      if (!buffer) {
        EXPECT_TRUE(buffer) << "alloc buffer failed";
        TimerStop();
        return;
      }

      EXPECT_TRUE(
          buffer->lockBuf(testCaseName_, LiteralConstant::kHybridBufferUsage));

      int bufferFd = buffer->getFD();
      auto ptr = buffer->getBufVA(0);

      // store to a pool for management
      LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);
      meta2FdPool.push_back(bufferFd);
      metaStat2Info.pool.dmaFdPool.push_back(bufferFd);
      metaStat2Info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
      meta2MappedBufPool.push_back(std::move(buffer));
    }
    streamInfos.push_back(metaStat2Info);

    configCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    configPipelineDeploy = configCamsysDeploy->getPipeline(sensorInfo.id);

    configPipelineDeploy->setSensor(sensorInfo);
    configPipelineDeploy->setStream(streamInfos);
    configPipelineDeploy->setEngine(engineType);

    // acquire request
    license = pipeMgr->acquire();
    if (license == nullptr) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "acquire request license error";
      TimerStop();
      return;
    }

    IPipeMgr::PipelineDeployStatus configureStatus =
        pipeMgr->configure(configCamsysDeploy, license);
    status = std::get<2>(configureStatus.begin()->second);
    if (status != (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment configure";
      TimerStop();
      return;
    }

    requestfd_pool.requestFD_index = 0;
    int request_index = requestfd_pool.requestFD_index;

    // check current camsys deployment
    camsysDeploy = pipeMgr->getCurrentDeployment();
    camsysDeploy->dump();

    std::shared_ptr<ISensorPipeProvider> sensorPipeMgr =
        pipeMgr->getSensorPipeProvider();

    // create sensor pipe
    sensorPipe = sensorPipeMgr->createSensorPipe(sensorInfo.id);
    if (sensorPipe == NULL) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "create sensor pipe fail:" << sensorInfo.id;
      TimerStop();
      return;
    }

    int round = 0;
    SensorPipeJob* job = new SensorPipeJob(round);

    // set sensor ctrl
    int controlStep = 0;
    int gainControlBase = 64;
    int gainControlStepValue = 96 / 10;
    int exposureControlBase = 20000;
    int exposureControlStepValue = 6550 / 10;

    int shutter = exposureControlBase + exposureControlStepValue * controlStep;
    int gain = gainControlBase + gainControlStepValue * controlStep;
    for (int i = 0; i < m_max_exp_num; i++) {
      job->front_end_data.sensor_setting.exposure.table[i].exposure_line =
          shutter;
      job->front_end_data.sensor_setting.exposure.table[i].afe_gain = gain;
    }
    /* Enqueue buffers */
    // enqueue
    ASSERT_GT(imgoFdPool.size(), 0) << "imgo buffer fd pool is empty";
    ASSERT_GT(metaCfgFdPool.size(), 0) << "metaCfg buffer fd pool is empty";
    ASSERT_GT(meta0FdPool.size(), 0) << "meta0 buffer fd pool is empty";
    ASSERT_GT(meta1FdPool.size(), 0) << "meta1 buffer fd pool is empty";
    ASSERT_GT(meta2FdPool.size(), 0) << "meta2 buffer fd pool is empty";

    struct DataInfo imgoData = {
        .id = NODE_ID_MAIN_STREAM,
        .fd = imgoFdPool.at(round),
    };
    struct DataInfo yuvo1Data = {
        .id = NODE_ID_YUVO_1,
        .fd = yuvo1FdPool.at(round),
    };
    struct DataInfo metaCfgData = {
        .id = NODE_ID_META_STATS_CFG,
        .fd = metaCfgFdPool.at(round),
    };
    struct DataInfo meta0Data = {
        .id = NODE_ID_META_STATS_0,
        .fd = meta0FdPool.at(round),
    };
    struct DataInfo meta1Data = {
        .id = NODE_ID_META_STATS_1,
        .fd = meta1FdPool.at(round),
    };
    struct DataInfo meta2Data = {
        .id = NODE_ID_META_STATS_2,
        .fd = meta2FdPool.at(round),
    };

    // 3exp stagger test pattern
    job->node_data.push_back(imgoData);

    job->node_data.push_back(yuvo1Data);

    job->node_data.push_back(metaCfgData);
    job->node_data.push_back(meta0Data);
    job->node_data.push_back(meta1Data);
    job->node_data.push_back(meta2Data);

    /* Stream on */
    // start
    sensorPipe->start();
    sensorPipe->enque(*job, std::move(license));

    for (i = 1; i < m_num_buffers; i++) {
      /* Dequeue buffers */
      // dequeue
      status = sensorPipe->deque(*job);
      if (status == -EAGAIN) {
        status = sensorPipe->deque(*job);
      }
      if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
        EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "deque fail";
        TimerStop();
        return;
      }

      /* SOF event waiting */
      // listen to event
      SofEvent event;
      int64_t msg = 0;
      status = sensorPipe->waitSof(msg, event);
      if (status != true) {
        EXPECT_EQ(status, true) << "listen to event fail";
        TimerStop();
        return;
      }

      // acquire request
      license = pipeMgr->acquire();

      round++;
      job = new SensorPipeJob(round);

      controlStep++;

      shutter = exposureControlBase + exposureControlStepValue * controlStep;
      gain = gainControlBase + gainControlStepValue * controlStep;
      for (int i = 0; i < m_max_exp_num; i++) {
        job->front_end_data.sensor_setting.exposure.table[i].exposure_line =
            shutter;
        job->front_end_data.sensor_setting.exposure.table[i].afe_gain = gain;
      }
      struct DataInfo imgoData = {
          .id = NODE_ID_MAIN_STREAM,
          .fd = imgoFdPool.at(round),
      };
      struct DataInfo yuvo1Data = {
          .id = NODE_ID_YUVO_1,
          .fd = yuvo1FdPool.at(round),
      };
      struct DataInfo metaCfgData = {
          .id = NODE_ID_META_STATS_CFG,
          .fd = metaCfgFdPool.at(round),
      };
      struct DataInfo meta0Data = {
          .id = NODE_ID_META_STATS_0,
          .fd = meta0FdPool.at(round),
      };
      struct DataInfo meta1Data = {
          .id = NODE_ID_META_STATS_1,
          .fd = meta1FdPool.at(round),
      };
      struct DataInfo meta2Data = {
          .id = NODE_ID_META_STATS_2,
          .fd = meta2FdPool.at(round),
      };

      job->node_data.push_back(imgoData);
      job->node_data.push_back(yuvo1Data);
      job->node_data.push_back(metaCfgData);
      job->node_data.push_back(meta0Data);
      job->node_data.push_back(meta1Data);
      job->node_data.push_back(meta2Data);

      sensorPipe->enque(*job, std::move(license));
    }

    /* Dequeue buffers */
    // dequeue
    status = sensorPipe->deque(*job);
    if (status == -EAGAIN) {
      status = sensorPipe->deque(*job);
    }
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "deque fail";
      TimerStop();
      return;
    }

    /* Stream off */
    // stop
    sensorPipe->stop();
    sensorPipeMgr->destroySensorPipe(sensorInfo.id);

    /* ION buffer post process */
    // free ION buffer
    for (auto& buf : imgoMappedBufPool) {
      if (buf) {
        LOGD("Free imgo va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    for (auto& buf : yuvo1MappedBufPool) {
      if (buf) {
        LOGD("Free yuvo1 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // meta stats cfg
    for (auto& buf : metaCfgMappedBufPool) {
      if (buf) {
        LOGD("Free meta cfg va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // meta stats0
    for (auto& buf : meta0MappedBufPool) {
      if (buf) {
        LOGD("Free meta0 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // meta stats1
    for (auto& buf : meta1MappedBufPool) {
      if (buf) {
        LOGD("Free meta1 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // meta stats2
    for (auto& buf : meta2MappedBufPool) {
      if (buf) {
        LOGD("Free meta2 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }

    // case end
    TimerStop();
  });
  main.detach();
  SetTimerTimeout(8000);
  pipeMgr->cleanInstance();
}

TEST_F(PipeMgrTest, SingleStreamWithWChannel) {
  TimerStart();
  m_num_buffers = 10;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;

  std::thread main([=]() {
    int32_t status = (int32_t)isp7::EPipeMgr::NO_ERROR;
    int media_index;
    int i;
    int sensorWidth;
    int sensorHeight;
    int outputWidth;
    int outputHeight;
    uint32_t enPdaf = 1;

    std::vector<int> imgoFdPool;
    std::vector<int> svimgo1FdPool;

    std::unique_ptr<IRequestLicense> license;
    std::shared_ptr<ICamsysDeployment> camsysDeploy;
    std::shared_ptr<ICamsysDeployment> resultCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> pipelineDeploy;
    std::shared_ptr<ICamsysDeployment> configCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> configPipelineDeploy;
    std::shared_ptr<ISensorPipe> sensorPipe;

    SensorInfo sensorInfo;
    std::vector<StreamInfo> streamInfos;
    StreamInfo imgoInfo;
    StreamInfo svimgo1Info;
    EngineType engineType;

    GetTestModelSize(sensorWidth, sensorHeight);
    GetImgOutputSize(outputWidth, outputHeight);

    // config pipeline by the order:
    // 1. sensor
    // 2. dma output
    // 3. engine type constraint
    // 4. raw resource usage limit
    // 5. bin split on/off
    // 6. frz on/off
    std::shared_ptr<ICamsysDeploymentBuilder> camsysDeployBuilder =
        IPipeMgr::getInstance()->getDeploymentBuilder();

    camsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    sensorInfo.id = MAIN_CAM;
    sensorInfo.size.w = sensorWidth;
    sensorInfo.size.h = sensorHeight;
    sensorInfo.sensorMode = RAW_AND_W_TEST_PATTERN;

    sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
    sensorInfo.fps = 30;

    imgoInfo = {
        .nodeId = NODE_ID_MAIN_STREAM,
        .size.w = outputWidth,
        .size.h = outputHeight,
        .imageFormat = eImgFmt_BAYER10_BGGR,
        .rawFormat = PURE_RAW,
        .pool.bufNum = m_num_buffers,
    };
    streamInfos.push_back(imgoInfo);

    svimgo1Info = {
        .nodeId = NODE_ID_SVIMGO_1,
        .size.w = outputWidth,
        .size.h = outputHeight,
        .imageFormat = eImgFmt_BAYER10_BGGR,
        .rawFormat = PURE_RAW,
        .pool.bufNum = m_num_buffers,
    };

    streamInfos.push_back(svimgo1Info);

    engineType = RAW;

    pipelineDeploy = camsysDeploy->getPipeline(sensorInfo.id);
    pipelineDeploy->setSensor(sensorInfo);
    pipelineDeploy->setStream(streamInfos);
    pipelineDeploy->setEngine(engineType);

    resultCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    IPipeMgr::PipelineDeployStatus buildStatus =
        pipeMgr->tryBuild(camsysDeploy, resultCamsysDeploy);
    status = std::get<2>(buildStatus.begin()->second);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment build error";
      TimerStop();
      return;
    }

    streamInfos.clear();

    // check IMGO/SVIMGO sizeimage and allocate dma buffer
    std::shared_ptr<IPipelineDeployment> pipe;
    std::vector<StreamInfo> resultInfos;

    std::vector<std::shared_ptr<mcam::IImageBuffer>> imgoMappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> svimgoMappedBufPool;

    pipe = resultCamsysDeploy->getPipeline(sensorInfo.id);
    resultInfos = pipe->getStreamInfo();

    for (StreamInfo& info : resultInfos) {
      const auto bufferName = std::to_string(info.nodeId);
      switch (info.nodeId) {
        case NODE_ID_MAIN_STREAM:
          // allocate imgo buffer
          for (i = 0; i < info.pool.bufNum; i++) {
            mcam::IImageBufferAllocator::ImgParam imgParam(
                eImgFmt_BLOB, NSCam::MSize(info.sizeImage, 1),
                LiteralConstant::kHybridBufferUsage);

            auto buffer = mcam::IImageBufferAllocator::alloc(
                testCaseName_, bufferName.c_str(), imgParam,
                true /*enableLog*/);

            if (!buffer) {
              EXPECT_TRUE(buffer) << "alloc buffer failed";
              TimerStop();
              return;
            }

            EXPECT_TRUE(buffer->lockBuf(testCaseName_,
                                        LiteralConstant::kHybridBufferUsage));

            int bufferFd = buffer->getFD();
            auto ptr = buffer->getBufVA(0);

            // store to a pool for management
            LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);
            imgoFdPool.push_back(bufferFd);
            info.pool.dmaFdPool.push_back(bufferFd);
            info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
            imgoMappedBufPool.push_back(std::move(buffer));
          }
          break;
        case NODE_ID_SVIMGO_1:
          for (i = 0; i < info.pool.bufNum; i++) {
            mcam::IImageBufferAllocator::ImgParam imgParam(
                eImgFmt_BLOB, NSCam::MSize(info.sizeImage, 1),
                LiteralConstant::kHybridBufferUsage);

            auto buffer = mcam::IImageBufferAllocator::alloc(
                testCaseName_, bufferName.c_str(), imgParam,
                true /*enableLog*/);

            if (!buffer) {
              EXPECT_TRUE(buffer) << "alloc buffer failed";
              TimerStop();
              return;
            }

            EXPECT_TRUE(buffer->lockBuf(testCaseName_,
                                        LiteralConstant::kHybridBufferUsage));

            int bufferFd = buffer->getFD();
            auto ptr = buffer->getBufVA(0);

            // store to a pool for management
            LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);
            svimgo1FdPool.push_back(bufferFd);
            info.pool.dmaFdPool.push_back(bufferFd);
            info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
            svimgoMappedBufPool.push_back(std::move(buffer));
          }
          break;
        default:
          break;
      }
    }

    configCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    configPipelineDeploy =
        configCamsysDeploy->getPipeline(sensorInfo.id, CHANNEL_ID_IMG0);

    engineType = RAW;

    streamInfos.clear();
    streamInfos.push_back(imgoInfo);
    streamInfos.push_back(svimgo1Info);

    configPipelineDeploy->setSensor(sensorInfo);
    configPipelineDeploy->setStream(streamInfos);
    configPipelineDeploy->setEngine(engineType);
    configPipelineDeploy->setChannelId(CHANNEL_ID_IMG0);

    // acquire request
    license = pipeMgr->acquire();
    if (license == nullptr) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "acquire request license error";
      TimerStop();
      return;
    }

    IPipeMgr::PipelineDeployStatus configureStatus =
        pipeMgr->configure(configCamsysDeploy, license);
    status = std::get<2>(configureStatus.begin()->second);
    if (status != (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment configure";
      TimerStop();
      return;
    }

    requestfd_pool.requestFD_index = 0;
    int request_index = requestfd_pool.requestFD_index;

    // check current camsys deployment
    camsysDeploy = pipeMgr->getCurrentDeployment();
    camsysDeploy->dump();

    std::shared_ptr<ISensorPipeProvider> sensorPipeMgr =
        pipeMgr->getSensorPipeProvider();

    // create sensor pipe
    sensorPipe = sensorPipeMgr->createSensorPipe(sensorInfo.id);
    if (sensorPipe == NULL) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "create sensor pipe fail:" << sensorInfo.id;
      TimerStop();
      return;
    }

    /* Stream on */
    // start
    sensorPipe->start();

    int round = 0;
    SensorPipeJob* job = new SensorPipeJob(round);

    // set sensor ctrl
    int controlStep = 0;
    int gainControlBase = 64;
    int gainControlStepValue = 96 / 10;
    int exposureControlBase = 20000;
    int exposureControlStepValue = 6550 / 10;

    int shutter = exposureControlBase + exposureControlStepValue * controlStep;
    int gain = gainControlBase + gainControlStepValue * controlStep;
    for (int i = 0; i < m_max_exp_num; i++) {
      job->front_end_data.sensor_setting.exposure.table[i].exposure_line =
          shutter;
      job->front_end_data.sensor_setting.exposure.table[i].afe_gain = gain;
    }

    /* Enqueue buffers */
    // enqueue
    ASSERT_GT(imgoFdPool.size(), 0) << "imgo buffer fd pool is empty";
    ASSERT_GT(svimgo1FdPool.size(), 0) << "pdaf buffer fd pool is empty";

    struct DataInfo imgoData = {
        .id = NODE_ID_MAIN_STREAM,
        .fd = imgoFdPool.at(round),
    };
    struct DataInfo svimgo1Data = {
        .id = NODE_ID_SVIMGO_1,
        .fd = svimgo1FdPool.at(round),
    };

    job->node_data.push_back(imgoData);
    job->node_data.push_back(svimgo1Data);

    sensorPipe->enque(*job, std::move(license));

    for (i = 1; i < m_num_buffers; i++) {
      /* Dequeue buffers */
      // dequeue
      status = sensorPipe->deque(*job);
      if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
        EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "deque fail";
        TimerStop();
        return;
      }

      /* SOF event waiting */
      // listen to event
      SofEvent event;
      int64_t msg = 0;
      status = sensorPipe->waitSof(msg, event);
      if (status != true) {
        EXPECT_EQ(status, true) << "listen to event fail";
        TimerStop();
        return;
      }

      // acquire request
      license = pipeMgr->acquire();

      round++;
      job = new SensorPipeJob(round);

      controlStep++;
      shutter = exposureControlBase + exposureControlStepValue * controlStep;
      gain = gainControlBase + gainControlStepValue * controlStep;
      for (int i = 0; i < m_max_exp_num; i++) {
        job->front_end_data.sensor_setting.exposure.table[i].exposure_line =
            shutter;
        job->front_end_data.sensor_setting.exposure.table[i].afe_gain = gain;
      }
      struct DataInfo imgoData = {
          .id = NODE_ID_MAIN_STREAM,
          .fd = imgoFdPool.at(round),
      };
      struct DataInfo svimgo1Data = {
          .id = NODE_ID_SVIMGO_1,
          .fd = svimgo1FdPool.at(round),
      };

      job->node_data.push_back(imgoData);
      job->node_data.push_back(svimgo1Data);

      sensorPipe->enque(*job, std::move(license));
    }

    /* Dequeue buffers */
    // dequeue
    status = sensorPipe->deque(*job);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "deque fail";
      TimerStop();
      return;
    }

    /* Stream off */
    // stop
    sensorPipe->stop();
    sensorPipeMgr->destroySensorPipe(sensorInfo.id);

    /* ION buffer post process */
    // free ION buffer
    for (auto& buf : imgoMappedBufPool) {
      if (buf) {
        LOGD("Free imgo va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }

    for (auto& buf : svimgoMappedBufPool) {
      if (buf) {
        LOGD("Free svimgo1 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // case end
    TimerStop();
  });
  main.detach();
  SetTimerTimeout(15000);
  pipeMgr->cleanInstance();
}

using UnpackedBayerSetting = std::tuple<int, int, int>;

/**
 * This test fixture is for testing class UnpackedBayerTest.
 */
class UnpackedBayerTest
    : public PipeMgrTest,
      public ::testing::WithParamInterface<UnpackedBayerSetting> {
};  // class UnpackedBayerSetting

TEST_P(UnpackedBayerTest, SingleStream1PackedAndUnpacked) {
  const UnpackedBayerSetting& setting = GetParam();
  const auto imageBayerFormat(std::get<0>(setting));
  const auto imageFormat(std::get<1>(setting));
  const auto colorArrangement(std::get<2>(setting));

  TimerStart();
  m_num_buffers = 4;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;

  std::thread main([=]() {
    int32_t status = (int32_t)isp7::EPipeMgr::NO_ERROR;
    int media_index;
    int sensorWidth;
    int sensorHeight;
    int outputWidth;
    int outputHeight;

    std::vector<int> imgoFdPool;
    std::vector<int> rrzoFdPool;
    std::unique_ptr<IRequestLicense> license;
    std::shared_ptr<ICamsysDeployment> camsysDeploy;
    std::shared_ptr<ICamsysDeployment> resultCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> pipelineDeploy;
    std::shared_ptr<ICamsysDeployment> configCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> configPipelineDeploy;
    std::shared_ptr<ISensorPipe> sensorPipe;

    SensorInfo sensorInfo;
    std::vector<StreamInfo> streamInfos;
    StreamInfo imgoInfo;
    EngineType engineType;

    GetSensorSize(sensorWidth, sensorHeight);
    GetSensorSize(outputWidth, outputHeight);

    // config pipeline by the order:
    // 1. sensor
    // 2. dma output
    // 3. engine type constraint
    // 4. raw resource usage limit
    // 5. bin split on/off
    // 6. frz on/off
    std::shared_ptr<ICamsysDeploymentBuilder> camsysDeployBuilder =
        IPipeMgr::getInstance()->getDeploymentBuilder();

    camsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    sensorInfo.id = MAIN_CAM;
    sensorInfo.sensorMode = NORMAL;
    sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
    sensorInfo.fps = 30;
    sensorInfo.size.w = sensorWidth;
    sensorInfo.size.h = sensorHeight;

    setStreamInfo(imgoInfo, NODE_ID_MAIN_STREAM, outputWidth, outputHeight,
                  imageBayerFormat, PURE_RAW, m_num_buffers);

    // NOTE: 64 pixel alignment for different requirements
    // e.g. ZSD mode, AINR
    // reference: vendor/mediatek/proprietary/hardware/mtkcam-core/ \
    //            utils/gralloc/GrallocHelper.cpp
    //            vendor/mediatek/proprietary/hardware/mtkcam-core/ \
    //            hw/camsys/cam_coordinator/CamCoordinatorImp.cpp
    if ((imgoInfo.imageFormat == eImgFmt_BAYER10) ||
        (imgoInfo.imageFormat >> 2) == eImgFmt_BAYER10) {
#define ALIGN_STRIDE(w, a) (((w + (a - 1)) / a) * a)
      imgoInfo.stride = ALIGN_STRIDE(imgoInfo.size.w, 64) * 1.25;
      LOGD("set stride to %u", imgoInfo.stride);
#undef ALIGN_STRIDE
    }

    streamInfos.push_back(imgoInfo);

    engineType = RAW;

    pipelineDeploy = camsysDeploy->getPipeline();
    pipelineDeploy->setSensor(sensorInfo);
    pipelineDeploy->setStream(streamInfos);
    pipelineDeploy->setEngine(engineType);

    resultCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    IPipeMgr::PipelineDeployStatus buildStatus =
        pipeMgr->tryBuild(camsysDeploy, resultCamsysDeploy);
    status = std::get<2>(buildStatus.begin()->second);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment build error";
      TimerStop();
      return;
    }

    streamInfos.clear();

    // check IMGO sizeimage and allocate dma buffer
    std::shared_ptr<IPipelineDeployment> pipe =
        resultCamsysDeploy->getPipeline(sensorInfo.id);

    if (pipe->getSensorId() != sensorInfo.id) {
      EXPECT_EQ(pipe->getSensorId(), sensorInfo.id)
          << "result deployment not found";
      TimerStop();
      return;
    }
    std::vector<StreamInfo> resultInfos = pipe->getStreamInfo();

    std::vector<std::shared_ptr<mcam::IImageBuffer>> imgoMappedBufPool;

    for (StreamInfo& info : resultInfos) {
      const auto bufferName = std::to_string(info.nodeId);
      switch (info.nodeId) {
        case NODE_ID_MAIN_STREAM:
          // allocate imgo buffer
          for (auto i = 0; i < info.pool.bufNum; i++) {
            mcam::IImageBufferAllocator::ImgParam imgParam(
                eImgFmt_BLOB, NSCam::MSize(info.sizeImage, 1),
                LiteralConstant::kHybridBufferUsage);

            auto bufferHeap = mcam::IImageBufferHeapFactory::create(
                testCaseName_, bufferName.c_str(), imgParam,
                true /*enableLog*/);

            if (!bufferHeap) {
              EXPECT_TRUE(bufferHeap) << "alloc buffer heap failed";
              TimerStop();
              return;
            }

            const NSCam::ImageBufferInfo bufferInfo{
                .count = 1,
                .bufPlanes.planes = {{info.sizeImage, info.stride},
                                     {0, 0},
                                     {0, 0}},
                .bufPlanes.count = 1,
                .bufStep = info.sizeImage,
                .imgFormat = imageFormat,
                .imgWidth = info.size.w,
                .imgHeight = info.size.h,
            };

            auto buffers = bufferHeap->createImageBuffers_FromBlobHeap(
                bufferInfo, testCaseName_);

            if (buffers.empty()) {
              EXPECT_TRUE(!buffers.empty()) << "alloc buffers failed";
              TimerStop();
              return;
            }

            auto& buffer(buffers.at(0));

            // set bayer color order
            buffer->setColorArrangement(colorArrangement);

            EXPECT_TRUE(buffer->lockBuf(testCaseName_,
                                        LiteralConstant::kHybridBufferUsage));

            int bufferFd = buffer->getFD();
            auto ptr = buffer->getBufVA(0);

            // store to a pool for management
            LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);
            imgoFdPool.push_back(bufferFd);
            info.pool.dmaFdPool.push_back(bufferFd);
            info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
            imgoMappedBufPool.push_back(std::move(buffer));
          }
          // put imgo info in streamInfos
          streamInfos.push_back(info);
          break;
        default:
          break;
      }
    }

    configCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    configPipelineDeploy = configCamsysDeploy->getPipeline();

    configPipelineDeploy->setSensor(sensorInfo);
    configPipelineDeploy->setStream(streamInfos);
    configPipelineDeploy->setEngine(engineType);

    if (configPipelineDeploy->getSensorId() != sensorInfo.id) {
      EXPECT_EQ(configPipelineDeploy->getSensorId(), sensorInfo.id)
          << "config pipeline sensor info error";
      TimerStop();
      return;
    }

    // acquire request
    license = pipeMgr->acquire();
    if (license == nullptr) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "acquire request license error";
      TimerStop();
      return;
    }

    IPipeMgr::PipelineDeployStatus configureStatus =
        pipeMgr->configure(configCamsysDeploy, license);
    status = std::get<2>(configureStatus.begin()->second);
    if (status != (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment configure fail";
      TimerStop();
      return;
    }

    requestfd_pool.requestFD_index = 0;
    int request_index = requestfd_pool.requestFD_index;

    // check current camsys deployment
    camsysDeploy = pipeMgr->getCurrentDeployment();
    camsysDeploy->dump();

    std::shared_ptr<ISensorPipeProvider> sensorPipeMgr =
        pipeMgr->getSensorPipeProvider();

    // create sensor pipe
    sensorPipe = sensorPipeMgr->createSensorPipe(sensorInfo.id);
    if (sensorPipe == NULL) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "create sensor pipe fail:" << sensorInfo.id;
      TimerStop();
      return;
    }

    // create SensorJob
    std::unique_ptr<SensorPipeJob> job;

    // set sensor ctrl
    const int gainControlBase = 64;
    const int gainControlStepValue = 96 / 10;
    const int exposureControlBase = 20000;
    const int exposureControlStepValue = 6550 / 10;
    int round = 0;
    int controlStep = 0;

    /* Stream on */
    // start
    sensorPipe->start();

    for (auto i = 0; i < m_num_buffers; i++) {
      job.reset(new SensorPipeJob(round));

      int shutter =
          exposureControlBase + exposureControlStepValue * controlStep;
      int gain = gainControlBase + gainControlStepValue * controlStep;

      job->front_end_data.sensor_setting.exposure.cnt = 1;
      job->front_end_data.sensor_setting.exposure.table[0].mode = 1;
      job->front_end_data.sensor_setting.exposure.table[0].exposure_line =
          shutter;
      job->front_end_data.sensor_setting.exposure.table[0].afe_gain = gain;

      /* Enqueue buffers */
      // enqueue
      ASSERT_GT(imgoMappedBufPool.size(), 0) << "imgo buffer fd pool is empty";
      struct DataInfo imgoData = {
          .id = NODE_ID_MAIN_STREAM,
          .img_buf = imgoMappedBufPool.at(round).get(),
      };
      job->node_data.push_back(imgoData);
      sensorPipe->enque(*job, std::move(license));

      /* Dequeue buffers */
      // dequeue
      status = sensorPipe->deque(*job);
      if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
        EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "deque fail";
        TimerStop();
        return;
      }

      /* SOF event waiting */
      // listen to event
      SofEvent event;
      int64_t msg = 0;
      status = sensorPipe->waitSof(msg, event);
      if (status != true) {
        EXPECT_EQ(status, true) << "listen to event fail";
        TimerStop();
        return;
      }

      // acquire request
      license = pipeMgr->acquire();

      ++round;
      ++controlStep;
    }

    /* Stream off */
    // stop
    sensorPipe->stop();
    sensorPipeMgr->destroySensorPipe(sensorInfo.id);

    /* ION buffer post process */
    // free ION buffer
    for (auto& buf : imgoMappedBufPool) {
      if (buf) {
        LOGD("Free imgo va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // case end
    TimerStop();
  });
  main.detach();
  SetTimerTimeout(8000);
  pipeMgr->cleanInstance();
}
INSTANTIATE_TEST_SUITE_P(
    Setting, UnpackedBayerTest,
    ::testing::Values(
        // use case: packed RAW10 with color arrangement BGGR
        std::make_tuple(eImgFmt_BAYER10_BGGR, eImgFmt_BAYER10,
                        SENSOR_FORMAT_ORDER_RAW_B),
        // use case: unpacked RAW10 with color arrangement BGGR
        std::make_tuple(eImgFmt_BAYER10_BGGR_UNPAK, eImgFmt_BAYER10_UNPAK,
                        SENSOR_FORMAT_ORDER_RAW_B),
        // use case: unpacked RAW16 with color arrangement BGGR
        std::make_tuple(eImgFmt_BAYER16_UNPAK, eImgFmt_BAYER16_UNPAK,
                        SENSOR_FORMAT_ORDER_RAW_B)));

TEST_F(PipeMgrTest, SingleStreamWithSensor240Fps) {
  TimerStart();
  m_num_buffers = 4;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;
  std::thread main([=]() {
    int32_t status = (int32_t)isp7::EPipeMgr::NO_ERROR;
    int media_index;
    int i;
    int sensorWidth;
    int sensorHeight;
    int outputWidth;
    int outputHeight;
    std::vector<int> imgoFdPool;
    std::vector<int> yuvo1FdPool;
    std::unique_ptr<IRequestLicense> license;
    std::shared_ptr<ICamsysDeployment> camsysDeploy;
    std::shared_ptr<ICamsysDeployment> resultCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> pipelineDeploy;
    std::shared_ptr<ICamsysDeployment> configCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> configPipelineDeploy;
    std::shared_ptr<ISensorPipe> sensorPipe;
    SensorInfo sensorInfo;
    std::vector<StreamInfo> streamInfos;
    StreamInfo imgoInfo;
    StreamInfo yuvo1Info;
    StreamInfo yuvo2Info;
    EngineType engineType;
    // GetSensorSize(sensorWidth, sensorHeight);
    sensorWidth = 1280;
    sensorHeight = 720;
    // GetImgOutputSize(outputWidth, outputHeight);
    outputWidth = sensorWidth;
    outputHeight = sensorHeight;
    // config pipeline by the order:
    // 1. sensor
    // 2. dma output
    // 3. engine type constraint
    // 4. raw resource usage limit
    // 5. bin split on/off
    // 6. frz on/off
    std::shared_ptr<ICamsysDeploymentBuilder> camsysDeployBuilder =
        IPipeMgr::getInstance()->getDeploymentBuilder();
    camsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    sensorInfo.id = MAIN_CAM;
    sensorInfo.size.w = sensorWidth;
    sensorInfo.size.h = sensorHeight;
    sensorInfo.sensorMode = NORMAL;
    sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_CUSTOM4;
    sensorInfo.batchNum = 8;
    sensorInfo.fps = 240;
    setStreamInfo(imgoInfo, NODE_ID_MAIN_STREAM, outputWidth, outputHeight,
                  eImgFmt_BAYER10_BGGR, PURE_RAW, m_num_buffers);
    setStreamInfo(yuvo1Info, NODE_ID_YUVO_1, outputWidth, outputHeight,
                  NSCam::eImgFmt_NV12, PURE_RAW, m_num_buffers);
    streamInfos.push_back(imgoInfo);
    streamInfos.push_back(yuvo1Info);
    engineType = RAW;
    pipelineDeploy = camsysDeploy->getPipeline();
    pipelineDeploy->setSensor(sensorInfo);
    pipelineDeploy->setStream(streamInfos);
    pipelineDeploy->setEngine(engineType);
    resultCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    IPipeMgr::PipelineDeployStatus buildStatus =
        pipeMgr->tryBuild(camsysDeploy, resultCamsysDeploy);
    resultCamsysDeploy->dump();
    status = std::get<2>(buildStatus.begin()->second);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment build error";
      TimerStop();
      return;
    }
    if (status & (1 << RESULT_ID_SENSOR_FORMAT_CHANGE)) {
      EXPECT_LT(status, 1 << RESULT_ID_SENSOR_FORMAT_CHANGE)
          << "camsys deployment shall build sensor error";
      TimerStop();
      return;
    }

    streamInfos.clear();
    // check IMGO sizeimage and allocate dma buffer
    std::shared_ptr<IPipelineDeployment> pipe =
        resultCamsysDeploy->getPipeline(0);
    uint32_t imgo_buffer_size;
    uint32_t yuvo1_buffer_size;
    auto& resultInfos = pipe->getStreamInfo();
    std::vector<std::shared_ptr<mcam::IImageBuffer>> imgoMappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> yuvo1MappedBufPool;

    for (StreamInfo& info : resultInfos) {
      switch (info.nodeId) {
        case NODE_ID_MAIN_STREAM:
          if (prepareStreamBuf(testCaseName_, this, info, imgoFdPool,
                               imgoMappedBufPool, imgo_buffer_size) !=
              (int32_t)isp7::EPipeMgr::NO_ERROR)
            return;
          streamInfos.push_back(info);
          break;
        case NODE_ID_YUVO_1:
          if (prepareStreamBuf(testCaseName_, this, info, yuvo1FdPool,
                               yuvo1MappedBufPool, yuvo1_buffer_size) !=
              (int32_t)isp7::EPipeMgr::NO_ERROR)
            return;
          streamInfos.push_back(info);
          break;
        default:
          break;
      }
    }
    configCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    configPipelineDeploy = configCamsysDeploy->getPipeline();
    configPipelineDeploy->setSensor(sensorInfo);
    configPipelineDeploy->setStream(streamInfos);
    configPipelineDeploy->setEngine(engineType);
    configPipelineDeploy->dump();
    // acquire request
    license = pipeMgr->acquire();
    if (license == nullptr) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "acquire request license error";
      TimerStop();
      return;
    }
    IPipeMgr::PipelineDeployStatus configureStatus =
        pipeMgr->configure(configCamsysDeploy, license);
    status = std::get<2>(configureStatus.begin()->second);
    if (status != (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment configure";
      TimerStop();
      return;
    }
    // check current camsys deployment
    camsysDeploy = pipeMgr->getCurrentDeployment();
    camsysDeploy->dump();
    std::shared_ptr<ISensorPipeProvider> sensorPipeMgr =
        pipeMgr->getSensorPipeProvider();
    // create sensor pipe
    sensorPipe = sensorPipeMgr->createSensorPipe(sensorInfo.id);
    if (sensorPipe == NULL) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "create sensor pipe fail:" << sensorInfo.id;
      TimerStop();
      return;
    }
    int round = 0;
    SensorPipeJob* job = new SensorPipeJob(round);
    // set sensor ctrl
    int controlStep = 0;
    int gainControlBase = 64;
    int gainControlStepValue = 256 / m_num_buffers;
    int exposureControlBase = 800;
    int shutter = exposureControlBase;
    int gain = gainControlBase + (gainControlStepValue * controlStep);
    job->front_end_data.sensor_setting.exposure.cnt = 1;
    job->front_end_data.sensor_setting.exposure.table[0].mode = 1;
    job->front_end_data.sensor_setting.exposure.table[0].exposure_line =
        shutter;
    job->front_end_data.sensor_setting.exposure.table[0].afe_gain = gain;
    /* Enqueue buffers */
    // enqueue
    ASSERT_GT(imgoFdPool.size(), 0) << "imgo buffer fd pool is empty";
    ASSERT_GT(yuvo1FdPool.size(), 0) << "yuvo1 buffer fd pool is empty";
    for (int j = 0; j < sensorInfo.batchNum; j++) {
      struct DataInfo imgoData;
      pushNodeJob(round, imgoData, NODE_ID_MAIN_STREAM, imgoFdPool, job,
                  outputWidth, outputHeight);
    }
    for (int j = 0; j < sensorInfo.batchNum; j++) {
      struct DataInfo yuvo1Data;
      pushNodeJob(round, yuvo1Data, NODE_ID_YUVO_1, yuvo1FdPool, job,
                  outputWidth, outputHeight);
    }
    sensorPipe->enque(*job, std::move(license));

    /* Stream on */
    // start
    sensorPipe->start();
    for (i = 1; i < m_num_buffers; i++) {
      /* Dequeue buffers */
      // dequeue
      status = sensorPipe->deque(*job);
      if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
        EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "deque fail";
        TimerStop();
        return;
      }
      /* SOF event waiting */
      // listen to event
      SofEvent event;
      int64_t msg = 0;
      status = sensorPipe->waitSof(msg, event);
      if (status != true) {
        EXPECT_EQ(status, true) << "listen to event fail";
        TimerStop();
        return;
      }
      // acquire request
      license = pipeMgr->acquire();
      round++;
      job = new SensorPipeJob(round);
      controlStep++;
      gain = gainControlBase + (gainControlStepValue * controlStep);
      job->front_end_data.sensor_setting.exposure.cnt = 1;
      job->front_end_data.sensor_setting.exposure.table[0].mode = 1;
      job->front_end_data.sensor_setting.exposure.table[0].exposure_line =
          shutter;
      job->front_end_data.sensor_setting.exposure.table[0].afe_gain = gain;
      for (int j = 0; j < sensorInfo.batchNum; j++) {
        struct DataInfo imgoData;
        pushNodeJob(round, imgoData, NODE_ID_MAIN_STREAM, imgoFdPool, job,
                    outputWidth, outputHeight);
      }
      for (int j = 0; j < sensorInfo.batchNum; j++) {
        struct DataInfo yuvo1Data;
        pushNodeJob(round, yuvo1Data, NODE_ID_YUVO_1, yuvo1FdPool, job,
                    outputWidth, outputHeight);
      }
      sensorPipe->enque(*job, std::move(license));
    }
    /* Dequeue buffers */
    // dequeue
    status = sensorPipe->deque(*job);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "deque fail";
      TimerStop();
      return;
    }
    /* Stream off */
    // stop
    sensorPipe->stop();
    sensorPipeMgr->destroySensorPipe(sensorInfo.id);
    /* ION buffer post process */
    // free ION buffer
    for (auto& buf : imgoMappedBufPool) {
      if (buf) {
        LOGD("Free imgo va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    for (auto& buf : yuvo1MappedBufPool) {
      if (buf) {
        LOGD("Free yuvo1 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // case end
    TimerStop();
  });
  main.detach();
  SetTimerTimeout(8000);
  pipeMgr->cleanInstance();
}

TEST_F(PipeMgrTest, SingleStreamWithSensor1PriorStart) {
  TimerStart();
  m_num_buffers = 4;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;

  std::thread main([=]() {
    int32_t status = (int32_t)isp7::EPipeMgr::NO_ERROR;
    int media_index;
    int i;
    MSize sensorSize;

    std::vector<int> imgoFdPool;
    std::unique_ptr<IRequestLicense> license;
    std::shared_ptr<ICamsysDeployment> camsysDeploy;
    std::shared_ptr<ICamsysDeployment> resultCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> pipelineDeploy;
    std::shared_ptr<ICamsysDeployment> configCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> configPipelineDeploy;
    std::shared_ptr<ISensorPipe> sensorPipe;

    SensorInfo sensorInfo;
    std::vector<StreamInfo> streamInfos;
    StreamInfo imgoInfo;
    EngineType engineType;

    // config pipeline by the order:
    // 1. sensor
    // 2. dma output
    // 3. engine type constraint
    // 4. raw resource usage limit
    // 5. bin split on/off
    // 6. frz on/off
    std::shared_ptr<ICamsysDeploymentBuilder> camsysDeployBuilder =
        IPipeMgr::getInstance()->getDeploymentBuilder();

    camsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    // TODO(MTK): test all available sensors
    sensorInfo.id = SensorId::MAIN_CAM;
    sensorInfo.sensorMode = NORMAL;

    sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
    ASSERT_TRUE(GetSensorSize(
      isp7::SensorId(sensorInfo.id),
      SENSOR_SCENARIO_ID_ENUM(sensorInfo.sensorScenario),
      sensorInfo.size));
    sensorInfo.fps = 30;

    const float aspectRatio =
      sensorInfo.size.w / static_cast<float>(sensorInfo.size.h);

    LOGD("size(%dx%d) sensorMode(%u) aspectRatio(%.2f)",
      sensorInfo.size.w, sensorInfo.size.h,
      sensorInfo.sensorMode, aspectRatio);

    imgoInfo.nodeId = NODE_ID_MAIN_STREAM;
    imgoInfo.size.w = sensorInfo.size.w;
    imgoInfo.size.h = sensorInfo.size.h;
    imgoInfo.imageFormat = eImgFmt_BAYER10_BGGR;
    imgoInfo.rawFormat = PURE_RAW;
    imgoInfo.pool.bufNum = m_num_buffers;
    streamInfos.push_back(imgoInfo);
    engineType = RAW;

    pipelineDeploy = camsysDeploy->getPipeline();
    pipelineDeploy->setSensor(sensorInfo);
    pipelineDeploy->setStream(streamInfos);
    pipelineDeploy->setEngine(engineType);

    resultCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    IPipeMgr::PipelineDeployStatus buildStatus =
        pipeMgr->tryBuild(camsysDeploy, resultCamsysDeploy);
    status = std::get<2>(buildStatus.begin()->second);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment build error";
      TimerStop();
      return;
    }

    streamInfos.clear();

    // check IMGO sizeimage and allocate dma buffer
    std::shared_ptr<IPipelineDeployment> pipe =
        resultCamsysDeploy->getPipeline(sensorInfo.id);
    sensorInfo = pipe->getSensorInfo();
    auto& resultInfos = pipe->getStreamInfo();
    uint32_t imgo_buffer_size;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> imgoMappedBufPool;

    for (StreamInfo& info : resultInfos) {
      LOGD("result streamInfo: node(%d) size(%dx%d)",
        info.nodeId, info.size.w, info.size.h);
      const auto bufferName = std::to_string(info.nodeId);
      switch (info.nodeId) {
        case NODE_ID_MAIN_STREAM:
          // allocate imgo buffer
          if (prepareStreamBuf(testCaseName_, this, info, imgoFdPool,
                               imgoMappedBufPool, imgo_buffer_size) !=
              (int32_t)isp7::EPipeMgr::NO_ERROR)
            return;
          // put imgo info in streamInfos
          streamInfos.push_back(info);
          break;
        default:
          break;
      }
    }

    configCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    configPipelineDeploy = configCamsysDeploy->getPipeline();

    std::shared_ptr<ISensorPipeProvider> sensorPipeMgr =
        pipeMgr->getSensorPipeProvider();
    // create sensor pipe
    sensorPipe = sensorPipeMgr->createSensorPipe(sensorInfo.id);
    if (sensorPipe == NULL) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "create sensor pipe fail:" << sensorInfo.id;
      TimerStop();
      return;
    }

    // set sensor ctrl
    const int gainControlBase = 64;
    const int gainControlStepValue = 96 / 10;
    const int exposureControlBase = 20000;
    const int exposureControlStepValue = 6550 / 10;
    int round = 0;
    int controlStep = 0;

    int shutter = exposureControlBase + exposureControlStepValue * controlStep;
    int gain = gainControlBase + gainControlStepValue * controlStep;

    // prior set sensor exposure
    mtk_sensor_driver_control setting;
    setting.exposure.cnt = 1;
    setting.exposure.table[0].mode = 1;
    setting.exposure.table[0].exposure_line = shutter;
    setting.exposure.table[0].afe_gain = gain;
    status = sensorPipe->setSensorControl(setting);
    ASSERT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
        << "prior set sensor control fail:" << sensorInfo.id;

    // first configure sensor only
    configPipelineDeploy->setSensor(sensorInfo);
    IPipeMgr::PipelineDeployStatus configureStatus =
        pipeMgr->configure(configCamsysDeploy, nullptr);
    status = std::get<2>(configureStatus.begin()->second);
    ASSERT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
        << "sensor-only deployment configure fail";

    // check current camsys deployment
    camsysDeploy = pipeMgr->getCurrentDeployment();
    camsysDeploy->dump();

    // prior start sensor
    status = sensorPipe->startSensor();
    ASSERT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
        << "prior start sensor fail:" << sensorInfo.id;

    // configure camsys-only part
    sensorInfo.bypass = true;
    configPipelineDeploy->setSensor(sensorInfo);
    configPipelineDeploy->setStream(streamInfos);
    configPipelineDeploy->setEngine(engineType);
    configureStatus = pipeMgr->configure(configCamsysDeploy, nullptr);
    status = std::get<2>(configureStatus.begin()->second);
    ASSERT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
        << "camsys-only deployment configure fail";

    // acquire request
    license = pipeMgr->acquire();
    if (license == nullptr) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "acquire request license error";
      TimerStop();
      return;
    }

    // create SensorJob
    std::unique_ptr<SensorPipeJob> job;

    /* Stream on */
    // start
    sensorPipe->start();

    for (i = 0; i < m_num_buffers; ++i) {
      job.reset(new SensorPipeJob(round));

      shutter = exposureControlBase + exposureControlStepValue * controlStep;
      gain = gainControlBase + gainControlStepValue * controlStep;
      setting.exposure.table[0].exposure_line = shutter;
      setting.exposure.table[0].afe_gain = gain;

      /* Enqueue buffers */
      // enqueue
      ASSERT_GT(imgoFdPool.size(), 0) << "imgo buffer fd pool is empty";
      struct DataInfo imgoData = {
          .id = NODE_ID_MAIN_STREAM,
          .fd = imgoFdPool.at(round),
      };
      job->front_end_data.sensor_setting = setting;
      job->node_data.push_back(imgoData);
      sensorPipe->enque(*job, std::move(license));

      /* Dequeue buffers */
      // dequeue
      status = sensorPipe->deque(*job);
      if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
        EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "deque fail";
        TimerStop();
        return;
      }

      /* SOF event waiting */
      // listen to event
      SofEvent event;
      int64_t msg = 0;
      status = sensorPipe->waitSof(msg, event);
      if (status != true) {
        EXPECT_EQ(status, true) << "listen to event fail";
        TimerStop();
        return;
      }

      // acquire request
      license = pipeMgr->acquire();

      ++round;
      ++controlStep;
    }

    /* Stream off */
    // stop
    sensorPipe->stop();
    sensorPipeMgr->destroySensorPipe(sensorInfo.id);

    /* ION buffer post process */
    // free ION buffer
    for (auto& buf : imgoMappedBufPool) {
      if (buf) {
        LOGD("Free imgo va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // case end
    TimerStop();
  });
  main.detach();
  SetTimerTimeout(10000);
}

/**
 * Temporarily disable DuoStreamWithSensor12AsyncStart
 *
 * The case will trigger sensor2 switch after sensor1 totally
 * receives buffers (no more P1DONE).
 * Currently driver can only handle on-the-fly sensor switch while
 * still buffer is processing and waiting until P1DONE
 * to do the work correctly.
 *
 */
TEST_F(PipeMgrTest, DISABLED_DuoStreamWithSensor12AsyncStart) {
  /**
   * Full config sensor1 + sensor config sensor2
   * Complete-start sensor1 + Sensor-only-start sensor2
   * Start sensor2 camsys
   */
  TimerStart();
  m_num_buffers = 4;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;
  std::thread main([=]() {
    int32_t status = (int32_t)isp7::EPipeMgr::NO_ERROR;
    int media_index;
    int i;

    // sensor 1
    int sensorWidth;
    int sensorHeight;
    int outputWidth;
    int outputHeight;

    std::unique_ptr<IRequestLicense> license;
    std::shared_ptr<ICamsysDeployment> camsysDeploy;
    std::shared_ptr<ICamsysDeployment> resultCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> pipelineDeploy1;
    std::shared_ptr<IPipelineDeployment> pipelineDeploy2;
    std::vector<int> imgoFdPool1;
    std::vector<int> imgoFdPool2;
    std::shared_ptr<ICamsysDeployment> configCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> configPipelineDeploy1;
    std::shared_ptr<IPipelineDeployment> configPipelineDeploy2;
    std::shared_ptr<ISensorPipe> sensorPipe1;
    std::shared_ptr<ISensorPipe> sensorPipe2;

    SensorInfo sensorInfo1;
    StreamInfo imgoInfo1;
    std::vector<StreamInfo> streamInfos1;

    SensorInfo sensorInfo2;
    StreamInfo imgoInfo2;
    std::vector<StreamInfo> streamInfos2;

    EngineType engineType;

    GetSensorSize(sensorWidth, sensorHeight);
    GetImgOutputSize(outputWidth, outputHeight);

    // config pipeline by the order:
    // 1. sensor
    // 2. dma output
    // 3. engine type constraint
    // 4. raw resource usage limit
    // 5. bin split on/off
    // 6. frz on/off
    std::shared_ptr<ICamsysDeploymentBuilder> camsysDeployBuilder =
        IPipeMgr::getInstance()->getDeploymentBuilder();

    camsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    // sensor 1
    sensorInfo1 = {
        .id = MAIN_CAM,
        .size.w = sensorWidth,
        .size.h = sensorHeight,
        .sensorMode = NORMAL,
        .sensorScenario = SENSOR_SCENARIO_ID_NORMAL_CAPTURE,
        .fps = 30,
    };

    imgoInfo1 = {
        .nodeId = NODE_ID_MAIN_STREAM,
        .size.w = outputWidth,
        .size.h = outputHeight,
        .imageFormat = eImgFmt_BAYER10_BGGR,
        .rawFormat = PURE_RAW,
        .pool.bufNum = m_num_buffers,
    };

    streamInfos1.push_back(imgoInfo1);

    sensorInfo2 = {
        .id = SUB_CAM,
        .size.w = sensorWidth,
        .size.h = sensorHeight,
        .sensorMode = NORMAL,
        .sensorScenario = SENSOR_SCENARIO_ID_NORMAL_CAPTURE,
        .fps = 30,
    };

    imgoInfo2 = {
        .nodeId = NODE_ID_MAIN_STREAM,
        .size.w = outputWidth,
        .size.h = outputHeight,
        .imageFormat = eImgFmt_BAYER10_BGGR,
        .rawFormat = PURE_RAW,
        .pool.bufNum = m_num_buffers,
    };

    streamInfos2.push_back(imgoInfo2);
    engineType = RAW;

    pipelineDeploy1 = camsysDeploy->getPipeline();
    pipelineDeploy1->setSensor(sensorInfo1);
    pipelineDeploy1->setStream(streamInfos1);
    pipelineDeploy1->setEngine(engineType);

    pipelineDeploy2 = camsysDeploy->getPipeline();
    pipelineDeploy2->setSensor(sensorInfo2);
    pipelineDeploy2->setStream(streamInfos2);
    pipelineDeploy2->setEngine(engineType);

    camsysDeploy->dump();

    resultCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    IPipeMgr::PipelineDeployStatus buildStatus =
        pipeMgr->tryBuild(camsysDeploy, resultCamsysDeploy);

    for (auto& sts : buildStatus) {
      status = std::get<2>(sts.second);
      ASSERT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment build error, sensor:" << sts.first;
    }
    streamInfos1.clear();
    streamInfos2.clear();

    // check IMGO sizeimage and allocate dma buffer
    std::shared_ptr<IPipelineDeployment> pipe =
        resultCamsysDeploy->getPipeline(sensorInfo1.id);
    uint32_t imgo_buffer_size;
    sensorInfo1 = pipe->getSensorInfo();
    auto& resultInfos = pipe->getStreamInfo();

    std::vector<std::shared_ptr<mcam::IImageBuffer>> imgoMappedBufPool1;

    for (StreamInfo& info : resultInfos) {
      switch (info.nodeId) {
        case NODE_ID_MAIN_STREAM:
          // allocate imgo buffer
          if (prepareStreamBuf(testCaseName_, this, info, imgoFdPool1,
                               imgoMappedBufPool1, imgo_buffer_size) !=
              (int32_t)isp7::EPipeMgr::NO_ERROR)
            return;
          // put imgo info in streamInfos
          streamInfos1.push_back(info);
          break;
        default:
          break;
      }
    }

    pipe = resultCamsysDeploy->getPipeline(sensorInfo2.id);
    sensorInfo2 = pipe->getSensorInfo();
    resultInfos = pipe->getStreamInfo();

    std::vector<std::shared_ptr<mcam::IImageBuffer>> imgoMappedBufPool2;

    for (StreamInfo& info : resultInfos) {
      switch (info.nodeId) {
        case NODE_ID_MAIN_STREAM:
          // allocate imgo buffer
          if (prepareStreamBuf(testCaseName_, this, info, imgoFdPool2,
                               imgoMappedBufPool2, imgo_buffer_size) !=
              (int32_t)isp7::EPipeMgr::NO_ERROR)
            return;
          // put imgo info in streamInfos
          streamInfos2.push_back(info);
          break;
        default:
          break;
      }
    }

    configCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    // Configure sensor1(full)+sensor2(sensor only) then start sensor1 full +
    // sensor2 sensor-only
    // sensor1 (full)
    configPipelineDeploy1 = configCamsysDeploy->getPipeline();
    configPipelineDeploy1->setSensor(sensorInfo1);
    configPipelineDeploy1->setStream(streamInfos1);
    configPipelineDeploy1->setEngine(engineType);

    // sensor2 (sensor only)
    configPipelineDeploy2 = configCamsysDeploy->getPipeline();
    configPipelineDeploy2->setSensor(sensorInfo2);

    configCamsysDeploy->dump();
    IPipeMgr::PipelineDeployStatus configureStatus =
        pipeMgr->configure(configCamsysDeploy, nullptr);

    for (auto& sts : configureStatus) {
      status = std::get<2>(sts.second);
      ASSERT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "deployment configure fail, sensor:" << sts.first;
    }

    // check current camsys deployment
    camsysDeploy = pipeMgr->getCurrentDeployment();
    camsysDeploy->dump();

    // sensor1 start
    // create sensor pipe
    std::shared_ptr<ISensorPipeProvider> sensorPipeMgr =
        pipeMgr->getSensorPipeProvider();
    sensorPipe1 = sensorPipeMgr->createSensorPipe(sensorInfo1.id);
    ASSERT_NE(sensorPipe1, nullptr)
        << "create sensor pipe fail:" << sensorInfo1.id;

    sensorPipe2 = sensorPipeMgr->createSensorPipe(sensorInfo2.id);
    ASSERT_NE(sensorPipe2, nullptr)
        << "create sensor pipe fail:" << sensorInfo2.id;

    // enque
    // acquire request
    license = pipeMgr->acquire();
    ASSERT_NE(license, nullptr) << "acquire request license error";

    int round = 0;
    SensorPipeJob* job = new SensorPipeJob(round);

    // set sensor ctrl
    int controlStep = 0;
    int gainControlBase = 64;
    int gainControlStepValue = 96 / 10;
    int exposureControlBase = 20000;
    int exposureControlStepValue = 6550 / 10;

    int shutter = exposureControlBase + exposureControlStepValue * controlStep;
    int gain = gainControlBase + gainControlStepValue * controlStep;

    mtk_sensor_driver_control setting;
    setting.exposure.cnt = 1;
    setting.exposure.table[0].mode = 1;
    setting.exposure.table[0].exposure_line = shutter;
    setting.exposure.table[0].afe_gain = gain;
    job->front_end_data.sensor_setting = setting;

    /* Enqueue buffers */
    // enqueue
    ASSERT_GT(imgoFdPool1.size(), 0) << "imgo buffer fd pool is empty";
    struct DataInfo imgoData;
    pushNodeJob(round, imgoData, NODE_ID_MAIN_STREAM, imgoFdPool1, job,
                outputWidth, outputHeight);
    sensorPipe1->enque(*job, std::move(license));

    /* Stream on */
    // start sensor1 full
    sensorPipe1->start();

    // start sensor2 sensor-only
    sensorPipe2->startSensor();

    // sensor1 frame enque/deque
    for (i = 1; i < m_num_buffers; i++) {
      /* Dequeue buffers */
      // dequeue
      status = sensorPipe1->deque(*job);
      ASSERT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "deque fail";

      /* SOF event waiting */
      // listen to event
      SofEvent event;
      int64_t msg = 0;
      status = sensorPipe1->waitSof(msg, event);
      ASSERT_EQ(status, true) << "listen to event fail";

      // acquire request
      license = pipeMgr->acquire();

      round++;
      job = new SensorPipeJob(round);

      controlStep++;

      shutter = exposureControlBase + exposureControlStepValue * controlStep;
      gain = gainControlBase + gainControlStepValue * controlStep;

      setting.exposure.cnt = 1;
      setting.exposure.table[0].mode = 1;
      setting.exposure.table[0].exposure_line = shutter;
      setting.exposure.table[0].afe_gain = gain;
      job->front_end_data.sensor_setting = setting;

      struct DataInfo imgoData;
      pushNodeJob(round, imgoData, NODE_ID_MAIN_STREAM, imgoFdPool1, job,
                  outputWidth, outputHeight);
      sensorPipe1->enque(*job, std::move(license));
    }

    /* Dequeue buffers */
    // dequeue
    status = sensorPipe1->deque(*job);
    ASSERT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
        << "deque fail";

    // Configure sensor2(bypass sensor) without sensor1 stop,
    // switch to sensor2 only
    configCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    configPipelineDeploy2 = configCamsysDeploy->getPipeline();

    sensorInfo2.bypass = true;
    configPipelineDeploy2->setSensor(sensorInfo2);
    configPipelineDeploy2->setStream(streamInfos2);
    configPipelineDeploy2->setEngine(engineType);

    // acquire request
    license = pipeMgr->acquire();
    ASSERT_NE(license, nullptr) << "acquire request license error";

    configureStatus = pipeMgr->configure(configCamsysDeploy, license);

    for (auto& sts : configureStatus) {
      status = std::get<2>(sts.second);
      ASSERT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "deployment configure fail, sensor:" << sts.first;
    }

    // enque
    round = 0;
    job = new SensorPipeJob(round);

    // set sensor ctrl
    controlStep = 0;
    gainControlBase = 64;
    gainControlStepValue = 96 / 10;
    exposureControlBase = 20000;
    exposureControlStepValue = 6550 / 10;

    shutter = exposureControlBase + exposureControlStepValue * controlStep;
    gain = gainControlBase + gainControlStepValue * controlStep;

    setting.exposure.cnt = 1;
    setting.exposure.table[0].mode = 1;
    setting.exposure.table[0].exposure_line = shutter;
    setting.exposure.table[0].afe_gain = gain;
    job->front_end_data.sensor_setting = setting;

    /* Enqueue buffers */
    // enqueue
    ASSERT_GT(imgoFdPool2.size(), 0) << "imgo buffer fd pool is empty";
    pushNodeJob(round, imgoData, NODE_ID_MAIN_STREAM, imgoFdPool2, job,
                outputWidth, outputHeight);
    sensorPipe2->enque(*job, std::move(license));

    /* Stream on */
    // start sensor1 full
    sensorPipe2->start();

    // sensor2 frame enque/deque
    for (i = 1; i < m_num_buffers; i++) {
      /* Dequeue buffers */
      // dequeue
      status = sensorPipe2->deque(*job);
      ASSERT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "deque fail";

      /* SOF event waiting */
      // listen to event
      SofEvent event;
      int64_t msg = 0;
      status = sensorPipe2->waitSof(msg, event);
      ASSERT_EQ(status, true) << "listen to event fail";

      // acquire request
      license = pipeMgr->acquire();

      round++;
      job = new SensorPipeJob(round);

      controlStep++;

      shutter = exposureControlBase + exposureControlStepValue * controlStep;
      gain = gainControlBase + gainControlStepValue * controlStep;

      setting.exposure.cnt = 1;
      setting.exposure.table[0].mode = 1;
      setting.exposure.table[0].exposure_line = shutter;
      setting.exposure.table[0].afe_gain = gain;
      job->front_end_data.sensor_setting = setting;

      struct DataInfo imgoData;
      pushNodeJob(round, imgoData, NODE_ID_MAIN_STREAM, imgoFdPool2, job,
                  outputWidth, outputHeight);
      sensorPipe2->enque(*job, std::move(license));
    }

    sensorPipe1->stop();
    sensorPipeMgr->destroySensorPipe(sensorInfo1.id);

    /* Dequeue buffers */
    // dequeue
    status = sensorPipe2->deque(*job);
    ASSERT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
        << "deque fail";

    /* Stream off */
    // stop sensor1
    sensorPipe2->stop();
    sensorPipeMgr->destroySensorPipe(sensorInfo2.id);

    for (auto& buf : imgoMappedBufPool1) {
      if (buf) {
        LOGD("Free imgo va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }

    for (auto& buf : imgoMappedBufPool2) {
      if (buf) {
        LOGD("Free imgo va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }

    TimerStop();
    // pipestream shall be reused
  });
  main.detach();
  SetTimerTimeout(10000);
  pipeMgr->cleanInstance();
}

TEST_F(PipeMgrTest, SingleStreamWithSensor12OntheflySwitch) {
  /**
   * Full config sensor1
   * Complete-start sensor1
   * Deque all sensor1 buffer then not stop
   * Full config sensor2
   * Complete-Start sensor2
   */
  TimerStart();
  m_num_buffers = 4;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;
  std::thread main([=]() {
    int32_t status = (int32_t)isp7::EPipeMgr::NO_ERROR;
    int media_index;
    int i;

    // sensor 1
    int sensorWidth;
    int sensorHeight;
    int outputWidth;
    int outputHeight;

    std::unique_ptr<IRequestLicense> license;
    std::shared_ptr<ICamsysDeployment> camsysDeploy;
    std::shared_ptr<ICamsysDeployment> resultCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> pipelineDeploy1;
    std::shared_ptr<IPipelineDeployment> pipelineDeploy2;
    std::vector<int> imgoFdPool1;
    std::vector<int> imgoFdPool2;
    std::shared_ptr<ICamsysDeployment> configCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> configPipelineDeploy1;
    std::shared_ptr<IPipelineDeployment> configPipelineDeploy2;
    std::shared_ptr<ISensorPipe> sensorPipe1;
    std::shared_ptr<ISensorPipe> sensorPipe2;

    SensorInfo sensorInfo1;
    StreamInfo imgoInfo1;
    std::vector<StreamInfo> streamInfos1;

    SensorInfo sensorInfo2;
    StreamInfo imgoInfo2;
    std::vector<StreamInfo> streamInfos2;

    EngineType engineType;

    GetSensorSize(sensorWidth, sensorHeight);
    GetImgOutputSize(outputWidth, outputHeight);

    // config pipeline by the order:
    // 1. sensor
    // 2. dma output
    // 3. engine type constraint
    // 4. raw resource usage limit
    // 5. bin split on/off
    // 6. frz on/off
    std::shared_ptr<ICamsysDeploymentBuilder> camsysDeployBuilder =
        IPipeMgr::getInstance()->getDeploymentBuilder();

    camsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    // sensor 1
    sensorInfo1 = {
        .id = MAIN_CAM,
        .size.w = sensorWidth,
        .size.h = sensorHeight,
        .sensorMode = NORMAL,
        .sensorScenario = SENSOR_SCENARIO_ID_NORMAL_CAPTURE,
        .fps = 30,
    };

    imgoInfo1 = {
        .nodeId = NODE_ID_MAIN_STREAM,
        .size.w = outputWidth,
        .size.h = outputHeight,
        .imageFormat = eImgFmt_BAYER10_BGGR,
        .rawFormat = PURE_RAW,
        .pool.bufNum = m_num_buffers,
    };

    streamInfos1.push_back(imgoInfo1);

    engineType = RAW;

    pipelineDeploy1 = camsysDeploy->getPipeline();
    pipelineDeploy1->setSensor(sensorInfo1);
    pipelineDeploy1->setStream(streamInfos1);
    pipelineDeploy1->setEngine(engineType);

    camsysDeploy->dump();

    resultCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    IPipeMgr::PipelineDeployStatus buildStatus =
        pipeMgr->tryBuild(camsysDeploy, resultCamsysDeploy);

    for (auto& sts : buildStatus) {
      status = std::get<2>(sts.second);
      ASSERT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment build error, sensor:" << sts.first;
    }

    streamInfos1.clear();

    // check IMGO sizeimage and allocate dma buffer
    std::shared_ptr<IPipelineDeployment> pipe =
        resultCamsysDeploy->getPipeline(sensorInfo1.id);
    uint32_t imgo_buffer_size;
    sensorInfo1 = pipe->getSensorInfo();
    auto& resultInfos = pipe->getStreamInfo();

    std::vector<std::shared_ptr<mcam::IImageBuffer>> imgoMappedBufPool1;

    for (StreamInfo& info : resultInfos) {
      switch (info.nodeId) {
        case NODE_ID_MAIN_STREAM:
          // allocate imgo buffer
          if (prepareStreamBuf(testCaseName_, this, info, imgoFdPool1,
                               imgoMappedBufPool1, imgo_buffer_size) !=
              (int32_t)isp7::EPipeMgr::NO_ERROR)
            return;
          // put imgo info in streamInfos
          streamInfos1.push_back(info);
          break;
        default:
          break;
      }
    }

    configCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    // Configure sensor1(full)+sensor2(sensor only) then start sensor1 full +
    // sensor2 sensor-only
    // sensor1 (full)
    configPipelineDeploy1 = configCamsysDeploy->getPipeline();
    configPipelineDeploy1->setSensor(sensorInfo1);
    configPipelineDeploy1->setStream(streamInfos1);
    configPipelineDeploy1->setEngine(engineType);

    configCamsysDeploy->dump();
    IPipeMgr::PipelineDeployStatus configureStatus =
        pipeMgr->configure(configCamsysDeploy, nullptr);

    for (auto& sts : configureStatus) {
      status = std::get<2>(sts.second);
      ASSERT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "deployment configure fail, sensor:" << sts.first;
    }

    // check current camsys deployment
    camsysDeploy = pipeMgr->getCurrentDeployment();
    camsysDeploy->dump();

    // sensor1 start
    // create sensor pipe
    std::shared_ptr<ISensorPipeProvider> sensorPipeMgr =
        pipeMgr->getSensorPipeProvider();
    sensorPipe1 = sensorPipeMgr->createSensorPipe(sensorInfo1.id);
    ASSERT_NE(sensorPipe1, nullptr)
        << "create sensor pipe fail:" << sensorInfo1.id;

    // enque
    // acquire request
    license = pipeMgr->acquire();
    ASSERT_NE(license, nullptr) << "acquire request license error";

    int round = 0;
    SensorPipeJob* job = new SensorPipeJob(round);

    // set sensor ctrl
    int controlStep = 0;
    int gainControlBase = 64;
    int gainControlStepValue = 96 / 10;
    int exposureControlBase = 20000;
    int exposureControlStepValue = 6550 / 10;

    int shutter = exposureControlBase + exposureControlStepValue * controlStep;
    int gain = gainControlBase + gainControlStepValue * controlStep;

    mtk_sensor_driver_control setting;
    setting.exposure.cnt = 1;
    setting.exposure.table[0].mode = 1;
    setting.exposure.table[0].exposure_line = shutter;
    setting.exposure.table[0].afe_gain = gain;
    job->front_end_data.sensor_setting = setting;

    /* Enqueue buffers */
    // enqueue
    ASSERT_GT(imgoFdPool1.size(), 0) << "imgo buffer fd pool is empty";
    struct DataInfo imgoData;
    pushNodeJob(round, imgoData, NODE_ID_MAIN_STREAM, imgoFdPool1, job,
                outputWidth, outputHeight);
    sensorPipe1->enque(*job, std::move(license));

    /* Stream on */
    // start sensor1 full
    sensorPipe1->start();

    // sensor1 frame enque/deque
    for (i = 1; i < m_num_buffers; i++) {
      /* Dequeue buffers */
      // dequeue
      status = sensorPipe1->deque(*job);
      ASSERT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "deque fail";

      /* SOF event waiting */
      // listen to event
      SofEvent event;
      int64_t msg = 0;
      status = sensorPipe1->waitSof(msg, event);
      ASSERT_EQ(status, true) << "listen to event fail";

      // acquire request
      license = pipeMgr->acquire();

      round++;
      job = new SensorPipeJob(round);

      controlStep++;

      shutter = exposureControlBase + exposureControlStepValue * controlStep;
      gain = gainControlBase + gainControlStepValue * controlStep;

      setting.exposure.table[0].exposure_line = shutter;
      setting.exposure.table[0].afe_gain = gain;
      job->front_end_data.sensor_setting = setting;

      struct DataInfo imgoData;
      pushNodeJob(round, imgoData, NODE_ID_MAIN_STREAM, imgoFdPool1, job,
                  outputWidth, outputHeight);
      sensorPipe1->enque(*job, std::move(license));
    }

    /* Dequeue buffers */
    // dequeue
    status = sensorPipe1->deque(*job);
    ASSERT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
        << "deque fail";

    // Configure sensor2 without sensor1 stop,
    camsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    sensorInfo2 = {
        .id = SUB_CAM,
        .size.w = sensorWidth,
        .size.h = sensorHeight,
        .sensorMode = NORMAL,
        .sensorScenario = SENSOR_SCENARIO_ID_NORMAL_CAPTURE,
        .fps = 30,
    };

    imgoInfo2 = {
        .nodeId = NODE_ID_MAIN_STREAM,
        .size.w = outputWidth,
        .size.h = outputHeight,
        .imageFormat = eImgFmt_BAYER10_BGGR,
        .rawFormat = PURE_RAW,
        .pool.bufNum = m_num_buffers,
    };

    streamInfos2.push_back(imgoInfo2);

    pipelineDeploy2 = camsysDeploy->getPipeline();
    pipelineDeploy2->setSensor(sensorInfo2);
    pipelineDeploy2->setStream(streamInfos2);
    pipelineDeploy2->setEngine(engineType);

    resultCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    buildStatus = pipeMgr->tryBuild(camsysDeploy, resultCamsysDeploy);

    for (auto& sts : buildStatus) {
      status = std::get<2>(sts.second);
      ASSERT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment build error, sensor:" << sts.first;
    }

    streamInfos2.clear();

    pipe = resultCamsysDeploy->getPipeline(sensorInfo2.id);
    sensorInfo2 = pipe->getSensorInfo();
    auto& resultInfos2 = pipe->getStreamInfo();
    std::vector<std::shared_ptr<mcam::IImageBuffer>> imgoMappedBufPool2;

    for (StreamInfo& info : resultInfos2) {
      switch (info.nodeId) {
        case NODE_ID_MAIN_STREAM:
          // allocate imgo buffer
          if (prepareStreamBuf(testCaseName_, this, info, imgoFdPool2,
                               imgoMappedBufPool2, imgo_buffer_size) !=
              (int32_t)isp7::EPipeMgr::NO_ERROR)
            return;
          // put imgo info in streamInfos
          streamInfos2.push_back(info);
          break;
        default:
          break;
      }
    }
    configCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    // sensor2
    configPipelineDeploy2 = configCamsysDeploy->getPipeline();
    configPipelineDeploy2->setSensor(sensorInfo2);
    configPipelineDeploy2->setStream(streamInfos2);
    configPipelineDeploy2->setEngine(engineType);
    configCamsysDeploy->dump();

    // acquire request
    license = pipeMgr->acquire();
    ASSERT_NE(license, nullptr) << "acquire request license error";

    // switch request
    configureStatus = pipeMgr->configure(configCamsysDeploy, license);

    for (auto& sts : configureStatus) {
      status = std::get<2>(sts.second);
      ASSERT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "deployment configure fail, sensor:" << sts.first;
    }

    // check current camsys deployment
    camsysDeploy = pipeMgr->getCurrentDeployment();
    camsysDeploy->dump();

    sensorPipe2 = sensorPipeMgr->createSensorPipe(sensorInfo2.id);
    ASSERT_NE(sensorPipe2, nullptr)
        << "create sensor pipe fail:" << sensorInfo2.id;

    // enque
    round = 0;
    job = new SensorPipeJob(round);

    // set sensor ctrl
    controlStep = 0;
    gainControlBase = 64;
    gainControlStepValue = 96 / 10;
    exposureControlBase = 20000;
    exposureControlStepValue = 6550 / 10;

    shutter = exposureControlBase + exposureControlStepValue * controlStep;
    gain = gainControlBase + gainControlStepValue * controlStep;

    setting.exposure.table[0].exposure_line = shutter;
    setting.exposure.table[0].afe_gain = gain;
    job->front_end_data.sensor_setting = setting;

    /* Enqueue buffers */
    // enqueue
    ASSERT_GT(imgoFdPool2.size(), 0) << "imgo buffer fd pool is empty";
    pushNodeJob(round, imgoData, NODE_ID_MAIN_STREAM, imgoFdPool2, job,
                outputWidth, outputHeight);
    sensorPipe2->enque(*job, std::move(license));

    /* Stream on */
    // start sensor1 full
    sensorPipe2->start();

    // sensor2 frame enque/deque
    for (i = 1; i < m_num_buffers; i++) {
      /* Dequeue buffers */
      // dequeue
      status = sensorPipe2->deque(*job);
      ASSERT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "deque fail";

      /* SOF event waiting */
      // listen to event
      SofEvent event;
      int64_t msg = 0;
      status = sensorPipe2->waitSof(msg, event);
      ASSERT_EQ(status, true) << "listen to event fail";

      // acquire request
      license = pipeMgr->acquire();

      round++;
      job = new SensorPipeJob(round);

      controlStep++;

      shutter = exposureControlBase + exposureControlStepValue * controlStep;
      gain = gainControlBase + gainControlStepValue * controlStep;

      setting.exposure.table[0].exposure_line = shutter;
      setting.exposure.table[0].afe_gain = gain;
      job->front_end_data.sensor_setting = setting;

      struct DataInfo imgoData;
      pushNodeJob(round, imgoData, NODE_ID_MAIN_STREAM, imgoFdPool2, job,
                  outputWidth, outputHeight);
      sensorPipe2->enque(*job, std::move(license));
    }

    // try to stop camsys and can't affect sensor2
    sensorPipe1->stop();
    sensorPipeMgr->destroySensorPipe(sensorInfo1.id);

    /* Dequeue buffers */
    // dequeue
    status = sensorPipe2->deque(*job);
    ASSERT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
        << "deque fail";

    /* Stream off */
    // stop sensor1
    sensorPipe2->stop();
    sensorPipeMgr->destroySensorPipe(sensorInfo2.id);

    for (auto& buf : imgoMappedBufPool1) {
      if (buf) {
        LOGD("Free imgo va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }

    for (auto& buf : imgoMappedBufPool2) {
      if (buf) {
        LOGD("Free imgo va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }

    TimerStop();
    // pipestream shall be reused
  });
  main.detach();
  SetTimerTimeout(10000);
  pipeMgr->cleanInstance();
}

TEST_F(PipeMgrTest, SingleStreamWithSensor1SensorModeSeamlessSwitch) {
  TimerStart();
  m_num_buffers = 4;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;

  std::thread main([=]() {
    int32_t status = (int32_t)isp7::EPipeMgr::NO_ERROR;
    int media_index;
    int i;
    MSize sensorSize;

    std::vector<int> imgoFdPool;
    std::unique_ptr<IRequestLicense> license;
    std::shared_ptr<ICamsysDeployment> camsysDeploy;
    std::shared_ptr<ICamsysDeployment> resultCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> pipelineDeploy;
    std::shared_ptr<ICamsysDeployment> configCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> configPipelineDeploy;
    std::shared_ptr<ISensorPipe> sensorPipe;

    SensorInfo sensorInfo;
    std::vector<StreamInfo> streamInfos;
    StreamInfo imgoInfo;
    EngineType engineType;

    // config pipeline by the order:
    // 1. sensor
    // 2. dma output
    // 3. engine type constraint
    // 4. raw resource usage limit
    // 5. bin split on/off
    // 6. frz on/off
    std::shared_ptr<ICamsysDeploymentBuilder> camsysDeployBuilder =
        IPipeMgr::getInstance()->getDeploymentBuilder();

    camsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    // TODO(MTK): test all available sensors
    sensorInfo.id = SensorId::MAIN_CAM;
    sensorInfo.sensorMode = NORMAL;
    sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_NORMAL_PREVIEW;
    ASSERT_TRUE(GetSensorSize(
      isp7::SensorId(sensorInfo.id),
      SENSOR_SCENARIO_ID_ENUM(sensorInfo.sensorScenario),
      sensorInfo.size));
    sensorInfo.fps = 30;

    const float aspectRatio =
      sensorInfo.size.w / static_cast<float>(sensorInfo.size.h);

    LOGD("size(%dx%d) sensorMode(%u) aspectRatio(%.2f)",
      sensorInfo.size.w, sensorInfo.size.h,
      sensorInfo.sensorMode, aspectRatio);

    imgoInfo.nodeId = NODE_ID_MAIN_STREAM;
    imgoInfo.size.w = sensorInfo.size.w;
    imgoInfo.size.h = sensorInfo.size.h;
    imgoInfo.imageFormat = eImgFmt_BAYER10_BGGR;
    imgoInfo.rawFormat = PURE_RAW;
    imgoInfo.pool.bufNum = m_num_buffers;
    streamInfos.push_back(imgoInfo);
    engineType = RAW;

    pipelineDeploy = camsysDeploy->getPipeline();
    pipelineDeploy->setSensor(sensorInfo);
    pipelineDeploy->setStream(streamInfos);
    pipelineDeploy->setEngine(engineType);

    resultCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    IPipeMgr::PipelineDeployStatus buildStatus =
        pipeMgr->tryBuild(camsysDeploy, resultCamsysDeploy);
    status = std::get<2>(buildStatus.begin()->second);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment build error";
      TimerStop();
      return;
    }

    streamInfos.clear();

    // check IMGO sizeimage and allocate dma buffer
    std::shared_ptr<IPipelineDeployment> pipe =
        resultCamsysDeploy->getPipeline(sensorInfo.id);
    sensorInfo = pipe->getSensorInfo();
    auto& resultInfos = pipe->getStreamInfo();
    uint32_t imgo_buffer_size;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> imgoMappedBufPool;

    for (StreamInfo& info : resultInfos) {
      LOGD("result streamInfo: node(%d) size(%dx%d)",
        info.nodeId, info.size.w, info.size.h);
      const auto bufferName = std::to_string(info.nodeId);
      switch (info.nodeId) {
        case NODE_ID_MAIN_STREAM:
          // allocate imgo buffer
          if (prepareStreamBuf(testCaseName_, this, info, imgoFdPool,
                               imgoMappedBufPool, imgo_buffer_size) !=
              (int32_t)isp7::EPipeMgr::NO_ERROR)
            return;
          // put imgo info in streamInfos
          streamInfos.push_back(info);
          break;
        default:
          break;
      }
    }

    configCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    configPipelineDeploy = configCamsysDeploy->getPipeline();

    configPipelineDeploy->setSensor(sensorInfo);
    configPipelineDeploy->setStream(streamInfos);
    configPipelineDeploy->setEngine(engineType);

    IPipeMgr::PipelineDeployStatus configureStatus =
        pipeMgr->configure(configCamsysDeploy, license);
    status = std::get<2>(configureStatus.begin()->second);
    if (status != (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment configure";
      TimerStop();
      return;
    }

    // acquire request
    license = pipeMgr->acquire();
    if (license == nullptr) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "acquire request license error";
      TimerStop();
      return;
    }

    // check current camsys deployment
    camsysDeploy = pipeMgr->getCurrentDeployment();
    camsysDeploy->dump();

    std::shared_ptr<ISensorPipeProvider> sensorPipeMgr =
        pipeMgr->getSensorPipeProvider();

    // create sensor pipe
    sensorPipe = sensorPipeMgr->createSensorPipe(sensorInfo.id);
    if (sensorPipe == NULL) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "create sensor pipe fail:" << sensorInfo.id;
      TimerStop();
      return;
    }

    // create SensorJob
    std::unique_ptr<SensorPipeJob> job;

    // set sensor ctrl
    const int gainControlBase = 64;
    const int gainControlStepValue = 96 / 10;
    const int exposureControlBase = 20000;
    const int exposureControlStepValue = 6550 / 10;
    int round = 0;
    int controlStep = 0;

    /* Stream on */
    // start
    sensorPipe->start();

    for (i = 0; i < m_num_buffers; ++i) {
      job.reset(new SensorPipeJob(round));

      int shutter =
        exposureControlBase + exposureControlStepValue * controlStep;
      int gain = gainControlBase + gainControlStepValue * controlStep;

      job->front_end_data.sensor_setting.exposure.cnt = 1;
      job->front_end_data.sensor_setting.exposure.table[0].mode = 1;
      job->front_end_data.sensor_setting.exposure.table[0].exposure_line =
          shutter;
      job->front_end_data.sensor_setting.exposure.table[0].afe_gain = gain;
      job->front_end_data.sensor_setting.sensor_scenario = i;

      ASSERT_GT(imgoFdPool.size(), 0) << "imgo buffer fd pool is empty";
      struct DataInfo imgoData = {
          .id = NODE_ID_MAIN_STREAM,
          .fd = imgoFdPool.at(round),
      };
      job->node_data.push_back(imgoData);
      sensorPipe->enque(*job, std::move(license));

      status = sensorPipe->deque(*job);
      if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
        EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "deque fail";
        TimerStop();
        return;
      }

      SofEvent event;
      int64_t msg = 0;
      status = sensorPipe->waitSof(msg, event);
      if (status != true) {
        EXPECT_EQ(status, true) << "listen to event fail";
        TimerStop();
        return;
      }

      license = pipeMgr->acquire();

      ++round;
      ++controlStep;
    }

    /* Stream off */
    // stop
    sensorPipe->stop();
    sensorPipeMgr->destroySensorPipe(sensorInfo.id);

    /* ION buffer post process */
    // free ION buffer
    for (auto& buf : imgoMappedBufPool) {
      if (buf) {
        LOGD("Free imgo va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // case end
    TimerStop();
  });
  main.detach();
  SetTimerTimeout(8000);
}

TEST_F(PipeMgrTest, SingleStreamWithSensor12OntheflyForceSwitch) {
  /**
   * (Not pass yet)
   * Full config sensor1
   * Complete-start sensor1
   * Deque all sensor1 buffer except last 1
   * Switch by full config sensor2
   * Complete-Start sensor2
   */
  TimerStart();
  m_num_buffers = 4;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;
  std::thread main([=]() {
    int32_t status = (int32_t)isp7::EPipeMgr::NO_ERROR;
    int media_index;
    int i;

    // sensor 1
    int sensorWidth;
    int sensorHeight;
    int outputWidth;
    int outputHeight;

    std::unique_ptr<IRequestLicense> license;
    std::shared_ptr<ICamsysDeployment> camsysDeploy;
    std::shared_ptr<ICamsysDeployment> resultCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> pipelineDeploy1;
    std::shared_ptr<IPipelineDeployment> pipelineDeploy2;
    std::vector<int> imgoFdPool1;
    std::vector<int> imgoFdPool2;
    std::shared_ptr<ICamsysDeployment> configCamsysDeploy;
    std::shared_ptr<ICamsysDeployment> configCamsysDeploy2;
    std::shared_ptr<IPipelineDeployment> configPipelineDeploy1;
    std::shared_ptr<IPipelineDeployment> configPipelineDeploy2;
    std::shared_ptr<ISensorPipe> sensorPipe1;
    std::shared_ptr<ISensorPipe> sensorPipe2;

    SensorInfo sensorInfo1;
    StreamInfo imgoInfo1;
    std::vector<StreamInfo> streamInfos1;

    SensorInfo sensorInfo2;
    StreamInfo imgoInfo2;
    std::vector<StreamInfo> streamInfos2;

    EngineType engineType;

    GetSensorSize(sensorWidth, sensorHeight);
    GetImgOutputSize(outputWidth, outputHeight);

    // config pipeline by the order:
    // 1. sensor
    // 2. dma output
    // 3. engine type constraint
    // 4. raw resource usage limit
    // 5. bin split on/off
    // 6. frz on/off
    std::shared_ptr<ICamsysDeploymentBuilder> camsysDeployBuilder =
        IPipeMgr::getInstance()->getDeploymentBuilder();

    camsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    // sensor 1
    sensorInfo1 = {
        .id = MAIN_CAM,
        .size.w = sensorWidth,
        .size.h = sensorHeight,
        .sensorMode = NORMAL,
        .sensorScenario = SENSOR_SCENARIO_ID_NORMAL_CAPTURE,
        .fps = 30,
    };

    imgoInfo1 = {
        .nodeId = NODE_ID_MAIN_STREAM,
        .size.w = outputWidth,
        .size.h = outputHeight,
        .imageFormat = eImgFmt_BAYER10_BGGR,
        .rawFormat = PURE_RAW,
        .pool.bufNum = m_num_buffers,
    };

    streamInfos1.push_back(imgoInfo1);

    engineType = RAW;

    pipelineDeploy1 = camsysDeploy->getPipeline();
    pipelineDeploy1->setSensor(sensorInfo1);
    pipelineDeploy1->setStream(streamInfos1);
    pipelineDeploy1->setEngine(engineType);

    camsysDeploy->dump();

    resultCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    IPipeMgr::PipelineDeployStatus buildStatus =
        pipeMgr->tryBuild(camsysDeploy, resultCamsysDeploy);

    for (auto& sts : buildStatus) {
      status = std::get<2>(sts.second);
      ASSERT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment build error, sensor:" << sts.first;
    }

    streamInfos1.clear();

    // check IMGO sizeimage and allocate dma buffer
    std::shared_ptr<IPipelineDeployment> pipe =
        resultCamsysDeploy->getPipeline(sensorInfo1.id);
    sensorInfo1 = pipe->getSensorInfo();
    auto& resultInfos = pipe->getStreamInfo();
    uint32_t imgo_buffer_size;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> imgoMappedBufPool1;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> imgoMappedBufPool2;

    for (StreamInfo& info : resultInfos) {
      switch (info.nodeId) {
        case NODE_ID_MAIN_STREAM:
          // allocate imgo buffer
          if (prepareStreamBuf(testCaseName_, this, info, imgoFdPool1,
                               imgoMappedBufPool1, imgo_buffer_size) !=
              (int32_t)isp7::EPipeMgr::NO_ERROR)
            return;
          // put imgo info in streamInfos
          streamInfos1.push_back(info);
          break;
        default:
          break;
      }
    }

    configCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    // Configure sensor1(full)+sensor2(sensor only) then start sensor1 full +
    // sensor2 sensor-only
    // sensor1 (full)
    configPipelineDeploy1 = configCamsysDeploy->getPipeline();
    configPipelineDeploy1->setSensor(sensorInfo1);
    configPipelineDeploy1->setStream(streamInfos1);
    configPipelineDeploy1->setEngine(engineType);

    configCamsysDeploy->dump();
    IPipeMgr::PipelineDeployStatus configureStatus =
        pipeMgr->configure(configCamsysDeploy, nullptr);

    for (auto& sts : configureStatus) {
      status = std::get<2>(sts.second);
      ASSERT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "deployment configure fail, sensor:" << sts.first;
    }

    // check current camsys deployment
    camsysDeploy = pipeMgr->getCurrentDeployment();
    camsysDeploy->dump();

    // Configure sensor2 without sensor1 stop,
    {
      std::shared_ptr<ICamsysDeployment> camsysDeploy2;
      camsysDeploy2 = camsysDeployBuilder->createCamsysDeployment();

      sensorInfo2 = {
          .id = SUB_CAM,
          .size.w = sensorWidth,
          .size.h = sensorHeight,
          .sensorMode = NORMAL,
          .sensorScenario = SENSOR_SCENARIO_ID_NORMAL_CAPTURE,
          .fps = 30,
      };

      imgoInfo2 = {
          .nodeId = NODE_ID_MAIN_STREAM,
          .size.w = outputWidth,
          .size.h = outputHeight,
          .imageFormat = eImgFmt_BAYER10_BGGR,
          .rawFormat = PURE_RAW,
          .pool.bufNum = m_num_buffers,
      };

      streamInfos2.push_back(imgoInfo2);

      pipelineDeploy2 = camsysDeploy2->getPipeline();
      pipelineDeploy2->setSensor(sensorInfo2);
      pipelineDeploy2->setStream(streamInfos2);
      pipelineDeploy2->setEngine(engineType);

      resultCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();

      buildStatus = pipeMgr->tryBuild(camsysDeploy2, resultCamsysDeploy);

      for (auto& sts : buildStatus) {
        status = std::get<2>(sts.second);
        ASSERT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "camsys deployment build error, sensor:" << sts.first;
      }

      streamInfos2.clear();

      pipe = resultCamsysDeploy->getPipeline(sensorInfo2.id);
      sensorInfo2 = pipe->getSensorInfo();
      auto& resultInfos2 = pipe->getStreamInfo();

      for (StreamInfo& info : resultInfos2) {
        switch (info.nodeId) {
          case NODE_ID_MAIN_STREAM:
            // allocate imgo buffer
            if (prepareStreamBuf(testCaseName_, this, info, imgoFdPool2,
                                 imgoMappedBufPool2, imgo_buffer_size) !=
                (int32_t)isp7::EPipeMgr::NO_ERROR)
              return;
            // put imgo info in streamInfos
            streamInfos2.push_back(info);
            break;
          default:
            break;
        }
      }
      std::shared_ptr<ICamsysDeployment> configCamsysDeploy12;
      configCamsysDeploy12 = camsysDeployBuilder->createCamsysDeployment();

      // keep sensor1 deployment
      configPipelineDeploy1 = configCamsysDeploy12->getPipeline();
      configPipelineDeploy1->setSensor(sensorInfo1);
      configPipelineDeploy1->setStream(streamInfos1);
      configPipelineDeploy1->setEngine(engineType);
      configPipelineDeploy1->keep();

      // sensor2 config sensor only
      configPipelineDeploy2 = configCamsysDeploy12->getPipeline();
      configPipelineDeploy2->setSensor(sensorInfo2);
      configCamsysDeploy12->dump();

      configureStatus = pipeMgr->configure(configCamsysDeploy12, nullptr);
      for (auto& sts : configureStatus) {
        status = std::get<2>(sts.second);
        ASSERT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "deployment configure fail, sensor:" << sts.first;
      }
    }
    // sensor1 start
    // create sensor pipe
    std::shared_ptr<ISensorPipeProvider> sensorPipeMgr =
        pipeMgr->getSensorPipeProvider();
    sensorPipe1 = sensorPipeMgr->createSensorPipe(sensorInfo1.id);
    ASSERT_NE(sensorPipe1, nullptr)
        << "create sensor pipe fail:" << sensorInfo1.id;

    // enque
    // acquire request
    license = pipeMgr->acquire();
    ASSERT_NE(license, nullptr) << "acquire request license error";

    int round = 0;
    SensorPipeJob* job = new SensorPipeJob(round);

    // set sensor ctrl
    int controlStep = 0;
    int gainControlBase = 64;
    int gainControlStepValue = 96;
    int exposureControlBase = 20000;
    int exposureControlStepValue = 6550;

    int shutter = exposureControlBase + exposureControlStepValue * controlStep;
    int gain = gainControlBase + gainControlStepValue * controlStep;

    mtk_sensor_driver_control setting;
    setting.exposure.cnt = 1;
    setting.exposure.table[0].mode = 1;
    setting.exposure.table[0].exposure_line = shutter;
    setting.exposure.table[0].afe_gain = gain;
    job->front_end_data.sensor_setting = setting;

    /* Enqueue buffers */
    // enqueue
    ASSERT_GT(imgoFdPool1.size(), 0) << "imgo buffer fd pool is empty";
    struct DataInfo imgoData;
    pushNodeJob(round, imgoData, NODE_ID_MAIN_STREAM, imgoFdPool1, job,
                outputWidth, outputHeight);
    sensorPipe1->enque(*job, std::move(license));

    /* Stream on */
    // start sensor1 full
    sensorPipe1->start();

    std::unique_ptr<IRequestLicense> reqlicense;
    // sensor1 frame enque/deque
    for (i = 1; i < m_num_buffers; i++) {
      /* Dequeue buffers */
      // dequeue
      status = sensorPipe1->deque(*job);
      if (i == 1)
        ASSERT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "deque fail";

      /* SOF event waiting */
      // listen to event
      SofEvent event;
      int64_t msg = 0;
      status = sensorPipe1->waitSof(msg, event);
      ASSERT_EQ(status, true) << "listen to event fail";

      // acquire request
      license = pipeMgr->acquire();

      round++;
      job = new SensorPipeJob(round);

      controlStep++;

      shutter = exposureControlBase + exposureControlStepValue * controlStep;
      gain = gainControlBase + gainControlStepValue * controlStep;

      setting.exposure.table[0].exposure_line = shutter;
      setting.exposure.table[0].afe_gain = gain;
      job->front_end_data.sensor_setting = setting;

      pushNodeJob(round, imgoData, NODE_ID_MAIN_STREAM, imgoFdPool1, job,
                  outputWidth, outputHeight);

      sensorPipe1->enque(*job, std::move(license));

      // switch request
      if (i == 1) {
        /* Stream on sensor 2 */
        sensorPipe2 = sensorPipeMgr->createSensorPipe(sensorInfo2.id);
        ASSERT_NE(sensorPipe2, nullptr)
            << "create sensor pipe fail:" << sensorInfo2.id;

        // prior set sensor exposure
        setting.exposure.table[0].exposure_line = shutter;
        setting.exposure.table[0].afe_gain = gain;
        status = sensorPipe2->setSensorControl(setting);

        // start sensor2
        // TODO(multicam): config sensor
        sensorPipe2->startSensor();

        // acquire request
        reqlicense = pipeMgr->acquire();
        ASSERT_NE(reqlicense, nullptr) << "acquire request license error";

        configCamsysDeploy2 = camsysDeployBuilder->createCamsysDeployment();
        configPipelineDeploy2 = configCamsysDeploy2->getPipeline();

        // sensor2 sensor is configured before, bypass
        sensorInfo2.bypass = true;
        configPipelineDeploy2->setSensor(sensorInfo2);
        configPipelineDeploy2->setStream(streamInfos2);
        configPipelineDeploy2->setEngine(engineType);
        configureStatus = pipeMgr->configure(configCamsysDeploy2, reqlicense);

        for (auto& sts : configureStatus) {
          status = std::get<2>(sts.second);
          ASSERT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
              << "deployment configure fail, sensor:" << sts.first;
        }
      }
    }

    /* Dequeue buffers */
    // dequeue
    status = sensorPipe1->deque(*job);
    ASSERT_EQ(status, (int32_t)EPipeMgr::NO_OPERATION)
        << "shall deque fail";

    // check current camsys deployment
    camsysDeploy = pipeMgr->getCurrentDeployment();
    camsysDeploy->dump();

    // start sensor2 full
    sensorPipe2->start();

    // enque
    round = 0;
    SensorPipeJob* job2 = new SensorPipeJob(round);

    // set sensor ctrl
    controlStep = 0;
    gainControlBase = 64;
    gainControlStepValue = 96 / 10;
    exposureControlBase = 20000;
    exposureControlStepValue = 6550 / 10;

    shutter = exposureControlBase + exposureControlStepValue * controlStep;
    gain = gainControlBase + gainControlStepValue * controlStep;

    setting.exposure.table[0].exposure_line = shutter;
    setting.exposure.table[0].afe_gain = gain;
    job2->front_end_data.sensor_setting = setting;

    /* Enqueue buffers */
    // enqueue
    ASSERT_GT(imgoFdPool2.size(), 0) << "imgo buffer fd pool is empty";
    pushNodeJob(round, imgoData, NODE_ID_MAIN_STREAM, imgoFdPool2, job2,
                outputWidth, outputHeight);

    sensorPipe2->enque(*job2, std::move(reqlicense));

    // sensor2 frame enque/deque
    for (i = 1; i < m_num_buffers; i++) {
      /* Dequeue buffers */
      // dequeue
      status = sensorPipe2->deque(*job2);
      ASSERT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "deque fail";

      /* SOF event waiting */
      // listen to event
      SofEvent event;
      int64_t msg = 0;
      status = sensorPipe2->waitSof(msg, event);
      ASSERT_EQ(status, true) << "listen to event fail";

      // acquire request
      reqlicense = pipeMgr->acquire();

      round++;
      job2 = new SensorPipeJob(round);

      controlStep++;

      shutter = exposureControlBase + exposureControlStepValue * controlStep;
      gain = gainControlBase + gainControlStepValue * controlStep;

      setting.exposure.table[0].exposure_line = shutter;
      setting.exposure.table[0].afe_gain = gain;
      job2->front_end_data.sensor_setting = setting;

      struct DataInfo imgoData;
      pushNodeJob(round, imgoData, NODE_ID_MAIN_STREAM, imgoFdPool2, job2,
                  outputWidth, outputHeight);
      sensorPipe2->enque(*job2, std::move(reqlicense));
    }

    // try to stop camsys and can't affect sensor2
    sensorPipe1->stop();
    sensorPipeMgr->destroySensorPipe(sensorInfo1.id);

    /* Dequeue buffers */
    // dequeue
    status = sensorPipe2->deque(*job2);
    ASSERT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
        << "deque fail";

    /* Stream off */
    // stop sensor1
    sensorPipe2->stop();
    sensorPipeMgr->destroySensorPipe(sensorInfo2.id);

    for (auto& buf : imgoMappedBufPool1) {
      if (buf) {
        LOGD("Free imgo va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }

    for (auto& buf : imgoMappedBufPool2) {
      if (buf) {
        LOGD("Free imgo va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }

    TimerStop();
    // pipestream shall be reused
  });
  main.detach();
  SetTimerTimeout(10000);
  pipeMgr->cleanInstance();
}

TEST_F(PipeMgrTest, SingleStreamWithSensor1MStream) {
  TimerStart();
  m_num_buffers = 4;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;

  std::thread main([=]() {
    int32_t status = (int32_t)isp7::EPipeMgr::NO_ERROR;
    int media_index;
    int i;
    int sensorWidth;
    int sensorHeight;
    int outputWidth;
    int outputHeight;

    std::vector<int> imgoFdPool;
    std::unique_ptr<IRequestLicense> license;
    std::shared_ptr<ICamsysDeployment> camsysDeploy;
    std::shared_ptr<ICamsysDeployment> resultCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> pipelineDeploy;
    std::shared_ptr<ICamsysDeployment> configCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> configPipelineDeploy;
    std::shared_ptr<ISensorPipe> sensorPipe;

    SensorInfo sensorInfo;
    std::vector<StreamInfo> streamInfos;
    StreamInfo imgoInfo;
    EngineType engineType;

    // GetMstreamSensorSize(sensorWidth, sensorHeight);
    // GetMstreamSensorSize(outputWidth, outputHeight);

    // config pipeline by the order:
    // 1. sensor
    // 2. dma output
    // 3. engine type constraint
    // 4. raw resource usage limit
    // 5. bin split on/off
    // 6. frz on/off
    std::shared_ptr<ICamsysDeploymentBuilder> camsysDeployBuilder =
        IPipeMgr::getInstance()->getDeploymentBuilder();

    camsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    sensorInfo.id = MAIN_CAM;
    sensorInfo.sensorMode = NORMAL;

    // sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_HIGHSPEED_VIDEO;
    // sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_CUSTOM2; // imx586
    // sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_CUSTOM3;  // imx334
    sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_NORMAL_PREVIEW;  // ov48b
    ASSERT_TRUE(GetSensorSize(
        isp7::SensorId(sensorInfo.id),
        SENSOR_SCENARIO_ID_ENUM(sensorInfo.sensorScenario), sensorInfo.size));
    sensorInfo.fps = 60;
    sensorInfo.mstreamMode = MSTREAM_ORIENT_NE_SE;

    setStreamInfo(imgoInfo, NODE_ID_MAIN_STREAM, sensorInfo.size.w,
                  sensorInfo.size.h, eImgFmt_BAYER10_BGGR, PURE_RAW,
                  m_num_buffers);
    streamInfos.push_back(imgoInfo);
    engineType = RAW;

    pipelineDeploy = camsysDeploy->getPipeline();
    pipelineDeploy->setSensor(sensorInfo);
    pipelineDeploy->setStream(streamInfos);
    pipelineDeploy->setEngine(engineType);

    resultCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    IPipeMgr::PipelineDeployStatus buildStatus =
        pipeMgr->tryBuild(camsysDeploy, resultCamsysDeploy);
    status = std::get<2>(buildStatus.begin()->second);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment build error";
      TimerStop();
      return;
    }

    streamInfos.clear();

    // check IMGO sizeimage and allocate dma buffer
    std::shared_ptr<IPipelineDeployment> pipe =
        resultCamsysDeploy->getPipeline(sensorInfo.id);
    sensorInfo = pipe->getSensorInfo();
    auto& resultInfos = pipe->getStreamInfo();
    std::vector<std::shared_ptr<mcam::IImageBuffer>> imgoMappedBufPool;

    for (StreamInfo& info : resultInfos) {
      switch (info.nodeId) {
        case NODE_ID_MAIN_STREAM: {
          // allocate imgo buffer
          uint32_t imgo_buffer_size = info.sizeImage;
          info.size = sensorInfo.size;  // align with sensor size
          if (prepareStreamBuf(testCaseName_, this, info, imgoFdPool,
                               imgoMappedBufPool, imgo_buffer_size) !=
              (int32_t)isp7::EPipeMgr::NO_ERROR)
            return;
          // put imgo info in streamInfos
          streamInfos.push_back(info);
          break;
        }
        default:
          break;
      }
    }

    std::shared_ptr<ISensorPipeProvider> sensorPipeMgr =
        pipeMgr->getSensorPipeProvider();

    // create sensor pipe
    sensorPipe = sensorPipeMgr->createSensorPipe(sensorInfo.id);
    if (sensorPipe == NULL) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "create sensor pipe fail:" << sensorInfo.id;
      TimerStop();
      return;
    }

    // set sensor ctrl
    int controlStep = 0;
    int gainControlBase = 64;
    int gainControlStepValue = 96 / 10;
    int exposureControlBase = 20000;
    int exposureControlStepValue = 6550 / 10;
    int shutter = exposureControlBase + exposureControlStepValue * controlStep;
    int gain = gainControlBase + gainControlStepValue * controlStep;

    struct mtk_sensor_driver_control setting;

    setting.exposure.cnt = 1;
    setting.exposure.table[0].mode = 1;
    setting.exposure.table[0].exposure_line = shutter;
    setting.exposure.table[0].afe_gain = gain;

    sensorPipe->setSensorControl(setting);

    configCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    configPipelineDeploy = configCamsysDeploy->getPipeline();

    configPipelineDeploy->setSensor(sensorInfo);
    configPipelineDeploy->setStream(streamInfos);
    configPipelineDeploy->setEngine(engineType);

    IPipeMgr::PipelineDeployStatus configureStatus =
        pipeMgr->configure(configCamsysDeploy, license);
    status = std::get<2>(configureStatus.begin()->second);
    if (status != (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment configure";
      TimerStop();
      return;
    }

    /* Stream on */
    // start
    sensorPipe->start();

    // acquire request
    license = pipeMgr->acquire();
    if (license == nullptr) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "acquire request license error";
      TimerStop();
      return;
    }

    // check current camsys deployment
    camsysDeploy = pipeMgr->getCurrentDeployment();
    camsysDeploy->dump();

    int round = 0;
    SensorPipeJob* job = new SensorPipeJob(round);

    job->front_end_data.sensor_setting.exposure.cnt = 2;
    job->front_end_data.sensor_setting.exposure.table[0].mode = 1;
    job->front_end_data.sensor_setting.exposure.table[0].exposure_line =
        shutter;
    job->front_end_data.sensor_setting.exposure.table[0].afe_gain = gain;
    job->front_end_data.sensor_setting.exposure.table[1].mode = 1;
    job->front_end_data.sensor_setting.exposure.table[1].exposure_line =
        shutter + exposureControlStepValue;
    job->front_end_data.sensor_setting.exposure.table[1].afe_gain =
        gain + gainControlStepValue;

    /* Enqueue buffers */
    // enqueue
    ASSERT_GT(imgoFdPool.size(), 0) << "imgo buffer fd pool is empty";
    struct DataInfo imgoData = {
        .id = NODE_ID_MAIN_STREAM,
        .fd = imgoFdPool.at(0),
    };
    job->node_data.push_back(imgoData);
    job->node_data.push_back(imgoData);
    sensorPipe->enque(*job, std::move(license));

    // for (i = 1; i < 100; i++) {
    for (i = 1; i < m_num_buffers; i++) {
      /* Dequeue buffers */
      // dequeue
      status = sensorPipe->deque(*job);
      if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
        EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "deque fail";
        TimerStop();
        return;
      }

      /* SOF event waiting */
      // listen to event
      SofEvent event;
      int64_t msg = 0;
      status = sensorPipe->waitSof(msg, event);
      if (status != true) {
        EXPECT_EQ(status, true) << "listen to event fail";
        TimerStop();
        return;
      }

      // acquire request
      license = pipeMgr->acquire();

      round++;
      job = new SensorPipeJob(round);

      controlStep++;

      shutter = exposureControlBase + exposureControlStepValue * controlStep;
      gain = gainControlBase + gainControlStepValue * controlStep;

      job->front_end_data.sensor_setting.exposure.cnt = 2;
      job->front_end_data.sensor_setting.exposure.table[0].mode = 1;
      job->front_end_data.sensor_setting.exposure.table[0].exposure_line =
          shutter;
      job->front_end_data.sensor_setting.exposure.table[0].afe_gain = gain;
      job->front_end_data.sensor_setting.exposure.table[1].mode = 1;
      job->front_end_data.sensor_setting.exposure.table[1].exposure_line =
          shutter + exposureControlStepValue;
      job->front_end_data.sensor_setting.exposure.table[1].afe_gain =
          gain + gainControlStepValue;

      struct DataInfo imgoData = {
          .id = NODE_ID_MAIN_STREAM,
          .fd = imgoFdPool.at(0),
      };
      job->node_data.push_back(imgoData);
      job->node_data.push_back(imgoData);
      sensorPipe->enque(*job, std::move(license));
    }

    /* Dequeue buffers */
    // dequeue
    status = sensorPipe->deque(*job);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "deque fail";
      TimerStop();
      return;
    }

    /* Stream off */
    // stop
    sensorPipe->stop();
    sensorPipeMgr->destroySensorPipe(sensorInfo.id);

    /* ION buffer post process */
    // free ION buffer
    for (auto& buf : imgoMappedBufPool) {
      if (buf) {
        LOGD("Free imgo va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // case end
    TimerStop();
  });
  main.detach();
  SetTimerTimeout(200000);
  pipeMgr->cleanInstance();
}

TEST_F(PipeMgrTest, SingleStreamWithSensor1MStreamSeamlessSwitch) {
  TimerStart();
  m_num_buffers = 4;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;

  std::thread main([=]() {
    int32_t status = (int32_t)isp7::EPipeMgr::NO_ERROR;
    int media_index;
    int i;
    int sensorWidth;
    int sensorHeight;
    int outputWidth;
    int outputHeight;

    std::vector<int> imgoFdPool;
    std::unique_ptr<IRequestLicense> license;
    std::shared_ptr<ICamsysDeployment> camsysDeploy;
    std::shared_ptr<ICamsysDeployment> resultCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> pipelineDeploy;
    std::shared_ptr<ICamsysDeployment> configCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> configPipelineDeploy;
    std::shared_ptr<ISensorPipe> sensorPipe;

    SensorInfo sensorInfo;
    std::vector<StreamInfo> streamInfos;
    StreamInfo imgoInfo;
    EngineType engineType;

    GetMstreamSensorSize(sensorWidth, sensorHeight);
    GetMstreamSensorSize(outputWidth, outputHeight);

    // config pipeline by the order:
    // 1. sensor
    // 2. dma output
    // 3. engine type constraint
    // 4. raw resource usage limit
    // 5. bin split on/off
    // 6. frz on/off
    std::shared_ptr<ICamsysDeploymentBuilder> camsysDeployBuilder =
        IPipeMgr::getInstance()->getDeploymentBuilder();

    camsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    sensorInfo.id = MAIN_CAM;
    // sensorInfo.id = SUB_CAM;
    sensorInfo.size.w = sensorWidth;
    sensorInfo.size.h = sensorHeight;
    sensorInfo.sensorMode = NORMAL;

    // sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_HIGHSPEED_VIDEO;
    // sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_CUSTOM2; // imx586
    sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_CUSTOM3;  // imx334
    sensorInfo.fps = 60;
    sensorInfo.mstreamMode = MSTREAM_ORIENT_NE_SE;

    setStreamInfo(imgoInfo, NODE_ID_MAIN_STREAM, outputWidth, outputHeight,
                  eImgFmt_BAYER10_BGGR, PURE_RAW, m_num_buffers);
    streamInfos.push_back(imgoInfo);
    engineType = RAW;

    pipelineDeploy = camsysDeploy->getPipeline();
    pipelineDeploy->setSensor(sensorInfo);
    pipelineDeploy->setStream(streamInfos);
    pipelineDeploy->setEngine(engineType);

    resultCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    IPipeMgr::PipelineDeployStatus buildStatus =
        pipeMgr->tryBuild(camsysDeploy, resultCamsysDeploy);
    status = std::get<2>(buildStatus.begin()->second);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment build error";
      TimerStop();
      return;
    }

    streamInfos.clear();

    // check IMGO sizeimage and allocate dma buffer
    std::shared_ptr<IPipelineDeployment> pipe =
        resultCamsysDeploy->getPipeline(sensorInfo.id);
    sensorInfo = pipe->getSensorInfo();
    auto& resultInfos = pipe->getStreamInfo();
    std::vector<std::shared_ptr<mcam::IImageBuffer>> imgoMappedBufPool;

    for (StreamInfo& info : resultInfos) {
      switch (info.nodeId) {
        case NODE_ID_MAIN_STREAM: {
          // allocate imgo buffer
          uint32_t imgo_buffer_size = info.sizeImage;
          info.size = sensorInfo.size;  // align with sensor size
          if (prepareStreamBuf(testCaseName_, this, info, imgoFdPool,
                               imgoMappedBufPool, imgo_buffer_size) !=
              (int32_t)isp7::EPipeMgr::NO_ERROR)
            return;
          // put imgo info in streamInfos
          streamInfos.push_back(info);
          break;
        }
        default:
          break;
      }
    }

    std::shared_ptr<ISensorPipeProvider> sensorPipeMgr =
        pipeMgr->getSensorPipeProvider();

    // create sensor pipe
    sensorPipe = sensorPipeMgr->createSensorPipe(sensorInfo.id);
    if (sensorPipe == NULL) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "create sensor pipe fail:" << sensorInfo.id;
      TimerStop();
      return;
    }

    // set sensor ctrl
    int controlStep = 0;
    int gainControlBase = 64;
    int gainControlStepValue = 96 / 10;
    int exposureControlBase = 20000;
    int exposureControlStepValue = 6550 / 10;
    int shutter = exposureControlBase + exposureControlStepValue * controlStep;
    int gain = gainControlBase + gainControlStepValue * controlStep;

    struct mtk_sensor_driver_control setting;

    setting.exposure.cnt = 1;
    setting.exposure.table[0].mode = 1;
    setting.exposure.table[0].exposure_line = shutter;
    setting.exposure.table[0].afe_gain = gain;

    sensorPipe->setSensorControl(setting);

    configCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    configPipelineDeploy = configCamsysDeploy->getPipeline();

    configPipelineDeploy->setSensor(sensorInfo);
    configPipelineDeploy->setStream(streamInfos);
    configPipelineDeploy->setEngine(engineType);

    IPipeMgr::PipelineDeployStatus configureStatus =
        pipeMgr->configure(configCamsysDeploy, license);
    status = std::get<2>(configureStatus.begin()->second);
    if (status != (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment configure";
      TimerStop();
      return;
    }

    /* Stream on */
    // start
    sensorPipe->start();

    // acquire request
    license = pipeMgr->acquire();
    if (license == nullptr) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "acquire request license error";
      TimerStop();
      return;
    }

    // check current camsys deployment
    camsysDeploy = pipeMgr->getCurrentDeployment();
    camsysDeploy->dump();

    int round = 0;
    SensorPipeJob* job = new SensorPipeJob(round);

    job->front_end_data.sensor_setting.exposure.cnt = 2;
    job->front_end_data.sensor_setting.exposure.table[0].mode = 1;
    job->front_end_data.sensor_setting.exposure.table[0].exposure_line =
        shutter;
    job->front_end_data.sensor_setting.exposure.table[0].afe_gain = gain;
    job->front_end_data.sensor_setting.exposure.table[1].mode = 1;
    job->front_end_data.sensor_setting.exposure.table[1].exposure_line =
        shutter + exposureControlStepValue;
    job->front_end_data.sensor_setting.exposure.table[1].afe_gain =
        gain + gainControlStepValue;

    /* Enqueue buffers */
    // enqueue
    ASSERT_GT(imgoFdPool.size(), 0) << "imgo buffer fd pool is empty";
    struct DataInfo imgoData = {
        .id = NODE_ID_MAIN_STREAM,
        .fd = imgoFdPool.at(0),
    };
    job->node_data.push_back(imgoData);
    job->node_data.push_back(imgoData);
    sensorPipe->enque(*job, std::move(license));

    // for (i = 1; i < 100; i++) {
    for (i = 1; i < 20; i++) {
      /* Dequeue buffers */
      // dequeue
      status = sensorPipe->deque(*job);
      if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
        EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "deque fail";
        TimerStop();
        return;
      }

      /* SOF event waiting */
      // listen to event
      SofEvent event;
      int64_t msg = 0;
      status = sensorPipe->waitSof(msg, event);
      if (status != true) {
        EXPECT_EQ(status, true) << "listen to event fail";
        TimerStop();
        return;
      }

      // acquire request
      license = pipeMgr->acquire();

      round++;
      job = new SensorPipeJob(round);

      controlStep++;

      shutter = exposureControlBase + exposureControlStepValue * controlStep;
      gain = gainControlBase + gainControlStepValue * controlStep;

      struct DataInfo imgoData = {
          .id = NODE_ID_MAIN_STREAM,
          .fd = imgoFdPool.at(0),
      };

      if (i >= 4 && i <= 10) {
        job->front_end_data.sensor_setting.frame_rate = 30;
        job->front_end_data.sensor_setting.exposure.cnt = 1;
        job->front_end_data.sensor_setting.exposure.table[0].mode = 1;
        job->front_end_data.sensor_setting.exposure.table[0].exposure_line =
            shutter;
        job->front_end_data.sensor_setting.exposure.table[0].afe_gain = gain;
        job->node_data.push_back(imgoData);
      } else {
        job->front_end_data.sensor_setting.frame_rate = 60;
        job->front_end_data.sensor_setting.exposure.cnt = 2;
        job->front_end_data.sensor_setting.exposure.table[0].mode = 1;
        job->front_end_data.sensor_setting.exposure.table[0].exposure_line =
            shutter;
        job->front_end_data.sensor_setting.exposure.table[0].afe_gain = gain;
        job->front_end_data.sensor_setting.exposure.table[1].mode = 1;
        job->front_end_data.sensor_setting.exposure.table[1].exposure_line =
            shutter + exposureControlStepValue;
        job->front_end_data.sensor_setting.exposure.table[1].afe_gain =
            gain + gainControlStepValue;
        job->node_data.push_back(imgoData);
        job->node_data.push_back(imgoData);
      }

      sensorPipe->enque(*job, std::move(license));
    }

    /* Dequeue buffers */
    // dequeue
    status = sensorPipe->deque(*job);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "deque fail";
      TimerStop();
      return;
    }

    /* Stream off */
    // stop
    sensorPipe->stop();
    sensorPipeMgr->destroySensorPipe(sensorInfo.id);

    /* ION buffer post process */
    // free ION buffer
    for (auto& buf : imgoMappedBufPool) {
      if (buf) {
        LOGD("Free imgo va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // case end
    TimerStop();
  });
  main.detach();
  SetTimerTimeout(200000);
  pipeMgr->cleanInstance();
}

TEST_F(PipeMgrTest, SingleStream1PDE) {
  m_num_buffers = 4;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;
  AutoTimer::threadCounter = 1;

  std::thread main([=]() {
    AutoTimer timer(this);
    PipeMgrOperatorHelper pmoh(m_pipemgr, this);
    PDEInfo pdeinforesult;

    bool enPDE_list[] = {true, false, false, true, true, false};

    for (bool enPDE : enPDE_list) {
      std::vector<struct pipelineDeplyment> camDp1;
      std::vector<SensorId> sensorPipeIds;

      std::unique_ptr<IRequestLicense> license;

      bool operationResult;
      int32_t status;
      StreamInfo imgoInfo;
      int64_t msg = 0;

      /* set pipelines for tryBuild */
      int numPipeline = 1;
      camDp1 = std::vector<struct pipelineDeplyment>(numPipeline);

      // set sensor for each pipeline
      camDp1[0].sensorId = SensorId::MAIN_CAM;
      sensorPipeIds = {MAIN_CAM};
      camDp1[0].engineType = RAW;
      camDp1[0].m2mType = notM2m;
      camDp1[0].enPDE = enPDE;
      camDp1[0].byPassTryBuildNodes = {
        NODE_ID_META_STATS_CFG,
        NODE_ID_META_STATS_0
      };

      // set sensorInfo and streamInfos for each pipeline
      for (int i = 0; i < camDp1.size(); i++) {
        setSensorInfo(camDp1[i].sensorInfo, camDp1[i].sensorId, NORMAL,
                      SENSOR_SCENARIO_ID_NORMAL_CAPTURE, 30, this, false,
                      4000, 3000);
        dumpSensorInfo(camDp1[i].sensorInfo);

        setStreamInfo(imgoInfo, NODE_ID_MAIN_STREAM,
                      camDp1[i].sensorInfo.size.w,
                      camDp1[i].sensorInfo.size.h,
                      eImgFmt_BAYER10_BGGR, PURE_RAW,
                      m_num_buffers);

        camDp1[i].streamInfos.push_back(imgoInfo);
      }

      /* tryBuild */
      status = pmoh.tryBuild(camDp1);
      ASSERT_TRUE(compare(Comparator::GE, "camsys deployment build error",
                          status, (int32_t)isp7::EPipeMgr::NO_ERROR))
                  << "tryBuild fail.";
      // check PDE tryBuild result
      operationResult =
        pmoh.getPDEInfoResult(pdeinforesult, camDp1[0].sensorId);
      ASSERT_TRUE(operationResult) << "get PDE info result fail!";
      LOGD("PDE:after trybuild: support/pdo/pdi/offset/metacfg/meta0"
            "(%d/%d/%d/%d/%d/%d)\n",
            pdeinforesult.supported, pdeinforesult.pdo_max_size,
            pdeinforesult.pdi_max_size, pdeinforesult.table_offset,
            pdeinforesult.meta_cfg_size, pdeinforesult.meta_0_size);

      /* allocate buffers and set pipeline info for configure */
      for (int i = 0; i < camDp1.size(); i++) {
        camDp1[i].imgoFdPools = std::vector<std::vector<int>>(
          camDp1[i].streamInfos.size() + camDp1[i].byPassTryBuildNodes.size(),
          std::vector<int>(0));
        camDp1[i].imgoMappedBufPools =
          std::vector<std::vector<std::shared_ptr<mcam::IImageBuffer>>>(
            camDp1[i].streamInfos.size() + camDp1[i].byPassTryBuildNodes.size(),
            std::vector<std::shared_ptr<mcam::IImageBuffer>>(0));
      }

      operationResult = pmoh.setConfigure(camDp1, m_num_buffers);
      ASSERT_TRUE(operationResult) << "setConfig fail.";

      /* configure */
      operationResult = pmoh.configure();
      ASSERT_TRUE(operationResult) << "configure fail.";
      // check PDE tryBuild result
      operationResult =
        pmoh.getPDEInfoResult(pdeinforesult, camDp1[0].sensorId);
      ASSERT_TRUE(operationResult) << "get PDE info result fail!";
      LOGD("PDE:after config: support/pdo/pdi/offset/metacfg/meta0"
            "(%d/%d/%d/%d/%d/%d)\n",
            pdeinforesult.supported, pdeinforesult.pdo_max_size,
            pdeinforesult.pdi_max_size, pdeinforesult.table_offset,
            pdeinforesult.meta_cfg_size, pdeinforesult.meta_0_size);

      /* dump current camsysDeployment */
      pmoh.dumpCurrentDeployment();

      /* create sensor pipes */
      std::vector<std::shared_ptr<ISensorPipe>>
        sensorPipes(sensorPipeIds.size(), nullptr);
      for (int i = 0; i < sensorPipeIds.size(); i++) {
        operationResult = pmoh.getSensorPipe(sensorPipeIds[i], sensorPipes[i]);
        ASSERT_TRUE(operationResult) << "get sensorPipe fail.";
      }

      /* Stream On */
      std::shared_ptr<SensorPipeJob> job;
      for (int i = 0; i < sensorPipeIds.size(); i++) {
        int round = 0;
        int controlStep = 0;
        sensorPipes[i]->start();

        for (int bufferIdx = 0; bufferIdx < m_num_buffers; ++bufferIdx) {
          job.reset(new SensorPipeJob(round));

          /* set per-frame sensor control */
          pmoh.useDefaultSensorCtrl(job, controlStep);

          /* set per-frame stream node */
          std::vector<struct DataInfo> dataInfos;
          // for each pipeline belong to a specific sensor
          for (int pd = 0; pd < camDp1.size(); pd++) {
            if (camDp1[pd].sensorId == sensorPipeIds[i]) {
              // for each stream belong to the pipeline
              for (int nodeIdx = 0; nodeIdx < camDp1[pd].imgoFdPools.size();
                nodeIdx++) {
                ASSERT_GT(camDp1[pd].imgoFdPools[nodeIdx].size(), 0)
                  << "imgo buffer fd pool is empty";
                struct DataInfo imgoData = {
                    .id = camDp1[pd].streamInfos[nodeIdx].nodeId,
                    .fd = camDp1[pd].imgoFdPools[nodeIdx].at(round),
                };
                dataInfos.push_back(imgoData);
              }
            }
          }

          pmoh.setPerFrameNode(job, dataInfos);

          license = pipeMgr->acquire();
          sensorPipes[i]->enque(*job, std::move(license));
          LOGD("PDE: queue(%d)", round);

          operationResult = pmoh.deque(sensorPipes[i], job);
          ASSERT_TRUE(operationResult) << "deque fail.";
          LOGD("PDE: deque(%d)", round);

          operationResult = pmoh.waitSof(sensorPipes[i], msg);
          ASSERT_TRUE(operationResult) << "waitSof fail.";

          ++round;
          ++controlStep;
        }
      }

      /* streamOff */
      pmoh.streamOffSensorPipes(sensorPipes);
      pmoh.freeMappedBuffer(camDp1);
    }
  });
  main.detach();
  SetTimerTimeout(8000);
}

/**
 * Remember to turn on #define DRAIN_TEST 1 in sensorpipe before test
 * Use --gtest_also_run_disabled_tests combining with --gtest_filter to test
 * since this is default disabled.
 */
TEST_F(PipeMgrTest, DISABLED_SingleStreamWithSensor1Drain) {
  TimerStart();
  m_num_buffers = 4;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;

  std::thread main([=]() {
    int32_t status = (int32_t)isp7::EPipeMgr::NO_ERROR;
    int media_index;
    int i;
    int sensorWidth;
    int sensorHeight;
    int outputWidth;
    int outputHeight;

    std::vector<int> imgoFdPool;
    std::unique_ptr<IRequestLicense> license;
    std::shared_ptr<ICamsysDeployment> camsysDeploy;
    std::shared_ptr<ICamsysDeployment> resultCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> pipelineDeploy;
    std::shared_ptr<ICamsysDeployment> configCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> configPipelineDeploy;
    std::shared_ptr<ISensorPipe> sensorPipe;

    SensorInfo sensorInfo;
    std::vector<StreamInfo> streamInfos;
    StreamInfo imgoInfo;
    EngineType engineType;

    GetSensorSize(sensorWidth, sensorHeight);
    GetImgOutputSize(outputWidth, outputHeight);

    // config pipeline by the order:
    // 1. sensor
    // 2. dma output
    // 3. engine type constraint
    // 4. raw resource usage limit
    // 5. bin split on/off
    // 6. frz on/off
    std::shared_ptr<ICamsysDeploymentBuilder> camsysDeployBuilder =
        IPipeMgr::getInstance()->getDeploymentBuilder();

    camsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    sensorInfo.id = MAIN_CAM;
    // sensorInfo.id = SUB_CAM;
    sensorInfo.size.w = sensorWidth;
    sensorInfo.size.h = sensorHeight;
    sensorInfo.sensorMode = NORMAL;

    sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
    sensorInfo.fps = 30;

    imgoInfo.nodeId = NODE_ID_MAIN_STREAM;
    imgoInfo.size.w = outputWidth;
    imgoInfo.size.h = outputHeight;
    imgoInfo.imageFormat = eImgFmt_BAYER10_BGGR;
    imgoInfo.rawFormat = PURE_RAW;
    imgoInfo.pool.bufNum = m_num_buffers;
    streamInfos.push_back(imgoInfo);
    engineType = RAW;

    pipelineDeploy = camsysDeploy->getPipeline();
    pipelineDeploy->setSensor(sensorInfo);
    pipelineDeploy->setStream(streamInfos);
    pipelineDeploy->setEngine(engineType);

    resultCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    IPipeMgr::PipelineDeployStatus buildStatus =
        pipeMgr->tryBuild(camsysDeploy, resultCamsysDeploy);
    status = std::get<2>(buildStatus.begin()->second);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment build error";
      TimerStop();
      return;
    }

    streamInfos.clear();

    // check IMGO sizeimage and allocate dma buffer
    std::shared_ptr<IPipelineDeployment> pipe =
        resultCamsysDeploy->getPipeline(sensorInfo.id);
    uint32_t imgo_buffer_size;
    auto& resultInfos = pipe->getStreamInfo();

    std::vector<std::shared_ptr<mcam::IImageBuffer>> imgoMappedBufPool;

    for (StreamInfo& info : resultInfos) {
      switch (info.nodeId) {
        case NODE_ID_MAIN_STREAM:
          // allocate imgo buffer
          if (prepareStreamBuf(testCaseName_, this, info, imgoFdPool,
                               imgoMappedBufPool, imgo_buffer_size) !=
              NSCam::toLiteral(EPipeMgr::NO_ERROR))
            return;
          // put imgo info in streamInfos
          streamInfos.push_back(info);
          break;
        default:
          break;
      }
    }

    configCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    configPipelineDeploy = configCamsysDeploy->getPipeline();

    sensorInfo = pipe->getSensorInfo();
    configPipelineDeploy->setSensor(sensorInfo);
    configPipelineDeploy->setStream(streamInfos);
    configPipelineDeploy->setEngine(engineType);

    IPipeMgr::PipelineDeployStatus configureStatus =
        pipeMgr->configure(configCamsysDeploy, license);
    status = std::get<2>(configureStatus.begin()->second);
    if (status != (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment configure";
      TimerStop();
      return;
    }

    // acquire request
    license = pipeMgr->acquire();
    if (license == nullptr) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "acquire request license error";
      TimerStop();
      return;
    }

    // check current camsys deployment
    camsysDeploy = pipeMgr->getCurrentDeployment();
    camsysDeploy->dump();

    std::shared_ptr<ISensorPipeProvider> sensorPipeMgr =
        pipeMgr->getSensorPipeProvider();

    // create sensor pipe
    sensorPipe = sensorPipeMgr->createSensorPipe(sensorInfo.id);
    if (sensorPipe == NULL) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "create sensor pipe fail:" << sensorInfo.id;
      TimerStop();
      return;
    }

    /* Stream on */
    // start
    sensorPipe->start();

    int round = 0;
    SensorPipeJob* job = new SensorPipeJob(round);

    // set sensor ctrl
    int controlStep = 0;
    int gainControlBase = 64;
    int gainControlStepValue = 96 / 10;
    int exposureControlBase = 20000;
    int exposureControlStepValue = 6550 / 10;

    int shutter = exposureControlBase + exposureControlStepValue * controlStep;
    int gain = gainControlBase + gainControlStepValue * controlStep;

    job->front_end_data.sensor_setting.exposure.cnt = 1;
    job->front_end_data.sensor_setting.exposure.table[0].mode = 1;
    job->front_end_data.sensor_setting.exposure.table[0].exposure_line =
        shutter;
    job->front_end_data.sensor_setting.exposure.table[0].afe_gain = gain;

    /* Enqueue buffers */
    // enqueue
    ASSERT_GT(imgoFdPool.size(), 0) << "imgo buffer fd pool is empty";
    struct DataInfo imgoData = {
        .id = NODE_ID_MAIN_STREAM,
        .fd = imgoFdPool.at(round),
    };
    job->node_data.push_back(imgoData);
    sensorPipe->enque(*job, std::move(license));

    // drain thread
    std::thread drn([=]() {
      std::cerr << "thread drain start" << std::endl;

      int32_t status = (int32_t)isp7::EPipeMgr::NO_ERROR;
      std::shared_ptr<ISensorPipe> sensorPipe;
      std::shared_ptr<ISensorPipeProvider> sensorPipeMgr =
          pipeMgr->getSensorPipeProvider();

      // get same sensor pipe
      sensorPipe = sensorPipeMgr->createSensorPipe(MAIN_CAM);
      if (sensorPipe == NULL) {
        status = -1;
        EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "create sensor pipe fail:0";
        TimerStop();
        return;
      }

      // drain
      sensorPipe->drain();
      std::cerr << "thread drain done" << std::endl;
    });
    drn.detach();

    // waitUntilDrain thread
    std::thread waitdrn([=]() {
      std::cerr << "thread wait waitUntilDrain start" << std::endl;

      int32_t status = (int32_t)isp7::EPipeMgr::NO_ERROR;
      std::shared_ptr<ISensorPipe> sensorPipe;
      std::shared_ptr<ISensorPipeProvider> sensorPipeMgr =
          pipeMgr->getSensorPipeProvider();

      // get same sensor pipe
      sensorPipe = sensorPipeMgr->createSensorPipe(MAIN_CAM);
      if (sensorPipe == NULL) {
        status = -1;
        EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "create sensor pipe fail:0";
        TimerStop();
        return;
      }

      // waitUntilDrain
      sensorPipe->waitUntilDrain();
      std::cerr << "thread wait waitUntilDrain done" << std::endl;
    });
    waitdrn.detach();

    /* Release RequestLicense for a frame buffer enqueue */
    // queue request
    pipeMgr->release(std::move(license));

    for (i = 1; i < m_num_buffers; i++) {
      /* Dequeue buffers */
      // dequeue
      status = sensorPipe->deque(*job);
      if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
        EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "deque fail";
        TimerStop();
        return;
      }

      /* SOF event waiting */
      // listen to event
      SofEvent event;
      int64_t msg = 0;
      status = sensorPipe->waitSof(msg, event);
      if (status != true) {
        EXPECT_EQ(status, true) << "listen to event fail";
        TimerStop();
        return;
      }

      // acquire request
      license = pipeMgr->acquire();

      round++;
      job = new SensorPipeJob(round);

      controlStep++;

      shutter = exposureControlBase + exposureControlStepValue * controlStep;
      gain = gainControlBase + gainControlStepValue * controlStep;
      job->front_end_data.sensor_setting.exposure.cnt = 1;
      job->front_end_data.sensor_setting.exposure.table[0].mode = 1;
      job->front_end_data.sensor_setting.exposure.table[0].exposure_line =
          shutter;
      job->front_end_data.sensor_setting.exposure.table[0].afe_gain = gain;

      struct DataInfo imgoData = {
          .id = NODE_ID_MAIN_STREAM,
          .fd = imgoFdPool.at(round),
      };
      job->node_data.push_back(imgoData);
      status = sensorPipe->enque(*job, std::move(license));
      EXPECT_LT(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "shall enque fail";

      if (status < 0) break;
    }

    /* Dequeue buffers */
    // dequeue
    status = sensorPipe->deque(*job);
    EXPECT_LT(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
        << "shall deque fail";

    /* Stream off */
    // stop
    sensorPipe->stop();
    sensorPipeMgr->destroySensorPipe(sensorInfo.id);

    /* ION buffer post process */
    // free ION buffer
    for (auto& buf : imgoMappedBufPool) {
      if (buf) {
        LOGD("Free imgo va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // case end
    TimerStop();
  });
  main.detach();
  SetTimerTimeout(8000);
  pipeMgr->cleanInstance();
}

// expected output image's width/height and sensor scenario ID
using QuadBayerSensorSetting = std::tuple<int, int, uint32_t>;

/**
 * This test fixture is for testing class SeamlessSwitchTest.
 */
class SeamlessSwitchTest
    : public PipeMgrTest,
      public ::testing::WithParamInterface<QuadBayerSensorSetting> {
};  // class SeamlessSwitchTest

TEST_P(SeamlessSwitchTest, SingleStreamWithQuadBayerSensor1) {
  const QuadBayerSensorSetting& setting = GetParam();
  const auto sensorId(SensorId::MAIN_CAM);
  const auto streamWidth(std::get<0>(setting));
  const auto streamHeight(std::get<1>(setting));
  const auto sensorScenario(std::get<2>(setting));

  // do nothing if the imager does not support qual bayer feature.
  if (!isQualBayerSupported(sensorId)) {
    GTEST_SKIP() << "skip sensor" << sensorId
                 << " since it does not support qual bayer feature";
    return;
  }

  TimerStart();

  std::thread main([=]() {
    int32_t status = (int32_t)isp7::EPipeMgr::NO_ERROR;
    int sensorWidth;
    int sensorHeight;
    int outputWidth;
    int outputHeight;

    std::shared_ptr<ICamsysDeployment> camsysDeploy;
    std::shared_ptr<ICamsysDeployment> resultCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> pipelineDeploy;
    std::shared_ptr<ICamsysDeployment> configCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> configPipelineDeploy;
    std::shared_ptr<ISensorPipe> sensorPipe;

    SensorInfo sensorInfo;
    std::vector<StreamInfo> streamInfos;
    StreamInfo imgoInfo;
    EngineType engineType;
    m_num_buffers = 10;

    GetImgOutputSize(outputWidth, outputHeight);

    // config pipeline by the order:
    // 1. sensor
    // 2. dma output
    // 3. engine type constraint
    // 4. raw resource usage limit
    // 5. bin split on/off
    // 6. frz on/off
    std::shared_ptr<ICamsysDeploymentBuilder> camsysDeployBuilder =
        IPipeMgr::getInstance()->getDeploymentBuilder();

    camsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    sensorInfo.id = sensorId;
    sensorInfo.sensorMode = NORMAL;
    sensorInfo.sensorScenario = sensorScenario;
    sensorInfo.fps = 30;
    GetSensorSize(isp7::SensorId(sensorInfo.id),
                  SENSOR_SCENARIO_ID_ENUM(sensorInfo.sensorScenario),
                  sensorInfo.size);
    // FIXME(MTK): IMX856 sensor seamless scenarios hard coding as a
    // temporary workaround and should query from IHallSensorList.
    sensorInfo.seamlessScenarios = std::move([this](isp7::SensorId sensorId,
                                                    uint32_t scenario) {
      std::vector<uint32_t> seamlessScenarios;
      auto& sensor(m_SensorMap[sensorId]);
      CAM_ULOGM_ASSERT(sensor, "invalid sensor instance of sensorId(%d)",
                       sensorId);
      sensor->sendCommand(m_sensorList->querySensorDevIdx(sensorId),
                          NSCam::SENSOR_CMD_GET_SEAMLESS_SCENARIOS,
                          reinterpret_cast<uintptr_t>(&scenario),
                          reinterpret_cast<uintptr_t>(&seamlessScenarios), 0);

      return seamlessScenarios;
    }(sensorId, sensorScenario));

    imgoInfo.nodeId = NODE_ID_MAIN_STREAM;
    imgoInfo.size.w = streamWidth;
    imgoInfo.size.h = streamHeight;
    imgoInfo.imageFormat = eImgFmt_BAYER10_BGGR;
    imgoInfo.rawFormat = PURE_RAW;
    imgoInfo.pool.bufNum = m_num_buffers;
    streamInfos.push_back(imgoInfo);
    engineType = RAW;

    pipelineDeploy = camsysDeploy->getPipeline();
    pipelineDeploy->setSensor(sensorInfo);
    pipelineDeploy->setStream(streamInfos);
    pipelineDeploy->setEngine(engineType);

    resultCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    IPipeMgr::PipelineDeployStatus buildStatus =
        m_pipemgr->tryBuild(camsysDeploy, resultCamsysDeploy);
    status = std::get<2>(buildStatus.begin()->second);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment build error";
      TimerStop();
      return;
    }

    streamInfos.clear();

    // check IMGO sizeimage and allocate dma buffer
    std::shared_ptr<IPipelineDeployment> pipe =
        resultCamsysDeploy->getPipeline(sensorInfo.id);
    auto& resultInfos = pipe->getStreamInfo();
    uint32_t imgo_buffer_size;

    // a positive number that represents the RAW resource
    // used by the driver of this pipeline deployment after
    // IPipeMgr::tryBuild().
    // EXPECT_GT(pipe->getRawUsedNum(), 0);
    // LOGD("RAW resource reported by driver(%u)", pipe->getRawUsedNum());

    std::vector<std::shared_ptr<mcam::IImageBuffer>> imgoMappedBufPool;

    // FIXME(MTK): allocate stream buffer per sensor scenario
    std::vector<int> imgoFdPool;
    for (StreamInfo& info : resultInfos) {
      LOGD("result streamInfo: node(%d) size(%dx%d)", info.nodeId, info.size.w,
           info.size.h);
      switch (info.nodeId) {
        case NODE_ID_MAIN_STREAM:
          // allocate imgo buffer
          if (prepareStreamBuf(testCaseName_, this, info, imgoFdPool,
                               imgoMappedBufPool, imgo_buffer_size) !=
              NSCam::toLiteral(EPipeMgr::NO_ERROR))
            return;
          // put imgo info in streamInfos
          streamInfos.push_back(info);
          break;
        default:
          break;
      }
    }

    configCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    configPipelineDeploy = configCamsysDeploy->getPipeline();

    sensorInfo = pipe->getSensorInfo();
    EXPECT_FALSE(sensorInfo.seamlessScenarios.empty());

    configPipelineDeploy->setSensor(sensorInfo);
    configPipelineDeploy->setStream(streamInfos);
    configPipelineDeploy->setEngine(engineType);

    std::unique_ptr<IRequestLicense> license;
    IPipeMgr::PipelineDeployStatus configureStatus =
        m_pipemgr->configure(configCamsysDeploy, license);
    status = std::get<2>(configureStatus.begin()->second);
    if (status != (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment configure";
      TimerStop();
      return;
    }

    // acquire request
    license = m_pipemgr->acquire();
    if (license == nullptr) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "acquire request license error";
      TimerStop();
      return;
    }

    // check current camsys deployment
    camsysDeploy = m_pipemgr->getCurrentDeployment();
    camsysDeploy->dump();

    std::shared_ptr<ISensorPipeProvider> sensorPipeMgr =
        m_pipemgr->getSensorPipeProvider();

    // create sensor pipe
    sensorPipe = sensorPipeMgr->createSensorPipe(sensorInfo.id);
    if (sensorPipe == NULL) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "create sensor pipe fail:" << sensorInfo.id;
      TimerStop();
      return;
    }

    // create SensorJob
    std::unique_ptr<SensorPipeJob> job;

    // set sensor ctrl
    const int gainControlBase = 64;
    const int gainControlStepValue = 96 / 10;
    const int exposureControlBase = 20000;
    const int exposureControlStepValue = 6550 / 10;
    int round = 0;
    int controlStep = 0;

    /* Stream on */
    // start
    sensorPipe->start();

    for (auto i = 0; i < m_num_buffers; ++i) {
      job.reset(new SensorPipeJob(round));

      int shutter =
          exposureControlBase + exposureControlStepValue * controlStep;
      int gain = gainControlBase + gainControlStepValue * controlStep;

      job->front_end_data.sensor_setting.exposure.cnt = 1;
      job->front_end_data.sensor_setting.exposure.table[0].mode = 1;
      job->front_end_data.sensor_setting.exposure.table[0].exposure_line =
          shutter;
      job->front_end_data.sensor_setting.exposure.table[0].afe_gain = gain;

      /* Enqueue buffers */
      // enqueue
      ASSERT_GT(imgoFdPool.size(), 0) << "imgo buffer fd pool is empty";
      struct DataInfo imgoData = {
          .id = NODE_ID_MAIN_STREAM,
          .fd = imgoFdPool.at(round),
      };
      job->node_data.push_back(imgoData);
      sensorPipe->enque(*job, std::move(license));

      /* Dequeue buffers */
      // dequeue
      status = sensorPipe->deque(*job);
      if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
        EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "deque fail";
        TimerStop();
        return;
      }

      /* SOF event waiting */
      // listen to event
      SofEvent event;
      int64_t msg = 0;
      status = sensorPipe->waitSof(msg, event);
      if (status != true) {
        EXPECT_EQ(status, true) << "listen to event fail";
        TimerStop();
        return;
      }

      // acquire request
      license = m_pipemgr->acquire();

      ++round;
      ++controlStep;
    }

    /* Stream off */
    // stop
    sensorPipe->stop();
    sensorPipeMgr->destroySensorPipe(sensorInfo.id);

    /* ION buffer post process */
    // free ION buffer
    for (auto& buf : imgoMappedBufPool) {
      if (buf) {
        LOGD("Free imgo va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // case end
    TimerStop();
  });
  main.detach();
  SetTimerTimeout(8000);
}
INSTANTIATE_TEST_SUITE_P(
    Setting, SeamlessSwitchTest,
    ::testing::Values(
        // use case: sensor-binned sensor output by CAPTURE sensor scenario ID
        std::make_tuple(4000, 3000, SENSOR_SCENARIO_ID_NORMAL_CAPTURE),
        // use case: full-sized sensor output by CUSTOM3 sensor scenario ID
        std::make_tuple(8000, 6000, SENSOR_SCENARIO_ID_CUSTOM3),
        // use case: sensor-binned sensor output by CUSTOM4 sensor scenario ID
        std::make_tuple(4000, 3000, SENSOR_SCENARIO_ID_CUSTOM4)));

TEST_F(PipeMgrTest, SingleStreamWithSensor1AfPriorDeque) {
  TimerStart();
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;
  std::thread main([=]() {
    int32_t status = (int32_t)isp7::EPipeMgr::NO_ERROR;
    int media_index;
    int sensorWidth;
    int sensorHeight;
    int outputWidth;
    int outputHeight;
    GetSensorSize(sensorWidth, sensorHeight);
    GetImgOutputSize(outputWidth, outputHeight);
    std::vector<int> imgoFdPool;
    std::vector<int> metaCfgFdPool;
    std::vector<int> meta0FdPool;
    std::vector<int> meta1FdPool;
    int i;
    std::unique_ptr<IRequestLicense> license;
    std::shared_ptr<ICamsysDeployment> camsysDeploy;
    std::shared_ptr<ICamsysDeployment> resultCamsysDeploy;
    std::shared_ptr<ICamsysDeployment> configCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> pipelineDeploy;
    std::shared_ptr<IPipelineDeployment> configPipelineDeploy;
    std::shared_ptr<ISensorPipe> sensorPipe;
    SensorInfo sensorInfo;
    std::vector<StreamInfo> streamInfos;
    StreamInfo imgoInfo;
    StreamInfo metaStatCfgInfo;
    StreamInfo metaStat0Info;
    StreamInfo metaStat1Info;
    EngineType engineType;
    /* Pipeline deployment preparation */
    // config pipeline by the order:
    // 1. sensor
    // 2. dma output
    // 3. engine type constraint
    // 4. raw resource usage limit
    // 5. bin split on/off
    // 6. frz on/off
    std::shared_ptr<ICamsysDeploymentBuilder> camsysDeployBuilder =
        IPipeMgr::getInstance()->getDeploymentBuilder();
    camsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    sensorInfo.id = MAIN_CAM;
    sensorInfo.size.w = sensorWidth;
    sensorInfo.size.h = sensorHeight;
    sensorInfo.sensorMode = NORMAL;
    sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
    sensorInfo.fps = 30;
    imgoInfo.nodeId = NODE_ID_MAIN_STREAM;
    imgoInfo.size.w = outputWidth;
    imgoInfo.size.h = outputHeight;
    imgoInfo.imageFormat = eImgFmt_BAYER10_BGGR;
    imgoInfo.rawFormat = PURE_RAW;
    streamInfos.push_back(imgoInfo);
    engineType = RAW;
    pipelineDeploy = camsysDeploy->getPipeline();
    pipelineDeploy->setSensor(sensorInfo);
    pipelineDeploy->setStream(streamInfos);
    pipelineDeploy->setEngine(engineType);
    /* try build */
    resultCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    IPipeMgr::PipelineDeployStatus buildStatus =
        pipeMgr->tryBuild(camsysDeploy, resultCamsysDeploy);
    status = std::get<2>(buildStatus.begin()->second);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment build error";
      TimerStop();
      return;
    }
    // check IMGO sizeimage and allocate dma buffer
    std::shared_ptr<IPipelineDeployment> pipe =
        resultCamsysDeploy->getPipeline(sensorInfo.id);
    if (pipe->getSensorId() != sensorInfo.id) {
      EXPECT_EQ(pipe->getSensorId(), sensorInfo.id)
          << "result deployment not found";
      TimerStop();
      return;
    }
    uint32_t imgo_buffer_size;
    auto& resultInfos = pipe->getStreamInfo();
    std::vector<std::shared_ptr<mcam::IImageBuffer>> imgoMappedBufPool;

    for (StreamInfo& info : resultInfos) {
      const auto bufferName = std::to_string(info.nodeId);
      switch (info.nodeId) {
        case NODE_ID_MAIN_STREAM:
          // allocate imgo buffer
          imgo_buffer_size = info.sizeImage;
          for (i = 0; i < info.pool.bufNum; i++) {
            mcam::IImageBufferAllocator::ImgParam imgParam(
                eImgFmt_BLOB, NSCam::MSize(info.sizeImage, 1),
                LiteralConstant::kHybridBufferUsage);
            auto buffer = mcam::IImageBufferAllocator::alloc(
                testCaseName_, bufferName.c_str(), imgParam,
                true /*enableLog*/);
            if (!buffer) {
              EXPECT_EQ(status, 0) << "heap alloc fail";
              TimerStop();
              return;
            }
            EXPECT_TRUE(buffer->lockBuf(testCaseName_,
                                        LiteralConstant::kHybridBufferUsage));
            int bufferFd = buffer->getFD();
            auto ptr = buffer->getBufVA(0);
            LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);
            imgoFdPool.push_back(bufferFd);
            info.pool.dmaFdPool.push_back(bufferFd);
            info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
            imgoMappedBufPool.push_back(std::move(buffer));
          }
          // put imgo info in streamInfos
          streamInfos.push_back(info);
          break;
        default:
          break;
      }
    }
    /* Meta statistics buffer preparation by ION framework */
    // meta stats info
    // 2. query for buffer size
    std::shared_ptr<IPipeCapability> pipeCap =
        IPipeMgr::getInstance()->getCapabilityConsultant();
    std::shared_ptr<MetaFormat> metaFormat;
    uint32_t metaCfgBufferSize;
    uint32_t meta0BufferSize;
    uint32_t meta1BufferSize;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> metaCfgMappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> meta0MappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> meta1MappedBufPool;
    std::string bufferName;
    // meta stats cfg
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_META_STATS_CFG);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr)
          << "query meta stats cfg node format error";
      TimerStop();
      return;
    }
    metaCfgBufferSize = metaFormat->buffersize;
    metaStatCfgInfo.nodeId = NODE_ID_META_STATS_CFG;
    bufferName = std::to_string(metaStatCfgInfo.nodeId);
    for (i = 0; i < metaStatCfgInfo.pool.bufNum; i++) {
      mcam::IImageBufferAllocator::ImgParam imgParam(
          eImgFmt_BLOB, NSCam::MSize(metaCfgBufferSize, 1),
          LiteralConstant::kHybridBufferUsage);
      auto buffer = mcam::IImageBufferAllocator::alloc(
          testCaseName_, bufferName.c_str(), imgParam, true /*enableLog*/);
      if (!buffer) {
        EXPECT_TRUE(buffer) << "alloc buffer failed";
        TimerStop();
        return;
      }
      EXPECT_TRUE(
          buffer->lockBuf(testCaseName_, LiteralConstant::kHybridBufferUsage));
      int bufferFd = buffer->getFD();
      auto ptr = buffer->getBufVA(0);
      // store to a pool for management
      LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);
      metaCfgFdPool.push_back(bufferFd);
      metaStatCfgInfo.pool.dmaFdPool.push_back(bufferFd);
      metaStatCfgInfo.pool.mappedBufPool.push_back(
          reinterpret_cast<void*>(ptr));
      metaCfgMappedBufPool.push_back(std::move(buffer));
    }
    streamInfos.push_back(metaStatCfgInfo);
    // meta stats0
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_META_STATS_0);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr) << "query meta stats 0 node format error";
      TimerStop();
      return;
    }
    meta0BufferSize = metaFormat->buffersize;
    metaStat0Info.nodeId = NODE_ID_META_STATS_0;
    bufferName = std::to_string(metaStat0Info.nodeId);
    for (i = 0; i < metaStat0Info.pool.bufNum; i++) {
      mcam::IImageBufferAllocator::ImgParam imgParam(
          eImgFmt_BLOB, NSCam::MSize(meta0BufferSize, 1),
          LiteralConstant::kHybridBufferUsage);
      auto buffer = mcam::IImageBufferAllocator::alloc(
          testCaseName_, bufferName.c_str(), imgParam, true /*enableLog*/);
      if (!buffer) {
        EXPECT_TRUE(buffer) << "alloc buffer failed";
        TimerStop();
        return;
      }
      EXPECT_TRUE(
          buffer->lockBuf(testCaseName_, LiteralConstant::kHybridBufferUsage));
      int bufferFd = buffer->getFD();
      auto ptr = buffer->getBufVA(0);
      meta0FdPool.push_back(bufferFd);
      metaStat0Info.pool.dmaFdPool.push_back(bufferFd);
      metaStat0Info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
      meta0MappedBufPool.push_back(std::move(buffer));
    }
    streamInfos.push_back(metaStat0Info);
    // meta stats1
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_META_STATS_1);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr) << "query meta stats 1 node format error";
      TimerStop();
      return;
    }
    meta1BufferSize = metaFormat->buffersize;
    metaStat1Info.nodeId = NODE_ID_META_STATS_1;
    bufferName = std::to_string(metaStat1Info.nodeId);
    for (i = 0; i < metaStat1Info.pool.bufNum; i++) {
      mcam::IImageBufferAllocator::ImgParam imgParam(
          eImgFmt_BLOB, NSCam::MSize(meta1BufferSize, 1),
          LiteralConstant::kHybridBufferUsage);
      auto buffer = mcam::IImageBufferAllocator::alloc(
          testCaseName_, bufferName.c_str(), imgParam, true /*enableLog*/);
      if (!buffer) {
        EXPECT_TRUE(buffer) << "alloc buffer failed";
        TimerStop();
        return;
      }
      EXPECT_TRUE(
          buffer->lockBuf(testCaseName_, LiteralConstant::kHybridBufferUsage));
      int bufferFd = buffer->getFD();
      auto ptr = buffer->getBufVA(0);
      meta1FdPool.push_back(bufferFd);
      metaStat1Info.pool.dmaFdPool.push_back(bufferFd);
      metaStat1Info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
      meta1MappedBufPool.push_back(std::move(buffer));
    }
    streamInfos.push_back(metaStat1Info);
    // meta stats2
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_META_STATS_2);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr) << "query meta stats 2 node format error";
      TimerStop();
      return;
    }
    configCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    configPipelineDeploy = configCamsysDeploy->getPipeline();
    configPipelineDeploy->setSensor(sensorInfo);
    configPipelineDeploy->setStream(streamInfos);
    configPipelineDeploy->setEngine(engineType);
    /* RequestLicense preparation */
    // acquire request
    license = m_pipemgr->acquire();
    if (license == nullptr) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "acquire request license error";
      TimerStop();
      return;
    }
    IPipeMgr::PipelineDeployStatus configureStatus =
        pipeMgr->configure(configCamsysDeploy, license);
    status = std::get<2>(configureStatus.begin()->second);
    if (status != (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment configure";
      TimerStop();
      return;
    }
    requestfd_pool.requestFD_index = 0;
    int request_index = requestfd_pool.requestFD_index;
    camsysDeploy = pipeMgr->getCurrentDeployment();
    std::shared_ptr<ISensorPipeProvider> sensorPipeMgr =
        pipeMgr->getSensorPipeProvider();
    // create sensor pipe
    sensorPipe = sensorPipeMgr->createSensorPipe(sensorInfo.id);
    if (sensorPipe == NULL) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "create sensor pipe fail:" << sensorInfo.id;
      TimerStop();
      return;
    }
    int round = 0;
    SensorPipeJob* job = new SensorPipeJob(round);
    /* Stream on */
    // start
    sensorPipe->start();
    /* Sensor control setting */
    // set sensor ctrl
    int controlStep = 0;
    int gainControlBase = 64;
    int gainControlStepValue = 96 / 10;
    int exposureControlBase = 20000;
    int exposureControlStepValue = 6550 / 10;
    int shutter = exposureControlBase + exposureControlStepValue * controlStep;
    int gain = gainControlBase + gainControlStepValue * controlStep;
    for (int i = 0; i < m_max_exp_num; i++) {
      job->front_end_data.sensor_setting.exposure.table[i].exposure_line =
          shutter;
      job->front_end_data.sensor_setting.exposure.table[i].afe_gain = gain;
    }
    /* Enqueue buffers */
    // enqueue
    ASSERT_GT(imgoFdPool.size(), 0) << "imgo buffer fd pool is empty";
    ASSERT_GT(metaCfgFdPool.size(), 0) << "metaCfg buffer fd pool is empty";
    ASSERT_GT(meta0FdPool.size(), 0) << "meta0 buffer fd pool is empty";
    ASSERT_GT(meta1FdPool.size(), 0) << "meta1 buffer fd pool is empty";
    struct DataInfo imgoData = {
        .id = NODE_ID_MAIN_STREAM,
        .fd = imgoFdPool.at(round),
    };
    struct DataInfo metaCfgData = {
        .id = NODE_ID_META_STATS_CFG,
        .fd = metaCfgFdPool.at(round),
    };
    struct DataInfo meta0Data = {
        .id = NODE_ID_META_STATS_0,
        .fd = meta0FdPool.at(round),
    };
    struct DataInfo meta1Data = {
        .id = NODE_ID_META_STATS_1,
        .fd = meta1FdPool.at(round),
    };
    job->node_data.push_back(imgoData);
    job->node_data.push_back(metaCfgData);
    job->node_data.push_back(meta0Data);
    job->node_data.push_back(meta1Data);
    sensorPipe->enque(*job, std::move(license));

    for (i = 1; i < metaStatCfgInfo.pool.bufNum; i++) {
      /* Dequeue buffers */
      // dequeue
      status = sensorPipe->deque(*job);
      if (status == -EAGAIN) {
        status = sensorPipe->deque(*job);
      }
      if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
        EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "deque fail";
        TimerStop();
        return;
      }
      /* SOF event waiting */
      // listen to event
      SofEvent event;
      int64_t msg = 0;
      status = sensorPipe->waitSof(msg, event);
      if (status != true) {
        EXPECT_EQ(status, true) << "listen to event fail";
        TimerStop();
        return;
      }
      // acquire request
      license = pipeMgr->acquire();
      round++;
      job = new SensorPipeJob(round);
      /* Sensor control setting */
      controlStep++;
      shutter = exposureControlBase + exposureControlStepValue * controlStep;
      gain = gainControlBase + gainControlStepValue * controlStep;
      for (int i = 0; i < m_max_exp_num; i++) {
        job->front_end_data.sensor_setting.exposure.table[i].exposure_line =
            shutter;
        job->front_end_data.sensor_setting.exposure.table[i].afe_gain = gain;
      }
      struct DataInfo imgoData = {
          .id = NODE_ID_MAIN_STREAM,
          .fd = imgoFdPool.at(round),
      };
      struct DataInfo metaCfgData = {
          .id = NODE_ID_META_STATS_CFG,
          .fd = metaCfgFdPool.at(round),
      };
      struct DataInfo meta0Data = {
          .id = NODE_ID_META_STATS_0,
          .fd = meta0FdPool.at(round),
      };
      struct DataInfo meta1Data = {
          .id = NODE_ID_META_STATS_1,
          .fd = meta1FdPool.at(round),
      };
      job->node_data.push_back(imgoData);
      job->node_data.push_back(metaCfgData);
      job->node_data.push_back(meta0Data);
      job->node_data.push_back(meta1Data);
      sensorPipe->enque(*job, std::move(license));
    }
    /* Dequeue buffers */
    // dequeue
    status = sensorPipe->deque(*job);
    if (status == -EAGAIN) {
      status = sensorPipe->deque(*job);
    }
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "deque fail";
      TimerStop();
      return;
    }
    /* Stream off */
    // stop
    sensorPipe->stop();
    sensorPipeMgr->destroySensorPipe(sensorInfo.id);
    /* ION buffer post process */
    // free ION buffer
    // imgo
    for (auto& buf : imgoMappedBufPool) {
      if (buf) {
        LOGD("Free imgo va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // meta stats cfg
    for (auto& buf : metaCfgMappedBufPool) {
      if (buf) {
        LOGD("Free meta cfg va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // meta stats0
    for (auto& buf : meta0MappedBufPool) {
      if (buf) {
        LOGD("Free meta0 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // meta stats1
    for (auto& buf : meta1MappedBufPool) {
      if (buf) {
        LOGD("Free meta1 va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // case end
    TimerStop();
  });
  main.detach();
  SetTimerTimeout(8000);
}

TEST_F(PipeMgrTest, MstreamM2MWithWithSensor1) {
  TimerStart();
  m_num_buffers = 10;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;

  std::thread main([=]() {
    int32_t status = (int32_t)isp7::EPipeMgr::NO_ERROR;
    int media_index;
    int i, j;
    //    int sensorWidth;
    //    int sensorHeight;
    //    int outputWidth;
    //    int outputHeight;

    std::vector<int> imgoFdPool;
    std::vector<int> rawi2FdPool;
    std::vector<int> metaCfgFdPool;
    std::vector<int> meta0FdPool;
    std::vector<int> meta1FdPool;
    std::vector<int> meta2FdPool;

    std::unique_ptr<IRequestLicense> license;
    std::shared_ptr<ICamsysDeployment> camsysDeploy;
    std::shared_ptr<ICamsysDeployment> resultCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> pipelineDeploy;
    std::shared_ptr<ICamsysDeployment> configCamsysDeploy;
    std::shared_ptr<IPipelineDeployment> configPipelineDeploy;
    std::shared_ptr<ISensorPipe> sensorPipe;

    SensorInfo sensorInfo;
    std::vector<StreamInfo> streamInfos;
    StreamInfo imgoInfo;
    StreamInfo rawi2Info;
    StreamInfo metaStatCfgInfo;
    StreamInfo metaStat0Info;
    StreamInfo metaStat1Info;
    StreamInfo metaStat2Info;

    EngineType engineType;

    //    GetSensorSize(sensorWidth, sensorHeight);
    //    GetSensorSize(outputWidth, outputHeight);

    // config pipeline by the order:
    // 1. sensor
    // 2. dma output
    // 3. engine type constraint
    // 4. raw resource usage limit
    // 5. bin split on/off
    // 6. frz on/off
    std::shared_ptr<ICamsysDeploymentBuilder> camsysDeployBuilder =
        IPipeMgr::getInstance()->getDeploymentBuilder();

    camsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    //    sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_CUSTOM2;
    sensorInfo.id = SensorId::MAIN_CAM;
    sensorInfo.sensorMode = NORMAL;
    sensorInfo.mstreamMode = MSTREAM_ORIENT_SE_NE;
    sensorInfo.sensorScenario = SENSOR_SCENARIO_ID_NORMAL_PREVIEW;
    ASSERT_TRUE(GetSensorSize(
        isp7::SensorId(sensorInfo.id),
        SENSOR_SCENARIO_ID_ENUM(sensorInfo.sensorScenario), sensorInfo.size));
    sensorInfo.fps = 60;

    imgoInfo = {
        .nodeId = NODE_ID_MAIN_STREAM,
        .size.w = sensorInfo.size.w,
        .size.h = sensorInfo.size.h,
        .imageFormat = eImgFmt_BAYER10_BGGR,
        .rawFormat = PURE_RAW,
        .pool.bufNum = m_num_buffers,
    };
    streamInfos.push_back(imgoInfo);

    rawi2Info = {
        .nodeId = NODE_ID_RAWI_2,
        .size.w = sensorInfo.size.w,
        .size.h = sensorInfo.size.h,
        .imageFormat = eImgFmt_BAYER10_BGGR,
        .rawFormat = PURE_RAW,
        .pool.bufNum = m_num_buffers,
    };
    streamInfos.push_back(rawi2Info);

    LOGD("sensorInfo.size.w:%d, sensorInfo.size.h:%d", sensorInfo.size.w,
         sensorInfo.size.h);

    engineType = RAW;

    pipelineDeploy = camsysDeploy->getPipeline();
    pipelineDeploy->setSensor(sensorInfo);
    pipelineDeploy->setStream(streamInfos);
    pipelineDeploy->setEngine(engineType);

    resultCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    IPipeMgr::PipelineDeployStatus buildStatus =
        pipeMgr->tryBuild(camsysDeploy, resultCamsysDeploy);
    status = std::get<2>(buildStatus.begin()->second);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment build error";
      TimerStop();
      return;
    }

    streamInfos.clear();

    // check IMGO/RRZO sizeimage and allocate dma buffer
    std::shared_ptr<IPipelineDeployment> pipe =
        resultCamsysDeploy->getPipeline(sensorInfo.id);

    if (pipe->getSensorId() != sensorInfo.id) {
      EXPECT_EQ(pipe->getSensorId(), sensorInfo.id)
          << "result deployment not found";
      TimerStop();
      return;
    }
    uint32_t imgo_buffer_size;
    uint32_t rawi2_buffer_size;

    const auto& resultSensorInfo = pipe->getSensorInfo();
    auto& resultInfos = pipe->getStreamInfo();

    std::vector<std::shared_ptr<mcam::IImageBuffer>> imgoMappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> raw2iMappedBufPool;

    for (StreamInfo& info : resultInfos) {
      const auto bufferName = std::to_string(info.nodeId);
      switch (info.nodeId) {
        case NODE_ID_MAIN_STREAM:
          // allocate imgo buffer
          imgo_buffer_size = info.sizeImage;
          for (i = 0; i < info.pool.bufNum; i++) {
            mcam::IImageBufferAllocator::ImgParam imgParam(
                eImgFmt_BLOB, NSCam::MSize(imgo_buffer_size, 1),
                LiteralConstant::kHybridBufferUsage);

            auto buffer = mcam::IImageBufferAllocator::alloc(
                testCaseName_, bufferName.c_str(), imgParam,
                true /*enableLog*/);

            if (!buffer) {
              EXPECT_TRUE(buffer) << "alloc buffer failed";
              TimerStop();
              return;
            }

            EXPECT_TRUE(buffer->lockBuf(testCaseName_,
                                        LiteralConstant::kHybridBufferUsage));

            int bufferFd = buffer->getFD();
            auto ptr = buffer->getBufVA(0);

            // store to a pool for management
            LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);
            imgoFdPool.push_back(bufferFd);
            info.pool.dmaFdPool.push_back(bufferFd);
            info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
            imgoMappedBufPool.push_back(std::move(buffer));
          }
          // put imgo info in streamInfos
          streamInfos.push_back(info);
          break;
        case NODE_ID_RAWI_2:
          // allocate rrzo buffer
          rawi2_buffer_size = info.sizeImage * 2;
          LOGD("sizeImage:%d, rawi2_buffer_size:%d", info.sizeImage,
               rawi2_buffer_size);
          for (i = 0; i < info.pool.bufNum; i++) {
            mcam::IImageBufferAllocator::ImgParam imgParam(
                eImgFmt_BLOB, NSCam::MSize(rawi2_buffer_size, 1),
                LiteralConstant::kHybridBufferUsage);

            auto buffer = mcam::IImageBufferAllocator::alloc(
                testCaseName_, bufferName.c_str(), imgParam,
                true /*enableLog*/);

            if (!buffer) {
              EXPECT_TRUE(buffer) << "alloc buffer failed";
              TimerStop();
              return;
            }

            EXPECT_TRUE(buffer->lockBuf(testCaseName_,
                                        LiteralConstant::kHybridBufferUsage));

            int bufferFd = buffer->getFD();
            auto ptr = buffer->getBufVA(0);

            // store to a pool for management
            LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);
            rawi2FdPool.push_back(bufferFd);
            info.pool.dmaFdPool.push_back(bufferFd);
            info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
            raw2iMappedBufPool.push_back(std::move(buffer));
          }
          // put rrzo info in streamInfos
          streamInfos.push_back(info);
          break;
        default:
          break;
      }
    }

    /* Meta statistics buffer preparation by ION framework */
    // meta stats info

    // 2. query for buffer size
    std::shared_ptr<IPipeCapability> pipeCap =
        IPipeMgr::getInstance()->getCapabilityConsultant();
    std::shared_ptr<MetaFormat> metaFormat;
    uint32_t metaCfgBufferSize;
    uint32_t meta0BufferSize;
    uint32_t meta1BufferSize;
    uint32_t meta2BufferSize;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> metaCfgMappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> meta0MappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> meta1MappedBufPool;
    std::vector<std::shared_ptr<mcam::IImageBuffer>> meta2MappedBufPool;
    std::string bufferName;

    // meta stats cfg
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_META_STATS_CFG);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr)
          << "query meta stats cfg node format error";
      TimerStop();
      return;
    }

    metaCfgBufferSize = metaFormat->buffersize;
    metaStatCfgInfo.nodeId = NODE_ID_META_STATS_CFG;
    bufferName = std::to_string(metaStatCfgInfo.nodeId);
    for (i = 0; i < metaStatCfgInfo.pool.bufNum; i++) {
      mcam::IImageBufferAllocator::ImgParam imgParam(
          eImgFmt_BLOB, NSCam::MSize(metaCfgBufferSize, 1),
          LiteralConstant::kHybridBufferUsage);

      auto buffer = mcam::IImageBufferAllocator::alloc(
          testCaseName_, bufferName.c_str(), imgParam, true /*enableLog*/);

      if (!buffer) {
        EXPECT_TRUE(buffer) << "alloc buffer failed";
        TimerStop();
        return;
      }

      EXPECT_TRUE(
          buffer->lockBuf(testCaseName_, LiteralConstant::kHybridBufferUsage));

      int bufferFd = buffer->getFD();
      auto ptr = buffer->getBufVA(0);

      // store to a pool for management
      LOGD("store bufferFd:%d, ptr:0x%" PRIxPTR, bufferFd, ptr);
      metaCfgFdPool.push_back(bufferFd);
      metaStatCfgInfo.pool.dmaFdPool.push_back(bufferFd);
      metaStatCfgInfo.pool.mappedBufPool.push_back(
          reinterpret_cast<void*>(ptr));
      metaCfgMappedBufPool.push_back(std::move(buffer));
    }
    streamInfos.push_back(metaStatCfgInfo);

    // meta stats0
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_META_STATS_0);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr) << "query meta stats 0 node format error";
      TimerStop();
      return;
    }

    meta0BufferSize = metaFormat->buffersize;
    metaStat0Info.nodeId = NODE_ID_META_STATS_0;
    bufferName = std::to_string(metaStat0Info.nodeId);
    for (i = 0; i < metaStat0Info.pool.bufNum; i++) {
      mcam::IImageBufferAllocator::ImgParam imgParam(
          eImgFmt_BLOB, NSCam::MSize(meta0BufferSize, 1),
          LiteralConstant::kHybridBufferUsage);

      auto buffer = mcam::IImageBufferAllocator::alloc(
          testCaseName_, bufferName.c_str(), imgParam, true /*enableLog*/);

      if (!buffer) {
        EXPECT_TRUE(buffer) << "alloc buffer failed";
        TimerStop();
        return;
      }

      EXPECT_TRUE(
          buffer->lockBuf(testCaseName_, LiteralConstant::kHybridBufferUsage));

      int bufferFd = buffer->getFD();
      auto ptr = buffer->getBufVA(0);
      meta0FdPool.push_back(bufferFd);
      metaStat0Info.pool.dmaFdPool.push_back(bufferFd);
      metaStat0Info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
      meta0MappedBufPool.push_back(std::move(buffer));
    }
    streamInfos.push_back(metaStat0Info);

    // meta stats1
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_META_STATS_1);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr) << "query meta stats 1 node format error";
      TimerStop();
      return;
    }

    meta1BufferSize = metaFormat->buffersize;
    metaStat1Info.nodeId = NODE_ID_META_STATS_1;
    bufferName = std::to_string(metaStat1Info.nodeId);
    for (i = 0; i < metaStat1Info.pool.bufNum; i++) {
      mcam::IImageBufferAllocator::ImgParam imgParam(
          eImgFmt_BLOB, NSCam::MSize(meta1BufferSize, 1),
          LiteralConstant::kHybridBufferUsage);

      auto buffer = mcam::IImageBufferAllocator::alloc(
          testCaseName_, bufferName.c_str(), imgParam, true /*enableLog*/);

      if (!buffer) {
        EXPECT_TRUE(buffer) << "alloc buffer failed";
        TimerStop();
        return;
      }

      EXPECT_TRUE(
          buffer->lockBuf(testCaseName_, LiteralConstant::kHybridBufferUsage));

      int bufferFd = buffer->getFD();
      auto ptr = buffer->getBufVA(0);
      meta1FdPool.push_back(bufferFd);
      metaStat1Info.pool.dmaFdPool.push_back(bufferFd);
      metaStat1Info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
      meta1MappedBufPool.push_back(std::move(buffer));
    }
    streamInfos.push_back(metaStat1Info);

    // meta stats2
    metaFormat = pipeCap->queryMetaFormat(NODE_ID_META_STATS_2);
    if (metaFormat == nullptr) {
      EXPECT_NE(metaFormat, nullptr) << "query meta stats 2 node format error";
      TimerStop();
      return;
    }

    meta2BufferSize = metaFormat->buffersize;
    metaStat2Info.nodeId = NODE_ID_META_STATS_2;
    bufferName = std::to_string(metaStat2Info.nodeId);
    for (i = 0; i < metaStat2Info.pool.bufNum; i++) {
      mcam::IImageBufferAllocator::ImgParam imgParam(
          eImgFmt_BLOB, NSCam::MSize(meta2BufferSize, 1),
          LiteralConstant::kHybridBufferUsage);

      auto buffer = mcam::IImageBufferAllocator::alloc(
          testCaseName_, bufferName.c_str(), imgParam, true /*enableLog*/);

      if (!buffer) {
        EXPECT_TRUE(buffer) << "alloc buffer failed";
        TimerStop();
        return;
      }

      EXPECT_TRUE(
          buffer->lockBuf(testCaseName_, LiteralConstant::kHybridBufferUsage));

      int bufferFd = buffer->getFD();
      auto ptr = buffer->getBufVA(0);
      meta2FdPool.push_back(bufferFd);
      metaStat2Info.pool.dmaFdPool.push_back(bufferFd);
      metaStat2Info.pool.mappedBufPool.push_back(reinterpret_cast<void*>(ptr));
      meta2MappedBufPool.push_back(std::move(buffer));
    }
    streamInfos.push_back(metaStat2Info);

    configCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    configPipelineDeploy = configCamsysDeploy->getPipeline();

    configPipelineDeploy->setSensor(resultSensorInfo);
    configPipelineDeploy->setStream(streamInfos);
    configPipelineDeploy->setEngine(engineType);

    if (configPipelineDeploy->getSensorId() != sensorInfo.id) {
      EXPECT_EQ(configPipelineDeploy->getSensorId(), sensorInfo.id)
          << "config pipeline sensor info error";
      TimerStop();
      return;
    }

    // acquire request
    license = pipeMgr->acquire();
    if (license == nullptr) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "acquire request license error";
      TimerStop();
      return;
    }

    IPipeMgr::PipelineDeployStatus configureStatus =
        pipeMgr->configure(configCamsysDeploy, license);
    status = std::get<2>(configureStatus.begin()->second);
    if (status != (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment configure fail";
      TimerStop();
      return;
    }

    requestfd_pool.requestFD_index = 0;
    int request_index = requestfd_pool.requestFD_index;

    // check current camsys deployment
    camsysDeploy = pipeMgr->getCurrentDeployment();
    camsysDeploy->dump();

    std::shared_ptr<ISensorPipeProvider> sensorPipeMgr =
        pipeMgr->getSensorPipeProvider();

    // create sensor pipe
    sensorPipe = sensorPipeMgr->createSensorPipe(sensorInfo.id);
    if (sensorPipe == NULL) {
      status = -1;
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "create sensor pipe fail:" << sensorInfo.id;
      TimerStop();
      return;
    }

    int round = 0;
    // create SensorJob
    std::unique_ptr<SensorPipeJob> job;

    // no sensor so no need to set sensor ctrl

    /* Enqueue buffers */
    // enqueue

    ASSERT_GT(rawi2FdPool.size(), 0) << "rawi buffer fd pool is empty";
    ASSERT_GT(imgoFdPool.size(), 0) << "imgo buffer fd pool is empty";
    ASSERT_GT(metaCfgFdPool.size(), 0) << "metaCfg buffer fd pool is empty";
    ASSERT_GT(meta0FdPool.size(), 0) << "meta0 buffer fd pool is empty";
    ASSERT_GT(meta1FdPool.size(), 0) << "meta1 buffer fd pool is empty";
    ASSERT_GT(meta2FdPool.size(), 0) << "meta2 buffer fd pool is empty";

    /* Stream on */
    // set sensor ctrl
    const int gainControlBase = 64;
    const int gainControlStepValue = 96 / 10;
    const int exposureControlBase = 20000;
    const int exposureControlStepValue = 6550 / 10;
    int controlStep = 0;

    // start
    sensorPipe->start();

    for (i = 0; i < m_num_buffers; ++i) {
      job.reset(new SensorPipeJob(round));

      int shutter =
          exposureControlBase + exposureControlStepValue * controlStep;
      int gain = gainControlBase + gainControlStepValue * controlStep;

      job->front_end_data.sensor_setting.exposure.cnt = 2;
      job->front_end_data.sensor_setting.exposure.table[0].mode = 1;
      job->front_end_data.sensor_setting.exposure.table[0].exposure_line =
          shutter;
      job->front_end_data.sensor_setting.exposure.table[0].afe_gain = gain;
      job->front_end_data.sensor_setting.exposure.table[1].mode = 1;
      job->front_end_data.sensor_setting.exposure.table[1].exposure_line =
          shutter + exposureControlStepValue;
      job->front_end_data.sensor_setting.exposure.table[1].afe_gain =
          gain + gainControlStepValue;

      /* Enqueue buffers */
      // enqueue
      ASSERT_GT(imgoFdPool.size(), 0) << "imgo buffer fd pool is empty";
      struct DataInfo rawi2Data = {
          .id = NODE_ID_RAWI_2,
          .fd = rawi2FdPool.at(0),
      };

      struct DataInfo imgoData = {
          .id = NODE_ID_MAIN_STREAM,
          .fd = imgoFdPool.at(round),
      };
      struct DataInfo metaCfgData = {
          .id = NODE_ID_META_STATS_CFG,
          .fd = metaCfgFdPool.at(round),
      };
      struct DataInfo meta0Data = {
          .id = NODE_ID_META_STATS_0,
          .fd = meta0FdPool.at(round),
      };
      struct DataInfo meta1Data = {
          .id = NODE_ID_META_STATS_1,
          .fd = meta1FdPool.at(round),
      };
      struct DataInfo meta2Data = {
          .id = NODE_ID_META_STATS_2,
          .fd = meta2FdPool.at(round),
      };

      for (j = 0; j < 2; j++) job->node_data.push_back(rawi2Data);

      for (j = 0; j < 2; j++) job->node_data.push_back(imgoData);

      job->node_data.push_back(metaCfgData);
      job->node_data.push_back(meta0Data);
      job->node_data.push_back(meta1Data);
      job->node_data.push_back(meta2Data);

      sensorPipe->enque(*job, std::move(license));

      /* Dequeue buffers */
      // dequeue
      status = sensorPipe->deque(*job);
      if (status == -EAGAIN) {
        status = sensorPipe->deque(*job);
      }
      if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
        EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "deque fail";
        TimerStop();
        return;
      }

      /* SOF event waiting */
      // listen to event
      SofEvent event;
      int64_t msg = 0;
      status = sensorPipe->waitSof(msg, event);
      if (status != true) {
        EXPECT_EQ(status, true) << "listen to event fail";
        TimerStop();
        return;
      }

      // acquire request
      license = pipeMgr->acquire();

      ++round;
      ++controlStep;
    }
    /* Stream off */
    // stop
    sensorPipe->stop();
    sensorPipeMgr->destroySensorPipe(sensorInfo.id);

    /* ION buffer post process */
    // free ION buffer
    for (auto& buf : imgoMappedBufPool) {
      if (buf) {
        LOGD("Free imgo va:0x%x", buf->getBufVA(0));
        buf->unlockBuf(testCaseName_);
      }
    }
    // case end
    TimerStop();
  });

  main.detach();
  SetTimerTimeout(8000);

  pipeMgr->cleanInstance();
}

TEST_F(PipeMgrTest, SinglePureM2mStreamTryBuildPass) {
  m_num_buffers = 3;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;
  AutoTimer::threadCounter = 1;

  std::thread main([=]() {
    AutoTimer timer(this);
    PipeMgrOperatorHelper pmoh(m_pipemgr, this);

    std::vector<struct pipelineDeplyment> camDp1;

    std::unique_ptr<IRequestLicense> license;

    bool operationResult;
    int32_t status;
    StreamInfo imgoInfo;
    StreamInfo rawiInfo;

    /* set pipelines for tryBuild */
    int numPipeline = 1;
    camDp1 = std::vector<struct pipelineDeplyment>(numPipeline);

    // set raw for each pipeline ()
    camDp1[0].rawId = 0;
    camDp1[0].engineType = RAW;
    camDp1[0].m2mType = m2m;

    // set streamInfos for each pipeline
    setStreamInfo(imgoInfo, NODE_ID_MAIN_STREAM, 2328, 1748,
                  eImgFmt_BAYER10_BGGR, PURE_RAW,
                  m_num_buffers);
    camDp1[0].streamInfos.push_back(imgoInfo);
    setStreamInfo(rawiInfo, NODE_ID_RAWI_2, 2328, 1748,
                  eImgFmt_BAYER10_BGGR, PURE_RAW,
                  m_num_buffers);
    camDp1[0].streamInfos.push_back(rawiInfo);


    /* tryBuild */
    status = pmoh.tryBuild(camDp1);
    ASSERT_TRUE(compare(Comparator::NE,
                        "camsys deployment shall build with error",
                        status, (int32_t)isp7::EPipeMgr::NO_ERROR))
                        << "tryBuild shall fail.";

    /* check result */
    std::shared_ptr<ICamsysDeployment> resultCamsysDeploy =
      pmoh.getCamsysDeployment(State::result);
    std::shared_ptr<IPipelineDeployment> resultPipe =
        resultCamsysDeploy->getM2mPipeline(camDp1[0].rawId);
    resultPipe->dump();
    auto& nodeInfos = resultPipe->getStreamInfo();

    for (auto& info : nodeInfos) {
      switch (info.nodeId) {
        case NODE_ID_MAIN_STREAM:
          LOGD("main stream w:%d, h:%d, stride:%d\n",
                  info.size.w, info.size.h, info.stride);
          if (info.stride != imgoInfo.stride) {
            EXPECT_NE(info.stride, imgoInfo.stride) <<
                "stride shall not change";
            TimerStop();
            return;
          }
          imgoInfo.stride = info.stride;
          break;
        case NODE_ID_RAWI_2:
          LOGD("rawi2 w:%d, h:%d, stride:%d\n", info.size.w, info.size.h,
                  info.stride);
          if (info.stride != rawiInfo.stride) {
            EXPECT_NE(info.stride, rawiInfo.stride) <<
                "stride shall not change";
            TimerStop();
            return;
          }
          rawiInfo.stride = info.stride;
          break;
      }
    }

    /* set raw info for 2nd tryBuild */
    // stride of streamInfos are reset
    camDp1[0].streamInfos.clear();
    camDp1[0].streamInfos.push_back(imgoInfo);
    camDp1[0].streamInfos.push_back(rawiInfo);

    /* 2nd tryBuild */
    status = pmoh.tryBuild(camDp1);
    ASSERT_TRUE(compare(Comparator::EQ, "camsys deployment shall pass tryBuild",
                        status, (int32_t)isp7::EPipeMgr::NO_ERROR))
                        << "tryBuild fail.";
  });
  main.detach();
  SetTimerTimeout(8000);
}

TEST_F(PipeMgrTest, SinglePureM2mStream1) {
  m_num_buffers = 10;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;
  AutoTimer::threadCounter = 1;

  std::thread main([=]() {
    AutoTimer timer(this);
    PipeMgrOperatorHelper pmoh(m_pipemgr, this);

    std::vector<struct pipelineDeplyment> camDp1;
    std::unique_ptr<IRequestLicense> license;

    bool operationResult;
    int32_t status;
    StreamInfo imgoInfo;
    StreamInfo rawiInfo;
    int64_t msg = 0;

    /* set pipelines for tryBuild */
    int numPipeline = 1;
    camDp1 = std::vector<struct pipelineDeplyment>(numPipeline);

    // set sensor for each pipeline ()
    camDp1[0].rawId = 0;
    camDp1[0].engineType = RAW;
    camDp1[0].m2mType = M2mType::m2m;

    // set sensorInfo and streamInfos for each pipeline
    setStreamInfo(imgoInfo, NODE_ID_MAIN_STREAM, 2328, 1748,
                  eImgFmt_BAYER10_BGGR, PURE_RAW,
                  m_num_buffers);
    camDp1[0].streamInfos.push_back(imgoInfo);
    setStreamInfo(rawiInfo, NODE_ID_RAWI_2, 2328, 1748,
                  eImgFmt_BAYER10_BGGR, PURE_RAW,
                  m_num_buffers);
    camDp1[0].streamInfos.push_back(rawiInfo);

    /* tryBuild */
    status = pmoh.tryBuild(camDp1);
    ASSERT_TRUE(compare(Comparator::GE, "camsys deployment build error", status,
                 (int32_t)isp7::EPipeMgr::NO_ERROR)) << "tryBuild fail.";

    /* allocate buffers and set pipeline info for configure */
    for (int i = 0; i < camDp1.size(); i++) {
      camDp1[i].imgoFdPools =
        std::vector<std::vector<int>>(camDp1[i].streamInfos.size(),
        std::vector<int>(0));
      camDp1[i].imgoMappedBufPools =
        std::vector<std::vector<std::shared_ptr<mcam::IImageBuffer>>>(
        camDp1[i].streamInfos.size(),
        std::vector<std::shared_ptr<mcam::IImageBuffer>>(0));
    }

    operationResult = pmoh.setConfigure(camDp1);
    ASSERT_TRUE(operationResult) << "setConfig fail.";

    // /* configure */
    operationResult = pmoh.configure();
    ASSERT_TRUE(operationResult) << "configure fail.";

    /* dump current camsysDeployment */
    pmoh.dumpCurrentDeployment();

    /* create sensor pipes */
    std::vector<std::shared_ptr<IRawPipe>> rawPipes(camDp1.size(), nullptr);
    for (int i = 0; i < camDp1.size(); i++) {
      operationResult = pmoh.getRawPipe(camDp1[i].rawId, rawPipes[i]);
      ASSERT_TRUE(operationResult) << "get rawPipe fail.";
    }

    /* Stream On */
    std::shared_ptr<RawPipeJob> job;
    for (int i = 0; i < camDp1.size(); i++) {
      int round = 0;
      int controlStep = 0;
      rawPipes[i]->start();

      for (int bufferIdx = 0; bufferIdx < m_num_buffers; ++bufferIdx) {
        job.reset(new RawPipeJob(round));

        /* set per-frame stream node */
        // for each pipeline belong to a specific sensor
        for (int pd = 0; pd < camDp1.size(); pd++) {
          if (camDp1[pd].rawId == camDp1[i].rawId) {
            // for each stream belong to the pipeline
            for (int nodeIdx = 0; nodeIdx < camDp1[pd].imgoFdPools.size();
              nodeIdx++) {
              ASSERT_GT(camDp1[pd].imgoFdPools[nodeIdx].size(), 0)
                << "imgo buffer fd pool is empty";
              struct DataInfo imgoData = {
                  .id = camDp1[pd].streamInfos[nodeIdx].nodeId,
                  .fd = camDp1[pd].imgoFdPools[nodeIdx].at(round),
              };
              job->node_data.push_back(imgoData);
            }
          }
        }

        license = pipeMgr->acquire();
        rawPipes[i]->enque(*job, std::move(license));

        operationResult = pmoh.dequeRawPipe(rawPipes[i], job);
        ASSERT_TRUE(operationResult) << "deque fail.";

        ++round;
        ++controlStep;
      }
    }

    /* streamOff */
    pmoh.streamOffRawPipes(rawPipes);
    pmoh.freeMappedBuffer(camDp1);
  });
  main.detach();
  SetTimerTimeout(8000);
}

TEST_F(PipeMgrTest, MultipleStreamSequentially) {
  m_num_buffers = 4;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;
  AutoTimer::threadCounter = 1;

  std::thread main([=]() {
    AutoTimer timer(this);
    PipeMgrOperatorHelper pmoh(m_pipemgr, this);

    std::vector<struct pipelineDeplyment> camDp1;
    std::vector<SensorId> sensorPipeIds;

    std::unique_ptr<IRequestLicense> license;

    bool operationResult;
    int32_t status;
    StreamInfo imgoInfo;
    int64_t msg = 0;

    /* set pipelines for tryBuild */
    int numPipeline = 2;
    camDp1 = std::vector<struct pipelineDeplyment>(numPipeline);

    // set sensor for each pipeline ()
    camDp1[0].sensorId = SensorId::MAIN_CAM;
    camDp1[1].sensorId = SensorId::SUB_CAM;
    sensorPipeIds = {MAIN_CAM, SUB_CAM};
    camDp1[0].engineType = RAW;
    camDp1[1].engineType = RAW;
    camDp1[0].m2mType = notM2m;
    camDp1[1].m2mType = notM2m;

    // set sensorInfo and streamInfos for each pipeline
    for (int i = 0; i < camDp1.size(); i++) {
      setSensorInfo(camDp1[i].sensorInfo, camDp1[i].sensorId, NORMAL,
                    SENSOR_SCENARIO_ID_NORMAL_PREVIEW, 30, this, true);
      dumpSensorInfo(camDp1[i].sensorInfo);

      setStreamInfo(imgoInfo, NODE_ID_MAIN_STREAM, camDp1[i].sensorInfo.size.w,
                    camDp1[i].sensorInfo.size.h, eImgFmt_BAYER10_BGGR, PURE_RAW,
                    m_num_buffers);

      camDp1[i].streamInfos.push_back(imgoInfo);
    }

    /* tryBuild */
    status = pmoh.tryBuild(camDp1);
    ASSERT_TRUE(compare(Comparator::GE, "camsys deployment build error", status,
                 (int32_t)isp7::EPipeMgr::NO_ERROR)) << "tryBuild fail.";

    /* allocate buffers and set pipeline info for configure */
    for (int i = 0; i < camDp1.size(); i++) {
      camDp1[i].imgoFdPools =
        std::vector<std::vector<int>>(camDp1[i].streamInfos.size(),
                                      std::vector<int>(0));
      camDp1[i].imgoMappedBufPools =
        std::vector<std::vector<std::shared_ptr<mcam::IImageBuffer>>>(
          camDp1[i].streamInfos.size(),
          std::vector<std::shared_ptr<mcam::IImageBuffer>>(0));
    }

    operationResult = pmoh.setConfigure(camDp1);
    ASSERT_TRUE(operationResult) << "setConfig fail.";

    // /* configure */
    operationResult = pmoh.configure();
    ASSERT_TRUE(operationResult) << "configure fail.";

    /* dump current camsysDeployment */
    pmoh.dumpCurrentDeployment();

    /* create sensor pipes */
    std::vector<std::shared_ptr<ISensorPipe>>
      sensorPipes(sensorPipeIds.size(), nullptr);
    for (int i = 0; i < sensorPipeIds.size(); i++) {
      operationResult = pmoh.getSensorPipe(sensorPipeIds[i], sensorPipes[i]);
      ASSERT_TRUE(operationResult) << "get sensorPipe fail.";
    }

    /* Stream On */
    std::shared_ptr<SensorPipeJob> job;
    for (int i = 0; i < sensorPipeIds.size(); i++) {
      int round = 0;
      int controlStep = 0;
      sensorPipes[i]->start();

      for (int bufferIdx = 0; bufferIdx < m_num_buffers; ++bufferIdx) {
        job.reset(new SensorPipeJob(round));

        /* set per-frame sensor control */
        pmoh.useDefaultSensorCtrl(job, controlStep);

        /* set per-frame stream node */
        std::vector<struct DataInfo> dataInfos;
        // for each pipeline belong to a specific sensor
        for (int pd = 0; pd < camDp1.size(); pd++) {
          if (camDp1[pd].sensorId == sensorPipeIds[i]) {
            // for each stream belong to the pipeline
            for (int nodeIdx = 0; nodeIdx < camDp1[pd].imgoFdPools.size();
              nodeIdx++) {
              ASSERT_GT(camDp1[pd].imgoFdPools[nodeIdx].size(), 0)
                << "imgo buffer fd pool is empty";
              struct DataInfo imgoData = {
                  .id = camDp1[pd].streamInfos[nodeIdx].nodeId,
                  .fd = camDp1[pd].imgoFdPools[nodeIdx].at(round),
              };
              dataInfos.push_back(imgoData);
            }
          }
        }

        pmoh.setPerFrameNode(job, dataInfos);

        license = pipeMgr->acquire();
        sensorPipes[i]->enque(*job, std::move(license));

        operationResult = pmoh.deque(sensorPipes[i], job);
        ASSERT_TRUE(operationResult) << "deque fail.";

        operationResult = pmoh.waitSof(sensorPipes[i], msg);
        ASSERT_TRUE(operationResult) << "waitSof fail.";

        ++round;
        ++controlStep;
      }
    }

    /* streamOff */
    pmoh.streamOffSensorPipes(sensorPipes);
    pmoh.freeMappedBuffer(camDp1);
  });
  main.detach();
  SetTimerTimeout(8000);
}

TEST_F(PipeMgrTest, MultipleStreamAlternately) {
  TimerStart();
  m_num_buffers = 4;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;

  std::thread main([=]() {
    int32_t status = (int32_t)isp7::EPipeMgr::NO_ERROR;
    int i;
    MSize sensorSize;

    // sensors to be test
    std::vector<SensorId> sensors = {SensorId::MAIN_CAM, SensorId::SUB_CAM};

    /* variables will be used later */
    std::vector<std::vector<int>>
      imgoFdPools(sensors.size(), std::vector<int>(0));
    std::unique_ptr<IRequestLicense> license;
    std::shared_ptr<ICamsysDeployment> camsysDeploy;
    std::shared_ptr<ICamsysDeployment> resultCamsysDeploy;
    std::shared_ptr<ICamsysDeployment> configCamsysDeploy;
    std::vector<std::shared_ptr<IPipelineDeployment>>
      pipelineDeploys(sensors.size(), nullptr);
    std::vector<std::shared_ptr<IPipelineDeployment>>
      configPipelineDeploys(sensors.size(), nullptr);
    std::vector<std::shared_ptr<ISensorPipe>>
      sensorPipes(sensors.size(), nullptr);
    std::vector<std::vector<std::shared_ptr<mcam::IImageBuffer>>>
      imgoMappedBufPools(sensors.size(),
                         std::vector<std::shared_ptr<mcam::IImageBuffer>>(0));

    /* pipeline info */
    std::vector<SensorInfo> sensorInfos(sensors.size());
    std::vector<std::vector<StreamInfo>> streamInfos(sensors.size());
    StreamInfo imgoInfo;
    EngineType engineType;


    std::shared_ptr<ICamsysDeploymentBuilder> camsysDeployBuilder =
        IPipeMgr::getInstance()->getDeploymentBuilder();
    camsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    /* set pipeline info for tryBuild*/
    for (int i = 0; i < sensors.size(); i++) {
      sensorInfos[i].id = sensors[i];
      sensorInfos[i].sensorMode = NORMAL;
      sensorInfos[i].sensorScenario = SENSOR_SCENARIO_ID_NORMAL_PREVIEW;
      ASSERT_TRUE(GetSensorSize(
        isp7::SensorId(sensorInfos[i].id),
        SENSOR_SCENARIO_ID_ENUM(sensorInfos[i].sensorScenario),
        sensorInfos[i].size));
      sensorInfos[i].fps = 30;

      const float aspectRatio1 =
        sensorInfos[i].size.w / static_cast<float>(sensorInfos[i].size.h);

      LOGD("size(%dx%d) sensorMode(%u) aspectRatio(%.2f)",
        sensorInfos[i].size.w, sensorInfos[i].size.h,
        sensorInfos[i].sensorMode, aspectRatio1);

      imgoInfo.nodeId = NODE_ID_MAIN_STREAM;
      imgoInfo.size.w = sensorInfos[i].size.w;
      imgoInfo.size.h = sensorInfos[i].size.h;
      imgoInfo.imageFormat = eImgFmt_BAYER10_BGGR;
      imgoInfo.rawFormat = PURE_RAW;
      imgoInfo.pool.bufNum = m_num_buffers;
      streamInfos[i].push_back(imgoInfo);
      engineType = RAW;

      pipelineDeploys[i] = camsysDeploy->getPipeline();
      pipelineDeploys[i]->setSensor(sensorInfos[i]);
      pipelineDeploys[i]->setStream(streamInfos[i]);
      pipelineDeploys[i]->setEngine(engineType);
    }

    /* tryBuild */
    resultCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    IPipeMgr::PipelineDeployStatus buildStatus =
        pipeMgr->tryBuild(camsysDeploy, resultCamsysDeploy);
    status = std::get<2>(buildStatus.begin()->second);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment build error";
      TimerStop();
      return;
    }

    // check IMGO sizeimage and allocate dma buffer
    configCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    /* allocate buffers and set pipeline info for configure */
    for (i = 0; i < sensors.size(); i++) {
      streamInfos[i].clear();
      std::shared_ptr<IPipelineDeployment> pipe =
          resultCamsysDeploy->getPipeline(sensorInfos[i].id);
      sensorInfos[i] = pipe->getSensorInfo();
      auto& resultInfos = pipe->getStreamInfo();
      uint32_t imgo_buffer_size;

      for (StreamInfo& info : resultInfos) {
        LOGD("result streamInfo: node(%d) size(%dx%d)",
          info.nodeId, info.size.w, info.size.h);
        switch (info.nodeId) {
          case NODE_ID_MAIN_STREAM:
            // allocate imgo buffer
            if (prepareStreamBuf(testCaseName_, this, info, imgoFdPools[i],
                                imgoMappedBufPools[i], imgo_buffer_size) !=
                (int32_t)isp7::EPipeMgr::NO_ERROR)
              return;
            // put imgo info in streamInfos
            streamInfos[i].push_back(info);
            break;
          default:
            break;
        }
      }

      configPipelineDeploys[i] = configCamsysDeploy->getPipeline();
      configPipelineDeploys[i]->setSensor(sensorInfos[i]);
      configPipelineDeploys[i]->setStream(streamInfos[i]);
      configPipelineDeploys[i]->setEngine(engineType);
    }

    /* configure */
    IPipeMgr::PipelineDeployStatus configureStatus =
        pipeMgr->configure(configCamsysDeploy, license);
    status = std::get<2>(configureStatus.begin()->second);
    if (status != (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment configure";
      TimerStop();
      return;
    }

    // check current camsys deployment
    camsysDeploy = pipeMgr->getCurrentDeployment();
    camsysDeploy->dump();

    // create sensor pipe
    std::shared_ptr<ISensorPipeProvider> sensorPipeMgr =
        pipeMgr->getSensorPipeProvider();
    for (int i = 0; i < sensors.size(); i++) {
      sensorPipes[i] = sensorPipeMgr->createSensorPipe(sensorInfos[i].id);
      if (sensorPipes[i] == NULL) {
        status = -1;
        EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "create sensor pipe fail:" << sensorInfos[i].id;
        TimerStop();
        return;
      }
    }

    // initialize semaphores
    std::vector<semaphore> enqueCvs(sensors.size());
    enqueCvs[0].release();

    /* streamOn */
    // streamOn lambda
    auto streamPipe = [&](int pipeIdx) {
      // create SensorJob
      std::unique_ptr<SensorPipeJob> job;

      // set sensor ctrl
      const int gainControlBase = 64;
      const int gainControlStepValue = 96 / 10;
      const int exposureControlBase = 20000;
      const int exposureControlStepValue = 6550 / 10;

      /* Stream On */
      int round = 0;
      int controlStep = 0;
      sensorPipes[pipeIdx]->start();

      for (int i = 0; i < m_num_buffers; i++) {
        // wait
        enqueCvs[pipeIdx].acquire();

        // CS
        LOGD("enque pipeIdx(%d) i(%d) CS", pipeIdx, i);

        job.reset(new SensorPipeJob(round));

        int shutter =
          exposureControlBase + exposureControlStepValue * controlStep;
        int gain = gainControlBase + gainControlStepValue * controlStep;

        job->front_end_data.sensor_setting.exposure.cnt = 1;
        job->front_end_data.sensor_setting.exposure.table[0].mode = 1;
        job->front_end_data.sensor_setting.exposure.table[0].exposure_line =
            shutter;
        job->front_end_data.sensor_setting.exposure.table[0].afe_gain = gain;

        /* Enqueue buffers */
        // enqueue
        ASSERT_GT(imgoFdPools[pipeIdx].size(), 0)
          << "imgo buffer fd pool is empty";
        struct DataInfo imgoData = {
            .id = NODE_ID_MAIN_STREAM,
            .fd = imgoFdPools[pipeIdx].at(round),
        };
        job->node_data.push_back(imgoData);

        // acquire request
        license = pipeMgr->acquire();
        sensorPipes[pipeIdx]->enque(*job, std::move(license));

        /* Dequeue buffers */
        // dequeue
        status = sensorPipes[pipeIdx]->deque(*job);
        if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
          EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
              << "deque fail";
          TimerStop();
          return;
        }

        /* SOF event waiting */
        // listen to event
        SofEvent event;
        int64_t msg = 0;
        status = sensorPipes[pipeIdx]->waitSof(msg, event);
        if (status != true) {
          EXPECT_EQ(status, true) << "listen to event fail";
          TimerStop();
          return;
        }

        ++round;
        ++controlStep;

        // notify
        enqueCvs[(pipeIdx + 1) % sensors.size()].release();
      }
    };

    // launch threads and wait for it
    std::vector<std::thread> threads(sensors.size());
    for (int i = 0; i < sensors.size(); i++) {
      threads[i] = std::thread{streamPipe, i};
    }

    for (int i = 0; i < sensors.size(); i++) {
      threads[i].join();
    }

    /* streamOff*/
    for (int i = 0; i < sensors.size(); i++) {
      sensorPipes[i]->stop();
      sensorPipeMgr->destroySensorPipe(sensorInfos[i].id);
    }

    /* free ION buffers */
    for (int i = 0; i < sensors.size(); i++) {
      for (auto& buf : imgoMappedBufPools[i]) {
        if (buf) {
          LOGD("Free imgo va:0x%x", buf->getBufVA(0));
          buf->unlockBuf(testCaseName_);
        }
      }
    }

    // case end
    TimerStop();
  });
  main.detach();
  SetTimerTimeout(8000);
}

TEST_F(PipeMgrTest, MultipleStreamConfig) {
  TimerStart();
  m_num_buffers = 4;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;

  std::thread main([=]() {
    int32_t status = (int32_t)isp7::EPipeMgr::NO_ERROR;
    int i;
    MSize sensorSize;

    // sensors to be test
    std::vector<SensorId> sensors =
      {SensorId::MAIN_CAM, SensorId::SUB_CAM, SensorId::MAIN2_CAM};

    /* variables will be used later */
    std::vector<std::vector<int>>
      imgoFdPools(sensors.size(), std::vector<int>(0));
    std::unique_ptr<IRequestLicense> license;
    std::shared_ptr<ICamsysDeployment> camsysDeploy;
    std::shared_ptr<ICamsysDeployment> resultCamsysDeploy;
    std::shared_ptr<ICamsysDeployment> configCamsysDeploy;
    std::vector<std::shared_ptr<IPipelineDeployment>>
      pipelineDeploys(sensors.size(), nullptr);
    std::vector<std::shared_ptr<IPipelineDeployment>>
      configPipelineDeploys(sensors.size(), nullptr);
    std::vector<std::shared_ptr<ISensorPipe>>
      sensorPipes(sensors.size(), nullptr);
    std::vector<std::vector<std::shared_ptr<mcam::IImageBuffer>>>
      imgoMappedBufPools(sensors.size(),
                         std::vector<std::shared_ptr<mcam::IImageBuffer>>(0));

    /* pipeline info */
    std::vector<SensorInfo> sensorInfos(sensors.size());
    std::vector<std::vector<StreamInfo>> streamInfos(sensors.size());
    StreamInfo imgoInfo;
    EngineType engineType;


    std::shared_ptr<ICamsysDeploymentBuilder> camsysDeployBuilder =
        IPipeMgr::getInstance()->getDeploymentBuilder();
    camsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    /* set pipeline info for tryBuild*/
    for (int i = 0; i < sensors.size(); i++) {
      sensorInfos[i].id = sensors[i];
      sensorInfos[i].sensorMode = NORMAL;
      sensorInfos[i].sensorScenario = SENSOR_SCENARIO_ID_NORMAL_PREVIEW;
      ASSERT_TRUE(GetSensorSize(
        isp7::SensorId(sensorInfos[i].id),
        SENSOR_SCENARIO_ID_ENUM(sensorInfos[i].sensorScenario),
        sensorInfos[i].size));
      sensorInfos[i].fps = 30;

      const float aspectRatio1 =
        sensorInfos[i].size.w / static_cast<float>(sensorInfos[i].size.h);

      LOGD("size(%dx%d) sensorMode(%u) aspectRatio(%.2f)",
        sensorInfos[i].size.w, sensorInfos[i].size.h,
        sensorInfos[i].sensorMode, aspectRatio1);

      imgoInfo.nodeId = NODE_ID_MAIN_STREAM;
      imgoInfo.size.w = sensorInfos[i].size.w;
      imgoInfo.size.h = sensorInfos[i].size.h;
      imgoInfo.imageFormat = eImgFmt_BAYER10_BGGR;
      imgoInfo.rawFormat = PURE_RAW;
      imgoInfo.pool.bufNum = m_num_buffers;
      streamInfos[i].push_back(imgoInfo);
      engineType = RAW;

      pipelineDeploys[i] = camsysDeploy->getPipeline();
      pipelineDeploys[i]->setSensor(sensorInfos[i]);
      pipelineDeploys[i]->setStream(streamInfos[i]);
      pipelineDeploys[i]->setEngine(engineType);
    }

    /* tryBuild */
    resultCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    IPipeMgr::PipelineDeployStatus buildStatus =
        pipeMgr->tryBuild(camsysDeploy, resultCamsysDeploy);
    status = std::get<2>(buildStatus.begin()->second);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment build error";
      TimerStop();
      return;
    }

    // check IMGO sizeimage and allocate dma buffer
    configCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    /* allocate buffers and set pipeline info for configure */
    for (i = 0; i < sensors.size(); i++) {
      streamInfos[i].clear();
      std::shared_ptr<IPipelineDeployment> pipe =
          resultCamsysDeploy->getPipeline(sensorInfos[i].id);
      sensorInfos[i] = pipe->getSensorInfo();
      auto& resultInfos = pipe->getStreamInfo();
      uint32_t imgo_buffer_size;

      for (StreamInfo& info : resultInfos) {
        LOGD("result streamInfo: node(%d) size(%dx%d)",
          info.nodeId, info.size.w, info.size.h);
        switch (info.nodeId) {
          case NODE_ID_MAIN_STREAM:
            // allocate imgo buffer
            if (prepareStreamBuf(testCaseName_, this, info, imgoFdPools[i],
                                imgoMappedBufPools[i], imgo_buffer_size) !=
                (int32_t)isp7::EPipeMgr::NO_ERROR)
              return;
            // put imgo info in streamInfos
            streamInfos[i].push_back(info);
            break;
          default:
            break;
        }
      }

      configPipelineDeploys[i] = configCamsysDeploy->getPipeline();
      configPipelineDeploys[i]->setSensor(sensorInfos[i]);
      configPipelineDeploys[i]->setStream(streamInfos[i]);
      configPipelineDeploys[i]->setEngine(engineType);
    }

    /* configure */
    IPipeMgr::PipelineDeployStatus configureStatus =
        pipeMgr->configure(configCamsysDeploy, license);
    status = std::get<2>(configureStatus.begin()->second);
    if (status != (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment configure";
      TimerStop();
      return;
    }

    // check current camsys deployment
    camsysDeploy = pipeMgr->getCurrentDeployment();
    camsysDeploy->dump();

    // create sensor pipe
    std::shared_ptr<ISensorPipeProvider> sensorPipeMgr =
        pipeMgr->getSensorPipeProvider();
    for (int i = 0; i < sensors.size(); i++) {
      sensorPipes[i] = sensorPipeMgr->createSensorPipe(sensorInfos[i].id);
      if (sensorPipes[i] == NULL) {
        status = -1;
        EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "create sensor pipe fail:" << sensorInfos[i].id;
        TimerStop();
        return;
      }
    }

    // create SensorJobs
    std::vector<std::unique_ptr<SensorPipeJob>> jobs(sensors.size());
    // std::unique_ptr<SensorPipeJob> job;

    // set sensor ctrl
    const int gainControlBase = 64;
    const int gainControlStepValue = 96 / 10;
    const int exposureControlBase = 20000;
    const int exposureControlStepValue = 6550 / 10;

    /* Stream On */
    for (int i = 0; i < sensors.size(); i++) {
      sensorPipes[i]->start();
    }

    /* streamOff*/
    for (int i = 0; i < sensors.size(); i++) {
      sensorPipes[i]->stop();
      sensorPipeMgr->destroySensorPipe(sensorInfos[i].id);
    }

    /* free ION buffers */
    for (int i = 0; i < sensors.size(); i++) {
      for (auto& buf : imgoMappedBufPools[i]) {
        if (buf) {
          LOGD("Free imgo va:0x%x", buf->getBufVA(0));
          buf->unlockBuf(testCaseName_);
        }
      }
    }

    // case end
    TimerStop();
  });
  main.detach();
  SetTimerTimeout(8000);
}

TEST_F(PipeMgrTest, dequeAfterTwoEnque) {
  TimerStart();
  m_num_buffers = 8;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;

  std::thread main([=]() {
    int32_t status = (int32_t)isp7::EPipeMgr::NO_ERROR;
    int i;
    MSize sensorSize;

    // sensors to be test
    std::vector<SensorId> sensors = {SensorId::MAIN_CAM};

    /* variables will be used later */
    std::vector<std::vector<int>>
      imgoFdPools(sensors.size(), std::vector<int>(0));
    std::unique_ptr<IRequestLicense> license;
    std::shared_ptr<ICamsysDeployment> camsysDeploy;
    std::shared_ptr<ICamsysDeployment> resultCamsysDeploy;
    std::shared_ptr<ICamsysDeployment> configCamsysDeploy;
    std::vector<std::shared_ptr<IPipelineDeployment>>
      pipelineDeploys(sensors.size(), nullptr);
    std::vector<std::shared_ptr<IPipelineDeployment>>
      configPipelineDeploys(sensors.size(), nullptr);
    std::vector<std::shared_ptr<ISensorPipe>>
      sensorPipes(sensors.size(), nullptr);
    std::vector<std::vector<std::shared_ptr<mcam::IImageBuffer>>>
      imgoMappedBufPools(sensors.size(),
                         std::vector<std::shared_ptr<mcam::IImageBuffer>>(0));

    /* pipeline info */
    std::vector<SensorInfo> sensorInfos(sensors.size());
    std::vector<std::vector<StreamInfo>> streamInfos(sensors.size());
    StreamInfo imgoInfo;
    EngineType engineType;


    std::shared_ptr<ICamsysDeploymentBuilder> camsysDeployBuilder =
        IPipeMgr::getInstance()->getDeploymentBuilder();
    camsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    /* set pipeline info for tryBuild*/
    for (int i = 0; i < sensors.size(); i++) {
      sensorInfos[i].id = sensors[i];
      sensorInfos[i].sensorMode = NORMAL;
      sensorInfos[i].sensorScenario = SENSOR_SCENARIO_ID_NORMAL_PREVIEW;
      ASSERT_TRUE(GetSensorSize(
        isp7::SensorId(sensorInfos[i].id),
        SENSOR_SCENARIO_ID_ENUM(sensorInfos[i].sensorScenario),
        sensorInfos[i].size));
      sensorInfos[i].fps = 30;

      const float aspectRatio1 =
        sensorInfos[i].size.w / static_cast<float>(sensorInfos[i].size.h);

      LOGD("size(%dx%d) sensorMode(%u) aspectRatio(%.2f)",
        sensorInfos[i].size.w, sensorInfos[i].size.h,
        sensorInfos[i].sensorMode, aspectRatio1);

      imgoInfo.nodeId = NODE_ID_MAIN_STREAM;
      imgoInfo.size.w = sensorInfos[i].size.w;
      imgoInfo.size.h = sensorInfos[i].size.h;
      imgoInfo.imageFormat = eImgFmt_BAYER10_BGGR;
      imgoInfo.rawFormat = PURE_RAW;
      imgoInfo.pool.bufNum = m_num_buffers;
      streamInfos[i].push_back(imgoInfo);
      engineType = RAW;

      pipelineDeploys[i] = camsysDeploy->getPipeline();
      pipelineDeploys[i]->setSensor(sensorInfos[i]);
      pipelineDeploys[i]->setStream(streamInfos[i]);
      pipelineDeploys[i]->setEngine(engineType);
    }

    /* tryBuild */
    resultCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();
    IPipeMgr::PipelineDeployStatus buildStatus =
        pipeMgr->tryBuild(camsysDeploy, resultCamsysDeploy);
    status = std::get<2>(buildStatus.begin()->second);
    if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment build error";
      TimerStop();
      return;
    }

    // check IMGO sizeimage and allocate dma buffer
    configCamsysDeploy = camsysDeployBuilder->createCamsysDeployment();

    /* allocate buffers and set pipeline info for configure */
    for (i = 0; i < sensors.size(); i++) {
      streamInfos[i].clear();
      std::shared_ptr<IPipelineDeployment> pipe =
          resultCamsysDeploy->getPipeline(sensorInfos[i].id);
      sensorInfos[i] = pipe->getSensorInfo();
      auto& resultInfos = pipe->getStreamInfo();
      uint32_t imgo_buffer_size;

      for (StreamInfo& info : resultInfos) {
        LOGD("result streamInfo: node(%d) size(%dx%d)",
          info.nodeId, info.size.w, info.size.h);
        switch (info.nodeId) {
          case NODE_ID_MAIN_STREAM:
            // allocate imgo buffer
            if (prepareStreamBuf(testCaseName_, this, info, imgoFdPools[i],
                                imgoMappedBufPools[i], imgo_buffer_size) !=
                (int32_t)isp7::EPipeMgr::NO_ERROR)
              return;
            // put imgo info in streamInfos
            streamInfos[i].push_back(info);
            break;
          default:
            break;
        }
      }

      configPipelineDeploys[i] = configCamsysDeploy->getPipeline();
      configPipelineDeploys[i]->setSensor(sensorInfos[i]);
      configPipelineDeploys[i]->setStream(streamInfos[i]);
      configPipelineDeploys[i]->setEngine(engineType);
    }

    /* configure */
    IPipeMgr::PipelineDeployStatus configureStatus =
        pipeMgr->configure(configCamsysDeploy, license);
    status = std::get<2>(configureStatus.begin()->second);
    if (status != (int32_t)isp7::EPipeMgr::NO_ERROR) {
      EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
          << "camsys deployment configure";
      TimerStop();
      return;
    }

    // check current camsys deployment
    camsysDeploy = pipeMgr->getCurrentDeployment();
    camsysDeploy->dump();

    // create sensor pipe
    std::shared_ptr<ISensorPipeProvider> sensorPipeMgr =
        pipeMgr->getSensorPipeProvider();
    for (int i = 0; i < sensors.size(); i++) {
      sensorPipes[i] = sensorPipeMgr->createSensorPipe(sensorInfos[i].id);
      if (sensorPipes[i] == NULL) {
        status = -1;
        EXPECT_EQ(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
            << "create sensor pipe fail:" << sensorInfos[i].id;
        TimerStop();
        return;
      }
    }

    // create SensorJob
    std::shared_ptr<SensorPipeJob> job;
    std::queue<std::shared_ptr<SensorPipeJob>> dequeJobQueue;

    // set sensor ctrl
    const int gainControlBase = 64;
    const int gainControlStepValue = 96 / 10;
    const int exposureControlBase = 20000;
    const int exposureControlStepValue = 6550 / 10;

    /* Stream On */
    for (int i = 0; i < sensors.size(); i++) {
      int round = 0;
      int controlStep = 0;
      sensorPipes[i]->start();

      for (int bufferIdx = 0; bufferIdx < m_num_buffers; ++bufferIdx) {
        job.reset(new SensorPipeJob(round));

        int shutter =
          exposureControlBase + exposureControlStepValue * controlStep;
        int gain = gainControlBase + gainControlStepValue * controlStep;

        job->front_end_data.sensor_setting.exposure.cnt = 1;
        job->front_end_data.sensor_setting.exposure.table[0].mode = 1;
        job->front_end_data.sensor_setting.exposure.table[0].exposure_line =
            shutter;
        job->front_end_data.sensor_setting.exposure.table[0].afe_gain = gain;

        /* Enqueue buffers */
        // enqueue
        ASSERT_GT(imgoFdPools[i].size(), 0) << "imgo buffer fd pool is empty";
        struct DataInfo imgoData = {
            .id = NODE_ID_MAIN_STREAM,
            .fd = imgoFdPools[i].at(round),
        };
        job->node_data.push_back(imgoData);

        // acquire request
        license = pipeMgr->acquire();
        sensorPipes[i]->enque(*job, std::move(license));
        dequeJobQueue.push(job);

        /* Dequeue buffers */
        // dequeue
        if (bufferIdx >= 2) {
          status = sensorPipes[i]->deque(*(dequeJobQueue.front()));
          if (status < (int32_t)isp7::EPipeMgr::NO_ERROR) {
            EXPECT_GE(status, (int32_t)isp7::EPipeMgr::NO_ERROR)
                << "deque fail";
            TimerStop();
            return;
          }
          dequeJobQueue.pop();
        }

        /* SOF event waiting */
        // listen to event
        SofEvent event;
        int64_t msg = 0;
        status = sensorPipes[i]->waitSof(msg, event);
        if (status != true) {
          EXPECT_EQ(status, true) << "listen to event fail";
          TimerStop();
          return;
        }

        ++round;
        ++controlStep;
      }
    }

    /* streamOff*/
    for (int i = 0; i < sensors.size(); i++) {
      sensorPipes[i]->stop();
      sensorPipeMgr->destroySensorPipe(sensorInfos[i].id);
    }

    /* free ION buffers */
    for (int i = 0; i < sensors.size(); i++) {
      for (auto& buf : imgoMappedBufPools[i]) {
        if (buf) {
          LOGD("Free imgo va:0x%x", buf->getBufVA(0));
          buf->unlockBuf(testCaseName_);
        }
      }
    }

    // case end
    TimerStop();
  });
  main.detach();
  SetTimerTimeout(8000);
}



}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam
