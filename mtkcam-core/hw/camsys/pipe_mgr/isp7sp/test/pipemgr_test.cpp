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
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/std/TypeTraits.h>
#include <IApudcUtil.h>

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
#include <fstream>
#include <thread>
#include <chrono>

#include "./pipemgr_test.h"

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

using NSCam::MSize;
std::atomic<int> AutoTimer::threadCounter;

static void enable_vcp() {
  std::ofstream sysfs_vcp_enable("/sys/class/misc/vcp/vcp_register_on");

  LOGD("%s: sysfs_vcp_enable is_open(%d)", __func__,
                                            sysfs_vcp_enable.is_open());
  if (sysfs_vcp_enable.is_open()) {
      sysfs_vcp_enable << 666;

      sysfs_vcp_enable.close();
  }
}

static void disable_vcp() {
  std::ofstream sysfs_vcp_disable("/sys/class/misc/vcp/vcp_deregister_off");

  LOGD("%s: sysfs_vcp_disable is_open(%d)", __func__,
                                            sysfs_vcp_disable.is_open());
  if (sysfs_vcp_disable.is_open()) {
      sysfs_vcp_disable << 666;

      sysfs_vcp_disable.close();
  }
}

SensorPipeJobListener::SensorPipeJobListener() {
  doneJobs.clear();
}

int32_t SensorPipeJobListener::deque(pipemgr::isp7::SensorPipeJob& job) {
  if (job.job_state == JobState::JOB_DONE)
    doneJobs.push_back(job);

  return 0;
}

RawPipeJobListener::RawPipeJobListener() {
  doneJobs.clear();
}

int32_t RawPipeJobListener::deque(pipemgr::isp7::RawPipeJob& job) {
  if (job.job_state == JobState::JOB_DONE)
    doneJobs.push_back(job);

  return 0;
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

static bool processAPUInit(const mcam::IImageBuffer* in, int64_t& mAPUToken) {
  uint32_t status;

  /* How to get buffer info?
    w: in->getImgSize().w
    h: in->getImgSize().h
    stride: in->getBufStridesInBytes(0) */
  NSCam::NSApuDcUtil::ImgInfo info;
  info.img_width = in->getImgSize().w;
  info.img_height = in->getImgSize().h;
  info.img_stride = in->getBufStridesInBytes(0);
  info.isp_opp = 1;

  info.img_fmt = NSCam::NSApuDcUtil::ImgFmt_BAYER12;
  auto colorOrder = in->getColorArrangement();
  switch (colorOrder) {
    case NSCam ::eSensorColorArrangement_BAYER_BGGR:
      info.img_order = NSCam::NSApuDcUtil::BAYER_ORDER_RAW_B;
      break;
    case NSCam ::eSensorColorArrangement_BAYER_GBRG:
      info.img_order = NSCam::NSApuDcUtil::BAYER_ORDER_RAW_Gb;
      break;
    case NSCam ::eSensorColorArrangement_BAYER_GRBG:
      info.img_order = NSCam::NSApuDcUtil::BAYER_ORDER_RAW_Gr;
      break;
    case NSCam ::eSensorColorArrangement_BAYER_RGGB:
      info.img_order = NSCam::NSApuDcUtil::BAYER_ORDER_RAW_R;
      break;
    default:
      info.img_order = NSCam::NSApuDcUtil::BAYER_ORDER_RAW_B;
  }

  /* do somthing here */
  status = NSApuDcUtil::IApuDcUtil::ApuInit(&mAPUToken, info,
           "/data/local/tmp/p1_copy_smp4_bayer12_4000x3000_0526.dla",
           1, true, true, true, 2, 2);

  return status == 0;
}

static bool processAPUInference(const mcam::IImageBuffer* in,
                         const int64_t mAPUToken) {
  uint32_t status;

  /* do somthing here */

  // status = NSApuDcUtil::IApuDcUtil::ApuInference(...);
  NSApuDcUtil::BufferInfo input;
  input.buffer = reinterpret_cast<void*>(in->getBufVA(0));
  input.length = in->getBufSizeInBytes(0);
  input.fd = in->getFD(0);
  input.offset = 0;

  std::vector<NSApuDcUtil::BufferInfo> inputs, outputs;
  inputs.push_back(input);

  NSCam::NSApuDcUtil::IApuDcUtil::ApuEnque(mAPUToken,
                                        inputs, outputs, nullptr, nullptr);

  return status == 0;
}

static bool processAPUExit(int64_t mAPUToken) {
  uint32_t status;

  /* do somthing here */

  status = NSApuDcUtil::IApuDcUtil::ApuExit(mAPUToken);

  return status == 0;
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
      pipelineDeploys[i]->setPipelineSchema(camDp[i].pipelineSchema);
      if (camDp[i].engineType != RAW)
        pipelineDeploys[i]->setChannelId(CHANNEL_ID_PDAF1);
    } else {
      pipelineDeploys[i] = camsysDeploy->getM2mPipeline(camDp[i].rawId);
      pipelineDeploys[i]->setM2mFps(30);
      pipelineDeploys[i]->setStream(camDp[i].streamInfos);
      pipelineDeploys[i]->setEngine(camDp[i].engineType);
    }

    // set resource calculation
    RawResourceV2 resource = {};
    resource.scen.scen.normal.max_exp_num = 1;
    resource.scen.scen.normal.exp_num = 1;
    resource.raws = 0x1;
    resource.raws_must = 0x1;
    resource.img_wbuf_size = 0;
    resource.img_wbuf_num = 0;
    resource.hw_mode = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.pipemgrUT.hwMode", 0);
    pipelineDeploys[i]->setRawResourceV2(resource);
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
    std::vector<StreamInfo>& infos,
    std::vector<int>& fdPool,
    std::vector<std::shared_ptr<mcam::IImageBuffer>>& mappedBufPool,
    uint32_t buffer_size) {
  LOGD("result streamInfo: node(%d) size(%dx%d)", info.nodeId, info.size.w,
       info.size.h);

  switch (info.nodeId) {
    case NODE_ID_YUVO_1:
    case NODE_ID_MAIN_STREAM:
    case NODE_ID_DRZB2NO_1:
    case NODE_ID_META_STATS_CFG:
    case NODE_ID_META_STATS_0:
    case NODE_ID_META_STATS_1:
    case NODE_ID_SV_MAIN_STREAM:
      if (pTEST_->prepareStreamBuf(pTEST_->testCaseName_, pTEST_, info,
                                   fdPool, mappedBufPool, buffer_size) !=
          (int32_t)isp7::EPipeMgr::NO_ERROR)
        return false;

      infos.push_back(info);
      break;
    case NODE_ID_RAWI_2:
      buffer_size = info.sizeImage;
      if (pTEST_->prepareStreamBuf(pTEST_->testCaseName_, pTEST_, info,
                                   fdPool, mappedBufPool, buffer_size) !=
          (int32_t)isp7::EPipeMgr::NO_ERROR)
        return false;

      infos.push_back(info);
      break;
    default:
      return false;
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

    int j = 0;
    // allocate buffer for node passed tryBuild process
    for (StreamInfo& info : resultInfos) {
      LOGD("result streamInfo: node(%d) size(%dx%d)", info.nodeId, info.size.w,
          info.size.h);
      if (!bufferAllocate(info, camDp[i].streamInfos, camDp[i].fdPools[j],
                          camDp[i].mappedBufPools[j]))
        return false;
      j++;
    }

    // allocate buffer for node bypassed tryBuild process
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
                          camDp[i].fdPools[j],
                          camDp[i].mappedBufPools[j],
                          metaFormat->buffersize))
        return false;
      j++;
    }

    // set config pipeline
    if (camDp[i].m2mType == M2mType::notM2m) {
      configPipelineDeploys[i] = configCamsysDeploy_->getPipeline();
      configPipelineDeploys[i]->setSensor(camDp[i].sensorInfo);
      configPipelineDeploys[i]->setStream(camDp[i].streamInfos);
      configPipelineDeploys[i]->setEngine(camDp[i].engineType);
      configPipelineDeploys[i]->setPipelineSchema(camDp[i].pipelineSchema);
      if (camDp[i].engineType != RAW)
        configPipelineDeploys[i]->setChannelId(CHANNEL_ID_PDAF1);
    } else {
      configPipelineDeploys[i] =
        configCamsysDeploy_->getM2mPipeline(camDp[i].rawId);
      configPipelineDeploys[i]->setM2mFps(30);
      configPipelineDeploys[i]->setStream(camDp[i].streamInfos);
      configPipelineDeploys[i]->setEngine(camDp[i].engineType);
    }

    // set resource calculation
    RawResourceV2 resource = {};
    resource.scen.scen.normal.max_exp_num = 1;
    resource.scen.scen.normal.exp_num = 1;
    resource.raws = 0x1;
    resource.raws_must = 0x1;
    resource.img_wbuf_size = 0;
    resource.img_wbuf_num = 0;
    resource.hw_mode = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.pipemgrUT.hwMode", 0);
    configPipelineDeploys[i]->setRawResourceV2(resource);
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
      for (auto& mappedBufPool : pipelineDeplyment.mappedBufPools) {
        for (auto& buf : mappedBufPool) {
          if (buf) {
            LOGD("Free buffer va:0x%x", buf->getBufVA(0));
            buf->unlockBuf(pTEST_->testCaseName_);
          }
        }
    }
  }
}

PipeMgrTest::PipeMgrTest() {
  LOGD("%s", __FUNCTION__);
  enable_vcp();
  m_SensorInfoHelper = utility::ICamsysSensorInfoHelper::getInstance();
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
  disable_vcp();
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

TEST_F(PipeMgrTest, SingleStreamWithSensor1) {
  m_num_frames = 4;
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
    StreamInfo streamInfo;
    int64_t msg = 0;

    /* set pipelines for tryBuild */
    int numPipeline = 1;
    camDp1 = std::vector<struct pipelineDeplyment>(numPipeline);

    // set sensor for each pipeline
    camDp1[0].sensorId = SensorId::MAIN_CAM;
    sensorPipeIds = {MAIN_CAM};
    camDp1[0].engineType = RAW;
    camDp1[0].m2mType = notM2m;

    // set sensorInfo and streamInfos for each pipeline
    for (int i = 0; i < camDp1.size(); i++) {
      setSensorInfo(camDp1[i].sensorInfo, camDp1[i].sensorId, NORMAL,
                    SENSOR_SCENARIO_ID_NORMAL_CAPTURE, 30, this, true);
      dumpSensorInfo(camDp1[i].sensorInfo);

      setStreamInfo(streamInfo, NODE_ID_MAIN_STREAM,
                    camDp1[i].sensorInfo.size.w, camDp1[i].sensorInfo.size.h,
                    eImgFmt_BAYER10_BGGR, PURE_RAW,
                    m_num_frames);

      camDp1[i].streamInfos.push_back(streamInfo);
    }

    /* tryBuild */
    status = pmoh.tryBuild(camDp1);
    ASSERT_TRUE(compare(Comparator::GE, "camsys deployment build error", status,
                 (int32_t)isp7::EPipeMgr::NO_ERROR)) << "tryBuild fail.";

    /* allocate buffers and set pipeline info for configure */
    for (int i = 0; i < camDp1.size(); i++) {
      camDp1[i].fdPools =
        std::vector<std::vector<int>>(camDp1[i].streamInfos.size(),
        std::vector<int>(0));
      camDp1[i].mappedBufPools =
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

    /* create sensor pipes */
    std::vector<std::shared_ptr<ISensorPipe>>
      sensorPipes(sensorPipeIds.size(), nullptr);
    for (int i = 0; i < sensorPipeIds.size(); i++) {
      operationResult = pmoh.getSensorPipe(sensorPipeIds[i], sensorPipes[i]);
      ASSERT_TRUE(operationResult) << "get sensorPipe fail.";
    }

    /* Stream On */
    std::shared_ptr<SensorPipeJob> job;
    std::shared_ptr<SensorPipeJobListener> deqListener =
      std::make_shared<SensorPipeJobListener>();

    for (int i = 0; i < sensorPipeIds.size(); i++) {
      int round = 0;
      int controlStep = 0;

      sensorPipes[i]->start(nullptr, deqListener);

      for (int frameIdx = 0; frameIdx < m_num_frames; ++frameIdx) {
        job.reset(new SensorPipeJob(round));

        /* set per-frame sensor control */
        pmoh.useDefaultSensorCtrl(job, controlStep);

        /* set per-frame stream node */
        std::vector<struct DataInfo> dataInfos;
        // for each pipeline belong to a specific sensor
        for (int pd = 0; pd < camDp1.size(); pd++) {
          if (camDp1[pd].sensorId == sensorPipeIds[i]) {
            // for each stream belong to the pipeline
            for (int nodeIdx = 0; nodeIdx < camDp1[pd].fdPools.size();
              nodeIdx++) {
              ASSERT_GT(camDp1[pd].fdPools[nodeIdx].size(), 0)
                << "NodeId(" << camDp1[pd].streamInfos[nodeIdx].nodeId
                << ") get empty fd pool.";
              struct DataInfo dataInfo = {
                  .id = camDp1[pd].streamInfos[nodeIdx].nodeId,
                  .fd = camDp1[pd].fdPools[nodeIdx].at(round),
              };
              dataInfos.push_back(dataInfo);
            }
          }
        }

        pmoh.setPerFrameNode(job, dataInfos);

        license = pipeMgr->acquire();
        sensorPipes[i]->enque(*job, std::move(license));

        operationResult = pmoh.waitSof(sensorPipes[i], msg);
        ASSERT_TRUE(operationResult) << "waitSof fail.";

        ++round;
        ++controlStep;

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    ASSERT_TRUE(deqListener->doneJobs.size() == m_num_frames)
      << "deque incomplete, get only "
      << deqListener->doneJobs.size() << " frames";

    /* streamOff */
    pmoh.streamOffSensorPipes(sensorPipes);
    pmoh.freeMappedBuffer(camDp1);
  });
  main.detach();
  SetTimerTimeout(8000);
}

TEST_F(PipeMgrTest, ApuNoneM2mStream1) {
  m_num_frames = 10;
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
                  m_num_frames);
    camDp1[0].streamInfos.push_back(imgoInfo);
    setStreamInfo(rawiInfo, NODE_ID_RAWI_2, 2328, 1748,
                  eImgFmt_BAYER10_BGGR, PURE_RAW,
                  m_num_frames);
    camDp1[0].streamInfos.push_back(rawiInfo);

    /* tryBuild */
    status = pmoh.tryBuild(camDp1);
    ASSERT_TRUE(compare(Comparator::GE, "camsys deployment build error", status,
                 (int32_t)isp7::EPipeMgr::NO_ERROR)) << "tryBuild fail.";

    /* allocate buffers and set pipeline info for configure */
    for (int i = 0; i < camDp1.size(); i++) {
      camDp1[i].fdPools =
        std::vector<std::vector<int>>(camDp1[i].streamInfos.size(),
        std::vector<int>(0));
      camDp1[i].mappedBufPools =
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

    /* create sensor pipes */
    std::vector<std::shared_ptr<IRawPipe>> rawPipes(camDp1.size(), nullptr);
    for (int i = 0; i < camDp1.size(); i++) {
      operationResult = pmoh.getRawPipe(camDp1[i].rawId, rawPipes[i]);
      ASSERT_TRUE(operationResult) << "get rawPipe fail.";
    }

    /* Stream On */
    std::shared_ptr<RawPipeJob> job;
    std::shared_ptr<RawPipeJobListener> deqListener =
      std::make_shared<RawPipeJobListener>();

    for (int i = 0; i < camDp1.size(); i++) {
      int round = 0;
      int controlStep = 0;
      rawPipes[i]->start(deqListener);

      for (int frameIdx = 0; frameIdx < m_num_frames; ++frameIdx) {
        job.reset(new RawPipeJob(round));

        /* set per-frame stream node */
        // for each pipeline belong to a specific RawPipe
        for (int pd = 0; pd < camDp1.size(); pd++) {
          if (camDp1[pd].rawId == camDp1[i].rawId) {
            // for each stream belong to the pipeline
            for (int nodeIdx = 0; nodeIdx < camDp1[pd].fdPools.size();
              nodeIdx++) {
              ASSERT_GT(camDp1[pd].fdPools[nodeIdx].size(), 0)
                << "NodeId(" << camDp1[pd].streamInfos[nodeIdx].nodeId
                << ") get empty fd pool.";
              struct DataInfo dataInfo = {
                  .id = camDp1[pd].streamInfos[nodeIdx].nodeId,
                  .fd = camDp1[pd].fdPools[nodeIdx].at(round),
              };
              job->node_data.push_back(dataInfo);
            }
          }
        }

        license = pipeMgr->acquire();
        rawPipes[i]->enque(*job, std::move(license));

        ++round;
        ++controlStep;

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
    }

    // wait for deque thread finish deque
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    ASSERT_TRUE(deqListener->doneJobs.size() == m_num_frames)
      << "deque incomplete, get only "
      << deqListener->doneJobs.size() << " frames";

    /* streamOff */
    pmoh.streamOffRawPipes(rawPipes);
    pmoh.freeMappedBuffer(camDp1);
  });
  main.detach();
  SetTimerTimeout(8000);
}

TEST_F(PipeMgrTest, ApuFrameM2mStream1) {
  m_num_frames = 5;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;
  AutoTimer::threadCounter = 1;

  std::thread main([=]() {
    AutoTimer timer(this);
    PipeMgrOperatorHelper pmoh(m_pipemgr, this);

    std::vector<struct pipelineDeplyment> camDp1;
    std::unique_ptr<IRequestLicense> license;

    bool operationResult;
    int32_t status;
    StreamInfo streamInfo1;
    StreamInfo streamInfo2;
    int64_t msg = 0;

    /* set pipelines for tryBuild */
    int numPipeline = 1;
    camDp1 = std::vector<struct pipelineDeplyment>(numPipeline);

    // set sensor for each pipeline ()
    camDp1[0].rawId = 0;
    camDp1[0].engineType = RAW;
    camDp1[0].m2mType = M2mType::m2m;

    // set sensorInfo and streamInfos for each pipeline
    setStreamInfo(streamInfo1, NODE_ID_DRZB2NO_1, 1920, 1080,
                  eImgFmt_BAYER12_BGGR, PURE_RAW,
                  m_num_frames);
    camDp1[0].streamInfos.push_back(streamInfo1);
    setStreamInfo(streamInfo2, NODE_ID_RAWI_2, 1920, 1080,
                  eImgFmt_BAYER12_BGGR, PURE_RAW,
                  m_num_frames);
    camDp1[0].streamInfos.push_back(streamInfo2);

    /* tryBuild */
    status = pmoh.tryBuild(camDp1);
    ASSERT_TRUE(compare(Comparator::GE, "camsys deployment build error", status,
                 (int32_t)isp7::EPipeMgr::NO_ERROR)) << "tryBuild fail.";

    /* allocate buffers and set pipeline info for configure */
    for (int i = 0; i < camDp1.size(); i++) {
      camDp1[i].fdPools =
        std::vector<std::vector<int>>(camDp1[i].streamInfos.size(),
        std::vector<int>(0));
      camDp1[i].mappedBufPools =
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

    /* create sensor pipes */
    std::vector<std::shared_ptr<IRawPipe>> rawPipes(camDp1.size(), nullptr);
    for (int i = 0; i < camDp1.size(); i++) {
      operationResult = pmoh.getRawPipe(camDp1[i].rawId, rawPipes[i]);
      ASSERT_TRUE(operationResult) << "get rawPipe fail.";
    }

    /* Stream On */
    std::shared_ptr<RawPipeJob> job;
    std::shared_ptr<RawPipeJobListener> deqListener =
      std::make_shared<RawPipeJobListener>();

    for (int i = 0; i < camDp1.size(); i++) {
      int round = 0;
      int controlStep = 0;
      rawPipes[i]->start(deqListener);

      for (int frameIdx = 0; frameIdx < m_num_frames; ++frameIdx) {
        job.reset(new RawPipeJob(round));
        job->apuPath = APUPath::APU_FRAME_MODE;
        job->apuToken = -1;
        job->APU_port_selector_out = APUStreamPathControl::AFTER_LTM;

        /* set per-frame stream node */
        // for each pipeline belong to a specific RawPipe
        for (int pd = 0; pd < camDp1.size(); pd++) {
          if (camDp1[pd].rawId == camDp1[i].rawId) {
            // for each stream belong to the pipeline
            for (int nodeIdx = 0; nodeIdx < camDp1[pd].fdPools.size();
              nodeIdx++) {
              ASSERT_GT(camDp1[pd].fdPools[nodeIdx].size(), 0)
                << "NodeId(" << camDp1[pd].streamInfos[nodeIdx].nodeId
                << ") get empty fd pool.";
              struct DataInfo dataInfo = {
                  .id = camDp1[pd].streamInfos[nodeIdx].nodeId,
                  .fd = camDp1[pd].fdPools[nodeIdx].at(round),
              };
              job->node_data.push_back(dataInfo);
            }
          }
        }

        license = pipeMgr->acquire();
        rawPipes[i]->enque(*job, std::move(license));

        ++round;
        ++controlStep;

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
    }

    // wait for deque thread finish deque
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    ASSERT_TRUE(deqListener->doneJobs.size() == m_num_frames)
      << "deque incomplete, get only "
      << deqListener->doneJobs.size() << " frames";

    /* streamOff */
    pmoh.streamOffRawPipes(rawPipes);
    pmoh.freeMappedBuffer(camDp1);
  });
  main.detach();
  SetTimerTimeout(8000);
}

TEST_F(PipeMgrTest, ApuDcM2mStream1) {
  m_num_frames = 5;
  std::shared_ptr<IPipeMgr> pipeMgr = m_pipemgr;
  AutoTimer::threadCounter = 1;

  std::thread main([=]() {
    AutoTimer timer(this);
    PipeMgrOperatorHelper pmoh(m_pipemgr, this);

    std::vector<struct pipelineDeplyment> camDp1;
    std::unique_ptr<IRequestLicense> license;

    bool operationResult;
    int32_t status;
    StreamInfo streamInfo1;
    StreamInfo streamInfo2;
    int64_t msg = 0;
    int64_t apuToken;

    /* set pipelines for tryBuild */
    int numPipeline = 1;
    camDp1 = std::vector<struct pipelineDeplyment>(numPipeline);

    // set sensor for each pipeline
    camDp1[0].rawId = 0;
    camDp1[0].engineType = RAW;
    camDp1[0].m2mType = M2mType::m2m;

    // set sensorInfo and streamInfos for each pipeline
    setStreamInfo(streamInfo1, NODE_ID_YUVO_1, 4000, 3000,
                  eImgFmt_BAYER12_BGGR, PURE_RAW,
                  m_num_frames);
    camDp1[0].streamInfos.push_back(streamInfo1);
    setStreamInfo(streamInfo2, NODE_ID_RAWI_2, 4000, 3000,
                  eImgFmt_BAYER12_BGGR, PURE_RAW,
                  m_num_frames);
    camDp1[0].streamInfos.push_back(streamInfo2);

    /* tryBuild */
    status = pmoh.tryBuild(camDp1);
    ASSERT_TRUE(compare(Comparator::GE, "camsys deployment build error", status,
                 (int32_t)isp7::EPipeMgr::NO_ERROR)) << "tryBuild fail.";

    /* allocate buffers and set pipeline info for configure */
    for (int i = 0; i < camDp1.size(); i++) {
      camDp1[i].fdPools =
        std::vector<std::vector<int>>(camDp1[i].streamInfos.size(),
        std::vector<int>(0));
      camDp1[i].mappedBufPools =
        std::vector<std::vector<std::shared_ptr<mcam::IImageBuffer>>>(
        camDp1[i].streamInfos.size(),
        std::vector<std::shared_ptr<mcam::IImageBuffer>>(0));
    }

    operationResult = pmoh.setConfigure(camDp1);
    ASSERT_TRUE(operationResult) << "setConfig fail.";

    /* configure */
    operationResult = pmoh.configure();
    ASSERT_TRUE(operationResult) << "configure fail.";

    /* APU init */
    operationResult =
      processAPUInit(camDp1[0].mappedBufPools[0][0].get(), apuToken);
    ASSERT_TRUE(operationResult) << "process API init fail.";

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
    std::shared_ptr<RawPipeJobListener> deqListener =
      std::make_shared<RawPipeJobListener>();

    for (int i = 0; i < camDp1.size(); i++) {
      int round = 0;
      int controlStep = 0;
      rawPipes[i]->start(deqListener);

      for (int frameIdx = 0; frameIdx < m_num_frames; ++frameIdx) {
        /* APU inference */
        // mappedBufPools[1] for drzb2 dma buffer
        operationResult = processAPUInference(
                            camDp1[0].mappedBufPools[1][frameIdx].get(),
                            apuToken);
        ASSERT_TRUE(operationResult) << "process API inference fail.";

        job.reset(new RawPipeJob(round));

        job->apuPath = APUPath::APU_DC_RAW;
        job->apuToken = apuToken;
        job->APU_port_selector_in = APUStreamPathControl::AFTER_LTM;
        // out put tag point can be AFTER_LTM or AFTER_BPC
        job->APU_port_selector_out = APUStreamPathControl::AFTER_LTM;

        /* set per-frame stream node */
        // for each pipeline belong to a specific RawPipe
        for (int pd = 0; pd < camDp1.size(); pd++) {
          if (camDp1[pd].rawId == camDp1[i].rawId) {
            // for each stream belong to the pipeline
            for (int nodeIdx = 0; nodeIdx < camDp1[pd].fdPools.size();
              nodeIdx++) {
              ASSERT_GT(camDp1[pd].fdPools[nodeIdx].size(), 0)
                << "NodeId(" << camDp1[pd].streamInfos[nodeIdx].nodeId
                << ") get empty fd pool.";
              struct DataInfo dataInfo = {
                  .id = camDp1[pd].streamInfos[nodeIdx].nodeId,
                  .fd = camDp1[pd].fdPools[nodeIdx].at(round),
              };
              job->node_data.push_back(dataInfo);
            }
          }
        }

        license = pipeMgr->acquire();
        rawPipes[i]->enque(*job, std::move(license));

        ++round;
        ++controlStep;

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
    }

    // wait for deque thread finish deque
    std::this_thread::sleep_for(std::chrono::milliseconds(3000));
    ASSERT_TRUE(deqListener->doneJobs.size() == m_num_frames)
      << "deque incomplete, get only "
      << deqListener->doneJobs.size() << " frames";

    /* streamOff */
    pmoh.streamOffRawPipes(rawPipes);
    pmoh.freeMappedBuffer(camDp1);

    /* APU exit */
    operationResult = processAPUExit(apuToken);
    ASSERT_TRUE(operationResult) << "process API exit fail.";
  });
  main.detach();
  SetTimerTimeout(8000);
}

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam
