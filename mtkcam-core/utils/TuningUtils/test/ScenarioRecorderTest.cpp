/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein is
 * confidential and proprietary to MediaTek Inc. and/or its licensors. Without
 * the prior written permission of MediaTek inc. and/or its licensors, any
 * reproduction, modification, use or disclosure of MediaTek Software, and
 * information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2020. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER
 * ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 * WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 * NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 * RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY,
 * INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES
 * TO LOOK ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
 * RECEIVER EXPRESSLY ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO
 * OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK
 * SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE
 * RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE
 * RELEASED HEREUNDER WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE
 * MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE
 * CHARGE PAID BY RECEIVER TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */
#define LOG_TAG "ScenarioRecorderTest"

#include <mtkcam-interfaces/utils/ScenarioRecorder/IScenarioRecorder.h>
#include <mtkcam-interfaces/utils/ndd/INdd.h>
#include <mtkcam-interfaces/utils/metadata/IMetadata.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/utils/std/Time.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

#include <camera_custom_isp_profile_mapping.h>
#include <tuning_mapping/cam_idx_struct_ext.h>

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <future>
#include <iostream>
#include <random>
#include <thread>
#include <map>
#include <memory>
#include <utility>
#include <vector>

#define MSLEEP(x) std::this_thread::sleep_for(std::chrono::milliseconds(x))

CAM_ULOG_DECLARE_MODULE_ID(MOD_UTILITY);

#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGM_ASSERT("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)

using NSCam::TuningUtils::scenariorecorder::DebugSerialNumInfo;
using NSCam::TuningUtils::scenariorecorder::DecisionParam;
using NSCam::TuningUtils::scenariorecorder::DecisionType;
using NSCam::TuningUtils::scenariorecorder::IScenarioRecorder;
using NSCam::TuningUtils::scenariorecorder::ResultParam;
using NSCam::TuningUtils::scenariorecorder::UserStaticInfo;
using NSCam::TuningUtils::scenariorecorder::DecisionInput;
using NSCam::TuningUtils::scenariorecorder::ExecResultInput;
using NSCam::TuningUtils::INdd;
using NSCam::IMetadata;

#define WRITE_DECISION_RECORD_INTO_FILE_WITH_COUNTR(pHalMeta,               \
                                                    decisionParam, counter, \
                                                    _fmt, _args...)         \
  {                                                                         \
    WRITE_DECISION_LOG_INTO_FILE(pHalMeta, decisionParam, _fmt, ##_args);   \
    counter++;                                                              \
  }

#define WRITE_EXECUTION_RESULT_INTO_FILE_COUNTR(pHalMeta,                    \
                                                _resultParam, counter, _fmt, \
                                                _args...)                    \
  {                                                                          \
    WRITE_EXECUTION_LOG_INTO_FILE(pHalMeta, _resultParam, _fmt, ##_args);    \
    counter++;                                                               \
  }

enum TESTITEM {
  TEST_STRESS = 1,
  TEST_HIDL = 2,
  TEST_HEAVYLOG = 3,
};

template <typename T>
class RandomGenerator {
 public:
  RandomGenerator() {
    mRandomEngine = std::default_random_engine(mRandomDevice());
  }

  T getRandomValue(T start, T end) {
    std::uniform_int_distribution<T> generator(start, end);
    T value = generator(mRandomEngine);
    return value;
  }

 private:
  // Randon generator
  std::random_device mRandomDevice;
  std::default_random_engine mRandomEngine;
};

class ScenarioRecorderTask {
 public:
  ScenarioRecorderTask();
  ~ScenarioRecorderTask();
  void BuildUpAtmsDecision(const IMetadata* pHalMeta);
  void ExecutionResultOfAtms(const IMetadata* pHalMeta,
                             int32_t stage);
  void BuildUpExposureDecision(const IMetadata* pHalMeta);
  void ExecutionResultOfExpoure(const IMetadata* pHalMeta);
  void BuildUpFeatureDecisionAndResult(const IMetadata* pHalMeta);
  inline void CreateNewRequest() {
    mCounter++;
  }

 private:
  int64_t mShutter;
  int32_t mIso;
  int32_t mLv;
  int32_t mCt;
  std::atomic_int mCounter;

  // Randon generator
  std::random_device mRandomDevice;
  std::default_random_engine mRandomEngine;
};

ScenarioRecorderTask::ScenarioRecorderTask()
    : mShutter(0), mIso(0), mLv(0), mCt(0), mCounter(0) {
  mRandomEngine = std::default_random_engine(mRandomDevice());
}

ScenarioRecorderTask::~ScenarioRecorderTask() {
  MY_LOGD("Number of record printed (%d)",
          mCounter.load(std::memory_order_relaxed));
}

void ScenarioRecorderTask::BuildUpAtmsDecision(const IMetadata* pHalMeta) {
  DecisionInput decisionParam;
  decisionParam.staticInfo.sensorId = 0;
  decisionParam.decisionType =
      NSCam::TuningUtils::scenariorecorder::DECISION_ATMS;

  std::uniform_int_distribution<int32_t> isoGenerator(2400, 6000);
  std::uniform_int_distribution<int32_t> lvCtGenerator(1, 13);

  mIso = isoGenerator(mRandomEngine);
  mLv = lvCtGenerator(mRandomEngine);
  mCt = lvCtGenerator(mRandomEngine);

  char stringBuffer[1024] = {};
  int written = 0;

  // ATMS decision (SensorMode)
  decisionParam.staticInfo.moduleId = NSCam::Utils::ULog::MOD_PIPELINE_POLICY;
  WRITE_DECISION_RECORD_INTO_FILE_WITH_COUNTR(
      pHalMeta, decisionParam, mCounter,
      "Sensor mode config as capture sensor mode");
  WRITE_DECISION_RECORD_INTO_FILE_WITH_COUNTR(
      pHalMeta, decisionParam, mCounter,
      "Config preview's MDP output target size (W:1440, H:1080)");

  // ISP profile
  decisionParam.staticInfo.moduleId = NSCam::Utils::ULog::MOD_CAPTURE_P2A;
  WRITE_DECISION_RECORD_INTO_FILE_WITH_COUNTR(
      pHalMeta, decisionParam, mCounter,
      "ISP profile is EIspProfile_AIISP_Capture_Before_Blend");

  // ATMS decision (ISO)
  decisionParam.staticInfo.moduleId = NSCam::Utils::ULog::MOD_3A_FRAMEWORK;
  WRITE_DECISION_RECORD_INTO_FILE_WITH_COUNTR(
      pHalMeta, decisionParam, mCounter,
      "AE calculates ISO as %d", mIso);

  // ATMS decision (lv)
  decisionParam.staticInfo.moduleId = NSCam::Utils::ULog::MOD_3A_FRAMEWORK;
  WRITE_DECISION_RECORD_INTO_FILE_WITH_COUNTR(
      pHalMeta, decisionParam, mCounter,
                                              "AE calculates LV as %d", mLv);

  // ATMS decision (CT)
  decisionParam.staticInfo.moduleId = NSCam::Utils::ULog::MOD_3A_FRAMEWORK;
  WRITE_DECISION_RECORD_INTO_FILE_WITH_COUNTR(
      pHalMeta, decisionParam, mCounter,
      "AE calculates CT as %d", mCt);

  // ATMS decision (Flash)
  decisionParam.staticInfo.moduleId = NSCam::Utils::ULog::MOD_3A_FRAMEWORK;
  WRITE_DECISION_RECORD_INTO_FILE_WITH_COUNTR(
      pHalMeta, decisionParam, mCounter,
      "Detetect flash is off");

  // ATMS decision (APP Mode)
  decisionParam.staticInfo.moduleId = NSCam::Utils::ULog::MOD_3A_FRAMEWORK;
  WRITE_DECISION_RECORD_INTO_FILE_WITH_COUNTR(
      pHalMeta, decisionParam, mCounter,
      "App set app mode as MTKCam");

  // ATMS decision (Face info)
  decisionParam.staticInfo.moduleId = NSCam::Utils::ULog::MOD_FD_NODE;
  WRITE_DECISION_RECORD_INTO_FILE_WITH_COUNTR(
      pHalMeta, decisionParam, mCounter,
      "Detect that there are number of faces in the photo");
}

void ScenarioRecorderTask::ExecutionResultOfAtms(const IMetadata* pHalMeta,
                                                 int32_t stage) {
  ExecResultInput resultParam = {};
  resultParam.staticInfo.sensorId = 0;
  resultParam.staticInfo.moduleId = NSCam::Utils::ULog::MOD_HALISP_REQUEST;
  resultParam.decisionType =
      NSCam::TuningUtils::scenariorecorder::DECISION_ATMS;
  resultParam.stageId = stage;

  WRITE_EXECUTION_RESULT_INTO_FILE_COUNTR(
      pHalMeta, resultParam, mCounter,
      "There are number of faces in the photo");
  WRITE_EXECUTION_RESULT_INTO_FILE_COUNTR(
      pHalMeta, resultParam, mCounter, "APP mode is MTKCam");
  WRITE_EXECUTION_RESULT_INTO_FILE_COUNTR(
      pHalMeta, resultParam, mCounter, "Flash is off");
  WRITE_EXECUTION_RESULT_INTO_FILE_COUNTR(
      pHalMeta, resultParam, mCounter, "CT is %d", mCt);
  WRITE_EXECUTION_RESULT_INTO_FILE_COUNTR(
      pHalMeta, resultParam, mCounter, "LV is %d", mLv);
  WRITE_EXECUTION_RESULT_INTO_FILE_COUNTR(
      pHalMeta, resultParam, mCounter, "Iso is %d", mIso);
  WRITE_EXECUTION_RESULT_INTO_FILE_COUNTR(
      pHalMeta, resultParam, mCounter,
      "ISP profile is EIspProfile_AIISP_Capture_Before_Blend");
  WRITE_EXECUTION_RESULT_INTO_FILE_COUNTR(
      pHalMeta, resultParam, mCounter,
      "Preview's MDP output target size (W:1440, H:1080)");
  WRITE_EXECUTION_RESULT_INTO_FILE_COUNTR(
      pHalMeta, resultParam, mCounter, "Flash is off");
  WRITE_EXECUTION_RESULT_INTO_FILE_COUNTR(
      pHalMeta, resultParam, mCounter,
      "Sensor mode config as capture sensor mode");
}

void ScenarioRecorderTask::BuildUpExposureDecision(
    const IMetadata *pHalMeta) {
  std::uniform_int_distribution<int64_t> exposureGenerator(50000, 100000);
  mShutter = exposureGenerator(mRandomEngine);

  DecisionInput decisionParam;
  decisionParam.staticInfo.sensorId = 0;
  decisionParam.staticInfo.moduleId = NSCam::Utils::ULog::MOD_3A_FRAMEWORK;
  decisionParam.decisionType =
      NSCam::TuningUtils::scenariorecorder::DECISION_AE_EXPOSURE_PARAM;

  WRITE_DECISION_RECORD_INTO_FILE_WITH_COUNTR(
      pHalMeta, decisionParam, mCounter,
      "AE make manual control's exposure parameter as iso %d, shutter %" PRIi64,
      mIso, mShutter);
}

void ScenarioRecorderTask::ExecutionResultOfExpoure(
    const IMetadata* pHalMeta) {
  ExecResultInput resultParam = {};
  resultParam.staticInfo.sensorId = 0;
  resultParam.staticInfo.moduleId = NSCam::Utils::ULog::MOD_LIB_AINR;
  resultParam.decisionType =
      NSCam::TuningUtils::scenariorecorder::DECISION_AE_EXPOSURE_PARAM;
  resultParam.stageId = eStage_AIBC_FE;

  WRITE_EXECUTION_RESULT_INTO_FILE_COUNTR(
      pHalMeta, resultParam, mCounter,
      "AINR get exposure parameter as iso %d, shutter %" PRIi64, mIso,
      mShutter);
}

void ScenarioRecorderTask::BuildUpFeatureDecisionAndResult(
    const IMetadata* pHalMeta) {

  DecisionInput decisionParam;
  decisionParam.staticInfo.sensorId = 0;
  decisionParam.staticInfo.moduleId = NSCam::Utils::ULog::MOD_LIB_AINR;
  decisionParam.decisionType =
      NSCam::TuningUtils::scenariorecorder::DECISION_FEATURE;

  WRITE_DECISION_RECORD_INTO_FILE_WITH_COUNTR(
      pHalMeta, decisionParam, mCounter,
      "Need to trigger AINR because ISO(%d) is greater than threshold: 1600",
      mIso);

  ExecResultInput resultParam = {};
  resultParam.staticInfo.sensorId = 0;
  resultParam.staticInfo.moduleId = NSCam::Utils::ULog::MOD_PIPELINE_POLICY;
  resultParam.stageId = eStage_Feature_Trigger;
  resultParam.decisionType =
      NSCam::TuningUtils::scenariorecorder::DECISION_FEATURE;
  resultParam.writeToHeadline = true;

  WRITE_EXECUTION_RESULT_INTO_FILE_COUNTR(
      pHalMeta, resultParam, mCounter, "Decide to trigger AINR");
}

class FakeCameraDevice {
 public:
  FakeCameraDevice();
  ~FakeCameraDevice() = default;
  void startTest(int32_t requestNum);
  void takeMultiFrameHidlCapture();
  void submmitHeaveyLogs();

 private:
  struct Request {
    explicit Request(int32_t u, int32_t r, int32_t f) {
      mUniqueKey = u;
      mRequestNo = r;
      mFrameNo = f;
      mHalMeta = std::make_unique<IMetadata>();
    }

    int32_t mUniqueKey;
    int32_t mRequestNo;
    int32_t mFrameNo;
    std::unique_ptr<IMetadata> mHalMeta;
  };

  FakeCameraDevice::Request buildRequest(int32_t requestNo,
      int32_t frameNo, bool isCapture);
  void takeMultiFrameCapture(int32_t requestNo);

  int32_t mSensorIndex;
  int32_t mDeviceTimeStamp;
};

FakeCameraDevice::FakeCameraDevice() {
  mSensorIndex = 0;
  mDeviceTimeStamp = NSCam::Utils::TimeTool::getReadableTime();
}

void FakeCameraDevice::startTest(int32_t requestNum) {
  ScenarioRecorderTask task = {};
  for (int32_t reqNo = 0; reqNo < requestNum; reqNo++) {
    if ((reqNo % 10) == 0) {
      using futureFunc = std::future<void>;
      std::vector<futureFunc> jobs;
      auto taskJob = [this](int32_t r) -> void {
        takeMultiFrameCapture(r);
      };
      jobs.push_back(std::async(std::launch::async, taskJob, reqNo));
    } else {
      task.CreateNewRequest();
      RandomGenerator<int32_t> magicNumGen;
      int32_t magicNum = magicNumGen.getRandomValue(1, 2000);
      auto request = buildRequest(reqNo, reqNo, false);
      IMetadata *pHalMeta = request.mHalMeta.get();
      IMetadata::setEntry<MINT32>(pHalMeta,
          MTK_P1NODE_PROCESSOR_MAGICNUM, magicNum);

      task.BuildUpAtmsDecision(pHalMeta);
      task.BuildUpExposureDecision(pHalMeta);
      task.BuildUpFeatureDecisionAndResult(pHalMeta);
      task.ExecutionResultOfExpoure(pHalMeta);
      task.ExecutionResultOfAtms(pHalMeta, NSIspTuning::EStage_Raw2raw);
    }
  }
}

FakeCameraDevice::Request
FakeCameraDevice::buildRequest(int32_t requestNo,
    int32_t frameNo, bool isCapture) {
  FakeCameraDevice::Request request(mDeviceTimeStamp, requestNo, frameNo);
  IMetadata* pHalMeta = request.mHalMeta.get();

  auto recorder = IScenarioRecorder::getInstance();
  recorder->recordNddInfo(mDeviceTimeStamp, requestNo, frameNo, isCapture);

  auto nddUtils = INdd::getInstance();
  nddUtils->update_uniquekey(
      *pHalMeta,
      mDeviceTimeStamp,
      requestNo,
      frameNo);

  return request;
}

void FakeCameraDevice::takeMultiFrameCapture(int32_t requestNo) {
  // Randon generator
  RandomGenerator<int32_t> magicNumGen;
  int32_t magicNumStart = magicNumGen.getRandomValue(1, 2000);

  static constexpr int32_t CAPTURE_NUM = 6;
  ScenarioRecorderTask task = {};
  task.CreateNewRequest();
  for (int32_t i = 0; i < CAPTURE_NUM; i++) {
    auto request = buildRequest(requestNo, i, true);
    IMetadata *pHalMeta = request.mHalMeta.get();

    int32_t magicNum = magicNumStart + i;
    IMetadata::setEntry<MINT32>(pHalMeta,
        MTK_P1NODE_PROCESSOR_MAGICNUM, magicNum);

    task.BuildUpAtmsDecision(pHalMeta);
    task.BuildUpExposureDecision(pHalMeta);

    // Base frame we make feature decision
    if (i == 0) {
      task.BuildUpFeatureDecisionAndResult(pHalMeta);
    }

    task.ExecutionResultOfExpoure(pHalMeta);
    task.ExecutionResultOfAtms(pHalMeta, NSIspTuning::EStage_Raw2raw);
  }

  std::this_thread::sleep_for(std::chrono::milliseconds(500));
}

void FakeCameraDevice::takeMultiFrameHidlCapture() {
  RandomGenerator<int32_t> magicNumGen;
  int32_t magicNumStart = magicNumGen.getRandomValue(1, 2000);

  static constexpr int32_t CAPTURE_NUM = 6;
  ScenarioRecorderTask task = {};
  std::vector<FakeCameraDevice::Request> requests;
  for (int32_t i = 0; i < CAPTURE_NUM; i++) {
    task.CreateNewRequest();
    auto request = buildRequest(i, i, true);
    IMetadata *pHalMeta = request.mHalMeta.get();

    int32_t magicNum = magicNumStart + i;
    IMetadata::setEntry<MINT32>(pHalMeta,
        MTK_P1NODE_PROCESSOR_MAGICNUM, magicNum);
    requests.push_back(std::move(request));
  }

  IMetadata *pTargetHalMeta = requests[0].mHalMeta.get();
  for (int i = 1; i < requests.size(); i++) {
    IMetadata *pRefHalMeta = requests[i].mHalMeta.get();
    auto nddUtils = INdd::getInstance();
    nddUtils->align_uniquekey(*pTargetHalMeta, *pRefHalMeta);
  }

  task.CreateNewRequest();
  for (int32_t i = 0; i < CAPTURE_NUM; i++) {
    IMetadata *pHalMeta = requests[i].mHalMeta.get();
    task.BuildUpAtmsDecision(pHalMeta);
    task.BuildUpExposureDecision(pHalMeta);

    // Base frame we make feature decision
    task.BuildUpFeatureDecisionAndResult(pHalMeta);
    task.ExecutionResultOfExpoure(pHalMeta);
    task.ExecutionResultOfAtms(pHalMeta, NSIspTuning::EStage_Raw2raw);
  }

  std::this_thread::sleep_for(std::chrono::milliseconds(500));
}

void FakeCameraDevice::submmitHeaveyLogs() {
  int32_t reqNo = RandomGenerator<int32_t>().getRandomValue(1, 2000);
  auto request = buildRequest(reqNo, reqNo, true);
  IMetadata *pHalMeta = request.mHalMeta.get();
  IMetadata::setEntry<MINT32>(pHalMeta,
      MTK_P1NODE_PROCESSOR_MAGICNUM, reqNo);

  ScenarioRecorderTask task = {};
  task.CreateNewRequest();

  static constexpr int32_t MAXIMUM_SUBMIT_REQUESTS_NUMBER = 500;
  for (int i = 0; i < MAXIMUM_SUBMIT_REQUESTS_NUMBER; i++) {
    task.BuildUpAtmsDecision(pHalMeta);
    task.BuildUpExposureDecision(pHalMeta);
    task.BuildUpFeatureDecisionAndResult(pHalMeta);
    task.ExecutionResultOfExpoure(pHalMeta);
    task.ExecutionResultOfAtms(pHalMeta, NSIspTuning::EStage_Raw2raw);
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(30));
}

void showUsage(const char* utName) {
  MY_LOGD("Usage: %s", utName);
  MY_LOGD("Stress test: 1");
  MY_LOGD("HIDL test: 2");
  MY_LOGD("Heavy: 3");
}

int main(int argc, char** argv) {
  if (argc != 2) {
    showUsage(argv[0]);
    return 0;
  }

  NSCam::TuningUtils::scenariorecorder::ScenarioRecorderInitializer
      scenarioRecorderInializer;
  FakeCameraDevice device;

  int testCase = ::atoi(argv[1]);
  switch (testCase) {
    case TEST_STRESS:
      device.startTest(100);
      break;
    case TEST_HIDL:
      device.takeMultiFrameHidlCapture();
      break;
    case TEST_HEAVYLOG:
      device.submmitHeaveyLogs();
      break;
    default:
      showUsage(argv[0]);
  }

  std::this_thread::sleep_for(std::chrono::milliseconds(5000));
  return 0;
}
