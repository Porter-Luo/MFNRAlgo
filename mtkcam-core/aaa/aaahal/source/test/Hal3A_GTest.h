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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#ifndef AAA_AAAHAL_SOURCE_TEST_HAL3A_GTEST_H_
#define AAA_AAAHAL_SOURCE_TEST_HAL3A_GTEST_H_

#include <cassert>
#include <memory>
#include <utility>
#include <vector>
#include <string>
#include <list>
#include <map>
#include "gtest/gtest.h"
#include "gtest/internal/gtest-port.h"

#include "common/include/3a_hal_log.h"
#include "aaa/include/Log_util.h"
#include "metadata_helper/MetadataHelper.h"
#include "mtkcam-android/utils/LogicalCam/IHalLogicalDeviceList.h"
#include "mtkcam-android/utils/metastore/IMetadataProvider.h"
#include "mtkcam-core/aaa/aaahal/source/Hal3AFlowCtrl/v1.0/IHal3AFlowCtrlImp.h"
#include "mtkcam-core/aaa/peripheralcontroller/include/IPeripheralController.h"
#include "mtkcam-core/include/mtkcam-core/aaahal/aaa_hal_ctrl/IHal3AListener.h"
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/ICamCoordinator.h"
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/pipeline/utils/stream/Factory.h"
#include "mtkcam-interfaces/utils/LogicalCam/ILogicalCamInfoProvider.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-core/aaa/aaahal/source/test/basicFunction.h"
#include <ITuningDataProvider.h>

#define TEST_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define TEST_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define TEST_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)

using std::pair;
using std::vector;
using NSCam::IHalSensorList;

using mtk::hal3a::v1_0::mtk_3a_param;
using mtk::hal3a::v1_0::mtk_3a_result;
using mtk::hal3a::v1_0::mtk_hal3a_initial_info;
using mtk::hal3a::v1_0::mtk_hal3a_config;
using mtk::hal3a::v1_0::mtk_hal3a_metaset;
using mtk::hal3a::v1_0::mtk_hal3a_setting;
using mtk::hal3a::v1_0::mtk_hal3a_stt_info;

namespace mtk {
namespace hal3a {

class Hal3AGTest : public testing::Test {
 public:
  bool timer_clear;
  bool timer_timeout;
  uint32_t m_excute_time;
  int32_t cameraId = 0;
  std::vector<int32_t> sensorIdList;
  const int32_t RET_OK = 0;

  // To access private function of FlowCtrlImp, we do a lil bit nasty:
  // Yep, make a friend
  EventObserver* m_evt_observer;
  Hal3ANode* m_hal3anode;
  std::shared_ptr<IHal3AFlowCtrl> m_hal3aflow;
  std::shared_ptr<mtk::hal3a::IPeripheralController> m_peripheralctrl;
  std::list<std::shared_ptr<mtk::isphal::v1::ITuningDataProvider>>
      m_tuning_provider;

  static void SetUpTestCase() { TEST_LOGD("test start \n"); }
  static void TearDownTestCase() { TEST_LOGD("test end \n"); }

  Hal3AGTest();
  ~Hal3AGTest() = default;

  void TimerStart();
  void TimerStop();
  void SetTimerTimeout(int delay);

 protected:
  // Must have this overload version, cuz TEST_F doesn't allow passing
  // arguments, hence failed to initialized Hal3AGTest with sensor_index
  void SetUp(int sensor_index);
  void SetUp() override { TEST_LOGD("Hal3A Test setup\n"); }
  void TearDown() override { TEST_LOGD("Hal3A Test teardown\n"); }
  bool Proxy_convertToRequest(
      const mtk_hal3a_metaset& input_metaset,
      mtk_hal3a_metaset* output_metaset,
      mtk_3a_param* output_param,
      mtk_sync3a_control_info* output_sync3a_control_info);
  std::shared_ptr<mtk_3a_frame_info> Proxy_getFrameInfo(uint64_t request_id);
  mtk_3a_result& Proxy_getLatestFinished();
  MetadataHelper& Proxy_getMetaHelper(uint32_t instance_id = 0) {
      return m_hal3anode->m_meta_helper;
  }
  void Proxy_HoldTuningDataProvider(int32_t camera_id);
  static int32_t getSingleCamId();

 private:
  void TestBody() { TEST_LOGD("Hal3A Test body \n"); }
  // -----------Mock Sensor By Ourselves-----------
  class SensorHandle {
   public:
    SensorHandle() = default;
    SensorHandle(const SensorHandle&) = delete;
    SensorHandle& operator=(const SensorHandle&) = delete;
    ~SensorHandle() { closeImpl(); }
    template <typename T>
    void open(const T& sensorIds) {
      if (isOpen) {
        return;
      }
      setSensorIds(sensorIds);
      isOpen = true;
      openImpl();
    }
    void close() { closeImpl(); }
    const auto& getSensorList() const { return mvSensor; }

   private:
    template <typename T>
    std::enable_if_t<
        std::is_constructible_v<std::uint32_t,
                                decltype(std::begin(std::declval<T&>()),
                                         *std::end(std::declval<T&>()))>>
    setSensorIds(const T& sensorIds) {
      mvSensor.reserve(std::size(sensorIds));
      for (auto sensorId : sensorIds) {
        mvSensor.emplace_back(sensorId, nullptr);
      }
    }
    void openImpl() {
      auto pHalSensorList = IHalSensorList::get();
      if (pHalSensorList == nullptr) {
        return;
      }
      auto sensor_amount = pHalSensorList->searchSensors();
      ASSERT_GT(sensor_amount, 0);
      if (mvSensor.size() > sensor_amount) {
        return;
      }
      auto pLogicalDeviceList = MAKE_HalLogicalDeviceList();
      if (pLogicalDeviceList) {
        // auto pRet = NSCam::Utils::Properties::property_set(
        //   "vendor.debug.camera.logicalcam.enable_map", "1");
        auto deviceNum = pLogicalDeviceList->searchDevices();
        auto pProvider = NSCam::ILogicalCamInfoProvider::getInstance();
        if (pProvider == nullptr) {
          return;
        }
        pProvider->reset();

        for (size_t instanceId = 0; instanceId < deviceNum; ++instanceId) {
          NSCam::LogicalCamInfo_T info;
          info.deviceName = std::to_string(instanceId);

          auto driverName = pLogicalDeviceList->queryDriverName(instanceId);
          if (driverName) {
            info.driverName = driverName;
          }

          auto physicSensorIDs = pLogicalDeviceList->getSensorId(instanceId);
          for (auto phyID : physicSensorIDs) {
            info.subIDNames.push_back(std::to_string(phyID));
          }

          pProvider->addDeviceInfo(instanceId, info);
        }
      }
      for (auto& [sensorId, pSensor] : mvSensor) {
        pSensor = pHalSensorList->createSensor("Hal3AGTestUT", 1, &sensorId);
        if (pSensor == nullptr) {
          continue;
        }
        pSensor->powerOn("Hal3AGTestUT", 1, &sensorId);
      }
    }
    void closeImpl() {
      for (auto& [sensorId, pSensor] : mvSensor) {
        if (pSensor == nullptr) {
          continue;
        }
        pSensor->powerOff("Hal3AGTestUT", 1, &sensorId);
        pSensor->destroyInstance("Hal3AGTestUT");
        pSensor = nullptr;
      }
      mvSensor.clear();
      isOpen = false;
    }
    std::vector<std::pair<std::uint32_t, NSCam::IHalSensor*>> mvSensor;
    bool isOpen = false;
  };

 private:
  SensorHandle m_sensor;
  vector<uint32_t> m_sensor_vec;
};

/*******************************************************************************
 * Threads Define for simple preview
 *******************************************************************************/

class fakeRegulator : public basicThread {
 public:
  explicit fakeRegulator(uint32_t sensor_id);
  ~fakeRegulator() = default;
  bool isReadyForRequset(uint64_t req_id);
  bool isReadyForStt();
  bool isNeedGetSetting();
  void readyForSetting(uint64_t req_id);
  void setDueTime(uint32_t due_time) {
    m_due_time_ms = due_time;
  }
  void enableKeyEventTest() {
    m_is_key_event_test = true;
    m_enable_stt = false;
  }
  void enrollKeyReq(uint64_t req_id) {
    std::lock_guard<std::mutex> lock(m_key_req_lock);
    m_key_req_list.push_back(req_id);
  }
  size_t getKeyReqListSize() {
    std::lock_guard<std::mutex> lock(m_key_req_lock);
    return m_key_req_list.size();
  }

 private:
  struct reqEqual {
    uint64_t req_id;
    explicit reqEqual(uint64_t _req_id) : req_id(_req_id) {}
    bool operator()(const std::pair<uint64_t, bool>& lhs) const {
      return lhs.first == req_id;
    }
  };
  void execute();
  bool enqueP1SW();
  bool enqueP1HW(bool on_ready);
  uint32_t m_sensor_idx;
  uint32_t m_due_time_ms = 18;
  bool m_is_key_event_test = false;
  std::atomic<bool> m_enable_stt = true;
  std::atomic<bool> m_hw_enq_success = true;
  std::atomic<bool> m_prev_hw_enq_success = true;
  std::atomic<uint32_t> m_enq_cnt = 2;
  std::shared_ptr<IHal3AFlowCtrl> m_hal3aFlow;
  std::mutex m_req_lock;
  std::mutex m_key_req_lock;
  std::mutex m_setting_lock;
  std::condition_variable_any m_setting_cv;
  std::list<std::pair<uint64_t, bool>> m_req_list;
  // first: request id, second: is checked
  std::list<uint64_t> m_key_req_list;
};

class fake3AListener : public IHal3AListener {
 public:
  explicit fake3AListener(uint32_t sensor_id,
                          std::shared_ptr<fakeRegulator> p_regulator);
  ~fake3AListener() = default;
  // IHal3AListener API
  void notifySettingReady(uint64_t request_id);
  void notifySttBufDone(const std::map<uint64_t, uint32_t>& request_id_map);
  void notifyEarlyResult(uint64_t request_id, NSCam::IMetadata& app_meta) {}
  void notify(E_NOTIFY_ID_T e_id, intptr_t i4_arg1, intptr_t i4_arg2,
              intptr_t i4_arg3) {}
  //
  bool handleSttBuf(uint64_t stt_id, uint32_t stt_type, bool ret_buf = false);

 private:
  bool handleSttList(std::list<uint64_t>& stt_list, uint8_t stt_buf_size,
                     uint64_t stt_id, bool ret_buf);
  uint32_t m_sensor_index;
  std::shared_ptr<fakeRegulator> m_regulator;
  std::mutex m_stt_list_lock;
  std::list<uint64_t> m_aao_list;
  std::list<uint64_t> m_afo_list;
  std::list<uint64_t> m_ai3ao_list;
  std::list<uint64_t> m_camsv_list;
  std::list<uint64_t> m_mraw_list;
  std::list<uint64_t> m_custom_list;
};

class fakeCamP1 : public basicThread {
 protected:
  uint32_t m_sensor_idx;
  uint64_t REQ;
  std::shared_ptr<fake3AListener> m_3a_listener;

 private:
  std::shared_ptr<IHal3AFlowCtrl> m_hal3aFlow;
  mtk_cam_uapi_meta_raw_stats_0 m_fake_aao;
  virtual void execute();
  virtual bool checkOutputMeta(mtk_hal3a_metaset*
                               metaSet __attribute__((unused))) {return true; }

 public:
  explicit fakeCamP1(uint32_t sensor_id,
                     std::shared_ptr<fake3AListener> p_3a_listener);
  virtual ~fakeCamP1() = default;
};

class HQCCamP1 : public fakeCamP1 {
  virtual bool checkOutputMeta(mtk_hal3a_metaset* metaSet);

 public:
  explicit HQCCamP1(uint32_t sensor_id,
          std::shared_ptr<fake3AListener> p_3a_listener)
    : fakeCamP1(sensor_id, p_3a_listener) {}
  virtual ~HQCCamP1() = default;
};

class basicFlow : public testing::Test {
 protected:
  uint32_t m_sensor_idx;
  uint32_t m_rand_seed;
  uint32_t m_frame_num;
  std::unique_ptr<basicThread> m_fake_camp1_thd = nullptr;
  std::shared_ptr<basicThread> m_fake_sttrr_thd = nullptr;
  std::shared_ptr<IHal3AFlowCtrl> m_hal3aFlow;
  std::shared_ptr<fakeRegulator> m_regulator;
  std::shared_ptr<fake3AListener> m_3a_listener;

  void SetUp();
  void TearDown();
  int32_t getSetting(uint64_t req_id);
  void setControl(uint64_t req_id, bool is_initial);

 private:
  std::shared_ptr<mtk::isphal::v1::ITuningDataProvider> m_tuning_provider;

  virtual mtk_hal3a_metaset prepareMetaSet(uint64_t req_id);
  virtual void setThread() {
    m_fake_camp1_thd = std::make_unique<fakeCamP1>(m_sensor_idx, m_3a_listener);
    m_fake_sttrr_thd = m_regulator;
    m_rand_seed =
      time(NULL) ^ std::hash<std::thread::id>{}(std::this_thread::get_id());
    m_regulator->setDueTime(18);
  }
  virtual bool isReadyForFrame(uint32_t frame_id) {
    return (frame_id < m_frame_num);
  }

 public:
  basicFlow();
  void runFlow();
};

class HQCFlow : public basicFlow {
  virtual mtk_hal3a_metaset prepareMetaSet(uint64_t req_id);
  virtual void setThread() {
    m_fake_camp1_thd = std::make_unique<HQCCamP1>(m_sensor_idx, m_3a_listener);
    m_fake_sttrr_thd = m_regulator;
  }
  virtual bool isReadyForFrame(uint32_t frame_id) {
    return (frame_id < m_frame_num);
  }

 public:
  ~HQCFlow() = default;
  void simpleHQC();
};

class keyEventFlow : public basicFlow {
 private:
  mtk_hal3a_metaset prepareMetaSet(uint64_t req_id);
  void setThread() {
    m_fake_camp1_thd = std::make_unique<fakeCamP1>(m_sensor_idx, m_3a_listener);
    m_fake_sttrr_thd = m_regulator;
    m_rand_seed =
      time(NULL) ^ std::hash<std::thread::id>{}(std::this_thread::get_id());
    m_regulator->setDueTime(18);
    m_regulator->enableKeyEventTest();
    setKeyEventTagList();
  }
  bool isReadyForFrame(uint32_t frame_id __attribute__((unused))) {
    return (m_key_event_tag_list.size() > 0) ||
           (m_key_event_tag_list.size() == 0 &&
            m_regulator->getKeyReqListSize() > 0);
  }
  void setKeyEventTagList();
  uint32_t getKeyEventTag();
  std::vector<uint32_t> m_key_event_tag_list;
  bool m_is_next_req_key = false;

 public:
  keyEventFlow() = default;
  ~keyEventFlow() = default;
};

/*******************************************************************************
 * Threads Define for multi preview
 *******************************************************************************/
class BasicFlowThread : public basicThread {
  uint64_t m_sensor_idx;
  uint64_t REQ_ID;
  std::list<uint64_t> stt_id_list;
  std::shared_ptr<IHal3AFlowCtrl> m_hal3aflow;

 public:
  explicit BasicFlowThread(std::string thread_name,
        uint64_t initial_req, uint32_t sensor_id);
  virtual ~BasicFlowThread() = default;
  virtual void execute();
  virtual void resume_padding(uint64_t req);
  uint64_t getReqId() {return REQ_ID;}
  uint64_t getSensorIdx() {return m_sensor_idx;}
  void setReqId(uint64_t req_id) {
    REQ_ID = req_id;
  }
  void pushSttId(uint64_t stt_id) {
    stt_id_list.push_back(stt_id);
  }
  void reset(uint64_t initial_req) {
    REQ_ID = initial_req;
    m_meta_list.clear();
    stt_id_list.clear();
  }
  void paddingDummySttId() {
    uint64_t stt_id = 0x500000000;
    for (int i=0; i < 3; i++) {
      pushSttId(stt_id);
      stt_id = stt_id + 0X100000001;
    }
  }
  uint32_t reqNumNotStartYet() {
    return m_meta_list.size();
  }
  NSCam::Hal3AUTMetadata m_cur_meta;
  std::list<NSCam::Hal3AUTMetadata> m_meta_list;
};

/*******************************************************************************
 * Threads Define for suspend/resume
 *******************************************************************************/
class PauseThread : public basicThread {
  uint64_t m_sensor_idx;
  uint64_t REQ_ID;
  std::shared_ptr<IHal3AFlowCtrl> m_hal3aflow;

 public:
  explicit PauseThread(std::string thread_name, uint64_t initial_req,
                       uint32_t sensor_id);
  virtual ~PauseThread() = default;
  virtual void execute();
  uint64_t getReqId() {return REQ_ID;}
  void setReqId(uint64_t req) {REQ_ID = req;}
};

class ResumeThread : public basicThread {
  uint64_t m_sensor_idx;
  uint64_t REQ_ID = 0x800000003;
  bool m_resume_done = false;
  std::shared_ptr<IHal3AFlowCtrl> m_hal3aflow;
  NSCam::Hal3AUTMetadata m_cur_meta;

 public:
  explicit ResumeThread(std::string thread_name, uint32_t sensor_id);
  virtual ~ResumeThread() = default;
  void setReqId(uint64_t req) {REQ_ID = req;}
  bool check_resumeDone() {
    if (m_resume_done) {
      m_resume_done = false;
      return true;
    } else { return false; }
  }
  virtual void execute();
  std::list<NSCam::Hal3AUTMetadata> m_meta_list;
};
/*******************************************************************************
 * Threads Define for Power On/Off and Black Board
 *******************************************************************************/

/* PowerOn Thread */
class PowerOnThread : public basicThread {
  uint32_t m_sensor_idx;
  std::shared_ptr<IHal3AFlowCtrl> m_hal3aflow;

 public:
  explicit PowerOnThread(std::string thread_name, uint32_t sensor_id);
  virtual ~PowerOnThread() = default;
  virtual void execute();
  uint32_t getSensorIdx() {return m_sensor_idx;}
};

/* PowerOff Thread */
class PowerOffThread : public basicThread {
  uint32_t m_sensor_idx;
  std::shared_ptr<IHal3AFlowCtrl> m_hal3aflow;

 public:
  explicit PowerOffThread(std::string thread_name, uint32_t sensor_id);
  virtual ~PowerOffThread() = default;
  virtual void execute();
};

/* Config + StreamOn + InitialRequest Thread */
class ConfigThread : public basicThread {
  uint32_t m_sensor_idx;
  std::shared_ptr<IHal3AFlowCtrl> m_hal3aflow;
  std::shared_ptr<fakeRegulator> m_regulator;
  std::shared_ptr<fake3AListener> m_3a_listener;

 public:
  explicit ConfigThread(std::string thread_name, uint32_t sensor_id);
  virtual ~ConfigThread() = default;
  virtual void execute();
  std::shared_ptr<fake3AListener> getListener() { return m_3a_listener; }
};

/* StreamOff Thread */
class StreamOffThread : public basicThread {
  uint32_t m_sensor_idx;
  std::shared_ptr<IHal3AFlowCtrl> m_hal3aflow;

 public:
  explicit StreamOffThread(std::string thread_name, uint32_t sensor_id);
  virtual ~StreamOffThread() = default;
  virtual void execute();
};

/* MW Hardware binder thread */
class HWBinderThread : public basicThread {
  uint32_t sensorIdx;
  uint64_t REQ_ID;
  std::shared_ptr<IHal3AFlowCtrl> m_hal3aflow;
  NSCam::Hal3AUTMetadata cur_frame;

 public:
  explicit HWBinderThread(std::string thread_name, uint64_t initial_req);
  virtual ~HWBinderThread() = default;
  virtual void execute();
  void setNewMetadata(NSCam::Hal3AUTMetadata input) {cur_frame = input;}
};

/* MW sttRR thread */
class SttRRThread : public basicThread {
  uint32_t sensorIdx;
  uint64_t STT_ID;
  std::shared_ptr<IHal3AFlowCtrl> m_hal3aflow;
  std::shared_ptr<fake3AListener> m_3a_listener;

 public:
  explicit SttRRThread(std::string thread_name, uint64_t initial_req,
                       std::shared_ptr<fake3AListener> p_3a_listener);
  virtual ~SttRRThread() = default;
  virtual void execute();
};

/* MW EnQ thread */
class EnQThread : public basicThread {
  uint32_t sensorIdx;
  uint64_t REQ_ID;
  std::shared_ptr<IHal3AFlowCtrl> m_hal3aflow;

 public:
  explicit EnQThread(std::string thread_name, uint64_t initial_req);
  virtual ~EnQThread() = default;
  virtual void execute();
};

}  // namespace hal3a
}  // namespace mtk

#endif  // AAA_AAAHAL_SOURCE_TEST_HAL3A_GTEST_H_"
