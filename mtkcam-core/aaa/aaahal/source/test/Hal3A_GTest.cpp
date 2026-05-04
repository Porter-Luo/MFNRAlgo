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

#define LOG_TAG "Hal3AGTest"
#define CAM_ULOG_MODULE_ID "MOD_ULOG"

#include <unistd.h>
#include <cstdint>
#include <cstdlib>
#include <ctime>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>
#include <chrono>
#include <list>
#include "mtkcam-core/aaa/aaahal/source/test/Hal3A_GTest.h"
#include "mtkcam-core/aaa/aaahal/source/test/Hal3AUTMetadata.h"
#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHalBlackBoard.h"
#include "mtkcam-halif/utils/aaa/1.x/I3AProvider.h"
#include "mtkcam-core/aaa/aaahal/include/IISP3ADataPool.h"

using NSCam::Hal3AKeyMeta;
using NSCam::Hal3AUTMetadata;
using mcam::Utils::I3AProvider;
using std::this_thread::sleep_until;

namespace mtk {
namespace hal3a {

Hal3AGTest::Hal3AGTest()
    : timer_clear(false)
    , timer_timeout(false)
    , m_excute_time(0) {
  sensorIdList = getMultiCamId();
  cameraId = sensorIdList[0];
  m_hal3anode = Hal3ANode::getInstance(cameraId);
  // m_hal3aflow = IHal3AFlowCtrl::createInstance(cameraId);
  m_evt_observer = EventObserver::getInstance();
  m_peripheralctrl =
      mtk::hal3a::IPeripheralController::GetInstance(cameraId);
  HAL_LLD1("Hal3AGTest default ctor");
}

void Hal3AGTest::SetUp(int sensor_index) {
  // GET_PROP("vendor.hal3a.mock.enable", m_mock_mode, 0);

  m_excute_time = NSCam::Utils::Properties::property_get_int32(
                  "vendor.hal3a.excute.time", 33000);
  m_sensor_vec.push_back(sensor_index);
  m_sensor.open(m_sensor_vec);
  TEST_LOGD("test setup \n");
}

bool Hal3AGTest::Proxy_convertToRequest(
    const mtk_hal3a_metaset& input_metaset,
    mtk_hal3a_metaset* output_metaset,
    mtk_3a_param* output_param,
    mtk_sync3a_control_info* output_sync3a_control_info) {
  return m_hal3anode->m_meta_helper.convertToRequest(
      input_metaset, output_metaset, output_param, output_sync3a_control_info);
}

std::shared_ptr<mtk_3a_frame_info>
Hal3AGTest::Proxy_getFrameInfo(uint64_t request_id) {
  return m_hal3anode->m_frameinfomgr[request_id];
}

mtk_3a_result& Hal3AGTest::Proxy_getLatestFinished() {
  return m_hal3anode->m_frameinfomgr.getLatestFinished();
}
void Hal3AGTest::Proxy_HoldTuningDataProvider(int32_t camera_id) {
  auto& m_sensor_info = m_hal3anode->m_sensor_info;
  auto& dev = m_sensor_info.sensor_static_info_array.at(camera_id).dev_id;
  auto& sensor_id =\
      m_sensor_info.sensor_static_info_array.at(camera_id).sensor_id;
  m_tuning_provider.push_back(
    mtk::isphal::v1::ITuningDataProvider::createInstance(
      camera_id, dev, CAMSYS_USER_ID, sensor_id));
}

/*******************************************************************************
 * Threads Define
 *******************************************************************************/

std::mutex stream_mutex, off_mutex, pause_mutex;
std::condition_variable streamoff_cv, poweroff_cv, pause_cv;

/* PowerOn Thread */
PowerOnThread::PowerOnThread(std::string thread_name, uint32_t sensor_id)
  : basicThread(thread_name), m_sensor_idx(sensor_id) {
    HAL_LLD1("Get sensorIdx(%d)", m_sensor_idx);
    m_hal3aflow = IHal3AFlowCtrl::createInstance(m_sensor_idx);
}

void PowerOnThread::execute() {
  int32_t ret = 0;
  ret = IPeripheralController::GetInstance(m_sensor_idx)->notifyPowerOn();
  EXPECT_EQ(ret, 0);
  if (usleep(5000) != 0) HAL_LLE1("usleep error");
  ret = m_hal3aflow->notifyPowerOn();
  EXPECT_EQ(ret, 0);
}

/* PowerOff Thread */
PowerOffThread::PowerOffThread(std::string thread_name, uint32_t sensor_id)
  : basicThread(thread_name), m_sensor_idx(sensor_id) {
    m_hal3aflow = IHal3AFlowCtrl::createInstance(m_sensor_idx);
}

void PowerOffThread::execute() {
  int32_t ret = 0, try_cnt = 0;
  ret = m_hal3aflow->notifyPowerOff();
  while (ret == -1 && try_cnt < 10) {  // try 10 times
    std::unique_lock<mutex> lock(off_mutex);
    HAL_LLD1("wait for streamOff...");
    if (poweroff_cv.wait_for(lock, std::chrono::seconds(1))
                        != std::cv_status::timeout) {
      HAL_LLD1("waiting timeout!!");
    }
    // after streamOff notify
    ret = m_hal3aflow->notifyPowerOff();
    try_cnt++;
  }
  EXPECT_EQ(ret, 0);
  if (usleep(5000) != 0) HAL_LLE1("usleep error");
  ret = IPeripheralController::GetInstance(m_sensor_idx)->notifyPowerOff();
  EXPECT_EQ(ret, 0);
}

/* Config + StreamOn + InitialRequest Thread */

ConfigThread::ConfigThread(std::string thread_name, uint32_t sensor_id)
  : basicThread(thread_name), m_sensor_idx(sensor_id) {
    m_hal3aflow = IHal3AFlowCtrl::createInstance(m_sensor_idx);
    m_regulator = std::make_shared<fakeRegulator>(m_sensor_idx);
    m_3a_listener = std::make_shared<fake3AListener>(m_sensor_idx, m_regulator);
}

void ConfigThread::execute() {
  int32_t ret = 0;
  v1_0::mtk_hal3a_config r_3a_config;
  v1_0::mtk_hal3a_initial_info InitInfo;
  r_3a_config.p_3a_listener = m_3a_listener.get();

  memset(&(InitInfo.sensor.ctrl.exposure), 0,
         sizeof(InitInfo.sensor.ctrl.exposure));
  ret = m_hal3aflow->getInitialInfo(r_3a_config, InitInfo);
  EXPECT_EQ(ret, 0);
  if (usleep(1000) != 0) HAL_LLE1("usleep error");
  ret = m_hal3aflow->config(r_3a_config);
  EXPECT_EQ(ret, 0);
  ret = m_hal3aflow->streamOn();
  EXPECT_EQ(ret, 0);

  // output
  mtk_hal3a_setting m_output_setting;
  m_output_setting.raw_meta_va =
    reinterpret_cast<intptr_t>(malloc(sizeof(mtk_cam_uapi_meta_raw_stats_cfg)));
  m_output_setting.driver_setting = new mtk_cam_front_end_setting{};

  NSCam::Hal3AUTMetadata cur_frame;
  cur_frame.m_set.skip_exposure_setting = true;
  cur_frame.m_set.dummy = true;
  uint64_t REQ_ID = 0x500000000;
  for (int i=0; i < 3; i++) {
    m_hal3aflow->setControl(REQ_ID, cur_frame.m_set);
    if (usleep(1000) != 0) HAL_LLE1("usleep error");
    m_hal3aflow->getSetting(REQ_ID, 0, true, m_output_setting);
    REQ_ID = REQ_ID + 0X100000001;
    if (usleep(1000) != 0) HAL_LLE1("usleep error");
  }
  free(reinterpret_cast<void*>(m_output_setting.raw_meta_va));
  delete m_output_setting.driver_setting;
  streamoff_cv.notify_one();
}

/* StreamOff Thread */
StreamOffThread::StreamOffThread(std::string thread_name, uint32_t sensor_id)
  : basicThread(thread_name), m_sensor_idx(sensor_id) {
    m_hal3aflow = IHal3AFlowCtrl::createInstance(m_sensor_idx);
}

void StreamOffThread::execute() {
  int32_t ret = 0, try_cnt = 0;
  ret = m_hal3aflow->streamOff();
  while (ret == -1 && try_cnt < 10) {  // try 10 times
    std::unique_lock<mutex> lock(stream_mutex);
    HAL_LLD1("wait for streamOn...");
    if (streamoff_cv.wait_for(lock, std::chrono::seconds(1))
                        != std::cv_status::timeout) {
      HAL_LLD1("waiting timed out");
    }
    // after streamOn notify
    ret = m_hal3aflow->streamOff();
    try_cnt++;
  }
  poweroff_cv.notify_one();
  EXPECT_EQ(ret, 0);
}

/* MW Hardware binder thread */
HWBinderThread::HWBinderThread(std::string thread_name, uint64_t initial_req)
  : basicThread(thread_name), REQ_ID(initial_req) {
    sensorIdx = getMultiCamId()[0];
    m_hal3aflow = IHal3AFlowCtrl::createInstance(sensorIdx);
}

void HWBinderThread::execute() {
  int32_t ret = 0;
  ret = m_hal3aflow->setControl(REQ_ID, cur_frame.m_set);
  EXPECT_EQ(ret, 0);
  REQ_ID += 0x100000001;
}

/* MW sttRR thread */
SttRRThread::SttRRThread(std::string thread_name, uint64_t initial_req,
                         std::shared_ptr<fake3AListener> p_3a_listener)
  : basicThread(thread_name), STT_ID(initial_req) {
    sensorIdx = getMultiCamId()[0];
    m_hal3aflow = IHal3AFlowCtrl::createInstance(sensorIdx);
    m_3a_listener = p_3a_listener;
}

void SttRRThread::execute() {
  int32_t ret = 0;
  mtk_hal3a_metaset m_output_metaset;
  mtk::hal3a::v1_0::mtk_hal3a_stt_info m_stt_buffer = {
    .flag.stt_active_items = (Mtk3ASttTypeId::kAAO) | (Mtk3ASttTypeId::kAFO),
    .sof_timestamp = 0,
    .aao.buf = {},
  };

  m_stt_buffer.flag.request_id = STT_ID;
  if (m_3a_listener->handleSttBuf(m_stt_buffer.flag.request_id,
                                  m_stt_buffer.flag.stt_active_items)) {
    ret = m_hal3aflow->setSttBuffer(m_stt_buffer);
    EXPECT_EQ(ret, 0);
    ret = m_hal3aflow->getResult(STT_ID, &m_output_metaset);
    EXPECT_EQ(ret, 0);
  } else {
    CAM_ULOGM_ASSERT(false, "Acquire SttBuf fail!");
  }

    STT_ID += 0x100000001;
}

/* MW EnQ thread */
EnQThread::EnQThread(std::string thread_name, uint64_t initial_req)
  : basicThread(thread_name), REQ_ID(initial_req) {
    sensorIdx = getMultiCamId()[0];
    m_hal3aflow = IHal3AFlowCtrl::createInstance(sensorIdx);
}

void EnQThread::execute() {
  int32_t ret = 0;
  // output
  mtk_hal3a_setting m_output_setting;
  m_output_setting.raw_meta_va =
    reinterpret_cast<intptr_t>(malloc(sizeof(mtk_cam_uapi_meta_raw_stats_cfg)));
  m_output_setting.driver_setting = new mtk_cam_front_end_setting{};

  ret = m_hal3aflow->getSetting(REQ_ID, 0, true, m_output_setting);
  while (ret == -1) {
    if (usleep(15000) != 0) HAL_LLE1("usleep error");
    ret = m_hal3aflow->getSetting(REQ_ID, 0, true, m_output_setting);
  }
  EXPECT_EQ(ret, 0);
  free(reinterpret_cast<void*>(m_output_setting.raw_meta_va));
  delete m_output_setting.driver_setting;
  REQ_ID += 0x100000001;
}

/*******************************************************************************
 * basicFlow and HQCFlow Define
 *******************************************************************************/
fake3AListener::fake3AListener(uint32_t sensor_id,
                               std::shared_ptr<fakeRegulator> p_regulator)
  : m_sensor_index(sensor_id),
    m_regulator(p_regulator) {
}

void fake3AListener::notifySettingReady(uint64_t request_id) {
  m_regulator->readyForSetting(request_id);
}

void fake3AListener::notifySttBufDone(
  const std::map<uint64_t, uint32_t>& request_id_map) {
  for (auto& [stt_id, stt_type] : request_id_map) {
    if (!handleSttBuf(stt_id, stt_type, true))
      HAL_LLE1("Return SttBuf fail!");
  }
}

bool fake3AListener::handleSttBuf(uint64_t stt_id, uint32_t stt_type,
                                  bool ret_buf) {
  if (stt_type & Mtk3ASttTypeId::kAAO) {
    if (handleSttList(m_aao_list, 6, stt_id, ret_buf)) {
      stt_type &= ~Mtk3ASttTypeId::kAAO;
      HAL_LLSD1("Handle AAO OK!");
    } else {
      HAL_LLE1("Handle AAO fail!");
    }
  }
  if (stt_type & Mtk3ASttTypeId::kAFO) {
    if (handleSttList(m_afo_list, 6, stt_id, ret_buf)) {
      stt_type &= ~Mtk3ASttTypeId::kAFO;
      HAL_LLSD1("Handle AFO OK!");
    } else {
      HAL_LLE1("Handle AFO fail!");
    }
  }
  if (stt_type & Mtk3ASttTypeId::kAi3aO) {
    if (handleSttList(m_ai3ao_list, 6, stt_id, ret_buf)) {
      stt_type &= ~Mtk3ASttTypeId::kAi3aO;
      HAL_LLSD1("Handle Ai3aO OK!");
    } else {
      HAL_LLE1("Handle Ai3aO fail!");
    }
  }
  if (stt_type & Mtk3ASttTypeId::kCamsv) {
    if (handleSttList(m_camsv_list, 6, stt_id, ret_buf)) {
      stt_type &= ~Mtk3ASttTypeId::kCamsv;
      HAL_LLSD1("Handle Camsv OK!");
    } else {
      HAL_LLE1("Handle Camsv fail!");
    }
  }
  if (stt_type & Mtk3ASttTypeId::kMraw) {
    if (handleSttList(m_mraw_list, 6, stt_id, ret_buf)) {
      stt_type &= ~Mtk3ASttTypeId::kMraw;
      HAL_LLSD1("Handle Mraw OK!");
    } else {
      HAL_LLE1("Handle Mraw fail!");
    }
  }
  if (stt_type & Mtk3ASttTypeId::kCustomAAO) {
    if (handleSttList(m_custom_list, 6, stt_id, ret_buf)) {
      stt_type &= ~Mtk3ASttTypeId::kCustomAAO;
      HAL_LLSD1("Handle CustomAAO OK!");
    } else {
      HAL_LLE1("Handle CustomAAO fail!");
    }
  }
  return stt_type ? false : true;
}

bool fake3AListener::handleSttList(std::list<uint64_t>& stt_list,
                                   uint8_t stt_buf_size, uint64_t stt_id,
                                   bool ret_buf) {
  if (ret_buf) {
    std::lock_guard<std::mutex> lock(m_stt_list_lock);
    auto it = std::find(stt_list.begin(), stt_list.end(), stt_id);
    if (it != stt_list.end()) {
      stt_list.erase(it);
      HAL_LLSD1("SttBuf(#%#lx/#%u) is returned!", stt_id, (uint32_t)stt_id);
    } else {
      HAL_LLE1("Returning nonexistent SttBuf(#%#lx/#%u)!",
               stt_id, (uint32_t)stt_id);
      return false;
    }
  } else {
    for (uint32_t i = 1; i <= 101; i++) {
      m_stt_list_lock.lock();
      if (stt_list.size() < stt_buf_size) {
        stt_list.push_back(stt_id);
        m_stt_list_lock.unlock();
        break;
      } else {
        m_stt_list_lock.unlock();
        if (i <= 100) {
          HAL_LLW1("Waiting for SttBuf the %u times...", i);
          if (usleep(10 * 1000) != 0) HAL_LLE1("usleep error");
        } else {
          HAL_LLE1("SttBuf NOT returned!");
          return false;
        }
      }
    }
  }
  return true;
}

fakeRegulator::fakeRegulator(uint32_t sensor_id)
  : basicThread("fakeSttRR"),
    m_sensor_idx(sensor_id),
    m_hal3aFlow(IHal3AFlowCtrl::createInstance(m_sensor_idx)) {
}

bool fakeRegulator::isReadyForRequset(uint64_t req_id) {
  std::lock_guard<std::mutex> lock(m_req_lock);
  if (m_req_list.size() < 2) {
    bool setting_ready = false;
    m_req_list.push_back({req_id, setting_ready});
  } else {
    HAL_LLW1("Too many Requests(%lu), can't get more!", m_req_list.size());
    return false;
  }
  return true;
}

bool fakeRegulator::isReadyForStt() {
  bool ret = m_prev_hw_enq_success;
  m_prev_hw_enq_success = m_hw_enq_success.load();
  m_hw_enq_success = false;
  return m_enable_stt && ret;
}

bool fakeRegulator::isNeedGetSetting() {
  std::lock_guard<std::mutex> lock(m_req_lock);
  return (m_req_list.size() > 0) ? true : false;
}

void fakeRegulator::readyForSetting(uint64_t req_id) {
  std::lock_guard<std::mutex> lock(m_req_lock);
  auto it = std::find_if(m_req_list.begin(), m_req_list.end(),
                         reqEqual(req_id));
  if (it != m_req_list.end()) {
    it->second = true;
    m_setting_cv.notify_one();
  } else {
    HAL_LLE1("Notify nonexistent Req(#%#lx) setting ready!", req_id);
  }
}

void fakeRegulator::execute() {
  std::cv_status wait_result = std::cv_status::no_timeout;
  {
    std::unique_lock<std::mutex> lock(m_setting_lock);
    wait_result =
      m_setting_cv.wait_for(m_setting_lock,
                            std::chrono::milliseconds(m_due_time_ms));
  }
  bool due = wait_result == std::cv_status::timeout;
  bool sw_enq_success = false;
  if (m_enq_cnt < 2) {
    uint64_t req_id = -1;
    bool on_ready = false;
    std::list<uint64_t>::iterator key_it = m_key_req_list.end();
    mtk_hal3a_setting hal3a_setting;
    hal3a_setting.raw_meta_va = reinterpret_cast<intptr_t>
                  (malloc(sizeof(mtk_cam_uapi_meta_raw_stats_cfg)));
    hal3a_setting.driver_setting = new mtk_cam_front_end_setting{};
    {
      std::lock_guard<std::mutex> lock(m_req_lock);
      auto& req = m_req_list.front();
      req_id = req.first;
      on_ready = req.second;
    }
    if (m_is_key_event_test) {
      std::lock_guard<std::mutex> lock(m_key_req_lock);
      if (m_key_req_list.size()) {
        key_it = std::find(m_key_req_list.begin(), m_key_req_list.end(),
                           req_id);
      }
    }
    due = on_ready ? false : due;
    if (m_hal3aFlow->getSetting(req_id, req_id , on_ready, hal3a_setting)
        == -1) {
      HAL_LLW1("getSetting -1!");
      if (m_is_key_event_test) {
        CAM_ULOGM_ASSERT(key_it != m_key_req_list.end(),
                         "Req(#%#lx) is not key event but getSetting -1!",
                         req_id);
        {
          std::lock_guard<std::mutex> lock(m_req_lock);
          m_req_list.pop_front();
        }
        {
          std::lock_guard<std::mutex> lock(m_key_req_lock);
          m_key_req_list.pop_front();
        }
        m_enq_cnt++;
      }
    } else {
      if (m_is_key_event_test) {
        CAM_ULOGM_ASSERT(key_it == m_key_req_list.end(),
                         "Req(#%#lx) is key event but no getSetting -1!",
                         req_id);
      }
      sw_enq_success = enqueP1SW();
      if (sw_enq_success) {
        std::lock_guard<std::mutex> lock(m_req_lock);
        m_req_list.pop_front();
        m_enq_cnt++;
      } else {
        HAL_LLW1("SW enque fail!");
      }
    }
    free(reinterpret_cast<void*>(hal3a_setting.raw_meta_va));
    delete hal3a_setting.driver_setting;
  }
  if (m_prev_hw_enq_success)
    m_enq_cnt--;
  if (m_enq_cnt > 0) {
    /*
    if enq_cnt = 1 and SW enque succeed, means will enque HW with
    current setting and probability of enque success will depend on due.
    Otherwise, will enque HW with previous setting, so force due to false.
    */
    due = (m_enq_cnt == 1 && sw_enq_success) ? due : false;
    m_hw_enq_success = enqueP1HW(due);
    if (!m_hw_enq_success)
      HAL_LLW1("HW enque fail! due(%u)", due);
  } else {
    m_hw_enq_success = false;
    HAL_LLW1("No HW enque! enq_cnt(%u)", m_enq_cnt.load());
  }
}

bool fakeRegulator::enqueP1SW() {
  uint32_t sw_enq_fail_freq = NSCam::Utils::Properties::property_get_int32(
    "vendor.hal3atest.swenqfail.freq", 100);
  return (rand_r(&m_rand_seed) % sw_enq_fail_freq > 0);
}

bool fakeRegulator::enqueP1HW(bool due) {
  uint32_t hw_enq_fail_freq = NSCam::Utils::Properties::property_get_int32(
    "vendor.hal3atest.hwenqfail.freq", 100);
  uint32_t due_hw_enq_fail_freq = NSCam::Utils::Properties::property_get_int32(
    "vendor.hal3atest.duehwenqfail.freq", 30);
  uint32_t denom = due ? due_hw_enq_fail_freq : hw_enq_fail_freq;
  return (rand_r(&m_rand_seed) % denom > 0);
}

fakeCamP1::fakeCamP1(uint32_t sensor_id,
                     std::shared_ptr<fake3AListener> p_3a_listener)
  : basicThread("fakeCAMP1"),
    m_sensor_idx(sensor_id),
    REQ(PRIMARY_REQ),
    m_3a_listener(p_3a_listener),
    m_hal3aFlow(IHal3AFlowCtrl::createInstance(m_sensor_idx)),
    m_fake_aao{} {
}

void fakeCamP1::execute() {
  mtk::hal3a::v1_0::mtk_hal3a_stt_info stt_buffer = {
    .sof_timestamp = 0,
    .flag.request_id = REQ,
    .flag.stt_active_items = (Mtk3ASttTypeId::kAAO) |
                             (Mtk3ASttTypeId::kAFO) |
                             (Mtk3ASttTypeId::kAi3aO) |
                             (Mtk3ASttTypeId::kCamsv) |
                             (Mtk3ASttTypeId::kMraw),
    .aao.buf = &m_fake_aao,
  };
  if (NSCam::Utils::Properties::property_get_int32(
        "vendor.hal3atest.customstt.enable", 0)) {
    stt_buffer.flag.stt_active_items |= Mtk3ASttTypeId::kCustomAAO;
  }
  if (m_3a_listener->handleSttBuf(stt_buffer.flag.request_id,
                                  stt_buffer.flag.stt_active_items)) {
    m_hal3aFlow->setSttBuffer(stt_buffer);
    mtk_hal3a_metaset output_metaset;
    m_hal3aFlow->getResult(REQ, &output_metaset);
    EXPECT_TRUE(checkOutputMeta(&output_metaset));
    REQ += REQ_DIFF;
  } else {
    CAM_ULOGM_ASSERT(false, "Acquire SttBuf fail!");
  }
}

bool HQCCamP1::checkOutputMeta(mtk_hal3a_metaset* metaSet) {
  if (REQ & NON_HQC_PREFIX) return true;

  HAL_LLD1("Check HQC output data REQ:%lx", REQ);

  MBOOL is_hqc = false;
  int64_t HQC_request_id = 0;
  IMetadata::Memory DBGINFO_AAA, DBGINFO_ISP;
  IMetadata metaExif;

  metaSet->halMeta.burstRead([&](const IMetadata::BurstEntry& entry) {
    if (entry.readEntry<MBOOL>(MTK_3A_HIGH_QUALITY_CAPTURE, is_hqc))
      HAL_LLE1("is hqc flag is not on");

    if (entry.readEntry<int64_t>(MTK_3A_HIGH_QUALITY_CAPTURE_P2_ID,
                                HQC_request_id))
      HAL_LLE1("No HQC_request_id in meta");

    if (entry.readEntry<IMetadata>(MTK_3A_EXIF_METADATA, metaExif))
      HAL_LLE1("There is no metaExif");

    return 0;
  });

  metaExif.burstRead([&](const IMetadata::BurstEntry& entry) {
    if (entry.readEntry<IMetadata::Memory>(MTK_3A_EXIF_DBGINFO_AAA_DATA,
                                           DBGINFO_AAA))
      HAL_LLE1("There is no AAA debug info");

    if (entry.readEntry<IMetadata::Memory>(MTK_3A_EXIF_DBGINFO_ISP_DATA,
                                           DBGINFO_ISP))
      HAL_LLE1("There is no ISP debug info");

    if (DBGINFO_AAA.size() == 0 || DBGINFO_ISP.size() == 0)
      HAL_LLE1("DBG info is empty!");

    return 0;
  });

  if (!is_hqc || HQC_request_id != REQ)
    HAL_LLE1("HQC data may be wrong is_hqc %d, HQC_request_id %lx, REQ:%lx",
      is_hqc, HQC_request_id, REQ);

  uint8_t has_value3A = 0, has_valueISP = 0;
  for (uint32_t index = 0; index < DBGINFO_AAA.size() && !has_value3A; ++index)
    has_value3A = DBGINFO_AAA.itemAt(index);

  for (uint32_t index = 0; index < DBGINFO_ISP.size() && !has_valueISP; ++index)
    has_valueISP = DBGINFO_ISP.itemAt(index);

  if (!has_value3A) HAL_LLE1("3A DBG info is default");
  if (!has_valueISP) HAL_LLE1("ISP DBG info is default");

  return is_hqc && HQC_request_id == REQ && has_value3A && has_valueISP;
}

basicFlow::basicFlow()
  : m_sensor_idx(getMultiCamId()[0]),
    m_frame_num(NSCam::Utils::Properties::property_get_int32(
      "vendor.hal3atest.frame.num", 32)),
    m_hal3aFlow(IHal3AFlowCtrl::createInstance(m_sensor_idx)),
    m_regulator(std::make_shared<fakeRegulator>(m_sensor_idx)),
    m_3a_listener(std::make_shared<fake3AListener>(m_sensor_idx, m_regulator)) {
}

void basicFlow::SetUp() {
  NSCam::NSMetadataProviderManager::add(m_sensor_idx,
          NSCam::IMetadataProvider::create(m_sensor_idx));

  m_hal3aFlow->notifyPowerOn();
  IPeripheralController::GetInstance(m_sensor_idx)->notifyPowerOn();

  setThread();
  mtk_hal3a_config r_3a_config;
  r_3a_config.p_3a_listener = m_3a_listener.get();
  v1_0::mtk_hal3a_initial_info InitInfo;
  memset(&(InitInfo.sensor.ctrl.exposure), 0,
         sizeof(InitInfo.sensor.ctrl.exposure));
  m_hal3aFlow->getInitialInfo(r_3a_config, InitInfo);
  m_hal3aFlow->config(r_3a_config);
  m_hal3aFlow->streamOn();

  // sensorID (1894) and dev (1) may changed,
  // They could be found in sensor_static_info_array
  // The purpose of calling tuning provider is make 3A thread run smoothly
  m_tuning_provider = isphal::v1::ITuningDataProvider::createInstance(
        m_sensor_idx, 1, CAMSYS_USER_ID, 1894);
}

void basicFlow::TearDown() {
  m_hal3aFlow->streamOff();
  m_hal3aFlow->notifyPowerOff();
  IPeripheralController::GetInstance(m_sensor_idx)->notifyPowerOff();
}

int32_t basicFlow::getSetting(uint64_t req_id) {
  mtk_hal3a_setting hal3a_setting;
  hal3a_setting.raw_meta_va = reinterpret_cast<intptr_t>
                (malloc(sizeof(mtk_cam_uapi_meta_raw_stats_cfg)));
  hal3a_setting.driver_setting = new mtk_cam_front_end_setting{};
  int32_t res = m_hal3aFlow->getSetting(req_id, req_id , false, hal3a_setting);
  free(reinterpret_cast<void*>(hal3a_setting.raw_meta_va));
  delete hal3a_setting.driver_setting;
  return res;
}

mtk_hal3a_metaset
basicFlow::prepareMetaSet(uint64_t req_id __attribute__((unused))) {
  NSCam::Hal3AUTMetadata cur_frame;
  UPDATE_ENTRY_SINGLE(&cur_frame.m_set.halMeta, MTK_3A_FEATURE_AE_TARGET_MODE,
                      (int32_t)0);
  return cur_frame.m_set;
}

// if request_id is multiple of 4, then perform HQC.
mtk_hal3a_metaset HQCFlow::prepareMetaSet(uint64_t req_id) {
  NSCam::Hal3AUTMetadata cur_frame;
  if (req_id & NON_HQC_PREFIX) return cur_frame.m_set;
  cur_frame.m_set.appMeta.burstWrite([&](IMetadata::BurstEntry& entry) {
    entry.writeEntry<uint8_t>(MTK_CONTROL_CAPTURE_INTENT,
                              MTK_CONTROL_CAPTURE_INTENT_STILL_CAPTURE);
  });

  cur_frame.m_set.halMeta.burstWrite([&](IMetadata::BurstEntry& entry) {
    entry.writeEntry<uint8_t>(MTK_HAL_REQUEST_REQUIRE_EXIF, true);
    entry.writeEntry<uint8_t>(MTK_HAL_REQUEST_HIGH_QUALITY_CAP, true);
  });

  return cur_frame.m_set;
}

void HQCFlow::simpleHQC() {
  uint64_t REQ = PRIMARY_REQ;
  for (uint32_t i = 0; i < 3; ++i, REQ += REQ_DIFF) {
    setControl(REQ, true);
    getSetting(REQ);
  }

  setControl(REQ, false);

  mtk::hal3a::v1_0::mtk_hal3a_stt_info m_stt_buffer = {
    .flag.request_id = REQ,
    .flag.stt_active_items = (Mtk3ASttTypeId::kAAO) | (Mtk3ASttTypeId::kAFO),
  };

  uint64_t STT_ID = PRIMARY_REQ;
  uint64_t HQC_ID = 0;
  for (uint32_t i = 0; i < 3; ++i, REQ += REQ_DIFF, STT_ID += REQ_DIFF) {
    if (!(REQ & NON_HQC_PREFIX)) HQC_ID = REQ;
    setControl(REQ, false);
    m_stt_buffer.flag.request_id = STT_ID;
    m_hal3aFlow->setSttBuffer(m_stt_buffer);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    getSetting(REQ);
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(30));

  for (uint32_t i = 0; i < 3; ++i, STT_ID += REQ_DIFF) {
    m_stt_buffer.flag.request_id = STT_ID;
    m_hal3aFlow->setSttBuffer(m_stt_buffer);
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(30));

  mtk_hal3a_metaset output_metaset;
  HAL_LLD1("HQC ID: %lx (it should be multiple of 4)", HQC_ID);
  m_hal3aFlow->getResult(HQC_ID, &output_metaset);

  MBOOL is_hqc = false;
  output_metaset.halMeta.burstRead([&](const IMetadata::BurstEntry& entry) {
    if (entry.readEntry<MBOOL>(MTK_3A_HIGH_QUALITY_CAPTURE, is_hqc))
      HAL_LLE1("is hqc flag is not on");
    return 0;
  });
  ASSERT_TRUE(is_hqc);
}

void  basicFlow::setControl(uint64_t req_id, bool is_initial) {
  mtk_hal3a_metaset inputMeta = prepareMetaSet(req_id);
  inputMeta.skip_exposure_setting = is_initial;
  m_hal3aFlow->setControl(req_id, inputMeta);
}

void basicFlow::runFlow() {
  uint64_t REQ = 0;

  // initial request
  for (REQ = PRIMARY_REQ; REQ < FIRST_REAL_REQ; REQ += REQ_DIFF) {
    setControl(REQ, true);
    getSetting(REQ);
  }

  // first real request
  REQ = FIRST_REAL_REQ;
  if (m_regulator->isReadyForRequset(REQ)) {
    setControl(REQ, false);
    REQ += REQ_DIFF;
  }

  // streaming
  uint32_t sof_id = 0;
  while (isReadyForFrame(sof_id)) {
    const auto start_time = std::chrono::steady_clock::now();
    HAL_LLD1("sensor:%u Vsirq: %u", m_sensor_idx, sof_id);

    if (m_regulator->isNeedGetSetting())
      m_fake_sttrr_thd->pushTask(0);

    if (m_regulator->isReadyForStt())
      m_fake_camp1_thd->pushTask((rand_r(&m_rand_seed) & 0x4fff) + 5000);

    if (m_regulator->isReadyForRequset(REQ)) {
      sleep_until(
        start_time + std::chrono::milliseconds(rand_r(&m_rand_seed) % 18));
      setControl(REQ, false);
      REQ += REQ_DIFF;
    }

    sleep_until(start_time + std::chrono::milliseconds(33));

    sof_id++;
  }
}

mtk_hal3a_metaset keyEventFlow::prepareMetaSet(uint64_t req_id) {
  NSCam::Hal3AUTMetadata cur_frame;
  UPDATE_ENTRY_SINGLE(&cur_frame.m_set.halMeta, MTK_3A_FEATURE_AE_TARGET_MODE,
                      (int32_t)0);
  if (m_is_next_req_key) {
    m_regulator->enrollKeyReq(req_id);
    m_is_next_req_key = false;
  } else if (req_id >= FIRST_REAL_REQ) {
    uint32_t tag = getKeyEventTag();
    if (tag != 0) {
      m_regulator->enrollKeyReq(req_id);
      if (tag == MTK_CONTROL_CAPTURE_INTENT) {
        UPDATE_ENTRY_SINGLE(&cur_frame.m_set.appMeta, tag,
                            (uint8_t)MTK_CONTROL_CAPTURE_INTENT_STILL_CAPTURE);
        m_is_next_req_key = false;
      } else if (tag == MTK_CONTROL_AE_PRECAPTURE_TRIGGER) {
        cur_frame.set_ae_precapture();
        m_is_next_req_key = true;
      } else if (tag == MTK_CONTROL_AF_TRIGGER) {
        cur_frame.set_af_trigger();
        m_is_next_req_key = true;
      } else if (tag == MTK_HDR_PROLONG_FRAME_LENGTH) {
        UPDATE_ENTRY_SINGLE(&cur_frame.m_set.halMeta, tag, (int32_t)1);
        m_is_next_req_key = false;
      } else if (tag == MTK_3A_FORCE_CALCULATION_DONE) {
        UPDATE_ENTRY_SINGLE(&cur_frame.m_set.halMeta, tag, (uint8_t)1);
        m_is_next_req_key = false;
      } else if (tag == MTK_MULTICAM_SENSOR_RECONFIG_LIST) {
        int32_t sensor_mode_list[2] = {static_cast<int32_t>(m_sensor_idx), 7};
        UPDATE_ENTRY_ARRAY(&cur_frame.m_set.halMeta, tag, sensor_mode_list, 2);
        m_is_next_req_key = false;
      }
    }
  }
  return cur_frame.m_set;
}

void keyEventFlow::setKeyEventTagList() {
  m_key_event_tag_list.push_back(MTK_CONTROL_CAPTURE_INTENT);
  m_key_event_tag_list.push_back(MTK_CONTROL_AE_PRECAPTURE_TRIGGER);
  m_key_event_tag_list.push_back(MTK_CONTROL_AF_TRIGGER);
  m_key_event_tag_list.push_back(MTK_MULTICAM_SENSOR_RECONFIG_LIST);
  m_key_event_tag_list.push_back(MTK_HDR_PROLONG_FRAME_LENGTH);
  m_key_event_tag_list.push_back(MTK_3A_FORCE_CALCULATION_DONE);
}

uint32_t keyEventFlow::getKeyEventTag() {
  size_t size = m_key_event_tag_list.size();
  if ((size > 0) && (rand_r(&m_rand_seed) % 3 == 1)) {
    size_t idx = rand_r(&m_rand_seed) % size;
    uint32_t tag = m_key_event_tag_list[idx];
    HAL_LLD1("size/idx/tag(%lu/%lu/%u)", size, idx, tag);
    m_key_event_tag_list.erase(m_key_event_tag_list.begin() + idx);
    return tag;
  }
  return 0;
}

// Threads for multi-cam tests
BasicFlowThread::BasicFlowThread(std::string thread_name,
      uint64_t initial_req, uint32_t sensor_id)
  : basicThread(thread_name), REQ_ID(initial_req), m_sensor_idx(sensor_id) {
    m_hal3aflow = IHal3AFlowCtrl::createInstance(sensor_id);
}

void BasicFlowThread::resume_padding(uint64_t req) {
  stt_id_list.clear();
  // output
  mtk_hal3a_setting output_setting;
  output_setting.raw_meta_va =
    reinterpret_cast<intptr_t>(malloc(sizeof(mtk_cam_uapi_meta_raw_stats_cfg)));
  output_setting.driver_setting = new mtk_cam_front_end_setting{};

  NSCam::Hal3AUTMetadata cur_frame;
  cur_frame.m_set.skip_exposure_setting = true;
  REQ_ID = req;
  m_hal3aflow->setControl(REQ_ID, cur_frame.m_set);
  pushSttId(REQ_ID);
  if (usleep(1000) != 0) HAL_LLE1("usleep error");
  m_hal3aflow->getSetting(REQ_ID, 0, true, output_setting);
  REQ_ID = REQ_ID + 0X100000001;
  if (usleep(1000) != 0) HAL_LLE1("usleep error");
  cur_frame.m_set.dummy = true;
  for (int i = 0; i < 2; i++) {
    req = REQ_ID|0Xffffffff;
    m_hal3aflow->setControl(req, cur_frame.m_set);
    pushSttId(req);
    if (usleep(1000) != 0) HAL_LLE1("usleep error");
    m_hal3aflow->getSetting(req, 0, true, output_setting);
    REQ_ID = REQ_ID + 0X100000001;
    if (usleep(15000) != 0) HAL_LLE1("usleep error");
  }
  free(reinterpret_cast<void*>(output_setting.raw_meta_va));
  delete output_setting.driver_setting;
}

void BasicFlowThread::execute() {
  const auto start_time = std::chrono::steady_clock::now();
  // output
  mtk_hal3a_setting m_output_setting;
  m_output_setting.raw_meta_va =
    reinterpret_cast<intptr_t>(malloc(sizeof(mtk_cam_uapi_meta_raw_stats_cfg)));
  m_output_setting.driver_setting = new mtk_cam_front_end_setting{};
  // stt
  mtk_hal3a_metaset m_output_metaset;
  mtk::hal3a::v1_0::mtk_hal3a_stt_info m_stt_buffer = {
    .flag.stt_active_items = (Mtk3ASttTypeId::kAAO),
    .sof_timestamp = 0,
  };
  mtk::hal3a::v1_0::mtk_hal3a_stt_info m_stt_buffer_af = {
    .flag.stt_active_items = (Mtk3ASttTypeId::kAFO),
    .sof_timestamp = 0,
  };
  if (!m_meta_list.empty()) {
    m_cur_meta = m_meta_list.front();
    m_meta_list.pop_front();
  } else {
    HAL_LLD1("Meta list for setCtrl is empty!");
  }

  m_hal3aflow->setControl(REQ_ID, m_cur_meta.m_set);
  pushSttId(REQ_ID);
  uint64_t stt_Id = stt_id_list.front();
  stt_id_list.pop_front();
  m_stt_buffer_af.flag.request_id = stt_Id;
  m_hal3aflow->setSttBuffer(m_stt_buffer_af);
  m_stt_buffer.flag.request_id = stt_Id;
  m_hal3aflow->setSttBuffer(m_stt_buffer);

  sleep_until(start_time + std::chrono::milliseconds(10));
  m_hal3aflow->getResult(stt_Id, &m_output_metaset);

  sleep_until(start_time + std::chrono::milliseconds(18));
  if (REQ_ID > 0x900000000)
    m_hal3aflow->getSetting(REQ_ID-0x100000001, 0, true, m_output_setting);

  free(reinterpret_cast<void*>(m_output_setting.raw_meta_va));
  delete m_output_setting.driver_setting;
  REQ_ID += 0x100000001;
  sleep_until(start_time + std::chrono::milliseconds(33));
}

PauseThread::PauseThread(std::string thread_name, uint64_t initial_req,
                         uint32_t sensor_id)
  : basicThread(thread_name), REQ_ID(initial_req), m_sensor_idx(sensor_id) {
    m_hal3aflow = IHal3AFlowCtrl::createInstance(m_sensor_idx);
}

void PauseThread::execute() {
  int32_t ret = 0, try_cnt = 0;
  m_hal3aflow->pause(REQ_ID);
  pause_cv.notify_one();
}

ResumeThread::ResumeThread(std::string thread_name, uint32_t sensor_id)
  : basicThread(thread_name), m_sensor_idx(sensor_id) {
    m_hal3aflow = IHal3AFlowCtrl::createInstance(m_sensor_idx);
}

void ResumeThread::execute() {
  int32_t ret = 0, try_cnt = 0;
  std::unique_lock<mutex> lock(pause_mutex);
  HAL_LLD1("wait for pause...");
  if (pause_cv.wait_for(lock, std::chrono::seconds(1))
                        != std::cv_status::timeout) {
    HAL_LLE1("resume waiting timed out");
  }
  // after pause notify
  m_hal3aflow->notifyPeripheralResume();

  mtk_hal3a_config r_3a_config;
  m_hal3aflow->lightWeightReConfig(r_3a_config);

  if (!m_meta_list.empty()) {
    m_cur_meta = m_meta_list.front();
    m_meta_list.pop_front();
  } else {
    HAL_LLD1("Meta list for sync2ASetting is empty!");
  }
  m_hal3aflow->sync2ASetting(REQ_ID, m_cur_meta.m_set);
  mtk_hal3a_initial_info InitInfo;
  memset(&(InitInfo.sensor.ctrl.exposure), 0,
         sizeof(InitInfo.sensor.ctrl.exposure));
  m_hal3aflow->getInitialInfo(r_3a_config, InitInfo);
  m_hal3aflow->resume();
  m_hal3aflow->waitPeripheralResumeDone();

  m_resume_done = true;
}

/*******************************************************************************
 * TEST Define
 *******************************************************************************/

TEST_F(Hal3AGTest, PowerOn_Basic) {
  /* Hal3A UT Codes Goes Here */
  PowerOnThread powerOn("poweron_thread", cameraId);
  ConfigThread configStreamOn("config_thread", cameraId);
  PowerOffThread powerOff("poweroff_thread", cameraId);
  StreamOffThread streamOff("streamoff_thread", cameraId);

  powerOn.pushTask(1000);
  configStreamOn.pushTask(5000);
  streamOff.pushTask(800000);
  powerOff.pushTask(1000000);
  if (usleep(2000000) != 0) HAL_LLE1("usleep error");
  /* Hal3A UT Codes Ends Here */
  HAL_LLD1("PowerOn Basic TEST done");
  ///-----------------
}

TEST_F(Hal3AGTest, PowerOn_Stability) {
  /* Hal3A UT Codes Goes Here */
  PowerOnThread powerOn("poweron_thread", cameraId);
  ConfigThread configStreamOn("config_thread", cameraId);
  PowerOffThread powerOff("poweroff_thread", cameraId);
  StreamOffThread streamOff("streamoff_thread", cameraId);

  // mutation test 1: test getInitialinfo faster than powerOn
  // HAL_LLD1("Test getInitialInfo faster than powerOn");
  // powerOn.pushTask(5000);
  // configStreamOn.pushTask(5000);
  // streamOff.pushTask(500000);
  // powerOff.pushTask(1000000);
  // if (usleep(2000000) != 0) HAL_LLE1("usleep error");

  // mutation test 2: test streamOff faster than streamOn
  HAL_LLD1("Test streamOff faster than streamOn");
  powerOn.pushTask(1000);
  configStreamOn.pushTask(100000);
  streamOff.pushTask(100000);
  powerOff.pushTask(2000000);
  if (usleep(4000000) != 0) HAL_LLE1("usleep error");

  // mutation test 2: test powerOff faster than streamOff
  HAL_LLD1("Test powerOff faster than streamOff");
  powerOn.pushTask(1000);
  configStreamOn.pushTask(100000);
  streamOff.pushTask(1000000);
  powerOff.pushTask(800000);
  if (usleep(2000000) != 0) HAL_LLE1("usleep error");

  /* Hal3A UT Codes Ends Here */
  HAL_LLD1("PowerOn Stability TEST done");
  ///-----------------
}

TEST_F(basicFlow, SimplePreview_Basic) {
  runFlow();
}

TEST_F(keyEventFlow, KeyEvent_Basic) {
  runFlow();
}

// single thread, make sure HQC would not trigger assertion
TEST_F(HQCFlow, Simple_HQC) {
  simpleHQC();
}

// multi-thread, make sure HQC HQC would not trigger assertion
// and data would filled correctly
TEST_F(HQCFlow, HQC_Stability) {
  runFlow();
}

TEST_F(Hal3AGTest, BlackboardRW_Basic) {
  PowerOnThread powerOn("poweron_thread", cameraId);
  ConfigThread configStreamOn("config_thread", cameraId);
  PowerOffThread powerOff("poweroff_thread", cameraId);
  StreamOffThread streamOff("streamoff_thread", cameraId);
  HWBinderThread hwBinder("hwbinder_thread", 0x800000003);
  EnQThread EnQ("enq_thread", 0x800000003);
  SttRRThread sttRR("sttRR_thread", 0x500000000, configStreamOn.getListener());

  powerOn.pushTask(1000);
  configStreamOn.pushTask(5000);

  /* Hal3A UT Codes Goes Here */
  if (usleep(1500000) != 0) HAL_LLE1("usleep error");
  uint64_t REQ_ID = 0, STT_ID = 0;
  uint64_t sensor_idx = powerOn.getSensorIdx();
  Proxy_HoldTuningDataProvider(cameraId);

  // test read board static
  auto& board_static = (*IHalBlackboard::getInstance(sensor_idx))
                                .readBoardStatic();
  EXPECT_EQ(board_static.pd_blk_info.size() > 0, true);
  EXPECT_EQ(board_static.isUpdateDone, true);

  REQ_ID = 0x800000003;
  STT_ID = 0x500000000;
  for (int32_t i=0; i < 5; i++) {
    hwBinder.pushTask(2000);
    sttRR.pushTask(12000);
    EnQ.pushTask(55000);
    if (usleep(33000) != 0) HAL_LLE1("usleep error");

    // normal test 1: read board from stt id
    auto& board_slot1 = (*IHalBlackboard::getInstance(sensor_idx))
                                .at(mtk_dependency_type::kAFODep, 0);
    const mtk_hal3a_stt_info& AFO_info =
      *reinterpret_cast<const mtk_hal3a_stt_info*>(board_slot1.AFOgroup.data());
    EXPECT_EQ((int32_t)AFO_info.flag.request_id, (int32_t)STT_ID);

    // normal test 2: read board from req id
    auto& board_slot = (*IHalBlackboard::getInstance(sensor_idx))
                                .readBoard(REQ_ID);
    EXPECT_EQ((int32_t)board_slot.request_id, (int32_t)REQ_ID);

    // normal test 3: read board metaset
    auto& board_metaset = (*IHalBlackboard::getInstance(sensor_idx))
                                .getBoardMeta(REQ_ID);
    EXPECT_EQ(board_metaset.appMeta.count() > 0, true);
    REQ_ID += 0x100000001;
    STT_ID += 0x100000001;
  }
  HAL_LLD1("Streaming done");
  /* Hal3A UT Codes Ends Here */
  if (usleep(500000) != 0) HAL_LLE1("usleep error");

  streamOff.pushTask(20000);
  powerOff.pushTask(100000);
  if (usleep(150000) != 0) HAL_LLE1("usleep error");
  HAL_LLD1("BlackboardRW Basic TEST done");
  ///-----------------
}

TEST_F(Hal3AGTest, BlackboardRW_Stability) {
  PowerOnThread powerOn("poweron_thread", cameraId);
  ConfigThread configStreamOn("config_thread", cameraId);
  PowerOffThread powerOff("poweroff_thread", cameraId);
  StreamOffThread streamOff("streamoff_thread", cameraId);
  HWBinderThread hwBinder("hwbinder_thread", 0x800000003);
  EnQThread EnQ("enq_thread", 0x800000003);
  SttRRThread sttRR("sttRR_thread", 0x500000000, configStreamOn.getListener());

  powerOn.pushTask(1000);
  configStreamOn.pushTask(8000);

  /* Hal3A UT Codes Goes Here */
  if (usleep(1500000) != 0) HAL_LLE1("usleep error");
  uint64_t REQ_ID = 0, STT_ID = 0;
  uint64_t sensor_idx = powerOn.getSensorIdx();
  Proxy_HoldTuningDataProvider(cameraId);

  // test read board static before write
  // auto& board_static = (*IHalBlackboard::getInstance(sensor_idx))
  //                               .readBoardStatic();
  // EXPECT_EQ(board_static.isUpdateDone, true);

  if (usleep(1500000) != 0) HAL_LLE1("usleep error");
  REQ_ID = 0x800000003;
  STT_ID = 0x500000000;
  for (int32_t i=0; i < 5; i++) {
    hwBinder.pushTask(2000);
    EnQ.pushTask(55000);
    // mutation test 1: read board from req id before setControl
    auto& board_slot = (*IHalBlackboard::getInstance(sensor_idx))
                                .readBoard(REQ_ID);
    EXPECT_NE((int32_t)board_slot.request_id, (int32_t)REQ_ID);
    // mutation test 2: read board metaset before setControl
    // auto& board_metaset = (*IHalBlackboard::getInstance(sensor_idx))
    //                             .getBoardMeta(REQ_ID);
    // EXPECT_NE(board_metaset.appMeta.count() > 0, true);

    sttRR.pushTask(12000);
    if (i > 0) {
      // mutation test 3: read board from stt id before setSttBuffer
      auto& board_slot1 = (*IHalBlackboard::getInstance(sensor_idx))
                                  .at(mtk_dependency_type::kAAODep, 0);
      const mtk_hal3a_stt_info& AAO_info = *reinterpret_cast<
            const mtk_hal3a_stt_info*>(board_slot1.AAOgroup.data());
      EXPECT_NE((int32_t)AAO_info.flag.request_id, (int32_t)STT_ID);
    }

    REQ_ID += 0x100000001;
    STT_ID += 0x100000001;
    if (usleep(33000) != 0) HAL_LLE1("usleep error");
  }
  HAL_LLD1("Streaming done");
  /* Hal3A UT Codes Ends Here */
  if (usleep(500000) != 0) HAL_LLE1("usleep error");

  streamOff.pushTask(20000);
  powerOff.pushTask(100000);
  if (usleep(150000) != 0) HAL_LLE1("usleep error");
  HAL_LLD1("BlackboardRW Stability TEST done");
  ///-----------------
}

TEST_F(Hal3AGTest, CheckUpdateAppMeta_Basic) {
  PowerOnThread powerOn("poweron_thread", cameraId);
  ConfigThread configStreamOn("config_thread", cameraId);
  PowerOffThread powerOff("poweroff_thread", cameraId);
  StreamOffThread streamOff("streamoff_thread", cameraId);
  HWBinderThread hwBinder("hwbinder_thread", 0x800000003);
  EnQThread EnQ("enq_thread", 0x800000003);
  SttRRThread sttRR("sttRR_thread", 0x500000000, configStreamOn.getListener());

  powerOn.pushTask(1000);
  configStreamOn.pushTask(5000);
  if (usleep(1500000) != 0) HAL_LLE1("usleep error");
  /* Hal3A UT Codes Goes Here */
  uint64_t sensor_idx = powerOn.getSensorIdx();
  uint64_t REQ_ID = 0x800000003;
  Proxy_HoldTuningDataProvider(cameraId);

  for (int32_t i=0; i < 2; i++) {
    hwBinder.pushTask(2000);
    sttRR.pushTask(12000);
    EnQ.pushTask(55000);
    if (usleep(33000) != 0) HAL_LLE1("usleep error");
    switch (i) {
      case 0: {
        // 1) prepare Metadata Tag and update struct
        mtk_hal3a_flash_info flash_perframe = {
          .pv_exp = 5, .pv_afe = 10, .pv_isp = 15,
        };
        // 2) call UpdateAppMeta Function
        uint32_t ret = I3AProvider::getInstance(sensor_idx)->\
          UpdateAppMetaInfo<mtk_hal3a_flash_info>(
                          MTK_3A_FLASH_PERFRAME_RESULT, flash_perframe);
        EXPECT_EQ(ret, 0);
        break;
      }
      case 1: {
        // 3) read from metadata
        auto& metaset = (*IHalBlackboard::getInstance(sensor_idx))
                                .getBoardMeta(REQ_ID);
        IMetadata::Memory flash_mem;
        if (IMetadata::getEntry<IMetadata::Memory>(
          &(metaset.appMeta), MTK_3A_FLASH_PERFRAME_RESULT, flash_mem)) {
          // cast struct from Memory
          mtk_hal3a_flash_info* flash_info =
            reinterpret_cast<mtk_hal3a_flash_info*>(flash_mem.editArray());
          EXPECT_EQ(flash_info->pv_exp, 5);
          EXPECT_EQ(flash_info->pv_afe, 10);
          EXPECT_EQ(flash_info->pv_isp, 15);
          HAL_LLD1("Check Custom Update Metadata Done: info(%d/%d/%d)",
                flash_info->pv_exp, flash_info->pv_afe, flash_info->pv_isp);
        } else {
          HAL_LLD1("REQ(#0x%lx/%d) getEntry Fail!", REQ_ID, (int32_t)REQ_ID);
        }
        break;
      }
      default:
        break;
    }
    REQ_ID += 0x100000001;
  }
  HAL_LLD1("Streaming done");
  /* Hal3A UT Codes Ends Here */
  if (usleep(500000) != 0) HAL_LLE1("usleep error");

  streamOff.pushTask(20000);
  powerOff.pushTask(100000);
  if (usleep(150000) != 0) HAL_LLE1("usleep error");
  HAL_LLD1("CheckUpdateAppMeta TEST done");
}

TEST_F(Hal3AGTest, CheckReadPdBlockInfo_Basic) {
  PowerOnThread powerOn("poweron_thread", cameraId);
  ConfigThread configStreamOn("config_thread", cameraId);
  PowerOffThread powerOff("poweroff_thread", cameraId);
  StreamOffThread streamOff("streamoff_thread", cameraId);

  powerOn.pushTask(1000);
  configStreamOn.pushTask(5000);
  if (usleep(1500000) != 0) HAL_LLE1("usleep error");
  /* Hal3A UT Codes Goes Here */
  uint64_t sensor_idx = powerOn.getSensorIdx();

  // 1) prepare init sensor info
  mtk::hal3a::SensorInitialDynamicInfo mock_sensor_init_info;
  mock_sensor_init_info.by_sensor_mode_info[0].pd_blk_info.i4OffsetX = 10;
  mock_sensor_init_info.by_sensor_mode_info[0].pd_blk_info.i4OffsetY = 20;
  mock_sensor_init_info.by_sensor_mode_info[0].pd_blk_info.i4PitchX = 30;
  mock_sensor_init_info.by_sensor_mode_info[0].pd_blk_info.i4PitchY = 40;

  // 2) write sensor info to static board
  (*IHalBlackboard::getInstance(sensor_idx))
  .initBoardStaticSensor(reinterpret_cast<void*>(&mock_sensor_init_info));

  // 3) get const blackboard slot
  vector<mcam::Utils::PdBlockInfoT> pdInfo;
  auto ret = (*I3AProvider::getInstance(sensor_idx))
                              .readPdBlockInfo(pdInfo);

  EXPECT_EQ(pdInfo[0].i4OffsetX, 10);
  EXPECT_EQ(pdInfo[0].i4OffsetY, 20);
  EXPECT_EQ(pdInfo[0].i4PitchX, 30);
  EXPECT_EQ(pdInfo[0].i4PitchY, 40);
  /* Hal3A UT Codes Ends Here */
  if (usleep(500000) != 0) HAL_LLE1("usleep error");

  streamOff.pushTask(20000);
  powerOff.pushTask(100000);
  if (usleep(150000) != 0) HAL_LLE1("usleep error");
  HAL_LLD1("CheckReadPdBlockInfo TEST done");
}

TEST_F(Hal3AGTest, MetadataTransfer_Basic) {
  PowerOnThread powerOn("poweron_thread", cameraId);
  PowerOffThread powerOff("poweroff_thread", cameraId);

  powerOn.pushTask(1000);
  if (usleep(150000) != 0) HAL_LLE1("usleep error");
  /* Hal3A UT Codes Goes Here */
  NSCam::Hal3AUTMetadata cur_frame;
  mtk_hal3a_metaset m_output_metaset;
  mtk_3a_param m_output_param;
  mtk_sync3a_control_info m_output_sync3a_control_info;

  NSCam::Hal3ATransferMeta MetaMWget;
  MetaMWget.simMWInputMeta(cur_frame);

  Proxy_convertToRequest(cur_frame.m_set, &m_output_metaset, &m_output_param,
                         &m_output_sync3a_control_info);
  HAL_LLD1("Proxy_convertToRequest done");
  MetaMWget.dump(m_output_param);
  EXPECT_EQ(MetaMWget.check(m_output_param), true);

  /* Hal3A UT Codes Ends Here */
  if (usleep(500000) != 0) HAL_LLE1("usleep error");

  powerOff.pushTask(100000);
  if (usleep(150000) != 0) HAL_LLE1("usleep error");
  HAL_LLD1("MetadataTransfer TEST done");
}

TEST_F(Hal3AGTest, CheckReturnMetadata_Basic) {
  PowerOnThread powerOn("poweron_thread", cameraId);
  ConfigThread configStreamOn("config_thread", cameraId);
  PowerOffThread powerOff("poweroff_thread", cameraId);
  StreamOffThread streamOff("streamoff_thread", cameraId);
  HWBinderThread hwBinder("hwbinder_thread", 0x800000003);
  EnQThread EnQ("enq_thread", 0x800000003);
  SttRRThread sttRR("sttRR_thread", 0x500000000, configStreamOn.getListener());

  powerOn.pushTask(1000);
  configStreamOn.pushTask(5000);
  if (usleep(1500000) != 0) HAL_LLE1("usleep error");
  /* Hal3A UT Codes Goes Here */
  uint64_t sensor_idx = powerOn.getSensorIdx();

  NSCam::Hal3AUTMetadata cur_frame;
  cur_frame.set_ae_precapture();

  hwBinder.setNewMetadata(cur_frame);
  hwBinder.pushTask(2000);
  EnQ.pushTask(55000);
  for (int32_t i=0; i < 4; i++) {
    sttRR.pushTask(12000);
    if (usleep(50000) != 0) HAL_LLE1("usleep error");
  }
  HAL_LLD1("Streaming done");

  uint64_t REQ_ID = 0x800000003;
  shared_ptr<mtk_3a_frame_info> cur_frame_info = Proxy_getFrameInfo(REQ_ID);
  if (!cur_frame_info) HAL_LLE1("get nullptr");
  HAL_LLD1("Proxy_getFrameInfo done");

  NSCam::Hal3AKeyMeta MetaP1get = {}, MetaModulesReturned = {};
  if (cur_frame_info) {
    mtk_hal3a_metaset& metaset = (*IHalBlackboard::getInstance(sensor_idx))
                                  .getBoardMeta(cur_frame_info->request_id);
    MetaP1get.simP1get(metaset.appMeta,
                      metaset.halMeta);
    mtk_3a_result& mtk_3a_result_buffer = Proxy_getLatestFinished();
    HAL_LLD1("Proxy_getLatestFinished done");
    MetaModulesReturned.simMgrsReturned(cur_frame_info,
                                        mtk_3a_result_buffer,
                                        Proxy_getMetaHelper().getStaticInfo());
    HAL_LLD1("Proxy_getMetaHelper done");
    MetaP1get.dump();
    MetaModulesReturned.dump();

    EXPECT_EQ(MetaP1get == MetaModulesReturned, true);

    cur_frame_info = nullptr;
  }

  /* Hal3A UT Codes Ends Here */
  if (usleep(500000) != 0) HAL_LLE1("usleep error");

  streamOff.pushTask(20000);
  powerOff.pushTask(100000);
  if (usleep(150000) != 0) HAL_LLE1("usleep error");
  HAL_LLD1("CheckReturnMetadata TEST done");
}

TEST_F(Hal3AGTest, Get3AInfo_Basic) {
  PowerOnThread powerOn("poweron_thread", cameraId);
  ConfigThread configStreamOn("config_thread", cameraId);
  PowerOffThread powerOff("poweroff_thread", cameraId);
  StreamOffThread streamOff("streamoff_thread", cameraId);

  powerOn.pushTask(1000);
  configStreamOn.pushTask(5000);
  /* Hal3A UT Codes Goes Here */
  uint64_t sensor_idx = powerOn.getSensorIdx();
  std::shared_ptr<IHal3AFlowCtrl> m_hal3aflow =\
            IHal3AFlowCtrl::createInstance(sensor_idx);
  mtk::hal3a::mtk_hal3a_info hal3AInfo;

  // mutation test 1: get3AInfo before config
  HAL_LLD1("Test get3AInfo before config");
  int32_t ret = m_hal3aflow->get3AInfo(&hal3AInfo);
  EXPECT_NE(ret, 0);
  if (usleep(1000000) != 0) HAL_LLE1("usleep error");

  // mutation test 2: get3AInfo at config stage
  HAL_LLD1("Test get3AInfo at config stage");
  ret = m_hal3aflow->get3AInfo(&hal3AInfo);
  EXPECT_EQ(ret, 0);
  if (usleep(500000) != 0) HAL_LLE1("usleep error");

  // normal test: get3AInfo at streamOn stage
  HAL_LLD1("Test get3AInfo at streamOn stage");
  mtk_3a_result& mtk_3a_result_buffer = Proxy_getLatestFinished();
  HAL_LLD1("Proxy_getLatestFinished done");
  ret = m_hal3aflow->get3AInfo(&hal3AInfo);
  EXPECT_EQ(ret, 0);
  if (ret == 0) {
    EXPECT_EQ(0 == std::memcmp(
              &mtk_3a_result_buffer.ae_result.perframe_output,
              &hal3AInfo.ae_info, sizeof(hal3AInfo.ae_info)), true);
    EXPECT_EQ(0 == std::memcmp(
              &mtk_3a_result_buffer.awb_result.perframe_output,
              &hal3AInfo.awb_info, sizeof(hal3AInfo.awb_info)), true);
    EXPECT_EQ(0 == std::memcmp(
              &mtk_3a_result_buffer.af_result.perframe_output,
              &hal3AInfo.af_info, sizeof(hal3AInfo.af_info)), true);
    EXPECT_EQ(0 == std::memcmp(
              &mtk_3a_result_buffer.flash_result.perframe_output,
              &hal3AInfo.flash_info, sizeof(hal3AInfo.flash_info)), true);
    EXPECT_EQ(0 == std::memcmp(
              &mtk_3a_result_buffer.ai3a_result.perframe_output,
              &hal3AInfo.ai3a_info, sizeof(hal3AInfo.ai3a_info)), true);
  }
  streamOff.pushTask(800000);
  powerOff.pushTask(1000000);
  if (usleep(800000) != 0) HAL_LLE1("usleep error");
  // mutation test 3: get3AInfo after streamOff
  HAL_LLD1("Test get3AInfo after streamOff");
  // Get 3A result at config stage! => should be fix!
  ret = m_hal3aflow->get3AInfo(&hal3AInfo);
  EXPECT_EQ(ret, 0);
  /* Hal3A UT Codes Ends Here */
  if (usleep(1500000) != 0) HAL_LLE1("usleep error");
  HAL_LLD1("Get3AInfo Basic TEST done");
  ///-----------------
}

TEST_F(Hal3AGTest, CheckISP3APool) {
  IISP3ADataPool* data_pool = IISP3ADataPool::GetInstance(0);
  const auto start_time = std::chrono::steady_clock::now();
  std::atomic<uint64_t> request_id(PRIMARY_REQ);
  std::atomic<bool> thread_running(true);
  vector<std::thread> thread_vector(4);

  thread_vector[0] = std::thread([&] () {
    uint32_t seed = time(NULL);
    if (seed == -1) HAL_LLE1("get time error");
    while (thread_running.load(std::memory_order_relaxed)) {
      std::this_thread::sleep_for(
           std::chrono::milliseconds(rand_r(&seed) % 30));
      data_pool->clearData(kData2A);
    }
  });

  thread_vector[1] = std::thread([&] () {
    uint32_t seed = time(NULL);
    if (seed == -1) HAL_LLE1("get time error");
    while (thread_running.load(std::memory_order_relaxed)) {
      std::this_thread::sleep_for(std::chrono::milliseconds(rand_r(&seed) % 3));
      data_2a temp_2a_data;
      temp_2a_data.stt_isp_info.aao_width =
                         request_id.load(std::memory_order_relaxed) >> 32;
      data_pool->setData(request_id.fetch_add(REQ_DIFF,
                         std::memory_order_relaxed), temp_2a_data);
    }
  });

  thread_vector[2] = std::thread([&] () {
    uint32_t seed = time(NULL);
    if (seed == -1) HAL_LLE1("get time error");
    data_2a temp_2a_data;
    while (thread_running.load(std::memory_order_relaxed)) {
      std::this_thread::sleep_for(std::chrono::milliseconds(rand_r(&seed) % 3));
      data_pool->getLastData(&temp_2a_data);
    }
  });

  thread_vector[3] = std::thread([&] () {
    uint32_t seed = time(NULL);
    if (seed == -1) HAL_LLE1("get time error");
    data_2a temp_2a_data;
    while (thread_running.load(std::memory_order_relaxed)) {
      std::this_thread::sleep_for(std::chrono::milliseconds(rand_r(&seed) % 3));
      uint64_t temp_request = request_id.load(std::memory_order_relaxed) -
                              (((rand_r(&seed) % 10) + 1) * REQ_DIFF);

      if (!data_pool->getData(temp_request, &temp_2a_data))
        EXPECT_EQ(temp_2a_data.stt_isp_info.aao_width, temp_request >> 32);
    }
  });

  uint32_t test_time = NSCam::Utils::Properties::property_get_int32(
                       "vendor.hal3a.ISP3ADataPool.excute.time", 30);
  sleep_until(start_time + std::chrono::seconds(test_time));
  thread_running.store(false, std::memory_order_relaxed);

  for (auto& thread : thread_vector)
      thread.join();
}

TEST_F(Hal3AGTest, MultiCamPreview_Basic) {
  /* Hal3A UT Codes Goes Here */
  int sensorCount = sensorIdList.size();
  if (sensorCount < 1) {
    printf("there is no sensor, count: %d!\n", sensorCount);
  } else if (sensorCount == 1) {
    printf("there is only 1 sensor, cannot support multicam test!\n");
  } else {
    // Threads
    std::vector<std::shared_ptr<PowerOnThread>> powerOn_threads(sensorCount);
    std::vector<std::shared_ptr<ConfigThread>>
      configStreamOn_threads(sensorCount);
    std::vector<std::shared_ptr<PowerOffThread>> powerOff_threads(sensorCount);
    std::vector<std::shared_ptr<StreamOffThread>>
      streamOff_threads(sensorCount);
    std::vector<std::shared_ptr<BasicFlowThread>>
     basicFlow_threads(sensorCount);

    for (int i = 0; i < sensorCount; i++) {
      Proxy_HoldTuningDataProvider(sensorIdList[i]);
      powerOn_threads[i] = std::make_shared<PowerOnThread>(
        "poweron_thread", sensorIdList[i]);
      configStreamOn_threads[i] = std::make_shared<ConfigThread>(
        "configStreamOn_thread", sensorIdList[i]);
      powerOff_threads[i] = std::make_shared<PowerOffThread>(
        "powerOff_thread", sensorIdList[i]);
      streamOff_threads[i] = std::make_shared<StreamOffThread>(
        "streamOff_thread", sensorIdList[i]);
      basicFlow_threads[i] = std::make_shared<BasicFlowThread>(
        "basicFlow_thread", 0x800000003, sensorIdList[i]);
    }

    // Task
    powerOn_threads[0]->pushTask(0);
    configStreamOn_threads[0]->pushTask(500000);
    basicFlow_threads[0]->paddingDummySttId();
    powerOn_threads[1]->pushTask(2000);
    configStreamOn_threads[1]->pushTask(502000);
    basicFlow_threads[1]->paddingDummySttId();

    if (usleep(2000000) != 0) HAL_LLE1("usleep error");
    int num_of_requests = 500;
    for (int32_t j=0; j < num_of_requests; j++) {
      NSCam::Hal3AUTMetadata cur_frame;
      std::vector<MINT32> sync2a_master_slave = {2, 3};
      // int32_t sync2a_mode, int32_t syncaf_mode
      // std::vector<MINT32> masterslaveIds, int32_t awb_master
      cur_frame.set_sync_ctrl(1, 1, sync2a_master_slave, 2);
      basicFlow_threads[0]->m_meta_list.push_back(cur_frame);
      basicFlow_threads[1]->m_meta_list.push_back(cur_frame);
      basicFlow_threads[0]->pushTask(0);
      basicFlow_threads[1]->pushTask(0);
    }

    /* Hal3A UT Codes Ends Here */
    if (usleep(100000 + num_of_requests*40000) != 0) HAL_LLE1("usleep error");
    HAL_LLD1("Streaming done");

    streamOff_threads[0]->pushTask(2000);
    streamOff_threads[1]->pushTask(2000);
    if (usleep(1000000) != 0) HAL_LLE1("usleep error");
    powerOff_threads[0]->pushTask(2000);
    powerOff_threads[1]->pushTask(2000);
    if (usleep(1000000) != 0) HAL_LLE1("usleep error");
    HAL_LLD1("MultiCamPreview_Basic TEST done");
  }
}

TEST_F(Hal3AGTest, MultiCamPreview_Stability) {
  /* Hal3A UT Codes Goes Here */
  int sensorCount = sensorIdList.size();
  if (sensorCount < 1) {
    printf("there is no sensor, count: %d!\n", sensorCount);
  } else if (sensorCount == 1) {
    printf("there is only 1 sensor, cannot support multicam test\n");
  } else {
    // Threads
    std::vector<std::shared_ptr<PowerOnThread>> powerOn_threads(sensorCount);
    std::vector<std::shared_ptr<ConfigThread>>
      configStreamOn_threads(sensorCount);
    std::vector<std::shared_ptr<PowerOffThread>> powerOff_threads(sensorCount);
    std::vector<std::shared_ptr<StreamOffThread>>
      streamOff_threads(sensorCount);
    std::vector<std::shared_ptr<BasicFlowThread>>
     basicFlow_threads(sensorCount);

    for (int i = 0; i < sensorCount; i++) {
      Proxy_HoldTuningDataProvider(sensorIdList[i]);
      powerOn_threads[i] = std::make_shared<PowerOnThread>(
        "poweron_thread", sensorIdList[i]);
      configStreamOn_threads[i] = std::make_shared<ConfigThread>(
        "configStreamOn_thread", sensorIdList[i]);
      powerOff_threads[i] = std::make_shared<PowerOffThread>(
        "powerOff_thread", sensorIdList[i]);
      streamOff_threads[i] = std::make_shared<StreamOffThread>(
        "streamOff_thread", sensorIdList[i]);
      basicFlow_threads[i] = std::make_shared<BasicFlowThread>(
        "basicFlow_thread", 0x800000003, sensorIdList[i]);
    }
    NSCam::Hal3AUTMetadata cur_frame_0;
    NSCam::Hal3AUTMetadata cur_frame_1;
    {
      // Case 1: cur request > waiting req
      powerOn_threads[0]->pushTask(0);
      configStreamOn_threads[0]->pushTask(500000);
      basicFlow_threads[0]->paddingDummySttId();
      powerOn_threads[1]->pushTask(2000);
      configStreamOn_threads[1]->pushTask(502000);
      basicFlow_threads[1]->paddingDummySttId();

      if (usleep(2000000) != 0) HAL_LLE1("usleep error");
      int num_of_requests = 50;
      for (int32_t j=0; j < num_of_requests; j++) {
        std::vector<MINT32> sync2a_master_slave = {2, 3};
        // int32_t sync2a_mode, int32_t syncaf_mode
        // std::vector<MINT32> masterslaveIds, int32_t awb_master
        if ((j%5) < 1) {
          cur_frame_0.set_sync_ctrl(1, 1, sync2a_master_slave, 2);
        } else {
          cur_frame_0.set_sync_ctrl(0, 2, sync2a_master_slave, 2);
        }
        cur_frame_1.set_sync_ctrl(1, 1, sync2a_master_slave, 2);
        basicFlow_threads[0]->m_meta_list.push_back(cur_frame_0);
        basicFlow_threads[1]->m_meta_list.push_back(cur_frame_1);
        basicFlow_threads[0]->pushTask(0);
        basicFlow_threads[1]->pushTask(0);
      }
      /* Hal3A UT Codes Ends Here */
      if (usleep(100000 + num_of_requests*40000) != 0) HAL_LLE1("usleep error");
      HAL_LLD1("Streaming done");
      streamOff_threads[0]->pushTask(2000);
      streamOff_threads[1]->pushTask(2000);
      if (usleep(1000000) != 0) HAL_LLE1("usleep error");
      powerOff_threads[0]->pushTask(2000);
      powerOff_threads[1]->pushTask(2000);
      if (usleep(1000000) != 0) HAL_LLE1("usleep error");
      HAL_LLD1("TEST 1 done");
    }
    {
      // Case 2: 1 cam delayed ~150ms
      // reset basic flow
      basicFlow_threads[0]->reset(0x800000003);
      basicFlow_threads[1]->reset(0x800000003);

      powerOn_threads[0]->pushTask(0);
      configStreamOn_threads[0]->pushTask(500000);
      basicFlow_threads[0]->paddingDummySttId();
      powerOn_threads[1]->pushTask(2000);
      configStreamOn_threads[1]->pushTask(502000);
      basicFlow_threads[1]->paddingDummySttId();

      if (usleep(2000000) != 0) HAL_LLE1("usleep error");
      int num_of_requests = 30;
      for (int32_t j=0; j < num_of_requests; j++) {
        std::vector<MINT32> sync2a_master_slave = {2, 3};
        // int32_t sync2a_mode, int32_t syncaf_mode
        // std::vector<MINT32> masterslaveIds, int32_t awb_master
        cur_frame_0.set_sync_ctrl(1, 1, sync2a_master_slave, 2);
        cur_frame_1.set_sync_ctrl(1, 1, sync2a_master_slave, 2);
        basicFlow_threads[0]->m_meta_list.push_back(cur_frame_0);
        basicFlow_threads[1]->m_meta_list.push_back(cur_frame_1);
        basicFlow_threads[0]->pushTask(0);
        if (j == 0)
          basicFlow_threads[1]->pushTask(150000);
        else
          basicFlow_threads[1]->pushTask(0);
      }
      /* Hal3A UT Codes Ends Here */
      if (usleep(100000 + num_of_requests*40000) != 0) HAL_LLE1("usleep error");
      HAL_LLD1("Streaming done");
      streamOff_threads[0]->pushTask(2000);
      streamOff_threads[1]->pushTask(2000);
      if (usleep(1000000) != 0) HAL_LLE1("usleep error");
      powerOff_threads[0]->pushTask(2000);
      powerOff_threads[1]->pushTask(2000);
      if (usleep(1000000) != 0) HAL_LLE1("usleep error");
      HAL_LLD1("TEST 2 done");
    }
    {
      // Case 3: cur request < waiting req
      // reset basic flow
      basicFlow_threads[0]->reset(0x800000003);
      basicFlow_threads[1]->reset(0x800000003);

      powerOn_threads[0]->pushTask(0);
      configStreamOn_threads[0]->pushTask(500000);
      basicFlow_threads[0]->paddingDummySttId();
      powerOn_threads[1]->pushTask(2000);
      configStreamOn_threads[1]->pushTask(502000);
      basicFlow_threads[1]->paddingDummySttId();

      if (usleep(2000000) != 0) HAL_LLE1("usleep error");
      int num_of_requests = 30;
      for (int32_t j=0; j < num_of_requests; j++) {
        std::vector<MINT32> sync2a_master_slave = {2, 3};
        // int32_t sync2a_mode, int32_t syncaf_mode
        // std::vector<MINT32> masterslaveIds, int32_t awb_master
        if (j < 2)
          cur_frame_1.set_sync_ctrl(0, 2, sync2a_master_slave, 2);
        else
          cur_frame_1.set_sync_ctrl(1, 1, sync2a_master_slave, 2);
        cur_frame_0.set_sync_ctrl(1, 1, sync2a_master_slave, 2);
        basicFlow_threads[0]->m_meta_list.push_back(cur_frame_0);
        basicFlow_threads[1]->m_meta_list.push_back(cur_frame_1);
        basicFlow_threads[1]->pushTask(0);
        if (j == 0)
          basicFlow_threads[0]->pushTask(150000);
        else
          basicFlow_threads[0]->pushTask(0);
      }
      /* Hal3A UT Codes Ends Here */
      if (usleep(100000 + num_of_requests*40000) != 0) HAL_LLE1("usleep error");
      HAL_LLD1("Streaming done");
      streamOff_threads[0]->pushTask(2000);
      streamOff_threads[1]->pushTask(2000);
      if (usleep(1000000) != 0) HAL_LLE1("usleep error");
      powerOff_threads[0]->pushTask(2000);
      powerOff_threads[1]->pushTask(2000);
      if (usleep(1000000) != 0) HAL_LLE1("usleep error");
      HAL_LLD1("TEST 3 done");
    }
    {
      // Case 4: random delay, sync -> no sync -> random sync
      // reset basic flow
      basicFlow_threads[0]->reset(0x800000003);
      basicFlow_threads[1]->reset(0x800000003);

      powerOn_threads[0]->pushTask(0);
      configStreamOn_threads[0]->pushTask(500000);
      basicFlow_threads[0]->paddingDummySttId();
      powerOn_threads[1]->pushTask(2000);
      configStreamOn_threads[1]->pushTask(502000);
      basicFlow_threads[1]->paddingDummySttId();

      if (usleep(2000000) != 0) HAL_LLE1("usleep error");
      int num_of_requests = 50;
      for (int32_t j=0; j < num_of_requests; j++) {
        uint32_t seed1 = time(NULL);
        uint32_t seed2 = seed1*2+1;
        // int32_t sync2a_mode, int32_t syncaf_mode
        // std::vector<MINT32> masterslaveIds, int32_t awb_master
        if (j < 50) {
          std::vector<MINT32> sync2a_master_slave =
                    {sensorIdList[0], sensorIdList[1]};
          cur_frame_0.set_sync_ctrl(1, 1, sync2a_master_slave,
                                    sync2a_master_slave[0]);
          cur_frame_1.set_sync_ctrl(1, 1, sync2a_master_slave,
                                    sync2a_master_slave[0]);
        }
        // } else if (j < 30) {
        //   std::vector<MINT32> sync2a_master_slave =
        //             {sensorIdList[0], sensorIdList[1]};
        //   cur_frame_0.set_sync_ctrl(0, 2, sync2a_master_slave,
        //                             sync2a_master_slave[0]);
        //   cur_frame_1.set_sync_ctrl(0, 2, sync2a_master_slave,
        //                             sync2a_master_slave[0]);
        // } else {
        //   std::vector<MINT32> sync2a_master_slave =
        //             {sensorIdList[1], sensorIdList[2]};
        //   cur_frame_0.set_sync_ctrl(1, 1, sync2a_master_slave,
        //                             sync2a_master_slave[0]);
        //   cur_frame_1.set_sync_ctrl(1, 1, sync2a_master_slave,
        //                             sync2a_master_slave[0]);
        // }
        basicFlow_threads[0]->m_meta_list.push_back(cur_frame_0);
        basicFlow_threads[1]->m_meta_list.push_back(cur_frame_1);
        basicFlow_threads[0]->pushTask((rand_r(&seed1)%5)*1000);
        basicFlow_threads[1]->pushTask((rand_r(&seed2)%5)*1000);
      }
      /* Hal3A UT Codes Ends Here */
      if (usleep(100000 + num_of_requests*40000) != 0) HAL_LLE1("usleep error");
      HAL_LLD1("Streaming done");
      streamOff_threads[0]->pushTask(2000);
      streamOff_threads[1]->pushTask(2000);
      if (usleep(1000000) != 0) HAL_LLE1("usleep error");
      powerOff_threads[0]->pushTask(2000);
      powerOff_threads[1]->pushTask(2000);
      if (usleep(1000000) != 0) HAL_LLE1("usleep error");
      HAL_LLD1("TEST 4 done");
    }
    HAL_LLD1("MultiCamPreview_Stability TEST done");
  }
}

TEST_F(Hal3AGTest, MultiCamSuspendResume_Basic) {
  /* Hal3A UT Codes Goes Here */
  int sensorCount = sensorIdList.size();
  if (sensorCount < 1) {
    printf("there is no sensor, count: %d!\n", sensorCount);
  } else if (sensorCount == 1) {
    printf("there is only 1 sensor, cannot support multicam test\n");
  } else {
    // Threads
    std::vector<std::shared_ptr<PowerOnThread>> powerOn_threads(sensorCount);
    std::vector<std::shared_ptr<ConfigThread>>
      configStreamOn_threads(sensorCount);
    std::vector<std::shared_ptr<PowerOffThread>> powerOff_threads(sensorCount);
    std::vector<std::shared_ptr<StreamOffThread>>
      streamOff_threads(sensorCount);
    std::vector<std::shared_ptr<BasicFlowThread>>
     basicFlow_threads(sensorCount);
    std::vector<std::shared_ptr<PauseThread>>
      pause_threads(sensorCount);
    std::vector<std::shared_ptr<ResumeThread>>
      resume_threads(sensorCount);

    for (int i = 0; i < sensorCount; i++) {
      Proxy_HoldTuningDataProvider(sensorIdList[i]);
      powerOn_threads[i] = std::make_shared<PowerOnThread>(
        "poweron_thread", sensorIdList[i]);
      configStreamOn_threads[i] = std::make_shared<ConfigThread>(
        "configStreamOn_thread", sensorIdList[i]);
      powerOff_threads[i] = std::make_shared<PowerOffThread>(
        "powerOff_thread", sensorIdList[i]);
      streamOff_threads[i] = std::make_shared<StreamOffThread>(
        "streamOff_thread", sensorIdList[i]);
      basicFlow_threads[i] = std::make_shared<BasicFlowThread>(
        "basicFlow_thread", 0x800000003, sensorIdList[i]);
      pause_threads[i] = std::make_shared<PauseThread>(
        "pause_thread", 0x800000003, sensorIdList[i]);
      resume_threads[i] = std::make_shared<ResumeThread>(
        "resume_thread", sensorIdList[i]);
    }
    // Task
    powerOn_threads[0]->pushTask(0);
    configStreamOn_threads[0]->pushTask(500000);
    basicFlow_threads[0]->paddingDummySttId();
    powerOn_threads[1]->pushTask(2000);
    configStreamOn_threads[1]->pushTask(502000);
    basicFlow_threads[1]->paddingDummySttId();

    if (usleep(2000000) != 0) HAL_LLE1("usleep error");
    int num_of_requests = 10;
    for (int32_t j=0; j < num_of_requests; j++) {
      NSCam::Hal3AUTMetadata cur_frame;
      basicFlow_threads[0]->m_meta_list.push_back(cur_frame);
      basicFlow_threads[1]->m_meta_list.push_back(cur_frame);
      basicFlow_threads[0]->pushTask(0);
      basicFlow_threads[1]->pushTask(0);
    }
    for (int32_t j=0; j < 4*num_of_requests; j++) {
      NSCam::Hal3AUTMetadata cur_frame;
      basicFlow_threads[1]->m_meta_list.push_back(cur_frame);
      basicFlow_threads[1]->pushTask(0);
    }
    // pause and resume
    uint64_t resume_req;
    {
      uint64_t cur_req = basicFlow_threads[0]->getReqId();
      while (1) {
        cur_req = basicFlow_threads[0]->getReqId();
        if (cur_req == 0x700000002+0x100000001*num_of_requests) {
          printf("do pause");
          pause_threads[0]->setReqId(cur_req);
          pause_threads[0]->pushTask(40000);
          break;
        }
        if (usleep(10000) != 0) HAL_LLE1("usleep error");
      }
      if (usleep(65000) != 0) HAL_LLE1("usleep error");

      // resume need to prepare req_id, meta
      NSCam::Hal3AUTMetadata resume_frame;
      std::vector<MINT32> sync2a_master_slave =
          {sensorIdList[1], sensorIdList[0]};
      resume_frame.set_sync_ctrl(
          2, 1, sync2a_master_slave, sync2a_master_slave[0]);
      resume_threads[0]->m_meta_list.push_back(resume_frame);
      resume_threads[0]->setReqId(cur_req+0x100000001);
      resume_threads[0]->pushTask(1000);
      // wait resume done
      while (1) {
        bool is_resume_done = resume_threads[0]->check_resumeDone();
        if (is_resume_done) {
          printf("resume done");
          break;
        }
        if (usleep(10000) != 0) HAL_LLE1("usleep error");
      }
      // first 3 frame after resume
      {
        NSCam::Hal3AUTMetadata cur_frame;
        cur_req = basicFlow_threads[1]->getReqId();
        cur_req = 0x500000000 + (cur_req & 0xFFFFFFFF);
        basicFlow_threads[0]->resume_padding(cur_req);
        resume_req = cur_req;
      }
    }
    // normal flow
    uint64_t cur_req_1 = basicFlow_threads[1]->getReqId();
    basicFlow_threads[0]->setReqId(0x800000000 + (cur_req_1 & 0xFFFFFFFF));
    uint32_t req_remain_num = basicFlow_threads[1]->reqNumNotStartYet();

    for (int32_t j=0; j < num_of_requests + req_remain_num; j++) {
      NSCam::Hal3AUTMetadata cur_frame;
      basicFlow_threads[0]->m_meta_list.push_back(cur_frame);
      basicFlow_threads[0]->pushTask(0);
    }
    for (int32_t j=0; j < num_of_requests; j++) {
      NSCam::Hal3AUTMetadata cur_frame;
      basicFlow_threads[1]->m_meta_list.push_back(cur_frame);
      basicFlow_threads[1]->pushTask(0);
    }
    /* Hal3A UT Codes Ends Here */
    if (usleep(100000 + (num_of_requests+req_remain_num)*40000) != 0)
      HAL_LLE1("usleep error");
    HAL_LLD1("Streaming done");
    streamOff_threads[0]->pushTask(2000);
    streamOff_threads[1]->pushTask(2000);
    if (usleep(1000000) != 0) HAL_LLE1("usleep error");
    powerOff_threads[0]->pushTask(2000);
    powerOff_threads[1]->pushTask(2000);
    if (usleep(1000000) != 0) HAL_LLE1("usleep error");
    HAL_LLD1("MultiCamSuspendResume_Basic TEST done");
  }
}

TEST_F(Hal3AGTest, MultiCamSuspendResume_Stability) {
  /* Hal3A UT Codes Goes Here */
  int sensorCount = sensorIdList.size();
  if (sensorCount < 1) {
    printf("there is no sensor, count: %d!\n", sensorCount);
  } else if (sensorCount == 1) {
    printf("there is only 1 sensor, cannot support multicam test\n");
  } else {
    // Threads
    std::vector<std::shared_ptr<PowerOnThread>> powerOn_threads(sensorCount);
    std::vector<std::shared_ptr<ConfigThread>>
      configStreamOn_threads(sensorCount);
    std::vector<std::shared_ptr<PowerOffThread>> powerOff_threads(sensorCount);
    std::vector<std::shared_ptr<StreamOffThread>>
      streamOff_threads(sensorCount);
    std::vector<std::shared_ptr<BasicFlowThread>>
     basicFlow_threads(sensorCount);
    std::vector<std::shared_ptr<PauseThread>>
      pause_threads(sensorCount);
    std::vector<std::shared_ptr<ResumeThread>>
      resume_threads(sensorCount);

    for (int i = 0; i < sensorCount; i++) {
      Proxy_HoldTuningDataProvider(sensorIdList[i]);
      powerOn_threads[i] = std::make_shared<PowerOnThread>(
        "poweron_thread", sensorIdList[i]);
      configStreamOn_threads[i] = std::make_shared<ConfigThread>(
        "configStreamOn_thread", sensorIdList[i]);
      powerOff_threads[i] = std::make_shared<PowerOffThread>(
        "powerOff_thread", sensorIdList[i]);
      streamOff_threads[i] = std::make_shared<StreamOffThread>(
        "streamOff_thread", sensorIdList[i]);
      basicFlow_threads[i] = std::make_shared<BasicFlowThread>(
        "basicFlow_thread", 0x800000003, sensorIdList[i]);
      pause_threads[i] = std::make_shared<PauseThread>(
        "pause_thread", 0x800000003, sensorIdList[i]);
      resume_threads[i] = std::make_shared<ResumeThread>(
        "resume_thread", sensorIdList[i]);
    }
    // Task 1 cam 0+1 -> 1+2
    {
      for (int i = 0; i < sensorCount; i++) {
        powerOn_threads[i]->pushTask(2000);
        configStreamOn_threads[i]->pushTask(2000+500000);
        basicFlow_threads[i]->paddingDummySttId();
      }
      if (usleep(2000000) != 0) HAL_LLE1("usleep error");
      // pause every cam except cam0
      for (int i = 1; i < sensorCount; i++) {
        uint64_t cur_req = basicFlow_threads[i]->getReqId();
        pause_threads[i]->setReqId(cur_req);
        pause_threads[i]->pushTask(10000);
      }
      // cam0 start streaming
      for (int i = 0; i < 40; i++) {
        NSCam::Hal3AUTMetadata cur_frame;
        basicFlow_threads[0]->m_meta_list.push_back(cur_frame);
        basicFlow_threads[0]->pushTask(0);
      }
      // cam1 resume
      NSCam::Hal3AUTMetadata resume_frame;
      std::vector<MINT32> sync2a_master_slave =
          {sensorIdList[0], sensorIdList[1]};
      resume_frame.set_sync_ctrl(
          2, 1, sync2a_master_slave, sync2a_master_slave[0]);
      resume_threads[1]->m_meta_list.push_back(resume_frame);
      resume_threads[1]->setReqId(0xffffffff);
      resume_threads[1]->pushTask(0);
      while ( !resume_threads[1]->check_resumeDone() ) {
        if (usleep(5000) != 0) HAL_LLE1("usleep error");
      }
      // first 3 frame after cam1 resume
      {
        NSCam::Hal3AUTMetadata cur_frame;
        uint64_t cur_req = 0x500000000 +
          (basicFlow_threads[0]->getReqId() & 0xFFFFFFFF);
        basicFlow_threads[1]->resume_padding(cur_req);
      }
      // normal flow cam0 + cam1
      uint64_t cur_req_1 = basicFlow_threads[0]->getReqId();
      basicFlow_threads[1]->setReqId(0x800000000 + (cur_req_1 & 0xFFFFFFFF));
      uint32_t req_remain_num = basicFlow_threads[1]->reqNumNotStartYet();
      for (int32_t j=0; j < 40 + req_remain_num; j++) {
        NSCam::Hal3AUTMetadata cur_frame;
        cur_frame.set_sync_ctrl(
          2, 1, {sensorIdList[1], sensorIdList[0]}, sensorIdList[1]);
        basicFlow_threads[0]->m_meta_list.push_back(cur_frame);
        basicFlow_threads[0]->pushTask(0);
      }
      for (int32_t j=0; j < 40; j++) {
        NSCam::Hal3AUTMetadata cur_frame;
        cur_frame.set_sync_ctrl(
          2, 1, {sensorIdList[1], sensorIdList[0]}, sensorIdList[1]);
        basicFlow_threads[1]->m_meta_list.push_back(cur_frame);
        basicFlow_threads[1]->pushTask(0);
      }
      if (sensorCount > 2) {
        // cam2 resume
        NSCam::Hal3AUTMetadata resume_frame;
        std::vector<MINT32> sync2a_master_slave =
            {sensorIdList[1], sensorIdList[2]};
        resume_frame.set_sync_ctrl(
            2, 1, sync2a_master_slave, sync2a_master_slave[0]);
        resume_threads[2]->m_meta_list.push_back(resume_frame);
        resume_threads[2]->setReqId(0xffffffff);
        resume_threads[2]->pushTask(0);
        while ( !resume_threads[2]->check_resumeDone() ) {
          if (usleep(5000) != 0) HAL_LLE1("usleep error");
        }
        // first 3 frame after cam 2 resume
        {
          NSCam::Hal3AUTMetadata cur_frame;
          uint64_t cur_req = 0x500000000 +
            (basicFlow_threads[1]->getReqId() & 0xFFFFFFFF);
          basicFlow_threads[2]->resume_padding(cur_req);
        }
      }
      for (int i = 0; i < sensorCount; i++) {
          basicFlow_threads[i]->clearTask();
          if (usleep(40000) != 0) HAL_LLE1("usleep error");
          basicFlow_threads[i]->reset(0x800000003);
      }
      if (usleep(33000) != 0) HAL_LLE1("usleep error");
      HAL_LLD1("Streaming done");
      for (int i = 0; i < sensorCount; i++) {
        streamOff_threads[i]->pushTask(0);
        powerOff_threads[i]->pushTask(1000000);
      }
      if (usleep(2000000) != 0) HAL_LLE1("usleep error");
    }
    HAL_LLD1("Test1 done");

    // Task 2 (resume -> basic flow-> pause) N time
    {
      for (int i = 0; i < sensorCount; i++) {
        powerOn_threads[i]->pushTask(2000);
        configStreamOn_threads[i]->pushTask(2000+500000);
        basicFlow_threads[i]->paddingDummySttId();
      }
      if (usleep(20000000) != 0) HAL_LLE1("usleep error");
      // pause every cam
      for (int i = 0; i < sensorCount; i++) {
        uint64_t cur_req = basicFlow_threads[i]->getReqId();
        pause_threads[i]->setReqId(0);
        pause_threads[i]->pushTask(0);
      }
      if (usleep(2000000) != 0) HAL_LLE1("usleep error");
      int32_t loop_resume_time = 10;
      // (resume -> basic flow-> stream off -> stream on -> pause) N time
      for (int i = 0; i < loop_resume_time; i++) {
        uint32_t seed = time(NULL);
        int32_t test_cam = rand_r(&seed) % sensorCount;
        // resume
        NSCam::Hal3AUTMetadata resume_frame;
        std::vector<MINT32> sync2a_master_slave =
            {sensorIdList[(test_cam+1)%sensorCount], sensorIdList[test_cam]};
        resume_frame.set_sync_ctrl(
            2, 1, sync2a_master_slave, sync2a_master_slave[0]);
        resume_threads[test_cam]->m_meta_list.push_back(resume_frame);
        resume_threads[test_cam]->setReqId(0xffffffff);
        resume_threads[test_cam]->pushTask(0);
        while ( !resume_threads[test_cam]->check_resumeDone() ) {
          if (usleep(1000) != 0) HAL_LLE1("usleep error");
        }
        // run N frame after resume
        {
          NSCam::Hal3AUTMetadata cur_frame;
          basicFlow_threads[test_cam]->resume_padding(0x500000000);
          // normal flow
          basicFlow_threads[test_cam]->setReqId(0x800000003);
          uint32_t test_req = rand_r(&seed) % 5;
          for (int32_t j=0; j < test_req; j++) {
            NSCam::Hal3AUTMetadata cur_frame;
            std::vector<MINT32> sync2a_master_slave =
              {sensorIdList[(test_cam+1)%sensorCount], sensorIdList[test_cam]};
            cur_frame.set_sync_ctrl(
                1, 1, sync2a_master_slave, sync2a_master_slave[0]);
            basicFlow_threads[test_cam]->m_meta_list.push_back(cur_frame);
            basicFlow_threads[test_cam]->pushTask(0);
          }
          if (usleep(100000) != 0) HAL_LLE1("usleep error");
        }
        // stream off
        basicFlow_threads[test_cam]->clearTask();
        if (usleep(40000) != 0) HAL_LLE1("usleep error");
        basicFlow_threads[test_cam]->reset(0x800000003);
        streamOff_threads[test_cam]->pushTask(1000);
        if (usleep(1000000) != 0) HAL_LLE1("usleep error");
        // config + streamon
        configStreamOn_threads[test_cam]->pushTask(0);
        basicFlow_threads[test_cam]->paddingDummySttId();
        // pause
        if (usleep(1000000) != 0) HAL_LLE1("usleep error");
        pause_threads[test_cam]->setReqId(0);
        pause_threads[test_cam]->pushTask(0);
      }
      HAL_LLD1("Streaming done");
      for (int i = 0; i < sensorCount; i++) {
        streamOff_threads[i]->pushTask(0);
        powerOff_threads[i]->pushTask(1000000);
      }
      if (usleep(2000000) != 0) HAL_LLE1("usleep error");
    }
    HAL_LLD1("MultiCamSuspendResume_Stability TEST done");
  }
}
}  // namespace hal3a
}  // namespace mtk
