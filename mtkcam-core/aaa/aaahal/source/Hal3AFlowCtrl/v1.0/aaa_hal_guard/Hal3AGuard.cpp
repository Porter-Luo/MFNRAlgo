/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2010. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#define LOG_TAG "Hal3AGuard"

#include "aaa_hal_guard/Hal3AGuard.h"

#include <map>
#include <shared_mutex>
#include <iterator>
#include "common/include/Property.h"
#include "mtkcam-interfaces/utils/std/Aee.h"
#include "common/include/3a_hal_log.h"

using std::unique_ptr;
using std::mutex;
using std::lock_guard;
using std::list;
using std::string;
using std::ostringstream;
using std::map;
using std::make_unique;

#define HAL3A_TIMEOUT_ASSERTION(module, fmt, arg...) \
  do { \
      NSCam::Utils::Aee::triggerAeeException( \
          module, NULL, fmt, ##arg); \
      int ret = raise(SIGKILL); \
      if (ret != 0) { \
        HAL_LLSE1("raise(SIGKILL %d)", ret); \
      }  \
  } while (0)

namespace mtk {
namespace hal3a {

#define MY_INST_T map<uint32_t, unique_ptr<mtk::hal3a::Hal3AGuard>>
static MY_INST_T g_multiton;
static std::shared_mutex g_multiton_lock = {};

Hal3AGuard* Hal3AGuard::GetInstance(uint32_t sensor_idx) {
  {
    std::shared_lock<std::shared_mutex> lock(g_multiton_lock);
    auto iter = g_multiton.find(sensor_idx);
    if (__builtin_expect(iter != g_multiton.end(), 1))
      return iter->second.get();
  }

  std::unique_lock<std::shared_mutex> lock(g_multiton_lock);
  if (g_multiton.find(sensor_idx) != g_multiton.end()) {
    return g_multiton[sensor_idx].get();
  } else {
    g_multiton[sensor_idx] = make_unique<Hal3AGuard>(sensor_idx);
    return g_multiton[sensor_idx].get();
  }
}

Hal3AGuard::Hal3AGuard(uint32_t sensor_idx)
    : m_sensor_index(sensor_idx), m_debug_log(false) {
      GET_PROP("vendor.debug.hal3aGuard.enable", m_debug_log, 0);
#if IS_BUILD_USER == 0
      m_frame.module_times.resize(kModuleNum);
      m_map = std::unordered_map<Tag3AEnum, LogHandle>({
     // {moduleName, LogHandle(_dispatchKey, _literalTag, _cTimeout, _nTimeout)}
        /* SetParam */
        {kStart3A, LogHandle("kStart3A", "Hal3A", "Start SetParams")},
        {kSttS,    LogHandle("kSttS", "SttMgr", "SttMgr SetParams", 200, 5000)},
        {kAeS,     LogHandle("kAeS", "AeMgr", "AeMgr SetParams", 200, 5000)},
        {kAwbS,    LogHandle("kAwbS", "AwbMgr", "AwbMgr SetParams", 400, 5000)},
        {kLscS,    LogHandle("kLscS", "LscMgr", "LscMgr SetParams", 400, 5000)},
        {kFlashS,  LogHandle("kFlashS", "FlashMgr", "FlashMgr SetParams",
                                                                 200, 5000)},
        {kFlkS,    LogHandle("kFlkS", "FlickerMgr", "FlickerMgr SetParams",
                                                                 400, 5000)},
        {kAfAS,    LogHandle("kAfAS", "AfAssistMgr", "AfAssistMgr SetParams",
                                                                 200, 5000)},
        {kToneS,   LogHandle("kToneS", "ToneMgr", "ToneMgr SetParams",
                                                                 200, 5000)},
        {kAi3aS,   LogHandle("kAi3aS", "Ai3aMgr", "Ai3aMgr SetParams",
                                                                 400, 5000)},
        {kSenS,    LogHandle("kSenS", "SensorMgr", "SensorMgr SetParams",
                                                                 200, 5000)},
        {kIrS,     LogHandle("kIrS", "Hal3Av3", "IrMgr SetParams")},
        {kAfG,     LogHandle("kAfG", "AfMgr", "AfMgr GetLatestInfo",
                                                                 200, 5000)},
        {kMgrS_E,  LogHandle("kMgrS_E", "Hal3A", "Start DoCalculate")},
        /* Calculate */
        {kAfAC,    LogHandle("kAfAC", "AfAssistMgr", "AfAssistMgr Calculate",
                                                                 200, 5000)},
        {kSttC,    LogHandle("kSttC", "SttMgr", "SttMgr Calculate", 200, 5000)},
        {kFlashPreC, LogHandle("kFlashPreC", "FlashMgr",
                               "FlashMgr PreCalculate", 200, 5000)},
        {kSenC,    LogHandle("kSenC", "SensorMgr", "SensorMgr Calculate",
                                                                 200, 5000)},
        {kFlkC,    LogHandle("kFlkC", "FlickerMgr", "FlickerMgr Calculate",
                                                                 400, 5000)},
        {kAeC,     LogHandle("kAeC", "AeMgr", "AeMgr Calculate", 200, 5000)},
        {kToneC,   LogHandle("kToneC", "ToneMgr", "ToneMgr Calculate",
                                                                 200, 5000)},
        {kIrC,     LogHandle("kIrC", "Hal3Av3", "IrMgr Calculate")},
        {kAwbC,    LogHandle("kAwbC", "AwbMgr", "AwbMgr Calculate", 400, 5000)},
        {kLscC,    LogHandle("kLscC", "LscMgr", "LscMgr Calculate", 400, 5000)},
        {kFlashC,  LogHandle("kFlashC", "FlashMgr", "FlashMgr Calculate",
                                                                 200, 5000)},
        {kAi3aC,   LogHandle("kAi3aC", "Ai3aMgr", "Ai3aMgr Calculate",
                                                                 400, 5000)},
        {kAwbPostC, LogHandle("kAwbPostC", "AwbMgr", "AwbMgr PostCalculate",
                                                                 400, 5000)},
        {kMgrC_E,  LogHandle("kMgrC_E", "Hal3A", "End DoCalculate")},
        /* streamOn */
        {kStartStreamOn, LogHandle("kStartStreamOn", "Hal3A",
                                                        "Start streamOn")},
        {kSttStart, LogHandle("kSttStart", "SttMgr", "SttMgr Start")},
        {kAeStart, LogHandle("kAeStart", "AeMgr", "AeMgr Start")},
        {kAwbStart, LogHandle("kAwbStart", "AwbMgr", "AwbMgr Start")},
        {kAfStart, LogHandle("kAfStart", "AfMgr", "AfMgr Start")},
        {kLscStart, LogHandle("kLscStart", "LscMgr", "LscMgr Start")},
        {kFlashStart, LogHandle("kFlashStart", "FlashMgr", "FlashMgr Start")},
        {kFlkStart, LogHandle("kFlkStart", "FlickerMgr", "FlickerMgr Start")},
        {kAfAStart, LogHandle("kAfAStart", "kAfAStart", "kAfAStart Start")},
        {kToneStart, LogHandle("kToneStart", "ToneMgr", "ToneMgr Start")},
        {kAi3aStart, LogHandle("kAi3aStart", "Ai3aMgr", "Ai3aMgr Start")},
        {kSensorStart, LogHandle("kSensorStart", "SensorMgr",
                                                        "SensorMgr Start")},
        {kIrStart, LogHandle("kIrStart", "Hal3Av3", "IrMgr Start")},
        {kMgrStreamOn_E, LogHandle("kMgrStreamOn_E", "Hal3A", "End streamOn")},
        /* Init */
        {kStartInit, LogHandle("kStartInit", "Hal3A", "Start Init")},
        {kSttInit, LogHandle("kSttInit", "SttMgr", "SttMgr Init")},
        {kAeInit, LogHandle("kAeInit", "AeMgr", "AeMgr Init")},
        {kAwbInit, LogHandle("kAwbInit", "AwbMgr", "AwbMgr Init")},
        {kLscInit, LogHandle("kLscInit", "LscMgr", "LscMgr Init")},
        {kFlashInit, LogHandle("kFlashInit", "FlashMgr", "FlashMgr Init")},
        {kFlkInit, LogHandle("kFlkInit", "FlickerMgr", "FlickerMgr Init")},
        {kAfAInit, LogHandle("kAfAInit", "AfAssistMgr", "AfAssistMgr Init")},
        {kToneInit, LogHandle("kToneInit", "ToneMgr", "ToneMgr Init")},
        {kAi3aInit, LogHandle("kAi3aInit", "Ai3aMgr", "Ai3aMgr Init")},
        {kSensorInit, LogHandle("kSensorInit", "SensorMgr", "SensorMgr Init")},
        {kIrInit, LogHandle("kIrInit", "Hal3Av3", "IrMgr Init")},
        {kAfInit, LogHandle("kAfInit", "AfMgr", "AfMgr Init")},
        {kMgrInit_E, LogHandle("kMgrInit_E", "Hal3A", "End Init")},
        /* Config */
        {kStartCf, LogHandle("kStartCf", "Hal3A", "Start Config")},
        {kSyncFlowCf, LogHandle("kSyncFlowCf", "Hal3A", "SyncFlow Config")},
        {kDBKeyCf, LogHandle("kDBKeyCf", "Hal3A", "DBKey Config")},
        {kAwbPreCf, LogHandle("kAwbPreCf", "AwbMgr", "AwbMgr PreConfig")},
        {kAePreCf, LogHandle("kAePreCf", "AeMgr", "AeMgr PreConfig")},
        {kSttCf, LogHandle("kSttCf", "SttMgr", "SttMgr Config")},
        {kAeCf, LogHandle("kAeCf", "AeMgr", "AeMgr Config")},
        {kAwbCf, LogHandle("kAwbCf", "AwbMgr", "AwbMgr Config")},
        {kAfCf, LogHandle("kAfCf", "AfMgr", "AfMgr Config")},
        {kLscCf, LogHandle("kLscCf", "LscMgr", "LscMgr Config")},
        {kFlashCf, LogHandle("kFlashCf", "FlashMgr", "FlashMgr Config")},
        {kFlkCf, LogHandle("kFlkCf", "FlickerMgr", "FlickerMgr Config")},
        {kAfACf, LogHandle("kAfACf", "AfAssistMgr", "AfAssistMgr Config")},
        {kToneCf, LogHandle("kToneCf", "ToneMgr", "ToneMgr Config")},
        {kAi3aCf, LogHandle("kAi3aCf", "Ai3aMgr", "Ai3aMgr Config")},
        {kSensorCf, LogHandle("kSensorCf", "SensorMgr", "SensorMgr Config")},
        {kIrCf, LogHandle("kIrCf", "Hal3Av3", "IrMgr config")},
        {kCfGetInfo, LogHandle("kCfGetInfo", "Hal3A", "Config GetInfo")},
        {kMgrCf_E, LogHandle("kMgrCf_E", "Hal3A", "End Config")},
        {kMgrCf_B1, LogHandle("kMgrCf_B1", "Hal3A", "Begin Config 1")},
        {kMgrCf_B2, LogHandle("kMgrCf_B2", "Hal3A", "Begin Config 2")},
        {kMgrCf_E1, LogHandle("kMgrCf_E1", "Hal3A", "End Config 1")},
        {kMgrCf_E2, LogHandle("kMgrCf_E2", "Hal3A", "End Config 2")},
        /* Uninit */
        {kStartUninit, LogHandle("kStartUninit", "Hal3A", "Start Uninit")},
        {kSttUninit, LogHandle("kSttUninit", "SttMgr", "SttMgr Uninit")},
        {kAeUninit, LogHandle("kAeUninit", "AeMgr", "AeMgr Uninit")},
        {kAwbUninit, LogHandle("kAwbUninit", "AwbMgr", "AwbMgr Uninit")},
        {kAfUninit, LogHandle("kAfUninit", "AfMgr", "AfMgr Uninit")},
        {kLscUninit, LogHandle("kLscUninit", "LscMgr", "LscMgr Uninit")},
        {kFlashUninit, LogHandle("kFlashUninit", "FlashMgr",
                                                        "FlashMgr Uninit")},
        {kFlkUninit, LogHandle("kFlkUninit", "FlickerMgr",
                                                        "FlickerMgr Uninit")},
        {kAfAUninit, LogHandle("kAfAUninit", "AfAssistMgr",
                                                        "AfAssistMgr Uninit")},
        {kToneUninit, LogHandle("kToneUninit", "ToneMgr",
                                                        "ToneMgr Uninit")},
        {kAi3aUninit, LogHandle("kAi3aUninit", "Ai3aMgr", "Ai3aMgr Uninit")},
        {kSensorUninit, LogHandle("kSensorUninit", "SensorMgr",
                                                        "SensorMgr Uninit")},
        {kIrUninit, LogHandle("kIrUninit", "IrMgr", "IrMgr Uninit")},
        {kMgrUninit_E, LogHandle("kMgrUninit_E", "Hal3A", "End Uninit")},
        /* streamOff */
        {kStartStreamOff, LogHandle("kStartStreamOff", "Hal3A", "Start Stop")},
        {kAeStop, LogHandle("kAeStop", "AeMgr", "AeMgr Stop")},
        {kAwbStop, LogHandle("kAwbStop", "AwbMgr", "AwbMgr Stop")},
        {kAfStop, LogHandle("kAfStop", "AfMgr", "AfMgr Stop")},
        {kLscStop, LogHandle("kLscStop", "LscMgr", "LscMgr Stop")},
        {kFlashStop, LogHandle("kFlashStop", "FlashMgr", "FlashMgr Stop")},
        {kFlkStop, LogHandle("kFlkStop", "FlickerMgr", "FlickerMgr Stop")},
        {kAfAStop, LogHandle("kAfAStop", "AfAssistMgr", "AfAssistMgr Stop")},
        {kToneStop, LogHandle("kToneStop", "ToneMgr", "ToneMgr Stop")},
        {kAi3aStop, LogHandle("kAi3aStop", "Ai3aMgr", "Ai3aMgr Stop")},
        {kSensorStop, LogHandle("kSensorStop", "SensorMgr", "SensorMgr Stop")},
        {kIrStop, LogHandle("kIrStop", "IrMgr", "IrMgr Stop")},
        {kSttStop, LogHandle("kSttStop", "SttMgr", "SttMgr Stop")},
        {kMgrStop_E, LogHandle("kMgrStop_E", "Hal3A", "End Stop")},
      });
#endif
}

void Hal3AGuard::FindTimeout(uint32_t preTag, uint32_t curTag) {
  TimerHandle& curModule = m_frame.module_times[curTag];
  TimerHandle& preModule = m_frame.module_times[preTag];
  TimerHandle& startModule = m_frame.module_times[kStart3A];
  curModule.updated = true;
  if (!preModule.updated)
    return;
  else
    preModule.updated = false;
  // pre module start - curr module start time
  int64_t diff = (curModule.start_sec * 1000 + curModule.start_ms) -
                  (preModule.start_sec * 1000 + preModule.start_ms);
  preModule.exe_time = diff;
  // find module that execute exceed CRITICAL TIMEOUT
  if (diff > m_map[(Tag3AEnum)preTag].setCTimeout) {
    const char* module_name = m_map[(Tag3AEnum)preTag].moduleName;
    HAL_LLSE1("Assertion (#%#lx/#%d) %s TIMEOUT %ld ms (> %ld)",
      m_frame.request_id, (int32_t)m_frame.request_id,
      m_map[(Tag3AEnum)preTag].literalTag, diff,
      m_map[(Tag3AEnum)preTag].setCTimeout);
    // HAL3A_TIMEOUT_ASSERTION(module_name,
    //     " TIMEOUT %lu ms (> %lu)\nCRDISPATCH_KEY:%s",
    //      diff, m_map[(Tag3AEnum)preTag].setCTimeout,
    //      m_map[(Tag3AEnum)preTag].literalTag);
    return;
  }
}

void Hal3AGuard::FindTimeout(uint32_t curTag) {
  TimerHandle& curModule = m_frame.module_times[curTag];
  // current module's end time  - start time
  uint64_t diff = (curModule.end_sec * 1000 + curModule.end_ms) -
                  (curModule.start_sec * 1000 + curModule.start_ms);
  curModule.exe_time = diff;
  // find module that execute exceed CRITICAL TIMEOUT
  if (diff > m_map[(Tag3AEnum)curTag].setCTimeout) {
    const char* module_name = m_map[(Tag3AEnum)curTag].moduleName;
    HAL_LLSE1("Assertion (#%#lx/#%d) %s TIMEOUT %lu ms (> %lu)",
      m_frame.request_id, (int32_t)m_frame.request_id,
      m_map[(Tag3AEnum)curTag].literalTag, diff,
      m_map[(Tag3AEnum)curTag].setCTimeout);
  }
}

void Hal3AGuard::initTimerRecord(Tag3AEnum tag,
                                 uint64_t request_id, bool isCritical) {
#if IS_BUILD_USER == 0
  // index_t index = ((request_id >> 32) & 0xFFFFFFFF) & (board_size - 1);
  m_frame.request_id = request_id;
  m_frame.is_critical = isCritical;
  std::fill(m_frame.module_times.begin(), m_frame.module_times.end(),
            TimerHandle());
  m_frame.module_times.resize(kModuleNum);
  RecordStartTime(tag);
#else
  HAL_LLSD2_IF(m_debug_log, "User Load not defined, request_id(%lu), "\
                            "isCritical(%d), tag(%d)",
                            request_id, isCritical, tag);
#endif
}

void Hal3AGuard::RecordStartTime(Tag3AEnum tag) {
#if IS_BUILD_USER == 0
  if (!m_frame.is_critical) return;
  struct timespec time;
  clock_gettime(CLOCK_MONOTONIC, &time);
  uint64_t sec = (uint64_t)time.tv_sec;
  uint64_t ms = (uint64_t)time.tv_nsec / 1000000;

  TimerHandle handle(tag, sec, ms);
  m_frame.cur_module = tag;
  m_frame.module_times[tag] = handle;
  // HAL_LLSD1("%s (%lu.%lu)", m_map[tag].literalTag,
  //   m_frame.module_times[tag].start_sec, m_frame.module_times[tag].start_ms);
  std::vector<Tag3AEnum>::iterator it =
                std::find(m_starttag_vec.begin(), m_starttag_vec.end(), tag);
  // if tag is not "Start Tag", then find whether module timeout or not
  if (it == m_starttag_vec.end()) {
    FindTimeout((uint32_t)tag - 1, tag);
  }
#else
  HAL_LLSD2_IF(m_debug_log, "User Load not defined, tag(%d)", tag);
#endif
}

void Hal3AGuard::RecordEndTime(Tag3AEnum tag) {
#if IS_BUILD_USER == 0
  if (!m_frame.is_critical) return;
  struct timespec time;
  clock_gettime(CLOCK_MONOTONIC, &time);
  uint64_t sec = (uint64_t)time.tv_sec;
  uint64_t ms = (uint64_t)time.tv_nsec / 1000000;

  m_frame.module_times[tag].end_sec = sec;
  m_frame.module_times[tag].end_ms = ms;
  FindTimeout(tag);
#else
  HAL_LLSD2_IF(m_debug_log, "User Load not defined, tag(%d)", tag);
#endif
}

void Hal3AGuard::intervalCheck(uint64_t request_id,
                               uint64_t tag, uint64_t timeout) {
#if IS_BUILD_USER == 0
  if (request_id != m_frame.request_id || !m_frame.is_critical) {
    HAL_LLSD1("Current Calculating Req (#%d), (#%d) hasn't be recorded yet!",
              (int32_t)m_frame.request_id, (int32_t)request_id);
    return;
  }
  struct timespec time;
  clock_gettime(CLOCK_MONOTONIC, &time);
  uint64_t sec = (uint64_t)time.tv_sec;
  uint64_t ms = (uint64_t)time.tv_nsec / 1000000;

  TimerHandle& startModule = m_frame.module_times[tag];
  uint64_t diff = (sec * 1000 + ms) -
                  (startModule.start_sec * 1000 + startModule.start_ms);
  // HAL_LLSD1("(#%d) Current 3A Time Guard Spends %lu ms",
  //           (int32_t)m_frame.request_id, diff);
  if (diff > timeout) {
    TimerHandle& curModule = m_frame.module_times[m_frame.cur_module];
    curModule.exe_time = (sec * 1000 + ms) -
                         (curModule.start_sec * 1000 + curModule.start_ms);
    HAL_LLSE1("(#%d) 3A Time Guard Spends %lu ms, Current Module %s (%lu ms)",
              (int32_t)m_frame.request_id, diff,
              m_map[m_frame.cur_module].literalTag, curModule.exe_time);
    GetLog(tag);
  }
#else
  HAL_LLSD2_IF(m_debug_log, "User Load not defined, request_id(%lu), "\
                            "tag(%lu), timeout(%lu)", request_id, tag, timeout);
#endif
}

char* Hal3AGuard::GetLog(uint64_t startTag) {
#if IS_BUILD_USER == 0
  memset(dump_log, 0, sizeof(dump_log));
  std::string module_log = "";
  uint64_t max_timer = 0;
  Tag3AEnum max_module = k3ACalcNone;
  // for (auto iter = std::find(m_frame.module_times.begin(),
  //                            m_frame.module_times.end(), startTag);
  for (auto iter = m_frame.module_times.begin();
            iter != m_frame.module_times.end(); ++iter) {
    if (iter->tag < startTag || iter->tag == k3ACalcNone) continue;
    uint64_t time = iter->exe_time;
    if (time > max_timer) {
      max_timer = time;
      max_module = iter->tag;
    }
    char segment[60] = "";
    int32_t ret = snprintf(segment, sizeof(segment), "/%s(%lu)",
                  m_map[iter->tag].enumTag, time);
    if (ret < 0) CAM_ULOGMW("snprintf error(%s)", strerror(errno));
    module_log += segment;
  }
  char segment[60] = "";
  int32_t ret = snprintf(segment, sizeof(segment),
          "(#%d) Max Execution: %s(%lu)", (int32_t)m_frame.request_id,
          m_map[max_module].literalTag, max_timer);
  if (ret < 0) CAM_ULOGMW("snprintf error(%s)", strerror(errno));
  ret = snprintf(dump_log, sizeof(dump_log),
                "%s %s", segment, module_log.c_str());
  if (ret < 0) CAM_ULOGMW("snprintf error(%s)", strerror(errno));
  HAL_LLSE1("%s", dump_log);
  return &dump_log[0];
#else
  HAL_LLSD2_IF(m_debug_log, "User Load not defined, startTag(%lu)", startTag);
  return &dump_log[0];
#endif
}

}  // namespace hal3a
}  // namespace mtk
