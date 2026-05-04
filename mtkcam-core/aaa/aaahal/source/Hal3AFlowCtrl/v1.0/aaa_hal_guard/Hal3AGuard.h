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

#ifndef AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_AAA_HAL_GUARD_HAL3AGUARD_H_
#define AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_AAA_HAL_GUARD_HAL3AGUARD_H_

#include <time.h>
#include <unistd.h>
#include <unordered_map>
#include <list>
#include <string>
#include <array>
#include <sstream>
#include <mutex>
#include <memory>
#include <vector>
#include "aaa_hal_guard/Hal3AGuardTag.h"

namespace mtk {
namespace hal3a {

struct LogHandle {
  char enumTag[20] = "";
  char moduleName[30] = "";
  char literalTag[30] = "";
  int64_t setCTimeout = 0;
  uint64_t setNTimeout = 0;
  LogHandle() = default;
  LogHandle(std::string tag, std::string name, std::string msg)
    : setCTimeout(100), setNTimeout(5000) {
        for (uint32_t i = 0; i < tag.length(); i++)
          enumTag[i] = tag[i];
        enumTag[tag.length()] = '\0';
        for (uint32_t i = 0; i < name.length(); i++)
          moduleName[i] = name[i];
        moduleName[name.length()] = '\0';
        for (uint32_t i = 0; i < msg.length(); i++)
          literalTag[i] = msg[i];
        literalTag[msg.length()] = '\0';
    }

  LogHandle(std::string tag, std::string name, std::string msg,
      int64_t cTimeout, uint64_t nTimeout)
    : setCTimeout(cTimeout), setNTimeout(nTimeout) {
        for (uint32_t i = 0; i < tag.length(); i++)
          enumTag[i] = tag[i];
        enumTag[tag.length()] = '\0';
        for (uint32_t i = 0; i < name.length(); i++)
          moduleName[i] = name[i];
        moduleName[name.length()] = '\0';
        for (uint32_t i = 0; i < msg.length(); i++)
          literalTag[i] = msg[i];
        literalTag[msg.length()] = '\0';
    }
};

struct TimerHandle {
  Tag3AEnum tag;
  uint64_t start_sec = 0;
  uint64_t start_ms = 0;
  uint64_t end_sec = 0;
  uint64_t end_ms = 0;
  int64_t exe_time = 0;
  bool updated = false;
  TimerHandle() = default;
  TimerHandle(Tag3AEnum tag, uint64_t sec, uint64_t ms)
    : tag(tag), start_sec(sec), start_ms(ms) {}
};

struct FrameHandle {
  uint64_t request_id = 0;
  bool is_critical = false;
  Tag3AEnum cur_module;
  std::vector<TimerHandle> module_times;
  FrameHandle() = default;
};

class Hal3AGuard {
 public:
  explicit Hal3AGuard(uint32_t sensor_idx);
  ~Hal3AGuard() {}

  static Hal3AGuard* GetInstance(uint32_t sensor_idx);
  char* GetLog(uint64_t startTag);
  void RecordStartTime(Tag3AEnum tag);
  void RecordEndTime(Tag3AEnum tag);
  void initTimerRecord(Tag3AEnum tag, uint64_t request_id, bool isCritical);
  void intervalCheck(uint64_t request_id, uint64_t tag, uint64_t timeout);

 private:
  void FindTimeout(uint32_t preTag, uint32_t curTag);
  void FindTimeout(uint32_t curTag);

 protected:
  uint32_t m_sensor_index;
  FrameHandle m_frame;
  std::unordered_map<Tag3AEnum, LogHandle> m_map;
  std::vector<Tag3AEnum> m_starttag_vec =\
            {kStart3A, kStartStreamOn, kStartInit, kStartCf,
            kStartUninit, kStartStreamOff};
  char dump_log[1024] = "";
  bool m_debug_log;
};

};  // namespace hal3a
};  // namespace mtk
#endif  // AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_AAA_HAL_GUARD_HAL3AGUARD_H_
