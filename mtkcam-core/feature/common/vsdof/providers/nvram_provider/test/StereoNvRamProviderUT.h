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

/*******************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
 *AND AGREES THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK
 *SOFTWARE") RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO
 *BUYER ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 *WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 *WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 *NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 *RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED
 *IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK ONLY TO
 *SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
 *SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
 *LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
 *MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
 *REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK
 *FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
 *WITH THE LAWS OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
 *PRINCIPLES.
 ******************************************************************************/
#ifndef FEATURE_COMMON_VSDOF_PROVIDERS_NVRAM_PROVIDER_TEST_STEREONVRAMPROVIDERUT_H_
#define FEATURE_COMMON_VSDOF_PROVIDERS_NVRAM_PROVIDER_TEST_STEREONVRAMPROVIDERUT_H_

#include <gtest/gtest.h>
#include <limits.h>

#include <array>
#include <chrono>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h"
#include "mtkcam-interfaces/utils/LogicalCam/ILogicalCamInfoProvider.h"

#include "internal/stereo_nvram_provider_imp.h"

template <class T>
inline bool isEqual(T value, T expect) {
  if (value != expect) {
    print("[Value ]", value);
    print("[Expect]", expect);

    return false;
  }

  return true;
}

using std::chrono_literals::operator""ms;
using std::chrono_literals::operator""s;

class Runnable {
 public:
  virtual void run() = 0;
  virtual ~Runnable() = default;

 protected:
  constexpr static size_t MAXIMUM_MESSAGE_PER_THREAD = 10;
  constexpr static uint32_t MAGIC_NUMBER_SRC = 123;
  constexpr static uint32_t MAGIC_NUMBER_DST = 456;
};

class ThreadObj final {
 public:
  ThreadObj() {}

  explicit ThreadObj(Runnable* const r, const int32_t i)
    : pRunnable(r), threadID(i) {}
  virtual ~ThreadObj() { wait(); }

  ThreadObj(const ThreadObj& obj) = delete;
  ThreadObj& operator=(const ThreadObj& rhs) = delete;

  ThreadObj(ThreadObj&& rhs) {
    thread = std::move(rhs.thread);
    pRunnable = std::move(rhs.pRunnable);
    rhs.pRunnable = nullptr;
  }

  ThreadObj& operator=(ThreadObj&& rhs) {
    thread = std::move(rhs.thread);
    pRunnable = std::move(rhs.pRunnable);
    rhs.pRunnable = nullptr;
    return *this;
  }

  void start() { thread = std::thread(&ThreadObj::run, this); }

  void wait() {
    if (thread.joinable()) {
      thread.join();
    }
    if (pRunnable) {
      delete pRunnable;
    }
  }

 private:
  std::thread thread;
  int32_t threadID;
  Runnable* pRunnable;

  void run() {
    if (pRunnable) {
      pRunnable->run();
    }
  }
};

class Producer final : public Runnable {
 public:
  explicit Producer(const int32_t id)
    : threadID(id),
      threadObj(nullptr),
      ptr(StereoHAL::IStereoNvRamProvider::getInstance()) {}
  virtual ~Producer() = default;

  void run() override {
    size_t messageProduced = 0;
    while (messageProduced < MAXIMUM_MESSAGE_PER_THREAD) {
      StereoHAL::N3D_INFO_TO_SAT data;
      {
        data._source = MAGIC_NUMBER_SRC + messageProduced;
        data._target = MAGIC_NUMBER_DST + messageProduced;
      }
      ptr->setLearnInfo(messageProduced, data);
      printf("Producer setLearnInfo %d\n", messageProduced);
      messageProduced++;
      std::this_thread::sleep_for(33ms);
    }
  }

  void setThread(ThreadObj* const thread) { threadObj = thread; }

 private:
  std::shared_ptr<StereoHAL::IStereoNvRamProvider> ptr = nullptr;
  int32_t threadID;
  ThreadObj* threadObj;
};

class Consumer final : public Runnable {
 public:
  explicit Consumer(const int32_t id)
    : threadID(id),
      threadObj(nullptr),
      ptr(StereoHAL::IStereoNvRamProvider::getInstance()) {}
  virtual ~Consumer() = default;

  void run() override {
    size_t messageConsumed = 0;
    while (messageConsumed < MAXIMUM_MESSAGE_PER_THREAD) {
      StereoHAL::LearnInfoQueryParam query(messageConsumed);
      query._n3dInfo._source = MAGIC_NUMBER_SRC + messageConsumed;
      ptr->getLearnInfo(query);
      printf("Consumer getLearnInfo %d\n", messageConsumed);
      messageConsumed++;
      std::this_thread::sleep_for(33ms);
    }
  }

  void setThread(ThreadObj* const thread) { threadObj = thread; }

 private:
  std::shared_ptr<StereoHAL::IStereoNvRamProvider> ptr = nullptr;
  int32_t threadID;
  ThreadObj* threadObj;
};

class StereoNvRamProviderUTBase : public ::testing::Test {
 public:
  StereoNvRamProviderUTBase() {
    // Set in main.cpp
    _logicalDeviceID = StereoSettingProvider::getLogicalDeviceID();
    const auto pCamProvider = NSCam::ILogicalCamInfoProvider::getInstance();
    _sensorIDs = pCamProvider->getSensorIds(_logicalDeviceID);
    // Reset setting provider
    StereoSettingProvider::setLogicalDeviceParam({_logicalDeviceID, 0});
  }

  virtual ~StereoNvRamProviderUTBase() {}

 protected:
  virtual void init() {}

  virtual void _setUp() {
    printf("SetUp++\n");
    const auto ptr = StereoHAL::IStereoNvRamProvider::getInstance();
    {
      float groupKey = 1.0f;
      auto cPtr = static_cast<StereoHAL::StereoNvRamProviderImp*>(ptr.get());
      StereoSettingProvider::getStereoSensorDevIndex(_sensorDevIndex[0],
                                                     _sensorDevIndex[1],
                                                     groupKey);
      // 1x
      if (!cPtr->_readNvRamBuffer(CAMERA_NVRAM_DATA_GEOMETRY,
                                  _sensorDevIndex[0],
                                  (void*&)_nvramGeoData)) {
        return;
      }
      printf("readNvRamBuffer pass %f %p\n", groupKey, _nvramGeoData);
      if (!cPtr->_writeNvRamBuffer(CAMERA_NVRAM_DATA_GEOMETRY,
                                   _sensorDevIndex[0])) {
        return;
      }
      printf("writeNvRamBuffer pass %f\n", groupKey);
      // 2x
      groupKey = 0.5f;
      StereoSettingProvider::getStereoSensorDevIndex(_sensorDevIndex[0],
                                                     _sensorDevIndex[1],
                                                     groupKey);
      if (!cPtr->_readNvRamBuffer(CAMERA_NVRAM_DATA_GEOMETRY,
                                  _sensorDevIndex[0],
                                  (void*&)_nvramGeoData)) {
        return;
      }
      printf("readNvRamBuffer pass %f %p\n", groupKey, _nvramGeoData);
      if (!cPtr->_writeNvRamBuffer(CAMERA_NVRAM_DATA_GEOMETRY,
                                   _sensorDevIndex[0])) {
        return;
      }
      printf("writeNvRamBuffer pass %f\n", groupKey);
    }
    // producer
    {
      _producer = new Producer(0);
      ThreadObj t(_producer, 0);
      _producer->setThread(&t);
      _threadList[0] = std::move(t);
    }
    // consumer
    {
      _consumer = new Consumer(1);
      ThreadObj t(_consumer, 1);
      _consumer->setThread(&t);
      _threadList[1] = std::move(t);
    }
    // start threads
    for (size_t i = 0; i < MAX_CONCURRENT_USERS; ++i) {
      _threadList[i].start();
    }
    printf("SetUp--\n");
  }

  virtual void _tearDown() {
    std::this_thread::sleep_for(1s);
    printf("TearDown++\n");
    _logicalDeviceID = -1;
    _nvramGeoData = nullptr;
    _sensorIDs.clear();
    printf("TearDown--\n");
  }

  virtual void _runAutoTest() {
    _setUp();
    _tearDown();
  }

 protected:
  // Init
  int32_t _logicalDeviceID = -1;
  std::vector<int32_t> _sensorIDs;

  int32_t _sensorSensorIndex[2] = {-1, -1};
  int32_t _sensorDevIndex[2] = {-1, -1};
  NVRAM_CAMERA_GEOMETRY_STRUCT* _nvramGeoData = nullptr;

  constexpr static size_t MAX_CONCURRENT_USERS = 2;
  std::array<ThreadObj, MAX_CONCURRENT_USERS> _threadList;
  Producer* _producer = nullptr;
  Consumer* _consumer = nullptr;
};

#endif  // FEATURE_COMMON_VSDOF_PROVIDERS_NVRAM_PROVIDER_TEST_STEREONVRAMPROVIDERUT_H_
