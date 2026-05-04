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

#include "pipeline/hwnode/p1/test/P1NodeUT.h"

#include <cinttypes>
#include <cstddef>
#include <cstdlib>
#include <chrono>
#include <future>
#include <thread>
#include <iostream>

#include "gtest/gtest.h"

namespace NSCam {
namespace v3 {
namespace pipeline {
namespace NSP1Node {
namespace test {
namespace {

TEST_F(P1NodeUT, NormalTest) {
  using self = std::decay_t<decltype(*this)>;
  int32_t timeout_in_sec = NSCam::Utils::Properties::property_get_int32(
          "vendor.debug.camera.p1.ut.timeout", 60);
  {
    std::cout << "\t<config> +++ Param: timeout(" << timeout_in_sec
              << ") sec" << std::endl;
    auto startFuture = std::async(std::launch::async, &self::start, this);
    if (startFuture.wait_for(std::chrono::seconds(timeout_in_sec))
        != std::future_status::ready) {
      MY_LOGE("config timeout");
      std::cout << "Error: config timeout" << std::endl;
      std::abort();
    }
    std::cout << "\t<config> ---" << std::endl;
  }
  {
    auto requestFuture = std::async(std::launch::async, [this]() {
      int32_t test_num = NSCam::Utils::Properties::property_get_int32(
            "vendor.debug.camera.p1.ut.testnum", 20);
      auto& p1NodeMap = getP1NodeMap();
      std::uint32_t sensorId = getSensorList()[0];
      std::cout << "\t<request> +++ Param: sensorId(" << sensorId
                << ") testCount(" << test_num << ")" << std::endl;
      ASSERT_TRUE(p1NodeMap.find(sensorId) != p1NodeMap.end());
      auto& pP1Node = p1NodeMap.at(sensorId);
      CAM_ULOGM_TAG_CUSTGUARD_BEGIN("P1NodeUT timeout", 15000, 20000,
          "P1NodeUT");
      for (int i = 0; i < test_num; ++i) {
        auto frame = createPipelineFrame(sensorId);
        while (pP1Node->queue(frame) != 0) {
          std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        if (i % 10 == 0)
          std::cout << "\t<TestRequest> F:" << frame->getFrameNo()
                    << " R:" << frame->getRequestNo() << " +++" << std::endl;
      }
      CAM_ULOGM_TAG_CUSTGUARD_END();
    });
    if (requestFuture.wait_for(std::chrono::seconds(timeout_in_sec))
        != std::future_status::ready) {
      MY_LOGE("request timeout");
      std::cout << "Error: request timeout" << std::endl;
      std::abort();
    }
    std::cout << "\t<request> ---" << std::endl;
  }
  {
    std::cout << "\t<flush> +++" << std::endl;
    auto stopFuture = std::async(std::launch::async, &self::stop, this);
    if (stopFuture.wait_for(std::chrono::seconds(timeout_in_sec))
        != std::future_status::ready) {
      MY_LOGE("flush timeout");
      std::cout << "Error: flush timeout" << std::endl;
      std::abort();
    }
    std::cout << "\t<flush> ---" << std::endl;
  }
}

TEST_P(P1NodeParamUT, NormalParamTest) {
  using self = std::decay_t<decltype(*this)>;
  int32_t timeout_in_sec = NSCam::Utils::Properties::property_get_int32(
          "vendor.debug.camera.p1.ut.timeout", 60);
  int32_t skip_secure = NSCam::Utils::Properties::property_get_int32(
          "vendor.debug.camera.p1.ut.skip_secure_test", 0);
  if ((skip_secure > 0) && (getSecType() != SecType::mem_normal)) {
    std::cout << "Skip test for SecType(" << static_cast<uint32_t>(getSecType())
              << ")" << std::endl;
    return;
  }
  {
    std::cout << "\t<config> +++ Param: timeout(" << timeout_in_sec
              << ") sec" << std::endl;
    auto startFuture = std::async(std::launch::async, &self::start, this);
    if (startFuture.wait_for(std::chrono::seconds(timeout_in_sec))
        != std::future_status::ready) {
      MY_LOGE("config timeout");
      std::cout << "Error: config timeout" << std::endl;
      std::abort();
    }
    std::cout << "\t<config> ---" << std::endl;
  }
  {
    auto requestFuture = std::async(std::launch::async, [this]() {
      int32_t test_num = NSCam::Utils::Properties::property_get_int32(
            "vendor.debug.camera.p1.ut.testnum", 20);
      if (isSkipTest()) {
        std::cout << "\t<Notify> skip sensor(" << getSensorList()[0]
        << ") test." << std::endl;
        return;
      }
      auto& p1NodeMap = getP1NodeMap();
      std::uint32_t sensorId = getSensorList()[0];
      std::cout << "\t<request> +++ Param: sensorId(" << sensorId
                << ") testCount(" << test_num << ")" << std::endl;
      ASSERT_TRUE(p1NodeMap.find(sensorId) != p1NodeMap.end());
      auto& pP1Node = p1NodeMap.at(sensorId);
      CAM_ULOGM_TAG_CUSTGUARD_BEGIN("P1NodeUT timeout", 15000, 20000,
          "P1NodeUT");
      for (int i = 0; i < test_num; ++i) {
        auto frame = createPipelineFrame(sensorId);
        while (pP1Node->queue(frame) != 0) {
          std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        if (i % 10 == 0)
          std::cout << "\t<TestRequest> F:" << frame->getFrameNo()
                    << " R:" << frame->getRequestNo() << " +++" << std::endl;
      }
      CAM_ULOGM_TAG_CUSTGUARD_END();
    });
    if (requestFuture.wait_for(std::chrono::seconds(timeout_in_sec))
        != std::future_status::ready) {
      MY_LOGE("request timeout");
      std::cout << "Error: request timeout" << std::endl;
      std::abort();
    }
    std::cout << "\t<request> ---" << std::endl;
  }
  {
    std::cout << "\t<flush> +++" << std::endl;
    auto stopFuture = std::async(std::launch::async, &self::stop, this);
    if (stopFuture.wait_for(std::chrono::seconds(timeout_in_sec))
        != std::future_status::ready) {
      MY_LOGE("flush timeout");
      std::cout << "Error: flush timeout" << std::endl;
      std::abort();
    }
    std::cout << "\t<flush> ---" << std::endl;
  }
}

INSTANTIATE_TEST_SUITE_P(InstantiationName,
                         P1NodeParamUT,
                         testing::Combine(
                           testing::ValuesIn(P1NodeParamUT::sensorListParams),
                           testing::ValuesIn(P1NodeParamUT::SecTypeParams),
                           testing::ValuesIn(P1NodeParamUT::scenarioParams)));

}  // namespace
}  // namespace test
}  // namespace NSP1Node
}  // namespace pipeline
}  // namespace v3
}  // namespace NSCam
