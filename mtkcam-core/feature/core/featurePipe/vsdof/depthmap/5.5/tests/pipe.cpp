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
 * MediaTek Inc. (C) 2010. All rights reserved.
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

#define LOG_TAG "DepthMapPipe/test/PipeTest"

#include <gtest/gtest.h>

#include <time.h>
#include <iostream>
#include <chrono>
#include <thread>
#include <memory>
#include <vector>

#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h"
#include "mtkcam-interfaces/feature/stereo/StereoCamEnum.h"
#include "mtkcam-interfaces/feature/stereo/pipe/IDepthMapPipe.h"

#include "5.5/utils/Log.h"
#include "5.5/tests/common/TestUtil.h"
#include "5.5/tests/common/BaseTest.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

using NSCam::v1::Stereo::SeneorModuleType;
using NSCam::v1::Stereo::StereoFeatureMode;
using std::literals::chrono_literals::operator""ms;
using DepthParamPtr = std::shared_ptr<NSDepthMap::FeaturePipeParam>;

class PipeTest : public BaseTest {
 public:
};

DepthParamPtr createRequest(const uint32_t& reqNo,
                            const uint32_t& frameNo,
                            const uint32_t& masterID,
                            const uint32_t& slaveID,
                            const uint32_t& isFullPack,
                            const int32_t& moduleRot,
                            DepthEnquePack& enquePack) {
  // new request
  DepthParamPtr ptr = std::make_shared<NSDepthMap::FeaturePipeParam>(
          reqNo, frameNo, masterID, slaveID, isFullPack,
          moduleRot, WaitingListener::CB, nullptr);
  // prepare input
  prepareInputBuffer(ptr, enquePack);
  // prepare output
  prepareOutputBuffer(ptr, enquePack);
  // prepare meta
  prepareMetadata(ptr, enquePack);

  return ptr;
}

TEST_F(PipeTest, NormalPreview) {
  TRACE_FUNC_ENTER();
  UT ut;
  EXPECT_TRUE(ut.isReadyToUT()) << "UT is not ready!";
  // get master/slave sensor index
  int32_t __masterID = 0, __slaveID = 0;
  StereoSettingProvider::getStereoSensorIndex(__masterID, __slaveID);
  // prepare usage hint to create pipe
  IDepthMapPipe::UsageHint hint;
  {
    // sensor idex
    hint.m_sensor_ids.emplace_back((uint32_t)__masterID);
    hint.m_sensor_ids.emplace_back((uint32_t)__slaveID);
    // stereo scenario
    hint.m_scenario = StereoHAL::eSTEREO_SCENARIO_PREVIEW;
    // feature mode
    hint.m_feature_mode = IDepthMapPipe::FEATURE_VSDOF;
    // flow type
    hint.m_flow_type = IDepthMapPipe::FLOW_STANDARD;
  }
  // create depth enque pack
  DepthEnquePack __enquePack;
  // create depthmap pipe
  IDepthMapPipe* mFeaturePipe = IDepthMapPipe::createInstance(hint);
  if (mFeaturePipe) {
    bool ret = mFeaturePipe->init();
    EXPECT_TRUE(ret) << "init DepthMapPipe failed";
  } else {
    VSDOF_LOGE("Cannot create DepthMapPipe");
    return;
  }
  // create depthmap request
  const size_t __req_size = 1;
  const uint32_t __reqNo = 1;
  const uint32_t __frameNo = 0;
  const bool __isFullPack = true;
  std::vector<DepthParamPtr> __request_list;
  __request_list.resize(__req_size);
  for (size_t i = 0; i < __req_size; i++) {
    __request_list.emplace_back(
      createRequest(__reqNo, __frameNo,
                    __masterID, __slaveID,
                    __isFullPack,
                    StereoSettingProvider::getModuleRotation(),
                    __enquePack));
  }
  std::this_thread::sleep_for(1000ms);
  // test normal request
  for (auto it = __request_list.begin(); it != __request_list.end(); it++) {
    mFeaturePipe->enque(*it);
    std::this_thread::sleep_for(33ms);
  }
  VSDOF_LOGD("start to wait!!....");
  bool bRet = WaitingListener::waitRequestAtLeast(__req_size, 8, 4);
  VSDOF_LOGD("Wait done!!....");
  EXPECT_TRUE(bRet);

  VSDOF_LOGD("Delete DepthMapPipe...");
  mFeaturePipe->uninit();
  mFeaturePipe->destroyInstance();
  mFeaturePipe = nullptr;

  TRACE_FUNC_EXIT();
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
