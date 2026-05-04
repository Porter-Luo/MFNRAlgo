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

#ifndef FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_5_5_TESTS_COMMON_TESTUTIL_H_
#define FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_5_5_TESTS_COMMON_TESTUTIL_H_

#define LOG_TAG "test/Common"

#include <string>
#include <vector>
#include <memory>

#include "./camera_custom_stereo.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/def/ImageFormat.h"
#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"
#include "mtkcam-interfaces/utils/std/common.h"
#include "mtkcam-interfaces/def/common.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_size_provider.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h"
#include "mtkcam-interfaces/utils/hw/IPowerOnOffController.h"
#include "mtkcam-interfaces/feature/stereo/pipe/IDepthMapPipe.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"

#include "5.5/flowOption/DepthMapFlowOption.h"
#include "5.5/DepthMapPipeNode.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

// Must hold hal buffers lifecycle in DepthEnquePack
class DepthEnquePack {
  struct Input {
    std::shared_ptr<mcam::IImageBuffer> mFE1 = nullptr;
    std::shared_ptr<mcam::IImageBuffer> mFE2 = nullptr;
    std::shared_ptr<mcam::IImageBuffer> mDepth1 = nullptr;
    std::shared_ptr<mcam::IImageBuffer> mDepth2 = nullptr;
    std::shared_ptr<mcam::IImageBuffer> mAIStream1 = nullptr;


    std::shared_ptr<IMetadata> mAppIn = nullptr;
    std::shared_ptr<IMetadata> mHalIn1 = nullptr;
    std::shared_ptr<IMetadata> mHalIn2 = nullptr;
    std::shared_ptr<IMetadata> mP1RetIn = nullptr;
  };

  struct Output {
    std::shared_ptr<mcam::IImageBuffer> mDMBG = nullptr;
    std::shared_ptr<IMetadata> mAppOut = nullptr;
    std::shared_ptr<IMetadata> mHalOut = nullptr;
  };

 public:
  Input mInput;
  Output mOutput;
};

class WaitingListener {
 public:
  static std::mutex sMutex;
  static int sCBCount;
  static int sDoneCount;
  static int sBufRelCount;

 public:
  static void CB(const NSDepthMap::FeaturePipeParam::eResultMsg msg,
                 const NSDepthMap::FeaturePipeParam& param);
  static bool waitRequest(unsigned int targetTimes, unsigned int timeout_sec);
  static bool waitRequestAtLeast(unsigned int targetTimes,
                                 unsigned int timeout_sec,
                                 float least_wait_sec);
};

class UT {
 public:
  UT();
  virtual ~UT();

 public:
  bool isReadyToUT() { return m_is_ready_to_ut; }

 private:
  bool __constructLogicalCamInfo();
  bool __powerOnSensor();
  bool __powerOffSensor();

 private:
  std::shared_ptr<NSCam::IPowerOnOffController> __powerController = nullptr;
  size_t m_sensor_count = 0;
  size_t m_device_count = 0;
  std::vector<int32_t> m_sensor_ids;
  int m_logical_device_id = 3;
  bool m_is_ready_to_ut = false;
};

// create empty buffer
std::shared_ptr<mcam::IImageBuffer> createBuffer(
    const mcam::IImageBufferAllocator::ImgParam imgParam,
    const char* name,
    const uint32_t usage);

bool prepareInputBuffer(const std::shared_ptr<NSDepthMap::FeaturePipeParam>&,
                        DepthEnquePack&);
bool prepareOutputBuffer(const std::shared_ptr<NSDepthMap::FeaturePipeParam>&,
                         DepthEnquePack&);
bool prepareMetadata(const std::shared_ptr<NSDepthMap::FeaturePipeParam>&,
                     DepthEnquePack&);

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_5_5_TESTS_COMMON_TESTUTIL_H_
