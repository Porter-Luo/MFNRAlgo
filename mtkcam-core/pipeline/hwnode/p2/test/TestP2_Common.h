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
 * MediaTek Inc. (C) 2017. All rights reserved.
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
#ifndef PIPELINE_HWNODE_P2_TEST_TESTP2_COMMON_H_
#define PIPELINE_HWNODE_P2_TEST_TESTP2_COMMON_H_

// std library
#include <iostream>
#include <memory>
#include <set>
#include <string>

#include "gtest/gtest.h"

#include "DebugControl.h"
#define PIPE_TRACE TRACE_STREAMING_PROCESSOR
#define PIPE_CLASS_TAG "Suite_StreamingProcessor"
#include "PipeLog.h"

#include "ImageBufferPool.h"

#include "../P2_StreamingProcessor.h"
#include "../P2_MWData.h"

extern int g_argc;
extern char** g_argv;

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_PROC_COMMON);

namespace P2 {
//********************************************
// UT log
//********************************************
#define UTLOG(fmt, arg...) \
  printf("[%s][%s] " fmt "\n", LOG_TAG, __FUNCTION__, ##arg)

#define MY_UTLOG(fmt, arg...) FP_DO(MY_LOGD(fmt, ##arg); UTLOG(fmt, ##arg))

#define MY_UTSCOPEDTRACE() UTScopedTrace ___tracer(__FUNCTION__)

class UTScopedTrace {
 public:
  explicit UTScopedTrace(const char* funcName) : mFuncName(funcName) {
    printf("[%s][%s] + \n", LOG_TAG, mFuncName.c_str());
    CAM_ULOGD(NSCam::Utils::ULog::MOD_P2_PROC_COMMON,
              "[%s] +", mFuncName.c_str());
  }

  ~UTScopedTrace() {
    printf("[%s][%s] - \n", LOG_TAG, mFuncName.c_str());
    CAM_ULOGD(NSCam::Utils::ULog::MOD_P2_PROC_COMMON,
              "[%s] -", mFuncName.c_str());
  }
  std::string mFuncName;
};

//********************************************
// Config
//********************************************
class Config {
 public:
  Config()
      : streamSize(MSize(1936, 1088)),
        previewSize(MSize(1920, 1088)),
        videoSize(MSize(1920, 1080)),
        youv_r1_Size(MSize(1936, 1088)),
        youv_r2_Size(MSize(968, 574)),
        me0_Size(MSize(576, 336)) {}

  void dump() {
    MY_UTLOG("streamSize(%dx%d) previewSize(%dx%d) videoSize(%dx%d)\n",
             streamSize.w, streamSize.h, previewSize.w, previewSize.h,
             videoSize.w, videoSize.h);
    MY_UTLOG("main1Idx(%d/%d) main2Idx(%d/%d) isDualCam(%d)\n", main1Idx,
             main2Idx, main1DevIdx, main2DevIdx, isDualCam);
  }

 public:
  const MSize youv_r1_Size;
  const MSize youv_r2_Size;
  const MSize youv_r3_Size;
  const MSize youv_r4_Size;
  const MSize me0_Size;

  const MSize streamSize;
  const MSize previewSize;
  const MSize videoSize;

  const int main1Idx = 0;
  const int main2Idx = 2;
  const int main1DevIdx = std::pow(2, main1Idx);
  const int main2DevIdx = std::pow(2, main2Idx);
  const bool isDualCam = false;
};

//********************************************
// Testing Environment
//********************************************
class P2Environment : public testing::Environment {
 public:
  void SetUp() override;
  void TearDown() override;

 private:
  NSCam::IHalSensor* HalSensorInit();
  void HalSensorUninit();

 private:
  NSCam::IHalSensor* mpHalSensor;
};

//********************************************
// P2FrameRequestCreater
//********************************************

class P2FrameRequestCreater {
 public:
  std::shared_ptr<P2FrameRequest> createRequest(
      const ILog& log,
      const std::shared_ptr<P2InfoObj>& pP2Info);
  ~P2FrameRequestCreater();

 private:
  MUINT32 mFrameCount = 0;
};

}  // namespace P2

#endif  // PIPELINE_HWNODE_P2_TEST_TESTP2_COMMON_H_
