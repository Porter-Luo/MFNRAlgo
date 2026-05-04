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
 * MediaTek Inc. (C) 2022. All rights reserved.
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
#define LOG_TAG "CTMTestConcurrentQueue"

#include <mtkcam-interfaces/taskmgr/CentralTaskMgr.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

#include <thread>
#include <future>
#include <vector>
#include <atomic>
#include <chrono>
#include <functional>

#include "gtest/gtest.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_CENTRAL_TASK_MGR);

using NSCam::CTM::CentralTaskMgr;
using NSCam::CTM::kTypePriorityDefault;
using NSCam::CTM::kTypeNeedFuture;

#define CTMLogD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define CTMLogI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define CTMLogE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define CTMLogF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)

#define QUEUE_NAME "CTMConcurrent"

TEST(TestConcurrentQueue, LambdaSum1to100) {
  const int round = 100;
  const uint32_t task_type = (kTypePriorityDefault | kTypeNeedFuture);
  auto queue = CentralTaskMgr::createQueue(
          CentralTaskMgr::QueueParam(QUEUE_NAME));

  {
    uint32_t result = 0;
    auto handle = CentralTaskMgr::asyncPost(queue, task_type, [&](){
              for (int i = 0; i < round; i++) {
                result += i;
              }});
    auto fu = handle->get_future();
    EXPECT_EQ(fu.valid(), true);
    fu.get();
    EXPECT_EQ(result, 4950);
  }

  {
    uint32_t result = 0;
    auto handle = CentralTaskMgr::asyncPost(queue, [&](){
              for (int i = 0; i < round; i++) {
                result += i;
              }});
    EXPECT_EQ(handle->has_future(), false);
    // auto fu = handle->get_future();  --> cannot get_future, would assert
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    EXPECT_EQ(result, 4950);
  }
}

TEST(TestConcurrentQueue, LambdaMultiThreadCount500) {
  const int round = 100;
  const int async_count = 5;
  auto queue = CentralTaskMgr::createQueue(
          CentralTaskMgr::QueueParam(QUEUE_NAME));
  std::atomic<uint32_t> sum = {0};

  auto func = [&](){
    for (int i = 0; i < round; i++) {
      CentralTaskMgr::asyncPost(queue, [&](){sum++;});
    }
  };

  for (int i = 0; i < async_count; i++) {
    std::async(std::launch::async, func);
  }

  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  EXPECT_EQ(round * async_count, sum.load());
}

class MyMath {
 public:
  MyMath() {}
  ~MyMath() {}
  void square(const int i) {result_ = i * i;}
  inline int result() {return result_;}

 private:
  int result_ = 0;
};

TEST(TestConcurrentQueue, MemberFunc) {
  auto queue = CentralTaskMgr::createQueue(
          CentralTaskMgr::QueueParam(QUEUE_NAME));
  int num = 5;

  MyMath m;
  CentralTaskMgr::asyncPost(queue, &MyMath::square, &m, num);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  EXPECT_EQ(m.result(), num * num);

  num = 7;
  // bind into std::function
  CentralTaskMgr::asyncPost(queue, std::bind(&MyMath::square, &m, num));
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  EXPECT_EQ(m.result(), num * num);
}
