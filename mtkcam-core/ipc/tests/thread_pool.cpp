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

#define LOG_TAG "threadpool_test"

#include <mtkcam-core/ipc/utils/ThreadPool.h>
#include <mtkcam-core/ipc/utils/Log.h>

#include <internal/ipc/tests/TestBase.h>

#include <memory>
#include <string>

CAM_ULOG_DECLARE_MODULE_ID(MOD_CAMERA_HAL_SERVER);

namespace NSCam {
namespace testing {

using ::NSCam::ipc::utils::ThreadPool;

/**
 * This test fixture is for testing class ThreadPool.
 */
class ThreadPoolTest : public TestBase {};  // class ThreadPoolTest

class Foo {
 public:
  explicit Foo(int num) : mNum(num) {}
  int addWithFooAndReturn(int a, int b) {
    mNum += a + b;
    return mNum;
  }

 private:
  int mNum;
};  // class Foo

void hello_world(std::string message) {
  CAM_ULOGMD("hello_world: %s", message.c_str());
}

std::string get_hello_world() {
  return "Hello World from a returned string";
}

TEST_F(ThreadPoolTest, defaultConstructor) {
  ThreadPool pool;
}

TEST_F(ThreadPoolTest, postTask) {
  ThreadPool pool(2);

  auto start = std::chrono::steady_clock::now();

  // lambda
  auto future1 = pool.postTask([] { CAM_ULOGMD("Hello World by a lambda"); });

  // function with argument
  auto future2 = pool.postTask(hello_world, "Hello World by a static function");

  // function with return value
  auto future3 = pool.postTask(get_hello_world);

  // lambda of bounded function
  auto future4 =
      pool.postTask([] { hello_world("Hello World by a bound function"); });

  // lambda of bounded member function (captured local instance by smart
  // pointer)
  std::shared_ptr<Foo> foo = std::make_shared<Foo>(7);
  CAM_ULOGMD("foo instance outside lambda(0x%" PRIxPTR ")",
             reinterpret_cast<intptr_t>(foo.get()));
  auto future5 = pool.postTask([foo] {
    CAM_ULOGMD("foo instance inside lambda(0x%" PRIxPTR ")",
               reinterpret_cast<intptr_t>(foo.get()));
    CAM_ULOGMD("lambda of bounded member function: %d",
               foo->addWithFooAndReturn(10, 20));
    return reinterpret_cast<intptr_t>(foo.get());
  });

  future1.get();
  future2.get();
  std::string returnedMsg = future3.get();
  CAM_ULOGMD("%s", returnedMsg.c_str());
  future4.get();
  intptr_t fooAddrInLambda = future5.get();
  EXPECT_EQ(reinterpret_cast<intptr_t>(foo.get()), fooAddrInLambda)
      << "inconsistent address of foo instance";

  pool.requestExit();

  const auto elapsedTime =
      std::chrono::duration_cast<std::chrono::milliseconds>(
          std::chrono::steady_clock::now() - start);

  constexpr std::chrono::milliseconds kThreashold(500);

  EXPECT_TRUE(elapsedTime <= kThreashold)
      << "the total execution time (" << elapsedTime.count() << " ms) exceeds "
      << kThreashold.count() << " ms";
}

}  // namespace testing
}  // namespace NSCam
