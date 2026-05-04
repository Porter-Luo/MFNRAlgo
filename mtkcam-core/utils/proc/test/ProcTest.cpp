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

#include <algorithm>
#include <atomic>
#include <iostream>
#include <memory>
#include <random>
#include <thread>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "mtkcam-interfaces/utils/proc/Proc.h"
#include "mtkcam-interfaces/utils/proc/Gate.h"
#include "mtkcam-interfaces/utils/proc/Profile.h"
#include "mtkcam-interfaces/utils/proc/SMeta.h"


namespace NSCam {
namespace Proc {

using TestMeta = FreeSMeta<>;

struct TestUserData : public SMetaValue {
  int value;

  explicit TestUserData(int v) : value(v) {}
};


struct TestStruct : public SMetaValue {
  std::atomic_int value;
  static std::atomic_int sNumInstances;

  explicit TestStruct(int v) : value(v) {
    sNumInstances.fetch_add(1, std::memory_order_relaxed);
  }

  ~TestStruct() {
    sNumInstances.fetch_sub(1, std::memory_order_relaxed);
  }
};


std::atomic_int TestStruct::sNumInstances(0);


void testTouch(
    const std::shared_ptr<int> &in, const std::shared_ptr<int> &out) {
  *out = *in + 1;
}

void testTouch(const std::shared_ptr<std::atomic_int> &in,
    const std::shared_ptr<std::atomic_int> &out) {
  if (in == out) {
    out->fetch_add(1, std::memory_order_relaxed);
  } else {
    out->store(in->load(std::memory_order_acquire) + 1,
      std::memory_order_release);
  }
}

void testTouch(
    const std::shared_ptr<TestMeta> &in,
    const std::shared_ptr<TestMeta> &out) {
  if (in == out) {
    out->castGet<TestStruct>(0)->value.fetch_add(
        1, std::memory_order_relaxed);
  } else {
    out->set(0, std::make_shared<TestStruct>(
        in->castGet<TestStruct>(0)->value.load() + 1));
  }
}


template <typename _MetaT>
class Sleep : public ThreadedProc<_MetaT> {
  PROC_DECLARE_USING(ThreadedProc<_MetaT>);

 public:
  Sleep(int fromMs, int upToMs) :
      ParentProc("Sleep", 0),
      mIsInited(false), mIsStarted(false),
      mIsStopped(false), mIsFlushed(false),
      rd(), gen(rd()), dis(fromMs, upToMs) {
  }

  bool mIsInited;
  bool mIsStarted;
  bool mIsStopped;
  bool mIsFlushed;

 protected:
  void onSubInit(const ProcInitParam<MetaT>&) override {
    mIsInited = true;
  }

  void onSubStart() override {
    mIsStarted = true;
  }

  bool onRun(const ProcInput<MetaT>& request) override {
    int ms = dis(gen);
    if (ms > 0)
      std::this_thread::sleep_for(std::chrono::milliseconds(ms));

    if (request.streamData)
      testTouch(request.streamData, request.streamData);

    auto output = std::make_shared<MetaT>();
    testTouch(request.input, output);
    this->notifyDone(request.requestId, std::move(output), 0);

    return true;
  }

  void onSubStop() override {
    mIsStopped = true;
  }

  void onSubFlush() override {
    mIsFlushed = true;
  }

 private:
  std::random_device rd;
  std::mt19937 gen;
  std::uniform_int_distribution<int> dis;
};


TEST(Functional, SingleProc) {
  auto proc = makeProc<Sleep<int>>(2, 5);
  constexpr int nRequests = 5;
  std::atomic_int nCallbacked(0);

  proc->setCallback(
      [&nCallbacked](const ProcOutput<int>& output) {
        std::cout << output.requestId << ": "
                  << *output.output << " " << std::endl;
        EXPECT_EQ(1, *output.output);
        EXPECT_EQ(1, *output.streamData);
        EXPECT_EQ(1011,
            std::static_pointer_cast<TestUserData>(
            output.userData)->value);

        nCallbacked.fetch_add(1);
      });

  proc->init(ProcInitParam<int>());
  EXPECT_TRUE(proc->mIsInited);

  proc->start();
  EXPECT_TRUE(proc->mIsStarted);

  for (int i = 0; i < nRequests; i++) {
    ProcInput<int> request;
    request.requestId = i;
    request.streamData = std::make_shared<int>(0);
    request.input = std::make_shared<int>(0);
    request.userData = std::make_shared<TestUserData>(1011);
    proc->enque(request);
  }
  proc->waitUntilDone();
  EXPECT_EQ(nRequests, nCallbacked.load());

  proc->stop();
  EXPECT_TRUE(proc->mIsStopped);

  proc->flush();
  EXPECT_TRUE(proc->mIsFlushed);
}


TEST(Functional, CallbackProc) {
  auto cbProc = makeProc<CallbackProc<Sleep<std::atomic_int>>>(1, 8);
  auto proc = makeProc<ManagedProc<std::atomic_int>>(std::move(cbProc));

  constexpr int nRequests = 10;
  std::atomic_int nCallbacked(0);

  proc->setCallback(
      [&nCallbacked](const ProcOutput<std::atomic_int>& output) {
        EXPECT_EQ(1, output.output->load(std::memory_order_acquire));
        nCallbacked.fetch_add(1);
      });

  Sleep<std::atomic_int>& innerProc =
      proc->assoProc<CallbackProc<Sleep<std::atomic_int>>>().assoProc();
  proc->init(ProcInitParam<std::atomic_int>());
  EXPECT_TRUE(innerProc.mIsInited);

  for (int i = 0; i < nRequests; i++) {
    ProcInput<std::atomic_int> request;
    request.requestId = i;
    request.input = std::make_shared<std::atomic_int>(0);
    proc->enque(request);
  }
  EXPECT_TRUE(innerProc.mIsStarted);  // Auto start

  proc->waitUntilDone();
  EXPECT_EQ(nRequests, nCallbacked.load());

  // Stop should be invoked automatically on destruction
  // proc->stop();
}


TEST(Functional, QueuedProc) {
  auto proc = makeProc<QueuedProc<Sleep<std::atomic_int>>>(1, 8);
  constexpr int nRequests = 10;
  std::atomic_int nCallbacked(0);

  proc->setCallback(
      [&nCallbacked](const ProcOutput<std::atomic_int>& output) {
        EXPECT_EQ(1, output.output->load(std::memory_order_acquire));
        nCallbacked.fetch_add(1);
      });

  proc->init(ProcInitParam<std::atomic_int>());
  proc->start();

  for (int i = 0; i < nRequests; i++) {
    ProcInput<std::atomic_int> request;
    request.requestId = i;
    request.input = std::make_shared<std::atomic_int>(0);
    proc->enque(request);
  }
  proc->waitUntilDone();
  EXPECT_EQ(nRequests, nCallbacked.load());

  proc->stop();
  proc->flush();
}


TEST(Functional, Sequantial) {
  auto proc =
      sequential(
          makeProc<Sleep<std::atomic_int>>(1, 5),
          makeProc<Sleep<std::atomic_int>>(2, 8));

  constexpr int nRequests = 20;
  std::atomic_int nCallbacked(0);

  proc->setCallback(
      [&nCallbacked](const ProcOutput<std::atomic_int>& output) {
        EXPECT_EQ(2, output.output->load(std::memory_order_acquire));
        nCallbacked.fetch_add(1);
      });

  proc->init(ProcInitParam<std::atomic_int>());
  proc->start();
  for (int i = 0; i < nRequests; i++) {
    ProcInput<std::atomic_int> request;
    request.requestId = i;
    request.input = std::make_shared<std::atomic_int>(0);
    proc->enque(request);
  }
  proc->waitUntilDone();
  EXPECT_EQ(nRequests, nCallbacked.load());

  proc->stop();
  proc->flush();
}


TEST(Functional, Concurrent) {
  auto proc =
      concurrent(
          makeProc<Sleep<std::atomic_int>>(1, 5),
          makeProc<Sleep<std::atomic_int>>(2, 8));

  constexpr int nRequests = 20;
  std::atomic_int nCallbacked(0);

  proc->setCallback(
      [&nCallbacked](const ProcOutput<std::atomic_int>& output) {
        // Value is merged(added) by Concurrent
        EXPECT_EQ(2, output.output->load(std::memory_order_acquire));
        nCallbacked.fetch_add(1);
      });

  proc->init(ProcInitParam<std::atomic_int>());
  proc->start();
  for (int i = 0; i < nRequests; i++) {
    ProcInput<std::atomic_int> request;
    request.requestId = i;
    request.input = std::make_shared<std::atomic_int>(0);
    proc->enque(request);
  }
  proc->waitUntilDone();
  EXPECT_EQ(nRequests, nCallbacked.load());

  proc->stop();
  proc->flush();
}


class IncDecProc : public DumpEavesdropper<std::atomic_int> {
 public:
  IncDecProc(std::atomic_int& globalCount,
      const std::function<void(int v)>& verify) :
    mGlobalCount(globalCount), mVerify(verify) {}

 protected:
  ResultT onEavesdrop(const ProcInput<MetaT>&) override {
    int v = mGlobalCount.fetch_add(1, std::memory_order_acq_rel);
    mVerify(v + 1);
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    mGlobalCount.fetch_sub(1, std::memory_order_acq_rel);
    return RET_OK;
  }

 private:
  std::atomic_int& mGlobalCount;
  std::function<void(int v)> mVerify;
};


TEST(Functional, MutexProc) {
  std::atomic_int globalCount(10);

  auto verify = [](int v) {
    EXPECT_EQ(11, v);  // at most 10+1
  };

  auto proc = makeProc<MutexProc<Sequential<std::atomic_int>>>();
  for (int i = 0; i < 10; i++)
    proc->assoProc().add(makeEavesdrop<IncDecProc>(globalCount, verify));

  constexpr int nRequests = 20;
  std::atomic_int nCallbacked(0);

  proc->setCallback(
      [&nCallbacked](const ProcOutput<std::atomic_int>&) {
        nCallbacked.fetch_add(1);
      });

  proc->init(ProcInitParam<std::atomic_int>());
  proc->start();
  for (int i = 0; i < nRequests; i++) {
    ProcInput<std::atomic_int> request;
    request.requestId = i;
    proc->enque(request);
  }
  proc->waitUntilDone();
  EXPECT_EQ(nRequests, nCallbacked.load());

  proc->stop();
  proc->flush();
}


TEST(Functional, GatedProc) {
  static constexpr int NUM_OF_CON = 3;
  std::atomic_int globalCount(0);
  std::mutex mMaxMutex;
  int maxValue = 0;

  auto verify = [&mMaxMutex, &maxValue](int v) {
    EXPECT_LE(v, NUM_OF_CON);

    std::lock_guard<std::mutex> lock(mMaxMutex);
    maxValue = std::max(maxValue, v);
  };

  auto arbitrator =
      std::make_shared<DefaultArbitrator>(NUM_OF_CON);

  auto proc = makeProc<Concurrent<std::atomic_int>>();
  for (int i = 0; i < 10; i++) {
    proc->add(
        makeProc<GatedProc<std::atomic_int>>("TestGate", i, arbitrator,
            makeEavesdrop<IncDecProc>(globalCount, verify)));
  }

  constexpr int nRequests = 20;
  std::atomic_int nCallbacked(0);

  proc->setCallback(
      [&nCallbacked](const ProcOutput<std::atomic_int>&) {
        nCallbacked.fetch_add(1);
      });

  proc->init(ProcInitParam<std::atomic_int>());
  proc->start();
  for (int i = 0; i < nRequests; i++) {
    ProcInput<std::atomic_int> request;
    request.requestId = i;
    request.input = std::make_shared<std::atomic_int>(0);
    proc->enque(request);
  }
  proc->waitUntilDone();
  EXPECT_EQ(nRequests, nCallbacked.load());
  EXPECT_EQ(maxValue, NUM_OF_CON);

  proc->stop();
  proc->flush();
}


TEST(Functional, DPTZ_Simulation) {
  class P1 : public Sleep<TestMeta> {
   public:
    P1() : Sleep(3, 5) { }
  };

  class MCNR : public Sleep<TestMeta> {
   public:
    MCNR() : Sleep(10, 13) { }
  };

  class UserLib : public Sleep<TestMeta> {
   public:
    UserLib() : Sleep(4, 8) { }
  };
  using UserAnalysis = UserLib;
  using UserPreview = UserLib;
  using UserAuxiliary = UserLib;

  class WarpPQ : public Sleep<TestMeta> {
   public:
    WarpPQ() : Sleep(5, 7) { }
  };
  using WarpPQCrz = WarpPQ;

  class MultiWarpPQ : public Sleep<TestMeta> {
   public:
    MultiWarpPQ() : Sleep(30, 80) { }
  };

  class StoreToZSLPool : public Sleep<TestMeta> {
   public:
    StoreToZSLPool() : Sleep(1, 2) { }
  };

  auto proc =
      sequential(
          makeProc<P1>(),
          concurrent(
              sequential(
                  makeProc<MCNR>(),
                  makeProc<UserAnalysis>(),
                  makeProc<WarpPQ>()),
              sequential(
                  makeProc<MCNR>(),
                  makeProc<UserPreview>(),
                  makeProc<WarpPQCrz>()),
              sequential(
                  makeProc<MCNR>(),
                  makeProc<UserAuxiliary>(),
                  makeProc<MultiWarpPQ>()),
              makeProc<StoreToZSLPool>()));

  constexpr int nRequests = 40;
  std::atomic_int nCallbacked(0);

  proc->setCallback(
      [&nCallbacked](const ProcOutput<TestMeta>& output) {
        EXPECT_EQ(11, output.streamData->castGet<TestStruct>(0)->value.load());
        nCallbacked.fetch_add(1);
      });

  proc->init(ProcInitParam<TestMeta>());
  proc->start();
  for (int i = 0; i < nRequests; i++) {
    ProcInput<TestMeta> request;
    request.requestId = i;

    auto streamData = std::make_shared<TestMeta>();;
    streamData->set(0, std::make_shared<TestStruct>(0));
    request.streamData = streamData;

    auto input = std::make_shared<TestMeta>();
    input->set(0, std::make_shared<TestStruct>(0));
    request.input = input;

    proc->enque(request);
  }
  proc->waitUntilDone();
  EXPECT_EQ(nRequests, nCallbacked.load());

  proc->stop();
  proc->flush();

  // No leak
  EXPECT_EQ(0, TestStruct::sNumInstances.load(std::memory_order_relaxed));
}


class FastProc : public LightEavesdropper<int> {
 protected:
  ResultT onEavesdrop(const ProcInput<int>&) override  {
    return RET_OK;
  }
};


class MayBreak : public Adapter<int> {
  PROC_DECLARE_USING(Adapter<int>);

 public:
  explicit MayBreak(InstanceId id) :
      ParentProc(id), rd(), gen(rd()), dis(0, 10) {
  }

 protected:
  ResultT onAdapt(const ProcInput<int>& input,
      const std::shared_ptr<int>& output) override {
    *output = *input.input;
    if (dis(gen) <= 1) {
    #if 0
      std::cout << "[" << getInstanceId() << "] Break at "
                << input.requestId << std::endl;
    #endif
      return RET_NORMAL_BREAK;
    }
    return RET_OK;
  }

 private:
  std::random_device rd;
  std::mt19937 gen;
  std::uniform_int_distribution<int> dis;
};


std::unique_ptr<IProc<int>> createStressTestFlow() {
  auto arbitrator = std::make_shared<DefaultArbitrator>(2);
  auto subFlow =
      concurrent(
          makeProc<Sleep<int>>(0, 1),
          makeEavesdrop<FastProc>(),
          makeProc<Sleep<int>>(1, 2),
          sequential(
              withId(makeProc<Sleep<int>>(0, 1), 0x100),
              makeAdapt<MayBreak>(0x20),
              concurrent(
                  makeProc<Sleep<int>>(0, 1),
                  makeProc<Sleep<int>>(0, 1),
                  withPriority(makeProc<Sleep<int>>(0, 1), 1),
                  makeProc<Sleep<int>>(0, 1),
                  makeProc<GatedProc<int>>("Gate1", 0x10, arbitrator,
                      makeProc<Sleep<int>>(1, 2)))),
          makeProc<GatedProc<int>>("Gate2", 0x11, arbitrator,
              makeProc<Sleep<int>>(1, 2)),
          sequential(
              makeAdapt<MayBreak>(0x21),
              makeProc<Sleep<int>>(1, 3),
              makeProc<GatedProc<int>>("Gate3", 0x12, arbitrator,
                  makeProc<Sleep<int>>(0, 1))));

  auto flow = inOrder<QueuedProc<Sequential<int>>>(
      std::move(subFlow),
      makeAdapt<MayBreak>(300),
      limitReqNum(makeProc<MutexProc<Sleep<int>>>(0, 1), 2));

  return std::move(flow);
}


TEST(Stress, Enque) {
  auto flow = createStressTestFlow();

  std::atomic_int nCallbacked(0);
  std::atomic<RequestId> mPrevReqId(0);
  flow->setCallback(
      [&nCallbacked, &mPrevReqId](const ProcOutput<int>& output) {
        if (output.requestId >= 1) {
          // inorder
          EXPECT_GT(output.requestId, mPrevReqId.load());
        }
        // Stream data was carried successfully
        EXPECT_TRUE(output.streamData);
        mPrevReqId.store(output.requestId);
        nCallbacked.fetch_add(1);
      });

  constexpr int nRequests = 10000;

  flow->init(ProcInitParam<int>());
  flow->start();
  for (int i = 0; i < nRequests; i++) {
    ProcInput<int> request;
    request.requestId = i;
    request.streamData = std::make_shared<int>(0);
    request.input = std::make_shared<int>(0);
    flow->enque(request);
  }
  for (int n = 0; n < 3; n++) {
    EXPECT_FALSE(flow->waitUntilDone(1));
  }

  bool allDone = flow->waitUntilDone();
  EXPECT_TRUE(allDone);
  EXPECT_EQ(nRequests, nCallbacked.load());

  flow->stop();
  flow->flush();
}


TEST(Stress, SimpleStop) {
  auto arbitrator = std::make_shared<DefaultArbitrator>(1);

  using CreateFunctionT = std::function<std::unique_ptr<IProc<int>>()>;
  std::vector<CreateFunctionT> flowCases = {
    [] { return makeProc<Sleep<int>>(1, 2); },
    [] { return makeProc<QueuedProc<Sleep<int>>>(1, 2); },
    [] { return makeProc<CallbackProc<Sleep<int>>>(1, 2); },
    [] { return makeProc<MutexProc<Sleep<int>>>(1, 2); },
    [] { return sequential(
        makeProc<Sleep<int>>(0, 1), makeProc<Sleep<int>>(1, 2)); },
    [] { return sequential(
        makeEavesdrop<FastProc>(), makeProc<Sleep<int>>(1, 2)); },
    [] { return sequential(
        makeProc<Sleep<int>>(0, 1), makeProc<Sleep<int>>(1, 2)); },
    [] { return concurrent(
        makeProc<Sleep<int>>(0, 1), makeProc<Sleep<int>>(1, 2)); },
    [] { return inOrderConcurrent(
        makeProc<Sleep<int>>(0, 1), makeProc<Sleep<int>>(1, 2)); },
    [&arbitrator] { return concurrent(
        gated(0x10, arbitrator, makeProc<Sleep<int>>(1, 2)),
        gated(0x11, arbitrator, makeProc<Sleep<int>>(1, 2))); },
  };

  int index = 0;
  for (auto& create : flowCases) {
    std::cout << "SimpleStop run case " << index << std::endl;
    index++;
    for (int n = 0; n < 200; n++) {
      auto flow = create();

      std::atomic_int nCallbacked(0);
      flow->setCallback(
          [&nCallbacked](const ProcOutput<int>&) {
            nCallbacked.fetch_add(1);
          });

      static constexpr int nRequests = 500;
      flow->init(ProcInitParam<int>());
      flow->start();
      for (int i = 0; i < nRequests; i++) {
        ProcInput<int> request;
        request.requestId = i;
        request.streamData = std::make_shared<int>(0);
        request.input = std::make_shared<int>(0);
        flow->enque(request);
      }

      const int sleepMs = (n % 100) * 4 + 1;
      std::this_thread::sleep_for(std::chrono::milliseconds(sleepMs));

      // No wait, force stop
      flow->stop();
      int nCallbacked1 = nCallbacked.load();

      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      int nCallbacked2 = nCallbacked.load();

      flow->flush();
      int nCallbacked3 = nCallbacked.load();

      EXPECT_TRUE(nCallbacked1 == nCallbacked2);
      EXPECT_TRUE(nCallbacked2 == nCallbacked3);
    }
  }
}


TEST(Stress, ComplexStop) {
  for (int n = 0; n < 300; n++) {
    auto flow = createStressTestFlow();

    std::atomic_int nCallbacked(0);
    flow->setCallback(
        [&nCallbacked](const ProcOutput<int>&) {
          nCallbacked.fetch_add(1);
        });

    static constexpr int nRequests = 500;
    flow->init(ProcInitParam<int>());
    flow->start();
    for (int i = 0; i < nRequests; i++) {
      ProcInput<int> request;
      request.requestId = i;
      request.streamData = std::make_shared<int>(0);
      request.input = std::make_shared<int>(0);
      flow->enque(request);
    }

    const int sleepMs = (n % 100) * 4 + 1;
    std::this_thread::sleep_for(std::chrono::milliseconds(sleepMs));

    // No wait, force stop
    flow->stop();
    int nCallbacked1 = nCallbacked.load();

    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    int nCallbacked2 = nCallbacked.load();

    flow->flush();
    int nCallbacked3 = nCallbacked.load();

    EXPECT_TRUE(nCallbacked1 == nCallbacked2);
    EXPECT_TRUE(nCallbacked2 == nCallbacked3);
  }
}


template <typename _Meta>
class TestMonitor : public ProcMonitor<_Meta> {
 public:
  using FlagSetT = Debug::FlagSetT;
  using ProcFlag = Debug::ProcFlag;
  using FuncEvent = Debug::FuncEvent;

  explicit TestMonitor(FlagSetT flags)
      : ProcMonitor<_Meta>(flags), numOfEvents(0) {
  }

  std::atomic_int numOfEvents;

 protected:
  void onLogFuncEvent(
      const char* procName, InstanceId instanceId,
      ProcFlag flag, FuncEvent event) override {
    std::cout << procName << ":" << instanceId << " "
              << getFuncName(flag) << "() " << getInd(event) << std::endl;
    numOfEvents.fetch_add(1);
  }

  void onDumpRequests(
      const char* procName, InstanceId instanceId,
      Debug::IRequestStatusIter<_Meta>& iter) override {
    std::cout << procName << ":" << instanceId;
    Debug::RequestStatus<_Meta> reqStatus;
    if (iter.next(&reqStatus)) {
      std::cout << " is running - "
                << reqStatus.requestId << ": 0x"
                << std::hex << reqStatus.status << std::dec;
      while (iter.next(&reqStatus)) {
        std::cout << ", " << reqStatus.requestId;
        if (reqStatus.status != 0)
          std::cout << ": 0x" << std::hex
                    << reqStatus.status << std::dec;
      }
    } else {
      std::cout << " is empty.";
    }

    std::cout << std::endl;
  }

 private:
  const char* getFuncName(ProcFlag flag) {
    switch (flag) {
      case ProcFlag::LOG_INIT: return "init";
      case ProcFlag::LOG_START: return "start";
      case ProcFlag::LOG_STOP: return "stop";
      case ProcFlag::LOG_FLUSH: return "flush";
      default:
        break;
    }
    return "";
  }

  const char* getInd(FuncEvent event) {
    switch (event) {
      case FuncEvent::ENTER: return "+";
      case FuncEvent::EXIT: return "-";
      default:
        break;
    }
    return "";
  }
};


class TestIODebug : public ProcIODebug<int> {
 public:
  explicit TestIODebug(Debug::FlagSetT flags) :
      ProcIODebug<int>(flags),
      numOfEntered(0), numOfExited(0) {}

  std::atomic_int numOfEntered;
  std::atomic_int numOfExited;

  virtual ~TestIODebug() {
    EXPECT_GT(numOfEntered.load(), 0);
    EXPECT_TRUE(numOfEntered.load() == numOfExited.load());
  }

 protected:
  void onLogEntered(
      const char* procName, InstanceId instanceId,
      const ProcInput<int>& request) override {
    if (instanceId != 0) {
      numOfEntered.fetch_add(1);
      if (instanceId == 300 || instanceId == 500) {
        std::cout << procName << ":" << instanceId
                  << "  Req:" << request.requestId << " +" << std::endl;
      }
    }
  }

  void onLogExited(
      const char* procName, InstanceId instanceId,
      const ProcOutput<int>& output) override {
    if (instanceId != 0) {
      numOfExited.fetch_add(1);
      if (instanceId == 300 || instanceId == 500) {
        std::cout << procName << ":" << instanceId
                  << "  Req:" << output.requestId << " -" << std::endl;
      }
    }
  }
};


TEST(Debug, TestDebug) {
  using NSCam::Proc::Debug::LOG_OPERATIONS;

  static constexpr int nRequests = 15;

  auto monitor = std::make_shared<TestMonitor<int>>(LOG_OPERATIONS);
  {
    auto arbitrator = std::make_shared<DefaultArbitrator>();
    auto flow = sequential(
        inOrderConcurrent(
            withId(makeProc<Sleep<int>>(10, 20), 100),
            withId(makeProc<Sleep<int>>(5, 15), 200),
            gated(310, arbitrator,
              withId(makeProc<Sleep<int>>(5, 15), 300))),
        withId(makeProc<Sleep<int>>(5, 10), 400),
        gated(510, arbitrator,
              withId(makeProc<Sleep<int>>(5, 15), 500)));
    auto managed = makeProc<ManagedProc<int>>(std::move(flow), true);

    std::atomic_int nCallbacked(0);

    managed->setCallback(
        [&nCallbacked](const ProcOutput<int>&) {
          nCallbacked.fetch_add(1);
        });

    ProcVisitParam<int> visitParam(ProcVisitCommand::ATTACH_MONITOR, monitor);
    managed->visit(visitParam);

    managed->init(ProcInitParam<int>());

    for (int i = 0; i < nRequests; i++) {
      ProcInput<int> input(i);
      input.input = std::make_shared<int>(0);

      if (i & 2) {  // Attach a IODebug to some requests
        auto debug = std::make_shared<TestIODebug>(Debug::LOG_TRACE);
        input.debug = std::move(debug);
      }

      managed->enque(input);
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    ProcVisitParam<int> dumpCommand(ProcVisitCommand::PROC_DUMP_STATE);
    managed->visit(dumpCommand);

    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    managed->visit(dumpCommand);

    managed->waitUntilDone();
  }

  constexpr int EXPECT_NUM_EVENTS =
      10 *  // Procs
      4 *  // functions
      2;   // enter/exit
  EXPECT_EQ(EXPECT_NUM_EVENTS, monitor->numOfEvents.load());
}

TEST(Debug, TestProfile) {
  using NSCam::Proc::Debug::LOG_OPERATIONS;

  static constexpr int nRequests = 10;

  auto flow = sequential(
      concurrent(
          withId(makeProc<Sleep<int>>(10, 20), 0x10),
          withId(makeProc<Sleep<int>>(5, 15), 0x20)),
      withId(makeProc<Sleep<int>>(10, 20), 0x40));
  auto managed = makeProc<ManagedProc<int>>(std::move(flow), true);

  int nPrinted = 0;
  auto printLatencies =
      [&nPrinted](const LatencyStatistics& stat) {
        std::cout
            << "Req:" << stat.requestId
            << ", total:" << stat.totalLatencyUs << " us" << std::endl;
        for (auto& latency : stat.latencies) {
          std::cout
              << "  In instance:" << latency.instanceId
              << " => latency: " << latency.durationUs
              << " us, exited: " << latency.exited << std::endl;
        }
        EXPECT_EQ(stat.latencies.size(), 3);
        nPrinted++;
      };

  managed->setCallback(
      [&printLatencies](const ProcOutput<int>& output) {
        auto profile =
          std::static_pointer_cast<SimpleRequestProfiler<int>>(output.debug);
        profile->dump(printLatencies);
      });

  managed->init(ProcInitParam<int>());

  for (int i = 0; i < nRequests; i++) {
    ProcInput<int> input(i);
    input.input = std::make_shared<int>(0);
    auto profile =
        std::make_shared<SimpleRequestProfiler<int>>(input.requestId);
    input.debug = std::move(profile);
    managed->enque(input);
  }

  managed->waitUntilDone();

  EXPECT_GT(nPrinted, 0);
}

}  // namespace Proc
}  // namespace NSCam


int main(int argc, char *argv[]) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
