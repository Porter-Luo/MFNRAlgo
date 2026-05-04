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
#include <chrono>
#include <iostream>
#include <memory>
#include <random>
#include <thread>
#include <utility>

#include "gtest/gtest.h"
#include "mtkcam-interfaces/utils/proc/Proc.h"
#include "mtkcam-interfaces/utils/proc/SMeta.h"
#include "mtkcam-interfaces/utils/proc/Sync.h"


#define MY_LOGD(_fmt, _args...) do { \
    char _log_buffer[1024]; \
    ::snprintf(_log_buffer, sizeof(_log_buffer), _fmt, ##_args); \
    std::cout << _log_buffer << std::endl; \
  } while (0)


using NSCam::Proc::ProcInitParam;
using NSCam::Proc::ProcInput;
using NSCam::Proc::ProcOutput;
using NSCam::Proc::ProcBase;
using NSCam::Proc::CallbackProc;
using NSCam::Proc::QueuedProc;
using NSCam::Proc::Sequential;
using NSCam::Proc::sequential;
using NSCam::Proc::Concurrent;
using NSCam::Proc::MutexProc;
using NSCam::Proc::ManagedProc;
using NSCam::Proc::Adapter;
using NSCam::Proc::LightEavesdropper;
using NSCam::Proc::DumpEavesdropper;
using NSCam::Proc::makeProc;
using NSCam::Proc::makeAdapt;
using NSCam::Proc::makeEavesdrop;
using NSCam::Proc::addProcIf;
using NSCam::Proc::Signal;
using NSCam::Proc::OneItemPipe;
using NSCam::SMetaValue;
using NSCam::Proc::RET_OK;


namespace NSCam {

struct DemoBuffer : public SMetaValue {
  unsigned int content[1];
  unsigned int size;

  DemoBuffer() {
    content[0] = 0;
    size = 0;
  }
};


template <typename _MetaT>
class DemoProcBase : public Proc::ThreadedProc<_MetaT> {
  PROC_DECLARE_USING(Proc::ThreadedProc<_MetaT>);

 public:
  explicit DemoProcBase(const char* name) : ParentProc(name, 0) {}

 protected:
  void onSubInit(const ProcInitParam<MetaT>&) override {}
};


enum DemoMetaKey {
  MAIN_IMG,
  MDP_WROT_TARGET,
  MDP_WDMA_TARGET,
  MDP_WROT,
  MDP_WDMA,
  MDP_PQ,
  TNR_MAIN_TARGET,

  P1_YUV,
  P1_TIMESTAMP,
  P1_ASYNC_YUV_SIGNAL,
  P1_ASYNC_YUV_PIPE,
  P1_SAMPLE_TIME,
  FACE_REGIONS,
};

struct PQParam : public SMetaValue {
  unsigned int addVal;
  explicit PQParam(int v) : addVal(v) {}
};

struct TimeStamp : public SMetaValue {
  const std::chrono::time_point<std::chrono::steady_clock> time;

  explicit TimeStamp(
      const std::chrono::time_point<std::chrono::steady_clock>& _time)
      : time(_time) {
  }
};

struct FaceRegions : public SMetaValue {};

ASSOCIATE_SMETA_TYPE(DemoMetaKey::MAIN_IMG, DemoBuffer);
ASSOCIATE_SMETA_TYPE(DemoMetaKey::MDP_WROT_TARGET, DemoBuffer);
ASSOCIATE_SMETA_TYPE(DemoMetaKey::MDP_WDMA_TARGET, DemoBuffer);
ASSOCIATE_SMETA_TYPE(DemoMetaKey::MDP_WROT, DemoBuffer);
ASSOCIATE_SMETA_TYPE(DemoMetaKey::MDP_WDMA, DemoBuffer);
ASSOCIATE_SMETA_TYPE(DemoMetaKey::MDP_PQ, PQParam);
ASSOCIATE_SMETA_TYPE(DemoMetaKey::TNR_MAIN_TARGET, DemoBuffer);

ASSOCIATE_SMETA_TYPE(DemoMetaKey::P1_YUV, DemoBuffer);
ASSOCIATE_SMETA_TYPE(DemoMetaKey::P1_TIMESTAMP, TimeStamp);
ASSOCIATE_SMETA_TYPE(DemoMetaKey::P1_ASYNC_YUV_SIGNAL, Signal);
ASSOCIATE_SMETA_TYPE(DemoMetaKey::P1_ASYNC_YUV_PIPE, OneItemPipe<DemoBuffer>);
ASSOCIATE_SMETA_TYPE(DemoMetaKey::FACE_REGIONS, FaceRegions);


typedef SMeta<DemoMetaKey> DemoMeta;


// [Local input]
//   MAIN_IMG : DemoBuffer
//   MDP_WROT_TARGET : DemoBuffer
//   MDP_WDMA_TARGET : (optional)DemoBuffer
//   MDP_PQ : (optional)PQParam
// [Local output]
//   MDP_WDMA : DemoBuffer
//   MDP_WROT : DemoBuffer
class MDP : public DemoProcBase<DemoMeta> {
  PROC_DECLARE_USING(DemoProcBase<DemoMeta>);

 public:
  MDP() : ParentProc("MDP") {}

 protected:
  bool onRun(const ProcInput<DemoMeta>& request) override {
    auto inputBuffer = request.input->getNoNull<MAIN_IMG>();  // Must
    auto wrotBuffer = request.input->getNoNull<MDP_WROT_TARGET>();  // Must
    auto wdmaBuffer = request.input->get<MDP_WDMA_TARGET>();  // Optional
    auto pq = request.input->get<MDP_PQ>();  // Optional

    // Processing
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    if (pq) {
      applyPQ(wrotBuffer, inputBuffer, pq);
      if (wdmaBuffer)
        applyPQ(wdmaBuffer, inputBuffer, pq);
    } else {
      copy(wrotBuffer, inputBuffer);
      if (wdmaBuffer)
        copy(wdmaBuffer, inputBuffer);
    }

    auto output = std::make_shared<DemoMeta>();
    // When we have multiple entries to read/write, use multiOper()
    // can avoid frequent mutex lock/unlock
    output->multiOper([&](LockedSMeta<DemoMetaKey> &container) {
      container.put<MDP_WROT>(wrotBuffer);
      if (wdmaBuffer)
        container.put<MDP_WDMA>(wdmaBuffer);
    });

    this->notifyDone(request.requestId, std::move(output), RET_OK);

    return true;
  }

 private:
  void applyPQ(
    const std::shared_ptr<DemoBuffer>& outputBuffer,
    const std::shared_ptr<DemoBuffer>& inputBuffer,
    const std::shared_ptr<PQParam> pq) {
    outputBuffer->content[0] = inputBuffer->content[0] + pq->addVal;
  }

  void copy(
    const std::shared_ptr<DemoBuffer>& outputBuffer,
    const std::shared_ptr<DemoBuffer>& inputBuffer) {
    outputBuffer->content[0] = inputBuffer->content[0];
  }
};

// [Local input]
//   MDP_WROT : DemoBuffer
class PrintMDPOut : public LightEavesdropper<DemoMeta> {
  PROC_DECLARE_USING(LightEavesdropper<DemoMeta>);
 protected:
  NSCam::Proc::ResultT onEavesdrop(const ProcInput<MetaT>& input) override {
    MY_LOGD("  MDP out: Request %u: MDP WROT:%s WDMA:%s",
        input.requestId,
        (input.input->get<MDP_WROT>() ? "yes" : "no"),
        (input.input->get<MDP_WDMA>() ? "yes" : "no"));
    return RET_OK;
  }
};

// [Local input]
//   MDP_WROT : DemoBuffer
class DumpMDPOut : public DumpEavesdropper<DemoMeta> {
  PROC_DECLARE_USING(DumpEavesdropper<DemoMeta>);

 public:
  DumpMDPOut() : ParentProc("DumpMDP") {}

 protected:
  NSCam::Proc::ResultT onEavesdrop(const ProcInput<MetaT>& input) override {
    auto wrot = input.input->getNoNull<MDP_WROT>();
    MY_LOGD("  WROT: content[0]:%u size:%u", wrot->content[0], wrot->size);
    auto wdma = input.input->get<MDP_WDMA>();
    if (wdma)
      MY_LOGD("  WDMA: content[0]:%u size:%u", wdma->content[0], wdma->size);

    return RET_OK;
  }
};


// [Stream input]
//   TNR_MAIN_TARGET : DemoBuffer
// [Local input]
//   MDP_WROT : DemoBuffer
// [Local output]
//   MAIN_IMG <- MDP_WROT(input) : DemoBuffer
//   TNR_MAIN_TARGET(stream) : DemoBuffer
class MDPToTNR : public NSCam::Proc::Adapter<DemoMeta> {
  PROC_DECLARE_USING(NSCam::Proc::Adapter<DemoMeta>);
 protected:
  NSCam::Proc::ResultT onAdapt(
      const ProcInput<DemoMeta>& input,
      const std::shared_ptr<DemoMeta>& output) override {
    output->put<MAIN_IMG>(input.input->getNoNull<MDP_WROT>());
    output->put<TNR_MAIN_TARGET>(
        input.streamData->consumeNoNull<TNR_MAIN_TARGET>());
    return RET_OK;
  }
};

// [Local input]
//   MAIN_IMG : DemoBuffer
//   TNR_MAIN_TARGET : DemoBuffer
// [Local output]
//   MAIN_IMG : DemoBuffer
class TNR : public DemoProcBase<DemoMeta> {
  PROC_DECLARE_USING(DemoProcBase<DemoMeta>);

 public:
  TNR() : ParentProc("TNR") {}

 protected:
  bool onRun(const ProcInput<DemoMeta>& request) override {
    auto inputBuffer = request.input->getNoNull<MAIN_IMG>();
    auto outputBuffer = request.input->getNoNull<TNR_MAIN_TARGET>();

    std::this_thread::sleep_for(std::chrono::milliseconds(4));
    if (mPrevImg3o) {
      outputBuffer->content[0] =
          (inputBuffer->content[0] + mPrevImg3o->content[0]) / 2;
      outputBuffer->size = inputBuffer->size;
    } else {
      outputBuffer->content[0] = inputBuffer->content[0];
      outputBuffer->size = inputBuffer->size;
      mPrevImg3o = std::make_shared<DemoBuffer>();
      mPrevImg3o->content[0] = inputBuffer->content[0];
      mPrevImg3o->size = inputBuffer->size;
    }

    auto output = std::make_shared<DemoMeta>();
    output->put<MAIN_IMG>(outputBuffer);

    this->notifyDone(request.requestId, std::move(output), RET_OK);

    return true;
  }

  void onSubFlush() override {
    mPrevImg3o.reset();
  }

 private:
  std::shared_ptr<DemoBuffer> mPrevImg3o;
};


// [Stream input]
//   MDP_WROT_TARGET : DemoBuffer
//   MDP_PQ : PQParam
// [Local input]
//   MDP_WROT : DemoBuffer
// [Local output]
//   MAIN_IMG <- MAIN_IMG(input) : DemoBuffer
//   MDP_WROT_TARGET(stream) : DemoBuffer
//   MDP_PQ(stream) : PQParam
class TNRtoMDP : public NSCam::Proc::Adapter<DemoMeta> {
  PROC_DECLARE_USING(NSCam::Proc::Adapter<DemoMeta>);

 public:
  TNRtoMDP() : ParentProc("TNRtoMDP") {}

 protected:
  NSCam::Proc::ResultT onAdapt(
      const ProcInput<DemoMeta>& input,
      const std::shared_ptr<DemoMeta>& output) override {
    output->put<MAIN_IMG>(input.input->getNoNull<MAIN_IMG>());
    output->put<MDP_WROT_TARGET>(
        input.streamData->consumeNoNull<MDP_WROT_TARGET>());
    output->put<MDP_PQ>(
        input.streamData->consumeNoNull<MDP_PQ>());
    return RET_OK;
  }
};


TEST(Demo, PQ_TNR) {
  bool bitTrue = true;

  auto seq = makeProc<Sequential<DemoMeta>>("PQ+TNR");
  seq->add(makeProc<MDP>());
  if (bitTrue)
    seq->add(makeEavesdrop<DumpMDPOut>());
  seq->add(makeAdapt<MDPToTNR>());
  seq->add(makeProc<TNR>());

  std::atomic_int nCallbacked(0);
  constexpr int nRequests = 10;
  seq->setCallback(
      [&nCallbacked](const ProcOutput<DemoMeta>& output) {
        auto buffer = output.output->get<MAIN_IMG>();
        EXPECT_TRUE(buffer);
        MY_LOGD(" Request %" PRIrid ": content[0]:%u size:%u",
            output.requestId, buffer->content[0], buffer->size);
        nCallbacked.fetch_add(1);
      });

  seq->init(ProcInitParam<DemoMeta>());
  seq->start();
  auto pqParam = std::make_shared<PQParam>(2);

  for (int i = 0; i < nRequests; i++) {
    ProcInput<DemoMeta> request;
    request.requestId = i;
    request.input = std::make_shared<DemoMeta>();
    request.streamData = std::make_shared<DemoMeta>();

    auto inputBuffer = std::make_shared<DemoBuffer>();
    inputBuffer->content[0] = 10 * i;
    inputBuffer->size = 1920;

    // For MDP input
    request.input->put<MAIN_IMG>(inputBuffer);
    auto wrotBuffer = std::make_shared<DemoBuffer>();
    wrotBuffer->size = 720;
    request.input->put<MDP_WROT_TARGET>(wrotBuffer);
    request.input->put<MDP_PQ>(pqParam);

    // For MDPtoTNR
    auto tnrOut = std::make_shared<DemoBuffer>();
    tnrOut->size = 720;
    request.streamData->put<TNR_MAIN_TARGET>(tnrOut);

    seq->enque(request);
  }

  seq->waitUntilDone();
  EXPECT_EQ(nRequests, nCallbacked.load());

  seq->stop();
  seq->flush();
}


TEST(Demo, TNR_PQ) {
  bool debugOut = false;
  auto seq =
      sequential(
          makeProc<TNR>(),
          makeAdapt<TNRtoMDP>(),
          makeProc<MDP>(),
          addProcIf(debugOut, []{ return makeEavesdrop<PrintMDPOut>(); }));

  std::atomic_int nCallbacked(0);
  constexpr int nRequests = 10;
  seq->setCallback(
      [&nCallbacked](const ProcOutput<DemoMeta>& output) {
        auto buffer = output.output->get<MDP_WROT>();
        EXPECT_TRUE(buffer);
        MY_LOGD(" Request %" PRIrid ": content[0]:%u size:%u",
            output.requestId, buffer->content[0], buffer->size);
        nCallbacked.fetch_add(1);
      });

  seq->init(ProcInitParam<DemoMeta>());
  seq->start();
  auto pqParam = std::make_shared<PQParam>(2);

  for (int i = 0; i < nRequests; i++) {
    ProcInput<DemoMeta> request;
    request.requestId = i;
    request.input = std::make_shared<DemoMeta>();
    request.streamData = std::make_shared<DemoMeta>();

    auto inputBuffer = std::make_shared<DemoBuffer>();
    inputBuffer->content[0] = 10 * i;
    inputBuffer->size = 1920;

    // For TNR input
    auto tnrTarget = std::make_shared<DemoBuffer>();
    tnrTarget->size = 720;
    request.input->put<MAIN_IMG>(inputBuffer);
    request.input->put<TNR_MAIN_TARGET>(tnrTarget);

    // For TNRtoMDP
    auto wrotBuffer = std::make_shared<DemoBuffer>();
    wrotBuffer->size = 720;
    request.streamData->put<MDP_WROT_TARGET>(wrotBuffer);
    request.streamData->put<MDP_PQ>(pqParam);

    seq->enque(request);
  }

  seq->waitUntilDone();
  EXPECT_EQ(nRequests, nCallbacked.load());

  seq->stop();
  seq->flush();
}


// [Stream input]
//   MDP_WROT_TARGET : DemoBuffer
//   P1_ASYNC_YUV_SIGNAL
//   P1_ASYNC_YUV_PIPE
// [Stream output]
//   P1_TIMESTAMP
//   P1_YUV if P1_ASYNC_YUV_SIGNAL exists
// [Local input]
//   P1_YUV : DemoBuffer
// [Local output]
//   P1_YUV <- P1_YUV(input) : DemoBuffer
class P1Proc : public DemoProcBase<DemoMeta> {
  PROC_DECLARE_USING(DemoProcBase<DemoMeta>);

 public:
  static constexpr int LATENCY_MS = 10;

  P1Proc() : ParentProc("P1Proc") {}

 protected:
  bool onRun(const ProcInput<DemoMeta>& request) override {
    auto buffer = request.input->getNoNull<P1_YUV>();

    // Process
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    request.streamData->put<P1_TIMESTAMP>(
        std::make_shared<TimeStamp>(std::chrono::steady_clock::now()));

    // Low-latency demo
    // Option 1: use Signal to indicate data ready
    auto asyncYuvSignal = request.streamData->get<P1_ASYNC_YUV_SIGNAL>();
    if (asyncYuvSignal) {
      request.streamData->put<P1_YUV>(buffer);
      // notify the consumer of P1_ASYNC_YUV
      asyncYuvSignal->raise();
    }

    // Low-latency demo
    // Option 2: Use pipe to transfer data (suggested in this case)
    auto asyncYuvPipe = request.streamData->get<P1_ASYNC_YUV_PIPE>();
    if (asyncYuvPipe) {
      asyncYuvPipe->put(buffer);
    }

    // Many other process
    std::this_thread::sleep_for(std::chrono::milliseconds(10));

    // Normal path
    auto output = std::make_shared<DemoMeta>();
    output->put<P1_YUV>(buffer);
    notifyDone(request.requestId, std::move(output), RET_OK);

    return true;
  }
};


// [Local input]
//   MAIN_IMG : DemoBuffer
// [Local output]
//   FACE_REGIONS : DemoBuffer
class FDProc : public DemoProcBase<DemoMeta> {
  PROC_DECLARE_USING(DemoProcBase<DemoMeta>);

 public:
  static constexpr int LATENCY_MS = 3;

  FDProc() : ParentProc("FDProc") {}

 protected:
  bool onRun(const ProcInput<DemoMeta>& request) override {
    auto inBuffer = request.input->getNoNull<MAIN_IMG>();

    // Process
    (void)inBuffer;
    // The full declaration of LATENCY_MS is invisible here
    std::this_thread::sleep_for(std::chrono::milliseconds(3));

    auto output = std::make_shared<DemoMeta>();
    auto faces = std::make_shared<FaceRegions>();
    output->put<FACE_REGIONS>(faces);

    notifyDone(request.requestId, std::move(output), RET_OK);

    return true;
  }
};


// [Stream data input]
//   P1_ASYNC_YUV_SIGNAL
// [Local output]
//   MAIN_IMG
class AdaptFDWithSignal : public NSCam::Proc::QueuedAdapter<DemoMeta> {
  PROC_DECLARE_USING(NSCam::Proc::QueuedAdapter<DemoMeta>);

 public:
  AdaptFDWithSignal() : ParentProc("AdaptFD", 0) {}

 protected:
  NSCam::Proc::ResultT onAdapt(
      const ProcInput<DemoMeta>& input,
      const std::shared_ptr<DemoMeta>& output) override {
    auto p1YuvSignal = input.streamData->getNoNull<P1_ASYNC_YUV_SIGNAL>();
    p1YuvSignal->wait();
    output->put<MAIN_IMG>(input.streamData->consumeNoNull<P1_YUV>());
    return RET_OK;
  }
};

TEST(Demo, LowLatencyWithSignal) {
  static constexpr auto MAX_LATENCY =
      std::chrono::milliseconds(P1Proc::LATENCY_MS + 2);

  auto lowLatency = concurrent(
      makeProc<P1Proc>(),
      sequential(
          makeAdapt<AdaptFDWithSignal>(),
          makeProc<FDProc>()));

  std::atomic_int nCallbacked(0);
  constexpr int nRequests = 30;
  lowLatency->setCallback(
      [&nCallbacked](const ProcOutput<DemoMeta>& output) {
        auto timeStamp = output.streamData->get<P1_TIMESTAMP>();
        auto recvTime = std::chrono::steady_clock::now();
        auto latency = std::chrono::duration_cast<std::chrono::milliseconds>(
            recvTime - timeStamp->time);
        // std::cout << "Latency: " << latency.count() << " ms" << std::endl;
        EXPECT_LE(latency.count(), MAX_LATENCY.count());
        EXPECT_TRUE(output.output->get<P1_YUV>());
        EXPECT_TRUE(output.output->get<FACE_REGIONS>());

        nCallbacked.fetch_add(1);
      });

  lowLatency->init(ProcInitParam<DemoMeta>());
  lowLatency->start();

  for (int i = 0; i < nRequests; i++) {
    auto input = std::make_shared<DemoMeta>();
    auto p1YuvTarget = std::make_shared<DemoBuffer>();
    p1YuvTarget->size = 1024;
    input->put<P1_YUV>(p1YuvTarget);

    auto streamData = std::make_shared<DemoMeta>();
    auto p1AsyncYuvSignal = std::make_shared<Signal>();
    streamData->put<P1_ASYNC_YUV_SIGNAL>(p1AsyncYuvSignal);

    ProcInput<DemoMeta> request;
    request.requestId = i;
    request.input = std::move(input);
    request.streamData = std::move(streamData);
    lowLatency->enque(request);
  }

  lowLatency->waitUntilDone();
  EXPECT_EQ(nRequests, nCallbacked.load());

  lowLatency->stop();
  lowLatency->flush();
}


// [Stream data input]
//   P1_ASYNC_YUV_PIPE
// [Local output]
//   MAIN_IMG
class AdaptFDWithPipe : public NSCam::Proc::QueuedAdapter<DemoMeta> {
  PROC_DECLARE_USING(NSCam::Proc::QueuedAdapter<DemoMeta>);

 public:
  AdaptFDWithPipe() : ParentProc("AdaptFD", 0) {}

 protected:
  NSCam::Proc::ResultT onAdapt(
      const ProcInput<DemoMeta>& input,
      const std::shared_ptr<DemoMeta>& output) override {
    auto p1YuvPipe = input.streamData->getNoNull<P1_ASYNC_YUV_PIPE>();
    // Consume the pipe
    auto inBuffer = p1YuvPipe->consume();
    output->put<MAIN_IMG>(inBuffer);
    return RET_OK;
  }
};

TEST(Demo, LowLatencyWithPipe) {
  static constexpr auto MAX_LATENCY =
      std::chrono::milliseconds(P1Proc::LATENCY_MS + 2);

  auto lowLatency = concurrent(
      makeProc<P1Proc>(),
      sequential(
          makeAdapt<AdaptFDWithPipe>(),
          makeProc<FDProc>()));

  std::atomic_int nCallbacked(0);
  constexpr int nRequests = 30;
  lowLatency->setCallback(
      [&nCallbacked](const ProcOutput<DemoMeta>& output) {
        auto timeStamp = output.streamData->get<P1_TIMESTAMP>();
        auto recvTime = std::chrono::steady_clock::now();
        auto latency = std::chrono::duration_cast<std::chrono::milliseconds>(
            recvTime - timeStamp->time);
        // std::cout << "Latency: " << latency.count() << " ms" << std::endl;
        EXPECT_LE(latency.count(), MAX_LATENCY.count());
        EXPECT_TRUE(output.output->get<P1_YUV>());
        EXPECT_TRUE(output.output->get<FACE_REGIONS>());

        nCallbacked.fetch_add(1);
      });

  lowLatency->init(ProcInitParam<DemoMeta>());
  lowLatency->start();

  for (int i = 0; i < nRequests; i++) {
    auto input = std::make_shared<DemoMeta>();
    auto p1YuvTarget = std::make_shared<DemoBuffer>();
    p1YuvTarget->size = 1024;
    input->put<P1_YUV>(p1YuvTarget);

    auto streamData = std::make_shared<DemoMeta>();
    auto p1AsyncYuvPipe = std::make_shared<OneItemPipe<DemoBuffer>>();
    streamData->put<P1_ASYNC_YUV_PIPE>(p1AsyncYuvPipe);

    ProcInput<DemoMeta> request;
    request.requestId = i;
    request.input = std::move(input);
    request.streamData = std::move(streamData);
    lowLatency->enque(request);
  }

  lowLatency->waitUntilDone();
  EXPECT_EQ(nRequests, nCallbacked.load());

  lowLatency->stop();
  lowLatency->flush();
}


}  // namespace NSCam


int main(int argc, char *argv[]) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
