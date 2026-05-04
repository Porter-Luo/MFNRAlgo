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

#include <cstddef>
#include <cstdio>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "mtkcam-interfaces/utils/proc/Proc.h"
#include "mtkcam-interfaces/utils/proc/Gate.h"
#include "mtkcam-interfaces/utils/proc/SMeta.h"
#include "simu/Plus.h"


using NSCam::Proc::RequestId;
using NSCam::Proc::InstanceId;
using NSCam::Proc::ProcInitParam;
using NSCam::Proc::ProcIODebug;
using NSCam::Proc::ProcInput;
using NSCam::Proc::ProcOutput;
using NSCam::Proc::IProc;
using NSCam::Proc::ProcBase;
using NSCam::Proc::Adapter;
using NSCam::Proc::LightEavesdropper;
using NSCam::Proc::makeProc;
using NSCam::Proc::makeAdapt;
using NSCam::Proc::makeEavesdrop;
using NSCam::Proc::addProcIf;
using NSCam::Proc::gated;
using NSCam::Proc::sequential;
using NSCam::Proc::inOrderConcurrent;


namespace NSCam {
namespace DPTZ {

struct DptzAuxiliaryControl : public SMetaValue {
  // ROI, warp, crop, etc
};

}  // namespace DPTZ

// Declare association in private header
// Must be in NSCam namespace. Sub-namesapce is not allowed either
ASSOCIATE_SMETA_TYPE(DPTZ_ANALYSIS_OUT, PlusImageBuffer);
ASSOCIATE_SMETA_TYPE(DPTZ_PREVIEW_OUT, PlusImageBuffer);
ASSOCIATE_SMETA_TYPE(DPTZ_BROADCAST_OUT, PlusImageBuffer);
ASSOCIATE_SMETA_TYPE(DPTZ_BROADCAST_TRANSFORM, Transform);
ASSOCIATE_SMETA_TYPE(DPTZ_AUXILIARY_OUT, PlusImageBuffer);
ASSOCIATE_SMETA_TYPE(DPTZ_AUXILIARY_CONTROL, DPTZ::DptzAuxiliaryControl);


namespace DPTZ {

class DptzIODebug : public Proc::ProcIODebug<PlusMeta> {
 protected:
  void onLogEntered(
      const char* procName, Proc::InstanceId instanceId,
      const Proc::ProcInput<PlusMeta>& request) override {
    if (instanceId != 0) {
      SIMU_LOG("[%u] entered %s:0x%x",
          request.requestId, procName, instanceId);
    }
  }

  void onLogExited(
      const char* procName, Proc::InstanceId instanceId,
      const Proc::ProcOutput<PlusMeta>& output) override {
    if (instanceId != 0) {
      SIMU_LOG("[%u] exited %s:0x%x",
          output.requestId, procName, instanceId);
    }
  }
};


// Useful for request traces or access instance-specific stream data
enum FlowInstanceId {
  INST_P1 = 0x1,
  INST_MCNR,
  INST_MCNR_2,
  INST_MCNR_3,
  INST_WARP_PQ,
  INST_WARP_PQ_2,
  INST_SSVP_WPE,
  INST_DPTZ_MCNR_GATE_ANALYSIS,
  INST_DPTZ_MCNR_GATE_BROADCAST,
  INST_DPTZ_MCNR_GATE_AUXILIARY,
  INST_DPTZ_LIB_ANALYSIS,
  INST_DPTZ_LIB_BROADCAST,
  INST_DPTZ_LIB_AUXILIARY,
  INST_DPTZ_STORE_ZSL,
};


/**
 * Input:
 *  P1_YUV
 * Output:
 *  MAIN_IMG <- P1_YUV(image[4])
 *  MAIN_OUT_TARGET(allocated)
 */
class PreMCNR_Analysis : public Adapter<PlusMeta> {
  PROC_DECLARE_USING(Adapter<PlusMeta>);
 protected:
  Proc::ResultT onAdapt(const ProcInput<MetaT>& input,
      const std::shared_ptr<MetaT>& output) override {
    auto p1Yuv = input.input->getNoNull<P1_YUV>();  // P1YuvSet
    output->put<MAIN_IMG>(p1Yuv->image[4]);
    auto tempBuffer = acquireInternalBuffer(*(p1Yuv->image[4]));
    output->put<MAIN_OUT_TARGET>(tempBuffer);
    return Proc::RET_OK;
  }
};


/**
 * Adapts MTK DPTZ flow to customer's DPTZ lib.
 *
 * StreamData input:
 *  DPTZ_ANALYSIS_OUT: (consume)DPTZ output buffer, to be returned to App
 *    PlusImageBuffer(YUV8)
 * Input:
 *  MAIN_IMG: for post-processing & warp-map calculation
 *    PlusImageBuffer(YUV8)
 * Output:
 *  MAIN_IMG
 *  MAIN_OUT_TARGET <- DPTZ_ANALYSIS_OUT: final PQ output
 *  WARP_MAP
 */
class DptzLib_Analysis : public SimulationProc {
  PROC_DECLARE_USING(SimulationProc);

 public:
  explicit DptzLib_Analysis(InstanceId instanceId = INST_DPTZ_LIB_ANALYSIS) :
      ParentProc("DPTZ_Analysis", instanceId) {}

 protected:
  bool onRun(const ProcInput<PlusMeta>& request) override {
    auto inBuffer = request.input->getNoNull<MAIN_IMG>();

    // Call DPTZ user library
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    touch(*inBuffer, *inBuffer, getInstanceId());

    auto output = std::make_shared<PlusMeta>();
    output->put<MAIN_IMG>(inBuffer);
    // DptzLib_Analysis is designed only for DPTZ
    output->put<MAIN_OUT_TARGET>(
        request.streamData->consumeNoNull<DPTZ_ANALYSIS_OUT>());
    output->put<WARP_MAP>(std::make_shared<WarpMap>());
    notifyDone(request.requestId, std::move(output), Proc::RET_OK);

    return true;
  }
};


/**
 * Input:
 *  MAIN_IMG
 * Output:
 *  DPTZ_ANALYSIS_OUT <- MAIN_IMG
 */
class PostPQ_Analysis : public Adapter<PlusMeta> {
  PROC_DECLARE_USING(Adapter<PlusMeta>);
 protected:
  Proc::ResultT onAdapt(const ProcInput<MetaT>& input,
      const std::shared_ptr<MetaT>& output) override {
    output->put<DPTZ_ANALYSIS_OUT>(input.input->getNoNull<MAIN_IMG>());
    return Proc::RET_OK;
  }
};


/**
 * Stream input:
 *  DPTZ_PREVIEW_OUT
 *    returns RET_FAIL to break flow if absent
 * Input:
 *  P1_YUV
 * Output:
 *  MAIN_IMG <- P1_YUV(image[3])
 *  MCNR_RZ <- P1_YUV(image[4])
 *  MCNR_ME <- P1_MEO
 *  MAIN_OUT_TARGET(allocated)
 */
class PreMCNR_Broadcast : public Adapter<PlusMeta> {
  PROC_DECLARE_USING(Adapter<PlusMeta>);
 protected:
  Proc::ResultT onAdapt(const ProcInput<MetaT>& input,
      const std::shared_ptr<MetaT>& output) override {
    auto previewOut = input.streamData->get<DPTZ_PREVIEW_OUT>();
    if (!previewOut)  // Does not need broadcast stream
      return Proc::RET_NORMAL_BREAK;

    auto p1Yuv = input.input->getNoNull<P1_YUV>();  // P1YuvSet
    output->put<MAIN_IMG>(p1Yuv->image[3]);
    output->put<MCNR_RZ>(p1Yuv->image[4]);
    output->put<MCNR_ME>(input.input->getNoNull<P1_MEO>());
    auto tempBuffer = acquireInternalBuffer(*(p1Yuv->image[3]));
    output->put<MAIN_OUT_TARGET>(tempBuffer);

    return Proc::RET_OK;
  }
};


/**
 * StreamData input:
 *  DPTZ_BROADCAST_OUT(optional, consume)
 *  DPTZ_PREVIEW_OUT(consume)
 * Input:
 *  MAIN_IMG
 * Output:
 *  MAIN_IMG : with process
 *  MAIN_OUT_TARGET <- DPTZ_BROADCAST_OUT or DPTZ_PREVIEW_OUT
 *  MAIN_TRANSFORM
 *  SECOND_OUT_TARGET <- DPTZ_PREVIEW_OUT(optional)
 *  WARP_MAP
 */
class DptzLib_Broadcast : public SimulationProc {
  PROC_DECLARE_USING(SimulationProc);

 public:
  explicit DptzLib_Broadcast(InstanceId instanceId = INST_DPTZ_LIB_BROADCAST) :
      ParentProc("DPTZ_Broadcast", instanceId) {}

 protected:
  bool onRun(const ProcInput<PlusMeta>& request) override {
    auto inBuffer = request.input->getNoNull<MAIN_IMG>();

    // Call DPTZ user library
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    touch(*inBuffer, *inBuffer, getInstanceId());

    auto output = std::make_shared<PlusMeta>();
    output->put<MAIN_IMG>(inBuffer);

    transfer(*output, *(request.streamData),
        [](PlusMeta::Locked& dest, PlusMeta::Locked& src) {
          auto broadcastOut = src.consume<DPTZ_BROADCAST_OUT>();
          if (broadcastOut) {
            // We assume MAIN always has more capability
            // Rotation may be absent on SECOND on some platform
            dest.put<MAIN_OUT_TARGET>(broadcastOut);
            dest.put<MAIN_TRANSFORM>(
                src.consumeNoNull<DPTZ_BROADCAST_TRANSFORM>());
            dest.put<SECOND_OUT_TARGET>(
                src.consumeNoNull<DPTZ_PREVIEW_OUT>());
          } else {  // preview only
            dest.put<MAIN_OUT_TARGET>(
                src.consumeNoNull<DPTZ_PREVIEW_OUT>());
          }
        });

    output->put<WARP_MAP>(std::make_shared<WarpMap>());
    notifyDone(request.requestId, std::move(output), Proc::RET_OK);

    return true;
  }
};


/**
 * Input:
 *  MAIN_IMG
 *  SECOND_IMG(optional)
 * Output:
 *  DPTZ_BROADCAST_OUT <-
 *      MAIN_IMG if SECOND_IMG present
 *  DPTZ_PREVIEW_OUT <-
 *      SECOND_IMG or
 *      MAIN_IMG if SECOND_IMG absent
 */
class PostPQ_Broadcast : public Adapter<PlusMeta> {
  PROC_DECLARE_USING(Adapter<PlusMeta>);
 protected:
  Proc::ResultT onAdapt(const ProcInput<MetaT>& input,
      const std::shared_ptr<MetaT>& output) override {
    // We may do early-callback here to enhance UE
    auto secondOut = input.input->get<SECOND_IMG>();
    if (secondOut) {
      output->put<DPTZ_BROADCAST_OUT>(input.input->get<MAIN_IMG>());
      output->put<DPTZ_PREVIEW_OUT>(secondOut);
    } else {
      output->put<DPTZ_PREVIEW_OUT>(input.input->get<MAIN_IMG>());
    }
    return Proc::RET_OK;
  }
};


/**
 * Input:
 *  P1_YUV(image[0])
 *  P1_YUV(image[1])
 * Output:
 *  MAIN_IMG <- P1_YUV(image[0])
 *  MCNR_RZ <- P1_YUV(image[1])
 *  MAIN_OUT_TARGET(allocated)
 */
class PreMCNR_Auxiliary : public Adapter<PlusMeta> {
  PROC_DECLARE_USING(Adapter<PlusMeta>);
 protected:
  Proc::ResultT onAdapt(const ProcInput<MetaT>& input,
      const std::shared_ptr<MetaT>& output) override {
    auto p1Yuv = input.input->getNoNull<P1_YUV>();  // P1YuvSet
    if (!p1Yuv->image[0])
      return Proc::RET_NORMAL_BREAK;
    output->put<MAIN_IMG>(p1Yuv->image[0]);
    output->put<MCNR_RZ>(p1Yuv->image[1]);
    auto tempBuffer = acquireInternalBuffer(*(p1Yuv->image[0]));
    output->put<MAIN_OUT_TARGET>(tempBuffer);
    return Proc::RET_OK;
  }
};


/**
 * StreamData input:
 *  DPTZ_AUXILIARY_OUT(consume)
 *  DPTZ_AUXILIARY_CONTROL(consume)
 * Input:
 *  MAIN_IMG
 * Output:
 *  MAIN_IMG
 *  MAIN_OUT_TARGET <- DPTZ_AUXILIARY_OUT
 *  SSVP_WPE_CTRL <- DPTZ_AUXILIARY_CONTROL
 */
class DptzLib_Auxiliary : public SimulationProc {
  PROC_DECLARE_USING(SimulationProc);

 public:
  explicit DptzLib_Auxiliary(InstanceId instanceId = INST_DPTZ_LIB_AUXILIARY) :
      ParentProc("DPTZ_Auxiliary", instanceId) {}

 protected:
  bool onRun(const ProcInput<PlusMeta>& request) override {
    auto inBuffer = request.input->getNoNull<MAIN_IMG>();

    // Call DPTZ user library
    std::this_thread::sleep_for(std::chrono::milliseconds(3));
    touch(*inBuffer, *inBuffer, getInstanceId());

    auto output = std::make_shared<PlusMeta>();
    output->put<MAIN_IMG>(inBuffer);
    auto auxiliaryOut =
        request.streamData->consumeNoNull<DPTZ_AUXILIARY_OUT>();
    request.streamData->consumeNoNull<DPTZ_AUXILIARY_CONTROL>();

    output->put<MAIN_OUT_TARGET>(auxiliaryOut);
    auto ssvpCtrl = std::make_shared<SsvpWpeCtrl>();
    // Translate from DPTZ_AUXILIARY_CONTROL
    output->put<SSVP_WPE_CTRL>(ssvpCtrl);

    notifyDone(request.requestId, std::move(output), Proc::RET_OK);

    return true;
  }
};


/**
 * Input:
 *  MAIN_IMG
 * Output:
 *  DPTZ_AUXILIARY_OUT <- MAIN_IMG
 */
class PostWpe_Auxiliary : public Adapter<PlusMeta> {
  PROC_DECLARE_USING(Adapter<PlusMeta>);
 protected:
  Proc::ResultT onAdapt(const ProcInput<MetaT>& input,
      const std::shared_ptr<MetaT>& output) override {
    output->put<DPTZ_AUXILIARY_OUT>(input.input->get<MAIN_IMG>());
    return Proc::RET_OK;
  }
};


/**
 * StreamData input:
 *  DPTZ_ANALYSIS_OUT
 * Input:
 *  P1_RAW
 * Output:
 *  Nothing
 */
class DptzStoreZsl : public SimulationProc {
  PROC_DECLARE_USING(SimulationProc);

 public:
  DptzStoreZsl(
          const std::shared_ptr<PlusZslQueue>& zslQueue,
          InstanceId instanceId = INST_DPTZ_STORE_ZSL) :
      ParentProc("DPTZ_ZSL", instanceId),
      mZslQueue(zslQueue) {}

 protected:
  bool onRun(const ProcInput<PlusMeta>& request) override {
    // Call DPTZ user library
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    auto p1Raw = request.input->get<P1_RAW>();
    if (p1Raw) {
      mZslQueue->add(p1Raw->image[0]);
    }

    auto output = std::make_shared<PlusMeta>();
    notifyDone(request.requestId, std::move(output), Proc::RET_OK);

    return true;
  }

 private:
  std::shared_ptr<PlusZslQueue> mZslQueue;
};


class DptzSimulator {
 public:
  DptzSimulator() : mNumActive(0) {
    // Assume there is a global ZSL queue
    mZslQueue = std::make_shared<PlusZslQueue>();
  }

  void go();

 private:
  // How many request to simulate
  static constexpr int NUM_OF_REQUESTS = 1000;

  // At most 16 requests at the same time
  // Larger to stress test
  static constexpr int NUM_OF_ACTIVE_LIMIT = 16;

  static constexpr bool ENABLE_PROC_DEBUG = false;

  std::mutex mSync;
  std::condition_variable mRequestDone;
  int mNumActive;
  Proc::RequestIdGen mReqIdGen;
  std::shared_ptr<PlusZslQueue> mZslQueue;

  std::unique_ptr<IProc<PlusMeta>> createStreamingFlow();
  void simulateInputRequests(std::unique_ptr<IProc<PlusMeta>> &dptzFlow);

  static const char* nameOf(Proc::InstanceId instId) {
    switch (instId) {
      case INST_P1: return "P1";
      case INST_MCNR: return "MCNR1";
      case INST_MCNR_2: return "MCNR2";
      case INST_MCNR_3: return "MCNR3";
      case INST_WARP_PQ: return "WarpPQ1";
      case INST_WARP_PQ_2: return "WarpPQ2";
      case INST_SSVP_WPE: return "SSVP-WPE";
      case INST_DPTZ_LIB_ANALYSIS: return "DPTZ-Anl";
      case INST_DPTZ_LIB_BROADCAST: return "DPTZ-PrvBrd";
      case INST_DPTZ_LIB_AUXILIARY: return "DPTZ-Axl";
      default:
        break;
    }
    return "unknown";
  }

  void printLog(
      RequestId requestId,
      const char* bufferName,
      const std::shared_ptr<PlusImageBuffer>& buffer) {
    if (buffer) {
      PlusSize size = buffer->getImgSize();
      std::string touchList;
      if (!buffer->touchList.empty()) {
        touchList += "  Touch:";
        for (auto& instId : buffer->touchList) {
          touchList += " ";
          touchList += nameOf(instId);
        }
      }

      SIMU_LOG("[%u] %s (w%zu, h%zu)%s",
          requestId, bufferName, size.width, size.height, touchList.c_str());
    }
  }

  void onRequestDone(const ProcOutput<PlusMeta>& output) {
    std::lock_guard<std::mutex> lock(mSync);

    printLog(output.requestId, "Analysis",
        output.output->get<DPTZ_ANALYSIS_OUT>());
    printLog(output.requestId, "Preview",
        output.output->get<DPTZ_PREVIEW_OUT>());
    printLog(output.requestId, "Broadcast",
        output.output->get<DPTZ_BROADCAST_OUT>());
    printLog(output.requestId, "Auxiliary",
        output.output->get<DPTZ_AUXILIARY_OUT>());

    mNumActive--;
    mRequestDone.notify_one();
  }
};


std::unique_ptr<IProc<PlusMeta>> DptzSimulator::createStreamingFlow() {
  bool supportAuxiliary = true;
  // Only one MCNR can be executed. We must prioritize them
  auto mcnrSchd = std::make_shared<Proc::DefaultArbitrator>(1);

  auto makeAuxiliaryStream =
    [&mcnrSchd] {
      return sequential(  // Auxiliary stream
          makeAdapt<PreMCNR_Auxiliary>(),
          gated(
              INST_DPTZ_MCNR_GATE_AUXILIARY, mcnrSchd,
              makeProc<MCNRProc>(INST_MCNR_3)),
          makeProc<DptzLib_Auxiliary>(),
          makeProc<SsvpWpe>(INST_SSVP_WPE),
          makeAdapt<PostWpe_Auxiliary>());
    };

  auto dptzFlow =
      sequential(
          makeProc<P1Proc>(INST_P1),
          inOrderConcurrent(
              sequential(  // Analysis stream
                  makeAdapt<PreMCNR_Analysis>(),
                  gated(
                      INST_DPTZ_MCNR_GATE_ANALYSIS, mcnrSchd,
                      makeProc<MCNRProc>(INST_MCNR)),
                  makeProc<DptzLib_Analysis>(),
                  makeProc<WarpPQ>(INST_WARP_PQ),
                  makeAdapt<PostPQ_Analysis>()),
              sequential(  // Broadcast/preview stream
                  makeAdapt<PreMCNR_Broadcast>(),
                  gated(
                      INST_DPTZ_MCNR_GATE_BROADCAST, mcnrSchd,
                      makeProc<MCNRProc>(INST_MCNR_2)),
                  makeProc<DptzLib_Broadcast>(),
                  makeProc<WarpPQ>(INST_WARP_PQ_2),
                  makeAdapt<PostPQ_Broadcast>()),
              addProcIf(supportAuxiliary,  // conditional create
                  makeAuxiliaryStream),
              makeProc<DptzStoreZsl>(mZslQueue)));

  return std::move(dptzFlow);
}


void DptzSimulator::simulateInputRequests(
    std::unique_ptr<IProc<PlusMeta>> &dptzFlow) {
  // Initialize request debug parameter
  auto procDebug = std::make_shared<DptzIODebug>();
  if (ENABLE_PROC_DEBUG)
    procDebug->setProcFlags(Proc::Debug::LOG_TRACE);

  for (int i = 0; i < NUM_OF_REQUESTS; i++) {
    std::unique_lock<std::mutex> lock(mSync);

    // At most NUM_OF_ACTIVE_LIMIT requests
    while (mNumActive >= NUM_OF_ACTIVE_LIMIT)
      mRequestDone.wait(lock);
    mNumActive++;

    // Every request must have an unique ID
    ProcInput<PlusMeta> request(mReqIdGen.next());
    request.streamData = std::make_shared<PlusMeta>();

    // Analysis stream
    size_t strides[] = {0, 0};
    // Output buffers should be from App, but we simulate here
    auto analysisOut = acquireInternalBuffer(
        PlusIFormat::YUV, PlusSize(1024, 768), 2, strides);
    request.streamData->put<DPTZ_ANALYSIS_OUT>(analysisOut);

    if (i >= 1) {  // Start preview since frame 1
      // App gives preview buffer
      auto previewOut = acquireInternalBuffer(
          PlusIFormat::YUV, PlusSize(1280, 720), 2, strides);
      request.streamData->put<DPTZ_PREVIEW_OUT>(previewOut);
      // Broadcast during 10~90
      if ((i / 10) % 10 >= 1) {
        // App gives broadcast buffer & transform request
        auto broadcastOut = acquireInternalBuffer(
            PlusIFormat::YUV, PlusSize(1280, 720), 2, strides);
        request.streamData->put<DPTZ_BROADCAST_OUT>(broadcastOut);
        // Convert to internal transform request
        request.streamData->put<DPTZ_BROADCAST_TRANSFORM>(
            std::make_shared<Transform>());
      }
      // Auxiliary
      if (previewOut && (i & 2)) {  // 15 FPS
        // App gives auxiliary buffer & strategy(ROI)
        auto auxiliaryOut = acquireInternalBuffer(
            PlusIFormat::YUV, PlusSize(2048, 1536), 2, strides);
        request.streamData->put<DPTZ_AUXILIARY_OUT>(auxiliaryOut);
        request.streamData->put<DPTZ_AUXILIARY_CONTROL>(  // ROIs
            std::make_shared<DptzAuxiliaryControl>());
      }
    }

    // OK, prepare P1 output strategy/buffers

    auto p1YuvO = std::make_shared<P1YuvSet>();
    // Analysis
    p1YuvO->image[4] = acquireInternalBuffer(
        PlusIFormat::YUV, PlusSize(1024, 768), 2, strides);

    // Preview & broadcast
    if (request.streamData->get<DPTZ_PREVIEW_OUT>()) {
      // P1 output
      p1YuvO->image[2] = acquireInternalBuffer(
          PlusIFormat::YUV, PlusSize(1856, 1392), 2, strides);
      p1YuvO->image[3] = acquireInternalBuffer(
          PlusIFormat::YUV, PlusSize(928, 696), 2, strides);
    }

    // Auxiliary
    if (request.streamData->get<DPTZ_AUXILIARY_OUT>()) {
      // P1 output
      p1YuvO->image[0] = acquireInternalBuffer(
          PlusIFormat::YUV, PlusSize(4208, 3120), 2, strides);
      p1YuvO->image[1] = acquireInternalBuffer(
          PlusIFormat::YUV, PlusSize(2104, 1560), 2, strides);
    }

    // ZSL
    auto p1Raw = std::make_shared<P1RawSet>();
    p1Raw->image[0] = acquireInternalBuffer(
        PlusIFormat::RAW, PlusSize(4000, 3000), 1, strides);

    request.input = std::make_shared<PlusMeta>();
    request.input->put<P1_RAW>(p1Raw);
    request.input->put<P1_YUV>(p1YuvO);

    request.debug = procDebug;

    SIMU_LOG("Enque: %u", request.requestId);
    dptzFlow->enque(request);
  }
}


void DptzSimulator::go() {
  auto dptzFlow = createStreamingFlow();
  dptzFlow->setCallback(&DptzSimulator::onRequestDone, this);

  // To support capture, we can create another flow
  // auto captureFlow = makeProc<Capture>(zslQueue);
  // We only simulate streaming here

  ProcInitParam<PlusMeta> initParam(std::make_shared<PlusMeta>());
  initParam.meta->put<P1_CONFIG>(std::make_shared<P1Config>());
  dptzFlow->init(initParam);

  dptzFlow->start();

  simulateInputRequests(dptzFlow);

  dptzFlow->waitUntilDone();
  dptzFlow->stop();
  dptzFlow->flush();

  SIMU_LOG("Added to ZSL queue: %d", mZslQueue->getNumStored());
}

}  // namespace DPTZ
}  // namespace NSCam


int main(int, char *[]) {
  NSCam::DPTZ::DptzSimulator dptz;
  dptz.go();
  return 0;
}

