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
 * MediaTek Inc. (C) 2016. All rights reserved.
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

#ifndef UTILS_PROC_TEST_SIMU_PLUS_H_
#define UTILS_PROC_TEST_SIMU_PLUS_H_

#include <cstdint>
#include <cstdio>
#include <deque>
#include <memory>
#include <thread>
#include <random>
#include <utility>
#include <vector>

#include "mtkcam-interfaces/utils/proc/Proc.h"
#include "mtkcam-interfaces/utils/proc/SMeta.h"


// ----------------------------------------------------------------------
//  Common data structure(to be replaced with real) & global definitions
// ----------------------------------------------------------------------


#define SIMU_LOG(fmt, arg...) printf(fmt "\n", ##arg)


namespace NSCam {

struct PlusSize : public SMetaValue {  // Prototyping only. To be replaced
  size_t width;
  size_t height;

  PlusSize() : width(0), height(0) {}
  PlusSize(int w, int h) : width(w), height(h) {}
  PlusSize(const PlusSize &other) :
      width(other.width), height(other.height) {}

  PlusSize& operator=(const PlusSize &other) {
    width = other.width;
    height = other.height;
    return *this;
  }
};

enum class PlusIFormat {  // Prototyping only. To be replaced
  RAW,
  YUV
};


// Prototyping only. To be replaced
class PlusImageBuffer : public SMetaValue {
 public:
  PlusImageBuffer(PlusIFormat format,
                  const PlusSize& size,
                  size_t planeCount,
                  size_t stride[]) :
      mFormat(format),
      mSize(size),
      mNumPlanes(planeCount),
      mStrides(stride, stride + planeCount) {
  }

  const PlusSize& getImgSize() const {
    return mSize;
  }

  size_t getPlaneCount() const {
    return mNumPlanes;
  }

  size_t getBufStridesInBytes(size_t index) const {
    return mStrides[index];
  }

  PlusIFormat getImgFormat() const {
    return mFormat;
  }

  // To verify DPTZ flow
  std::vector<Proc::InstanceId> touchList;

 private:
  PlusIFormat mFormat;
  PlusSize mSize;
  size_t mNumPlanes;
  std::vector<size_t> mStrides;
};


// Add "touch" tag to the image
// For flow verification
inline void touch(
    PlusImageBuffer& src, PlusImageBuffer& dest, Proc::InstanceId instId) {
  if (&src != &dest)
    dest.touchList = src.touchList;
  dest.touchList.push_back(instId);
}


// Simulate ZSL buffer queue
class PlusZslQueue {
 public:
  PlusZslQueue() : mNumStored(0) {}

  void add(const std::shared_ptr<PlusImageBuffer>& buffer) {
    if (buffer)
      mNumStored.fetch_add(1, std::memory_order_acq_rel);
  }

  int getNumStored() const {
    return mNumStored.load(std::memory_order_acquire);
  }

 private:
  std::atomic_int mNumStored;
};

struct P1Config : public SMetaValue {
  // To be filled
};

struct P1RawSet : public SMetaValue {
  static constexpr size_t size = 1;
  std::shared_ptr<PlusImageBuffer> image[size];
};

struct P1YuvSet : public SMetaValue {
  static constexpr size_t size = 5;
  std::shared_ptr<PlusImageBuffer> image[size];
};

struct MotionEst : public SMetaValue {
  // To be filled
};

struct WarpMap : public SMetaValue {
  // To be filled
};

struct Transform : public SMetaValue {
  // To be filled
};

struct SsvpWpeCtrl : public SMetaValue {
  struct TransDesc : public Transform {
    int offset;
  };

  std::vector<std::shared_ptr<TransDesc>> transformSet;
};

std::shared_ptr<PlusImageBuffer> acquireInternalBuffer(
    PlusIFormat format,
    const PlusSize &size,
    int numPlanes,
    size_t stride[]);

std::shared_ptr<PlusImageBuffer> acquireInternalBuffer(
    const PlusImageBuffer& bufferParam);


// ----------------------------------------------------------------------
//  Metadata container: PlusMeta
// ----------------------------------------------------------------------

enum PlusMetaKey {
  MAIN_IMG,
  // If can not in-place process, we have to assign output buffer
  MAIN_OUT_TARGET,
  SECOND_IMG,
  SECOND_OUT_TARGET,
  MAIN_TRANSFORM,
  SECOND_TRANSFORM,
  WARP_MAP,

  P1_CONFIG,
  P1_YUV,
  P1_RAW,
  P1_MEO,

  MCNR_RZ,
  MCNR_ME,

  SSVP_WPE_CTRL,

  // Feature keys begin here

  DPTZ_ANALYSIS_OUT,
  DPTZ_PREVIEW_OUT,
  DPTZ_BROADCAST_OUT,
  DPTZ_BROADCAST_TRANSFORM,
  DPTZ_AUXILIARY_OUT,
  DPTZ_AUXILIARY_CONTROL,
};

// Common structures/keys can be put in public here
ASSOCIATE_SMETA_TYPE(MAIN_IMG, PlusImageBuffer);
ASSOCIATE_SMETA_TYPE(MAIN_OUT_TARGET, PlusImageBuffer);
ASSOCIATE_SMETA_TYPE(SECOND_IMG, PlusImageBuffer);
ASSOCIATE_SMETA_TYPE(SECOND_OUT_TARGET, PlusImageBuffer);
ASSOCIATE_SMETA_TYPE(MAIN_TRANSFORM, Transform);
ASSOCIATE_SMETA_TYPE(SECOND_TRANSFORM, Transform);
ASSOCIATE_SMETA_TYPE(P1_CONFIG, P1Config);
ASSOCIATE_SMETA_TYPE(P1_YUV, P1YuvSet);
ASSOCIATE_SMETA_TYPE(P1_RAW, P1RawSet);
ASSOCIATE_SMETA_TYPE(P1_MEO, MotionEst);
ASSOCIATE_SMETA_TYPE(MCNR_RZ, PlusImageBuffer);
ASSOCIATE_SMETA_TYPE(MCNR_ME, MotionEst);
ASSOCIATE_SMETA_TYPE(WARP_MAP, WarpMap);
ASSOCIATE_SMETA_TYPE(SSVP_WPE_CTRL, SsvpWpeCtrl);

// Feature-specific keys/structures are defined in local header
// E.g. DPTZ


// Alias name for brief code
using PlusMeta = SMeta<PlusMetaKey>;


// To simulate asynchronous processing
class Sleep : public Proc::ThreadedProc<int> {
  PROC_DECLARE_USING(Proc::ThreadedProc<int>);

 public:
  Sleep(int fromMs, int upToMs) :
      ParentProc("Sleep", 0), rd(), gen(rd()), dis(fromMs, upToMs) {}

 protected:
  void onSubInit(const Proc::ProcInitParam<int>&) override {}

  bool onRun(const Proc::ProcInput<int>& request) override {
    int ms = dis(gen);
    if (ms > 0)
      std::this_thread::sleep_for(std::chrono::milliseconds(ms));
    auto output = std::make_shared<int>(ms);
    this->notifyDone(request.requestId, std::move(output), 0);
    return true;
  }

 private:
  std::random_device rd;
  std::mt19937 gen;
  std::uniform_int_distribution<int> dis;
};


/**
 * Input:
 *  P1_YUV(P1YuvSet, [0..4])
 *  P1_RAW(P1RawSet)
 * Output:
 *  P1_YUV(P1YuvSet, [0..4])
 *  P1_RAW
 *  P1_MEO
 */
class P1Proc final : public Proc::ProcBase<PlusMeta> {
  PROC_DECLARE_USING(Proc::ProcBase<PlusMeta>);

 public:
  explicit P1Proc(Proc::InstanceId instanceId) :
      ParentProc("P1", instanceId), mHal3Plus(2, 3) {}

 protected:
  void onInit(const Proc::ProcInitParam<PlusMeta> &param) override {
    auto p1Config = param.meta->getNoNull<P1_CONFIG>();
    (void)p1Config;
    mHal3Plus.init(Proc::ProcInitParam<int>());
    mHal3Plus.setCallback(&P1Proc::onHal3PlusCallback, this);
  }

  void onStart() override {
    mHal3Plus.start();
  }

  void onEnque(const Proc::ProcInput<PlusMeta>& request) override;

  void onStop() override {
    mHal3Plus.stop();
  }

  void onFlush() override {
    mHal3Plus.flush();
  }

 private:
  std::mutex mMutex;
  std::deque<Proc::RequestId> mActive;
  Sleep mHal3Plus;

  void onHal3PlusCallback(const Proc::ProcOutput<int> &);
};


// Not real Proc, but design for simulation
class SimulationProc : public Proc::ThreadedProc<PlusMeta> {
  PROC_DECLARE_USING(Proc::ThreadedProc<PlusMeta>);

 protected:
  explicit SimulationProc(const char* name, Proc::InstanceId instanceId)
      : ParentProc(name, instanceId) {}
  void onSubInit(const Proc::ProcInitParam<PlusMeta>&) override {}
  void onSubStop() override {}
  void onSubFlush() override {}
};


/**
 * Do MCNR on the image buffer.
 *
 * Input:
 *  MAIN_IMG: input to be performed MCNR
 *    PlusImageBuffer(YUV8)
 *  MAIN_OUT_TARGET: output target buffer
 *    PlusImageBuffer(YUV8)
 *  MCNR_RZ: (optional)Downsized image. Should be 1/4 size of MAIN_IMG
 *    PlusImageBuffer(YUV8)
 *  MCNR_ME: (optional)ME output from P1
 * Output:
 *  MAIN_IMG <- MAIN_OUT_TARGET: output buffer
 */
class MCNRProc : public SimulationProc {
  PROC_DECLARE_USING(SimulationProc);

 public:
  explicit MCNRProc(Proc::InstanceId instanceId) :
      ParentProc("MCNR", instanceId) {}

 protected:
  bool onRun(const Proc::ProcInput<PlusMeta>& request) override;
};


/**
 * Input:
 *  MAIN_IMG
 *  MAIN_OUT_TARGET
 *  SECOND_OUT_TARGET(optional)
 *  MAIN_TRANSFORM(optional)
 *  SECOND_TRANSFORM(optional; Some platform may not support)
 * Output:
 *  MAIN_IMG <- MAIN_OUT_TARGET
 *  SECOND_IMG <- SECOND_OUT_TARGET
 */
class WarpPQ : public SimulationProc {
  PROC_DECLARE_USING(SimulationProc);

 public:
  explicit WarpPQ(Proc::InstanceId instanceId) :
      ParentProc("WarpPQ", instanceId) {}

  static bool isSecondSupportTransform() {
    return false;
  }

 protected:
  bool onRun(const Proc::ProcInput<PlusMeta>& request) override;
};


/**
 * Input:
 *  MAIN_IMG
 *  MAIN_OUT_TARGET
 *  SSVP_WPE_CTRL
 * Output:
 *  MAIN_IMG <- MAIN_OUT_TARGET
 */
class SsvpWpe : public SimulationProc {
  PROC_DECLARE_USING(SimulationProc);

 public:
  explicit SsvpWpe(Proc::InstanceId instanceId) :
      ParentProc("SSVP-WPE", instanceId) {}

 protected:
  bool onRun(const Proc::ProcInput<PlusMeta>& request) override;
};

}  // namespace NSCam

#endif  // UTILS_PROC_TEST_SIMU_PLUS_H_
