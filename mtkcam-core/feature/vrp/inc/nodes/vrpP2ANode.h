/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2020. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */
#ifndef FEATURE_VRP_INC_NODES_VRPP2ANODE_H_
#define FEATURE_VRP_INC_NODES_VRPP2ANODE_H_

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <queue>
#include <thread>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

// VRP
#include "VideoReprocPipeBase.h"
#include "../utils/VrpTimer.h"
#include "../utils/VrpDrawUtil.h"
#include "../utils/RecorderUtil.h"
#include "features/yuvmcnr/v1/common.h"
#include "mtkcam-core/feature/vrp/VideoReprocPipe.h"
#include "mtkcam-core/feature/vrp/features/yuvmcnr/v1/FeatureYuvMcnr.h"
#include "mtkcam-core/feature/hdr10/HDR10P.h"
#include "mtkcam-core/feature/pputil/TimerUtil.h"
#include "mtkcam-interfaces/utils/c2ps/IC2PSPerfCtrl.h"

// reused from featurePipe
#include "SyncUtil.h"                               // WaitNotifyCB
#include "PQDIPTccso.h"
#include "mtkcam-core/feature/pputil/PPIO_type.h"   // PPUtil, SENSOR_ID
#include "mtkcam-core/feature/utils/log/ILogger.h"  // ILog
#include "p2g/common/GImg.h"                        // GImg
#include "p2g/common/Lazy.h"                        // ILazy
#include "p2g/p2gMgr/IP2GMgr.h"                     // IP2GMgr
#include "p2g/p2gMgr/RunCtrl.h"                     // RunCtrl
#include "p2g/p2gMgr/RunInfo.h"                     // RunInfo, RunResult
#include "p2g/pathEngine/PathEngine.h"
#include "p2g/wrapper/ImgStream_log.h"
#include "p2g/wrapper/Wrapper.h"
// IImgStream
#include "mtkcam-core/hw/imgstream/IImgStream.h"
// NDD
#include "mtkcam-interfaces/utils/ndd/INdd.h"

namespace NSCam {
namespace Vrp {

// types from featurePipe
using FWMVPParams = NSCam::NSCamFeature::NSFeaturePipe::P2G::FWMVPParams;
template <typename T>
using ILazy = NSCam::NSCamFeature::NSFeaturePipe::P2G::ILazy<T>;
using GImg = NSCam::NSCamFeature::NSFeaturePipe::P2G::GImg;
using ISPParams = NSCam::NSCamFeature::NSFeaturePipe::P2G::ISPParams;
using IP2GMgr = NSCam::NSCamFeature::NSFeaturePipe::P2G::IP2GMgr;
using LoopData = NSCam::NSCamFeature::NSFeaturePipe::P2G::IO::LoopData;
using P2G_IO = NSCam::NSCamFeature::NSFeaturePipe::P2G::IO;
using Path = NSCam::NSCamFeature::NSFeaturePipe::P2G::Path;
using PathTable = NSCam::NSCamFeature::NSFeaturePipe::P2G::PathTable;
using RefPath = NSCam::NSCamFeature::NSFeaturePipe::P2G::RefPath;
using PhaseProfile = NSCam::NSCamFeature::NSFeaturePipe::P2G::PhaseProfile;
using RunCtrl = NSCam::NSCamFeature::NSFeaturePipe::P2G::RunCtrl;
using RunInfo = NSCam::NSCamFeature::NSFeaturePipe::P2G::RunInfo;
using DumpInfo = NSCam::NSCamFeature::NSFeaturePipe::P2G::DumpInfo;
using RunResult = NSCam::NSCamFeature::NSFeaturePipe::P2G::RunResult;
using WMRParams = NSCam::NSCamFeature::NSFeaturePipe::P2G::WMRParams;
using GyroParams = NSCam::NSCamFeature::NSFeaturePipe::P2G::GyroParams;
using FaceData = NSCam::NSCamFeature::NSFeaturePipe::P2G::FaceData;
using NSCamFeature::NSFeaturePipe::P2G::IMG_OUTPUT_TYPE;
using NSCamFeature::NSFeaturePipe::P2G::DUMP_SCOPE;
using NSCamFeature::NSFeaturePipe::P2G::DumpScope;
using NSCamFeature::NSFeaturePipe::P2G::CostPort;
using WaitNotifyCB = NSCam::NSCamFeature::NSFeaturePipe::WaitNotifyCB;
using SENSOR_ID = NSCam::PPUtil::SENSOR_ID;
using ILog = NSCam::Feature::ILog;
using DomainTransform =
    NSCam::NSCamFeature::NSFeaturePipe::P2G::DomainTransform;
using NSCamFeature::NSFeaturePipe::IIBuffer;
using hdr10::Hdr10MetaHelper;

// IImgStream
using NSCam::NSImgStream::IImgStream;
using ImgParamsSP = std::shared_ptr<NSCam::NSImgStream::ImgParams>;
using NSCam::NSImgStream::IMG_DIP_HW_VERSION_70;
using NSCam::NSImgStream::IMG_DIP_HW_VERSION_71;
using NSCam::NSImgStream::IMG_DIP_HW_VERSION_7S;
using NSCam::NSImgStream::IMG_SYS_INFO_DIPVERSION;

using VrpUserId = std::pair<uint32_t, uint32_t>;

using steady_clock = std::chrono::steady_clock;
using milliseconds = std::chrono::milliseconds;
using time_point = std::chrono::time_point<steady_clock>;

class vrpP2ANode {
 protected:
  class InflightQueue;

 public:
  /**
   * Structure for carrying finished count of RunCtrl(s), and the target
   * count. While `isLastResult()` returns MTRUE, caller has to invoke
   * `invokeOnResultCb` to callback the result back to VideoReprocPipe.
   */

  struct NodeRequest {
    const uint64_t mFlightId;  ///< ID of inflight queue, read-only
    std::shared_ptr<Request> mRequest;
    PathTable mPathTable;
    RunCtrl mRunCtrl[NUM_OF_PHASE];
    uint32_t mRefCount[NUM_OF_PHASE] = {0};
    PPUtil::Timer mTimer_SW[NUM_OF_PHASE];
    PPUtil::Timer mTimer_HW[NUM_OF_PHASE];
    unsigned int mExecTime_HW[NUM_OF_PHASE] = {0};
    Feature::ILog mLog;

    /**
     * mPhase describes current action stage
     * (ex : XTRAW/ME/DS/DIP/ONE_PHASE). The phase sequence would be determined by phaseTable
     */
    volatile int mPhase = 0;
    std::mutex mtx;
    int totalPath = 0;

    bool mEnableHdr10Meta = false;
    std::shared_ptr<IIBuffer> mTccso1;
    std::shared_ptr<IIBuffer> mTccso2;

    explicit NodeRequest(std::shared_ptr<Request>&& req)
        : mFlightId(InflightQueue::generateUniqueId()) {
      mRequest = std::move(req);
    }

    NodeRequest(std::shared_ptr<Request>&& req, PathTable&& pathTable)
        : mFlightId(InflightQueue::generateUniqueId()) {
      mRequest = std::move(req);
      mPathTable = std::move(pathTable);
      totalPath = mPathTable.mPaths.size();
    }

   public:
    inline MBOOL isLastRun() {
      std::lock_guard<std::mutex> l(mtx);
      if (--totalPath)
        return MFALSE;

      return MTRUE;
    }

    inline uint64_t getFlightId() const { return mFlightId; }

    inline void setPathTable(PathTable&& pathTable) {
      mPathTable = std::move(pathTable);
      totalPath = mPathTable.mPaths.size();
    }

    void initReqRefCnt(int phase) {
      std::lock_guard<std::mutex> l(mtx);
      mRefCount[phase] = 1;
    }

    uint32_t incReqRefCnt(int phase) {
      std::lock_guard<std::mutex> l(mtx);
      mRefCount[phase]++;
      return mRefCount[phase];
    }

    uint32_t decReqRefCnt(int phase) {
      std::lock_guard<std::mutex> l(mtx);
      mRefCount[phase]--;
      return mRefCount[phase];
    }

   private:
    inline size_t getTotalPhase() const { return mPathTable.mPaths.size(); }
  };

 protected:  // InflightQueue
  /**
   * This class provide cache-friendly unique ID look up container. While
   * vrpP2ANode got a request from caller, vrpP2ANode should to generate an
   * unique ID by `InflightQueue::generateUniqueId()`, and marked it as
   * flying by `InflightQueue::fly(uint64_t)`, after the Request has
   * been finished, marked the unique ID as landed.
   */
  class InflightQueue {
   public:
    /**
     * Generate an unique ID.
     *  @return An unique ID in 64 bits.
     */
    static inline uint64_t generateUniqueId() {
      return 1 + mUniqueId.fetch_add(1, std::memory_order_relaxed);
    }

    /**
     * Mark unique ID is flying. If this queue has been closed, this method
     * returns `false`.
     *  @param id The 64 bits unique ID.
     *  @return `true` indicates to ok, `false` indicates to this queue has
     *  been closed.
     */
    inline bool fly(std::shared_ptr<NodeRequest> request) {
      std::lock_guard<std::mutex> l(mMx);
      if (cc_unlikely(mClosed == true))
        return false;

      mRequests.emplace_back(request);
      return true;
    }

    /**
     * Mark the given unique ID landed.
     *  @param id The 64 bits unique ID.
     *  @return `true` for landed successfully, `false` for the unique ID was
     *  not in record.
     */
    inline bool landed(uint64_t id) {
      {
        std::lock_guard<std::mutex> l(mMx);
        auto begin = std::begin(mRequests);
        auto end = std::end(mRequests);
        // complexity of linear search is ok here because most of request ids
        // follow FIFO policy, generally, complexity should be constant.
        auto it = begin;
        for (; it != end; ++it) {
          if ((*it)->getFlightId() == id) {
            break;
          }
        }

        if (cc_unlikely(it == end))
          return false;

        mRequests.erase(it);
      }
      mCond.notify_all();
      return true;
    }

    /** Reopen flight queue */
    inline void reopen() {
      std::unique_lock<std::mutex> l(mMx);
      mClosed = false;
    }

    /**
     * Close queue and wait all flights landed.
     */
    inline void close() {
      std::unique_lock<std::mutex> l(mMx);
      mClosed = true;
      mCond.wait(l, [this] { return mRequests.empty(); });
    }

    inline void flush() {
      std::unique_lock<std::mutex> l(mMx);
      mCond.wait(l, [this] { return mRequests.empty(); });
    }

    InflightQueue() { mRequests.reserve(10); }
    ~InflightQueue() {}

   private:
    volatile bool mClosed = false;
    std::vector<std::shared_ptr<NodeRequest>> mRequests;
    std::mutex mMx;
    std::condition_variable mCond;
    static std::atomic<uint64_t> mUniqueId;
  };

 protected:
  class UserIdPool final {
   public:
    static UserIdPool& getUserIdPool() {
      static UserIdPool userPool;
      return userPool;
    }

    VrpUserId getUserId(int sensorId) {
      std::lock_guard<std::mutex> l(mtx);

      if (!userIdMap.count(sensorId))
        userIdMap.emplace(sensorId, std::vector<VrpUserId>());

      auto& v = userIdMap[sensorId];

      std::sort(v.begin(), v.end(),
        [](const VrpUserId& o, const VrpUserId& h){
            return o.first > h.first;
          });
      auto userId = (v.begin() != v.end())? *v.begin() : genUserId();
      ++userId.first;
      if (v.begin() != v.end())
        v.erase(v.begin());

      return userId;
    }

    void putUserId(int sensorId, VrpUserId& userId) {
      std::lock_guard<std::mutex> l(mtx);
      auto& v = userIdMap[sensorId];
      v.emplace_back(userId);
    }

   private:
    VrpUserId genUserId() {
      return VrpUserId(0, count++);
    }

   private:
    UserIdPool() = default;
    ~UserIdPool() = default;
    UserIdPool(const UserIdPool&) = delete;
    UserIdPool& operator=(const UserIdPool&) = delete;
    std::mutex mtx;
    static std::map<int, std::vector<VrpUserId>> userIdMap;
    static int count;
  };

 public:
  /** typedef for result callback of vrpP2ANode */
  typedef std::function<void(std::shared_ptr<Request>&&)> ResultCb_T;

 public:  // constructors / destructors
  explicit vrpP2ANode(const ResultCb_T& cb);
  explicit vrpP2ANode(ResultCb_T&& cb);
  vrpP2ANode();
  virtual ~vrpP2ANode();

 public:  // public API for VideoReprocPipe
  /**
   * Method to config IP2GMgr.
   *  @param cfg    The Vrp::Config from VRP.
   *  @return 0 indicates to succeed, otherwise checks the error code.
   */
  virtual int init(const std::shared_ptr<Vrp::Config>& cfg);

  /**
   * Method to uninit IP2GMgr and ImgStream.
   *  @return 0 indicates to succeed, otherwise checks the error code.
   */
  virtual int uninit();

  /**
   * Method to start internal threads for multi phases of PathTable.
   *  @return 0 indicates to succeed, otherwise checks the error code.
   */
  virtual int startPhaseThreads();

  /**
   * Method to config IP2GMgr.
   *  @param cfg    The Vrp::Config from VRP.
   *  @return 0 indicates to succeed, otherwise checks the error code.
   */
  virtual int initImgStream(const std::shared_ptr<Vrp::Config>& cfg);

  /**
   * Method to config IP2GMgr.
   *  @param cfg    The Vrp::Config from VRP.
   *  @return 0 indicates to succeed, otherwise checks the error code.
   */
  virtual int configP2G(const std::shared_ptr<Vrp::Config>& cfg);

  virtual void initBufferPool(const std::shared_ptr<Vrp::Config>& cfg);

  virtual void uninitBufferPool();

  /**
   * Method to run the given path.
   *  @param req    The Request from VRP.
   *  @param path   The Path to be executed.
   *  @return 0 indicates to succeed, otherwise checks the error code.
   */
  virtual int runP2(std::shared_ptr<Request> req);

  /**
   * Method to stop all threads of multi phases of PathTable, and wait all
   * inflight requests finished.
   */
  virtual int stopPhaseThreads();

  virtual int flush();

 protected:
  /**
   * According the VRP's Config, convert it to IP2GMgr::Config.
   *  @param cfg    The Vrp::Config from VRP.
   *  @return IP2GMgr::Config instance.
   */
  virtual IP2GMgr::Config makeConfig(const std::shared_ptr<Vrp::Config>& cfg);

  /**
   * The specific makeConfig for fid = FID_YUV_MCNR.
   *  @param cfg    The Vrp::Config from vrpP2ANode::makeConfig.
   *  @return IP2GMgr::Config instance.
   */
  virtual IP2GMgr::Config makeConfig_YuvMcnr(const Vrp::ConfigYuvMcnr* cfg);

  /**
   * The specific makeConfig for fid = FID_PURE_HWME.
   *  @param cfg    The Vrp::Config from vrpP2ANode::makeConfig.
   *  @return IP2GMgr::Config instance.
   */
  virtual IP2GMgr::Config makeConfig_PureHwme(const Vrp::ConfigYuvMcnr* cfg);

 protected:  // makeIO series
  /**
   * According the VRP's Request, convert it to P2G_IO.
   *  @param req    The Request from VRP.
   *  @return P2G_IO.
   */
  virtual P2G_IO makeIO(std::shared_ptr<NodeRequest> req);

  /**
   * The specific makeIO method for fid = FID_YUV_MCNR.
   *  @param req    The Request from vrpP2ANode::makeIO.
   *  @return P2G_IO.
   */
  virtual P2G_IO makeIO_YuvMcnr(NodeRequest* req);

  /**
   * The specific makeIO method for fid = FID_YUV_MCNR_LOW_LATENCY
   * It bases on makeIO_YuvMcnr for common mcnr IO and update some setting
   * for low latency. e.g. mSyncID for sync between p1 and p2 drivers.
   *  @param req    The Request from vrpP2ANode::makeIO.
   *  @return P2G_IO.
   */
  virtual P2G_IO makeIO_YuvMcnrLT(NodeRequest* req);

  virtual P2G_IO makeIO_YuvMcnrHwme(NodeRequest* nodeRequest);

  /**
   * The specific makeIO method for fid = FID_PURE_HWME
   *  @param req    The Request from vrpP2ANode::makeIO.
   *  @return P2G_IO.
   */
  virtual P2G_IO makeIO_YuvMcnrPureHwme(NodeRequest* nodeRequest);

 protected:
  /**
   * Method to create a RunCtrl dynamically bind with the given Request.
   *  @return RunCtrl instance.
   */
  virtual void composeRunCtrl(
    RunCtrl& ctrl, size_t phase, std::shared_ptr<NodeRequest> nodeRequest);

 protected:  // self impls
  /**
   * Method try to invoke vrpP2ANode::mOnResultCb if existed.
   *  @return 0 indicates to succeed, otherwise checks the error codes.
   */
  int invokeOnResultCb(std::shared_ptr<Request>&& req);

  /**
   * Method to check if execution reach the end of the whole datapath.
   * If so, invoke callback
   * Else, dispatch to next phase of execution
   */
  void onPathFinished(size_t phase, std::shared_ptr<NodeRequest>& nodeRequest);

  /**
   * method to run MCNR data path generated by pathEngine
   *  @param nodeRequest    The nodeRequest to execute.
   */
  void runPath(int phase, std::shared_ptr<NodeRequest>& nodeRequest);

  /**
   * method to dispatch the request to next phase if any
   *  @param nodeRequest    The vrp NodeRequest.
   */
  void dispatch(int phase, std::shared_ptr<NodeRequest>& nodeRequest);

  void doPostProc(std::shared_ptr<NodeRequest>& nodeRequest);

  void doPostCbTask(const std::shared_ptr<const NSImgStream::ImgParams> p);

  void refineCrop(MRectF& base, MRectF& requested, MRectF& refined);

 protected:  // self impls
  void getDumpCtrl();
  /**
   * Dump in/out image of request.
   */
  void dumpImage(const std::shared_ptr<Request>& req);
  /**
   * Dump imgstream io/out buffer.
   */
  void dumpP2IO(int phase, const NSImgStream::ImgParams& params,
                const std::shared_ptr<NodeRequest>& nodeRequest);
  /**
   * Query NDD info and set user string.
   */
  void setNDDData(NSCam::TuningUtils::NddData &nddData,
                  PerframeYuvMcnr* req);

  inline const char* nddControlToName(int nddControl);

  int64_t postprocDevToHalFeature(int64_t feature);

  /**
   * update tuning feature index for NDD & tuning
   */
  void updateTuningFeature(const PerframeYuvMcnr* req);

  /**
   * update tuning feature index for NDD & tuning
   */
  inline int32_t toTransform(const uint32_t rotate, const uint32_t flip);

  /**
   * update tuning hint
   */
  void updateTuningHint(
    int32_t tuningHint, IMetadata* appMeta, IMetadata* halMeta);

  void drawDebug(PerframeYuvMcnr* req);

  inline bool isPFTAllowed(const Vrp::ConfigYuvMcnr* cfg);

  inline bool isEnableDraw();

  inline bool isEnableDebug();

  inline bool isPerframeDumpEnable();

  inline C2PSInternalTask getC2PSTask(int phase);

 protected:  // types / methods for IImgStream
  struct vrpP2ANodeEnqData {
    int phase = 0;
    vrpP2ANode* pNode = nullptr;
    std::shared_ptr<NodeRequest> nodeRequest;
    NSCamFeature::NSFeaturePipe::P2G::LazySyncList mOnFrameDone;
    unsigned mHwEnqPackCnt;
    bool mIsLastPack;
    bool mNeedDump;
  };

  /**
   * Callback function of type `PFN_IMG_CALLBACK_T` for ImgParams::mpfnCallback.
   * This callback function is for RunCtrl::mFunc_ImgStreamAsync, if This
   * callback has been invoked, it means the given Path has been executed and
   * finished by RunCtrl.
   */
  static void onImgStreamCallbackAsync(
    const std::shared_ptr<const NSImgStream::ImgParams> p);

 protected:  // attributes for P2G
  std::shared_ptr<IP2GMgr> mP2GMgr;
  std::shared_ptr<IP2GMgr::Config> mP2GMgrConfig;
  LoopData mLoopData;

 protected:  // attributes for IImgStream
  std::array<std::shared_ptr<IImgStream>, NUM_OF_PHASE> mvpImgStream;

 protected:  // attributes of vrpP2ANode self
  vrpP2ANode::ResultCb_T mOnResultCb;

  std::array<std::shared_ptr<CTM::TaskQueue>, NUM_OF_PHASE> mPhaseQueue;
  std::array<std::shared_ptr<CTM::TaskQueue>, NUM_OF_PHASE> mPostCbTaskQueue;

  VrpTimer mTimer;
  VrpDrawUtil mDrawUtil;
  RecorderUtil mRecorderUtil;
  std::shared_ptr<Vrp::Config> mConfig;
  /**
   * This argument describe if the given output will be applied PQ function,
   * if yes (as `true`), VRP will use MDP port as output DMA.
   */
  bool mEnablePQ = true;
  MSizeF mWarpMapRatio = MSizeF(1.0f, 1.0f);
  MSize mMaxInSize = MSize(0, 0);
  MSize mWarpmapBasedSize = MSize(0, 0);

 protected:
  InflightQueue mInflightQueue;
  NSCam::TuningUtils::INdd* mNDD = nullptr;
  Hdr10MetaHelper mHdrHelper;
  ILog mLog;
  int mSensorId = -1;
  int mIspVer = 0;

  int mForceNdd = 0;
  int mDumpCtrl = 0;
  int mForceDsMode = 0;
  int mForceLayer = 0;
  int mForcePFT = -1;
  int mInkMode = -1;
  int mProbeDL = 0;
  bool mUseZoomFlow = false;
  int mForceHWMM = false;
  bool mIsInWarp = false;
  std::unordered_map<int32_t, MRectF> mF0WarpCrops;
  VrpUserId mUserId;
  bool mIsHdr10 = false;
  int mForceCost = -1;
  int mForceCostThreshold = -1;
  int mForceCostInterval0 = -1;
  int mForceCostInterval1 = -1;
  int mForceCostInterval2 = -1;
  int mDebugPass = 0;

  bool mEnableNDD = false;
  bool mEnableODT = false;

  std::shared_ptr<NSCamFeature::NSFeaturePipe::ImageBufferPool>
    mTccsoBufferPool = nullptr;

  MSize mMaxF0Size;
  MSize mMaxF1Size;
  MSize mMaxMESize;
  MSize mMaxWMPSize;

  MINT32 mLastCustomHint = 0;
  bool mNeedReset = false;

  unsigned mVrpFrameNo = 0;
};  // class vrpP2ANode


};      // namespace Vrp
};      // namespace NSCam
#endif  // FEATURE_VRP_INC_NODES_VRPP2ANODE_H_
