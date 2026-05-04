/* Copyright statement:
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

#ifndef FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_P2GMGR_SKIPMGR_H_
#define FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_P2GMGR_SKIPMGR_H_

#include <p2g/pathEngine/PathEngine_type.h>
#include <p2g/common/Pool.h>
#include <p2g/wrapper/Wrapper.h>

#include <stdint.h>

#include <array>
#include <algorithm>
#include <memory>
#include <utility>
#include <vector>
#include <string>
#include <list>
#include <map>
#include <unordered_map>

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

struct Cluster;
struct PEU_Relavence;

enum class NRHint : int64_t {
  R = 0,    // repeating
  NR = 1,   // non-repeating
  ENR = 2,  // extended non-repeating
};

constexpr inline const char* toName(const NRHint& hint) {
  return hint == NRHint::R ? "Repeating" :
         hint == NRHint::NR ? "Non-Repeating" :
         hint == NRHint::ENR ? "Extend Non-Repeating" : "Unknnown";
}

constexpr inline bool isRepeating(const NRHint& hint) {
  return hint == NRHint::R;
}

template<typename T>
struct CustomAlloc {
  static T allocate() { return T(); }
};
template<typename T>
struct CustomAlloc<std::shared_ptr<T>> {
  static std::shared_ptr<T> allocate() { return std::make_shared<T>(); }
};

template<typename T, class ALLOC>
class ClusteredType {
 public:
  T& acquire(const Cluster& cluster, const PEU& peu);
  void clear();

 private:
  std::list<T> mList;
  std::unordered_map<const PEU*, T*> mMap;
  std::mutex mMutex;
};

struct Cluster {
 public:
  // data storage
  PathTable mTable;
  PEU_Board mBB;
  ClusteredType<ImgParamsSP, CustomAlloc<ImgParamsSP>> mImgParamsSP;
  ClusteredType<ISPParams, CustomAlloc<ISPParams>> mISPParams;
  ClusteredType<FWMVPParams, CustomAlloc<FWMVPParams>> mFWMVPParams;
  ClusteredType<WMRParams, CustomAlloc<WMRParams>> mWMRParams;
  ClusteredType<GyroParams, CustomAlloc<GyroParams>> mGyroParams;
  ClusteredType<MappingInfos_FP, CustomAlloc<MappingInfos_FP>> mMappingInfos_FP;
  ClusteredType<MappingInfos_ISP,
                CustomAlloc<MappingInfos_ISP>> mMappingInfos_ISP;

  // skip hint
  NRHint mNRHint;
  bool mIsCtrlCache;
  bool mIsLastENR;
  size_t mExecutedPath;
  uint32_t mFrameID;
  bool mRecycleClear;

 private:
  size_t mId;
  const char* mUser;
  typedef std::vector<LazyImg*> LazyImgPtrs;
  typedef std::unordered_map<const PEU*, LazyImgPtrs> ImgPtrMap;
  ImgPtrMap mImgPtrs;

 public:
  Cluster() : mNRHint(NRHint::NR), mIsCtrlCache(false), mIsLastENR(false),
              mExecutedPath(0), mFrameID(0), mRecycleClear(false), mId(0),
              mUser("") {}
  void init(uint32_t id, const char* user);
  void clear() noexcept;
  size_t getId() const { return mId; }
  const char* getUser() const { return mUser; }

  // LazyImg pointers
  LazyImgPtrs& getImgPtrs_w(const PEU& peu) { return mImgPtrs[&peu]; }
  LazyImgPtrs& getImgPtrs_w(PEU& peu) { return mImgPtrs[&peu]; }
  LazyImgPtrs& getImgPtrs_w(PEU* peu) { return mImgPtrs[peu]; }
  const LazyImgPtrs& getImgPtrs_r(const PEU& peu) { return mImgPtrs.at(&peu); }
  const LazyImgPtrs& getImgPtrs_r(PEU& peu) { return mImgPtrs.at(&peu); }
  const LazyImgPtrs& getImgPtrs_r(PEU* peu) { return mImgPtrs.at(peu); }

  // acquire Clustered resource
  ImgParamsSP& acquireImgParamsSP(const PEU& peu) {
    return mImgParamsSP.acquire(*this, peu);
  }
  ISPParams& acquireISPParams(const PEU& peu) {
    return mISPParams.acquire(*this, peu);
  }
  FWMVPParams& acquireFWMVPParams(const PEU& peu) {
    return mFWMVPParams.acquire(*this, peu);
  }
  WMRParams& acquireWMRParams(const PEU& peu) {
    return mWMRParams.acquire(*this, peu);
  }
  GyroParams& acquireGyroParams(const PEU& peu) {
    return mGyroParams.acquire(*this, peu);
  }
  MappingInfos_FP& acquireMappingInfos_FP(const PEU& peu) {
    return mMappingInfos_FP.acquire(*this, peu);
  }
  MappingInfos_ISP& acquireMappingInfos_ISP(const PEU& peu) {
    return mMappingInfos_ISP.acquire(*this, peu);
  }
};

enum SKIP_MODE {
  NORMAL,
  STOP,
};

static inline const char* toName(SKIP_MODE mode) {
  return mode == SKIP_MODE::NORMAL ? "normal" :
                 SKIP_MODE::STOP ? "stop" : "unknown";
}

struct SkipMgr_Common {
  int32_t mDebugLevel;
  size_t mClusterNums;
  bool mEnableCtrlCache;  // Big P2 Skip
  SKIP_MODE mMode;
  const char* mUser;

  inline std::string toString() const {
    std::ostringstream oss;
    oss << "{"
        << " .mDebugLevel=" << mDebugLevel
        << " .mClusterNums=" << mClusterNums
        << " .mEnableCtrlCache=" << mEnableCtrlCache
        << " .mMode=" << toName(mMode)
        << " .mUser=" << mUser
        << "}";
    return oss.str();
  }
};

class RepeatingJudger {
 public:
  RepeatingJudger() = default;
  explicit RepeatingJudger(const SkipMgr_Common&);
  inline NRHint operator()(const IO& io);

 private:  // helper function, must do specialization if build failed.
  template<typename T> struct operation {
    static inline bool is_equal(const T& src, const T& dst) {
      return src == dst;
    }
    static inline void assign(const T& src, T& dst) {
      dst = src;
    }
  };

  // return false should cause non-repeating.
  template<typename T, class OP = operation<T>>
  bool compare_and_assign(const T& src, T& dst) {
    if (!OP::is_equal(src, dst)) {
      OP::assign(src, dst);
      return false;
    }
    return true;
  }

 private:
  struct GroupSyncState {
    explicit GroupSyncState(const GroupSync& sync = GroupSync());
    struct State {
      bool operator==(const State& other) const {
        return exist == other.exist &&
               bypass == other.bypass &&
               eisFlush == other.eisFlush;
      }

      bool exist = false;
      bool bypass = false;
      bool eisFlush = false;
    };
    bool operator==(const GroupSyncState& other) const {
      return mWait == other.mWait && mNotify == other.mNotify;
    }

    State mWait;
    State mNotify;
  };

  struct IO_OutData_Status {
    explicit IO_OutData_Status(const IO_OutData& out_data = IO_OutData());
    bool operator==(const IO_OutData_Status& other) const {
      return mHas_Full == other.mHas_Full &&
             mHas_IMG2O == other.mHas_IMG2O &&
             mHas_IMG3O == other.mHas_IMG3O &&
             mHas_MMAPO == other.mHas_MMAPO &&
             mHas_CONFO == other.mHas_CONFO &&
             mSize_Out == other.mSize_Out &&
             mIMG2OCrop == other.mIMG2OCrop &&
             mIMG3OCrop == other.mIMG3OCrop &&
             mOutCrop == other.mOutCrop &&
             mTrans_Full == other.mTrans_Full &&
             mTrans_IMG2O == other.mTrans_IMG2O &&
             mTrans_IMG3O == other.mTrans_IMG3O &&
             mTrans_MMAPO == other.mTrans_MMAPO &&
             mTrans_CONFO == other.mTrans_CONFO &&
             mTrans_Out == other.mTrans_Out;
    }

    bool mHas_Full;
    bool mHas_IMG2O;
    bool mHas_IMG3O;
    bool mHas_MMAPO;
    bool mHas_CONFO;
    size_t mSize_Out;
    MRectF mIMG2OCrop;
    MRectF mIMG3OCrop;
    std::vector<MRectF> mOutCrop;
    MUINT32 mTrans_Full;
    MUINT32 mTrans_IMG2O;
    MUINT32 mTrans_IMG3O;
    MUINT32 mTrans_MMAPO;
    MUINT32 mTrans_CONFO;
    std::vector<MUINT32> mTrans_Out;
  };

 private:
  // the member should never hold lifetime of any object.
  FrameSetting mSetting;
  PassValue mPassData;
  bool mForceNonRepeating;
  size_t mExtendRepeatingCount;
  size_t mInImgNums;  // check input images sizes
  size_t mOutImgNums;  // check output images sizes
  bool mIsODTReadBack;  // check is the frame execute ODT
  size_t mOdtTotalFrames;  // ODT flow variation factor
  size_t mOdtTotalRuns;  // ODT flow variation factor
  size_t mOdtFrameCnt;  // check if the first 2 ODT frames
  bool mIsCsmcsoValid;  // check CSMCSO is valid
  size_t mResetFrameCnt;  // check if the begin 3 frames
  bool mIsRecord;  // check if recording
  MRect mLoopCropUnion;  // check PIMG4OCROP
  IO_OutData_Status mOutDataStatus;
  GroupSyncState mGroupSyncState;
  SkipMgr_Common mCommon;
};

class ResourceHandler {
 public:
  explicit ResourceHandler(const SkipMgr_Common& common);
  Cluster& acquire(uint32_t frameID, NRHint hint);
  void recycle(const RefPath& path, uint32_t syncID, const char* name);

 private:
  bool isFrameDone(Cluster& done);
  void handleExecutedPath(Cluster& cluster, const RefPath& path);
  void clearClustersExcept(const size_t& cid);

 private:
  SkipMgr_Common mCommon;
  int64_t mClusterIdCounter;
  Pool<Cluster> mPool;
  size_t mMaxInflightNums;
  std::mutex mInflightMutex;
  std::map<uint32_t, Cluster*> mInflightClusters;
};

struct SkipMgr_Config {
  const char* mUser;
  SKIP_MODE mMode;
  bool mIsNDD;  // deprecated after TUNING ready
 public:
  template<typename Log>
  void print(Log& log) const {
    log.print("user:%s skip mode:%s ndd:%d",
              mUser, toName(mMode), mIsNDD);
  }
};

class SkipMgr {
 public:
  using Config = SkipMgr_Config;

 public:
  SkipMgr() = default;
  ~SkipMgr() = default;

  /**
   * @brief initialize SkipMgr with SkipMgr_Config as input argument.
   *
   * @param config user hint to control on SkipMgr behavior.
   */
  void config(const SkipMgr_Config& config);
  /**
   * @brief Get the Cluster object, user should create/set the data member
   *        for each cluster object. The lifecycle of the members are controlled
   *        by SkipMgr. User must ensure the correctness of the field setting.
   *
   * @param setting is used to check if the frame is repeating or non-repeating
   * @return Cluster& is returned for user to set the field
   */
  [[nodiscard]] Cluster& getCluster(const IO& io);

  /**
   * @brief make post-processing after Path is updated.
   *
   * @param cluster
   */
  void handleCalcPath(const IO& io, Cluster& cluster);

  /**
   * @brief `PEU` is the object who really control the lifecycle of all resources
   *        such as ImageBuffer, GSync, ...etc. User must call this function to
   *        notify SkipMgr that PEUs are executed.
   *
   *        The function is thread-safe, and support partial callback. User must
   *        recycle all PEUs of a cluster, otherwise timeout.
   *
   * @param path contains the executed PEUs.
   * @param syncID is must same as the one of FrameSetting of getCluster()
   * @param name user name for debug.
   */
  void recycle(const RefPath& path, uint32_t syncID, const char* name);

 private:
  void updateCacheInfo_Loop(size_t cid,
                            bool isRepeating,
                            const IO::LoopData_const& loopIn,
                            const IO::LoopData& loopOut);

 private:  // Cluster hint
// currently valid in handleCalcPath() only.
//
// | #Frame | #Cluster | NRHint | Property  | Res1  | Res2  |
// | ------ | -------- | ------ | --------- | ----- | ----- |
// | 0      | 0        | NR     |           |       |       |
// | 1      | 1        | ENR    |           |       |       |
// | 2      | 2        | ENR    |           |       |       |
// | 3      | 3        | ENR    | isLastENR |       |       |
// | 4      | 0        | R      |           | TRUE  |       |
// | 5      | 1        | R      |           | TRUE  |       |
// | 6      | 2        | R      |           | TRUE  | TRUE  |
// | 7      | 3        | R      |           |       |       |
// | 8      | 0        | R      |           |       |       |

  inline bool isLastENR() {
    return mCnt_ExtendNR == (mCommon.mClusterNums - 1);
  }
  inline bool isNth_ENR(int64_t num) {
    return (mCnt_ExtendNR - num) == 0;
  }
  inline bool inNth_ENR(int64_t range) {
    return (mCnt_ExtendNR - range) <= 0;
  }
  inline bool isNth_R(int64_t num) {
    return (mCnt_Repeating - num) == 0;
  }
  inline bool inNth_R(int64_t range) {
    return (mCnt_Repeating - range) <= 0;
  }

  // Cluster Hint
  int64_t mCnt_ExtendNR;
  int64_t mCnt_Repeating;

 private:
  SkipMgr_Common mCommon;
  RepeatingJudger mRepeatingJudger;
  std::unique_ptr<ResourceHandler> mResourceHandler;

 private:   //// Big P2 Skip
// Big P2 Skip rule :
// | #F  | #C  | NRHint | CtrlCache | Behavior                   | release buf |
// | --- | --- | ------ | --------- | -------------------------- | ----------- |
// | 0   | 0   | NR     | N         | clear mBS_TUN              | Y           |
// | 1   | 1   | ENR    | N         | clear mBS_TUN              | Y           |
// | 2   | 2   | ENR    | N         | clear mBS_TUN              | Y           |
// | 3   | 3   | ENR    | N         | clear & queue to mBS_TUN   | N           |
// | 4   | 0   | R      | Y         | pop & replace from mBS_TUN | N           |
// | 5   | 1   | R      | Y         | pop & replace from mBS_TUN | N           |
// | 6   | 2   | R      | Y         | pop & replace from mBS_TUN | N           |
// | 7   | 3   | R      | Y         |                            | N           |
// | 8   | 0   | R      | Y         |                            | N           |
// | 9   | 1   | NR     | N         | clear mBS_TUN              | Y           |
// |     |     |        |           |                            |             |

  std::vector<BPDstImg> mBS_TUN;  // Big P2 Skip
};

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_P2GMGR_SKIPMGR_H_
