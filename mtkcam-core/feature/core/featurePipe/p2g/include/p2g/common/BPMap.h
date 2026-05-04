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

#ifndef FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_COMMON_BPMAP_H_
#define FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_COMMON_BPMAP_H_

#include <mtkcam-interfaces/utils/metadata/IMetadata.h>
#include <mtkcam-interfaces/isphal/Buffer.h>

#include <p2g/common/Lazy.h>
#include <p2g/common/GSync.h>
#include <p2g/common/GImg.h>

#include <vector>
#include <string>
#include <utility>

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

template<typename DATA_TYPE>
class BPSrcBasic;
template<typename DATA_TYPE, class SRC>
class BPDstBasic;
template<class BP_SYNC_TYPE>
class BPSyncList;
template<class BP_FENCE_TYPE>
class BPFenceList;
class BPSrcFenceList;
class BPDstSyncList;
class BPDstFenceList;
using BPSrcImg = BPSrcBasic<LazyImg>;
using BPSrcSync = BPSrcBasic<LazySync>;
using BPSrcFence = BPSrcBasic<LazyHwFence>;
using BPDstImg = BPDstBasic<LazyImg, BPSrcImg>;
using BPDstFence = BPDstBasic<LazyHwFence, BPSrcFence>;
using BPDstSync = BPDstBasic<LazySync, BPSrcSync>;
using BPSrcSyncList = BPSyncList<BPSrcSync>;

template<typename DATA_TYPE>
class BPSrcBasic {
 public:
  using IMetadataPtr = IMetadata*;

 public:
  template<typename T>
  struct updateMethod {
    static void updateImpl(std::vector<T*>& links, const T& pData) {
      for (auto& link : links) {
        *link = pData;
      }
    }
  };

  template<>
  struct updateMethod<LazyImg> {
    static void updateImpl(std::vector<LazyImg*>& links,
                           const LazyImg& pData) {
      if (!pData) return;
      for (auto& link : links) {
        *link = pData;
      }
    }
    static void updateImpl(std::vector<LazyImg*>& links,
                           const ImgBuffer& pImgBuf,
                           const PPUtil::OutAttr& outAttr) {
      if (!pImgBuf) return;
      LazyImg img = nullptr;
      for (auto& link : links) {
        img = img ? img : GImg::make(pImgBuf, outAttr);
        *link = img;
      }
    }
  };

  template<>
  struct updateMethod<LazySync> {
    static void updateImpl(std::vector<LazySync*>& links,
                           const LazySync& pData) {
      for (auto& link : links) {
        *link = pData;
      }
    }
    static void updateImpl(std::vector<LazySync*>& links,
                           const unsigned& pReqNo) {
      if (links.size()) {
        (*links[0])->setReqNo(pReqNo);
        (*links[0])->reset();
      }
    }
  };

  template<>
  struct updateMethod<LazyHwFence> {
    static void updateImpl(std::vector<LazyHwFence*>& links,
                           const LazyHwFence& pData) {
      for (auto& link : links) {
        *link = pData;
      }
    }
    static void updateImpl(std::vector<LazyHwFence*>& links,
                           const unsigned& pReqNo) {
      if (links.size()) {
        (*links[0])->setReqNo(pReqNo);
        (*links[0])->reset();
      }
    }
  };

 public:
  DATA_TYPE mSrcData = DATA_TYPE();
  std::vector<DATA_TYPE*> mDstLinks;
  bool mCacheDone = false;  // For data safety, prevent dst call null src
  BPSrcBasic* mRootSrc = nullptr;

 public:
  BPSrcBasic();
  explicit BPSrcBasic(std::nullptr_t) {}
  BPSrcBasic(const BPSrcBasic& rhs);
  explicit BPSrcBasic(const DATA_TYPE& pData) { mSrcData = pData; }
  template<typename... Args, class UPDATE_METHOD = updateMethod<DATA_TYPE>>
  void update(Args&&... args) {
    if (isRootSrc()) {
      UPDATE_METHOD::updateImpl(mRootSrc->mDstLinks,
                                std::forward<Args>(args)...);
    }
  }
  template<typename... Args>
  void updateIf(const bool condition, Args&&... args) {
    if (condition) update(std::forward<Args>(args)...);
  }
  BPSrcBasic* getRootSrc() const;
  void setAsRootSrc();
  bool isRootSrc();
  void operator=(const DATA_TYPE& pData);
  void operator=(const BPSrcBasic<DATA_TYPE>& pData);
  template <typename Log>
  void printLinks(Log& log,
                  const char* Username,
                  int idx = 0) const {
    bool main = (mRootSrc == this);
    log.print("[printLinks][%s][%d] size = %zu, CacheDone : %d, isMain : %d"
            ", self addr@%p, main addr@%p\n", Username, idx,
            mDstLinks.size(), mCacheDone, main, this, getRootSrc());
    for (int i = 0 ; i < mDstLinks.size(); i++) {
      log.print("[printLinks][%d] DST addr@%p, DST val@%p\n",
                i, mDstLinks[i], (*mDstLinks[i]).get());
    }
  }
  template <typename Log>
  void printMetaLinks(Log& log,
                      const char* Username,
                      int idx = 0) const {
    bool main = (mRootSrc == this);
    log.print("[printLinks][%s][%d] size = %zu, CacheDone : %d, isMain : %d"
            ", self addr@%p, main addr@%p\n", Username, idx,
            mDstLinks.size(), mCacheDone, main, this, getRootSrc());
    for (int i = 0 ; i < mDstLinks.size(); i++) {
      log.print("[printLinks][%d] DST addr@%p, DST val@%p\n",
                i, mDstLinks[i], *mDstLinks[i]);
    }
  }
  void addLink(DATA_TYPE* pDstPtr);
  void deAllLink();
  void clearSrcData();  // only reset mSrcData
  void reset();  // reset all members
  const DATA_TYPE& get() const;
  operator bool() const;
};

template <typename DATA_TYPE, class SRC>
class BPDstBasic {
 public:
  DATA_TYPE mDstData = DATA_TYPE();
  void* mpSrc = nullptr;

 public:
  BPDstBasic() {}
  explicit BPDstBasic(const DATA_TYPE& pData) { mDstData = pData; }
  void operator=(const SRC& pSrc);
  void applyLink(bool pIsSkipLink = false,
                 const char* prefix = nullptr);
  void operator=(const DATA_TYPE& pData);
  const DATA_TYPE& get() const;
  DATA_TYPE& get();
  operator bool() const;
};

template<class BP_SYNC_TYPE>
class BPSyncList {
 public:
  static const size_t sCapacity = 10;

 public:
  BPSyncList();
  explicit BPSyncList(const std::initializer_list<BP_SYNC_TYPE>& bp_sync_list);
  explicit BPSyncList(const BP_SYNC_TYPE& bp_sync);
  explicit operator bool() const;
  void operator +=(const LazySync& sync);
  void operator +=(const BP_SYNC_TYPE& bp_sync);
  void operator +=(const BPSyncList& bp_syncs);
  const BP_SYNC_TYPE& operator[](size_t idx) const;

  void wait() const;
  void notify() const;
  bool empty() const;
  size_t size() const;

  template <typename Log>
  void print(Log& log) const {
    int i = 0;
    for (const BP_SYNC_TYPE& bp_sync : mList) {
      const auto& sync = bp_sync.get();
      if (sync) {
        log.print("[%d]=(%s,req#%d)\n", i++, sync->getName(), sync->getReqNo());
      }
    }
  }
  bool registerObserver(
    ILazySyncObserver* observer, const std::shared_ptr<GSyncMonitor>& monitor);

 public:
  size_t mValidSize = 0;
  std::array<BP_SYNC_TYPE, sCapacity> mList;
};

template<class BP_FENCE_TYPE>
class BPFenceList {
 public:
  static const size_t sCapacity = 20;

 public:
  BPFenceList();
  explicit operator bool() const;
  void operator +=(const LazyHwFence& fence);
  void operator +=(const BP_FENCE_TYPE& bp_fence);
  void operator +=(const BPFenceList& bp_fences);
  const BP_FENCE_TYPE& operator[](size_t idx) const;
  bool empty() const;
  size_t size() const;
  template <typename Log>
  void print(Log& log) const {
    for (const BP_FENCE_TYPE& bp_fence : mList) {
      const auto& fence = bp_fence.get();
      if (fence) {
        log.print("%s", fence->getLog().c_str());
      }
    }
  }

 public:
  std::array<BP_FENCE_TYPE, sCapacity> mList;
  size_t mValidSize = 0;
};

class BPSrcFenceList : public BPFenceList<BPSrcFence> {
 public:
  using BPFenceList<BPSrcFence>::operator =;
  using BPFenceList<BPSrcFence>::BPFenceList;
  using BPFenceList<BPSrcFence>::operator+=;
 public:
  void update(const LazyHwFence& pData);
  void clearSrcData();
  void resetUpdate();
  void reset();
  void setAsRootSrc();
  template <typename Log>
  void printLinks(Log& log, const char* Username) const {
    std::string prefix(Username);
    for (size_t i = 0; i < mValidSize ; i++) {
      prefix += "_" + std::to_string(i);
      mList[i].printLinks(log, prefix.c_str());
    }
  }
 private:
  size_t mUpdateIdx = 0;
};

class BPDstSyncList :public BPSyncList<BPDstSync> {
 public:
  using BPSyncList<BPDstSync>::operator =;
  using BPSyncList<BPDstSync>::BPSyncList;
  using BPSyncList<BPDstSync>::operator+=;
 public:
  void operator +=(const BPSrcSync& bp_sync);
  void operator +=(const BPSrcSyncList& bp_syncs);
  void applyLink();
};

class BPDstFenceList : public BPFenceList<BPDstFence> {
 public:
  using BPFenceList<BPDstFence>::operator=;
  using BPFenceList<BPDstFence>::BPFenceList;
  using BPFenceList<BPDstFence>::operator+=;
 public:
  void operator +=(const BPSrcFence& bp_fence);
  void operator +=(const BPSrcFenceList& bp_fences);
  void applyLink();
};

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_COMMON_BPMAP_H_
