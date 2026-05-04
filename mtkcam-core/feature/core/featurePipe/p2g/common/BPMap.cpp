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

#include <mtkcam-core/feature/utils/p2/P2Trace.h>
#include <p2g/common/BPMap.h>

#include <memory>

#include "../DebugControl.h"
#define PIPE_CLASS_TAG "BPMap"
#define PIPE_TRACE TRACE_P2G_BPMAP
#include "fpipe/PipeLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2G_COMMON);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

template<typename DATA_TYPE>
BPSrcBasic<DATA_TYPE>::BPSrcBasic() {
}

template<typename DATA_TYPE>
BPSrcBasic<DATA_TYPE>::BPSrcBasic(const BPSrcBasic& rhs) {
  mSrcData = rhs.mSrcData;
  mRootSrc = rhs.getRootSrc();
}

template<typename DATA_TYPE>
void BPSrcBasic<DATA_TYPE>::clearSrcData() {
  mSrcData = DATA_TYPE();
}

template<typename DATA_TYPE>
BPSrcBasic<DATA_TYPE>* BPSrcBasic<DATA_TYPE>::getRootSrc() const {
  if (mCacheDone && mRootSrc == this) {
      return mRootSrc;
  }
  if (!mCacheDone && mRootSrc == nullptr) {
      return nullptr;
  }
  return mRootSrc->getRootSrc();
}

template<typename DATA_TYPE>
void BPSrcBasic<DATA_TYPE>::setAsRootSrc() {
  mCacheDone = true;
  mRootSrc = this;
}

template<typename DATA_TYPE>
bool BPSrcBasic<DATA_TYPE>::isRootSrc() {
  return (mCacheDone == true) && (mRootSrc == this);
}

template<typename DATA_TYPE>
void BPSrcBasic<DATA_TYPE>::operator=(
    const BPSrcBasic<DATA_TYPE>& pData) {
  mSrcData = pData.get();
  mRootSrc = pData.getRootSrc();
  if (mCacheDone && mRootSrc == nullptr) {
    mRootSrc = this;
  }
}

template<typename DATA_TYPE>
void BPSrcBasic<DATA_TYPE>::operator=(const DATA_TYPE& pData) {
  mSrcData = pData;
  mRootSrc = mCacheDone ? this : nullptr;
}

template<typename DATA_TYPE>
void BPSrcBasic<DATA_TYPE>::addLink(DATA_TYPE* pDstPtr) {
  mDstLinks.emplace_back(pDstPtr);
}

template<typename DATA_TYPE>
void BPSrcBasic<DATA_TYPE>::deAllLink() {
  mDstLinks.clear();
}

template<typename DATA_TYPE>
void BPSrcBasic<DATA_TYPE>::reset() {
  clearSrcData();
  deAllLink();
  mCacheDone = false;
  mRootSrc = nullptr;
}

template<typename DATA_TYPE>
const DATA_TYPE& BPSrcBasic<DATA_TYPE>::get() const {
  if (mRootSrc) {
    if (mRootSrc->mDstLinks.size()) {
      return *(mRootSrc->mDstLinks[0]);
    } else {
      return mRootSrc->mSrcData;
    }
  } else {
    return mSrcData;
  }
}

template<typename DATA_TYPE>
BPSrcBasic<DATA_TYPE>::operator bool() const {
  return !!(this->get());
}

template <typename DATA_TYPE, class SRC>
void BPDstBasic<DATA_TYPE, SRC>::operator=(const SRC& pSrc) {
  mpSrc = pSrc.getRootSrc();
  mDstData = pSrc.get();
  MY_LOGF_IF(mDstData != pSrc.mSrcData, "data assignment is not match"
             ", may have loop assignment behavior");
}

template <typename DATA_TYPE, class SRC>
void BPDstBasic<DATA_TYPE, SRC>::applyLink(bool pIsSkipLink,
                                           const char* prefix) {
  if (mpSrc) {
    auto pSrc = static_cast<SRC*>(mpSrc);
    if (pSrc->mSrcData != mDstData) {
      MY_LOGF_IF(!pIsSkipLink, "[%s] DST @%p, SRC @%p do not "
                 "have same value", prefix ? prefix : "", &mDstData,
                 mpSrc);
    } else {
      static_cast<SRC*>(mpSrc)->addLink(&mDstData);
    }
  }
}

template <typename DATA_TYPE, class SRC>
void BPDstBasic<DATA_TYPE, SRC>::operator=(const DATA_TYPE& pData) {
  mDstData = pData;
}

template <typename DATA_TYPE, class SRC>
const DATA_TYPE& BPDstBasic<DATA_TYPE, SRC>::get() const {
  return mDstData;
}

template <typename DATA_TYPE, class SRC>
DATA_TYPE& BPDstBasic<DATA_TYPE, SRC>::get() {
  return mDstData;
}

template <typename DATA_TYPE, class SRC>
BPDstBasic<DATA_TYPE, SRC>::operator bool() const {
  return !!(mDstData);
}

template<class BP_SYNC_TYPE>
BPSyncList<BP_SYNC_TYPE>::BPSyncList() {
}

template<class BP_SYNC_TYPE>
BPSyncList<BP_SYNC_TYPE>::
BPSyncList(const std::initializer_list<BP_SYNC_TYPE>& bp_sync_list) {
  for (auto& bp_sync : bp_sync_list) {
    if (bp_sync) {
      (*this) += bp_sync;
    }
  }
}

template<class BP_SYNC_TYPE>
BPSyncList<BP_SYNC_TYPE>::BPSyncList(const BP_SYNC_TYPE& bp_sync) {
  if (bp_sync) {
    (*this) += bp_sync;
  } else {
    MY_LOGF("invalid bp sync for construct of BPSyncList");
  }
}

template<class BP_SYNC_TYPE>
BPSyncList<BP_SYNC_TYPE>::operator bool() const {
  return mValidSize != 0;
}

template<class BP_SYNC_TYPE>
void BPSyncList<BP_SYNC_TYPE>::operator +=(const LazySync& sync) {
  if (sync) {
    MY_LOGF_IF(mValidSize >= sCapacity,
               "[out of range] (%s,req#%d)", sync->getName(), sync->getReqNo());
    mList[mValidSize++] = BP_SYNC_TYPE(sync);
  }
}

template<class BP_SYNC_TYPE>
void BPSyncList<BP_SYNC_TYPE>::operator +=(const BP_SYNC_TYPE& bp_sync) {
  const auto& sync = bp_sync.get();
  if (sync) {
    MY_LOGF_IF(mValidSize >= sCapacity,
               "[out of range] (%s,req#%d)", sync->getName(), sync->getReqNo());
    mList[mValidSize++] = bp_sync;
  }
}

template<class BP_SYNC_TYPE>
void BPSyncList<BP_SYNC_TYPE>::operator +=(const BPSyncList& bp_syncs) {
  for (size_t i = 0 ; i < bp_syncs.size() ; i++) {
    const BP_SYNC_TYPE& bp_sync = bp_syncs.mList[i];
    (*this) += bp_sync;
  }
}

template<class BP_SYNC_TYPE>
const BP_SYNC_TYPE& BPSyncList<BP_SYNC_TYPE>::operator[](size_t idx) const {
  return mList[idx];
}

template<class BP_SYNC_TYPE>
void BPSyncList<BP_SYNC_TYPE>::wait() const {
  for (size_t i = 0; i < mValidSize; i++) {
    const auto& sync = mList[i].get();
    if (sync) {
      P2_CAM_TRACE_FUNC(sync->needTrace() ? TRACE_DEFAULT : TRACE_ADVANCED,
                        sync->getName());
      sync->wait();
    }
  }
}

template<class BP_SYNC_TYPE>
void BPSyncList<BP_SYNC_TYPE>::notify() const {
  for (size_t i = 0; i < mValidSize; i++) {
    const auto& sync = mList[i].get();
    if (sync) {
      sync->notify();
    }
  }
}

template<class BP_SYNC_TYPE>
bool BPSyncList<BP_SYNC_TYPE>::empty() const {
  return mValidSize == 0;
}

template<class BP_SYNC_TYPE>
size_t BPSyncList<BP_SYNC_TYPE>::size() const {
  return mValidSize;
}

template<class BP_SYNC_TYPE>
bool BPSyncList<BP_SYNC_TYPE>::registerObserver(
  ILazySyncObserver* observer, const std::shared_ptr<GSyncMonitor>& monitor) {
  bool ret = false;
  for (size_t i = 0; i < mValidSize; i++) {
    auto sync = mList[i].get();
    if (sync) {
      ret |= IGSync::registerObserver(sync, observer, monitor);
    }
  }
  return ret;
}

template<class BP_FENCE_TYPE>
BPFenceList<BP_FENCE_TYPE>::BPFenceList() {
}

template<class BP_FENCE_TYPE>
BPFenceList<BP_FENCE_TYPE>::operator bool() const {
  return mValidSize != 0;
}

template<class BP_FENCE_TYPE>
void BPFenceList<BP_FENCE_TYPE>::operator +=(const LazyHwFence& fence) {
  if (fence) {
    MY_LOGF_IF(mValidSize >= sCapacity,
               "[out of range] %s", fence->getLog().c_str());
    mList[mValidSize++] = BP_FENCE_TYPE(fence);
  }
}

template<class BP_FENCE_TYPE>
void BPFenceList<BP_FENCE_TYPE>::operator +=(const BP_FENCE_TYPE& bp_fence) {
  if (bp_fence.get()) {
    MY_LOGF_IF(mValidSize >= sCapacity,
               "[out of range] %s", bp_fence.get()->getLog().c_str());
    mList[mValidSize++] = bp_fence;
  }
}

template<class BP_FENCE_TYPE>
void BPFenceList<BP_FENCE_TYPE>::operator +=(const BPFenceList& bp_fences) {
  for (size_t i = 0 ; i < bp_fences.size() ; i++) {
    const BP_FENCE_TYPE& bp_fence = bp_fences[i];
    (*this) += bp_fence;
  }
}

template<class BP_FENCE_TYPE>
const BP_FENCE_TYPE& BPFenceList<BP_FENCE_TYPE>::operator[](size_t idx) const {
  MY_LOGF_IF(!(idx < mValidSize), "idx(%zu) is out of range (valid size : %zu)",
             idx, mValidSize);
  return mList[idx];
}

template<class BP_FENCE_TYPE>
bool BPFenceList<BP_FENCE_TYPE>::empty() const {
  return mValidSize == 0;
}

template<class BP_FENCE_TYPE>
size_t BPFenceList<BP_FENCE_TYPE>::size() const {
  return mValidSize;
}

void BPSrcFenceList::update(const LazyHwFence& pData) {
  if (mUpdateIdx < mValidSize) {
    mList[mUpdateIdx++].update(pData);
  } else {
    MY_LOGF("update idx(%zu) is out of range (valid size : %zu)",
            mUpdateIdx, mValidSize);
  }
}

void BPSrcFenceList::clearSrcData() {
  for (size_t i = 0; i < mValidSize; i++) {
    mList[i].clearSrcData();
  }
}

void BPSrcFenceList::reset() {
  for (size_t i = 0; i < mValidSize; i++) {
    mList[i].reset();
  }
}

void BPSrcFenceList::resetUpdate() {
  mUpdateIdx = 0;
}

void BPSrcFenceList::setAsRootSrc() {
  for (size_t i = 0; i < mValidSize; i++) {
    mList[i].setAsRootSrc();
  }
}

void BPDstSyncList::applyLink() {
  for (size_t i = 0 ; i < mValidSize ; i++) {
    mList[i].applyLink();
  }
}

void BPDstSyncList::operator +=(const BPSrcSync& bp_sync) {
  const auto& sync = bp_sync.get();
  if (sync) {
    MY_LOGF_IF(mValidSize >= sCapacity,
               "[out of range] (%s,req#%d)", sync->getName(), sync->getReqNo());
    mList[mValidSize++] = bp_sync;
  }
}

void BPDstSyncList::operator +=(const BPSrcSyncList& bp_syncs) {
  for (size_t i = 0 ; i < bp_syncs.size() ; i++) {
    const BPSrcSync& bp_sync = bp_syncs[i];
    (*this) += bp_sync;
  }
}

void BPDstFenceList::applyLink() {
  for (size_t i = 0 ; i < mValidSize ; i++) {
    mList[i].applyLink();
  }
}

void BPDstFenceList::operator +=(const BPSrcFence& bp_fence) {
  if (bp_fence.get()) {
    MY_LOGF_IF(mValidSize >= sCapacity,
               "[out of range] %s", bp_fence.get()->getLog().c_str());
    mList[mValidSize++] = bp_fence;
  }
}

void BPDstFenceList::operator +=(const BPSrcFenceList& bp_fences) {
  for (size_t i = 0 ; i < bp_fences.size() ; i++) {
    const BPSrcFence& bp_fence = bp_fences[i];
    (*this) += bp_fence;
  }
}

struct GyroInfo;

template class BPSrcBasic<LazyImg>;
template class BPSrcBasic<LazySync>;
template class BPSrcBasic<LazyHwFence>;
template class BPSrcBasic<IMetadata*>;
template class BPSrcBasic<std::shared_ptr<GyroInfo>>;

template class BPDstBasic<LazyImg, BPSrcImg>;
template class BPDstBasic<LazySync, BPSrcSync>;
template class BPDstBasic<LazyHwFence, BPSrcFence>;
template class BPDstBasic<IMetadata*, BPSrcBasic<IMetadata*>>;
template class BPDstBasic<std::shared_ptr<GyroInfo>,
                          BPSrcBasic<std::shared_ptr<GyroInfo>>>;

template class BPSyncList<BPSrcSync>;
template class BPSyncList<BPDstSync>;
template class BPFenceList<BPSrcFence>;
template class BPFenceList<BPDstFence>;
}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

