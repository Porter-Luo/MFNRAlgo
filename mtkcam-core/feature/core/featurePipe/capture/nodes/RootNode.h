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
 * MediaTek Inc. (C) 2018. All rights reserved.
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

#ifndef FEATURE_CORE_FEATUREPIPE_CAPTURE_NODES_ROOTNODE_H_
#define FEATURE_CORE_FEATUREPIPE_CAPTURE_NODES_ROOTNODE_H_
//
#include <semaphore.h>
//
#include <map>
#include <memory>
#include <utility>
#include <vector>
//
#ifdef SUPPORT_BSS
// ALGORITHM
#include "MTKBss.h"
#include "mtkcam-interfaces/utils/hw/IFDContainer.h"
#endif

#include "CaptureFeatureNode.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSCapture {

class RootNode : public CaptureFeatureNode {
 public:
  RootNode(NodeID_T nid,
           const char* name,
           MINT32 policy = SCHED_NORMAL,
           MINT32 priority = DEFAULT_CAMTHREAD_PRIORITY);
  virtual ~RootNode();

 public:
  virtual MBOOL onData(DataID id, const RequestPtr& pRequest);
  virtual MBOOL onAbort(RequestPtr& data);
  virtual MERROR evaluate(NodeID_T nodeId,
                          CaptureFeatureInferenceData& rInference);

 protected:
  virtual MBOOL onInit();
  virtual MBOOL onThreadStart();
  virtual MBOOL onThreadLoop();
  virtual MBOOL onThreadStop();

  MBOOL onRequestProcess(RequestPtr&);
  MVOID onRequestFinish(const RequestPtr&);

 private:
#ifdef SUPPORT_BSS
  MBOOL doBss(std::vector<RequestPtr>& rvToDoRequests);
  // sync golden frame metadata to all the subframe
  MVOID syncGoldenFrameMeta(std::vector<RequestPtr>& rvOrderedRequests,
                            size_t i4SkipFrmCnt,
                            MetadataID_T metaId);
  // update the metadata which need to be in-order after crossing
  MVOID updateInOrderMetadata(RequestPtr pGoldenRequest,
                              RequestPtr pFirstPipelineRequest);
#endif
  MVOID reorder(std::vector<RequestPtr>& rvRequests,
                std::vector<RequestPtr>& rvOrderedRequests,
                size_t i4SkipFrmCnt);
  typedef std::pair<int, bool> Key;
  MVOID processWaitingRequests(Key key);

 private:
  mutable std::mutex mLock;
  std::condition_variable mWaitCondition;
  bool mbWait = false;
  WaitQueue<RequestPtr> mRequests;
  std::vector<RequestPtr> mvPendingRequests;
  std::vector<RequestPtr> mvRestoredRequests;
  std::vector<RequestPtr> mvBypassBSSRequest;

  class FDContainerWraper;
  UniquePtr<FDContainerWraper> mFDContainerWraperPtr;

  // data keep for bss waiting requests
  // std::pair<int, int> mGoldenInfo;  // (frame index, frame number)
  std::vector<std::pair<int, bool>> mBssOrdered;  // frame index
  struct BssWaitingList {
    std::vector<RequestPtr> mPendingRequests;
    std::future<void> mFuture;
    std::shared_ptr<sem_t> mWaitForBss = nullptr;
  };
  std::map<Key, BssWaitingList> mBssWaitingMap;
  mutable std::mutex mBssMapLock;

  MINT32 mDebugLevel;
  MINT32 mMfnrQueryIndex;
  MINT32 mMfnrDecisionIso;
  MINT32 mDebugDump;
  MINT32 mEnableBSSOrdering;
  MINT32 mDebugDrop;
  MINT32 mDebugLoadIn;
};

}  // namespace NSCapture
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_CAPTURE_NODES_ROOTNODE_H_
