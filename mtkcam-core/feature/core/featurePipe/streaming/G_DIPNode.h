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
 * MediaTek Inc. (C) 2019. All rights reserved.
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

#ifndef FEATURE_CORE_FEATUREPIPE_STREAMING_G_DIPNODE_H_
#define FEATURE_CORE_FEATUREPIPE_STREAMING_G_DIPNODE_H_

#include <memory>
#include <map>

#include "StreamingFeatureNode.h"
#include "P2Group.h"
#include "ImgStreamBase.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

class G_DIPEnqueData : public WatchDogData {
 public:
  G_DIPEnqueData() {}
  explicit G_DIPEnqueData(const RequestPtr& request) : mRequest(request) {}

 public:
  RequestPtr mRequest;
  P2GRes* mP2GRes = nullptr;
  std::shared_ptr<WaitNotifyCB> mNotifyCB;
  P2G::LazySyncList mOnFrameDone;
  P2G::LazySyncList mOnFrameDoneWait;
  mutable Timer mTimer;
  unsigned mHwEnqPackCnt = 0;
  bool mIsLastPack = false;
  bool mIsNdd = false;
};

class G_DIPNode : virtual public StreamingFeatureNode,
                  public G_NodeBase,
                  public ImgStreamBase<G_DIPEnqueData> {
 public:
  using EnqueData = G_DIPEnqueData;

 public:
  explicit G_DIPNode(const char* name, GID gid);
  virtual ~G_DIPNode();

 public:
  virtual MBOOL onData(DataID id, const P2GResData& data);
  virtual MBOOL onData(DataID id, const RequestPtr& request);

 protected:
  virtual MBOOL onInit();
  virtual MBOOL onUninit();
  virtual MBOOL onNodeStart();
  virtual MBOOL onNodeStop();
  virtual void processEnque(uint32_t index);

 protected:
  virtual MVOID callbackProcess(const EnqueData& data);
  virtual MVOID callbackProcess_Normal(const EnqueData& data);
  virtual MVOID callbackProcess_NDD(const EnqueData data);
  virtual MVOID onImgStreamBaseCB(
                const std::shared_ptr<const NSImgStream::ImgParams>& params,
                const EnqueData& request);

 private:
  MVOID initImgStream();
  MVOID uninitImgStream();
  MVOID handleResultData(const RequestPtr& request, const EnqueData& data);
  MVOID handleP2GData(const RequestPtr& request, EnqueData& data);

  MBOOL processDIP(uint32_t index);
  MVOID fillDIPRes(P2G::RunCtrl& runCtrl, const RequestPtr& request);
  MVOID runDIP(uint32_t index);

  MVOID enqueFeatureStream(
        const std::shared_ptr<NSImgStream::ImgParams>& params,
        EnqueData& data);

 private:
  void initReqRefCnt(uint32_t requestNo);
  uint32_t incReqRefCnt(uint32_t requestNo);
  uint32_t decReqRefCnt(uint32_t requestNo);

  std::mutex mLock;
  std::map<uint32_t, uint32_t> mReqRefCntMap;

 private:
  class WorkingData {
   public:
    WorkingData() {}

   public:
    EnqueData mEnqueData;
    P2G::RunCtrl mRunCtrl;
  };
  MVOID setWorkingData(uint32_t index);

 protected:
  std::shared_ptr<CTM::TaskQueue> mNddSerialQ;

 private:
  PPUtil::UserID mUser;
  DataQueue<P2GResData> mP2GResDatas;
  DataQueue<RequestPtr> mRequests;
  DataQueue<WorkingData> mWorkingDatas;
  std::shared_ptr<NSImgStream::IImgStream> mImgStream;
  std::shared_ptr<P2G::UtilResult> mPrevRes;
};

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_STREAMING_G_DIPNODE_H_
