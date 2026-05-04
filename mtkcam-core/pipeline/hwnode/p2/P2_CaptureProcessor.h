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

#ifndef PIPELINE_HWNODE_P2_P2_CAPTUREPROCESSOR_H_
#define PIPELINE_HWNODE_P2_P2_CAPTUREPROCESSOR_H_

#include <condition_variable>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "mtkcam-interfaces/utils/std/ULog.h"
#include "P2_Processor.h"
#include "P2_Util.h"
//
#include "mtkcam-core/feature/featurePipe/ICaptureFeaturePipe.h"
// feature index for pipeline plugin
#include "mtkcam-interfaces/thirdparty/customer/customer_feature_type.h"
#include "mtkcam-interfaces/thirdparty/mtk/mtk_feature_type.h"

using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::ICaptureFeaturePipe;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::ICaptureFeatureRequest;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::RequestCallback;

namespace P2 {
class CaptureProcessor;
class CaptureRequestCallback : virtual public RequestCallback {
 public:
  explicit CaptureRequestCallback(CaptureProcessor*);

  virtual void onMetaResultAvailable(
      std::shared_ptr<ICaptureFeatureRequest> pCapRequest,
      IMetadata* partialMeta);
  virtual void onContinue(std::shared_ptr<ICaptureFeatureRequest> pCapRequest);
  virtual void onAborted(std::shared_ptr<ICaptureFeatureRequest> pCapRequest);
  virtual void onRestored(std::shared_ptr<ICaptureFeatureRequest> pCapRequest);
  virtual void onCompleted(std::shared_ptr<ICaptureFeatureRequest> pCapRequest,
                           NSCam::MERROR);
  virtual void onNotifyRelease(
      std::shared_ptr<ICaptureFeatureRequest> pCapRequest);
  virtual ~CaptureRequestCallback() {}

 private:
  CaptureProcessor* mpProcessor;
};

class CaptureProcessor
    : virtual public Processor<P2InitParam,
                               P2ConfigParam,
                               std::shared_ptr<P2FrameRequest>> {
  friend CaptureRequestCallback;
  typedef std::pair<int, bool> Key;

 public:
  CaptureProcessor();
  virtual ~CaptureProcessor();

 public:
  virtual MVOID notifyRelease(MINT32 requestNo,
                              MINT32 frameNo,
                              MBOOL isOutput = MFALSE);
  virtual MVOID releaseImage(std::shared_ptr<P2Request> pRequest, ID_IMG imgId);
  virtual MVOID releaseMeta(std::shared_ptr<P2Request> pRequest,
                            ID_META metaId);

 protected:
  virtual MBOOL onInit(const P2InitParam& param);
  virtual MVOID onUninit();
  virtual MVOID onThreadStart();
  virtual MVOID onThreadStop();
  virtual MBOOL onConfig(const P2ConfigParam& param);
  virtual MBOOL onEnque(const std::shared_ptr<P2FrameRequest>& request);
  virtual MVOID onNotifyFlush();
  virtual MVOID onWaitFlush();
  virtual std::string onGetStatus();
  virtual MVOID abortRequest(const MINT32 requestNo,
                             const Key requestKey);

 private:
  MVOID waitRequestDone();
  MVOID waitRequestAborted();
  MVOID reorderRequest(const vector<std::shared_ptr<P2Request>>& requests,
                       vector<std::shared_ptr<P2Request>>& reorderRequests);
  MBOOL validMultiframeChecking(
      const std::shared_ptr<P2Request>& pRequest,
      const bool needInResized,
      const bool needInCamsvQBin,
      const ILog log,
      const ID_IMG& prvYuvID);
  MVOID decideResizedYuvID(const MBOOL& isIspHidl, const MINT32& sensorId,
      ID_IMG& prvYuvID, ID_IMG& capYuvID);

 protected:
 private:
  struct RequestPair {
    std::shared_ptr<IP2Frame> mpP2Frame;
    std::shared_ptr<P2Request> mpDetachP2Request;
    std::shared_ptr<ICaptureFeatureRequest> mpCapRequest;
    MBOOL mAborting = MFALSE;
    MBOOL mRestored = MFALSE;
    MBOOL mDetached = MFALSE;
    MBOOL mIsEarlyBss = MFALSE;
    MINT32 mEarlyBssMainReq = -1;
    Key mInfoPair = Key(-1, 0);
  };

  struct LastReqestInfo {
    MINT32 mAbortingRequestNo = -1;
    MINT32 mLastRequestNo = -1;
    MINT32 mLastFrameCount = 0;
    MINT32 mLastFrameIndex = 0;
    MINT32 mLastMasterIndex = -1;
    MINT32 mLastSlaveIndex = -1;
    MINT32 mLastEarlyBssRequestNo = -1;
  };

  std::shared_ptr<RequestCallback> mpCallback;
  std::vector<RequestPair> mRequestPairs;
  std::map<Key, LastReqestInfo> mLastRequestInfos;

  mutable std::mutex mPairLock;
  std::condition_variable mPairCondition;

  ILog mLog;
  P2Info mP2Info;
  std::shared_ptr<ICaptureFeaturePipe> mpFeaturePipe;

  MINT32 mDebugDrop;
  ID_IMG mPrvYuvID = NO_IMG;
  ID_IMG mCapYuvID = NO_IMG;
};

}  // namespace P2

#endif  // PIPELINE_HWNODE_P2_P2_CAPTUREPROCESSOR_H_
