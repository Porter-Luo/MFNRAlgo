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

#ifndef FEATURE_CORE_FEATUREPIPE_CAPTURE_NODES_MULTIFRAMENODE_H_
#define FEATURE_CORE_FEATUREPIPE_CAPTURE_NODES_MULTIFRAMENODE_H_
//
#include <future>
#include <map>
#include <string>
#include <vector>
//
#include "mtkcam-interfaces/thirdparty/plugin/PipelinePlugin.h"
#include "mtkcam-interfaces/thirdparty/plugin/PipelinePluginType.h"
//
#include "CaptureFeatureNode.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSCapture {

class MultiFrameNode : public CaptureFeatureNode {
 public:
  MultiFrameNode(NodeID_T nid,
                 const char* name,
                 MINT32 policy = SCHED_NORMAL,
                 MINT32 priority = DEFAULT_CAMTHREAD_PRIORITY);
  virtual ~MultiFrameNode();

 public:
  typedef NSCam::NSPipelinePlugin::MultiFramePlugin::Request::Ptr
      PluginRequestPtr;

  virtual MBOOL onData(DataID id, const RequestPtr& pRequest);
  virtual MBOOL onAbort(RequestPtr& data);
  virtual MERROR evaluate(NodeID_T nodeId,
                          CaptureFeatureInferenceData& rInference);
  virtual RequestPtr findRequest(PluginRequestPtr&);
  virtual RequestPtr findRequest(MINT32 iReqNo, MINT32 iFrameIdx);
  virtual MVOID onRequestFinish(RequestPtr&);
  virtual MVOID onNextCapture(PluginRequestPtr&);
  virtual std::string getStatus(std::string& strDispatch);
  virtual bool onConfigMainFrame(PluginRequestPtr&);

 protected:
  virtual MBOOL onInit();
  virtual MBOOL onUninit();
  virtual MBOOL onThreadStart();
  virtual MBOOL onThreadStop();
  virtual MBOOL onThreadLoop();
  virtual MVOID onFlush();

  virtual MBOOL onRequestProcess(RequestPtr&);

 private:
  typedef NSCam::NSPipelinePlugin::MultiFramePlugin MultiFramePlugin;
  typedef NSCam::NSPipelinePlugin::MultiFramePlugin::IProvider::Ptr ProviderPtr;
  typedef NSCam::NSPipelinePlugin::MultiFramePlugin::IInterface::Ptr
      InterfacePtr;
  typedef NSCam::NSPipelinePlugin::MultiFramePlugin::Selection Selection;
  typedef NSCam::NSPipelinePlugin::MultiFramePlugin::RequestCallback::Ptr
      RequestCallbackPtr;
  typedef std::future<void> InitT;
  typedef std::map<FeatureID_T, InitT> InitMapT;

  MVOID abortRequest(RequestPtr&, ProviderPtr);
  MVOID updateSelInfo(Selection& sel, CaptureFeatureInferenceData& rInference);
  MRect getBufCropRegion(RequestPtr& pRequest, TypeID_T typeId);


  struct RequestPair {
    RequestPtr mpCapRequest;
    PluginRequestPtr mpPlgRequest;
    ProviderPtr mpPlgProvider;
  };

  MultiFramePlugin::Ptr mPlugin;
  std::map<FeatureID_T, ProviderPtr> mProviderMap;
  RequestCallbackPtr mpCallback;
  InitMapT mInitMap;
  std::bitset<64> mInitFeatures;

  WaitQueue<RequestPtr> mRequests;
  std::vector<RequestPair> mRequestPairs;

  MINT32 mAbortingRequestNo;

  mutable std::mutex mPairLock;
  mutable std::mutex mOperLock;
};

}  // namespace NSCapture
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_CAPTURE_NODES_MULTIFRAMENODE_H_
