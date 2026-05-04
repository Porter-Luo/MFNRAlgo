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

#ifndef FEATURE_CORE_FEATUREPIPE_CAPTURE_NODES_MDPNODE_H_
#define FEATURE_CORE_FEATUREPIPE_CAPTURE_NODES_MDPNODE_H_
//
#include <semaphore.h>
#include <map>
//
#include <memory>
#include <vector>
//
#include "mtkcam-core/utils/SImager/IImageTransform.h"
#include "mtkcam-interfaces/utils/hw/IFDContainer.h"
//
#include "CaptureFeatureNode.h"

#define NUM_MDP_BUFFER 3

using NSCam::NSImgStream::IImgStream;
using NSCam::NSImgStream::ImgParams;
using NSCam::NSImgStream::FrameParams;
using NSCam::NSImgStream::PortInfo;
using NSCam::NSImgStream::CropInfo;
using NSCam::NSImgStream::ImgExtraParam;
using NSCam::NSImgStream::ExtraParamStruct;
//
using mtk::ispcf::IHalISPAdapter;
using NSIspTuning::EStage_T;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSCapture {

class MDPNode : public CaptureFeatureNode {
 public:
  MDPNode(NodeID_T nid,
          const char* name,
          MINT32 policy = SCHED_NORMAL,
          MINT32 priority = DEFAULT_CAMTHREAD_PRIORITY);
  virtual ~MDPNode();
  MVOID setBufferPool(const std::shared_ptr<CaptureBufferPool>& pool);

 public:
  virtual MBOOL onData(DataID id, const RequestPtr& pRequest);

 public:
  virtual MERROR evaluate(NodeID_T nodeId,
                          CaptureFeatureInferenceData& rInference);

 protected:
  virtual MBOOL onInit();
  virtual MBOOL onUninit();
  virtual MBOOL onThreadStart();
  virtual MBOOL onThreadStop();
  virtual MBOOL onThreadLoop();

 private:
  MBOOL onRequestProcess(NodeID_T nodeId, RequestPtr&);
  MVOID onRequestFinish(NodeID_T nodeId, RequestPtr&);
  static MVOID onP2SuccessCallback(
    const std::shared_ptr<const ImgParams> rParams);

  struct BufferItem {
    mcam::IImageBuffer* mpImageBuffer = NULL;
    MUINT32 mTransform = 0;
    MRect mCrop = MRect(0, 0);
    MBOOL mIsMainImage = MFALSE;
    MINT32 mRound = 0;
    mcam::IImageBuffer* mpSourceBuffer = NULL;
    TypeID_T mTypeId = -1;
  };

  std::vector<BufferItem> mBufferItems;
  MVOID updateSensorCropRegion(RequestPtr& pRequest, MRect cropRegion);
  MBOOL getImgSys(const size_t index,
                  const mcam::IImageBuffer* srcBuf,
                  RequestPtr& pRequest,
                  std::shared_ptr<CaptureFeatureNodeRequest>& pNodeReq,
                  std::shared_ptr<IIBuffer>& tuningBufP2);

 private:
  struct RequestPack {
    RequestPtr mpRequest;
    NodeID_T mNodeId = NULL_NODE;
  };

  WaitQueue<RequestPack> mRequestPacks;

 private:
  class EnquePackage {
   public:
    Timer mTimer;
    std::shared_ptr<sem_t> mWait;

    EnquePackage()
        : mWait(nullptr) {}

    ~EnquePackage() {
      if (mWait)
        sem_destroy(mWait.get());
    }
  };
  std::map<MINT32, std::shared_ptr<IHalISPAdapter>> mIspHal;
  std::shared_ptr<IImgStream> mImgStream;
  std::shared_ptr<CaptureBufferPool> mpBufferPool;
  std::shared_ptr<IFDContainer> mpFdReader;
  MBOOL mDebugDump;
  MUINT32 mDebugDumpFilter;
  MBOOL mDebugDumpMDP;
};

}  // namespace NSCapture
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_CAPTURE_NODES_MDPNODE_H_
