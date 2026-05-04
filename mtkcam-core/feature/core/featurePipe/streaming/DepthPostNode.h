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

#ifndef FEATURE_CORE_FEATUREPIPE_STREAMING_DEPTHPOSTNODE_H_
#define FEATURE_CORE_FEATUREPIPE_STREAMING_DEPTHPOSTNODE_H_

#include <memory>
#include <vector>

#include "P2Group.h"
#include "ImgStreamBase.h"
#include "StreamingFeatureNode.h"
#include "MtkHeader.h"

#include "mtkcam-interfaces/feature/stereo/hal/stereo_size_provider.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h"
#include "mtkcam-interfaces/utils/ndd/INdd.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

class DepthPostEnqueData : public WatchDogData {
 public:
  RequestPtr mRequest;
  DepthImg mDepthOut;
};

class DepthPostNode : virtual public StreamingFeatureNode,
                      public G_NodeBase,
                      public ImgStreamBase<DepthPostEnqueData> {
 public:
  using EnqueData = DepthPostEnqueData;
 public:
  class DumpData {
   public:
    TuningUtils::eModule mModule;
    TuningUtils::eSensorId mSensorId;
    int mStage = -1;
    mcam::IImageBuffer* mBuffer = nullptr;
  };

  explicit DepthPostNode(const char* name, GID gid);
  virtual ~DepthPostNode();

 public:
  virtual MBOOL onData(DataID id, const DepthImgData& data);
  virtual MBOOL onData(DataID id, const WarpData& data);

 protected:
  virtual MBOOL onInit();
  virtual MBOOL onUninit();
  virtual MBOOL onThreadStart();
  virtual MBOOL onThreadStop();
  virtual MBOOL onThreadLoop();

 private:
  MVOID initImgStream();
  MVOID uninitImgStream();

  MVOID prepareBufferPool();

  ImgBuffer handleEISWMap(const DepthImgData& depthData,
                          const WarpData& warpData);
  MBOOL processInlineEISDepth(const DepthImgData& data,
                              const RequestPtr& request,
                              const ImgBuffer& warpMap);

  MVOID enqueFeatureStream(const NSImgStream::ImgParams& params,
                           const EnqueData& data);

  MVOID onImgStreamBaseCB(const NSImgStream::ImgParams& params,
                          const EnqueData& data);

  MVOID handleResultData(const RequestPtr& request,
                         const EnqueData& data);

  MVOID handleDump(const EnqueData& data,
                   const NSImgStream::ImgParams& params);
  MBOOL checkDumpIndex(MUINT32 index);
  MVOID dumpNDD(TuningUtils::eModule module,
                TuningUtils::eSensorId sensorId,
                int stage,
                mcam::IImageBuffer* pImgBuf,
                IMetadata* pInHalMeta);
  IMetadata* getInHalMeta(const RequestPtr& request);

  MVOID findInputBuffer(const NSImgStream::FrameParams& frame,
                        const NSImgStream::IMG_PORT& id,
                        IImageBuffer*& buf);
  MVOID findOutputBuffer(const NSImgStream::FrameParams& frame,
                         const NSImgStream::IMG_PORT& id,
                         IImageBuffer*& buf);

 private:
  DataQueue<DepthImgData> mDepthDatas;
  DataQueue<WarpData> mWarpDatas;

  // Dump buffer index
  MBOOL mDumpImgBuf;
  MUINT mDumpBufSize;
  MUINT mDumpStartIdx;

  MSize mWarpGridSize;
  MSize mDMBGImgSize;
  MSize mDepthImgSize;

  std::shared_ptr<FatImageBufferPool> mEisWMapPool = NULL;
  std::shared_ptr<FatImageBufferPool> mEisDepthImgPool = NULL;

  std::shared_ptr<NSImgStream::IImgStream> mImgStream;

  StereoHAL::ENUM_STEREO_SCENARIO mScenario;
};

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_STREAMING_DEPTHPOSTNODE_H_
