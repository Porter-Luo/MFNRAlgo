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

#ifndef FEATURE_CORE_FEATUREPIPE_VSDOF_WRAPPER_BOKEHWRAPPER_H_
#define FEATURE_CORE_FEATUREPIPE_VSDOF_WRAPPER_BOKEHWRAPPER_H_

#include <memory>
#include <unordered_map>

#include "mtkcam-core/feature/vsdof/wrapper/IBokehWrapper.h"
#include "mtkcam-core/hw/imgstream/IImgStream.h"
#include "feature/core/featurePipe/core/include/ImageBufferPool.h"

#include "feature/core/featurePipe/vsdof/wrapper/FrameBuilder.h"
#include "feature/core/featurePipe/vsdof/wrapper/ISPParamBuilder.h"
#include "feature/core/featurePipe/vsdof/wrapper/SensorContext.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

class BokehEnqueData : public BokehEnqueData_Base {
 public:
  // record
  mcam::IImageBuffer* mRecordOut = nullptr;
  // debug ink
  mcam::IImageBuffer* mDebugImg = nullptr;
  mcam::IImageBuffer* mRzDebugImg = nullptr;
  // vss
  mcam::IImageBuffer* mBokYuv = nullptr;
  mcam::IImageBuffer* mVssBokYuv = nullptr;
};
using EnqueDataPtr = std::shared_ptr<BokehEnqueData>;

class BokehWrapper : public IBokehWrapper {
 public:
  class BokehEnquePack {
   public:
    MVOID* mTag = nullptr;
    EnqueDataPtr mData = nullptr;
    ImgBuffer mTuningImg = nullptr;
  };

  explicit BokehWrapper(const UsageHint& hint);
  virtual ~BokehWrapper();

  MBOOL enque(const BokehEnqueData_Base& data) override;

 private:
  using T_Param = NSImgStream::ImgParams;

  // init
  MVOID initWrapper();
  MVOID initImgStream();
  MVOID initISPHal();
  MVOID initBufferPool();
  MVOID initFrameBuilder();

  // prepare frame template in config level
  MBOOL prepareGeneralFrame();
  MBOOL prepareVssFrame();
  MBOOL prepareDebugInkFrame();

  // imgStream buffer optimization
  static MVOID allocateCB(const mcam::IImageBuffer* img,
                          const PoolConfig::CBParam& cbParam);
  static MVOID releaseCB(const mcam::IImageBuffer* img,
                         const PoolConfig::CBParam& cbParam);

  // utility
  MBOOL isCustomZone() const;
  MBOOL isStereoRecord() const;
  MBOOL checkValidEnqueData(const BokehEnqueData_Base& data);

  // build frame in request level
  bool buildGeneralFrame(T_Param& imgParam, BokehEnquePack& pack);

  // imgStream
  bool enqueFeatureStream(std::shared_ptr<T_Param>& param,
                          const BokehEnquePack& pack);
  static void onImgStreamCB(const std::shared_ptr<const T_Param> param);

  // uninit
  MVOID uninitWrapper();
  MVOID uninitImgStream();
  MVOID uninitISPHal();
  MVOID uninitBufferPool();
  MVOID uninitFrameBuilder();

 private:
  const UsageHint mUsageHint;
  const char* mUser;
  const IBokehWrapper::eBokehMode mMode;

  // frame config
  T_Param mGeneralParam;

  std::shared_ptr<NSImgStream::IImgStream> mImgStream;
  SensorContextMap mSensorContextMap;
  std::shared_ptr<ImageBufferPool> mTuningPool = nullptr;
  std::shared_ptr<FrameBuilder> mFrameBuilder;
  std::shared_ptr<ISPParamBuilder> mISPParamBuilder;
  std::unordered_map<MUINT32, BokehEnquePack> mEnquePack;
  std::mutex mLock;
};

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_VSDOF_WRAPPER_BOKEHWRAPPER_H_
