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

#ifndef FEATURE_CORE_FEATUREPIPE_CAPTURE_CAPTUREFEATUREPLUGIN_H_
#define FEATURE_CORE_FEATUREPIPE_CAPTURE_CAPTUREFEATUREPLUGIN_H_

// Standard C header file
#include <memory>
#include <string>
#include <vector>
// Android system/core header file

// mtkcam custom header file

// mtkcam global header file

// Module header file
#include "mtkcam-interfaces/thirdparty/plugin/PipelinePlugin.h"
// Local header file
#include "CaptureFeatureRequest.h"
#include "buffer/CaptureBufferPool.h"

/*******************************************************************************
* Namespace start.
********************************************************************************/
namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSCapture {

class PluginHelper {
 public:
  static NSPipelinePlugin::BufferHandle::Ptr CreateBuffer(
      std::shared_ptr<CaptureFeatureNodeRequest> pNodeRequest,
      TypeID_T typeId, Direction dir);

  static NSPipelinePlugin::BufferHandle::Ptr CreateBuffer(
      std::shared_ptr<CaptureFeatureNodeRequest> pNodeRequest,
      TypeID_T typeId, Direction dir, MRect cropRegion);

  static NSPipelinePlugin::BufferHandle::Ptr CreateBuffer(
      std::shared_ptr<CaptureFeatureNodeRequest> pNodeRequest,
      BufferID_T bufId);

  static NSPipelinePlugin::MetadataHandle::Ptr CreateMetadata(
      std::shared_ptr<CaptureFeatureNodeRequest> pNodeRequest,
      MetadataID_T metaId);
};

/*******************************************************************************
* Class Define
*******************************************************************************/
/**
 * @brief implemented class of the NSPipelinePlugin::BufferHandle
 */
class PluginBufferHandle final : public NSPipelinePlugin::BufferHandle {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Instantiation.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  PluginBufferHandle(std::shared_ptr<CaptureFeatureNodeRequest> pNodeRequest,
                     BufferID_T bufId, MRect cropRegion = MRect());

  ~PluginBufferHandle();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  NSPipelinePlugin::BufferHandle Public Operators.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  mcam::IImageBuffer* acquire(MINT usage) override;

  std::vector<mcam::IImageBuffer*> acquireMulti(MINT usage) override;

  MVOID release() override;

  MVOID dump(std::ostream& os) const override;

  MUINT32 getImageTransform() const override;

  MRect getImageCropRegion() const override;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  PluginBufferHandle Private Data Members.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  std::weak_ptr<CaptureFeatureNodeRequest> mpNodeRequest;
  mcam::IImageBuffer* mpImageBuffer;
  std::vector<mcam::IImageBuffer*> mvpImageBuffer;
  BufferID_T mBufferId;
  MRect mCrop;
};

/**
 * @brief implemented class of the NSPipelinePlugin::BufferHandle
 */
class PluginSmartBufferHandle : public NSPipelinePlugin::BufferHandle {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  // Type Alias.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  using Ptr = std::shared_ptr<PluginSmartBufferHandle>;
  using OnReleasingCallback = std::function<MVOID(mcam::IImageBuffer*)>;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Static Public Operators.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  static std::shared_ptr<PluginSmartBufferHandle> createInstance(
      const char* name,
      MINT fmt,
      MINT32 sensorIdx,
      const mcam::IImageBuffer* pSrcImgBuf,
      const std::shared_ptr<CaptureBufferPool>& bufPool);

  static std::shared_ptr<PluginSmartBufferHandle> createInstance(
      const char* name,
      MINT fmt,
      MSize size,
      mcam::Dataspace color,
      const std::shared_ptr<CaptureBufferPool>& bufPool);


  static std::shared_ptr<PluginSmartBufferHandle> createInstance(
      const char* name,
      const std::shared_ptr<IIBuffer>& imgBuffer);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Public Instantiation.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  ~PluginSmartBufferHandle();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  NSPipelinePlugin::BufferHandle Public Operators.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  mcam::IImageBuffer* acquire(MINT usage) override;

  MVOID release() override;

  MVOID dump(std::ostream& os) const override;

  MUINT32 getImageTransform() const override;

  MRect getImageCropRegion() const override;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Public Operators.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  std::shared_ptr<IIBuffer> getSmartImageBuffer();

  MVOID setBufferInfo(const MUINT32& trans, const MRect& cropRegion);

  MVOID setOnReleasingCallback(OnReleasingCallback onReleasingCB);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Private Instantiation.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  explicit PluginSmartBufferHandle(const char* name,
                                   const std::shared_ptr<IIBuffer>& imgBuffer);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Private Data Members.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  std::string mName;
  std::shared_ptr<IIBuffer> mImgBuffer;
  MRect mCrop;
  MUINT32 mTrans;
  OnReleasingCallback mOnReleasingCallback;
};
using PluginSmartBufferHandlePtr = PluginSmartBufferHandle::Ptr;

/**
 * @brief implemented class of the NSPipelinePlugin::MetadataHandle
 */
class PluginMetadataHandle : public NSPipelinePlugin::MetadataHandle {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Instantiation.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  PluginMetadataHandle(std::shared_ptr<CaptureFeatureNodeRequest> pNodeRequest,
                       MetadataID_T metaId);

  ~PluginMetadataHandle();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  NSPipelinePlugin::MetadataHandle Public Operators.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  IMetadata* acquire() override;

  MVOID release() override;

  MVOID dump(std::ostream& os) const override;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  PluginMetadataHandle Private Data Members.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  std::weak_ptr<CaptureFeatureNodeRequest> mpNodeRequest;
  IMetadata* mpMetadata;
  MetadataID_T mMetaId;
};

}  // namespace NSCapture
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_CAPTURE_CAPTUREFEATUREPLUGIN_H_
