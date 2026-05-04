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

#ifndef FEATURE_CORE_FEATUREPIPE_VSDOF_WRAPPER_ISPPARAMBUILDER_H_
#define FEATURE_CORE_FEATUREPIPE_VSDOF_WRAPPER_ISPPARAMBUILDER_H_

#include <vector>

#include "mtkcam-core/hw/imgstream/IImgStream.h"
#include "mtkcam-interfaces/def/common.h"
#include "mtkcam-interfaces/isphal/IHalISPAdapter.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"
#include "feature/core/featurePipe/core/include/ImageBufferPool.h"

#include "feature/core/featurePipe/vsdof/wrapper/SensorContext.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

class ISPParamBuilder {
 public:
  explicit ISPParamBuilder(const char* name);
  virtual ~ISPParamBuilder();

  // User MUST call FrameBuilder::buildFrame() to set in/out
  // IMAGE buffer pointer before calling buildISPParam()
  // ISPParamBuilder will query meta tuning from ISPHal, and
  // fill tuning port, tuning buffer pointer into FrameParams
  // for you (you DON"T need to insert METAI in FrameBuilder)
  MBOOL buildISPParam(
              NSImgStream::FrameParams& frame,
              const SensorContextPtr& pContext,
              const MUINT32& stageID,
              const MUINT32& actionID,
              IMetadata* const pHalIn,
              IMetadata* const pHalOut,
              IMetadata* const pAppIn,
              IMetadata* const pAppOut,
              mcam::IImageBuffer* const pTunBuf);

 private:
  mtk::isphal::size toIspHalSize(const MSize size);
  mtk::isphal::size toIspHalSize(const NSImgStream::CropInfo cropInfo);
  mtk::isphal::Buffer toIspHalBuffer(const mcam::IImageBuffer* pImgBuf,
                                     const bool needVA);
  mtk::isphal::ImageBuffer toIspHalImageBuffer(
    const mcam::IImageBuffer* pImgBuf);

 private:
  const char* mUser;
};

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_VSDOF_WRAPPER_ISPPARAMBUILDER_H_
