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

#ifndef FEATURE_CORE_FEATUREPIPE_VSDOF_WRAPPER_FRAMEBUILDER_H_
#define FEATURE_CORE_FEATUREPIPE_VSDOF_WRAPPER_FRAMEBUILDER_H_

#include <unordered_map>
#include <utility>
#include <vector>

#include "mtkcam-core/hw/imgstream/IImgStream.h"
#include "mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h"
#include "mtkcam-interfaces/def/common.h"
#include "feature/core/featurePipe/core/include/ImageBufferPool.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

class GeneratorBase {
 public:
  explicit GeneratorBase(const MUINT32& frameID,
                         const NSImgStream::IMG_SCENARIO_PATH& path,
                         const TuningUtils::FILE_DUMP_NAMING_HINT& hint);
  virtual ~GeneratorBase();

  MVOID addInput(const NSImgStream::IMG_PORT& portIdx);

  MVOID addOutput(const NSImgStream::IMG_PORT& portIdx,
                  const MINT32& transform = 0,
                  const MRect& cropRegion = MRect(MPoint(0, 0), MSize(0, 0)));

  MVOID addExtraParam(const NSImgStream::IMG_EXTRA_PARAM_ID& id,
                      const NSImgStream::ExtraParamStruct& param =
                          NSImgStream::ExtraParamStruct());

  MBOOL generate(NSImgStream::ImgParams& param);

 private:
  MVOID addCrop(const MRect& cropRegion, NSImgStream::CropInfo& cropInfo);
  MBOOL checkValid();

 private:
  const MUINT32 mFrameID;
  NSImgStream::FrameParams mFrame;
};

class FillerBase {
 public:
  explicit FillerBase(NSImgStream::ImgParams& param);
  virtual ~FillerBase();

  MVOID setInput(const MUINT32& frameID,
                 const NSImgStream::IMG_PORT& portIdx,
                 mcam::IImageBuffer* const pBuffer);

  MVOID setOutput(const MUINT32& frameID,
                  const NSImgStream::IMG_PORT& portIdx,
                  mcam::IImageBuffer* const pBuffer,
                  const MRect& cropRegion);

  MVOID setSRZInfo(const MUINT32& frameID,
                   const NSImgStream::SRZInfo& srzInfo);

  MVOID setFEInfo(const MUINT32& frameID,
                  const NSImgStream::FEInfo& feInfo);

  MVOID setFMInfo(const MUINT32& frameID,
                  const NSImgStream::FMInfo& fmInfo);

  MVOID setWPEInfo(const MUINT32& frameID,
                   mcam::IImageBuffer* const pBuffer,
                   const NSImgStream::WPE_MODE& mode);

  MBOOL validate();

 private:
  MVOID setCrop(const MRect& cropRegion, NSImgStream::CropInfo& cropInfo);
  MVOID setExtraParam(const MUINT32& frameID,
                      const NSImgStream::IMG_EXTRA_PARAM_ID& id,
                      const NSImgStream::ExtraParamStruct& param);

 private:
  MBOOL mSuccess = MTRUE;
  NSImgStream::ImgParams& mImgParam;
};

class FrameBuilder {
 public:
  using T_Param = NSImgStream::ImgParams;
  using T_Port = NSImgStream::IMG_PORT;
  using T_Extra = NSImgStream::IMG_EXTRA_PARAM_ID;
  using T_Buffer = mcam::IImageBuffer;

  class FrameConfig {
   public:
    MUINT32 mFrameID;
    NSImgStream::IMG_SCENARIO_PATH mScenPath;
    TuningUtils::FILE_DUMP_NAMING_HINT mDumpHint;
    std::vector<T_Port> mvIn;
    std::vector<T_Port> mvOut;
    std::vector<T_Extra> mvExtra;
  };

  class FrameRequest {
   public:
    MUINT32 mFrameID;
    std::unordered_map<T_Port, T_Buffer*> mInMap;
    std::unordered_map<T_Port, std::pair<T_Buffer*, MRect> > mOutMap;

    NSImgStream::SRZInfo mSRZInfo;
    NSImgStream::FEInfo mFEInfo;
    NSImgStream::FMInfo mFMInfo;
    std::pair<T_Buffer*, NSImgStream::WPE_MODE> mWPEInfo;
  };

  explicit FrameBuilder(const char* name);
  virtual ~FrameBuilder();

  // user must prepare FrameConfig in config level
  // FrameBuilder will fill config info into ImgParams for you
  // e.g., input/output port you want to use
  MBOOL configFrame(T_Param& param, const FrameConfig& config);

  // user must prepare FrameRequest in request level
  // FrameBuilder will fill request info into ImgParams for you
  // e.g., input/output port's buffer pointer
  MBOOL buildFrame(T_Param& param, const FrameRequest& request);

 private:
  const char* mUser;
};

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_VSDOF_WRAPPER_FRAMEBUILDER_H_
