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

#define LOG_TAG "DepthMapPipe/FrameBuilder"

#include "feature/core/featurePipe/vsdof/wrapper/FrameBuilder.h"
#include "feature/core/featurePipe/vsdof/wrapper/Log.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

GeneratorBase::GeneratorBase(const MUINT32& frameID,
                             const NSImgStream::IMG_SCENARIO_PATH& path,
                             const TuningUtils::FILE_DUMP_NAMING_HINT& hint)
    : mFrameID(frameID) {
  TRACE_FUNC_ENTER();
  mFrame.mScenPath = path;
  TRACE_FUNC_EXIT();
}

GeneratorBase::~GeneratorBase() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

MVOID GeneratorBase::addInput(const NSImgStream::IMG_PORT& portIdx) {
  TRACE_FUNC_ENTER();
  NSImgStream::PortInfo in;
  in.mPortIdx = portIdx;
  in.mBuffer = NULL;
  mFrame.mvIn.emplace_back(in);
  TRACE_FUNC_EXIT();
}

MVOID GeneratorBase::addOutput(const NSImgStream::IMG_PORT& portIdx,
                               const MINT32& transform,
                               const MRect& cropRegion) {
  TRACE_FUNC_ENTER();
  NSImgStream::PortInfo out;
  out.mPortIdx = portIdx;
  out.mTransform = transform;
  out.mBuffer = NULL;
  addCrop(cropRegion, out.mSrcCrop);
  mFrame.mvOut.emplace_back(out);
  TRACE_FUNC_EXIT();
}

MVOID GeneratorBase::addExtraParam(const NSImgStream::IMG_EXTRA_PARAM_ID& id,
                                   const NSImgStream::ExtraParamStruct& param) {
  TRACE_FUNC_ENTER();
  NSImgStream::ImgExtraParam extra;
  extra.mID = id;
  extra.mData = param;
  mFrame.mvExtraParam.emplace_back(extra);
  TRACE_FUNC_EXIT();
}

MBOOL GeneratorBase::generate(NSImgStream::ImgParams& imgParam) {
  TRACE_FUNC_ENTER();
  MBOOL ret = MTRUE;
  if (checkValid()) {
    imgParam.mvFrameParams.emplace_back(mFrame);
  } else {
    ret = MFALSE;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

MVOID GeneratorBase::addCrop(const MRect& cropRegion,
                             NSImgStream::CropInfo& cropInfo) {
  TRACE_FUNC_ENTER();
  cropInfo.CropX = cropRegion.p.x;
  cropInfo.CropY = cropRegion.p.y;
  cropInfo.CropW = cropRegion.s.w;
  cropInfo.CropH = cropRegion.s.h;
  TRACE_FUNC_EXIT();
}

MBOOL GeneratorBase::checkValid() {
  TRACE_FUNC_ENTER();
  MBOOL ret = MTRUE;
  // check in/out size
  if ((mFrame.mvIn.size() == 0 && mFrame.mvOut.size() != 0) ||
      (mFrame.mvIn.size() != 0 && mFrame.mvOut.size() == 0)) {
    CAM_ULOGME("FrameID:%u In/Out buffer size is not consistent, "
               "in:%zu out:%zu",
               mFrameID, mFrame.mvIn.size(), mFrame.mvOut.size());
    ret = MFALSE;
  }
  // check duplicated input port
  for (const auto& portInfo : mFrame.mvIn) {
    bool bSuccess = true;
    int count = 0;
    for (const auto& chkPortInfo : mFrame.mvIn) {
      if (portInfo.mPortIdx == chkPortInfo.mPortIdx)
        count++;

      if (count > 1) {
        bSuccess = false;
        CAM_ULOGME("FrameID=%u, Duplicated mvIn portID:%d!!",
                    mFrameID, chkPortInfo.mPortIdx);
        break;
      }
    }
    if (!bSuccess) {
      ret = MFALSE;
    }
  }
  // check duplicated output port
  for (const auto& portInfo : mFrame.mvOut) {
    bool bSuccess = true;
    int count = 0;
    for (const auto& chkPortInfo : mFrame.mvOut) {
      if (portInfo.mPortIdx == chkPortInfo.mPortIdx)
        count++;

      if (count > 1) {
        bSuccess = false;
        CAM_ULOGME("FrameID=%u, Duplicated mvOut portID:%d!!",
                    mFrameID, chkPortInfo.mPortIdx);
        break;
      }
    }
    if (!bSuccess) {
      ret = MFALSE;
    }
  }
  TRACE_FUNC_EXIT();
  return ret;
}

FillerBase::FillerBase(NSImgStream::ImgParams& param)
  : mImgParam(param) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

FillerBase::~FillerBase() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

MVOID FillerBase::setInput(const MUINT32& frameID,
                           const NSImgStream::IMG_PORT& portIdx,
                           mcam::IImageBuffer* const pBuffer) {
  TRACE_FUNC_ENTER();
  NSImgStream::FrameParams& frame = mImgParam.mvFrameParams.at(frameID);
  MBOOL bFound = MFALSE;
  for (NSImgStream::PortInfo& portInfo : frame.mvIn) {
    if (portInfo.mPortIdx == portIdx) {
      portInfo.mBuffer = pBuffer->getPtr();
      bFound = MTRUE;
      break;
    }
  }
  if (!bFound) {
    CAM_ULOGME("Error, cannot find the mvIn to set buffer, "
               "frameID=%u portID=%d ", frameID, portIdx);
    mSuccess = MFALSE;
  }
  TRACE_FUNC_EXIT();
}

MVOID FillerBase::setOutput(const MUINT32& frameID,
                            const NSImgStream::IMG_PORT& portIdx,
                            mcam::IImageBuffer* const pBuffer,
                            const MRect& cropRegion) {
  TRACE_FUNC_ENTER();
  NSImgStream::FrameParams& frame = mImgParam.mvFrameParams.at(frameID);
  MBOOL bFound = MFALSE;
  for (NSImgStream::PortInfo& portInfo : frame.mvOut) {
    if (portInfo.mPortIdx == portIdx) {
      portInfo.mBuffer = pBuffer->getPtr();
      setCrop(cropRegion, portInfo.mSrcCrop);
      bFound = MTRUE;
      break;
    }
  }
  if (!bFound) {
    CAM_ULOGME("Error, cannot find the mvOut to set buffer, "
               "frameID=%u portID=%d ", frameID, portIdx);
    mSuccess = MFALSE;
  }
  TRACE_FUNC_EXIT();
}

MVOID FillerBase::setSRZInfo(const MUINT32& frameID,
                             const NSImgStream::SRZInfo& srzInfo) {
  TRACE_FUNC_ENTER();
  NSImgStream::ExtraParamStruct extra;
  extra.mSRZInfo.srzId = srzInfo.srzId;
  extra.mSRZInfo.in_w = srzInfo.in_w;
  extra.mSRZInfo.in_h = srzInfo.in_h;
  extra.mSRZInfo.out_w = srzInfo.out_w;
  extra.mSRZInfo.out_h = srzInfo.out_h;
  extra.mSRZInfo.crop_x = srzInfo.crop_x;
  extra.mSRZInfo.crop_y = srzInfo.crop_y;
  extra.mSRZInfo.crop_floatX = srzInfo.crop_floatX;
  extra.mSRZInfo.crop_floatY = srzInfo.crop_floatY;
  extra.mSRZInfo.crop_w = srzInfo.crop_w;
  extra.mSRZInfo.crop_h = srzInfo.crop_h;
  setExtraParam(frameID, NSImgStream::IMG_EXTRA_PARAM_ID_SRZ_INFO, extra);
  TRACE_FUNC_EXIT();
}

MVOID FillerBase::setFEInfo(const MUINT32& frameID,
                            const NSImgStream::FEInfo& feInfo) {
  TRACE_FUNC_ENTER();
  NSImgStream::ExtraParamStruct extra;
  extra.mFEInfo.mFETH_C = feInfo.mFETH_C;
  extra.mFEInfo.mFETH_G = feInfo.mFETH_G;
  extra.mFEInfo.mFEFLT_EN = feInfo.mFEFLT_EN;
  extra.mFEInfo.mFEPARAM = feInfo.mFEPARAM;
  extra.mFEInfo.mFEMODE = feInfo.mFEMODE;
  extra.mFEInfo.mFEYIDX = feInfo.mFEYIDX;
  extra.mFEInfo.mFEXIDX = feInfo.mFEXIDX;
  extra.mFEInfo.mFESTART_X = feInfo.mFESTART_X;
  extra.mFEInfo.mFESTART_Y = feInfo.mFESTART_Y;
  extra.mFEInfo.mFEIN_HT = feInfo.mFEIN_HT;
  extra.mFEInfo.mFEIN_WD = feInfo.mFEIN_WD;
  setExtraParam(frameID, NSImgStream::IMG_EXTRA_PARAM_ID_FE_INFO, extra);
  TRACE_FUNC_EXIT();
}

MVOID FillerBase::setFMInfo(const MUINT32& frameID,
                            const NSImgStream::FMInfo& fmInfo) {
  TRACE_FUNC_ENTER();
  NSImgStream::ExtraParamStruct extra;
  extra.mFMInfo.mFMHEIGHT = fmInfo.mFMHEIGHT;
  extra.mFMInfo.mFMWIDTH = fmInfo.mFMWIDTH;
  extra.mFMInfo.mFMSR_TYPE = fmInfo.mFMSR_TYPE;
  extra.mFMInfo.mFMOFFSET_X = fmInfo.mFMOFFSET_X;
  extra.mFMInfo.mFMOFFSET_Y = fmInfo.mFMOFFSET_Y;
  extra.mFMInfo.mFMRES_TH = fmInfo.mFMRES_TH;
  extra.mFMInfo.mFMSAD_TH = fmInfo.mFMSAD_TH;
  extra.mFMInfo.mFMMIN_RATIO = fmInfo.mFMMIN_RATIO;
  setExtraParam(frameID, NSImgStream::IMG_EXTRA_PARAM_ID_FM_INFO, extra);
  TRACE_FUNC_EXIT();
}

MVOID FillerBase::setWPEInfo(const MUINT32& frameID,
                             mcam::IImageBuffer* const pBuffer,
                             const NSImgStream::WPE_MODE& mode) {
  TRACE_FUNC_ENTER();
  (void)pBuffer;
  NSImgStream::WPEInfo wpeInfo;
  wpeInfo.vgen_out = {0};
  wpeInfo.wpe_mode = mode;
  wpeInfo.extra_feature_index = NSImgStream::EWPE_NONE;
  wpeInfo.tbl_sel_v = NSImgStream::PSP_TABLE_DEFAULT;
  wpeInfo.tbl_sel_h = NSImgStream::PSP_TABLE_DEFAULT;
  setExtraParam(frameID, NSImgStream::IMG_EXTRA_PARAM_ID_WPE_INFO,
                NSImgStream::ExtraParamStruct{.mWPEInfo = wpeInfo});
  TRACE_FUNC_EXIT();
}

MBOOL FillerBase::validate() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mSuccess;
}

MVOID FillerBase::setCrop(const MRect& cropRegion,
                          NSImgStream::CropInfo& cropInfo) {
  TRACE_FUNC_ENTER();
  cropInfo.CropX = cropRegion.p.x;
  cropInfo.CropY = cropRegion.p.y;
  cropInfo.CropW = cropRegion.s.w;
  cropInfo.CropH = cropRegion.s.h;
  TRACE_FUNC_EXIT();
}

MVOID FillerBase::setExtraParam(const MUINT32& frameID,
                                const NSImgStream::IMG_EXTRA_PARAM_ID& id,
                                const NSImgStream::ExtraParamStruct& param) {
  TRACE_FUNC_ENTER();
  NSImgStream::FrameParams& frame = mImgParam.mvFrameParams.at(frameID);
  for (NSImgStream::ImgExtraParam& extra : frame.mvExtraParam) {
    if (extra.mID == id) {
      extra.mData = param;
      break;
    }
  }
  TRACE_FUNC_EXIT();
}

FrameBuilder::FrameBuilder(const char* name) : mUser(name) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

FrameBuilder::~FrameBuilder() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

MBOOL FrameBuilder::configFrame(T_Param& param, const FrameConfig& config) {
  TRACE_FUNC_ENTER();
  // must config the correct frameID and scenario path
  GeneratorBase generator(config.mFrameID,
                          config.mScenPath,
                          config.mDumpHint);
  // config input
  for (const auto& portIdx : config.mvIn) {
    generator.addInput(portIdx);
  }
  // config output
  for (const auto& portIdx : config.mvOut) {
    generator.addOutput(portIdx);
  }
  // config extra param
  for (const auto& extraIdx : config.mvExtra) {
    generator.addExtraParam(extraIdx);
  }
  TRACE_FUNC_EXIT();
  return generator.generate(param);
}

MBOOL FrameBuilder::buildFrame(T_Param& param, const FrameRequest& request) {
  TRACE_FUNC_ENTER();
  MBOOL ret = MTRUE;
  FillerBase filler(param);
  const MUINT32 frameID = request.mFrameID;
  // set input
  for (const auto& it : request.mInMap) {
    filler.setInput(frameID, it.first, it.second);
  }
  // set output
  for (const auto& it : request.mOutMap) {
    filler.setOutput(frameID, it.first, it.second.first, it.second.second);
  }
  // set extra param
  auto& frame = param.mvFrameParams.at(frameID);
  for (const auto& it : frame.mvExtraParam) {
    switch (it.mID) {
      case NSImgStream::IMG_EXTRA_PARAM_ID_SRZ_INFO:
        filler.setSRZInfo(frameID, request.mSRZInfo);
        break;
      case NSImgStream::IMG_EXTRA_PARAM_ID_FE_INFO:
        filler.setFEInfo(frameID, request.mFEInfo);
        break;
      case NSImgStream::IMG_EXTRA_PARAM_ID_FM_INFO:
        filler.setFMInfo(frameID, request.mFMInfo);
        break;
      case NSImgStream::IMG_EXTRA_PARAM_ID_WPE_INFO:
        filler.setWPEInfo(frameID, request.mWPEInfo.first,
                                   request.mWPEInfo.second);
        break;
      default:
        CAM_ULOGME("not supported ExtraParamID:%d FrameID:%u",
                   it.mID, frameID);
        ret = MFALSE;
        break;
    }
  }
  TRACE_FUNC_EXIT();
  return ret;
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
