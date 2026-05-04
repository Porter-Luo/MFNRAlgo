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

#define LOG_TAG "DepthMapPipe/DepthMapPipeUtils"

#include "6.0/DepthMapPipeUtils.h"

#include <stdio.h>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "./stdarg.h"
#include "mtkcam-interfaces/feature/eis/eis_ext.h"
#include "mtkcam-interfaces/feature/lmv/lmv_ext.h"
#include "mtkcam-interfaces/feature/stereo/pipe/IDepthMapPipe.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/ndd/INdd.h"

#include "6.0/utils/Log.h"
#include "6.0/DepthMapRequest.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

using NSImgStream::CropInfo;
using NSImgStream::ExtraParamStruct;
using NSImgStream::FrameParams;
using NSImgStream::ImgExtraParam;
using NSImgStream::ImgParams;
using NSImgStream::PortInfo;
using NSImgStream::WPEInfo;
using StereoHAL::StereoArea;

Generator::Generator(MUINT32 frameID,
                     NSImgStream::IMG_SCENARIO_PATH scenPath)
    : miFrameID(frameID) {
  TRACE_FUNC_ENTER();
  mPass2EnqueFrame.mScenPath = scenPath;
  TRACE_FUNC_EXIT();
}

MVOID Generator::addCrop(const MRect& cropRegion, CropInfo& cropInfo) {
  TRACE_FUNC_ENTER();
  cropInfo.CropX = cropRegion.p.x;
  cropInfo.CropY = cropRegion.p.y;
  cropInfo.CropW = cropRegion.s.w;
  cropInfo.CropH = cropRegion.s.h;
  TRACE_FUNC_EXIT();
}

MVOID Generator::addInput(NSImgStream::IMG_PORT portIdx) {
  TRACE_FUNC_ENTER();
  PortInfo in;
  in.mPortIdx = portIdx;
  in.mBuffer = NULL;
  mPass2EnqueFrame.mvIn.emplace_back(in);
  TRACE_FUNC_EXIT();
}

MVOID Generator::addOutput(NSImgStream::IMG_PORT portIdx,
                           MINT32 transform,
                           const MRect& cropRegion) {
  TRACE_FUNC_ENTER();
  PortInfo out;
  out.mPortIdx = portIdx;
  out.mTransform = transform;
  out.mBuffer = NULL;
  this->addCrop(cropRegion, out.mSrcCrop);
  mPass2EnqueFrame.mvOut.emplace_back(out);
  TRACE_FUNC_EXIT();
}

MVOID Generator::addExtraParam(NSImgStream::IMG_EXTRA_PARAM_ID id,
                               const ExtraParamStruct& param) {
  ImgExtraParam extra;
  TRACE_FUNC_ENTER();
  extra.mID = id;
  extra.mData = param;
  mPass2EnqueFrame.mvExtraParam.emplace_back(extra);
  TRACE_FUNC_EXIT();
}

MBOOL Generator::generate(ImgParams& rImgParam) {
  TRACE_FUNC_ENTER();
  MBOOL ret = MTRUE;
  if (checkValid()) {
    rImgParam.mvFrameParams.emplace_back(mPass2EnqueFrame);
  } else {
    ret = MFALSE;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL Generator::checkValid() {
  TRACE_FUNC_ENTER();
  bool bAllSuccess = MTRUE;

  // check in/out size
  if ((mPass2EnqueFrame.mvIn.size() == 0 &&
       mPass2EnqueFrame.mvOut.size() != 0) ||
      (mPass2EnqueFrame.mvIn.size() != 0 &&
       mPass2EnqueFrame.mvOut.size() == 0)) {
    VSDOF_LOGE("FrameID:%d In/Out buffer size is not consistent, "
               "in:%lu out:%lu",
               miFrameID, mPass2EnqueFrame.mvIn.size(),
               mPass2EnqueFrame.mvOut.size());
    bAllSuccess = MFALSE;
  }

  // check duplicated input port
  for (const PortInfo& portInfo : mPass2EnqueFrame.mvIn) {
    bool bSuccess = MTRUE;
    int count = 0;
    for (const PortInfo& chkPortInfo : mPass2EnqueFrame.mvIn) {
      if (portInfo.mPortIdx == chkPortInfo.mPortIdx)
        count++;

      if (count > 1) {
        bSuccess = MFALSE;
        VSDOF_LOGE("FrameID=%d, Duplicated mvIn portID:%d!!", miFrameID,
                chkPortInfo.mPortIdx);
        break;
      }
    }
    if (!bSuccess) {
      bAllSuccess = MFALSE;
    }
  }

  // check duplicated output port
  for (const PortInfo& portInfo : mPass2EnqueFrame.mvOut) {
    bool bSuccess = MTRUE;
    int count = 0;
    for (const PortInfo& chkPortInfo : mPass2EnqueFrame.mvOut) {
      if (portInfo.mPortIdx == chkPortInfo.mPortIdx)
        count++;

      if (count > 1) {
        bSuccess = MFALSE;
        VSDOF_LOGE("FrameID=%d, Duplicated mvOut portID:%d!!", miFrameID,
                chkPortInfo.mPortIdx);
        break;
      }
    }
    if (!bSuccess) {
      bAllSuccess = MFALSE;
    }
  }
  TRACE_FUNC_EXIT();
  return bAllSuccess;
}

Filler::Filler(DepthMapPipeNodeID nodeId,
               ImgParams& target,
               const RequestPtr& rReq)
    : mTargetImgParam(target), mNodeID(nodeId), mbSuccess(MTRUE) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

MVOID Filler::delInput(MUINT frameID, NSImgStream::IMG_PORT portIdx) {
  TRACE_FUNC_ENTER();
  FrameParams& frameParam = mTargetImgParam.mvFrameParams.at(frameID);
  std::vector<PortInfo>& vIn = frameParam.mvIn;
  // delete input
  for (auto i = vIn.begin(); i != vIn.end(); i++) {
    if ((*i).mPortIdx == portIdx) {
      vIn.erase(i);
      break;
    }
  }
  TRACE_FUNC_EXIT();
}

MVOID Filler::delOutput(MUINT frameID, NSImgStream::IMG_PORT portIdx) {
  TRACE_FUNC_ENTER();
  FrameParams& frameParam = mTargetImgParam.mvFrameParams.at(frameID);
  std::vector<PortInfo>& vOut = frameParam.mvOut;
  // delete output
  for (auto i = vOut.begin(); i != vOut.end(); i++) {
    if ((*i).mPortIdx == portIdx) {
      vOut.erase(i);
      break;
    }
  }
  TRACE_FUNC_EXIT();
}

MVOID Filler::setInput(MUINT frameID,
                       NSImgStream::IMG_PORT portIdx,
                       mcam::IImageBuffer* pImgBuf) {
  TRACE_FUNC_ENTER();
  FrameParams& frameParam = mTargetImgParam.mvFrameParams.at(frameID);

  MBOOL bFound = MFALSE;
  for (PortInfo& portInfo : frameParam.mvIn) {
    if (portInfo.mPortIdx == portIdx) {
      portInfo.mBuffer = pImgBuf->getPtr();
      bFound = MTRUE;
      break;
    }
  }

  if (!bFound) {
    VSDOF_LOGE("Error, cannot find the mvIn to set buffer, "
               "frameID=%d portID=%d ", frameID, portIdx);
    mbSuccess = MFALSE;
  }
  TRACE_FUNC_EXIT();
}

MVOID Filler::setInput(MUINT frameID,
                       NSImgStream::IMG_PORT portIdx,
                       mcam::IImageBuffer* pImgBuf,
                       const MRect& cropRegion) {
  TRACE_FUNC_ENTER();
  FrameParams& frameParam = mTargetImgParam.mvFrameParams.at(frameID);

  MBOOL bFound = MFALSE;
  for (PortInfo& portInfo : frameParam.mvIn) {
    if (portInfo.mPortIdx == portIdx) {
      portInfo.mBuffer = pImgBuf->getPtr();
      this->setCrop(cropRegion, portInfo.mSrcCrop);
      bFound = MTRUE;
      break;
    }
  }

  if (!bFound) {
    VSDOF_LOGE("Error, cannot find the mvIn to set buffer and crop, "
               "frameID=%d portID=%d ", frameID, portIdx);
    mbSuccess = MFALSE;
  }
  TRACE_FUNC_EXIT();
}

MVOID Filler::setOutput(MUINT frameID,
                        NSImgStream::IMG_PORT portIdx,
                        mcam::IImageBuffer* pImgBuf,
                        const MRect& cropRegion,
                        const int32_t& transform) {
  TRACE_FUNC_ENTER();
  FrameParams& frameParam = mTargetImgParam.mvFrameParams.at(frameID);

  MBOOL bFound = MFALSE;
  for (PortInfo& portInfo : frameParam.mvOut) {
    if (portInfo.mPortIdx == portIdx) {
      portInfo.mBuffer = pImgBuf->getPtr();
      portInfo.mTransform = transform;
      this->setCrop(cropRegion, portInfo.mSrcCrop);
      bFound = MTRUE;
      break;
    }
  }
  if (!bFound) {
    VSDOF_LOGE("Error, cannot find the mvOut to set buffer, "
               "frameID=%d portID=%d ", frameID, portIdx);
    mbSuccess = MFALSE;
  }
  TRACE_FUNC_EXIT();
}

MVOID Filler::setCrop(const MRect& cropRegion, CropInfo& cropInfo) {
  TRACE_FUNC_ENTER();
  cropInfo.CropX = cropRegion.p.x;
  cropInfo.CropY = cropRegion.p.y;
  cropInfo.CropW = cropRegion.s.w;
  cropInfo.CropH = cropRegion.s.h;
  TRACE_FUNC_EXIT();
}

void Filler::setRegDump(const uint32_t frameID,
                        const RequestPtr& request,
                        const uint32_t stage,
                        const uint32_t sensorID,
                        const bool bMain) {
  TRACE_FUNC_ENTER();
  // register dump is enabled when Ndd dump
  if (request->needNddDump()) {
    // get correct frame
    FrameParams& frame = mTargetImgParam.mvFrameParams.at(frameID);
    // get ndd instance
    TuningUtils::INdd* instance = TuningUtils::INdd::getInstance();
    TuningUtils::eCategory category = TuningUtils::eCategory::kSTREAMING;
    TuningUtils::NddData nddData;
    // query metadata by mainCam or subCam
    auto const pHandler = request->getBufferHandler();
    auto const bufferID = bMain ? BID_META_IN_HAL_MAIN1 : BID_META_IN_HAL_MAIN2;
    IMetadata* pInHalMeta = nullptr;
    pHandler->requestMetadata(mNodeID, bufferID, pInHalMeta);
    // query ndd info
    if (instance != nullptr && pInHalMeta != nullptr) {
      instance->query_ndd_info(*pInHalMeta, category, nddData);
    }
    nddData.stage = stage;
    nddData.sensorId = static_cast<TuningUtils::eSensorId>(sensorID);
    // set info to frame
    frame.mNddData = nddData;
    frame.mCategory = category;
    frame.mStage = stage;
    VSDOF_DEBUG("user(%d), category(%d), stage(%u) sensorID(%u) bMain(%d)",
                 mNodeID, frame.mCategory, frame.mStage, sensorID, bMain);
  }
  TRACE_FUNC_EXIT();
}

MVOID Filler::setExtraParam(MUINT frameID,
                            NSImgStream::IMG_EXTRA_PARAM_ID id,
                            const NSImgStream::ExtraParamStruct& param) {
  TRACE_FUNC_ENTER();
  FrameParams& frameParam = mTargetImgParam.mvFrameParams.at(frameID);
  for (ImgExtraParam& extra : frameParam.mvExtraParam) {
    if (extra.mID == id) {
      extra.mData = param;
      break;
    }
  }
  TRACE_FUNC_EXIT();
}

MVOID Filler::setCtrlMeta(MUINT frameID,
                          mcam::IImageBuffer* pCtrlMetaBuf) {
  TRACE_FUNC_ENTER();
  FrameParams& frameParam = mTargetImgParam.mvFrameParams.at(frameID);
  frameParam.mCtrlMeta = pCtrlMetaBuf->getPtr();
  TRACE_FUNC_EXIT();
}

MBOOL Filler::validate() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mbSuccess;
}

MVOID Filler::setSRZInfo(MUINT frameID, NSImgStream::SRZInfo& srzInfo) {
  TRACE_FUNC_ENTER();
  ExtraParamStruct extra;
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

  this->setExtraParam(frameID, NSImgStream::IMG_EXTRA_PARAM_ID_SRZ_INFO, extra);
  TRACE_FUNC_EXIT();
}

void Filler::setPQInfo(const MUINT frameID,
                       const NSImgStream::PQPortInfo pqInfo) {
  TRACE_FUNC_ENTER();
  ExtraParamStruct extra;
  extra.mPQPortInfo.mWdmaoPQIdx = pqInfo.mWdmaoPQIdx;
  extra.mPQPortInfo.mWdmaoUserString = pqInfo.mWdmaoUserString;
  extra.mPQPortInfo.mWdmaoBypassCrop = pqInfo.mWdmaoBypassCrop;
  extra.mPQPortInfo.mWrotoPQIdx = pqInfo.mWrotoPQIdx;
  extra.mPQPortInfo.mWrotoUserString = pqInfo.mWrotoUserString;
  extra.mPQPortInfo.mWrotoBypassCrop = pqInfo.mWrotoBypassCrop;

  this->setExtraParam(frameID, NSImgStream::IMG_EXTRA_PARAM_ID_PQ_PORT_INFO,
                      extra);
  TRACE_FUNC_EXIT();
}

void Filler::setWPEInfo(const uint32_t& frameID,
                        const MSize& outSize,
                        const NSImgStream::WPE_MODE& WPEMode,
                        const NSImgStream::IMG_EXTRA_PARAM_ID& extraID,
                        const bool& bIsMVMap) {
  TRACE_FUNC_ENTER();
  ExtraParamStruct extra;
  extra.mWPEInfo.wpe_mode = WPEMode;
  extra.mWPEInfo.tbl_sel_v = NSImgStream::PSP_TABLE_DEFAULT;
  extra.mWPEInfo.tbl_sel_h = NSImgStream::PSP_TABLE_DEFAULT;

  // motion for ME
  if (bIsMVMap) {
    extra.mWPEInfo.extra_feature_index |= NSImgStream::EWPE_MVMAP;
  }
  // vgen_out rules:
  // 1. User specific (*must equal WPEO size)
  // 2. No user specific & WPEO on: WPEO xsize
  // 3. No user specific & No WPEO on: WPEI xsize
  extra.mWPEInfo.vgen_out.x_start_point = 0;
  extra.mWPEInfo.vgen_out.y_start_point = 0;
  extra.mWPEInfo.vgen_out.x_end_point = outSize.w - 1;
  extra.mWPEInfo.vgen_out.y_end_point = outSize.h - 1;

  this->setExtraParam(frameID, extraID, extra);
  TRACE_FUNC_EXIT();
}

void Filler::setMVFrameInfo(const uint32_t& frameID,
                            const MSize& meL0Size,
                            const NSImgStream::IMG_EXTRA_PARAM_ID& extraID) {
  TRACE_FUNC_ENTER();
  ExtraParamStruct extra;
  extra.mMVFrameInfo.mME0Width = meL0Size.w;
  extra.mMVFrameInfo.mME0Height = meL0Size.h;

  this->setExtraParam(frameID, extraID, extra);
  TRACE_FUNC_EXIT();
}

void setDpeRegDump(const NodeID_T& nodeID,
                   const RequestPtr& data,
                   DPEParamV4L2& param,
                   const uint32_t stage,
                   const uint32_t sensorID) {
  TRACE_FUNC_ENTER();
  if (data->needNddDump()) {
    dpe_ctrl_meta& ctrl_meta = param.ctrl_meta;
    // get ndd instance
    TuningUtils::INdd* instance = TuningUtils::INdd::getInstance();
    TuningUtils::eCategory category = TuningUtils::eCategory::kSTREAMING;
    TuningUtils::NddData nddData;
    // query metadata by mainCam or subCam
    auto const pHandler = data->getBufferHandler();
    auto const bufferID = BID_META_IN_HAL_MAIN1;
    IMetadata* pInHalMeta = nullptr;
    pHandler->requestMetadata(nodeID, bufferID, pInHalMeta);
    // query ndd info
    if (instance != nullptr && pInHalMeta != nullptr) {
      instance->query_ndd_info(*pInHalMeta, category, nddData);
    }
    nddData.stage = stage;
    nddData.sensorId = static_cast<TuningUtils::eSensorId>(sensorID);
    // set info to frame
    ctrl_meta.nddData = nddData;
    ctrl_meta.category = category;
    VSDOF_DEBUG("user(%d), category(%d), stage(%u) sensorID(%u)",
                nodeID, ctrl_meta.category, ctrl_meta.nddData.stage,
                sensorID);
  }
  TRACE_FUNC_EXIT();
}

bool isNeedDebugParam() {
  return LogSetting::logLevel() >= 1;
}

MVOID debugImgParams(const ImgParams& rInputImgParam) {
  TRACE_FUNC_ENTER();
  if (!isNeedDebugParam()) {
    return;
  }
  std::string __space4 = "    ";
  std::string __space2 = "  ";
  std::string __endline = "\n";

  std::ostringstream _in;
  std::ostringstream _out;
  std::ostringstream _ext;

  _in << __endline
      << "Frame size:" << rInputImgParam.mvFrameParams.size()
      << "=================================================";

  const auto& vParams = rInputImgParam.mvFrameParams;
  for (auto i = vParams.begin(); i != vParams.end(); i++) {
    // first frame
    const auto& frame = *i;
    _in << __endline
        << "Frame index:" << i - vParams.begin();
    // input
    _in << __endline;
    if (frame.mCtrlMeta) {
      imgsys_control_meta* ctrlMeta =
        reinterpret_cast<imgsys_control_meta*>(frame.mCtrlMeta->getBufVA(0));
      _in << "Control meta enable: "
          << std::to_string(ctrlMeta->top.wpe.eis_cost_enable);
      _in << __endline;
    }
    _in << "======== InputSection ========";
    const auto& vIn = frame.mvIn;
    for (auto j = vIn.begin(); j != vIn.end(); j++) {
      const auto& portInfo = *j;
      _in << __endline
          << __space2 << "Index of mvIn:" << j - vIn.begin()
          << __endline
          << __space4 << "PortIdx:" << portInfo.mPortIdx;
      // buffer
      if (portInfo.mBuffer != nullptr) {
        _in << __endline
            << __space4
            << "Buffer:"     << portInfo.mBuffer << ", "
            << "Size:"       << portInfo.mBuffer->getImgSize().w << "x"
                             << portInfo.mBuffer->getImgSize().h << ", "
            << "Format:"     << portInfo.mBuffer->getImgFormat() << ", "
            << "PlaneCount:" << portInfo.mBuffer->getPlaneCount();
        for (size_t k = 0; k < portInfo.mBuffer->getPlaneCount(); k++) {
          _in << __endline
              << __space4
              << "BufferStridesInPixel" << "(" << k << ")" << ":"
              << portInfo.mBuffer->getBufStridesInPixel(k);
        }
      } else {
        AEE_ASSERT("Buffer is nullptr!!");
        return;
      }
      // src crop
      _in << __endline
          << __space4;
      if (portInfo.mSrcCrop.CropW != 0 && portInfo.mSrcCrop.CropH != 0) {
        _in << "SrcCrop:"
            << "F("
            << portInfo.mSrcCrop.CropFloatX << ", "
            << portInfo.mSrcCrop.CropFloatY << ", "
            << portInfo.mSrcCrop.CropFloatW << ", "
            << portInfo.mSrcCrop.CropFloatH << "), "
            << "I("
            << portInfo.mSrcCrop.CropX << ", "
            << portInfo.mSrcCrop.CropY << ", "
            << portInfo.mSrcCrop.CropW << ", "
            << portInfo.mSrcCrop.CropH << ")";
      } else {
        _in << "SrcCrop is NULL!!";
      }
      // transform
      _in << __endline
          << __space4 << "Transform:" << portInfo.mTransform;
    }
    // output
    _out << __endline
         << "======== OutputSection ========";
    const auto& vOut = frame.mvOut;
    for (auto j = vOut.begin(); j != vOut.end(); j++) {
      const auto& portInfo = *j;
      _out << __endline
           << __space2 << "Index of mvOut:" << j - vOut.begin()
           << __endline
           << __space4 << "PortIdx:" << portInfo.mPortIdx;
      // buffer
      if (portInfo.mBuffer != nullptr) {
        _out << __endline
             << __space4
             << "Buffer:"     << portInfo.mBuffer << ", "
             << "Size:"       << portInfo.mBuffer->getImgSize().w << "x"
                              << portInfo.mBuffer->getImgSize().h << ", "
             << "Format:"     << portInfo.mBuffer->getImgFormat() << ", "
             << "PlaneCount:" << portInfo.mBuffer->getPlaneCount();
        for (size_t k = 0; k < portInfo.mBuffer->getPlaneCount(); k++) {
          _out << __endline
               << __space4
               << "BufferStridesInPixel" << "(" << k << ")" << ":"
               << portInfo.mBuffer->getBufStridesInPixel(k);
        }
      } else {
        AEE_ASSERT("Buffer is nullptr!!");
        return;
      }
      // src crop
      _out << __endline
           << __space4;
      if (portInfo.mSrcCrop.CropW != 0 && portInfo.mSrcCrop.CropH != 0) {
        _out << "SrcCrop:"
             << "F("
             << portInfo.mSrcCrop.CropFloatX << ", "
             << portInfo.mSrcCrop.CropFloatY << ", "
             << portInfo.mSrcCrop.CropFloatW << ", "
             << portInfo.mSrcCrop.CropFloatH << "), "
             << "I("
             << portInfo.mSrcCrop.CropX << ", "
             << portInfo.mSrcCrop.CropY << ", "
             << portInfo.mSrcCrop.CropW << ", "
             << portInfo.mSrcCrop.CropH << ")";
      } else {
        _out << "SrcCrop is NULL!!";
      }
      // transform
      _out << __endline
           << __space4 << "Transform:" << portInfo.mTransform;
    }
    // extra parameter
    _ext << __endline
         << "======== ExtraParamSection ========";
    const auto& vExtraParam = frame.mvExtraParam;
    for (auto j = vExtraParam.begin(); j != vExtraParam.end(); j++) {
      const auto& imgExtraParam = *j;
      const auto& id = imgExtraParam.mID;
      _ext << __endline
           << __space2 << "Index of mvExtraParam:" << j - vExtraParam.begin()
           << __endline
           << __space4 << "ID idx:" << id;
      // srz info
      if (id == NSImgStream::IMG_EXTRA_PARAM_ID_SRZ_INFO) {
        const auto& SRZInfo = imgExtraParam.mData.mSRZInfo;
        _ext << __endline
             << __space4
             << "SRZInfo:"
             << "id"    << "(" << SRZInfo.srzId << "), "
             << "ratio" << "(" << SRZInfo.srzratio << "), "
             << "in"    << "(" << SRZInfo.in_w << ", "
                               << SRZInfo.in_h << "), "
             << "crop"  << "(" << SRZInfo.crop_x << ", "
                               << SRZInfo.crop_y << ", "
                               << SRZInfo.crop_floatX << ", "
                               << SRZInfo.crop_floatY << ", "
                               << SRZInfo.crop_w << ", "
                               << SRZInfo.crop_h << ", "
                               << SRZInfo.out_w << ", "
                               << SRZInfo.out_h << ")";
      // pq info
      } else if (id == NSImgStream::IMG_EXTRA_PARAM_ID_PQ_PORT_INFO) {
        const auto& PQInfo = imgExtraParam.mData.mPQPortInfo;
        _ext << __endline
             << __space4
             << "PQInfo:"
             << __endline
             << __space4 << __space2
             << "Wdmao:"
             << "idx"        << "(" << PQInfo.mWdmaoPQIdx << "), "
             << "str"        << "(" << PQInfo.mWdmaoUserString << "), "
             << "bypassCrop" << "(" << PQInfo.mWdmaoBypassCrop << ")"
             << __endline
             << __space4 << __space2
             << "Wroto:"
             << "idx"        << "(" << PQInfo.mWrotoPQIdx << "), "
             << "str"        << "(" << PQInfo.mWrotoUserString << "), "
             << "bypassCrop" << "(" << PQInfo.mWrotoBypassCrop << ")";
      // fe info
      } else if (id == NSImgStream::IMG_EXTRA_PARAM_ID_FE_INFO) {
        const auto& FEInfo = imgExtraParam.mData.mFEInfo;
        _ext << __endline
             << __space4
             << "FEInfo:"
             << __endline
             << __space4 << __space2
             << "FEDSCR_SBIT" << "(" << FEInfo.mFEDSCR_SBIT << ") "
             << "FETH_C"      << "(" << FEInfo.mFETH_C << ") "
             << "FETH_G"      << "(" << FEInfo.mFETH_G << ") "
             << "FEFLT_EN"    << "(" << FEInfo.mFEFLT_EN << ") "
             << "FEPARAM"     << "(" << FEInfo.mFEPARAM << ") "
             << "FEMODE"      << "(" << FEInfo.mFEMODE << ") "
             << "FEYIDX"      << "(" << FEInfo.mFEYIDX << ") "
             << "FEXIDX"      << "(" << FEInfo.mFEXIDX << ") "
             << "FESTART_X"   << "(" << FEInfo.mFESTART_X << ") "
             << "FESTART_Y "  << "(" << FEInfo.mFESTART_Y << ") "
             << "FEIN_HT"     << "(" << FEInfo.mFEIN_HT << ") "
             << "FEIN_WD"     << "(" << FEInfo.mFEIN_WD << ")";
      // fm info
      } else if (id == NSImgStream::IMG_EXTRA_PARAM_ID_FM_INFO) {
        const auto& FMInfo = imgExtraParam.mData.mFMInfo;
        _ext << __endline
             << __space4
             << "FMInfo:"
             << __endline
             << __space4 << __space2
             << "FMHEIGHT"     << "(" << FMInfo.mFMHEIGHT << "), "
             << "FMWIDTH"      << "(" << FMInfo.mFMWIDTH << "), "
             << "FMSR_TYPE"    << "(" << FMInfo.mFMSR_TYPE << "), "
             << "FMOFFSET_X"   << "(" << FMInfo.mFMOFFSET_X << "), "
             << "FMOFFSET_Y"   << "(" << FMInfo.mFMOFFSET_Y << "), "
             << "FMRES_TH"     << "(" << FMInfo.mFMRES_TH << "), "
             << "FMSAD_TH"     << "(" << FMInfo.mFMSAD_TH << "), "
             << "FMMIN_RATIO " << "(" << FMInfo.mFMMIN_RATIO << ")";
      // wpe info
      } else if (id == NSImgStream::IMG_EXTRA_PARAM_ID_WPE_INFO ||
                 id == NSImgStream::IMG_EXTRA_PARAM_ID_WPE_TNR_INFO) {
        const auto& WPEInfo = imgExtraParam.mData.mWPEInfo;
        _ext << __endline
             << __space4
             << "WPEInfo:"
             << __endline
             << __space4 << __space2
             << "wpe_mode"     << "(" << WPEInfo.wpe_mode << "), "
             << "vgen_out"     << "(" << WPEInfo.vgen_out.x_start_point << ", "
                                      << WPEInfo.vgen_out.x_end_point << ", "
                                      << WPEInfo.vgen_out.y_start_point << ", "
                                      << WPEInfo.vgen_out.y_end_point << "), "
             << "tbl_sel"      << "(" << WPEInfo.tbl_sel_v << ", "
                                      << WPEInfo.tbl_sel_h << "), "
             << "extra_f_idx"  << "(" << WPEInfo.extra_feature_index << "), "
             << "rgb_mode"     << "(" << WPEInfo.rgb_mode << "), "
             << "psp_b_color"  << "(" << WPEInfo.psp_border_color_y << ", "
                                      << WPEInfo.psp_border_color_u << ", "
                                      << WPEInfo.psp_border_color_v << ")";
      // mv frame info
      } else if (id == NSImgStream::IMG_EXTRA_PARAM_ID_MVFRAME_INFO) {
        const auto& mvFrameInfo = imgExtraParam.mData.mMVFrameInfo;
        _ext << __endline
             << __space4
             << "MVFrameInfo:"
             << __endline
             << __space4 << __space2
             << "F0Width"         << "(" << mvFrameInfo.mF0Width << "), "
             << "F0Height"        << "(" << mvFrameInfo.mF0Height << "), "
             << "ME0Width"        << "(" << mvFrameInfo.mME0Width << "), "
             << "ME0Height"       << "(" << mvFrameInfo.mME0Height << "), "
             << "ConfScaleRatio"  << "(" << mvFrameInfo.mConfScaleRatio << ")";
      } else {
        _ext << "ExtraParam is NULL!!";
      }
    }
  }
  VSDOF_DEBUG("%s", _in.str().c_str());
  VSDOF_DEBUG("%s", _out.str().c_str());
  VSDOF_DEBUG("%s", _ext.str().c_str());
  TRACE_FUNC_EXIT();
}

AlgoSWUtil::GetGridInfo::GetGridInfo(mcam::IImageBuffer* dstWMap,
                                     MSize inSize,
                                     MSize rzSize,
                                     MRect cropRegion,
                                     MSize rotSize,
                                     MINT32 rotAngle,
                                     MINT32 isForward,
                                     MSize dpeContentSize)
    : m_dstWMap(dstWMap),
      m_srcImgSize(inSize),
      m_rzImgSize(rzSize),
      m_cropRegion(cropRegion),
      m_rotSize(rotSize),
      m_rotAngle(rotAngle),
      m_isForward(isForward),
      m_dpeContentSize(dpeContentSize) {}

bool AlgoSWUtil::getGrid(const GetGridInfo& gridInfo) {
  TRACE_FUNC_ENTER();
  if (gridInfo.m_dstWMap == nullptr) {
    VSDOF_LOGW("getGrid failed! dstWMap=%p", gridInfo.m_dstWMap);
    return false;
  }
  const auto& wmapSize = gridInfo.m_dstWMap->getImgSize();
  const auto& srcImgSize = gridInfo.m_srcImgSize;
  const auto& rzImgSize = gridInfo.m_rzImgSize;
  const auto& cropRegion = gridInfo.m_cropRegion;
  const auto& rotSize = gridInfo.m_rotSize;
  const auto& rotAngle = gridInfo.m_rotAngle;
  const auto& isForward = gridInfo.m_isForward;
  const auto& dpeContentSize = gridInfo.m_dpeContentSize;
  MINT32* grid[3] = {reinterpret_cast<MINT32*>(gridInfo.m_dstWMap->getBufVA(0)),
                     reinterpret_cast<MINT32*>(gridInfo.m_dstWMap->getBufVA(1)),
                     nullptr};
  // resize -> crop -> rotate
  getGridFromResizeCropRot(
      grid, wmapSize.w, wmapSize.h,
      srcImgSize.w, srcImgSize.h,
      rzImgSize.w, rzImgSize.h,
      cropRegion.p.x, cropRegion.p.y, cropRegion.s.w, cropRegion.s.h,
      rotSize.w, rotSize.h, rotAngle,
      isForward, dpeContentSize.w, dpeContentSize.h);
  VSDOF_LOGI(
      "WMAP: getVA(%p/%p/%p) size=(%d,%d) "
      "srcImg.size: (%d,%d), rzImg.size: (%d,%d) "
      "CropInfo: p(%d,%d), size(%d,%d) "
      "rotWidth:%d, rotHeight:%d, rotAngle:%d "
      "isForward:%d dpeContentSize (%d,%d)",
      grid[0], grid[1], grid[2], wmapSize.w, wmapSize.h,
      srcImgSize.w, srcImgSize.h, rzImgSize.w, rzImgSize.h,
      cropRegion.p.x, cropRegion.p.y, cropRegion.s.w, cropRegion.s.h,
      rotSize.w, rotSize.h, rotAngle,
      isForward, dpeContentSize.w, dpeContentSize.h);
  TRACE_FUNC_EXIT();
  return true;
}

AlgoSWUtil::GetMaskInfo::GetMaskInfo(mcam::IImageBuffer* dstMaskImg,
                                     const StereoArea maskArea_nonslant,
                                     const StereoArea maskArea,
                                     const MINT32 rotAngle)
    : dstMaskImg(dstMaskImg),
      maskArea_nonslant(maskArea_nonslant),
      maskArea(maskArea),
      rotAngle(rotAngle) {}

MBOOL AlgoSWUtil::geneMain1Mask(const GetMaskInfo& maskInfo) {
  TRACE_FUNC_ENTER();
  if (maskInfo.dstMaskImg == nullptr) {
    VSDOF_LOGW("getGrid failed! dstMaskImg=%p", maskInfo.dstMaskImg);
    return MFALSE;
  }
  const StereoArea maskArea = maskInfo.maskArea;
  const StereoArea maskArea_nonslant = maskInfo.maskArea_nonslant;
  const int pad_L = maskArea.startPt.x;
  const int pad_R = maskArea.padding.w - maskArea.startPt.x;
  const int pad_U = maskArea.startPt.y;
  const int pad_D = maskArea.padding.h - maskArea.startPt.y;
  //
  MaskGen(maskArea_nonslant.contentSize().w,  // in_w, nonslant contentSize()
          maskArea_nonslant.contentSize().h,  // in_h, nonslant contentSize()
          maskArea.contentSize().w,           // out_w, slant contentSize()
          maskArea.contentSize().h,           // out_h, slant contentSize()
          pad_L,                              // pad_L
          pad_R,                              // pad_R
          pad_U,                              // pad_U
          pad_D,                              // pad_D
          static_cast<float>(maskInfo.rotAngle),
          (unsigned char*)maskInfo.dstMaskImg->getBufVA(0));
  VSDOF_LOGI(
      "in(%d, %d), out(%d, %d), pad_L=%d, pad_R=%d, pad_U=%d, pad_D=%d "
      "rotAngle=%f, VA=%p",
      maskArea_nonslant.contentSize().w, maskArea_nonslant.contentSize().h,
      maskArea.contentSize().w, maskArea.contentSize().h,
      pad_L, pad_R, pad_U, pad_D,
      static_cast<float>(maskInfo.rotAngle),
      reinterpret_cast<MUINT8*>(maskInfo.dstMaskImg->getBufVA(0)));
  TRACE_FUNC_EXIT();
  return MTRUE;
}

AlgoSWUtil::NNRotInfo::NNRotInfo(mcam::IImageBuffer* srcImg,
                                 mcam::IImageBuffer* dstImg,
                                 const StereoArea srcArea,
                                 const StereoArea dstArea,
                                 MINT32 rotAngle,
                                 MUINT32 boundValue)
    : srcImg(srcImg),
      dstImg(dstImg),
      srcArea(srcArea),
      dstArea(dstArea),
      rotAngle(rotAngle),
      boundValue(boundValue) {}

bool AlgoSWUtil::runNNRotate(const NNRotInfo& rotInfo) {
  TRACE_FUNC_ENTER();
  if (rotInfo.srcImg == nullptr || rotInfo.dstImg == nullptr) {
    VSDOF_LOGW("getGrid failed! srcImg=%p, dstImg=%p",
                rotInfo.srcImg, rotInfo.dstImg);
    return false;
  }
  NNRotate(reinterpret_cast<MUINT8*>(rotInfo.srcImg->getBufVA(0)),
           rotInfo.srcArea.contentSize().w, rotInfo.srcArea.contentSize().h,
           rotInfo.srcArea.size.w, rotInfo.dstArea.contentSize().w,
           rotInfo.dstArea.contentSize().h, rotInfo.dstArea.size.w,
           rotInfo.rotAngle, rotInfo.boundValue,
           reinterpret_cast<MUINT8*>(rotInfo.dstImg->getBufVA(0)));
  VSDOF_LOGD(
      "inImg:%p inWidth:%d, inHeight:%d, inStride:%d "
      "outWidth:%d, outHeight:%d, outStride:%d "
      "rot:%d, outBoundval:%d, outImg:%p",
      reinterpret_cast<MUINT8*>(rotInfo.srcImg->getBufVA(0)),
      rotInfo.srcArea.contentSize().w,
      rotInfo.srcArea.contentSize().h,
      rotInfo.srcArea.size.w,
      rotInfo.dstArea.contentSize().w,
      rotInfo.dstArea.contentSize().h,
      rotInfo.dstArea.size.w,
      rotInfo.rotAngle,
      rotInfo.boundValue,
      reinterpret_cast<MUINT8*>(rotInfo.dstImg->getBufVA(0)));
  TRACE_FUNC_EXIT();
  return true;
}

AlgoSWUtil::NNRzInfo::NNRzInfo(mcam::IImageBuffer* const srcImg,
                               mcam::IImageBuffer* const dstImg,
                               const MSize srcSize,
                               const MSize dstSize)
    : m_pSrcImg(srcImg),
      m_pDstImg(dstImg),
      m_in_width(srcSize.w),
      m_in_height(srcSize.h),
      m_out_width(dstSize.w),
      m_out_height(dstSize.h),
      m_content_width(srcSize.w),
      m_content_height(srcSize.h) {}

bool AlgoSWUtil::runNNResize(const NNRzInfo& rzInfo) {
  TRACE_FUNC_ENTER();
  if (rzInfo.m_pSrcImg == nullptr || rzInfo.m_pDstImg == nullptr) {
    VSDOF_LOGE("[%s] NNResize Failed! srcImg(%p), dstImg(%p)",
                __FUNCTION__,
                static_cast<void*>(rzInfo.m_pSrcImg),
                static_cast<void*>(rzInfo.m_pDstImg));
    return false;
  }
  //
  NNRotate(reinterpret_cast<uint8_t*>(rzInfo.m_pSrcImg->getBufVA(0)),
           rzInfo.m_in_width, rzInfo.m_in_height, rzInfo.m_in_width,
           rzInfo.m_out_width, rzInfo.m_out_height, rzInfo.m_out_width,
           rzInfo.m_rot_angle,
           rzInfo.m_bound_value,
           reinterpret_cast<uint8_t*>(rzInfo.m_pDstImg->getBufVA(0)),
           rzInfo.m_content_width,
           rzInfo.m_content_height);
  VSDOF_LOGD("In(Img:%p Width:%d Height:%d Stride:%d) "
             "Out(Img:%p Width:%d, Height:%d, Stride:%d) "
             "Content:%dx%d, Rot:%d, Bound:%d",
              static_cast<void*>(rzInfo.m_pSrcImg),
              rzInfo.m_in_width, rzInfo.m_in_height, rzInfo.m_in_width,
              static_cast<void*>(rzInfo.m_pDstImg),
              rzInfo.m_out_width, rzInfo.m_out_height, rzInfo.m_out_width,
              rzInfo.m_content_width, rzInfo.m_content_height,
              rzInfo.m_rot_angle,
              rzInfo.m_bound_value);
  TRACE_FUNC_EXIT();
  return true;
}

AlgoSWUtil::MMRotInfo::MMRotInfo(mcam::IImageBuffer* const srcWMap,
                                 mcam::IImageBuffer* const dstWMap,
                                 const int32_t rotAngle,
                                 const StereoHAL::StereoArea imgArea)
    : m_pSrcWMap(srcWMap),
      m_pDstWMap(dstWMap),
      m_in_wmap_width(srcWMap->getImgSize().w),
      m_in_wmap_height(srcWMap->getImgSize().h),
      m_in_wmap_stride(srcWMap->getBufStridesInPixel(0)),
      m_out_wmap_width(dstWMap->getImgSize().w),
      m_out_wmap_height(dstWMap->getImgSize().h),
      m_out_wmap_stride(dstWMap->getBufStridesInPixel(0)),
      m_rot_angle(rotAngle),
      m_img_width(imgArea.size.w),
      m_img_height(imgArea.size.h),
      m_img_padding(imgArea.padding.w / 2) {}

bool AlgoSWUtil::runMMRotate(const MMRotInfo& rotInfo) {
  TRACE_FUNC_ENTER();
  if (rotInfo.m_pSrcWMap == nullptr || rotInfo.m_pDstWMap == nullptr) {
    VSDOF_LOGE("MMRotate Failed! srcImg(%p), dstImg(%p)",
                static_cast<void*>(rotInfo.m_pSrcWMap),
                static_cast<void*>(rotInfo.m_pDstWMap));
    return false;
  }
  RotateMMapParam param {
    ._wpe_map_x_in =
        reinterpret_cast<int32_t*>(rotInfo.m_pSrcWMap->getBufVA(0)),
    ._wpe_map_y_in =
        reinterpret_cast<int32_t*>(rotInfo.m_pSrcWMap->getBufVA(1)),
    ._width_map = rotInfo.m_in_wmap_width,
    ._height_map = rotInfo.m_in_wmap_height,
    ._stride_map = rotInfo.m_in_wmap_stride,
    ._degree_rot = rotInfo.m_rot_angle,
    ._wpe_map_x_rot =
        reinterpret_cast<int32_t*>(rotInfo.m_pDstWMap->getBufVA(0)),
    ._wpe_map_y_rot =
        reinterpret_cast<int32_t*>(rotInfo.m_pDstWMap->getBufVA(1)),
    ._width_map_rot_buffer = rotInfo.m_out_wmap_width,
    ._height_map_rot_buffer = rotInfo.m_out_wmap_height,
    ._stride_map_rot_buffer = rotInfo.m_out_wmap_stride,
    ._width_img = rotInfo.m_img_width,
    ._height_img = rotInfo.m_img_height,
    ._padding_x_img = rotInfo.m_img_padding
  };

  VSDOF_LOGD("In(WMapX:%p WMapY:%p Size:%dx%d Stride:%d) "
             "Out(WMapX:%p WMapY:%p Size:%dx%d Stride:%d) "
             "Rot:%d Img(Size:%dx%d Padding:%d)",
              static_cast<void*>(param._wpe_map_x_in),
              static_cast<void*>(param._wpe_map_y_in),
              param._width_map,
              param._height_map,
              param._stride_map,
              static_cast<void*>(param._wpe_map_x_rot),
              static_cast<void*>(param._wpe_map_y_rot),
              param._width_map_rot_buffer,
              param._height_map_rot_buffer,
              param._stride_map_rot_buffer,
              param._degree_rot,
              param._width_img,
              param._height_img,
              param._padding_x_img);

  RotateMMap(param);

  TRACE_FUNC_EXIT();
  return true;
}

AlgoSWUtil::PSInfo::PSInfo(mcam::IImageBuffer* const meWMap,
                           const MSize meL0Size,
                           const MSize meWMapSize,
                           const int32_t meWMapStride,
                           const int32_t meWMapPrecision,
                           const MSize imgContentSize,
                           const int32_t xThSingleMag,
                           const int32_t yThSingleMag,
                           const int32_t xThAvg,
                           const int32_t yThAvg)
    : m_pMeWMap(meWMap),
      m_me_l0_width(meL0Size.w),
      m_me_l0_height(meL0Size.h),
      m_me_wmap_width(meWMapSize.w),
      m_me_wmap_height(meWMapSize.h),
      m_me_wmap_stride(meWMapStride),
      m_me_wmap_precision(meWMapPrecision),
      m_img_content_width(imgContentSize.w),
      m_img_content_height(imgContentSize.h),
      m_xth_single_mag(xThSingleMag),
      m_yth_single_mag(yThSingleMag),
      m_xth_avg(xThAvg),
      m_yth_avg(yThAvg) {}

bool AlgoSWUtil::runPowerSaving(const PSInfo& psInfo) {
  TRACE_FUNC_ENTER();
  if (psInfo.m_pMeWMap == nullptr) {
    VSDOF_LOGE("runPowerSaving Failed! MeWMap(%p)",
                static_cast<void*>(psInfo.m_pMeWMap));
    return false;
  }
  PowerSavingParam param {
    .wpeMapX = reinterpret_cast<int32_t*>(psInfo.m_pMeWMap->getBufVA(0)),
    .wpeMapY = reinterpret_cast<int32_t*>(psInfo.m_pMeWMap->getBufVA(1)),
    .wpeMapWidth = psInfo.m_me_wmap_width,
    .wpeMapHeight = psInfo.m_me_wmap_height,
    .wpeMapStride = psInfo.m_me_wmap_stride,
    .wpeMapPrecision = psInfo.m_me_wmap_precision,
    .imgContentWidth = psInfo.m_img_content_width,
    .imgContentHeight = psInfo.m_img_content_height,
    .meL0Width = psInfo.m_me_l0_width,
    .meL0Height = psInfo.m_me_l0_height,
    .xThSingleMag = psInfo.m_xth_single_mag,
    .yThSingleMag = psInfo.m_yth_single_mag,
    .xThAvg = psInfo.m_xth_avg,
    .yThAvg = psInfo.m_yth_avg
  };

  VSDOF_LOGD("WMapX:%p WMapY:%p Size:%dx%d Stride:%d Precision:%d "
             "L0:%dx%d Img:Size:%dx%d MagX:%d MagY:%d AvgX:%d AvgY:%d",
              static_cast<void*>(param.wpeMapX),
              static_cast<void*>(param.wpeMapY),
              param.wpeMapWidth, param.wpeMapHeight, param.wpeMapStride,
              param.wpeMapPrecision, param.meL0Width, param.meL0Height,
              param.imgContentWidth, param.imgContentHeight,
              param.xThSingleMag, param.yThSingleMag,
              param.xThAvg, param.yThAvg);
  TRACE_FUNC_EXIT();
  return PowerSaving(param);
}

TimeThreshold::TimeThreshold(int threshold, const char* fmt)
    : miThreshold(threshold) {
  m_timer.start();
  //
  if (std::strlen(fmt) < LOG_LEN) {
    std::strncpy(mLog, fmt, std::strlen(fmt));
  }
}

TimeThreshold::~TimeThreshold() {
  m_timer.stop();
  auto execTime = m_timer.getElapsed();
  if (execTime > miThreshold) {
    char log[LOG_LEN] = {};
    int err =
        snprintf(log, LOG_LEN,
                 "[TimeThreshold] %s, execution time(%dms) is larger than %dms",
                 mLog, execTime, miThreshold);
    if (err >= 0) {
      VSDOF_LOGW("%s", log);
    }
  }
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
