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
 * MediaTek Inc. (C) 2010. All rights reserved.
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

#include "featurePipe/streaming/StreamingFeatureType.h"
#include <camera_custom_dualzoom.h>
#include <camera_custom_eis.h>

#include <set>
#include <vector>
#include <utility>

#include "StreamingFeatureNode.h"
#include "StreamingFeature_Common.h"
#define PIPE_CLASS_TAG "Type"
#define PIPE_TRACE TRACE_STREAMING_FEATURE_TYPE
#include "featurePipe/core/include/PipeLog.h"
#include "mtkcam-core/feature/DualCam/DualCam.Common.h"

#include "mtkcam-interfaces/utils/std/ULog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_FPIPE_STREAMING);

using NSCam::Feature::P2Util::P2Pack;
using NSCam::Feature::P2Util::P2SensorData;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

IMRect::IMRect() {}

IMRect::IMRect(const IMRect& src) : mIsValid(src.mIsValid), mRect(src.mRect) {}

IMRect::IMRect(const MSize& size, const MPoint& point, MBOOL valid)
    : mIsValid(valid), mRect(MRect(point, size)) {}

IMRect::IMRect(const MRect& rect, MBOOL valid) : mIsValid(valid), mRect(rect) {}

IMRect& IMRect::operator=(const IMRect& src) {
  mIsValid = src.mIsValid;
  mRect = src.mRect;
  return *this;
}

IMRect::operator bool() const {
  return mIsValid;
}

MRect IMRect::toMRect() const {
  return mIsValid ? mRect : MRect();
}

MRectF IMRect::toMRectF() const {
  return mIsValid ? MRectF(mRect.p, mRect.s) : MRectF();
}

IMRectF::IMRectF() {}

IMRectF::IMRectF(const IMRectF& src)
    : mIsValid(src.mIsValid), mRect(src.mRect) {}

IMRectF::IMRectF(const MSizeF& size, const MPointF& point, MBOOL valid)
    : mIsValid(valid), mRect(MRectF(point, size)) {}

IMRectF::IMRectF(const MRectF& rect, MBOOL valid)
    : mIsValid(valid), mRect(rect) {}

IMRectF& IMRectF::operator=(const IMRectF& src) {
  mIsValid = src.mIsValid;
  mRect = src.mRect;
  return *this;
}

IMRectF::operator bool() const {
  return mIsValid;
}

MRectF IMRectF::toMRectF() const {
  return mIsValid ? mRect : MRectF();
}

FeaturePipeParam::MSG_TYPE toFPPMsg(HelperMsg msg) {
  switch (msg) {
    case HMSG_FRAME_DONE:
      return FeaturePipeParam::MSG_FRAME_DONE;
    case HMSG_DISPLAY_DONE:
      return FeaturePipeParam::MSG_DISPLAY_DONE;
    default:
      return FeaturePipeParam::MSG_INVALID;
  }
}

MVOID HelperRWData::markReady(HelperMsg msg) {
  if (msg < HMSG_COUNT) {
    mMsg[msg] |= HMSG_STATE_READY;
  }
}

MVOID HelperRWData::markDone(HelperMsg msg) {
  if (msg < HMSG_COUNT) {
    mMsg[msg] |= HMSG_STATE_DONE;
  }
}

MBOOL HelperRWData::isReady(HelperMsg msg) const {
  return (msg < HMSG_COUNT) && (mMsg[msg] & HMSG_STATE_READY) &&
         !(mMsg[msg] & HMSG_STATE_DONE);
}

MBOOL HelperRWData::isReadyOrDone(HelperMsg msg) const {
  return (msg < HMSG_COUNT) &&
         (mMsg[msg] & (HMSG_STATE_READY | HMSG_STATE_DONE));
}

MBOOL HelperRWData::isReadyOrDone(const std::set<HelperMsg>& msgs) const {
  MBOOL ret = MTRUE;
  for (const HelperMsg& m : msgs) {
    ret = ret && m < HMSG_COUNT &&
          (mMsg[m] & (HMSG_STATE_READY | HMSG_STATE_DONE));
  }
  return ret;
}

WarpImg::WarpImg() {}

WarpImg::WarpImg(const ImgBuffer& img,
                 const MSizeF& targetInSize,
                 const MRectF& targetCrop,
                 const PPUtil::ClipInfo& clipInfo)
    : mBuffer(img),
      mInputSize(targetInSize),
      mInputCrop(targetCrop),
      mWarpOutSize(targetCrop.s.toMSize()),
      mClipInfo(clipInfo) {}

WarpImg::operator bool() const {
  return (mBuffer != NULL);
}

DualBasicImg::DualBasicImg() {}

DualBasicImg::DualBasicImg(const BasicImg& master) : mMaster(master) {}

DualBasicImg::DualBasicImg(const BasicImg& master, const BasicImg& slave)
    : mMaster(master), mSlave(slave) {}

DualBasicImg::operator bool() const {
  return (mMaster || mSlave);
}

HelpReq::HelpReq() {}

HelpReq::HelpReq(HelperMsg helperMsg) : mHelperMsg(helperMsg) {}

HelpReq::HelpReq(FeaturePipeParam::MSG_TYPE msg) : mCBMsg(msg) {}

HelpReq::HelpReq(FeaturePipeParam::MSG_TYPE msg, HelperMsg helperMsg)
    : mCBMsg(msg), mHelperMsg(helperMsg) {}

HelperMsg HelpReq::toHelperMsg() const {
  HelperMsg msg = mHelperMsg;
  if (msg == HMSG_UNKNOWN) {
    switch (mCBMsg) {
      case FeaturePipeParam::MSG_FRAME_DONE:
        msg = HMSG_FRAME_DONE;
        break;
      case FeaturePipeParam::MSG_DISPLAY_DONE:
        msg = HMSG_DISPLAY_DONE;
        break;
      case FeaturePipeParam::MSG_RSSO_DONE:
        msg = HMSG_RSSO_DONE;
        break;
      case FeaturePipeParam::MSG_PHYA_DONE:
        msg = HMSG_PHYA_DONE;
        break;
      default:
        msg = HMSG_UNKNOWN;
        break;
    }
  }
  return msg;
}

const vector<TPI_META_ID_MTK> TPIRes::metaIDAPP = {TPI_META_ID_MTK_IN_P1_APP_2,
                                                   TPI_META_ID_MTK_IN_P1_APP_3};
const vector<TPI_META_ID_MTK> TPIRes::metaIDHAL = {TPI_META_ID_MTK_IN_P1_HAL_2,
                                                   TPI_META_ID_MTK_IN_P1_HAL_3};
const vector<TPI_BUFFER_ID_MTK> TPIRes::bufIDFE = {TPI_BUFFER_ID_MTK_FE_1,
                                                   TPI_BUFFER_ID_MTK_FE_2,
                                                   TPI_BUFFER_ID_MTK_FE_3};
const vector<TPI_BUFFER_ID_MTK> TPIRes::bufIDFULL =
                                                 {TPI_BUFFER_ID_MTK_FULL_FOV_1,
                                                  TPI_BUFFER_ID_MTK_FULL_FOV_2,
                                                  TPI_BUFFER_ID_MTK_FULL_FOV_3};

TPIRes::TPIRes() {}

TPIRes::TPIRes(const BasicImg& yuv) {
  mSFP[TPI_BUFFER_ID_MTK_YUV] = yuv;
}

TPIRes::TPIRes(const DualBasicImg& dual) {
  mSFP[TPI_BUFFER_ID_MTK_YUV] = dual.mMaster;
  mSFP[TPI_BUFFER_ID_MTK_YUV_2] = dual.mSlave;
}

TPIRes::TPIRes(const SFPIn& data, const RequestPtr &request) {
  auto assignSFP = [&](bool needLog, unsigned id, const P2GIn& p2gIn,
                       const LazyImg srcImg) {
    if (!srcImg) {
      return;
    }
    IImageBuffer* img = srcImg->getBufferPtr();
    if (img) {
      auto pqInfo = srcImg->toPPIO().getPQInfo();
      BasicImg in(std::make_shared<IIBuffer_IImageBuffer>(img));
      auto tgClip = p2gIn.mTGClip;
      if (id == TPI_BUFFER_ID_MTK_YUV_EXT
          || id == TPI_BUFFER_ID_MTK_YUV_EXT_2
          || id == TPI_BUFFER_ID_MTK_YUV_EXT_3) {
        tgClip.updateCrop(p2gIn.mInExF0Clip);
      }
      in.mSensorClipInfo = SensorClipInfo(p2gIn.mSensorID, tgClip);
      if (needLog) {
        MY_LOGD("mSFP[%d]=%p sensorClipInfo mSeosrID=%d, "
              "mTGClip=(%.2fx%.2f)@(%.2f,%.2f) full(%dx%d), pqInfo=%s",
            id, in.getBufPtr(),
            in.mSensorClipInfo.mSensorID.i32(),
            in.mSensorClipInfo.mTGClip.mX1Y0.x
              - in.mSensorClipInfo.mTGClip.mX0Y0.x,
            in.mSensorClipInfo.mTGClip.mX1Y1.y
              - in.mSensorClipInfo.mTGClip.mX1Y0.y,
            in.mSensorClipInfo.mTGClip.mX0Y0.x,
            in.mSensorClipInfo.mTGClip.mX0Y0.y,
            in.mSensorClipInfo.mTGClip.mFullSize.w,
            in.mSensorClipInfo.mTGClip.mFullSize.h,
            PPUtil::PQInfo::toString(in.mPQInfo.get()).c_str());
      }
      in.setPQInfo(pqInfo);
      mSFP[id] = in;
      mIsSFPInBuf.insert(in);
    }
  };
  bool needLog = request->needTPILog();
  mIsPreTPI = MTRUE;
  mRequestA = nullptr;
  mRequestB = nullptr;
  mSFPIn = data;  // copy to mSFPIn
  auto sourceA = !mSFPIn.mGroupA.mInF0s.empty()
              || !mSFPIn.mGroupA.mInF1s.empty();
  auto sourceB = !mSFPIn.mGroupB.mInF0s.empty()
              || !mSFPIn.mGroupB.mInF1s.empty();
  auto sourceC = !mSFPIn.mGroupC.mInF0s.empty()
              || !mSFPIn.mGroupC.mInF1s.empty();
  // make sure GroupA is valid
  if (!sourceA && (sourceB || sourceC)) {
    if (sourceC) {
      mSFPIn.mGroupA = data.mGroupC;
      mSFPIn.mGroupC = P2GIn{};
    } else {
      mSFPIn.mGroupA = data.mGroupB;
      mSFPIn.mGroupB = P2GIn{};
    }
  } else if (!sourceB && sourceC) {
    mSFPIn.mGroupB = data.mGroupC;
    mSFPIn.mGroupC = P2GIn{};
  }

  if (!mSFPIn.mGroupA.mInF0s.empty()) {
    assignSFP(needLog, TPI_BUFFER_ID_MTK_YUV,
              mSFPIn.mGroupA, getFirst(mSFPIn.mGroupA.mInF0s));
  }
  if (!mSFPIn.mGroupA.mInF1s.empty()) {
    assignSFP(needLog, TPI_BUFFER_ID_MTK_YUV_SCALE,
              mSFPIn.mGroupA, getFirst(mSFPIn.mGroupA.mInF1s));
  }
  if (!mSFPIn.mGroupB.mInF0s.empty()) {
    assignSFP(needLog, TPI_BUFFER_ID_MTK_YUV_2,
              mSFPIn.mGroupB, getFirst(mSFPIn.mGroupB.mInF0s));
  }
  if (!mSFPIn.mGroupB.mInF1s.empty()) {
    assignSFP(needLog, TPI_BUFFER_ID_MTK_YUV_SCALE_2,
              mSFPIn.mGroupB, getFirst(mSFPIn.mGroupB.mInF1s));
  }
  if (!mSFPIn.mGroupC.mInF0s.empty()) {
    assignSFP(needLog, TPI_BUFFER_ID_MTK_YUV_3,
              mSFPIn.mGroupC, getFirst(mSFPIn.mGroupC.mInF0s));
  }
  if (!mSFPIn.mGroupC.mInF1s.empty()) {
    assignSFP(needLog, TPI_BUFFER_ID_MTK_YUV_SCALE_3,
              mSFPIn.mGroupC, getFirst(mSFPIn.mGroupC.mInF1s));
  }
  assignSFP(needLog, TPI_BUFFER_ID_MTK_YUV_EXT,
            mSFPIn.mGroupA, mSFPIn.mGroupA.mInExF0);
  assignSFP(needLog, TPI_BUFFER_ID_MTK_YUV_EXT_SCALE,
            mSFPIn.mGroupA, mSFPIn.mGroupA.mInExF1);
  assignSFP(needLog, TPI_BUFFER_ID_MTK_YUV_EXT_2,
            mSFPIn.mGroupB, mSFPIn.mGroupB.mInExF0);
  assignSFP(needLog, TPI_BUFFER_ID_MTK_YUV_EXT_SCALE_2,
            mSFPIn.mGroupB, mSFPIn.mGroupB.mInExF1);
  assignSFP(needLog, TPI_BUFFER_ID_MTK_YUV_EXT_3,
            mSFPIn.mGroupC, mSFPIn.mGroupC.mInExF0);
  assignSFP(needLog, TPI_BUFFER_ID_MTK_YUV_EXT_SCALE_3,
            mSFPIn.mGroupC, mSFPIn.mGroupC.mInExF1);
  // get buffer from SensorIn
  auto assignSensorIn = [&](const NSCam::PPUtil::SensorID& sensorID,
                            const unsigned id, const SFPIO::In& in) {
    if (in.isValid() && !in.mCBHolder->isFetchError()) {
      if (in.mCBHolder->mImageBufferPtrs.size()) {
        BasicImg img(std::make_shared<IIBuffer_IImageBuffer>(
                      in.mCBHolder->mImageBufferPtrs[0]));
        img.mSensorClipInfo = SensorClipInfo(sensorID, in.mTGClip);
        mSFP[id] = img;
      }
    }
  };
  int count = 0;
  for (const auto& it : request->mSFPIO.mSensorIn) {
    auto& sfpin = it.second;
    if (count < bufIDFE.size()) {
      assignSensorIn(it.first, bufIDFE[count], sfpin.mFE);
    }
    if (count < bufIDFULL.size()) {
      assignSensorIn(it.first, bufIDFULL[count], sfpin.mYUV3);
    }
    count++;
  }
}

MVOID TPIRes::add(const DepthImg& depth) {
  BasicImg depthMapImg(depth.mDepthMapImg);
  BasicImg depthIntensity(depth.mDepthIntensity);
  mSFP[TPI_BUFFER_ID_MTK_DEPTH] = depthMapImg;
  mSFP[TPI_BUFFER_ID_MTK_DEPTH_INTENSITY] = depthIntensity;
}

MVOID TPIRes::addSlave(const BasicImg& slave) {
  mSFP[TPI_BUFFER_ID_MTK_YUV_2] = slave;
}


MVOID TPIRes::setZoomROI(const MRectF& roi) {
  mZoomROI = roi;
  refineROI("TPINode", mZoomROI);
  TRACE_FUNC("ZoomROI(%f,%f)@(%f,%f)",
            mZoomROI.s.w, mZoomROI.s.h, mZoomROI.p.x, mZoomROI.p.y);
}

MVOID TPIRes::setZoomROI(const MRectF& roi, GID gid) {
  if (gid == GID_A) {
    mZoomROI = roi;
    refineROI("TPINode", mZoomROI);
    TRACE_FUNC("gid[%d] (%f,%f)@(%f,%f)",
              gid, mZoomROI.s.w, mZoomROI.s.h, mZoomROI.p.x, mZoomROI.p.y);
  } else {
    mZoomROI2 = roi;
    refineROI("TPINode", mZoomROI2);
    TRACE_FUNC("gid[%d] (%f,%f)@(%f,%f)",
              gid, mZoomROI2.s.w, mZoomROI2.s.h, mZoomROI2.p.x, mZoomROI2.p.y);
  }
}

MRectF TPIRes::getZoomROI(GID gid) const {
  if (gid == GID_A) {
    TRACE_FUNC("ZoomROI(%f,%f)@(%f,%f)",
                mZoomROI.s.w, mZoomROI.s.h, mZoomROI.p.x, mZoomROI.p.y);
    return mZoomROI;
  } else {
    TRACE_FUNC("ZoomROI2(%f,%f)@(%f,%f)",
                mZoomROI2.s.w, mZoomROI2.s.h, mZoomROI2.p.x, mZoomROI2.p.y);
    if (!isValid(mZoomROI2.s)) {
      return mZoomROI;
    }
    return mZoomROI2;
  }
}

BasicImg TPIRes::getSFP(unsigned id) const {
  BasicImg ret;
  auto it = mSFP.find(id);
  if (it != mSFP.end()) {
    ret = it->second;
  }
  return ret;
}

BasicImg TPIRes::getTP(unsigned id) const {
  BasicImg ret;
  auto it = mTP.find(id);
  if (it != mTP.end()) {
    ret = it->second;
  }
  return ret;
}

IMetadata* TPIRes::getMeta(unsigned id) const {
  IMetadata* ret = NULL;
  auto it = mMeta.find(id);
  if (it != mMeta.end()) {
    ret = it->second.second;
  }
  return ret;
}

MVOID TPIRes::setSFP(unsigned id, const BasicImg& img) {
  mSFP[id] = img;
}

MVOID TPIRes::setTP(unsigned id, BasicImg& img, IPQInfo_const pqInfo) {
  img.setPQInfo(pqInfo);
  mTP[id] = img;
}

MVOID TPIRes::setMeta(unsigned id, IMetadata* meta, unsigned sID) {
  mMeta[id] = std::make_pair(sID, meta);
}

MUINT32 TPIRes::getImgArray(TPI_Image imgs[], unsigned count,
                            RequestPtr req) const {
  MUINT32 index = 0;
  for (auto& img : mTP) {
    if (index < count && img.second.mBuffer != NULL) {
      imgs[index].mBufferID = img.first;
      imgs[index].mBufferPtr = img.second.mBuffer->getBufPtr();
      imgs[index].mViewInfo = makeViewInfo(img.first, img.second, req);
      ++index;
    }
  }
  return index;
}

MUINT32 TPIRes::getMetaArray(TPI_Meta metas[], unsigned count) const {
  MUINT32 index = 0;
  for (auto& meta : mMeta) {
    if (index < count) {
      metas[index].mMetaID = meta.first;
      metas[index].mSensorID = meta.second.first;
      metas[index].mMetaPtr = meta.second.second;
      ++index;
    }
  }
  return index;
}

TPI_ViewInfo TPIRes::makeViewInfo(unsigned id, const BasicImg& img,
                                  RequestPtr req) const {
  TPI_ViewInfo info;
  if (id == TPI_BUFFER_ID_MTK_YUV
    ||id == TPI_BUFFER_ID_MTK_YUV_2
    ||id == TPI_BUFFER_ID_MTK_YUV_3) {
    info.mSensorID = img.mSensorClipInfo.mSensorID.u32();
    info.mSensorSize = img.mSensorClipInfo.mTGClip.mFullSize;
    info.mSensorClip = img.mSensorClipInfo.mTGClip.toMRectF();
    info.mSrcZoomROI = mZoomROI;
    info.mSrcZoomROI2 = mZoomROI2;
    if (req != nullptr) {
      info.mSrcZoomROI = req->getZoomROIBySensor(GID_A,
                                  img.mSensorClipInfo.mSensorID);
      info.mSrcZoomROI2 = req->getZoomROIBySensor(GID_B,
                                  img.mSensorClipInfo.mSensorID);
    }
  } else if (id == TPI_BUFFER_ID_MTK_YUV_EXT
    ||id == TPI_BUFFER_ID_MTK_YUV_EXT_2
    ||id == TPI_BUFFER_ID_MTK_YUV_EXT_3) {
    info.mSensorID = img.mSensorClipInfo.mSensorID.u32();
    info.mSensorSize = img.mSensorClipInfo.mTGClip.mFullSize;
    info.mSensorClip = img.mSensorClipInfo.mTGClip.toMRectF();
    info.mSrcZoomROI = mZoomROI2;
    if (req != nullptr) {
      info.mSrcZoomROI = req->getZoomROIBySensor(GID_B,
                                  img.mSensorClipInfo.mSensorID);
    }
  } else if (id == TPI_BUFFER_ID_MTK_FULL_FOV_1
    ||id == TPI_BUFFER_ID_MTK_FULL_FOV_2
    ||id == TPI_BUFFER_ID_MTK_FULL_FOV_3) {
    info.mSensorID = img.mSensorClipInfo.mSensorID.u32();
    info.mSensorSize = img.mSensorClipInfo.mTGClip.mFullSize;
    info.mSensorClip = img.mSensorClipInfo.mTGClip.toMRectF();
  } else if (id == TPI_BUFFER_ID_MTK_FE_1
    ||id == TPI_BUFFER_ID_MTK_FE_2
    ||id == TPI_BUFFER_ID_MTK_FE_3) {
    info.mSensorID = img.mSensorClipInfo.mSensorID.u32();
    info.mSensorSize = img.mSensorClipInfo.mTGClip.mFullSize;
    info.mSensorClip = img.mSensorClipInfo.mTGClip.toMRectF();
  }
  return info;
}

MVOID TPIRes::updateViewInfo(const char* name,
                             const Feature::ILog& log,
                             const TPI_Image imgs[],
                             unsigned count,
                             bool needUpdateDstSize) {
  for (unsigned i = 0; i < count; ++i) {
    unsigned id = imgs[i].mBufferID;
    unsigned src = id;
    GID gid = GID_A;
    // TODO(MTK) : eisq: need to handle output base on main 2 case
    switch (id) {
      case TPI_BUFFER_ID_MTK_OUT_YUV:
      case TPI_BUFFER_ID_MTK_OUT_DISPLAY:
        src = (imgs[i].mViewInfo.mSrcImageID == TPI_BUFFER_ID_UNKNOWN) ?
                        TPI_BUFFER_ID_MTK_YUV : imgs[i].mViewInfo.mSrcImageID;
        break;
      case TPI_BUFFER_ID_MTK_OUT_RECORD:
        gid = GID_B;
        src = TPI_BUFFER_ID_MTK_Q_RECORD_IN;
        break;
      case TPI_BUFFER_ID_MTK_OUT_YUV_2:
        gid = GID_B;
        src = (imgs[i].mViewInfo.mSrcImageID == TPI_BUFFER_ID_UNKNOWN) ?
                        TPI_BUFFER_ID_MTK_YUV_2 : imgs[i].mViewInfo.mSrcImageID;
        break;
      case TPI_BUFFER_ID_MTK_OUT_YUV_SCALE:
      case TPI_BUFFER_ID_MTK_OUT_YUV_SCALE_2:
        // read only for Scale buffer, no need viewInfo updated
        break;
      case TPI_BUFFER_ID_MTK_OUT_WARP:
      case TPI_BUFFER_ID_MTK_OUT_WARP_2:
      case TPI_BUFFER_ID_MTK_OUT_WARP_P:
      case TPI_BUFFER_ID_MTK_OUT_WARP_R:
        updateWarpInfo(imgs[i], id);
        break;
      default:
        break;
    }
    if (src != id) {
      updateViewInfo(name, log, imgs[i], src, id, gid, needUpdateDstSize);
    }
  }
}

static MPointF getWarpPt(const MPoint& ptInMap) {
#pragma push_macro("SHIFT")
#define SHIFT 5
  return MPointF(ptInMap.x >> SHIFT, ptInMap.y >> SHIFT);
#pragma pop_macro("SHIFT")
}

MVOID TPIRes::setClipInfo(IImageBuffer* warpmap, ClipInfo& clip) {
  if (warpmap != NULL) {
    MSize warpGridSize = warpmap->getImgSize();
    auto *xPlane = reinterpret_cast<MINT32*>(warpmap->getBufVA(0));
    auto *yPlane = reinterpret_cast<MINT32*>(warpmap->getBufVA(1));
    MINT32 wStride = warpmap->getBufStridesInPixel(0);
    if (wStride != warpmap->getBufStridesInPixel(1)) {
      MY_LOGE("x,y stride should the same");
    }
    unsigned x0y0Index = 0;
    unsigned x0y1Index = wStride * (warpGridSize.h - 1);
    unsigned x1y0Index = warpGridSize.w - 1;
    unsigned x1y1Index = wStride * (warpGridSize.h - 1) + (warpGridSize.w -1);
    clip.mX0Y0 = getWarpPt(MPoint(xPlane[x0y0Index], yPlane[x0y0Index]));
    clip.mX0Y1 = getWarpPt(MPoint(xPlane[x0y1Index], yPlane[x0y1Index]));
    clip.mX1Y0 = getWarpPt(MPoint(xPlane[x1y0Index], yPlane[x1y0Index]));
    clip.mX1Y1 = getWarpPt(MPoint(xPlane[x1y1Index], yPlane[x1y1Index]));
    TRACE_FUNC("clipinfo X0Y0(%f,%f) X0Y1(%f,%f) X1Y0(%f,%f) X1Y1(%f,%f) "
               "fullSize(%d,%d)",
                clip.mX0Y0.x, clip.mX0Y0.y,
                clip.mX0Y1.x, clip.mX0Y1.y,
                clip.mX1Y0.x, clip.mX1Y0.y,
                clip.mX1Y1.x, clip.mX1Y1.y,
                clip.mFullSize.w, clip.mFullSize.h);
  } else {
    MY_LOGE("warpmap is NULL! (%p)", warpmap);
  }
}

MVOID TPIRes::updateWarpInfo(const TPI_Image& img,
                             unsigned id) {
  auto* warpmap = img.mBufferPtr;
  auto& info = img.mViewInfo;

  auto group = (id == TPI_BUFFER_ID_MTK_OUT_WARP
                || id == TPI_BUFFER_ID_MTK_OUT_WARP_P) ? 0 : 1;
  auto &warpInfo = mWarpInfo[group];

  warpInfo.mInputSize = info.mSrcImageClip.s;

  auto twoBytesAlign = [&] (const MRectF crop) {
    MSize intValue;
    MRectF outCrop = crop;
    intValue.w = crop.s.w;
    intValue.h = crop.s.h;
    outCrop.s.w = (intValue.w & ~(0x1)) + (crop.s.w - intValue.w);
    outCrop.s.h = (intValue.h & ~(0x1)) + (crop.s.h - intValue.h);
    return outCrop;
  };
  warpInfo.mInputCrop = twoBytesAlign(info.mDstImageClip);
  warpInfo.mWarpOutSize = isValid(info.mWarpOutSize) ?
                          info.mWarpOutSize :
                          warpInfo.mInputCrop.s;
  warpInfo.mZoomCrop = info.mDstZoomROI;
  TRACE_FUNC("mBuffer(%p) mInputSize(%f,%f) mInputCrop(%f,%f)@(%f,%f)"
             "mWarpOutSize(%f,%f), mZoomCrop(%f,%f)@(%f,%f)",
              warpInfo.mBuffer.get(),
              warpInfo.mInputSize.w, warpInfo.mInputSize.h,
              warpInfo.mInputCrop.s.w, warpInfo.mInputCrop.s.h,
              warpInfo.mInputCrop.p.x, warpInfo.mInputCrop.p.y,
              warpInfo.mWarpOutSize.w, warpInfo.mWarpOutSize.h,
              warpInfo.mZoomCrop.s.w, warpInfo.mZoomCrop.s.h,
              warpInfo.mZoomCrop.p.x, warpInfo.mZoomCrop.p.y);
  warpInfo.mClipInfo = PPUtil::ClipInfo(warpInfo.mInputSize.toMSize());
  setClipInfo(warpmap, warpInfo.mClipInfo);
}

MVOID TPIRes::updateViewInfo(const char* name,
                             const Feature::ILog& log,
                             const TPI_Image& img,
                             unsigned srcID,
                             unsigned dstID,
                             GID gid,
                             bool needUpdateDstSize) {
  auto srcIt = mTP.find(srcID);
  auto dstIt = mTP.find(dstID);

  if (srcIt != mTP.end() && dstIt != mTP.end()) {
    const BasicImg& src = srcIt->second;
    const TPI_ViewInfo& info = img.mViewInfo;
    BasicImg& dst = dstIt->second;

    TRACE_FUNC("(%s) src/dst ID(0x%x/0x%x), dst size(" MSize_STR
          "),trans(" MTransF_STR "),sID(%d),sCrop(" MCropF_STR ")",
          name, srcID, dstID, MSize_ARG(dst.mBuffer->getImgSize()),
          MTransF_ARG(dst.mTransform.mOffset, dst.mTransform.mScale),
          dst.mSensorClipInfo.mSensorID.u32(),
          MCropF_ARG(dst.mSensorClipInfo.mTGClip.toMRectF()));

    if (isValid(info.mDstZoomROI.s)) {
      // use zoom roi to update transform
      // sensor info need update by real src sensor
      // transform need update by main1 transform
      MSizeF dstSize = isValid(info.mDstImageClip.s)
                           ? info.mDstImageClip.s
                           : MSizeF(dst.mBuffer->getImgSize());
      MSize srcSize = src.mBuffer->getImgSize();
      MRectF srcClip = isValid(info.mSrcImageClip.s)
                           ? info.mSrcImageClip
                           : MRectF(MPoint(), srcSize);
      dst.accumulate(name, log, MSizeF(srcSize), srcClip, getZoomROI(gid),
                      info.mDstZoomROI, MSizeF(dstSize));
      if (needUpdateDstSize) {
        dst.mBuffer->setExtParam(dstSize.toMSize());
      }
    } else if (isValid(info.mSrcImageClip.s) && isValid(info.mDstImageClip.s)) {
      MSize dstSize = info.mDstImageClip.s.toMSize();
      dst.accumulate(name, log, src.mBuffer->getImgSize(), info.mSrcImageClip,
                     dstSize);
      if (needUpdateDstSize) {
        dst.mBuffer->setExtParam(dstSize);
      }
    } else {
      MY_S_LOGI_IF(
          log.getLogLevel(), log,
          "(%s) not accumulate. src/dst ID(0x%x/0x%x), dst size(" MSize_STR
          "),trans(" MTransF_STR "),sID(%d),sCrop(" MCropF_STR ")",
          name, srcID, dstID, MSize_ARG(dst.mBuffer->getImgSize()),
          MTransF_ARG(dst.mTransform.mOffset, dst.mTransform.mScale),
          dst.mSensorClipInfo.mSensorID.u32(),
          MCropF_ARG(dst.mSensorClipInfo.mTGClip.toMRectF()));
    }

  } else {
    MY_S_LOGW(log,
              "(%s) buffer not found! , src:ID(0x%x)/found(%d), "
              "dst:ID(0x%x)/found(%d)",
              name, srcID, srcIt != mTP.end(), dstID, dstIt != mTP.end());
  }
}

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
