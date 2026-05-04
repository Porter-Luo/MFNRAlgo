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
#ifndef FEATURE_CORE_FEATUREPIPE_STREAMING_STREAMINGFEATURETYPE_H_
#define FEATURE_CORE_FEATUREPIPE_STREAMING_STREAMINGFEATURETYPE_H_

#include <camera_custom_eis.h>

#include <list>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>
#include <utility>

#include "MtkHeader.h"
#include "mtkcam-core/feature/pputil/PQInfo.h"
#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"

#include "featurePipe/core/include/IIBuffer.h"
#include "featurePipe/core/include/IOUtil.h"
#include "featurePipe/core/include/TuningBufferPool.h"

#include "StreamingFeatureTimer.h"

#include "EISQControl.h"
#include "MDPWrapper.h"
#include "OutputControl.h"

#include "tpi/TPIMgr.h"

#include "AdvPQCtrl.h"

#include "BasicImg.h"
#include "HandleDataInfo.h"
#include "P2Group_type.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

enum Domain { RRZO_DOMAIN, WARP_DOMAIN };

enum IO_TYPE {
  IO_TYPE_DISPLAY,
  IO_TYPE_RECORD,
  IO_TYPE_EXTRA,
  IO_TYPE_FD,
  IO_TYPE_PHYSICAL,
  IO_TYPE_APP_DEPTH,
};

class StreamingFeatureNode;
class StreamingFeatureRequest;
typedef std::shared_ptr<StreamingFeatureRequest> RequestPtr;

class IMRect {
 public:
  IMRect();
  IMRect(const IMRect& src);
  IMRect(const MSize& size,
         const MPoint& point = MPoint(0, 0),
         MBOOL valid = MTRUE);
  explicit IMRect(const MRect& rect, MBOOL valid = MTRUE);
  IMRect& operator=(const IMRect& src);
  operator bool() const;
  MRect toMRect() const;
  MRectF toMRectF() const;

 public:
  MBOOL mIsValid = MFALSE;
  MRect mRect;
  MPoint& p = mRect.p;
  MSize& s = mRect.s;
};

class IMRectF {
 public:
  IMRectF();
  IMRectF(const IMRectF& src);
  IMRectF(const MSizeF& size,
          const MPointF& point = MPointF(0, 0),
          MBOOL valid = MTRUE);
  explicit IMRectF(const MRectF& rect, MBOOL valid = MTRUE);
  IMRectF& operator=(const IMRectF& src);
  operator bool() const;
  MRectF toMRectF() const;

 public:
  MBOOL mIsValid = MFALSE;
  MRectF mRect;
  MPointF& p = mRect.p;
  MSizeF& s = mRect.s;
};

enum HelperMsg {
  HMSG_UNKNOWN,
  HMSG_FRAME_DONE,
  HMSG_DISPLAY_DONE,
  HMSG_PMDP_DONE,
  HMSG_ASYNC_DONE,
  HMSG_META_DONE,
  HMSG_RSSO_DONE,
  HMSG_YUVO_DONE,
  HMSG_PHYA_DONE,
  HMSG_COUNT,  //  must be the last entry
};

FeaturePipeParam::MSG_TYPE toFPPMsg(HelperMsg msg);

class HelperRWData {
 public:
  MVOID markReady(HelperMsg msg);
  MVOID markDone(HelperMsg msg);
  MBOOL isReady(HelperMsg msg) const;
  MBOOL isReadyOrDone(HelperMsg msg) const;
  MBOOL isReadyOrDone(const std::set<HelperMsg>& msgs) const;

 private:
  enum {
    HMSG_STATE_EMPTY = 0,
    HMSG_STATE_READY = 1 << 0,
    HMSG_STATE_DONE = 1 << 1,
  };

 private:
  MUINT32 mMsg[HMSG_COUNT] = {HMSG_STATE_EMPTY};
};

class WarpImg {
 public:
  std::shared_ptr<IIBuffer> mBuffer;
  MSizeF mInputSize;
  MRectF mInputCrop;
  MRectF mZoomCrop;
  MSizeF mWarpOutSize;
  PPUtil::ClipInfo mClipInfo;

  WarpImg();
  WarpImg(const std::shared_ptr<IIBuffer>& img,
          const MSizeF& targetInSize,
          const MRectF& targetCrop,
          const PPUtil::ClipInfo& clipInfo);
  operator bool() const;
};

struct WarpImgGroup {
  WarpImg mWarpImgF0;
  WarpImg mWarpImgF1;
  WarpImg mWarpImgME;
  ImgBuffer mRefPrvMap = NULL;
  ImgBuffer mEISMV = nullptr;
  MSize     mEISMVSize;
  GroupSync mGroupSync;
  MBOOL mIsFlush = MFALSE;
};

struct CameraMVGroup {
  ImgBuffer prvCameraMV = NULL;
  ImgBuffer recCameraMV = NULL;
};

struct EISSourceDumpInfo {
  enum DUMP_TYPE {
    TYPE_RECORD,
    TYPE_EXTRA,
  };
  MBOOL needDump = false;
  MBOOL markFrame = false;
  MUINT32 dumpIdx = 0;
  DUMP_TYPE dumpType;
  std::string filePath;
};

struct SatToEisParam {
  std::shared_ptr<SAT_TO_EIS__INIT_PARAMS> initParam;
  SAT_TO_EIS__REALTIME_PARAMS realtimeParam;
};

typedef std::unordered_map<MUINT32, std::shared_ptr<IBufferPool>> PoolMap;

class DualBasicImg {
 public:
  BasicImg mMaster;
  BasicImg mSlave;
  DualBasicImg();
  explicit DualBasicImg(const BasicImg& master);
  DualBasicImg(const BasicImg& master, const BasicImg& slave);
  operator bool() const;
};

class TSQRecInfo {
 public:
  MBOOL mNeedDrop = MFALSE;
  MBOOL mOverride = MFALSE;
  MRectF mOverrideCrop;
};

class VMDPReq {
 public:
  DualBasicImg mInputImg;
  TSQRecInfo mTSQRecInfo;
  WarpImgGroup mWarpImgGroup;

 public:
  VMDPReq() {}
  explicit VMDPReq(BasicImg img)
      : mInputImg(img) {}
};

class HelpReq {
 public:
  FeaturePipeParam::MSG_TYPE mCBMsg = FeaturePipeParam::MSG_INVALID;
  HelperMsg mHelperMsg = HMSG_UNKNOWN;
  HelpReq();
  explicit HelpReq(HelperMsg helperMsg);
  explicit HelpReq(FeaturePipeParam::MSG_TYPE msg);
  HelpReq(FeaturePipeParam::MSG_TYPE msg, HelperMsg helperMsg);
  HelperMsg toHelperMsg() const;
};

class DepthImg {
 public:
  DepthImg() {}

  BasicImg mCleanYuvImg = BasicImg();
  ImgBuffer mDMBGImg = nullptr;
  ImgBuffer mDepthMapImg = nullptr;
  ImgBuffer mDepthIntensity = nullptr;
  ImgBuffer mDebugImg = nullptr;
  MBOOL mDepthSucess = MFALSE;
  std::shared_ptr<IMetadata> mpCopyHalOut = nullptr;
  std::shared_ptr<IMetadata> mpCopyAppOut = nullptr;
};

class SFPIn {
 public:
  P2GIn mGroupA;
  P2GIn mGroupB;
  P2GIn mGroupC;
  std::map<SENSOR_ID, SFPIO::SensorIn> mSensorIn;
};

class TPIRes {
 public:
  using BasicImgMap = std::map<unsigned, BasicImg>;
  using IPQInfo_const = PPUtil::IPQInfo_const;
  BasicImgMap mSFP;
  BasicImgMap mTP;
  std::set<BasicImg> mIsSFPInBuf;
  // map<TPI_META_ID, <sensor ID, IMetadata*>>
  std::map<unsigned, std::pair<unsigned, IMetadata*>> mMeta;

  // ID map
  static const vector<TPI_META_ID_MTK> metaIDAPP;
  static const vector<TPI_META_ID_MTK> metaIDHAL;
  static const vector<TPI_BUFFER_ID_MTK> bufIDFE;
  static const vector<TPI_BUFFER_ID_MTK> bufIDFULL;

  // used in pretpi
  MBOOL mIsPreTPI = MFALSE;
  SFPIn mSFPIn;
  RequestPtr mRequestA = nullptr;
  RequestPtr mRequestB = nullptr;
  MBOOL mIsFlush = MFALSE;

  WarpImg mWarpInfo[2];

 public:
  TPIRes();
  explicit TPIRes(const BasicImg& yuv);
  explicit TPIRes(const DualBasicImg& dual);
  TPIRes(const SFPIn& data, const RequestPtr& request);
  ~TPIRes() {}
  MVOID add(const DepthImg& depth);
  MVOID addSlave(const BasicImg& slave);
  MVOID setZoomROI(const MRectF& roi);
  MVOID setZoomROI(const MRectF& roi, GID gid);
  MRectF getZoomROI(GID gid) const;
  BasicImg getSFP(unsigned id) const;
  BasicImg getTP(unsigned id) const;
  IMetadata* getMeta(unsigned id) const;
  MVOID setSFP(unsigned id, const BasicImg& img);
  MVOID setTP(unsigned id, BasicImg& img, IPQInfo_const pqInfo);
  MVOID setMeta(unsigned id, IMetadata* meta, unsigned sID = -1);
  MUINT32 getImgArray(TPI_Image imgs[], unsigned count,
                      RequestPtr req = nullptr) const;
  MUINT32 getMetaArray(TPI_Meta metas[], unsigned count) const;
  MVOID setClipInfo(IImageBuffer* warpmap, ClipInfo& clip);
  MVOID updateViewInfo(const char* name,
                       const Feature::ILog& log,
                       const TPI_Image imgs[],
                       unsigned count,
                       bool needUpdateDstSize);

 private:
  TPI_ViewInfo makeViewInfo(unsigned id, const BasicImg& img,
                            RequestPtr req = nullptr) const;
  MVOID updateViewInfo(const char* name,
                       const Feature::ILog& log,
                       const TPI_Image& img,
                       unsigned srcID,
                       unsigned dstID,
                       GID gid,
                       bool needUpdateDstSize);
  MVOID updateWarpInfo(const TPI_Image& img, unsigned id);

 private:
  MRectF mZoomROI;
  MRectF mZoomROI2;
};

class TPIAPPRes {
 public:
  BasicImg displayImg;          // preview or record
  BasicImg recordImg;           // preview or record
  BasicImg vssImg;              // VSS
  BasicImg thumbnailImg;        // thumbnail
  BasicImg dummyVssImg;         // 10-bit VSS
  BasicImg dummyThumbnailImg;  // 10-bit Thumbnail
 public:
  TPIAPPRes() {}
  TPIAPPRes(BasicImg display, BasicImg record,
            BasicImg vss, BasicImg thumbnail,
            BasicImg dummyVss, BasicImg dummyThumbnail)
      : displayImg(display),
        recordImg(record),
        vssImg(vss),
        thumbnailImg(thumbnail),
        dummyVssImg(dummyVss),
        dummyThumbnailImg(dummyThumbnail) {}
  TPIAPPRes(BasicImg display, BasicImg record)
      : displayImg(display),
        recordImg(record) {}
};

class NR3DMotion {
 public:
  MUINT32 mGMV = 0;
  MBOOL isGmvInfoValid = MFALSE;
  NR3D::NR3DMVInfo gmvInfoResults[NR3D_LAYER_MAX_NUM];
};

class NR3DStat {
 public:
  MUINT32 mLastStat = 0;

  NR3D::NR3DHALResult mNr3dHalResult;
};

class TuningData {  // Must be copiable
 public:
  Feature::P2Util::P2TuningBuf mP2TuningBuf;
  IAdvPQCtrl_const mPQCtrl;
  MINT32 mProfile = -1;
};

class EISIn {
 public:
  SENSOR_ID mSensorID;
  LazyImg mDefF0 = nullptr;
  MRect mDefF0Clip;
  LazyImg mDefF1 = nullptr;
  MRect mDefF1Clip;
  LazyImg mDefME_curr = nullptr;

  LazyImg mInlineRecF0 = nullptr;
  MRect mInlineRecF0Clip;
  LazyImg mInlineRecF1 = nullptr;
  MRect mInlineRecF1Clip;
};

class WarpInCrop {
 public:
  MRectF rect;
};

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_STREAMING_STREAMINGFEATURETYPE_H_
