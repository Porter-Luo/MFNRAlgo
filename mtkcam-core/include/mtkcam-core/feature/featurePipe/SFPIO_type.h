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

#ifndef INCLUDE_MTKCAM_CORE_FEATURE_FEATUREPIPE_SFPIO_TYPE_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_FEATUREPIPE_SFPIO_TYPE_H_

#include <mtkcam-core/feature/pputil/PPIO_type.h>
#include <mtkcam-core/feature/utils/p2/P2IO.h>
#include <mtkcam-core/feature/utils/log/LogString.h>
#include <mtkcam-core/feature/utils/p2/P2CBHandler.h>

#include <map>
#include <vector>
#include <utility>
#include <memory>

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

using NSCam::Feature::P2Util::P2CBHandler;
using NSCam::Feature::P2Util::P2CBMetaHandler;
using NSCam::Feature::P2Util::P2AppCBHandler;
using PPUtil::SENSOR_ID;
using PPUtil::ClipInfo;
using PPUtil::OutAttr;
using PPUtil::PPIO;

struct SFPIO {
 public:
  enum class GroupMode { ONE, BY_SENSOR, BY_PV_VR };
  enum class GroupID { IN_A, IN_B, IN_C, OUT_A, OUT_B, INVALID };

  struct In {
   public:
    In() {}

    In(const std::shared_ptr<P2CBHandler>& cbHandler, const ClipInfo& clip)
      : mCBHolder(cbHandler),
        mTGClip(clip) { }

    explicit operator bool() const { return isValid(); }
    inline MBOOL isValid() const {
      return mCBHolder && (mCBHolder->isValid() ||
                mCBHolder->mImageBufferPtrs.size());
    }

    MSize getSize() const {
      return isValid() ? mCBHolder->getImgSize() : MSize();
    }

    template <typename Log>
    void print(Log& log, const char* prefix = NULL, bool force = false) const {
      (void) prefix;
      if (isValid() || force) {
        log.print("%s(sz=%zu)[", toStr(prefix),
                      mCBHolder->getBufferCount());
        MSize size = getSize();
        log.print("(%dx%d) ", size.w, size.h);
        mTGClip.print(log);
        log.print("]");
      }
    }

   public:
    std::shared_ptr<P2CBHandler> mCBHolder = nullptr;
    ClipInfo mTGClip;
  };

  struct Out {
   public:
    Out() {}

    explicit Out(const std::vector<mcam::IImageBuffer*>& bufs)
      : mBuffers(bufs) { }

    explicit Out(std::vector<mcam::IImageBuffer*>&& bufs)
      : mBuffers(std::move(bufs)) { }

    explicit Out(mcam::IImageBuffer *buf) {
      mBuffers.push_back(buf);
    }
    explicit Out(const std::shared_ptr<P2AppCBHandler>& appCBHolder)
      : mAppCBHolder(appCBHolder) { }

    void setOutAttr(MUINT32 sensorID, const OutAttr &outAttr) {
      mOutAttrs[sensorID] = outAttr;
    }

    std::vector<OutAttr> getOutAttrs() const {
      std::vector<OutAttr> outAttrs;

      for (auto &it : mOutAttrs) {
        outAttrs.push_back(it.second);
      }
      return outAttrs;
    }

    PPUtil::OutType getType(MUINT32 sensorID) const {
      return mOutAttrs.count(sensorID) ? mOutAttrs.at(sensorID).mOutType
                                       : PPUtil::OutType::UNKNOWN;
    }

    MRectF getCrop(MUINT32 sensorID) const {
      auto it = mOutAttrs.find(sensorID);
      if (it != mOutAttrs.end()) {
        return it->second.mCrop;
      }
      return MRectF();
    }

    MUINT32 getTransform(MUINT32 sensorID) const {
      auto it = mOutAttrs.find(sensorID);
      if (it != mOutAttrs.end()) {
        return it->second.mTransform;
      }
      return 0;
    }

    explicit operator bool() const { return isValid(); }
    inline MBOOL isValid() const {
      if (mAppCBHolder) {
        return mAppCBHolder && (mAppCBHolder->isValid() ||
                  mAppCBHolder->mImageBufferPtrs.size());
      }
      return (!mBuffers.empty() && mBuffers[0]);
    }

    MSize getSize() const {
      if (mAppCBHolder) {
        return isValid() ? mAppCBHolder->getImgSize() : MSize();
      }
      return isValid() ? mBuffers[0]->getImgSize() : MSize();
    }

    std::vector<PPIO> toPPIOs(MUINT32 sensorID) const {
      std::vector<PPIO> retPPIOs;
      auto it = mOutAttrs.find(sensorID);
      if (it != mOutAttrs.end()) {
        if (mAppCBHolder) {
          retPPIOs.reserve(mAppCBHolder->getBufferCount());
          for (auto i = 0; i < mAppCBHolder->getBufferCount(); ++i) {
            retPPIOs.emplace_back(PPIO(mAppCBHolder, it->second));
          }
        } else if (!mBuffers.empty()) {
          retPPIOs.reserve(mBuffers.size());
          for (mcam::IImageBuffer* buf : mBuffers) {
            retPPIOs.emplace_back(PPIO(buf, it->second));
          }
        }
      }
      return retPPIOs;
    }

    template <typename Log>
    void print(Log& log, const char* prefix = NULL, bool force = false) const {
      if (isValid() || force) {
        log.print("%s[", toStr(prefix));
        for (auto &buf : mBuffers) {
          MSize size = buf ? buf->getImgSize() : MSize();
          MINT32 color = buf ? buf->getColorSpace() : 0;
          log.print("%p(%dx%d)c(%d) ", buf, size.w, size.h, color);
        }
        log.print("]");
        for (auto &it : mOutAttrs) {
          log.print("sid(%d):", it.first);
          it.second.print(log);
        }
      }
    }

   public:
    std::vector<mcam::IImageBuffer*> mBuffers;
    std::shared_ptr<P2AppCBHandler> mAppCBHolder = nullptr;
    std::map<MUINT32, OutAttr> mOutAttrs;
  };

  struct P1Data {
    Feature::P2Util::P1TSInfo mP1TSInfo;
    MINT32 mISO = 0;
  };

  struct SensorIn {
    SFPIO::In mYUV1;
    SFPIO::In mYUV2;
    SFPIO::In mYUV3;
    SFPIO::In mYUV4;
    SFPIO::In mYUV5;
    SFPIO::In mME_curr;
    SFPIO::In mME_prev;
    SFPIO::In mExtME_curr;
    SFPIO::In mExtME_prev;
    SFPIO::In mSATRef;
    SFPIO::In mP1STT;
    SFPIO::In mFE;
    SFPIO::In mDepth;
    SFPIO::In mPreDepth;
    SFPIO::In mAIStream;
    SFPIO::In mVainrRaw;

    IMetadata *mAppIn = NULL;
    IMetadata *mPhyAppIn = NULL;
    std::shared_ptr<P2CBMetaHandler> mHalIn = nullptr;
    std::shared_ptr<P2CBMetaHandler> mP1App = nullptr;
    MBOOL fetchSuccess = true;
    P1Data mP1Data;

    template <typename Log>
    void print(Log& log, const char* prefix = NULL) const {
      if (prefix) log.print("%s", prefix);
      mYUV1.print(log, "YUV1");
      mYUV2.print(log, "YUV2");
      mYUV3.print(log, "YUV3");
      mYUV4.print(log, "YUV4");
      mYUV5.print(log, "YUV5");
      mME_prev.print(log, "ME_P");
      mME_curr.print(log, "ME_C");
      mExtME_prev.print(log, "ExtME_P");
      mExtME_curr.print(log, "ExtME_C");
      mSATRef.print(log, "SATRef");
      mP1STT.print(log, "P1STT");
      mFE.print(log, "FE");
      mDepth.print(log, "Depth");
      mPreDepth.print(log, "mPreDepth");
      mAIStream.print(log, "AIStream");
      mVainrRaw.print(log, "VainrRaw");
      log.print("App=%d Hal=%d P1App=%d PhyApp=%d",
                (mAppIn != NULL), (mHalIn != NULL),
                (mP1App != NULL), (mPhyAppIn != NULL));
      log.print(" (ts/size/fsts/iso)=(%" PRId64 ", %zu, %" PRId64 ", %d)}",
                mP1Data.mP1TSInfo.mTS, mP1Data.mP1TSInfo.mTSVector.size(),
                mP1Data.mP1TSInfo.mFrameStartTS, mP1Data.mISO);
    }
  };

  struct InGroup {
    SENSOR_ID mSensor;
    SFPIO::In mF0;
    SFPIO::In mF1;
    SFPIO::In mME_curr;
    SFPIO::In mME_prev;
    SFPIO::In mP1STT;

    SFPIO::In mExF0;
    SFPIO::In mExF1;
    SFPIO::In mExtME_curr;
    SFPIO::In mExtME_prev;

    IMetadata *mAppIn = NULL;
    IMetadata *mPhyAppIn = NULL;
    std::shared_ptr<P2CBMetaHandler> mHalIn = nullptr;
    std::shared_ptr<P2CBMetaHandler> mP1App = nullptr;

    template <typename Log>
    void print(Log& log, const char* prefix = NULL) const {
      log.print("(%s)-{s(%d) ", toStr(prefix), mSensor.u32());
      mF0.print(log, "F0");
      mF1.print(log, "F1");
      mME_prev.print(log, "ME_P");
      mME_curr.print(log, "ME_C");
      mExF0.print(log, "ExF0");
      mExF1.print(log, "ExF1");
      mExtME_prev.print(log, "ExtME_P");
      mExtME_curr.print(log, "ExtME_C");
      mP1STT.print(log, "P1STT");
      log.print("App=%d Hal=%d P1App=%d PhyApp=%d}",
                (mAppIn != NULL), (mHalIn != NULL),
                (mP1App != NULL), (mPhyAppIn != NULL));
    }
  };

  struct OutGroup {
    SFPIO::Out mDisplay;
    SFPIO::Out mRecord;
    SFPIO::Out mVSS0;
    SFPIO::Out mVSS1;
    SFPIO::Out mFD;
    SFPIO::Out mImg3o;
    SFPIO::Out mAppDepth;
    SFPIO::Out mPhysical;
    std::vector<SFPIO::Out> mExtra;

    IMetadata *mAppOut = NULL;
    IMetadata *mPhyAppOut = NULL;
    IMetadata *mHalOut = NULL;

    template <typename Log>
    void print(Log& log, const char* prefix = NULL) const {
      log.print("(%s)-{", toStr(prefix));
      mDisplay.print(log, "disp");
      mRecord.print(log, "rec");
      mVSS0.print(log, "vss0");
      mVSS1.print(log, "vss1");
      for (const auto& extra : mExtra) {
        extra.print(log, "extra");
      }
      mFD.print(log, "fd");
      mImg3o.print(log, "img3o");
      mAppDepth.print(log, "appDepth");
      mPhysical.print(log, "phy");

      log.print("AppO=%d HalO=%d phyAppO=%d}",
               (mAppOut != NULL), (mHalOut != NULL), (mPhyAppOut != NULL));
    }
  };

  typedef std::map<SFPIO::GroupID, SFPIO::InGroup> GroupInMap;
  typedef std::map<SFPIO::GroupID, SFPIO::OutGroup> GroupOutMap;
  typedef std::map<SENSOR_ID, SFPIO::SensorIn> SensorInMap;
  SensorInMap mSensorIn;
  GroupInMap mGroupIn;
  GroupOutMap mGroupOut;

  template <typename Log>
  void print(Log& log) const;

 private:
  static inline const char* toStr(const char* str) {
    return str ? str : "";
  }
};

inline const char* toName(SFPIO::GroupMode mode) {
  switch (mode) {
  case SFPIO::GroupMode::ONE:       return "gmode_one";
  case SFPIO::GroupMode::BY_SENSOR: return "gmode_sensor";
  case SFPIO::GroupMode::BY_PV_VR:  return "gmode_pv_vr";
  default:                          return "gmode_na";
  }
}

inline const char* toName(SFPIO::GroupID id) {
  switch (id) {
  case SFPIO::GroupID::IN_A:  return "gid_in_a";
  case SFPIO::GroupID::IN_B:  return "gid_in_b";
  case SFPIO::GroupID::IN_C:  return "gid_in_c";
  case SFPIO::GroupID::OUT_A: return "gid_out_a";
  case SFPIO::GroupID::OUT_B: return "gid_out_b";
  default:                    return "gid_na";
  }
}

template <typename Log>
void SFPIO::print(Log& log) const {
  for (const auto& sensorIn : mSensorIn) {
    log.print("sensor(%d):", sensorIn.first.u32());
    sensorIn.second.print(log);
  }
  for (const auto& groupIn : mGroupIn) {
    log.print("group=%s:", toName(groupIn.first));
    groupIn.second.print(log);
  }
  for (const auto& groupOut : mGroupOut) {
    log.print("group=%s:", toName(groupOut.first));
    groupOut.second.print(log);
  }
}

struct SFPConfig {
 public:
  using GroupMode = SFPIO::GroupMode;

 public:
  GroupMode mInGroupMode = GroupMode::ONE;
  GroupMode mOutGroupMode = GroupMode::ONE;
};

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_FEATUREPIPE_SFPIO_TYPE_H_
