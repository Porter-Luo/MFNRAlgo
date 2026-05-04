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

#ifndef PIPELINE_HWNODE_P2_P2_UTIL_H_
#define PIPELINE_HWNODE_P2_P2_UTIL_H_

#include <map>
#include <memory>
#include <list>
#include <string>
#include <utility>
#include <vector>

#include "P2_Request.h"
#include "mtkcam-core/feature/featurePipe/IStreamingFeaturePipe.h"
#include "mtkcam-core/feature/utils/p2/P2Pack.h"
#include "mtkcam-core/feature/utils/p2/P2Data.h"


namespace P2 {

class P2Util {
 public:
  class SensorIn {
   public:
    struct Img {
      std::shared_ptr<P2Img> mBuf = nullptr;
      MRectF mClip;
      Img() {}
      Img(const std::shared_ptr<P2Img>& buf, const MRectF& clip)
          : mBuf(buf), mClip(clip) {}
      MBOOL valid() const { return mBuf != nullptr; }
      MSize getSize() const { return mBuf ? mBuf->getImgSize() : MSize(); }
      ID_IMG getMirrorID() const { return mBuf ? mBuf->getMirrorID() : NO_IMG; }
      const char* getMirrorName() const {
        return mirrorToName(getMirrorID());
      }
      MVOID clear() { mBuf = nullptr; }
    };
    SensorIn() {}
    ~SensorIn() {}
    MVOID setSensorID(MUINT32 sensorID);
    MUINT32 getSensorID() const;
    MSize getSensorSize() const;
    MBOOL useCropRatio() const;
    MVOID addCropRatio(const char* name, const float cropRatio);
    MVOID addCropRatio(const char* name,
                       const float widthCropRatio,
                       const float heightCropRatio);
    MSizeF getCropRatio() const;
    const std::shared_ptr<Cropper>& getCropper() const;
    MVOID releaseAllImg();
    MVOID releaseAllMeta();

   public:
    /* Remember to add clear in releaseAllImg & releaseAllMeta */
    Img mYuv1;
    Img mYuv2;
    Img mYuv3;
    Img mYuv4;
    Img mYuv5;
    Img mME0;
    Img mExtME0;
    Img mSATRef;
    Img mFE;
    Img mDepth;
    Img mPreDepth;
    Img mAIStream;
    Img mVainrRaw;
    Img mP1Stt;
    Img mPreME0;
    Img mPreExtME0;

    std::shared_ptr<P2Meta> mAppIn = nullptr;
    std::shared_ptr<P2Meta> mHalIn = nullptr;
    std::shared_ptr<P2Meta> mEarlyHalIn = nullptr;
    std::shared_ptr<P2Meta> mP1AppIn = nullptr;
    std::shared_ptr<P2Meta> mAppPhyIn = nullptr;
    P2Pack mP2Pack;

   private:
    MUINT32 mSensorID = INVALID_SENSOR_ID;
    MBOOL mUseCropRatio = MFALSE;
    MSizeF mCropRatio = MSizeF(1.0f, 1.0f);
  };

  class P2SOutImg {
   public:
    P2SOutImg(MUINT32 sensorId, const std::shared_ptr<P2Img>& pImg);
    ~P2SOutImg() {}
    MUINT32 getSensorID() const;
    void  setSensorID(MUINT32 sensorID);
    void  setCrop(MUINT32 sensorID, const MRectF &crop);
    std::list<MUINT32> getSensorIDs() const;
    const MRectF& getCrop() const;
    const MRectF& getCrop(MUINT32 sensorID) const;
    MVOID setIsFD(MBOOL isFDBuffer);
    MVOID setIsAppDepth(MBOOL isAppDepth);
    MVOID setIsFullOut(MBOOL isFull);
    MBOOL isDisplay() const;
    MBOOL isRecord() const;
    MBOOL isVss() const;
    MBOOL isThumbnail() const;
    MBOOL isPhysical() const;
    MBOOL isFD() const;
    MBOOL isAppDepth() const;
    MBOOL isFullOut() const;
    MSize getSize() const;
    MUINT32 getTransform() const;
    ID_IMG getSrcID() const;
    const char* getName() const;
    const P2AppStreamInfo getAppStreamInfo() const;

   public:
    std::shared_ptr<P2Img> mImg;

   private:
    MUINT32 mSensorID = 0;
    MBOOL mFD = MFALSE;
    MBOOL mAppDepth = MFALSE;
    MBOOL mFullOut = MFALSE;
    std::map<MUINT32, MRectF> mCrops;
  };
};

class Pool {
 public:
  Pool();
  ~Pool();
  MVOID create(const char* name, NSCam::EImageFormat fmt, const MSize& size);
  MVOID destroy();
  std::shared_ptr<mcam::IImageBuffer> getBuffer() const;

 private:
  std::string mName;
  std::shared_ptr<mcam::IImageBuffer> mBuffer;
};

MBOOL copyImageBuffer(mcam::IImageBuffer* src, mcam::IImageBuffer* dst);

}  // namespace P2

#endif  // PIPELINE_HWNODE_P2_P2_UTIL_H_
