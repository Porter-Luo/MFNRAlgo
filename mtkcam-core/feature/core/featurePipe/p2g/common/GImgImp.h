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
 * MediaTek Inc. (C) 2019. All rights reserved.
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

#ifndef FEATURE_CORE_FEATUREPIPE_P2G_COMMON_GIMGIMP_H_
#define FEATURE_CORE_FEATUREPIPE_P2G_COMMON_GIMGIMP_H_

#include <p2g/common/GImg.h>

#include <memory>
#include <mutex>

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

using PPUtil::PPIO;

class GImg_IImageBufferPtr : public GImg {
 public:
  explicit GImg_IImageBufferPtr(mcam::IImageBuffer* img);
  explicit GImg_IImageBufferPtr(mcam::IImageBuffer* img, const OutAttr& attr);
  mcam::IImageBuffer* getBufferPtr() const;
  MUINT32 getTransform() const;
  PPIO toPPIO() const;
  MRectF getCrop() const;
  void setCrop(const MRectF& crop);
  void setPQInfo(IPQInfo_const pqInfo);
  void setTccso(PPUtil::PQTccsoPtr& tccso);
  PPUtil::PQTccsoPtr getTccso() const;
  std::shared_ptr<IBufferPool> getRefPool() const {return nullptr;}
  mcam::Dataspace getColorSpace() const override;
  bool tryRelease(bool isUser) override;

 private:
  PPIO mPPIO;
};

class GImg_PPIO : public GImg {
 public:
  explicit GImg_PPIO(const PPIO& io, IPQInfo_const pqInfo);
  mcam::IImageBuffer* getBufferPtr() const;
  MUINT32 getTransform() const;
  PPIO toPPIO() const;
  MRectF getCrop() const;
  bool isRotate() const;
  void setCrop(const MRectF& crop);
  void setPQInfo(IPQInfo_const pqInfo);
  void setTccso(PPUtil::PQTccsoPtr& tccso);
  PPUtil::PQTccsoPtr getTccso() const;
  std::shared_ptr<IBufferPool> getRefPool() const {return nullptr;}
  mcam::Dataspace getColorSpace() const override;
  bool tryRelease(bool isUser) override;

 private:
  PPIO mPPIO;
};

class GImg_ImgBuffer : public GImg {
 public:
  GImg_ImgBuffer(const ImgBuffer& img,
                 const OutAttr& attr,
                 IPQInfo_const pqInfo);
  // ImgBuffer getImgBuffer() const;
  mcam::IImageBuffer* getBufferPtr() const;
  MUINT32 getTransform() const;
  PPIO toPPIO() const;
  MRectF getCrop() const;
  bool isRotate() const;
  void setCrop(const MRectF& crop);
  void setPQInfo(IPQInfo_const pqInfo);
  void setTccso(PPUtil::PQTccsoPtr& tccso);
  PPUtil::PQTccsoPtr getTccso() const;
  std::shared_ptr<IBufferPool> getRefPool() const {return nullptr;}
  mcam::Dataspace getColorSpace() const override;
  bool tryRelease(bool isUser) override;

 private:
  ImgBuffer mImg;
  PPIO mPPIO;
};

class GImg_IBufferPool : public GImg {
 public:
  GImg_IBufferPool(const std::shared_ptr<IBufferPool>& pool,
                   const GImg::ERASE_T& erase,
                   const OutAttr& attr,
                   const MSize& remakeSize = {0, 0},
                   bool isOdtBuffer = false);
  void acquire(unsigned timeout);
  mcam::IImageBuffer* getBufferPtr() const;
  MUINT32 getTransform() const;
  // ImgBuffer getImgBuffer() const;
  MSize getImgSize() const;
  MSize getRemakeSize() const override;
  PPIO toPPIO() const;
  MRectF getCrop() const;
  void setCrop(const MRectF& crop);
  void setPQInfo(IPQInfo_const pqInfo);
  void setTccso(PPUtil::PQTccsoPtr& tccso);
  PPUtil::PQTccsoPtr getTccso() const;
  std::shared_ptr<IBufferPool> getRefPool() const {return mPool;}
  mcam::Dataspace getColorSpace() const override;
  EImageFormat getImgFormat() const override;
  void updateCacheInfo(size_t cacheId, bool isRepeating,
                       bool extend, bool increase) override;
  bool tryRelease(bool isUser) override;

 private:
  mutable std::mutex mLock;
  mutable std::atomic_bool mIsAcquired = false;
  std::shared_ptr<IBufferPool> mPool;
  GImg::ERASE_T mErase = GImg::NO_ERASE;
  ImgBuffer mImg;
  PPIO mPPIO;
  CacheHelper mCache;
  MSize mRemakeSize;
};

class GImg_IBindLazyPool : public GImg {
 public:
  GImg_IBindLazyPool(const LazyImg& img,
       const std::shared_ptr<IBufferPool>& pool,
       const OutAttr& attr,
       bool isOdtBuffer = false);
  void acquire(unsigned timeout);
  mcam::IImageBuffer* getBufferPtr() const;
  MUINT32 getTransform() const;
  // ImgBuffer getImgBuffer() const;
  MSize getImgSize() const;
  PPIO toPPIO() const;
  MRectF getCrop() const;
  void setCrop(const MRectF& crop);
  void setPQInfo(IPQInfo_const pqInfo);
  void setTccso(PPUtil::PQTccsoPtr& tccso);
  PPUtil::PQTccsoPtr getTccso() const;
  std::shared_ptr<IBufferPool> getRefPool() const {return mPool;}
  mcam::Dataspace getColorSpace() const override;
  bool tryRelease(bool isUser) override;

 private:
  std::shared_ptr<IBufferPool> mPool;
  LazyImg mLazyImg;
  ImgBuffer mImg;
  PPIO mPPIO;
};

class GImg_AISegMapBuffer : public GImg {
 public:
  GImg_AISegMapBuffer(const std::shared_ptr<IAisegContainer>& aisegContainer,
                      const aiseg_map_index_t& aiSegMapIdx,
                      const PPUtil::SENSOR_ID sID,
                      const PPUtil::ClipInfo& p1f0Clip,
                      const unsigned reqNo);
  virtual ~GImg_AISegMapBuffer();
  void acquire(unsigned timeout);
  mcam::IImageBuffer* getBufferPtr() const;
  MUINT32 getTransform() const;
  // ImgBuffer getImgBuffer() const;
  MSize getImgSize() const;
  PPIO toPPIO() const;
  MRectF getCrop() const;
  void setCrop(const MRectF& crop);
  void setPQInfo(IPQInfo_const pqInfo);
  void setTccso(PPUtil::PQTccsoPtr& tccso);
  PPUtil::PQTccsoPtr getTccso() const;
  std::shared_ptr<IBufferPool> getRefPool() const {return nullptr;}
  mcam::Dataspace getColorSpace() const override;
  EImageFormat getImgFormat() const override;
  bool isBufValid() const;
  std::shared_ptr<MCNR::AISegInfo> getAISegInfo();
  bool tryRelease(bool isUser) override;
  bool isCropConsistent();

 private:
  mutable std::mutex mLock;
  mutable std::atomic_bool mIsAcquired = false;
  aiseg_con_query_info_t mQueryInfo;
  aiseg_con_query_out_t mQueryOut;
  std::shared_ptr<IAisegContainer> mAisegContainer;
  aiseg_map_index_t mAiSegMapIdx;
  PPUtil::SENSOR_ID mSensorID;
  PPUtil::ClipInfo mP1F0Clip;
  unsigned mReqNo;
  PPIO mPPIO;
};

void initImgSize(const ImgBuffer& img, const MSize& size);
void erase(const ImgBuffer& img);

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  //  FEATURE_CORE_FEATUREPIPE_P2G_COMMON_GIMGIMP_H_
