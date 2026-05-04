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

#ifndef FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_COMMON_GIMG_H_
#define FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_COMMON_GIMG_H_

#include <fpipe/ImageBufferPool.h>
#include <mtkcam-core/feature/pputil/PPIO_type.h>
#include <mtkcam-interfaces/feature/mcnr/MCNR_type.h>
#include <p2g/common/Lazy.h>
#include <mtkcam-core/feature/aiseg/aiseg_hal.h>
#include <../../mtkcam-core/feature/common/aiseg/IAisegContainer.h>
#include <p2g/common/BufferCacheHelper.h>

#include <memory>
#include <vector>

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

class GImg;
using LazyImg = ILazy<GImg>;

class GImg {
 public:
  using PPIO = PPUtil::PPIO;
  using OutAttr = PPUtil::OutAttr;
  using IPQInfo_const = PPUtil::IPQInfo_const;

 public:
  enum class ERASE_T { ERASE, NO_ERASE, SW_ERASE };
  static constexpr ERASE_T ERASE = ERASE_T::ERASE;
  static constexpr ERASE_T NO_ERASE = ERASE_T::NO_ERASE;
  static constexpr ERASE_T SW_ERASE = ERASE_T::SW_ERASE;

 public:
  explicit GImg(bool isOdtBuffer = false);
  virtual ~GImg();
  virtual void acquire(unsigned timeout = 0);
  virtual bool syncCache(const mcam::CacheCtrl& ctrl);
  virtual bool erase();
  virtual mcam::IImageBuffer* getBufferPtr() const = 0;
  virtual EImageFormat getImgFormat() const;
  virtual MSize getImgSize() const;
  virtual MUINT32 getTransform() const = 0;
  /**
   * How large can this buffer hold a image. It's different from image size,
   * which can be set by setExtParam. This size doesn't include any pixel or
   * stride alignment, as it's already controlled by pool.
   */
  virtual MSize getRemakeSize() const;
  virtual MINT64 getTimestamp() const;
  virtual void setTimestamp(MINT64 timestmap);
  virtual bool isOdtBuffer() const;
  virtual void setPQInfo(IPQInfo_const pqInfo) = 0;
  virtual void setTccso(PPUtil::PQTccsoPtr& tccso) = 0;
  virtual PPUtil::PQTccsoPtr getTccso() const = 0;
  virtual void setCrop(const MRectF& crop) = 0;

  virtual PPIO toPPIO() const = 0;
  virtual MRectF getCrop() const = 0;
  virtual bool isRotate() const;
  virtual std::shared_ptr<IBufferPool> getRefPool() const = 0;
  virtual mcam::Dataspace getColorSpace() const = 0;

  virtual void setBufStatus(bool isValid);
  virtual bool isBufValid() const;
  virtual std::shared_ptr<MCNR::AISegInfo> getAISegInfo();

  virtual void updateCacheInfo(size_t cacheId, bool isRepeating,
                               bool extend = false, bool increase = true);
  virtual bool tryRelease(bool isUser = true);

 public:
  static LazyImg make(mcam::IImageBuffer* img);
  static std::vector<LazyImg> make(
    const std::vector<mcam::IImageBuffer*>& imgs);
  static LazyImg make(mcam::IImageBuffer* img,
                      const OutAttr& attr,
                      IPQInfo_const pqInfo = nullptr);
  static LazyImg make(const PPIO& ppio, IPQInfo_const pqInfo);
  static LazyImg make(const LazyImg& img,
                      const IBufferPoolPtr& pool,
                      const OutAttr& attr,
                      bool isOdtBuffer = false);
  static std::vector<LazyImg> make(const std::vector<PPIO>& ioList,
                                   IPQInfo_const pqInfo);
  static LazyImg make(const ImgBuffer& img,
                      const OutAttr& attr = OutAttr(),
                      IPQInfo_const pqInfo = nullptr);
  static LazyImg make(const IBufferPoolPtr& pool,
                      const ERASE_T& erase,
                      const OutAttr& attr,
                      const MSize& remakeSize = {0, 0},
                      bool isOdtBuffer = false);
  static LazyImg make(std::shared_ptr<IAisegContainer>& aisegContainer,
                      const aiseg_map_index_t& aiSegMapIdx,
                      const PPUtil::SENSOR_ID sID,
                      const PPUtil::ClipInfo& p1f0Clip,
                      const unsigned reqNo);
  static std::vector<LazyImg> makeBatch(const IBufferPoolPtr& pool,
                                        size_t count,
                                        const ERASE_T& erase,
                                        const OutAttr& attr);

 private:
  bool mIsOdtBuffer = false;
  bool mIsBufValid = true;

 protected:
  bool mNeedSync = true;
};

mcam::IImageBuffer* peek(const LazyImg& img);
mcam::IImageBuffer* acquirePeek(const LazyImg& img);
bool syncCache(const LazyImg& img, const mcam::CacheCtrl& ctrl);
MSize getImgSize(const LazyImg& img);
LazyImg getFirst(const std::vector<LazyImg>& imgs);
LazyImg get(const std::vector<LazyImg>& imgs, size_t index);
bool isUFBC(const LazyImg& img);

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_COMMON_GIMG_H_
