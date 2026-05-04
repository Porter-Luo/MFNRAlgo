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

#include <mtkcam-core/feature/pputil/ImgUtil.h>
#include <p2g/common/GImg.h>

#include <memory>
#include <vector>

#include "GImgImp.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

GImg::GImg(bool isOdtBuffer) : mIsOdtBuffer(isOdtBuffer) {}

GImg::~GImg() {}

void GImg::acquire(unsigned timeout) {
  (void)timeout;
}

bool GImg::syncCache(const mcam::CacheCtrl& ctrl) {
  bool ret = true;
  if (mNeedSync) {
    mNeedSync = false;
    mcam::IImageBuffer* ptr = getBufferPtr();
    ret = ptr && ptr->syncCache(ctrl);
  }
  return ret;
}

bool GImg::erase() {
  return PPUtil::erase(getBufferPtr());
}

EImageFormat GImg::getImgFormat() const {
  return PPUtil::getImgFormat(getBufferPtr());
}

MSize GImg::getImgSize() const {
  return PPUtil::getImgSize(getBufferPtr());
}

MSize GImg::getRemakeSize() const {
  return getImgSize();
}

MINT64 GImg::getTimestamp() const {
  return PPUtil::getTimestamp(getBufferPtr());
}

void GImg::setTimestamp(MINT64 timestamp) {
  PPUtil::setTimestamp(getBufferPtr(), timestamp);
}

bool GImg::isOdtBuffer() const {
  return mIsOdtBuffer;
}

bool GImg::isRotate() const {
  return false;
}

void GImg::setBufStatus(bool isValid) {
  mIsBufValid = isValid;
}

bool GImg::isBufValid() const {
  return mIsBufValid;
}

std::shared_ptr<MCNR::AISegInfo> GImg::getAISegInfo() {
  return std::make_shared<MCNR::AISegInfo>();
}

void GImg::updateCacheInfo(size_t cacheId, bool isRepeating,
                          bool extend,  bool increase) {
  (void)cacheId;
  (void)isRepeating;
  (void)increase;
  (void)extend;
}

bool GImg::tryRelease(bool isUser) {
  (void)isUser;
  return false;
}

LazyImg GImg::make(mcam::IImageBuffer* img) {
  return img ? makeLazy<GImg_IImageBufferPtr>(img) : NULL;
}

std::vector<LazyImg> GImg::make(const std::vector<mcam::IImageBuffer*>& imgs) {
  std::vector<LazyImg> retImgs;
  retImgs.reserve(imgs.size());
  for (mcam::IImageBuffer* img : imgs) {
    retImgs.emplace_back(GImg::make(img));
  }
  return retImgs;
}

LazyImg GImg::make(mcam::IImageBuffer* img,
                   const OutAttr& attr,
                   IPQInfo_const pqInfo) {
  return img ? make(PPUtil::PPIO(img, attr), pqInfo) : NULL;
}

LazyImg GImg::make(const PPUtil::PPIO& ppio, IPQInfo_const pqInfo) {
  return ppio ? makeLazy<GImg_PPIO>(ppio, pqInfo) : NULL;
}

std::vector<LazyImg> GImg::make(const std::vector<PPUtil::PPIO>& ioList,
                                IPQInfo_const pqInfo) {
  std::vector<LazyImg> imgs;
  imgs.reserve(ioList.size());
  for (const PPUtil::PPIO& io : ioList) {
    if (io) imgs.emplace_back(make(io, pqInfo));
  }
  return imgs;
}

LazyImg GImg::make(const ImgBuffer& img,
                   const OutAttr& attr,
                   IPQInfo_const pqInfo) {
  return img ? makeLazy<GImg_ImgBuffer>(img, attr, pqInfo) : NULL;
}

LazyImg GImg::make(const std::shared_ptr<IBufferPool>& pool,
                   const ERASE_T& erase,
                   const OutAttr& attr,
                   const MSize& remakeSize,
                   bool isOdtBuffer) {
  return pool ? makeLazy<GImg_IBufferPool>(
    pool, erase, attr, remakeSize, isOdtBuffer) : NULL;
}

LazyImg
GImg::make(const LazyImg& img,
            const std::shared_ptr<IBufferPool>& pool,
            const OutAttr& attr,
            bool isOdtBuffer) {
  return img && pool ?
            makeLazy<GImg_IBindLazyPool>(img, pool, attr, isOdtBuffer) :
            NULL;
}

LazyImg GImg::make(std::shared_ptr<IAisegContainer>& aisegContainer,
                    const aiseg_map_index_t& aiSegMapIdx,
                    const PPUtil::SENSOR_ID sID,
                    const PPUtil::ClipInfo& p1f0Clip,
                    const unsigned reqNo) {
  return aisegContainer ?
      makeLazy<GImg_AISegMapBuffer>(aisegContainer, aiSegMapIdx, sID, p1f0Clip,
                                    reqNo) :
      NULL;
}

std::vector<LazyImg> GImg::makeBatch(const std::shared_ptr<IBufferPool>& pool,
                                     size_t count,
                                     const ERASE_T& erase,
                                     const OutAttr& attr) {
  std::vector<LazyImg> batch;
  if (pool) {
    std::vector<ImgBuffer> imgBuffers = pool->requestBatch(count);
    batch.reserve(imgBuffers.size());
    for (const auto& imgBuf : imgBuffers) {
      if (erase == ERASE_T::ERASE) {
        P2G::erase(imgBuf);
      }
      initImgSize(imgBuf, attr.mScale);
      batch.push_back(make(imgBuf, attr));
    }
  }
  return batch;
}

mcam::IImageBuffer* peek(const LazyImg& img) {
  return img ? img->getBufferPtr() : NULL;
}

mcam::IImageBuffer* acquirePeek(const LazyImg& img) {
  mcam::IImageBuffer* out = NULL;
  if (img) {
    img->acquire();
    out = img->getBufferPtr();
  }
  return out;
}

bool syncCache(const LazyImg& img, const mcam::CacheCtrl& ctrl) {
  return img && img->syncCache(ctrl);
}

MSize getImgSize(const LazyImg& img) {
  return img ? img->getImgSize() : MSize();
}

LazyImg getFirst(const std::vector<LazyImg>& imgs) {
  return !imgs.empty() ? imgs[0] : NULL;
}

LazyImg get(const std::vector<LazyImg>& imgs, size_t index) {
  return index < imgs.size() ? imgs[index] : NULL;
}

bool isUFBC(const LazyImg& img) {
  EImageFormat fmt = img ? img->getImgFormat() : eImgFmt_UNKNOWN;
  return NSCam::isHalUfbcYuv2PFormat(fmt);
}

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
