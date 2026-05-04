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

#include "common/GImgImp.h"
#include <mtkcam-core/feature/pputil/ImgUtil.h>
#include <mtkcam-core/feature/pputil/TimerUtil.h>

#include <memory>

#include "../DebugControl.h"
#define PIPE_CLASS_TAG "GImg"
#define PIPE_TRACE TRACE_P2G_GIMG
#include "fpipe/PipeLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2G_COMMON);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

void initImgSize(const ImgBuffer& img, const MSize& size) {
  if (img && size.size() && (img->getImgSize() != size)) {
    img->setExtParam(size);
  }
}

void erase(const ImgBuffer& img) {
  if (img) {
    mcam::IImageBuffer* ptr = img->getBufPtr();
    PPUtil::erase(ptr);
  }
}

GImg_IImageBufferPtr::GImg_IImageBufferPtr(mcam::IImageBuffer* img)
  : mPPIO(img) {}

GImg_IImageBufferPtr::GImg_IImageBufferPtr(mcam::IImageBuffer* img,
                                           const OutAttr& attr)
    : mPPIO(img) {
  mPPIO.mOutAttr = attr;
}

mcam::IImageBuffer* GImg_IImageBufferPtr::getBufferPtr() const {
  return mPPIO.mBuffer;
}

MUINT32 GImg_IImageBufferPtr::getTransform() const {
  return mPPIO.getTransform();
}

PPIO GImg_IImageBufferPtr::toPPIO() const {
  return mPPIO;
}

void GImg_IImageBufferPtr::setPQInfo(IPQInfo_const pqInfo) {
  MY_LOGV("%s", PPUtil::PQInfo::toString(pqInfo.get()).c_str());
  mPPIO.setPQInfo(pqInfo);
}

void GImg_IImageBufferPtr::setTccso(PPUtil::PQTccsoPtr& tccso) {
  mPPIO.setTccso(tccso);
}

PPUtil::PQTccsoPtr GImg_IImageBufferPtr::getTccso() const {
  return mPPIO.getTccso();
}

MRectF GImg_IImageBufferPtr::getCrop() const {
  return mPPIO.mOutAttr.mCrop;
}

void GImg_IImageBufferPtr::setCrop(const MRectF& crop) {
  mPPIO.mOutAttr.mCrop = crop;
}

mcam::Dataspace GImg_IImageBufferPtr::getColorSpace() const {
  return mPPIO.mBuffer ?
         static_cast<mcam::Dataspace>(mPPIO.mBuffer->getColorSpace()) :
         mcam::Dataspace::UNKNOWN;
}

bool GImg_IImageBufferPtr::tryRelease(bool isUser) {
  (void)isUser;
  mPPIO.setTccso(nullptr);
  return false;
}

GImg_PPIO::GImg_PPIO(const PPIO& io, IPQInfo_const pqInfo) : mPPIO(io) {
  mPPIO.setPQInfo(pqInfo);
}

mcam::IImageBuffer* GImg_PPIO::getBufferPtr() const {
  return mPPIO.mBuffer;
}

MUINT32 GImg_PPIO::getTransform() const {
  return mPPIO.getTransform();
}

PPIO GImg_PPIO::toPPIO() const {
  return mPPIO;
}

void GImg_PPIO::setPQInfo(IPQInfo_const pqInfo) {
  MY_LOGV("%s", PPUtil::PQInfo::toString(pqInfo.get()).c_str());
  mPPIO.setPQInfo(pqInfo);
}

void GImg_PPIO::setTccso(PPUtil::PQTccsoPtr& tccso) {
  mPPIO.setTccso(tccso);
}

PPUtil::PQTccsoPtr GImg_PPIO::getTccso() const {
  return mPPIO.getTccso();
}

MRectF GImg_PPIO::getCrop() const {
  return mPPIO.mOutAttr.mCrop;
}

void GImg_PPIO::setCrop(const MRectF& crop) {
  mPPIO.mOutAttr.mCrop = crop;
}

bool GImg_PPIO::isRotate() const {
  return mPPIO.mOutAttr.isRotate();
}

bool GImg_PPIO::tryRelease(bool isUser) {
  (void)isUser;
  mPPIO.setTccso(nullptr);
  return false;
}

mcam::Dataspace GImg_PPIO::getColorSpace() const {
  return mPPIO.mBuffer ?
         static_cast<mcam::Dataspace>(mPPIO.mBuffer->getColorSpace()) :
         mcam::Dataspace::UNKNOWN;
}

GImg_ImgBuffer::GImg_ImgBuffer(const ImgBuffer& img,
                               const OutAttr& attr,
                               IPQInfo_const pqInfo)
    : mImg(img) {
  mPPIO.mBuffer = img ? img->getBufPtr() : NULL;
  mPPIO.mOutAttr = attr;
  mPPIO.setPQInfo(pqInfo);
  initImgSize(mImg, mPPIO.mOutAttr.mScale);
}

mcam::IImageBuffer* GImg_ImgBuffer::getBufferPtr() const {
  return mPPIO.mBuffer;
}

MUINT32 GImg_ImgBuffer::getTransform() const {
  return mPPIO.getTransform();
}


PPIO GImg_ImgBuffer::toPPIO() const {
  return mPPIO;
}

void GImg_ImgBuffer::setPQInfo(IPQInfo_const pqInfo) {
  MY_LOGV("%s", PPUtil::PQInfo::toString(pqInfo.get()).c_str());
  mPPIO.setPQInfo(pqInfo);
}

void GImg_ImgBuffer::setTccso(PPUtil::PQTccsoPtr& tccso) {
  mPPIO.setTccso(tccso);
}

PPUtil::PQTccsoPtr GImg_ImgBuffer::getTccso() const {
  return mPPIO.getTccso();
}

MRectF GImg_ImgBuffer::getCrop() const {
  return mPPIO.mOutAttr.mCrop;
}

void GImg_ImgBuffer::setCrop(const MRectF& crop) {
  mPPIO.mOutAttr.mCrop = crop;
}

bool GImg_ImgBuffer::isRotate() const {
  return mPPIO.mOutAttr.isRotate();
}

mcam::Dataspace GImg_ImgBuffer::getColorSpace() const {
  return mPPIO.mBuffer ?
         static_cast<mcam::Dataspace>(mPPIO.mBuffer->getColorSpace()) :
         mcam::Dataspace::UNKNOWN;
}

bool GImg_ImgBuffer::tryRelease(bool isUser) {
  return isUser;
}

GImg_IBufferPool::GImg_IBufferPool(const std::shared_ptr<IBufferPool>& pool,
                                   const GImg::ERASE_T& erase,
                                   const OutAttr& attr,
                                   const MSize& remakeSize,
                                   bool isOdtBuffer)
  : GImg(isOdtBuffer)
  , mPool(pool)
  , mErase(erase)
  , mCache(this, pool->getName()) {
  mPPIO.mOutAttr = attr;
  mRemakeSize = !!remakeSize ? remakeSize : GImg_IBufferPool::getImgSize();
}

void GImg_IBufferPool::acquire(unsigned timeout) {
  (void)timeout;
  TRACE_FUNC_ENTER();
  if (!mIsAcquired) {
    std::lock_guard<std::mutex> lock(mLock);
    TRACE_FUNC("this(%p) mImg(%p) mPool(%p)", this, mImg.get(), mPool.get());
    if (!mImg && mPool) {
      unsigned elapsed = 0;
      PPUtil::Timer timer(true);
      mImg = mPool->requestIIBuffer();
      auto remake = mImg->remakeBuffer(mRemakeSize);
      mImg = remake ? remake : mImg;
      elapsed = timer.getRunningMS();
      if (elapsed >= 5) {
        MY_LOGD("%s acquire buffer in %d ms", mPool->getName(), elapsed);
      }
      initImgSize(mImg, mPPIO.mOutAttr.mScale);
      mPPIO.mBuffer = mImg->getBufPtr();
      TRACE_FUNC("mImg(%p) mPPIO.mBuffer(%p)", mImg.get(), mPPIO.mBuffer);
      if (mErase == GImg::ERASE && mPPIO.mBuffer) {
        PPUtil::erase(mPPIO.mBuffer);
        mPPIO.mBuffer->syncCache(mcam::eCACHECTRL_FLUSH);
      } else if (mErase == GImg::SW_ERASE && mPPIO.mBuffer) {
        PPUtil::erase(mPPIO.mBuffer);
      }
    }
    mIsAcquired = true;
  }
  TRACE_FUNC_EXIT();
}

PPIO GImg_IBufferPool::toPPIO() const {
  return mPPIO;
}

void GImg_IBufferPool::setPQInfo(IPQInfo_const pqInfo) {
  MY_LOGV("pool %s, %s", mPool->getName(),
          PPUtil::PQInfo::toString(pqInfo.get()).c_str());
  mPPIO.setPQInfo(pqInfo);
}

void GImg_IBufferPool::setTccso(PPUtil::PQTccsoPtr& tccso) {
  mPPIO.setTccso(tccso);
}

PPUtil::PQTccsoPtr GImg_IBufferPool::getTccso() const {
  return mPPIO.getTccso();
}

mcam::IImageBuffer* GImg_IBufferPool::getBufferPtr() const {
  return mPPIO.mBuffer;
}

MUINT32 GImg_IBufferPool::getTransform() const {
  return mPPIO.getTransform();
}


MRectF GImg_IBufferPool::getCrop() const {
  return mPPIO.mOutAttr.mCrop;
}

void GImg_IBufferPool::setCrop(const MRectF& crop) {
  mPPIO.mOutAttr.mCrop = crop;
}

MSize GImg_IBufferPool::getImgSize() const {
  MSize scale = mPPIO.mOutAttr.mScale;
  return scale.size() ? scale : mPPIO.getImgSize();
}

MSize GImg_IBufferPool::getRemakeSize() const {
  return mRemakeSize;
}

mcam::Dataspace GImg_IBufferPool::getColorSpace() const {
  return mPPIO.mBuffer ?
         static_cast<mcam::Dataspace>(mPPIO.mBuffer->getColorSpace()) :
         (mPool ? mPool->getColorSpace() : mcam::Dataspace::UNKNOWN);
}

EImageFormat GImg_IBufferPool::getImgFormat() const {
  return mPPIO.mBuffer ?
         PPUtil::getImgFormat(mPPIO.mBuffer) :
         (mPool ? mPool->getImageFormat() : eImgFmt_UNKNOWN);
}

void GImg_IBufferPool::updateCacheInfo(size_t cacheId, bool isRepeating,
                                       bool extend, bool increase) {
  mCache.updateCacheInfo(cacheId, isRepeating, extend, increase);
}

bool GImg_IBufferPool::tryRelease(bool isUser) {
  if (mCache.isAllUserDone(isUser)) {
    mImg = nullptr;
    mIsAcquired = false;
    mNeedSync = true;
  }
  return (mCache.getTotalUseCount() == 0);
}

GImg_IBindLazyPool::
GImg_IBindLazyPool(const LazyImg& img,
                   const std::shared_ptr<IBufferPool>& pool,
                   const OutAttr& attr,
                   bool isOdtBuffer)
  : GImg(isOdtBuffer)
  , mPool(pool) {
  mPPIO.mOutAttr = attr;
  mLazyImg = img;  // keep buffer life cycle
  mPPIO.mBuffer = mLazyImg->getBufferPtr();
}

void GImg_IBindLazyPool::acquire(unsigned timeout) {
  (void)timeout;
}


PPIO GImg_IBindLazyPool::toPPIO() const {
  return mPPIO;
}

void GImg_IBindLazyPool::setPQInfo(IPQInfo_const pqInfo) {
  MY_LOGV("pool %s, %s", mPool->getName(),
          PPUtil::PQInfo::toString(pqInfo.get()).c_str());
  mPPIO.setPQInfo(pqInfo);
}

void GImg_IBindLazyPool::setTccso(PPUtil::PQTccsoPtr& tccso) {
  mPPIO.setTccso(tccso);
}

PPUtil::PQTccsoPtr GImg_IBindLazyPool::getTccso() const {
  return mPPIO.getTccso();
}

mcam::IImageBuffer* GImg_IBindLazyPool::getBufferPtr() const {
  return mPPIO.mBuffer;
}

MUINT32 GImg_IBindLazyPool::getTransform() const {
  return mPPIO.getTransform();
}


MRectF GImg_IBindLazyPool::getCrop() const {
  return mPPIO.mOutAttr.mCrop;
}

void GImg_IBindLazyPool::setCrop(const MRectF& crop) {
  (void)crop;
}

MSize GImg_IBindLazyPool::getImgSize() const {
  return mPPIO.getImgSize();
}

mcam::Dataspace GImg_IBindLazyPool::getColorSpace() const {
  return mPPIO.mBuffer ?
         static_cast<mcam::Dataspace>(mPPIO.mBuffer->getColorSpace()) :
         (mPool ? mPool->getColorSpace() : mcam::Dataspace::UNKNOWN);
}

bool GImg_IBindLazyPool::tryRelease(bool isUser) {
  (void)isUser;
  mPPIO.setTccso(nullptr);
  mImg = nullptr;
  mLazyImg = nullptr;
  return false;
}

GImg_AISegMapBuffer::GImg_AISegMapBuffer(
                      const std::shared_ptr<IAisegContainer>& aisegContainer,
                      const aiseg_map_index_t& aiSegMapIdx,
                      const PPUtil::SENSOR_ID sID,
                      const PPUtil::ClipInfo& p1f0Clip,
                      const unsigned reqNo)
  : mAisegContainer(aisegContainer),
    mAiSegMapIdx(aiSegMapIdx),
    mSensorID(sID),
    mP1F0Clip(p1f0Clip),
    mReqNo(reqNo) {
      mQueryInfo.sensor_idx = -1;
      mQueryInfo.request_id = 0;
    }

GImg_AISegMapBuffer::~GImg_AISegMapBuffer() {
  if (mAisegContainer) {
    TRACE_FUNC("query_unlock for request_id(%ld) AISegMap",
                mQueryOut.aiseg_output.request_id);
    mAisegContainer->query_unlock(mQueryInfo);
  }
}

bool GImg_AISegMapBuffer::isCropConsistent() {
  if (mAiSegMapIdx == AISEG_MAP_NOT_SUPPORT || mAiSegMapIdx < 0) return false;

  const auto& aiSegCrop = mQueryOut.aiseg_output.map_buf[mAiSegMapIdx].crop;
  auto p1f0ClipWidth = mP1F0Clip.mX1Y0.x - mP1F0Clip.mX0Y0.x;
  auto p1f0ClipHeight = mP1F0Clip.mX1Y1.y - mP1F0Clip.mX1Y0.y;
  return (aiSegCrop.x == mP1F0Clip.mX0Y0.x) &&
         (aiSegCrop.y == mP1F0Clip.mX0Y0.y) &&
         (aiSegCrop.width == p1f0ClipWidth) &&
         (aiSegCrop.height == p1f0ClipHeight);
}

void GImg_AISegMapBuffer::acquire(unsigned timeout) {
  (void)timeout;
  TRACE_FUNC_ENTER();

  if (!mIsAcquired && mAiSegMapIdx != AISEG_MAP_NOT_SUPPORT) {
    std::lock_guard<std::mutex> lock(mLock);
    mQueryInfo.sensor_idx = mSensorID.i32();
    mQueryInfo.request_id = mReqNo;
    mAisegContainer->query_output(mQueryInfo, mQueryOut);
    mPPIO.mBuffer = isCropConsistent() ?
          mQueryOut.aiseg_output.map_buf[mAiSegMapIdx].semantic_buf.get() :
          mQueryOut.default_map.get();
    // update requset_id from queried AISegInfo
    mQueryInfo.request_id = mQueryOut.aiseg_output.request_id;
    TRACE_FUNC("this(%p) mPPIO.mBuffer(%p) ReqNo(%u) "
               "mQueryInfo.request_id(%ld)",
               this, mPPIO.mBuffer, mReqNo, mQueryInfo.request_id);
    mIsAcquired = true;
  }
  TRACE_FUNC_EXIT();
}

mcam::IImageBuffer* GImg_AISegMapBuffer::getBufferPtr() const {
  return mPPIO.mBuffer;
}

MUINT32 GImg_AISegMapBuffer::getTransform() const {
  return mPPIO.getTransform();
}


MSize GImg_AISegMapBuffer::getImgSize() const {
  return mPPIO.getImgSize();
}

PPIO GImg_AISegMapBuffer::toPPIO() const {
  return mPPIO;
}

MRectF GImg_AISegMapBuffer::getCrop() const {
  return MRectF(0, 0);
}

void GImg_AISegMapBuffer::setCrop(const MRectF& crop) {
  (void)crop;
}

void GImg_AISegMapBuffer::setPQInfo(IPQInfo_const pqInfo) {
  mPPIO.setPQInfo(pqInfo);
}

void GImg_AISegMapBuffer::setTccso(PPUtil::PQTccsoPtr& tccso) {
  mPPIO.setTccso(tccso);
}

PPUtil::PQTccsoPtr GImg_AISegMapBuffer::getTccso() const {
  return mPPIO.getTccso();
}

mcam::Dataspace GImg_AISegMapBuffer::getColorSpace() const {
  return mPPIO.mBuffer ?
         static_cast<mcam::Dataspace>(mPPIO.mBuffer->getColorSpace()) :
         mcam::Dataspace::UNKNOWN;
}

EImageFormat GImg_AISegMapBuffer::getImgFormat() const {
  return mPPIO.mBuffer ?
         PPUtil::getImgFormat(mPPIO.mBuffer) : eImgFmt_UNKNOWN;
}

bool GImg_AISegMapBuffer::isBufValid() const {
  return mQueryOut.aiseg_output.is_output_valid;
}

std::shared_ptr<MCNR::AISegInfo> GImg_AISegMapBuffer::getAISegInfo() {
  std::shared_ptr<MCNR::AISegInfo> aisegInfo =
                                        std::make_shared<MCNR::AISegInfo>();
  MY_LOGF_IF((mAiSegMapIdx == AISEG_MAP_NOT_SUPPORT || mAiSegMapIdx < 0),
             "get AISegInfo fail because invalid AiSegMapIdx !");

  auto& aisegOutput = mQueryOut.aiseg_output;
  aisegInfo->mReqNo = aisegOutput.request_id;
  aisegInfo->mWidth = aisegOutput.map_buf[mAiSegMapIdx].map_width;
  aisegInfo->mHeight = aisegOutput.map_buf[mAiSegMapIdx].map_height;
  aisegInfo->mAISegMapValid = aisegOutput.is_output_valid;
  aisegInfo->mCvOffset = aisegOutput.map_buf[mAiSegMapIdx].cv_offset;
  aisegInfo->mLabelOffset = aisegOutput.map_buf[mAiSegMapIdx].label_offset;
  aisegInfo->mSemanticClassVer =
                      aisegOutput.map_buf[mAiSegMapIdx].semantic_class_ver;
  aisegInfo->mpAISegDetectInfo = &(aisegOutput.det_info);
  return aisegInfo;
}

bool GImg_AISegMapBuffer::tryRelease(bool isUser) {
  (void)isUser;
  return true;
}

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
