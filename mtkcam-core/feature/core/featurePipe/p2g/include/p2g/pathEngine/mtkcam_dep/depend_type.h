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

#ifndef FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_PATHENGINE_MTKCAM_DEP_DEPEND_TYPE_H_
#define FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_PATHENGINE_MTKCAM_DEP_DEPEND_TYPE_H_

#ifdef _LOCAL_HOST_UT_
#error "should not include for HOST UT"
#endif  // _LOCAL_HOST_UT_

#include <mtkcam-interfaces/def/common.h>
#include <mtkcam-interfaces/utils/metadata/IMetadata.h>
#include <mtkcam-interfaces/utils/std/ULogDef.h>

#include <mtkcam-core/feature/pputil/PropUtil.h>
#include <mtkcam-core/feature/pputil/LogString.h>
#include <mtkcam-core/hw/imgstream/IImgStream.h>

#include <p2g/common/BufferPoolCtrl.h>
#include <p2g/common/GImg.h>
#include <p2g/common/GSync.h>
#include <p2g/common/Lazy.h>
#include <p2g/common/PassData.h>
#include <p2g/common/BPMap.h>

#include <utility>
#include <vector>
#include <list>
#include <memory>

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

class GImg;

using IMetadataPtr = IMetadata*;
using LazyImg = ILazy<GImg>;
using LazyImgV = std::vector<LazyImg>;
using LazyImgPool = BufferPoolCtrl;
using PPUtil::property_get_int32;
using PPUtil::property_get_bool;

bool operator>(const MSize& lhs, const MSize& rhs);
bool operator>=(const MSize& lhs, const MSize& rhs);
bool operator<(const MSize& lhs, const MSize& rhs);
bool operator<=(const MSize& lhs, const MSize& rhs);

// internal API for PathEngine
namespace Hide {

template <typename T>
ILazy<T> reqLazy(const LazyDataPool<T>& pool) {
  return pool.makeLazyData();
}

template <typename T>
bool isValid(const LazyDataPool<T>& pool) {
  return pool.isValid();
}

LazyImg makeLazyImg(const LazyImgPool& pool,
                    const GImg::ERASE_T& erase = GImg::NO_ERASE);

LazyImg makeLazyImg(const LazyImgPool& pool,
                    const MSize& size,
                    const GImg::ERASE_T& erase = GImg::NO_ERASE);

LazyImg makeLazyImg(const LazyImgPool& pool,
                    const MSize& size,
                    const MRect& crop,
                    const GImg::ERASE_T& erase = GImg::NO_ERASE);

LazyImg makeLazyImg(const LazyImgPool& pool,
                    const MSize& size,
                    const MRect& crop,
                    const MSize& remakeSize,
                    const GImg::ERASE_T& erase = GImg::NO_ERASE);

LazyImg makeCopyLazyImg(const LazyImg& img,
                        const GImg::ERASE_T& erase = GImg::NO_ERASE);

LazyImg makeLazyBindPool(const LazyImg& img,
                         const LazyImgPool& pool);

LazyImg makeAISegMapImg(std::shared_ptr<IAisegContainer> aisegContainer,
                        const aiseg_map_index_t& aiSegMapIdx,
                        const PPUtil::SENSOR_ID sID,
                        const PPUtil::ClipInfo& p1f0Clip,
                        const unsigned reqNo);

LazyImgV makeBatchImg(const LazyImgPool& pool,
                      size_t count,
                      const GImg::ERASE_T& erase = GImg::NO_ERASE);

LazyImgV makeBatchImg(const LazyImgPool& pool,
                      size_t count,
                      const MSize& size,
                      const GImg::ERASE_T& erase = GImg::NO_ERASE);

LazyImgV makeBatchImg(const LazyImgPool& pool,
                      size_t count,
                      const MSize& size,
                      const MRect& crop,
                      const GImg::ERASE_T& erase = GImg::NO_ERASE);

template<class... Args>
LazyImg makeZeroImg(const LazyImgPool& pool, Args&&... args) {
  return makeLazyImg(pool, std::forward<Args>(args)..., GImg::ERASE);
}

template<class... Args>
LazyImgV makeBatchZeroImg(const LazyImgPool& pool, Args&&... args) {
  return makeBatchImg(pool, std::forward<Args>(args)..., GImg::ERASE);
}

LazyImg makeZeroImg(const LazyImgPool& pool,
                    const MSize& size,
                    const MRect& crop);

LazySync makeSync(const PPUtil::UserID& name, unsigned id,
                  bool needRealNotify = false);
LazySync makeSyncIf(bool cond, const PPUtil::UserID& name, unsigned id,
                    bool needRealNotify = false);
LazySync makeWaitSync(const GroupSync& sync, const PPUtil::UserID& name,
                      unsigned id);
LazySync makeNotifySync(const GroupSync& sync, const PPUtil::UserID& name,
                      unsigned id);
LazyGFence makeGroupASyncPrev(const GroupSync& sync,
                              const PPUtil::UserID& name, unsigned id);
LazyGFence makeGroupASyncCurr(const GroupSync& sync,
                              const PPUtil::UserID& name, unsigned id);
LazyGFence makeGroupBSyncCurr(const GroupSync& sync,
                              const PPUtil::UserID& name, unsigned id);
LazyGFence makeGroupBSyncNext(const GroupSync& sync,
                              const PPUtil::UserID& name, unsigned id);
LazyGFence getGroupFenceWait(const GroupSync& sync);
LazyGFence getGroupFenceNotify(const GroupSync& sync);

bool isRotate(const LazyImg& img);
size_t toKey(const LazyImg& img);
size_t toKey(const IMetadataPtr& meta);

bool isValid(const LazyImgPool& pool);

MSize getImgSize(const LazyImg& img);
PPUtil::OutAttr toOutAttr(const LazyImg& img);

mcam::IImageBuffer* peek(const LazyImg& img);

LazyHwFence makeFence(const PPUtil::UserID& name, unsigned id);
LazyHwFence makeFenceIf(bool cond, const PPUtil::UserID& name, unsigned id);

void updateFence(BPSrcFence& fence, unsigned id);
void updateFenceIf(bool cond, BPSrcFence& fence, unsigned id);

}  // namespace Hide

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_PATHENGINE_MTKCAM_DEP_DEPEND_TYPE_H_
