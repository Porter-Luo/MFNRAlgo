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

#ifndef FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_PATHENGINE_MTKCAM_DEP_DEPEND_LOG_H_
#define FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_PATHENGINE_MTKCAM_DEP_DEPEND_LOG_H_

#include <p2g/pathEngine/PathEngine_type.h>
#include <p2g/common/GImg.h>
#include <p2g/common/PassData.h>

#include <list>
#include <string>

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

namespace Hide {
}  // namespace Hide

#pragma push_macro("_TO_STR")
#define _TO_STR(str) (str ? str : "")

template <typename Log>
void printMeta(Log& log, const IMetadataPtr& meta,
           const char* prefix, bool force = false) {
  if (meta || force) {
    log.print("%s@%p\n", prefix ? prefix : "", meta);
  }
}

template <typename Log>
void printMeta(Log& log, const BPDstMeta& bp_meta,
           const char* prefix, bool force = false) {
  const IMetadataPtr& meta = bp_meta.get();
  if (meta || force) {
    log.print("%s@%p\n", prefix ? prefix : "", meta);
  }
}

template <typename Log>
void printImg(Log& log, const LazyImg& img,
           const char* prefix, bool force = false) {
  if (img || force) {
    MSize size = img ? img->getImgSize() : MSize();
    MRectF crop = img ? img->getCrop() : MRectF();
    log.print("%s(%dx%d), (%f, %f, %fx%f) @%p\n",
              prefix ? prefix : "", size.w, size.h,
              crop.p.x, crop.p.y, crop.s.w, crop.s.h, img.get());
  }
}

template <typename Log>
void printImg(Log& log, const BPDstImg& bp_img,
           const char* prefix, bool force = false) {
  const LazyImg& img = bp_img.get();
  if (img || force) {
    MSize size = img ? img->getImgSize() : MSize();
    MRectF crop = img ? img->getCrop() : MRectF();
    log.print("%s(%dx%d), (%f, %f, %fx%f) @%p\n",
              prefix ? prefix : "", size.w, size.h,
              crop.p.x, crop.p.y, crop.s.w, crop.s.h, img.get());
  }
}

template <typename Log>
void printSync(Log& log, const LazySync& sync,
           const char* prefix = NULL, bool force = false) {
  if (sync || force) {
    log.print("%s(%s,req#%d)\n",
              prefix ? prefix : "", sync ? sync->getName() : "unknown",
              sync ? sync->getReqNo() : -1);
  }
}

template <typename Log>
void printSync(Log& log, const LazySyncList& list,
            const char* prefix, bool force = false) {
  if (!list.empty() || force) {
    log.print("%ssize=%zu\n", _TO_STR(prefix), list.size());
    list.print(log);
  }
}

template <typename Log, size_t SIZE>
void printSync(Log& log, const std::array<LazySync, SIZE>& sync,
           const char* prefix = NULL, bool force = false) {
  for (const auto& item : sync) {
    printSync(log, item, prefix, force);
  }
}

template <typename Log>
void printSync(Log& log, const BPDstSync& bp_sync,
           const char* prefix = NULL, bool force = false) {
  const auto& sync = bp_sync.get();
  if (sync || force) {
    log.print("%s(%s,req#%d)\n",
              prefix ? prefix : "", sync ? sync->getName() : "unknown",
              sync ? sync->getReqNo() : -1);
  }
}

template <typename Log>
void printSync(Log& log, const BPDstSyncList& list,
            const char* prefix, bool force = false) {
  if (!list.empty() || force) {
    log.print("%ssize=%zu\n", _TO_STR(prefix), list.size());
    list.print(log);
  }
}

template <typename Log>
void print(Log& log, const IMetadataPtr& meta,
           const char* prefix, bool force = false) {
  printMeta(log, meta, prefix, force);
}

template <typename Log>
void print(Log& log, const LazyImg& img,
           const char* prefix, bool force = false) {
  printImg(log, img, prefix, force);
}

template <typename Log>
void print(Log& log, const BPDstImg& bp_img,
           const char* prefix, bool force = false) {
  printImg(log, bp_img, prefix, force);
}

template <typename Log>
void print(Log& log, const LazySync& sync,
           const char* prefix, bool force = false) {
  printSync(log, sync, prefix, force);
}

template <typename Log>
void print(Log& log, const PassData& passData, const char* prefix = NULL) {
  if (passData) {
    passData->print(log, prefix);
  }
}

template <typename Log, typename DATA_TYPE, class SRC>
void printDstLink(Log& log, const BPDstBasic<DATA_TYPE, SRC>& dst,
                  const char* prefix) {
  if (dst.mpSrc) {
    log.print("[printDstLink][%s] DST @%p, SRC @%p -- link\n",
              prefix ? prefix : "", &(dst.get()), dst.mpSrc);
  } else {
    if (dst) {
      log.print("[printDstLink][%s] Src not exist, but has value -- skip\n",
                prefix ? prefix : "");
    }
  }
}

template <typename Log, class DST_LIST>
void printDstLink(Log& log, const DST_LIST& dst_list,
                  const char* prefix) {
  std::string prefix_s = prefix ? prefix : "";
  for (size_t i = 0 ; i < dst_list.size() ; i++) {
    printDstLink(log, dst_list[i],
                  (prefix_s + "_" + std::to_string(i)).c_str());
  }
}

#pragma pop_macro("_TO_STR")

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_PATHENGINE_MTKCAM_DEP_DEPEND_LOG_H_
