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
 * MediaTek Inc. (C) 2020. All rights reserved.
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

#include <p2g/common/DomainTransform.h>
#include "../DebugControl.h"
#define PIPE_CLASS_TAG "P2G_DomainTransform"
#define PIPE_TRACE TRACE_P2G_DOMAIN_TRANSFORM
#include "fpipe/PipeLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2G_COMMON);

// Assume 4 integer & 3 decimal digit will always be valid for float type
#define FLOAT_VALID_DIGIT 0.001f
#define MPoint_STR "%d,%d"
#define MPoint_ARG(p) p.x, p.y
#define MSize_STR "%dx%d"
#define MSize_ARG(s) s.w, s.h

#define MCropF_STR "(%.3fx%.3f)@(%.3f,%.3f)"
#define MCropF_ARG(r) (r).s.w, (r).s.h, (r).p.x, (r).p.y
#define MTransF_STR "Offset(%.3f,%.3f) Scale(%.3f,%.3f)"
#define MTransF_ARG(o, s) (o).x, (o).y, (s).w, (s).h
#define MSizeF_STR "(%.3fx%.3f)"
#define MSizeF_ARG(s) (s).w, (s).h
#define MPointF_STR "(%.3f,%.3f)"
#define MPointF_ARG(p) (p).x, (p).y

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

template <typename T>
T absDiff(const T& lhs, const T& rhs) {
  return (lhs > rhs) ? lhs - rhs : rhs - lhs;
}

static bool isValid(const MSizeF& size) {
  return size.w > 0 && size.h > 0;
}

static bool isValidCrop(const MSizeF& src, const MRectF& crop) {
  return isValid(crop.s) && crop.p.x >= 0 && crop.p.x <= src.w &&
                            crop.p.y >= 0 && crop.p.y <= src.h;
}

bool DomainTransform::refineBoundaryF(const char* name,
                                      const MSizeF& size,
                                      MRectF& crop,
                                      bool needPrintIO) {
  MBOOL isRefined = MFALSE;

  MRectF refined = crop;
  if (crop.p.x < 0) {
    refined.p.x = 0;
    isRefined = MTRUE;
  }
  if (crop.p.y < 0) {
    refined.p.y = 0;
    isRefined = MTRUE;
  }
  if ((static_cast<double>(refined.p.x) + static_cast<double>(crop.s.w)) >
      static_cast<double>(size.w)) {
    refined.s.w = size.w - refined.p.x - FLOAT_VALID_DIGIT;
    isRefined = MTRUE;
  }
  if ((static_cast<double>(refined.p.y) + static_cast<double>(crop.s.h)) >
      static_cast<double>(size.h)) {
    refined.s.h = size.h - refined.p.y - FLOAT_VALID_DIGIT;
    isRefined = MTRUE;
  }
  if (isRefined) {
    MY_LOGW_IF(
        needPrintIO,
        "name:%s, size:(%.0fx%.0f), crop:(%f,%f,%fx%f) -> crop:(%f,%f,%fx%f)",
        name, size.w, size.h, crop.p.x, crop.p.y, crop.s.w, crop.s.h,
        refined.p.x, refined.p.y, refined.s.w, refined.s.h);
    crop = refined;
  }

  return isRefined;
}

// For IMG2O cannot enlarge case, support size-aware refine boundary
bool DomainTransform::refineBoundarySizeAwareF(const char* name,
                                               const MSizeF& size,
                                               MRectF& crop,
                                               bool needPrintIO) {
  MBOOL isRefined = MFALSE;

  MRectF refined = crop;
  if (crop.s.w > size.w) {
    refined.s.w = size.w;
    isRefined = MTRUE;
  }
  if (crop.s.h > size.h) {
    refined.s.h = size.h;
    isRefined = MTRUE;
  }
  if ((static_cast<double>(crop.p.x) + static_cast<double>(refined.s.w)) >
      static_cast<double>(size.w)) {
    refined.p.x = size.w - refined.s.w - FLOAT_VALID_DIGIT;
    isRefined = MTRUE;
  }
  if ((static_cast<double>(crop.p.y) + static_cast<double>(refined.s.h)) >
      static_cast<double>(size.h)) {
    refined.p.y = size.h - refined.s.h - FLOAT_VALID_DIGIT;
    isRefined = MTRUE;
  }
  if (refined.p.x < 0) {
    refined.p.x = 0;
    isRefined = MTRUE;
  }
  if (refined.p.y < 0) {
    refined.p.y = 0;
    isRefined = MTRUE;
  }
  if (isRefined) {
    MY_LOGW_IF(
        needPrintIO,
        "name:%s, size:(%.0fx%.0f), crop:(%f,%f,%fx%f) -> crop:(%f,%f,%fx%f)",
        name, size.w, size.h, crop.p.x, crop.p.y, crop.s.w, crop.s.h,
        refined.p.x, refined.p.y, refined.s.w, refined.s.h);
    crop = refined;
  }

  return isRefined;
}

MVOID DomainTransform::accumulate(const char* name,
                                  const Feature::ILog& log,
                                  const MSize& inSize,
                                  const MRectF& inCrop,
                                  const MSize& outSize) {
  accumulate(name, log, MSizeF(inSize), inCrop, MSizeF(outSize));
}

MVOID DomainTransform::accumulate(const char* name,
                                  const Feature::ILog& log,
                                  const MSizeF& inSize,
                                  const MRectF& inCrop,
                                  const MSizeF& outSize) {
  if (isValid(inSize) && isValidCrop(inSize, inCrop) && isValid(outSize)) {
    MPointF calX(inCrop.p.x, inCrop.p.y);
    MSizeF calS(1.0f, 1.0f);
    if (outSize != inCrop.s) {
      calS.w = outSize.w / inCrop.s.w;
      calS.h = outSize.h / inCrop.s.h;
      MY_S_LOGI_IF(log.getLogLevel(), log,
                   "Transform (%s) inCrop.s != outSize," MCropF_STR
                   "," MSizeF_STR,
                   name, MCropF_ARG(inCrop), MSizeF_ARG(outSize));
    }

    MPointF newOffset;
    MSizeF newScale;
    newOffset.x = (mOffset.x + calX.x) * calS.w;
    newOffset.y = (mOffset.y + calX.y) * calS.h;
    newScale.w = mScale.w * calS.w;
    newScale.h = mScale.h * calS.h;

    MY_S_LOGD_IF(log.getLogLevel() || PIPE_TRACE, log,
                 "Transform (%s) old=" MTransF_STR " + inSize=" MSizeF_STR
                 ", inCrop=" MCropF_STR ", outSize=" MSizeF_STR
                 "calX=" MPointF_STR ",calS=" MSizeF_STR ",->new=" MTransF_STR,
                 name, MTransF_ARG(mOffset, mScale), MSizeF_ARG(inSize),
                 MCropF_ARG(inCrop), MSizeF_ARG(outSize), MPointF_ARG(calX),
                 MSizeF_ARG(calS), MTransF_ARG(newOffset, newScale));

    mOffset = newOffset;
    mScale = newScale;
    mAccumulated = MTRUE;
  } else {
    MY_S_LOGE(log,
              "Transform accumulate error!!! (%s) inCrop=" MCropF_STR
              " inSize=" MSizeF_STR " outSize=" MSizeF_STR,
              name, MCropF_ARG(inCrop), MSizeF_ARG(inSize),
              MSizeF_ARG(outSize));
  }
}

MVOID DomainTransform::accumulate(const char* name,
                                  const Feature::ILog& log,
                                  const MRectF& inZoomROI,
                                  const MRectF& outZoomROI,
                                  const MSizeF& outSize) {
  if (isValid(inZoomROI.s) && isValidCrop(outSize, outZoomROI)) {
    MSizeF calS(outZoomROI.s.w / inZoomROI.s.w, outZoomROI.s.h / inZoomROI.s.h);
    MPointF newOffset;
    MSizeF newScale;
    newOffset.x = (mOffset.x + inZoomROI.p.x) * calS.w - outZoomROI.p.x;
    newOffset.y = (mOffset.y + inZoomROI.p.y) * calS.h - outZoomROI.p.y;
    newScale.w = mScale.w * calS.w;
    newScale.h = mScale.h * calS.h;

    MY_S_LOGD_IF(log.getLogLevel() || PIPE_TRACE, log,
                 "Transform (%s) old=" MTransF_STR " + inZoomROI=" MCropF_STR
                 ", outZoomROI=" MCropF_STR ",outSize=" MSizeF_STR
                 ",calS=" MSizeF_STR ",->new=" MTransF_STR,
                 name, MTransF_ARG(mOffset, mScale), MCropF_ARG(inZoomROI),
                 MCropF_ARG(outZoomROI), MSizeF_ARG(outSize), MSizeF_ARG(calS),
                 MTransF_ARG(newOffset, newScale));
    mOffset = newOffset;
    mScale = newScale;
    mAccumulated = MTRUE;
  } else {
    MY_S_LOGE(log,
              "Transform accumulate error!!! (%s) inZoomROI=" MCropF_STR
              " outZoomROI=" MCropF_STR,
              name, MCropF_ARG(inZoomROI), MCropF_ARG(outZoomROI));
  }
}

MRectF DomainTransform::applyTo(const MRectF& crop) const {
  MRectF out;
  out.p.x = crop.p.x * mScale.w - mOffset.x;
  out.p.y = crop.p.y * mScale.h - mOffset.y;
  out.s.w = crop.s.w * mScale.w;
  out.s.h = crop.s.h * mScale.h;

  if (absDiff(out.p.x, 0.0f) < 0.0002f) {
    out.p.x = 0.0f;
  }
  if (absDiff(out.p.y, 0.0f) < 0.0002f) {
    out.p.y = 0.0f;
  }
  return out;
}

MBOOL DomainTransform::hasAccumulation() const {
  return mAccumulated;
}


}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
