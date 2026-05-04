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
#include "featurePipe/streaming/StreamingFeature_Common.h"

#include <algorithm>
#include <memory>
#include <utility>
#include <vector>

#include "MtkHeader.h"

#include "DebugControl.h"
#include "featurePipe/core/include/DebugUtil.h"
#define PIPE_CLASS_TAG "Util"
#define PIPE_TRACE TRACE_STREAMING_FEATURE_COMMON
#include "featurePipe/core/include/PipeLog.h"

#include "MDPWrapper.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_FPIPE_STREAMING);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

const char* Fmt2Name(MINT fmt) {
  switch (fmt) {
    case eImgFmt_BAYER8:      return "bayer8";
    case eImgFmt_BAYER10:     return "bayer10";
    case eImgFmt_BAYER12:     return "bayer12";
    case eImgFmt_BAYER14:     return "bayer14";
    case eImgFmt_BAYER12_UNPAK: return "bayer12_unpak";
    case eImgFmt_FG_BAYER8:   return "fgbayer8";
    case eImgFmt_FG_BAYER10:  return "fgbayer10";
    case eImgFmt_FG_BAYER12:  return "fgbayer12";
    case eImgFmt_FG_BAYER14:  return "fgbayer14";
    case eImgFmt_RGBA8888:    return "rgba";
    case eImgFmt_RGB888:      return "rgb";
    case eImgFmt_YUY2:        return "yuy2";
    case eImgFmt_YV12:        return "yv12";
    case eImgFmt_NV21:        return "nv21";
    case eImgFmt_NV12:        return "nv12";
    case eImgFmt_YUV_P010:    return "p010";
    case eImgFmt_AFBC_RGBA8888: return "afbc_rgba";
    case eImgFmt_AFBC_NV21:   return "afbc_nv21";
    case eImgFmt_AFBC_NV12:   return "afbc_nv12";
    case eImgFmt_AFBC_YV12:   return "afbc_yv21";
    case eImgFmt_AFBC_YUV_P010:   return "afbc_yuv_p010";
    case eImgFmt_UFBC_NV12:    return "ufbc_nv12";
    case eImgFmt_UFBC_YUV_P010: return "ufbc_yuv_p010";
    case eImgFmt_UFBC_YUV_P012: return "ufbc_yuv_p012";
    case eImgFmt_FG_BAYER12_PAK_2PLANE: return "fg2p_12";
    case eImgFmt_FG_BAYER12_PAK_3PLANE: return "fg3p_12";
    case eImgFmt_RGB12_PAK_4PLANE: return "rgb4p_12";
    case eImgFmt_SMVR_BATCH02:  return "smvr_batch02";
    case eImgFmt_SMVR_BATCH04:  return "smvr_batch04";
    case eImgFmt_SMVR_BATCH08:  return "smvr_batch08";
    case eImgFmt_SMVR_BATCH16:  return "smvr_batch16";
    case eImgFmt_SMVR_BATCH32:  return "smvr_batch32";
    default:                  return "unknown";
  }
}

MBOOL useMDPHardware() {
  return MTRUE;
}

GID toGID(SFPIO::GroupID sfpid) {
  switch (sfpid) {
  case SFPIO::GroupID::IN_A:
  case SFPIO::GroupID::OUT_A:
    return GID_A;
  case SFPIO::GroupID::IN_B:
  case SFPIO::GroupID::OUT_B:
    return GID_B;
  case SFPIO::GroupID::IN_C:
    return GID_C;
  default:
    MY_LOGF("unknown SFP Group ID (%d)", (MUINT32)sfpid);
    return GID_A;
  }
}

const char* toStr(GID gid) {
  switch (gid) {
  case GID_A: return "A";
  case GID_B: return "B";
  case GID_INVALID: return "invalid";
  default: return "unknown";
  }
}

SFPIO::GroupID toSFPOutID(GID gid) {
  switch (gid) {
  case GID_A: return SFPIO::GroupID::OUT_A;
  case GID_B: return SFPIO::GroupID::OUT_B;
  default:
    MY_LOGF("unknown GID(%d) to SFP GroupOut ID", (MUINT32)gid);
    return SFPIO::GroupID::OUT_A;
  }
}

MBOOL isGrallocFormat(MINT fmt) {
  switch (fmt) {
    case eImgFmt_RGBA8888:
    case eImgFmt_RGB888:
    case eImgFmt_YUY2:
    case eImgFmt_YV12:
    case eImgFmt_NV21:
    case eImgFmt_NV12:
    case eImgFmt_YUV_P010:
      return MTRUE;
    default:
      return MFALSE;
  }
}

MSize toValid(const MSize& size, const MSize& def) {
  return (size.w && size.h) ? size : def;
}

NSCam::EImageFormat toValid(const NSCam::EImageFormat fmt,
                            const NSCam::EImageFormat def) {
  return (fmt == eImgFmt_UNKNOWN) ? def : fmt;
}

MBOOL copyImageBuffer(mcam::IImageBuffer* src, mcam::IImageBuffer* dst) {
  TRACE_FUNC_ENTER();
  MBOOL ret = MTRUE;

  if (!src || !dst) {
    MY_LOGE("Invalid buffers src=%p dst=%p", src, dst);
    ret = MFALSE;
  } else if (src->getImgSize() != dst->getImgSize()) {
    MY_LOGE("Mismatch buffer size src(%dx%d) dst(%dx%d)", src->getImgSize().w,
            src->getImgSize().h, dst->getImgSize().w, dst->getImgSize().h);
    ret = MFALSE;
  } else {
    unsigned srcPlane = src->getPlaneCount();
    unsigned dstPlane = dst->getPlaneCount();

    if (!srcPlane || !dstPlane ||
        (srcPlane != dstPlane && srcPlane != 1 && dstPlane != 1)) {
      MY_LOGE("Mismatch buffer plane src(%d) dst(%d)", srcPlane, dstPlane);
      ret = MFALSE;
    }
    for (unsigned i = 0; i < srcPlane; ++i) {
      if (!src->getBufVA(i)) {
        MY_LOGE("Invalid src plane[%d] VA", i);
        ret = MFALSE;
      }
    }
    for (unsigned i = 0; i < dstPlane; ++i) {
      if (!dst->getBufVA(i)) {
        MY_LOGE("Invalid dst plane[%d] VA", i);
        ret = MFALSE;
      }
    }

    if (srcPlane == 1) {
      MY_LOGD("src: plane=1 size=%zu stride=%zu", src->getBufSizeInBytes(0),
              src->getBufStridesInBytes(0));
      ret = MFALSE;
    }
    if (dstPlane == 1) {
      MY_LOGD("dst: plane=1 size=%zu stride=%zu", dst->getBufSizeInBytes(0),
              dst->getBufStridesInBytes(0));
      ret = MFALSE;
    }

    if (ret) {
      char *srcVA = NULL, *dstVA = NULL;
      size_t srcSize = 0;
      size_t dstSize = 0;
      size_t srcStride = 0;
      size_t dstStride = 0;

      for (unsigned i = 0; i < srcPlane && i < dstPlane; ++i) {
        if (i < srcPlane) {
          srcVA = reinterpret_cast<char*>(src->getBufVA(i));
        }
        if (i < dstPlane) {
          dstVA = reinterpret_cast<char*>(dst->getBufVA(i));
        }

        srcSize = src->getBufSizeInBytes(i);
        dstSize = dst->getBufSizeInBytes(i);
        srcStride = src->getBufStridesInBytes(i);
        dstStride = dst->getBufStridesInBytes(i);
        MY_LOGD("plane[%d] memcpy %p(%zu)=>%p(%zu)", i, srcVA, srcSize, dstVA,
                dstSize);
        if (srcStride == dstStride) {
          memcpy(reinterpret_cast<void*>(dstVA), reinterpret_cast<void*>(srcVA),
                 (srcSize <= dstSize) ? srcSize : dstSize);
        } else {
          MY_LOGD("Stride: src(%zu) dst(%zu)", srcStride, dstStride);
          size_t stride = (srcStride < dstStride) ? srcStride : dstStride;
          unsigned height = dstSize / dstStride;
          for (unsigned j = 0; j < height; ++j) {
            memcpy(reinterpret_cast<void*>(dstVA),
                   reinterpret_cast<void*>(srcVA), stride);
            srcVA += srcStride;
            dstVA += dstStride;
          }
        }
      }
    }
  }

  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL existOutBuffer(const SFPIO::GroupOutMap& groupOut, IO_TYPE target) {
  MBOOL ret = MFALSE;
  for (const auto& it : groupOut) {
    switch (target) {
      case IO_TYPE_DISPLAY:
      ret = ret || it.second.mDisplay.isValid(); break;
      case IO_TYPE_RECORD:
      ret = ret || it.second.mRecord.isValid(); break;
      case IO_TYPE_EXTRA:
      ret = ret || it.second.mExtra.size(); break;
      case IO_TYPE_FD:
      ret = ret || it.second.mFD.isValid(); break;
      case IO_TYPE_PHYSICAL:
      ret = ret || it.second.mPhysical.isValid(); break;
      case IO_TYPE_APP_DEPTH:
      ret = ret || it.second.mAppDepth.isValid(); break;
      default:
      MY_LOGW("Invalid output target type = %d", target);
      break;;
    }
  }
  return ret;
}


MSize calcDsImgSize(const MSize& src) {
  TRACE_FUNC_ENTER();
  MSize result;

  if (src.w * 3 == src.h * 4) {
    result = MSize(320, 24);
  } else if (src.w * 9 == src.h * 16) {
    result = MSize(320, 180);
  } else if (src.w * 3 == src.h * 5) {
    result = MSize(320, 180);
  } else {
    result = MSize(320, 320 * src.h / src.w);
  }

  TRACE_FUNC_EXIT();
  return result;
}

MUINT32 allocate(const char* prefix,
                 const std::shared_ptr<IBufferPool>& pool,
                 MUINT32 count) {
  EImageFormat fmt = eImgFmt_UNKNOWN;
  {}
  MSize size;
  Timer timer(true);
  if (pool != NULL) {
    fmt = pool->getImageFormat();
    size = pool->getImageSize();
    pool->allocate(count);
  }
  timer.stop();
  if (pool != NULL && count) {
    MY_LOGI("%s %s %d/%d buf (0x%x/%s)(%dx%d) in %d ms", prefix, STR_ALLOCATE,
            pool ? count : 0, count, fmt, toName(fmt), size.w, size.h,
            timer.getElapsed());
  }
  return count;
}

MBOOL isFHD(const MSize& size) {
  return (size.w >= FHD_VR_WIDTH && size.h >= FHD_VR_HEIGHT);
}

MBOOL is4K2K(const MSize& size) {
  return (size.w >= UHD_VR_WIDTH && size.h >= UHD_VR_HEIGHT);
}

MBOOL is8K4K(const MSize& size) {
  return (size.w >= VR_WIDTH_8K && size.h >= VR_HEIGHT_8K);
}

MBOOL isValid(const MSize& size) {
  return size.w > 0 && size.h > 0;
}

MBOOL isValid(const MSizeF& size) {
  return size.w > 0.0f && size.h > 0.0f;
}

MBOOL isValidCrop(const MSizeF& inputSize, const MRectF& crop) {
  return isValid(crop.s) && crop.p.x >= 0.0f && crop.p.x <= inputSize.w &&
         crop.p.y >= 0.0f && crop.p.y <= inputSize.h;
}

MVOID accumulateUnion(MRectF& dst, const SFPIO::Out& img) {
  if (img) {
    for (auto &it : img.getOutAttrs()) {
      accumulateUnion(dst, it.mCrop);
    }
  }
}

MVOID accumulateUnion(MRectF& dst, const MRectF& src) {
  if (!isValid(src.s)) return;
  if (isValid(dst.s)) {
    TRACE_FUNC("dst(%f,%f,%f,%f) src(%f,%f,%f,%f)",
                dst.p.x, dst.p.y, dst.s.w, dst.s.h,
                src.p.x, src.p.y, src.s.w, src.s.h);
    MPointF m;
    m.x = std::max(dst.p.x + dst.s.w, src.p.x + src.s.w);
    m.y = std::max(dst.p.y + dst.s.h, src.p.y + src.s.h);
    dst.p.x = std::min(dst.p.x, src.p.x);
    dst.p.y = std::min(dst.p.y, src.p.y);
    dst.s.w = m.x - dst.p.x;
    dst.s.h = m.y - dst.p.y;

  } else {
    dst = src;
  }
}

MUINT32 align(MUINT32 val, MUINT32 bits) {
  // example: align 5 bits => align 32
  MUINT32 mask = (0x01 << bits) - 1;
  return (val + mask) & (~mask);
}

MSize align(const MSize& size, MUINT32 bits) {
  // example: align 5 bits => align 32
  MUINT32 mask = (0x01 << bits) - 1;
  return MSize((size.w + mask) & (~mask), (size.h + mask) & (~mask));
}

MBOOL syncCache(const BasicImg& img, mcam::CacheCtrl ctrl) {
  return img.mBuffer != NULL ? img.mBuffer->syncCache(ctrl) : MFALSE;
}

MBOOL syncCache(const ImgBuffer& img, mcam::CacheCtrl ctrl) {
  return img != NULL ? img->syncCache(ctrl) : MFALSE;
}

MBOOL refineROI(const char* name, MRectF& roi) {
  // Refine ROI point only
  MBOOL isRefined = MFALSE;

  MPointF refined = roi.p;
  if (roi.p.x < 0) {
    refined.x = 0;
    isRefined = MTRUE;
  }
  if (roi.p.y < 0) {
    refined.y = 0;
    isRefined = MTRUE;
  }
  if (isRefined) {
    MY_LOGW(
        "name:%s, roi:(%f,%f,%fx%f) -> roi:(%f,%f,%fx%f)",
        name, roi.p.x, roi.p.y, roi.s.w, roi.s.h,
        refined.x, refined.y, roi.s.w, roi.s.h);
    roi.p = refined;
  }
  return isRefined;
}

MRectF applyViewRatio(const MRectF& src, const MSize& size) {
  TRACE_FUNC_ENTER();
  MRectF view = src;
  if (size.w && size.h) {
    if (src.s.w * size.h > size.w * src.s.h) {
      view.s.w = (src.s.h * size.w / size.h);
      view.p.x += (src.s.w - view.s.w) / 2;
    } else {
      view.s.h = (src.s.w * size.h / size.w);
      view.p.y += (src.s.h - view.s.h) / 2;
    }
  }
  TRACE_FUNC_EXIT();
  return view;
}

bool toPPIO(const NextIO& next, PPIO& ppio) {
  TRACE_FUNC_ENTER();
  bool ret = false;
  if (next && next.mBuffer) {
    ppio.mBuffer = next.mBuffer->getBufPtr();
    ppio.mOutAttr = next.mAttr.mOutAttr;
    ret = true;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool toPPIO(const NextIOList& list, PPIO& ppio) {
  TRACE_FUNC_ENTER();
  bool ret = false;
  if (!list.empty()) {
    ret = toPPIO(list.front(), ppio);
  }
  TRACE_FUNC_EXIT();
  return ret;
}

MVOID prepareHandleDataInfo(const NextIDList& nextIDs,
                           HandleDataInfo& handleDataInfo) {
  for (const auto& pair : nextIDs) {
    if (pair.second) {
      handleDataInfo.mHelperNextIDs.push_back(pair.first);
    } else {
      if (!handleDataInfo.hasNextEntry(pair.first)) {
        handleDataInfo.initNextEntry(pair.first);
      }
    }
  }
}

PPUtil::PQTccsoPtr acquireTccso(NextIO& io, const char* user) {
  PPUtil::PQTccsoPtr ret = nullptr;
  if (io && io.mBuffer) {
    bool needTccso = io.mAttr.mOutAttr.mOutType == PPUtil::OutType::PREVIEW ||
                     io.mAttr.mOutAttr.mOutType == PPUtil::OutType::RECORD ||
                     io.mAttr.mOutAttr.mOutType == PPUtil::OutType::VSS ||
                     io.mAttr.mOutAttr.mOutType == PPUtil::OutType::THUMBNAIL ||
                     io.mAttr.mOutAttr.mOutType == PPUtil::OutType::DUMMY_VSS ||
                     io.mAttr.mOutAttr.mOutType ==
                        PPUtil::OutType::DUMMY_THUMBNAIL;
    if (needTccso && io.mTccso) {
      io.mTccso->setTccsoBufName(user);
      ret = io.mTccso;
    }
  }
  return ret;
}

PPUtil::PQTccsoPtr acquireTccso(NextIOList& list, const char* user) {
  PPUtil::PQTccsoPtr ret = nullptr;
  if (!list.empty()) {
    NextIO& io = list.front();
    bool needTccso = io.mAttr.mOutAttr.mOutType == PPUtil::OutType::PREVIEW ||
                     io.mAttr.mOutAttr.mOutType == PPUtil::OutType::RECORD ||
                     io.mAttr.mOutAttr.mOutType == PPUtil::OutType::VSS ||
                     io.mAttr.mOutAttr.mOutType == PPUtil::OutType::THUMBNAIL ||
                     io.mAttr.mOutAttr.mOutType == PPUtil::OutType::DUMMY_VSS ||
                     io.mAttr.mOutAttr.mOutType ==
                        PPUtil::OutType::DUMMY_THUMBNAIL;
    if (needTccso && io.mTccso) {
      io.mTccso->setTccsoBufName(user);
      ret = io.mTccso;
    }
  }
  return ret;
}

mcam::IImageBuffer* getFirst(const std::vector<mcam::IImageBuffer*>& bufs) {
  return !bufs.empty() ? bufs[0]: NULL;
}

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
