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

#ifndef FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_WRAPPER_IMGSTREAM_LOG_H_
#define FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_WRAPPER_IMGSTREAM_LOG_H_

#include <mtkcam-core/hw/imgstream/IImgStream.h>
#include <mtkcam-core/feature/pputil/ImgUtil.h>

#include <memory>

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

#ifndef P2G_TO_STR
inline const char* toStr(const char* str) {
  return str ? str : "";
}
#define P2G_TO_STR
#endif  // P2G_TO_STR

inline const char* toName(const NSImgStream::IMG_PORT index) {
  switch (index) {
  case NSImgStream::IMG_PORT_CAMSTATI:              return "p1stti";
  case NSImgStream::IMG_PORT_METAI:                 return "metai";
  case NSImgStream::IMG_PORT_IMGI:                  return "imgi";
  case NSImgStream::IMG_PORT_VIPI:                  return "vipi";
  case NSImgStream::IMG_PORT_IMG2O:                 return "img2o";
  case NSImgStream::IMG_PORT_IMG3O:                 return "img3o";
  case NSImgStream::IMG_PORT_IMG4O:                 return "img4o";
  case NSImgStream::IMG_PORT_PIMGI:                 return "pimgi";
  case NSImgStream::IMG_PORT_WDMAO:                 return "wdmao";
  case NSImgStream::IMG_PORT_WROTO:                 return "wroto";
  case NSImgStream::IMG_PORT_TIMGO:                 return "timgo";
  case NSImgStream::IMG_PORT_IMGSTATO:              return "imgstto";
  case NSImgStream::IMG_PORT_REC_DSI:               return "recdsi_reci";
  case NSImgStream::IMG_PORT_REC_DPI:               return "recdpi_recid2";
  case NSImgStream::IMG_PORT_REC_PREI:              return "recprei_recid3";
  case NSImgStream::IMG_PORT_TNRSI:                 return "tnrsi";
  case NSImgStream::IMG_PORT_TNRWI:                 return "tnrwi";
  case NSImgStream::IMG_PORT_TNRMI:                 return "tnrmi";
  case NSImgStream::IMG_PORT_TNRCI:                 return "tnrci";
  case NSImgStream::IMG_PORT_TNRLFDI:               return "tnrli";
  case NSImgStream::IMG_PORT_TNRVBI:                return "tnrvbi";
  case NSImgStream::IMG_PORT_CSMCSI:                return "csmcsi";
  case NSImgStream::IMG_PORT_TNRSO:                 return "tnrso";
  case NSImgStream::IMG_PORT_TNRWO:                 return "tnrwo";
  case NSImgStream::IMG_PORT_TNRMO:                 return "tnrmo";
  case NSImgStream::IMG_PORT_TIMGI:                 return "timgi";
  case NSImgStream::IMG_PORT_TYUVO:                 return "tyuvo";
  case NSImgStream::IMG_PORT_TYUV2O:                return "tyuv2o";
  case NSImgStream::IMG_PORT_TYUV3O:                return "tyuv3o";
  case NSImgStream::IMG_PORT_TYUV4O:                return "tyuv4o";
  case NSImgStream::IMG_PORT_TYUV5O:                return "tyuv5o";
  case NSImgStream::IMG_PORT_CSMCSO:                return "csmcso";
  case NSImgStream::IMG_PORT_LTIMGI:                return "ltimgi";
  case NSImgStream::IMG_PORT_LTYUV2O:               return "ltyuv2o";
  case NSImgStream::IMG_PORT_LTYUV3O:               return "ltyuv3o";
  case NSImgStream::IMG_PORT_LTYUV4O:               return "ltyuv4o";
  case NSImgStream::IMG_PORT_LTYUV5O:               return "ltyuv5o";
  case NSImgStream::IMG_PORT_XTIMGI:                return "xtimgi";
  case NSImgStream::IMG_PORT_XYUVO:                 return "xtyuvo";
  case NSImgStream::IMG_PORT_XTYUV2O:               return "xtyuv2o";
  case NSImgStream::IMG_PORT_XTYUV3O:               return "xtyuv3o";
  case NSImgStream::IMG_PORT_XTYUV4O:               return "xtyuv4o";
  case NSImgStream::IMG_PORT_XTYUV5O:               return "xtyuv5o";
  case NSImgStream::IMG_PORT_XTMEO:                 return "xtmeo";
  case NSImgStream::IMG_PORT_XTFDO:                 return "xtfdo";
  case NSImgStream::IMG_PORT_WPE_WPEI:              return "wpe_wpei";
  case NSImgStream::IMG_PORT_WPE_VECI:              return "wpe_veci";
  case NSImgStream::IMG_PORT_WPE_WPEO:              return "wpe_wpeo";
  case NSImgStream::IMG_PORT_WPE_MSKO:              return "wpe_msko";
  case NSImgStream::IMG_PORT_WPE_PSP_COEFFI:        return "wpe_pspi";
  case NSImgStream::IMG_PORT_WPE_TNR_WPEI:          return "wpetnr_wpei";
  case NSImgStream::IMG_PORT_WPE_TNR_VECI:          return "wpetnr_veci";
  case NSImgStream::IMG_PORT_WPE_TNR_WPEO:          return "wpetnr_wpeo";
  case NSImgStream::IMG_PORT_WPE_TNR_MSKO:          return "wpetnr_msko";
  case NSImgStream::IMG_PORT_WPE_TNR_PSP_COEFFI:    return "wpetnr_pspi";
  case NSImgStream::IMG_PORT_ME_L0_IMG0I:           return "me_L0_img0i";
  case NSImgStream::IMG_PORT_ME_L0_IMG1I:           return "me_L0_img1i";
  case NSImgStream::IMG_PORT_ME_L1_IMG0I:           return "me_L1_img0i";
  case NSImgStream::IMG_PORT_ME_L1_IMG1I:           return "me_L1_img1i";
  case NSImgStream::IMG_PORT_ME_IMGSTATI:           return "me_stti";
  case NSImgStream::IMG_PORT_ME_FSTI:               return "me_fsti";
  case NSImgStream::IMG_PORT_ME_MEMILI:             return "me_mili";
  case NSImgStream::IMG_PORT_ME_MMG_MILO:           return "me_milo";
  case NSImgStream::IMG_PORT_ME_L0_RMVI:            return "me_L0_rmvi";
  case NSImgStream::IMG_PORT_ME_L1_RMVI:            return "me_L1_rmvi";
  case NSImgStream::IMG_PORT_ME_L0_WMVO:            return "me_L0_wmvo";
  case NSImgStream::IMG_PORT_ME_L1_WMVO:            return "me_L1_wmvo";
  case NSImgStream::IMG_PORT_ME_CONFO:              return "me_confo";
  case NSImgStream::IMG_PORT_ME_WMAPO:              return "me_wmapo";
  case NSImgStream::IMG_PORT_ME_FMVO:               return "me_fmvo";
  case NSImgStream::IMG_PORT_ME_L0_FMBI:            return "me_L0_fmbi";
  case NSImgStream::IMG_PORT_ME_L1_FMBI:            return "me_L1_fmbi";
  case NSImgStream::IMG_PORT_ME_L0_FMBO:            return "me_L0_fmbo";
  case NSImgStream::IMG_PORT_ME_L1_FMBO:            return "me_L1_fmbo";
  case NSImgStream::IMG_PORT_ME_FSTO:               return "me_fsto";
  case NSImgStream::IMG_PORT_ME_ME1_WMVO:           return "me1_wmv0o_d";
  case NSImgStream::IMG_PORT_ME_ME1_FMBO:           return "me1_fmb0o_d";
  case NSImgStream::IMG_PORT_ME_MMG_FSTI:           return "mmg_fsti";
  case NSImgStream::IMG_PORT_MM_GYRO_MVI:           return "mm_gyroi";
  case NSImgStream::IMG_PORT_MM_FMBI:               return "mm_fmbi";
  case NSImgStream::IMG_PORT_MM_FSTI:               return "mm_fsti";
  case NSImgStream::IMG_PORT_MM_MILO:               return "mm_milo";
  case NSImgStream::IMG_PORT_MM_MMG_FSTO:           return "mm_fsto";
  case NSImgStream::IMG_PORT_CNRO:                  return "mm_cnro";
  case NSImgStream::IMG_PORT_BOKMO:                 return "mm_bokmo";
  case NSImgStream::IMG_PORT_BOKMI:                 return "mm_bokmi";
  case NSImgStream::IMG_PORT_BOKPI:                 return "mm_bokpi";
  default:                                          return "unknown";
  }
}

inline const char* toName(const NSImgStream::PortInfo& portInfo) {
  return toName((NSImgStream::IMG_PORT)portInfo.mPortIdx);
}

inline const char* toName(NSImgStream::IMG_RESIZE_RATIO rzInfo) {
  switch (rzInfo) {
    case NSImgStream::IMG_RESIZE_ANYRATIO:  return "rz_any";
    case NSImgStream::IMG_RESIZE_DOWN2:     return "rz_d2";
    case NSImgStream::IMG_RESIZE_DOWN4:     return "rz_d4";
    case NSImgStream::IMG_RESIZE_DOWN42:    return "rz_d42";
    case NSImgStream::IMG_RESIZE_DOWN8:     return "rz_d8";
    case NSImgStream::IMG_RESIZE_DOWN16:    return "rz_d16";
    default: return "rz_na";
  }
}

inline const char* toName(NSImgStream::IMG_MULTI_SCALE_RATIO ratio) {
  switch (ratio) {
    case NSImgStream::IMG_MULTI_SCALE_DOWN2: return "ms_d2";
    case NSImgStream::IMG_MULTI_SCALE_DOWN4: return "ms_d4";
    default: return "ms_na";
  }
}

inline const char* toName(NSImgStream::WPE_MODE mode) {
  switch (mode) {
    case NSImgStream::EWPE_HW_EIS:   return "wpe_eis";
    case NSImgStream::EWPE_HW_TNR:   return "wpe_tnr";
    case NSImgStream::EWPE_HW_LITE:  return "wpe_lite";
    default: return "wpe_na";
  }
}

inline const char* toName(NSImgStream::ME_MODE mode) {
  switch (mode) {
    case NSImgStream::EME_MODE_0: return "me_0";
    case NSImgStream::EME_MODE_1: return "me_1";
    case NSImgStream::EME_MODE_2: return "me_2";
    case NSImgStream::EME_MODE_3: return "me_3";
    default: return "me_na";
  }
}

inline const char* toName(SecType type) {
  switch (type) {
    case NSCam::SecType::mem_normal: return "normal";
    case NSCam::SecType::mem_protected: return "protected";
    case NSCam::SecType::mem_secure: return "secure";
    default: return "unknown";
  }
}

template<typename Log>
inline void print(Log& log,
           const imgsys_control_meta_common& params,
           const char* prefix = NULL) {
  log.print("%s {.skip{.isCtrlCache=%u, isBS=%u, sensorIdx=%u, seqEnq=%u}}",
            toStr(prefix),
            params.skip.isCtrlCache, params.skip.isByScenario,
            params.skip.sensorIndex, params.mcnr.enqueSequentially);
}

template<typename Log>
inline void print(Log& log,
                  const imgsys_control_meta& params) {
  print(log, params.top.common, "ctrlMeta.common");
}

template <typename Log>
inline void print(Log& log,
                  const NSImgStream::CropInfo& crop,
                  const char* prefix = NULL) {
  log.print("%s(%d.%dx%d.%d)@(%0d.%d,%0d.%d)",
            toStr(prefix), crop.CropW, crop.CropFloatW, crop.CropH,
            crop.CropFloatH, crop.CropX, crop.CropFloatX,
            crop.CropY, crop.CropFloatY);
}

template <typename Log>
inline void print(Log& log,
                  const NSImgStream::PortInfo& port,
                  const char* prefix = NULL,
                  bool force = false) {
  unsigned portIndex = port.mPortIdx;
  if (port.mBuffer || force) {
    mcam::IImageBuffer *img = port.mBuffer.get();
    MSize size = PPUtil::getImgSize(img);
    EImageFormat fmt = PPUtil::getImgFormat(img);
    MINT32 transform = port.mTransform;
    MINT32 fd = PPUtil::getBufFD(img, 0);
    size_t offset = PPUtil::getBufOffset(img, 0);
    NSCam::SecType secType = PPUtil::getSecType(img);
    log.print("%sidx=%d(%s) size=(%dx%d) fmt=0x%08x(%s) "
                 "trans=%d fd/offset=%d/%zu rz=%s, secType=%u(%s) (%p)",
              toStr(prefix), portIndex, toName(port), size.w, size.h,
              fmt, PPUtil::toName(fmt), transform, fd, offset,
              toName(port.mResizeInfo.mResizeRatio),
              static_cast<std::underlying_type<NSCam::SecType>::type>(secType),
              toName(secType), port.mBuffer.get());
  }
}

template <typename Log>
inline void print(Log& log,
                  const NSImgStream::WPEInfo& wpe,
                  const char* prefix = NULL) {
  log.print("%smode=%s vgenX(%d->%d), vgenY(%d->%d) feature(%d/0x%x)",
            toStr(prefix), toName(wpe.wpe_mode),
            wpe.vgen_out.x_start_point, wpe.vgen_out.x_end_point,
            wpe.vgen_out.y_start_point, wpe.vgen_out.y_end_point,
            wpe.extra_feature_index, wpe.extra_feature_index);
}

template <typename Log>
inline void print(Log& log,
                  const NSImgStream::WPECostLevel& wpeCostLevel,
                  const char* prefix = NULL) {
  log.print("%swpeCostLevel=%d ",
            toStr(prefix),
            static_cast<int>(wpeCostLevel.costlevel));
}

template <typename Log>
inline void print(Log& log,
                  const NSImgStream::PImg4oCropInfo& crp,
                  const char* prefix = NULL) {
  log.print("%sCrop(%d, %d, %dx%d), wtRatio(%d), srcSize(%dx%d)",
            toStr(prefix), crp.p_img4o_crop_x, crp.p_img4o_crop_y,
            crp.p_img4o_crop_w, crp.p_img4o_crop_h, crp.tnrwo_scale_ratio,
            crp.dip_f0_src_w, crp.dip_f0_src_h);
}

template <typename Log>
inline void print(Log& log,
                  const NSImgStream::APLInfo& apl,
                  const char* prefix = NULL) {
  log.print("%sAPL=%d", toStr(prefix), apl.mAplEnable);
}

template <typename Log>
inline void print(Log& log,
                  const NSImgStream::MEInfo& me,
                  const char* prefix = NULL) {
  log.print("%s ME mode(%s)", toStr(prefix), toName(me.me_mode));
}

template <typename Log>
inline void print(Log& log,
                  const NSImgStream::PQPortInfo& pq,
                  const char* prefix = NULL) {
  log.print("%sPQwdma=%d PQwrot=%d ",
            toStr(prefix), pq.mWdmaoPQIdx, pq.mWrotoPQIdx);
}

template <typename Log>
inline void print(Log& log,
                  const NSImgStream::MultiScaleInfo& ms,
                  const char* prefix = NULL) {
  log.print("%sMultiScale ratio=%s idx=(%d/%d)",
            toStr(prefix), toName(ms.mScaleRatio),
            ms.mScaleIdx, ms.mScaleTotal);
}

template <typename Log>
inline void print(Log& log,
                  const NSImgStream::MVFrameInfo& mv,
                  const char* prefix = NULL) {
  log.print("%sMVFrameInfo F0(%dx%d) ME0(%dx%d) confRatio(%d)",
            toStr(prefix), mv.mF0Width, mv.mF0Height,
            mv.mME0Width, mv.mME0Height, mv.mConfScaleRatio);
}

inline const char* toName(NSImgStream::IMG2O_BUF_TYPE t) {
  switch (t) {
  case NSImgStream::IMG2O_BUF_TYPE::IMG2O_BUF_IMG: return "img2o_img";
  case NSImgStream::IMG2O_BUF_TYPE::IMG2O_BUF_ME: return "img2o_me";
  default: return "img2o_na";
  }
}

template <typename Log>
inline void print(Log& log,
                  const NSImgStream::PImg2oBufType& img2o,
                  const char* prefix = NULL) {
  log.print("%sImg2o Type(%s)", toStr(prefix), toName(img2o.mBufType));
}

template <typename Log>
inline void print(Log& log,
                  const NSImgStream::ImgExtraParam& ext) {
#pragma push_macro("CASE")
#define CASE(id, data, str) case NSImgStream::IMG_EXTRA_PARAM_ID_##id: \
                              return print(log, ext.mData.data, str)
  switch (ext.mID) {
    CASE(DIP_MULTISCALE_INFO, mMutiScaleInfo, "msInfo ");
    CASE(MVFRAME_INFO, mMVFrameInfo, "mvFrameInfo ");
    CASE(WPE_INFO, mWPEInfo, "wpe ");
    CASE(WPE_TNR_INFO, mWPEInfo, "wpe_tnr ");
    CASE(COST_LEVEL_INFO, mCostLevel, "wpe_tnr cost ");
    CASE(APL_INFO, mAPLInfo, "APL ");
    CASE(PQ_PORT_INFO, mPQPortInfo, "PQInfo ");
    CASE(ME_INFO, mMEInfo, "MEInfo ");
    CASE(P_IMG4O_CROP_INFO, mPImg4oCropInfo, "PIMG4OCrop ");
    CASE(DIP_IMG2O_BUF_TYPE, mImg2oBufType, "PImg2oBufType ");
    default:
      log.print("\n[ W MtkCam] unknown extra param(%d)\n", ext.mID);
      break;
  }
#pragma pop_macro("CASE")
}

template <typename Log>
inline void print(Log& log,
                  const NSImgStream::ImgParams& params,
                  const char* prefix = NULL) {
  log.print("%s frame/req (%d/%d) MVFrame[%zu]=",
            toStr(prefix), params.mFrameNo, params.mRequestNo,
            params.mvFrameParams.size());
  for (unsigned f = 0, fCount = params.mvFrameParams.size(); f < fCount; ++f) {
    const auto& frame = params.mvFrameParams[f];
    log.print("\nframe(%d/%d) stage=%d timestamp=%u CB(%d) secure(%d)"
              " FenceCount(w:%zu/n:%zu)",
              f, fCount, frame.mStage, frame.mTimestamp,
              (frame.mpfnCallback != NULL), frame.mSecureFra,
              frame.mSyncTokenWaitList.size(),
              frame.mSyncTokenNotifyList.size());
    if (frame.mCtrlMeta) {
      imgsys_control_meta* ctrlMeta =
        reinterpret_cast<imgsys_control_meta*>(frame.mCtrlMeta->getBufVA(0));
      print(log, *ctrlMeta);
    }
    if (!frame.mSyncTokenWaitList.empty()) log.print("\n syncFence Wait=");
    for (const auto& wait : frame.mSyncTokenWaitList) {
      log.print(" %u,", wait);
    }
    if (!frame.mSyncTokenNotifyList.empty()) log.print("\n syncFence Notify=");
    for (const auto& notify : frame.mSyncTokenNotifyList) {
      log.print(" %u,", notify);
    }
    for (unsigned i = 0, n = frame.mvIn.size(); i < n; ++i) {
      log.print("\nmvIn[%d]", i);
      print(log, frame.mvIn[i]);
    }
    for (unsigned i = 0, n = frame.mvOut.size(); i < n; ++i) {
      log.print("\nmvOut[%d]", i);
      print(log, frame.mvOut[i]);
      print(log, frame.mvOut[i].mSrcCrop, " ");
    }
    if (frame.mvExtraParam.size()) log.print("\n");
    for (unsigned i = 0, n = frame.mvExtraParam.size(); i < n; ++i) {
      print(log, frame.mvExtraParam[i]);
    }
  }
}

template <typename Log>
inline void print(Log& log,
                  const std::shared_ptr<NSImgStream::ImgParams>& params,
                  const char* prefix = NULL) {
  if (params) {
    print(log, *params, prefix);
  }
}

template <typename Log>
inline void print(Log& log,
                  const std::shared_ptr<const NSImgStream::ImgParams>& params,
                  const char* prefix = NULL) {
  if (params) {
    print(log, *params, prefix);
  }
}

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_WRAPPER_IMGSTREAM_LOG_H_
