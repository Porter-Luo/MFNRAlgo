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

#ifndef INCLUDE_MTKCAM_CORE_FEATURE_PPUTIL_IMGUTIL_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_PPUTIL_IMGUTIL_H_

#include <mtkcam-core/feature/pputil/PPIO_type.h>

#include <vector>

namespace NSCam {
namespace PPUtil {

inline MSize getImgSize(const mcam::IImageBuffer* img) {
  return img ? img->getImgSize() : MSize(0, 0);
}

inline EImageFormat getImgFormat(const mcam::IImageBuffer* img) {
  return img ? (EImageFormat)img->getImgFormat() : eImgFmt_UNKNOWN;
}

inline MINT32 getBufFD(const mcam::IImageBuffer* img, size_t index) {
  return img ? img->getPlaneFD(index) : -1;
}

inline size_t getBufOffset(const mcam::IImageBuffer* img, size_t index) {
  return img ? img->getPlaneOffsetInBytes(index) : 0;
}

inline NSCam::SecType getSecType(const mcam::IImageBuffer* img) {
  return img ? img->getSecType() : NSCam::SecType::mem_normal;
}

inline MINTPTR getBufVA(const mcam::IImageBuffer* img, size_t index) {
  return img ? img->getBufVA(index) : 0;
}

inline MINT64 getTimestamp(const mcam::IImageBuffer* img) {
  return img ? img->getTimestamp() : 0;
}

inline void setTimestamp(mcam::IImageBuffer* img, MINT64 timestamp) {
  if (img) img->setTimestamp(timestamp);
}

inline MINT64 getColorSpace(const mcam::IImageBuffer* img) {
  return img ? img->getColorSpace() : 0;
}

inline ImageInfo getImgInfo(const mcam::IImageBuffer* img) {
  ImageInfo info;
  if (img) {
    MUINT32 plane = img->getPlaneCount();
    info.mFormat = (EImageFormat)img->getImgFormat();
    info.mSize = img->getImgSize();
    info.mStrideInBytes.reserve(plane);
    for (MUINT32 i = 0; i < plane; ++i) {
      info.mStrideInBytes.push_back(img->getBufStridesInBytes(i));
    }
  }
  return info;
}

inline bool erase(mcam::IImageBuffer* img) {
  if (img)  {
    EImageFormat fmt = static_cast<EImageFormat>(img->getImgFormat());
    bool isUFBC = NSCam::isHalUfbcYuv2PFormat(fmt);
    if (isUFBC) {
      void* ptr = reinterpret_cast<void*>(img->getBufVA(0));
      unsigned size = img->getBufSizeInBytes(0);
      unsigned head = size > 4096 ? 4096 : size;
      int leng = 64 * img->getImgBitsPerPixel() / 32;
      memset(ptr, leng, size);
      memset(ptr, 0, head);
    } else {
      for (unsigned i = 0, n = img->getPlaneCount(); i < n; ++i) {
        void* ptr = reinterpret_cast<void*>(img->getBufVA(i));
        unsigned size = img->getBufSizeInBytes(i);
        memset(ptr, 0, size);
      }
    }
  }
  return !!img;
}

inline const char* toName(EImageFormat fmt) {
  switch (fmt) {
  case eImgFmt_BLOB:                return "BLOB";
  case eImgFmt_RGBA8888:            return "RGBA8888";
  case eImgFmt_RGBX8888:            return "RGBX8888";
  case eImgFmt_RGB888:              return "RGB888";
  case eImgFmt_RGB565:              return "RGB565";
  case eImgFmt_BGRA8888:            return "BGRA8888";
  case eImgFmt_YUY2:                return "YUY2";
  case eImgFmt_NV16:                return "NV16";
  case eImgFmt_NV21:                return "NV21";
  case eImgFmt_NV12:                return "NV12";
  case eImgFmt_YV12:                return "YV12";
  case eImgFmt_Y8:                  return "Y8";
  case eImgFmt_Y16:                 return "Y16";
  case eImgFmt_CAMERA_OPAQUE:       return "OPAQUE";
  case eImgFmt_YVYU:                return "YVYU";
  case eImgFmt_UYVY:                return "UYVY";
  case eImgFmt_VYUY:                return "VYUY";
  case eImgFmt_NV61:                return "NV61";
  case eImgFmt_NV12_BLK:            return "NV12_BLK";
  case eImgFmt_NV21_BLK:            return "NV21_BLK";
  case eImgFmt_YV16:                return "YV16";
  case eImgFmt_I420:                return "I420";
  case eImgFmt_I422:                return "I422";
  case eImgFmt_YUYV_Y210:           return "YUYV_Y210";
  case eImgFmt_YVYU_Y210:           return "YVYU_Y210";
  case eImgFmt_UYVY_Y210:           return "UYVY_Y210";
  case eImgFmt_VYUY_Y210:           return "VYUY_Y210";
  case eImgFmt_YUV_P210:            return "YUV_P210";
  case eImgFmt_YVU_P210:            return "YVU_P210";
  case eImgFmt_YUV_P210_3PLANE:     return "YVU_P210_3P";
  case eImgFmt_YUV_P010:            return "YUV_P010";
  case eImgFmt_YVU_P010:            return "YVU_P010";
  case eImgFmt_YUV_P010_3PLANE:     return "YUV_P010_3P";
  case eImgFmt_MTK_YUYV_Y210:       return "MTK_YUYV_Y210";
  case eImgFmt_MTK_YVYU_Y210:       return "MTK_YVYU_Y210";
  case eImgFmt_MTK_UYVY_Y210:       return "MTK_UYVY_Y210";
  case eImgFmt_MTK_VYUY_Y210:       return "MTK_VYUY_Y210";
  case eImgFmt_MTK_YUV_P210:        return "MTK_YUV_P210";
  case eImgFmt_MTK_YVU_P210:        return "MTK_YVU_P210";
  case eImgFmt_MTK_YUV_P210_3PLANE: return "MTK_YVU_P210_3P";
  case eImgFmt_MTK_YUV_P010:        return "MTK_YUV_P010";
  case eImgFmt_MTK_YVU_P010:        return "MTK_YVU_P010";
  case eImgFmt_MTK_YUV_P010_3PLANE: return "MTK_YUV_P010_3P";
  case eImgFmt_YUV_P012:            return "YUV_P012";
  case eImgFmt_YVU_P012:            return "YVU_P012";
  case eImgFmt_MTK_YUV_P012:        return "MTK_YUV_P012";
  case eImgFmt_MTK_YVU_P012:        return "MTK_YVU_P012";
  case eImgFmt_ARGB8888:            return "ARGB8888";
  case eImgFmt_RGB48:               return "RGB48";
  case eImgFmt_RGB1432:             return "RGB1432";
  case eImgFmt_BAYER8:              return "BAYER8";
  case eImgFmt_BAYER10:             return "BAYER10";
  case eImgFmt_BAYER12:             return "BAYER12";
  case eImgFmt_BAYER14:             return "BAYER14";
  case eImgFmt_BAYER12_UNPAK:       return "BAYER12_UNPAK";
  case eImgFmt_FG_BAYER8:           return "FG_BAYER8";
  case eImgFmt_FG_BAYER10:          return "FG_BAYER10";
  case eImgFmt_FG_BAYER12:          return "FG_BAYER12";
  case eImgFmt_FG_BAYER14:          return "FG_BAYER14";
  case eImgFmt_WARP_1PLANE:         return "WARP_1P";
  case eImgFmt_WARP_2PLANE:         return "WARP_2P";
  case eImgFmt_WARP_3PLANE:         return "WARP_3P";
  case eImgFmt_Y8_2PLANE:           return "Y8_2P";
  case eImgFmt_Y8_3PLANE:           return "Y8_3P";
  case eImgFmt_STA_BYTE:            return "BYTE";
  case eImgFmt_STA_2BYTE:           return "2BYTE";
  case eImgFmt_STA_3BYTE:           return "3BYTE";
  case eImgFmt_STA_4BYTE:           return "4BYTE";
  case eImgFmt_STA_10BIT:           return "10BIT";
  case eImgFmt_STA_12BIT:           return "12BIT";
  case eImgFmt_AFBC_RGBA8888:       return "AFBC_RGBA8888";
  case eImgFmt_AFBC_NV21:           return "AFBC_NV21";
  case eImgFmt_AFBC_NV12:           return "AFBC_NV12";
  case eImgFmt_AFBC_YV12:           return "AFBC_YV12";
  case eImgFmt_AFBC_YUV_P010:       return "AFBC_YUV_P010";
  case eImgFmt_UFBC_BAYER10:        return "UFBC_BAYER10";
  case eImgFmt_UFBC_BAYER12:        return "UFBC_BAYER12";
  case eImgFmt_UFBC_BAYER14:        return "UFBC_BAYER14";
  case eImgFmt_UFBC_NV12:           return "UFBC_NV12";
  case eImgFmt_UFBC_YUV_P010:       return "UFBC_YUV_P010";
  case eImgFmt_UFBC_YUV_P012:       return "UFBC_YUV_P012";
  case eImgFmt_FG_BAYER12_PAK_2PLANE: return "FG2P_12";
  case eImgFmt_FG_BAYER12_PAK_3PLANE: return "FG3P_12";
  case eImgFmt_SMVR_BATCH02:        return "SMVR_BATCH02";
  case eImgFmt_SMVR_BATCH04:        return "SMVR_BATCH04";
  case eImgFmt_SMVR_BATCH08:        return "SMVR_BATCH08";
  case eImgFmt_SMVR_BATCH16:        return "SMVR_BATCH16";
  case eImgFmt_SMVR_BATCH32:        return "SMVR_BATCH32";
  case eImgFmt_ISP_TUNING:          return "ISP_TUNING";
  case eImgFmt_RGB12_PAK_4PLANE:    return "RGB12_PAK_4PLANE";
  default:                          return "UNKNOWN";
  }
}

template <typename Log>
void print(Log &log,
           const mcam::IImageBuffer* img,
           const char* prefix = NULL,
           bool force = false) {
  if (img || force) {
    MSize size = getImgSize(img);
    EImageFormat fmt = getImgFormat(img);
    MUINT32 stride = img ? img->getBufStridesInBytes(0) : 0;
    MINT32 fd = img ? img->getPlaneFD(0) : -1;
    size_t offset = img ? img->getPlaneOffsetInBytes(0) : 0;

    log.print("%ssize=(%dx%d) fmt=0x%08x(%s) "
              "stride=%d fd/offset=%d/%zu",
              prefix ? prefix : "", size.w, size.h, fmt, toName(fmt),
              stride, fd, offset);
  }
}

template <typename Log>
void print(Log &log,
           const std::vector<mcam::IImageBuffer*>& imgs,
           const char* prefix = NULL,
           bool force = false) {
  if (imgs.size() || force) {
    log.print("%s[%zu]={\n", prefix ? prefix : "", imgs.size());
    for (unsigned i = 0, n = imgs.size(); i < n; ++i) {
      log.print("%s[%d]=", i ? "\n" : "", i);
      print(log, imgs[i], NULL, true);
    }
    log.print("}\n");
  }
}

}  // namespace PPUtil
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_PPUTIL_IMGUTIL_H_
