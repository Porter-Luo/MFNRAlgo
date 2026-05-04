/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2010. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

/*******************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
 *AND AGREES THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK
 *SOFTWARE") RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO
 *BUYER ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 *WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 *WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 *NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 *RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED
 *IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK ONLY TO
 *SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
 *SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
 *LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
 *MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
 *REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK
 *FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
 *WITH THE LAWS OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
 *PRINCIPLES.
 ******************************************************************************/
#ifndef FEATURE_COMMON_VSDOF_HAL_INCLUDE_INTERNAL_COMMON_STEREO_DP_UTIL_H_
#define FEATURE_COMMON_VSDOF_HAL_INCLUDE_INTERNAL_COMMON_STEREO_DP_UTIL_H_

#include <memory>
#include <string>

#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"
#include "mtkcam-interfaces/utils/std/Format.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

#define STEREO_DP_UTIL_TAG "StereoDpUtil"

#define CHECK_DP_SUCCESS(opStr, status)                                        \
  if (status != DP_STATUS_RETURN_SUCCESS) {                                    \
    CAM_ULOGD_TAG(NSCam::Utils::ULog::MOD_VSDOF_HAL, STEREO_DP_UTIL_TAG, "%s", \
                  "Operation failed: " #opStr);                                \
    return false;                                                              \
  }

class StereoDpUtil {
 public:
  static std::shared_ptr<mcam::IImageBuffer> allocImageBuffer(
      const char* TAG,
      const char* bufName,
      NSCam::EImageFormat fmt,
      NSCam::MSize size,
      bool isGB = false) {
    std::shared_ptr<mcam::IImageBuffer> retImage;
    if (NULL == TAG || 0 == strlen(TAG) ||
        (NSCam::eImgFmt_YV12 != fmt && NSCam::eImgFmt_I420 != fmt &&
         NSCam::eImgFmt_Y8 != fmt && NSCam::eImgFmt_RGBA8888 != fmt)) {
      return retImage;
    }

    std::string allocTag("mtkcam-");
    allocTag += TAG;

    if (StereoSettingProvider::isLogEnabled()) {
      switch (fmt) {
        case NSCam::eImgFmt_Y8:
          CAM_ULOGD_TAG(NSCam::Utils::ULog::MOD_VSDOF_HAL, TAG,
                        "alloc %d x %d, fmt 0x%X(NSCam::eImgFmt_Y8)", size.w,
                        size.h, fmt);
          break;
        case NSCam::eImgFmt_RGBA8888:
          CAM_ULOGD_TAG(NSCam::Utils::ULog::MOD_VSDOF_HAL, TAG,
                        "alloc %d x %d, fmt 0x%X(NSCam::eImgFmt_RGBA8888)",
                        size.w, size.h, fmt);
          break;
        case NSCam::eImgFmt_I420:
          CAM_ULOGD_TAG(NSCam::Utils::ULog::MOD_VSDOF_HAL, TAG,
                        "alloc %d x %d, fmt 0x%X(NSCam::eImgFmt_I420)", size.w,
                        size.h, fmt);
          break;
        case NSCam::eImgFmt_YV12:
        default:
          CAM_ULOGD_TAG(NSCam::Utils::ULog::MOD_VSDOF_HAL, TAG,
                        "alloc %d x %d, fmt 0x%X(NSCam::eImgFmt_YV12)", size.w,
                        size.h, fmt);
          break;
      }
    }

    mcam::IImageBufferAllocator::ImgParam imgParam(
        fmt, size,
        mcam::eBUFFER_USAGE_SW_READ_OFTEN | mcam::eBUFFER_USAGE_SW_WRITE_OFTEN);
    //
    if (isGB) {
      imgParam.usage = imgParam.usage | mcam::eBUFFER_USAGE_HW_RENDER |
                       mcam::eBUFFER_USAGE_HW_TEXTURE;
    }

    retImage =
        mcam::IImageBufferAllocator::alloc(allocTag.c_str(), bufName, imgParam);

    if (retImage.get()) {
      if (isGB) {
        if (!retImage->lockBuf(allocTag.c_str(), imgParam.usage)) {
          CAM_ULOGD_TAG(NSCam::Utils::ULog::MOD_VSDOF_HAL, TAG, "%s",
                        "lock GBuffer failed");
        }
      } else {
        if (!retImage->lockBuf(
                allocTag.c_str(),
                mcam::eBUFFER_USAGE_SW_MASK | mcam::eBUFFER_USAGE_HW_MASK)) {
          CAM_ULOGD_TAG(NSCam::Utils::ULog::MOD_VSDOF_HAL, TAG, "%s",
                        "lock Buffer failed");
        }
      }
    }
    return retImage;
  }

  static bool freeImageBuffer(const char* TAG,
                              std::shared_ptr<mcam::IImageBuffer>& imgBuf) {
    if (NULL == TAG || 0 == strlen(TAG) || NULL == imgBuf.get()) {
      return false;
    }

    if (!imgBuf->unlockBuf(TAG)) {
      CAM_ULOGD_TAG(NSCam::Utils::ULog::MOD_VSDOF_HAL, TAG, "%s",
                    "unlock Buffer failed");
      return false;
    }

    imgBuf = NULL;

    return true;
  }

  static bool removePadding(mcam::IImageBuffer* src,
                            mcam::IImageBuffer* dst,
                            const StereoHAL::StereoArea& srcArea) {
    NSCam::MSize dstSize = dst->getImgSize();
    StereoHAL::StereoArea area = srcArea;
    if (dstSize.w > area.size.w || dstSize.h > area.size.h) {
      return false;
    }

    MUINT8* pImgIn = reinterpret_cast<MUINT8*>(src->getBufVA(0));
    MUINT8* pImgOut = reinterpret_cast<MUINT8*>(dst->getBufVA(0));
    ::memset(pImgOut, 0, dstSize.w * dstSize.h);
    // Copy Y
    pImgIn = pImgIn + area.size.w * area.startPt.y + area.startPt.x;
    for (int i = dstSize.h - 1; i >= 0;
         --i, pImgOut += dstSize.w, pImgIn += area.size.w) {
      ::memcpy(pImgOut, pImgIn, dstSize.w);
    }

    // Copy UV
    if (src->getImgFormat() == NSCam::eImgFmt_YV12 &&
        dst->getImgFormat() == NSCam::eImgFmt_YV12 &&
        src->getPlaneCount() == 3 && dst->getPlaneCount() == 3) {
      dstSize.w /= 2;
      dstSize.h /= 2;
      area /= 2;
      for (int p = 1; p < 3; ++p) {
        pImgIn = reinterpret_cast<MUINT8*>(src->getBufVA(p));
        pImgOut = reinterpret_cast<MUINT8*>(dst->getBufVA(p));
        ::memset(pImgOut, 0, dstSize.w * dstSize.h);

        pImgIn = pImgIn + area.size.w * area.startPt.y + area.startPt.x;
        for (int i = dstSize.h - 1; i >= 0;
             --i, pImgOut += dstSize.w, pImgIn += area.size.w) {
          ::memcpy(pImgOut, pImgIn, dstSize.w);
        }
      }
    }

    return true;
  }
};

#endif  // FEATURE_COMMON_VSDOF_HAL_INCLUDE_INTERNAL_COMMON_STEREO_DP_UTIL_H_
