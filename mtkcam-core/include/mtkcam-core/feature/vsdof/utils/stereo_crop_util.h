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
/* MediaTek Inc. (C) 2019. All rights reserved.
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
#ifndef INCLUDE_MTKCAM_CORE_FEATURE_VSDOF_UTILS_STEREO_CROP_UTIL_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_VSDOF_UTILS_STEREO_CROP_UTIL_H_

#include <camera_custom_stereo.h>
#include <mtkcam-interfaces/feature/stereo/hal/StereoArea.h>
#include <mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h>
#include <mtkcam-interfaces/feature/stereo/hal/stereo_size_provider.h>

#include <algorithm>

namespace StereoHAL {

class CropUtil {
 public:
  static NSCam::MRect& cropRectByImageRatio(
      NSCam::MRect& rect,
      const STEREO_IMAGE_RATIO_T& IMAGE_RATIO) {
    int m, n;
    IMAGE_RATIO.MToN(m, n);
    // To make sure size will be even and fit aspect ratio
    n <<= 1;
    m <<= 1;

    // vertical center cropping
    auto baseSize = std::fmin(static_cast<float>(rect.s.w) / m,
                              static_cast<float>(rect.s.h) / n);
    int w = static_cast<int>(baseSize * m);
    int h = static_cast<int>(baseSize * n);
    rect.p.x += (rect.s.w - w) / 2;
    rect.p.y += (rect.s.h - h) / 2;
    rect.s.w = w;
    rect.s.h = h;

    return rect;
  }

  static NSCam::MRect& cropRectByFOV(NSCam::MRect& rect,
                                     const float CROP_RATIO) {
    if (CROP_RATIO >= 1.0f || CROP_RATIO < 0.0f) {
      return rect;
    }

    NSCam::MSize croppedSize(rect.s.w * CROP_RATIO, rect.s.h * CROP_RATIO);
    rect.p.x += (rect.s.w - croppedSize.w) / 2;
    rect.p.y += (rect.s.h - croppedSize.h) / 2;
    rect.s = croppedSize;

    return rect;
  }

  static StereoHAL::StereoArea& cropStereoAreaByImageRatio(
      StereoHAL::StereoArea& area,
      const STEREO_IMAGE_RATIO_T& IMAGE_RATIO) {
    NSCam::MRect rect;
    rect.p = area.startPt;
    rect.s = area.contentSize();
    cropRectByImageRatio(rect, IMAGE_RATIO);

    area.startPt = rect.p;
    area.padding = area.size - rect.s;

    return area;
  }

  static StereoHAL::StereoArea& cropStereoAreaByFOV(
      StereoHAL::StereoArea& area,
      const float CROP_RATIO) {
    NSCam::MRect rect;
    rect.p = area.startPt;
    rect.s = area.contentSize();
    cropRectByFOV(rect, CROP_RATIO);

    area.startPt = rect.p;
    area.padding = area.size - rect.s;

    return area;
  }
};

}  // namespace StereoHAL

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_VSDOF_UTILS_STEREO_CROP_UTIL_H_
