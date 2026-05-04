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

#ifndef INCLUDE_MTKCAM_CORE_FEATURE_UTILS_P2_CROPPER_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_UTILS_P2_CROPPER_H_

#include <mtkcam-core/feature/utils/log/ILogger.h>
#include <mtkcam-core/feature/utils/p2/P2HWNodeID.h>

namespace NSCam {
namespace Feature {
namespace P2Util {

class Cropper {
 public:
  enum CropMask {
    USE_RESIZED        = 0x01,
    USE_FULL_CROP      = 0x01 << 1,
    USE_CROP_RATIO     = 0x01 << 2 ,
    USE_PHYSICAL       = 0x01 << 3,
    USE_FD_SENSOR_CROP = 0x01 << 4,
  };

  Cropper() {}
  virtual ~Cropper() {}

  virtual MBOOL isValid() const = 0;
  virtual MSize getSensorSize() const = 0;
  virtual MRectF getSensorCrop(P2::ID_IMG mirrorInID) const = 0;
  virtual MRectF getResizedCrop(P2::ID_IMG mirrorInID) const = 0;
  virtual MRectF getP1Crop(P2::ID_IMG mirrorInID) const = 0;
  virtual MSize getP1OutSize(P2::ID_IMG mirrorInID) const = 0;

  virtual MRectF calcViewAngleF(const ILog& log,
                                const MSize& size,
                                MUINT32 cropFlag,
                                const float widthCropRatio,
                                const float heightCropRatio,
                                const MUINT32 dmaConstrainFlag,
                                P2::ID_IMG mirrorInID) const = 0;

  virtual MRect getActiveCrop() const = 0;
  virtual MRect toActive(const MRectF& cropF,
                         P2::ID_IMG mirrorInID,
                         MBOOL resize) const = 0;
  virtual MRect toActive(const MRect& crop,
                         P2::ID_IMG mirrorInID,
                         MBOOL resize) const = 0;
  virtual MRect toSensor(const MRectF& cropF,
                         P2::ID_IMG mirrorInID) const = 0;
  virtual MRect toSensor(const MRect& crop,
                         P2::ID_IMG mirrorInID) const = 0;
  virtual MVOID dump(const ILog& log) const = 0;
};

}  // namespace P2Util
}  // namespace Feature
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_UTILS_P2_CROPPER_H_
