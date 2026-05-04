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
 * MediaTek Inc. (C) 2018. All rights reserved.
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
#ifndef THIRDPARTY_MTK_MFNR_INC_IMFNRBUFFERMANAGER_H_
#define THIRDPARTY_MTK_MFNR_INC_IMFNRBUFFERMANAGER_H_

#include <stdlib.h>
#include <memory>

using std::shared_ptr;
using mfll::IMfllImageBuffer;

namespace NSCam {
namespace plugin {

/******************************************************************************
 *
 ******************************************************************************/
/* Mfll Buffer Type */
enum MfllBufferType {
  MfllBuf_BFME = 0,
  MfllBuf_MeWorking,
  MfllBuf_MeConfMap,
  MfllBuf_MeMotionVec,
  MfllBuf_MeWarpMap,
  MfllBuf_DownScaled,
  MfllBuf_ValidBits,
  MfllBuf_TnrSta,
  MfllBuf_WeightingMap,
  MfllBuf_MotionMap,
  MfllBuf_DifferenceMap,
  MfllBuf_Blended,
  MfllTuningBuf_Bfme,
  MfllTuningBuf_Ds,
  MfllTuningBuf_Vb,
  MfllTuningBuf_Blend,
  /* indicates to size only */
  MfllBuf_Size,
};

struct MfllBufferParam {
  int format;
  unsigned int width;
  unsigned int height;
  unsigned int aligned_width;
  unsigned int aligned_height;
  int colorSpace;

  MfllBufferParam(int f,
                  unsigned int w,
                  unsigned int h,
                  unsigned int aligned_w,
                  unsigned int aligned_h,
                  int color_Space)
    : format(f), width(w), height(h), aligned_width(aligned_w),
      aligned_height(aligned_h), colorSpace(color_Space) {}
  MfllBufferParam() {
    format = 0;
    width = 0;
    height = 0;
    aligned_width = 0;
    aligned_height = 0;
    colorSpace = 0;
  }
};

class IMFNRBufferManager {
  // Constructor & destructor
 public:
  virtual ~IMFNRBufferManager() {}

  virtual void process(MSize size) {}

  virtual void finish() {}

  virtual shared_ptr<mfll::IMfllImageBuffer> getMfllBuffer(
                                                   MfllBufferParam param,
                                                   MfllBufferType buftype,
                                                   unsigned int index,
                                                   unsigned int scale = 0) {
    return nullptr;
  }

  virtual shared_ptr<mcam::IImageBuffer> getImgBuffer(
                                                   MfllBufferParam param,
                                                   MfllBufferType buftype,
                                                   unsigned int index,
                                                   unsigned int scale = 0) {
    return nullptr;
  }

 public:
};  // class IMFNRBufferManager

class IMFNRBufferManagerFactory {
 public:
  static shared_ptr<IMFNRBufferManager> createBufferManager();
};  // class IMFNRBufferManagerFactory

}  // namespace plugin
}  // namespace NSCam
#endif  // THIRDPARTY_MTK_MFNR_INC_IMFNRBUFFERMANAGER_H_
