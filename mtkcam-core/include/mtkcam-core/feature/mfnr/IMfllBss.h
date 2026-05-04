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
#ifndef INCLUDE_MTKCAM_CORE_FEATURE_MFNR_IMFLLBSS_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_MFNR_IMFLLBSS_H_

#include "IMfllCore.h"
#include "IMfllNvram.h"
#include "MfllDefs.h"
#include "MfllTypes.h"

#include <memory>
#include <vector>  // std::vector

using std::vector;

namespace mfll {
class IMfllBss {
 public:
  static std::shared_ptr<IMfllBss> createInstance(void);

  /* interfaces */
 public:
  /**
   *  To init MfllBSS, and MfllBSS needs a NVRAM provider
   *  @return                 Returns MfllErr_Ok if init ok
   */
  virtual enum MfllErr init() = 0;

  /**
   *  Calcuate bss
   *  @param imgs             IMfllImageBuffer contains image
   *  @param [in/out]mvs      Motion vectors, the motion vector will be updated
   *                          as sorted mvs.
   *  @return                 New index
   */
  virtual vector<int> bss(
      const vector<std::shared_ptr<IMfllImageBuffer> >& imgs,
      vector<MfllMotionVector_t>& mvs,
      vector<int64_t>& timestamps) = 0;

  /**
   *  Caller (MfllCore) will invoke this function to set itemself to MfllBss
   *  @param c                The pointer of MfllCore caller
   *  @return                 Returns MfllErr_Ok if ok
   */
  virtual enum MfllErr setMfllCore(IMfllCore* c) = 0;

  /**
   *  To setup the percentage of ROI size from the original image
   *  @param p                Percentage in integer
   */
  virtual void setRoiPercentage(const int& p) = 0;

  /**
   *  To setup the pipeline uniquekey from first deque frame of mfll
   *  @param k                Key in integer
   */
  virtual void setUniqueKey(const int& k) = 0;

  /**
   *  BSS may tell how many frames are supposed to be skipped due to it's not
   *  good enough for blending
   *  @return                 The number of suggested skipping frame count
   * (backward)
   *  @note                   Counting from the end to the beginning.
   *                          e.g: getSkipFrameCount returns 2, and we have 6
   * frame, the suggested skipping frames are 5th, and 6th.
   */
  virtual size_t getSkipFrameCount(void) = 0;

 protected:
  virtual ~IMfllBss() {}
};
}; /* namespace mfll */

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_MFNR_IMFLLBSS_H_
