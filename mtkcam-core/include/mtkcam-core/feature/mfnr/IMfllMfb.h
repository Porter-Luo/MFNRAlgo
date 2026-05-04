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
#ifndef INCLUDE_MTKCAM_CORE_FEATURE_MFNR_IMFLLMFB_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_MFNR_IMFLLMFB_H_

#include "IMfllEvents.h"
#include "IMfllImageBuffer.h"
#include "MfllDefs.h"
#include "MfllTypes.h"

#include <deque>   // std::deque
#include <memory>  // std::shared_ptr
#include <vector>  // std::vector

#include "mtkcam-halif/def/UITypes.h"

using NSCam::MRect;

namespace mfll {

/**
 *  IMfllMfb is a class which is resonsibility to do some operations of Pass 2.
 *      1. blending
 *      2. mixing
 *      3. color space converting
 *      4. image cropping/scaling/rotating(90 degree)
 *  For these operations, caller has to set sensor ID first (using
 * IMfllMfb::init), and perhaps it's necessary to set the sync private data.
 *
 *  @note   Pass 2 driver is NOT a thread-safe mechanism which means if you
 * process the operation in different thread may cause race condition and occur
 *          unexpected error. Therefore, IMfllMfb has done the job that make all
 *          IMfllMfb instances won't process the operation at the same time to
 * avoid race condition of Pass 2 driver.
 */
class IMfllMfb {
 public:
  static std::shared_ptr<IMfllMfb> createInstance(void);

 public:
  /**
   *  Init IMfllMfb module
   *
   *  @note               - You don't need to to unint this module it will be
   * unit in destructor.
   */
  virtual enum MfllErr init(int sensorId) = 0;

  /**
   *  Give reference of IMfllCore
   *  @param c                - IMfllCore address
   */
  virtual void setMfllCore(IMfllCore* c) = 0;

  /**
   *  Tell MfllMfb what mode is using now
   *  @param mode             - Mode to tell, default is MfllMode_NormalMfll
   */
  virtual void setShotMode(const enum MfllMode& mode) = 0;

  /**
   *  Encode YUV10 image to YUV8 image using pass 2 driver,
   *
   *  @param index        After BSS which frame number is this stage using
   *  @param input        Input buffer
   *  @param output       Output buffer
   *  @param tncso        TNCSO statistics from the bfbld stage -base frame
   *  @return             Returns MfllErr_Ok if ok
   */
  virtual enum MfllErr encodeMe(unsigned int index,
                            IMfllImageBuffer* input,
                            IMfllImageBuffer* output,
                            IMfllImageBuffer* tncso) {
    /*default not supported*/
    return MfllErr_NotSupported;
  }

  /**
   *  Encode YUV image to Pyramid YUVs buffer.
   *
   *  @param index        After BSS which frame number is this stage using
   *  @param pyramid      Inplace buffer, must be following pyramid size rules
   *  @param mc           Input buffer, full size for mc usage
   *  @param warping      Warping maping from SWME for mc usage
   *  @param vb1          valid bit stage 1 output for encodeDSValidBit usage
   */
  virtual enum MfllErr encodeDownScaling(unsigned int index,
                           vector<IMfllImageBuffer*>& pyramid,
                           IMfllImageBuffer* mc = nullptr,
                           IMfllImageBuffer* warping = nullptr,
                           IMfllImageBuffer* vb1 = nullptr) {
    /*default not supported*/
    return MfllErr_NotSupported;
  }

  /**
   *  Encode YUV image to Pyramid YUVs buffer.
   *
   *  @param index        After BSS which frame number is this stage using
   *  @param pyramid      Inplace buffer, must be following pyramid size rules
   *  @param mc           Input buffer, full size for mc usage
   *  @param warping      Warping maping from SWME for mc usage
   *  @param vb1          valid bit stage 1 output for encodeDSValidBit usage
   */
  virtual enum MfllErr encodeDownScalingValidBit(unsigned int index,
                           vector<IMfllImageBuffer*>& vb) {
    /*default not supported*/
    return MfllErr_NotSupported;
  }

  /**
   *  Do image blending with pyramid yuvs (since MFNR v4.0)
   *  Before invokes this method, you could prepare weighting memory for
   * IMfllMfb, or IMfllMfb will invoke IMfllImageBuffer::createInstance to
   * create. And IMfllImageBuffer::initBuffer is also invoked before use it.
   *
   *  @param index        index-times MSBLD
   *  @param base         Base frames as input image
   *  @param ref          Reference frames as input image
   *  @param out          Blended images
   *  @param wt_in        Weighting table input
   *  @param wt_out       Weighting table output
   *  @param vb           Valid Bit input
   *  @param tnr          TNR Statistic
   *  @param motion       Motion Map for working
   *  @param difference   differece image for working
   *  @param conf         confidence map frome SWME as input image
   *
   * Last MSBLD - AFTER
   *
   *  @param tncso          TNCSO statistics from the bfbld stage -base frame
   *  @param thumbnail      Jpeg thumbnail image if need
   *  @param output_crop    Jpeg YUV crop if need
   *  @param thumbnail_crop Jpeg thumbnail crop if need
   *
   *  @note               This function must be thread-safe
   */
  virtual enum MfllErr encodeMultiScaleBlend(unsigned int index,
                           vector<IMfllImageBuffer*>& base,
                           vector<IMfllImageBuffer*>& ref,
                           vector<IMfllImageBuffer*>& out,
                           vector<IMfllImageBuffer*>& wt_in,
                           vector<IMfllImageBuffer*>& wt_out,
                           vector<IMfllImageBuffer*>& vb,
                           vector<IMfllImageBuffer*>& tnr_in,
                           vector<IMfllImageBuffer*>& tnr_out,
                           vector<IMfllImageBuffer*>& motion,
                           IMfllImageBuffer* difference,
                           IMfllImageBuffer* conf,
                           IMfllImageBuffer* tncso = nullptr,
                           IMfllImageBuffer* thumbnail = nullptr,
                           const MRect& output_crop = MRect(),
                           const uint32_t output_transform = 0,
                           const MRect& thumbnail_crop = MRect(),
                           const uint32_t thumbnail_transform = 0,
                           IMfllImageBuffer* output2 = nullptr,
                           const MRect& output2_crop = MRect(),
                           const uint32_t output2_transform = 0) {
    /*default not supported*/
    return MfllErr_NotSupported;
  }
  /**
   *  Do image blending with pyramid yuvs (since MFNR v4.0)
   *  Before invokes this method, you could prepare weighting memory for
   * IMfllMfb, or IMfllMfb will invoke IMfllImageBuffer::createInstance to
   * create. And IMfllImageBuffer::initBuffer is also invoked before use it.
   *
   *  @param index        index-times MSBLD
   *  @param base         Base frames as input image
   *  @param ref          Reference frames as input image
   *  @param out          Blended images
   *  @param wt_in        Weighting table input
   *  @param wt_out       Weighting table output
   *  @param vb           Valid Bit input
   *  @param tnr          TNR Statistic
   *  @param motion       Motion Map for working
   *  @param difference   differece image for working
   *  @param conf         confidence map frome SWME as input image
   *
   * Last MSBLD - AFTER
   *
   *  @param tncso          TNCSO statistics from the bfbld stage -base frame
   *  @param thumbnail      Jpeg thumbnail image if need
   *  @param output_crop    Jpeg YUV crop if need
   *  @param thumbnail_crop Jpeg thumbnail crop if need
   *
   *  @note               This function must be thread-safe
   */
  virtual enum MfllErr encodeMultiScaleBlend_AIColor(
                           unsigned int index,
                           vector<IMfllImageBuffer*>& base,
                           vector<IMfllImageBuffer*>& ref,
                           vector<IMfllImageBuffer*>& out,
                           vector<IMfllImageBuffer*>& wt_in,
                           vector<IMfllImageBuffer*>& wt_out,
                           vector<IMfllImageBuffer*>& vb,
                           vector<IMfllImageBuffer*>& tnr_in,
                           vector<IMfllImageBuffer*>& tnr_out,
                           vector<IMfllImageBuffer*>& motion,
                           IMfllImageBuffer* difference,
                           IMfllImageBuffer* conf,
                           IMfllImageBuffer* tncso = nullptr,
                           IMfllImageBuffer* thumbnail = nullptr,
                           const MRect& output_crop = MRect(),
                           const uint32_t output_transform = 0,
                           const MRect& thumbnail_crop = MRect(),
                           const uint32_t thumbnail_transform = 0,
                           IMfllImageBuffer* output2 = nullptr,
                           const MRect& output2_crop = MRect(),
                           const uint32_t output2_transform = 0) {
    /*default not supported*/
    return MfllErr_NotSupported;
  }

  /**
   *  use TRAW for 10b -> 8b convert
   *
   *  @param input        buffer of result of AFBLD
   *  @param input2       buffer of second result of AFBLD if any
   *  @param output       buffer of CSC result
   *  @param output2      buffer of second CSC result if any
   */
  virtual
  enum MfllErr encodeCSCconvertBits(unsigned int index,
                                    IMfllImageBuffer* input,
                                    IMfllImageBuffer* input2,
                                    IMfllImageBuffer* output,
                                    IMfllImageBuffer* output2) {
    /*default not supported*/
    return MfllErr_NotSupported;
  }

  /**
   *  Set sync data for pass 1 and pass 2. This data should be get by
   * IspSyncControl
   *
   *  @param dataset      - Private data container
   *  @return             - Returns MfllErr_Ok if ok.
   */
  virtual enum MfllErr setSyncPrivateData(const std::deque<void*>& dataset) = 0;

  /**
   *  To set the hal meta out to MFB Lib
   *  @param meta         - The output hal meata buffer of base request
   *  @return             - If OK returns MfllErr_Ok.
   */

  virtual enum MfllErr setHalMetaOutput(void* pMeta) = 0;

  /**
   *  To set the app meta out to MFB Lib
   *  @param meta         - The output app meata buffer of base request
   *  @return             - If OK returns MfllErr_Ok.
   */

  virtual enum MfllErr setAppMetaOutput(void* pMeta) = 0;

  /**
   *  Set mix debug buffer if need.
   *
   *  @param dataset      - Private data container
   *  @return             - Returns MfllErr_Ok if ok.
   */
  virtual enum MfllErr setMixDebug(std::shared_ptr<IMfllImageBuffer> buffer) {
    /*default not supported*/
    return MfllErr_NotSupported;
  }

  /**
   *  get ai_color_stat_size for allocate working buffer
   *
   *  @return             - Returns size of AI color stat.
   */
  virtual size_t getAIcolorStatSize() {
    /*default not supported*/
    return 0;
  }

  /**
   *  get AI Color segmantation output map
   *
   *  @return             - Returns MfllErr_Ok if ok.
   */
  virtual enum MfllErr getAIcolorSemanticMap(
                              std::shared_ptr<IMfllImageBuffer> buffer) {
    /*default not supported*/
    return MfllErr_NotSupported;
  }

 protected:
  virtual ~IMfllMfb(void) {}
};
}; /* namespace mfll */

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_MFNR_IMFLLMFB_H_
