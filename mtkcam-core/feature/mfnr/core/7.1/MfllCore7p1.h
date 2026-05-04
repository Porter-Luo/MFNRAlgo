/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2018. All rights reserved.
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
#ifndef FEATURE_MFNR_CORE_7_1_MFLLCORE7P1_H_
#define FEATURE_MFNR_CORE_7_1_MFLLCORE7P1_H_

#include <core/7.1/MfllCore.h>
#include <mtkcam-core/feature/mfnr/IMfllImageBuffer.h>

// STL
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace mfll {

class MfllCore7p1 : public MfllCore {
 public:
  MfllCore7p1(void);
  virtual ~MfllCore7p1(void) = default;

  //
  // Override
  //
 public:
  std::shared_ptr<IMfllImageBuffer> retrieveBuffer(const enum MfllBuffer& s,
                                          unsigned int index = 0) override;
  std::shared_ptr<IMfllImageBuffer> retrievePyramidBuffer(
      const enum MfllBuffer& s,
      unsigned int index = 0,
      int stage = 0) override;
  enum MfllErr releaseBuffer(const enum MfllBuffer& s,
                             unsigned int index = 0) override;

  enum MfllErr do_Init(const MfllConfig_t& cfg) override;
  enum MfllErr do_AllocDsBuffer(void* void_index) override;
  enum MfllErr do_AllocMsbldBuffer(void* void_index) override;
  enum MfllErr do_AllocMemcWorking(void* void_index) override;
  enum MfllErr do_AllocYuvGolden(JOB_VOID) override;
  enum MfllErr do_MotionEstimation(void* void_index) override;
  enum MfllErr do_MotionCompensation(void* void_index) override;
  enum MfllErr do_EncodeBfme(void* void_index) override;
  enum MfllErr do_EncodeDs(void* void_index) override;
  enum MfllErr do_EncodeVb(void* void_index) override;
  enum MfllErr do_MsBlending(void* void_index) override;
  enum MfllErr do_AISeg(void* void_index) override;
  unsigned int getVersion() override;
  std::string getVersionString() override;
  vector<int> getMemcFrameLvConfs(void) override;

  //
  // New implementations
  //
 protected:
  // To create a difference image for MSBLD. The difference image
  // is an NV21 image.
  //  @param width            Width in pixel of source image (full size).
  //  @param height           Height in pixel of source image (full size).
  virtual std::shared_ptr<IMfllImageBuffer>
  createDifferenceImage(size_t width, size_t height, const char* bufName = "");

  // To create a confidence map image for MEMC v1.1 (and upon). The confidence
  // map is an one plane 8 bits image.
  //  @param width            Width in pixel of source image (qyuv size).
  //  @param height           Height in pixel of source image (qyuv size).
  virtual std::shared_ptr<IMfllImageBuffer> createConfidenceMap(
      size_t width,
      size_t height,
      const char* bufName = "",
      unsigned int index = 0);

  // To create a motion compensation motion vector for MEMC v1.3 (and upon). The
  // motion vector is an one plane 32 bits image.
  //  @param width            Width in pixel of source image (full size).
  //  @param height           Height in pixel of source image (full size).
  virtual std::shared_ptr<IMfllImageBuffer> createMcMotionVector(
      size_t width,
      size_t height,
      const char* bufName = "",
      unsigned int index = 0);

  // To create a motion compensation warping map for MEMC v2.0 (and upon). The
  // motion vector is an one plane 32 bits image.
  //  @param width            Width in pixel of source image (qyuv size).
  //  @param height           Height in pixel of source image (qyuv size).
  virtual std::shared_ptr<IMfllImageBuffer> createMcWarpingMap(
      size_t width,
      size_t height,
      const char* bufName = "",
      unsigned int index = 0);

  // To create a Mix debug buffer for Mix.
  virtual std::shared_ptr<IMfllImageBuffer> createMixDebugBuffer(
      std::shared_ptr<IMfllImageBuffer> src,
      std::shared_ptr<IMfllImageBuffer> bld,
      const char* bufName = "");

  // To create a working buffer for CSC.
  virtual std::shared_ptr<IMfllImageBuffer> createCSCinputBuffer(
      std::shared_ptr<IMfllImageBuffer> out,
      const char* bufName = "");

  // To create a valid bit pyramid for MSDS.
  // It is an one plane 8 bits image.
  //  @param width            Width in pixel of source image (full size).
  //  @param height           Height in pixel of source image (full size).
  virtual std::shared_ptr<IMfllImageBuffer>
  createMcValidBit(size_t width, size_t height, const char* bufName = "");

  // To create a tnr statistics pyramid for MSBLD.
  // It is an one plane 32 bits image.
  virtual std::shared_ptr<IMfllImageBuffer> createTnrStatistics(
      const char* bufName = "");

  // To create a tnr motion pyramid for MSBLD.
  // It is an one plane 8 bits image.
  //  @param width            Width in pixel of source image (full size).
  //  @param height           Height in pixel of source image (full size).
  virtual std::shared_ptr<IMfllImageBuffer>
  createTnrMotion(size_t width, size_t height, const char* bufName = "");

  //
  // Attributes
  //
 protected:
  // Confidence map amount equals to blend frame number
  vector<int> m_aryMemcFrameLevelConf;
  ImageBufferPack m_imgDifferenceImage[MFLL_MAX_FRAMES];
  ImageBufferPack m_imgConfidenceMaps[MFLL_MAX_FRAMES];
  ImageBufferPack m_imgMotionCompensationMvs[MFLL_MAX_FRAMES];
  ImageBufferPack m_imgWarpingMap[MFLL_MAX_FRAMES];
  ImageBufferPack m_imgMixDebug;
  ImageBufferPack m_imgCSCInBuf;
  ImageBufferPack m_imgCSCInBuf2;
  PyramidImages m_ImgValidBit[MFLL_MAX_FRAMES];
  PyramidImages m_ImgTnrSta[2];
  PyramidImages m_ImgTnrMotion;

  PyramidImages* m_ptrImgTnrStaIn;   // indicates to input of Tnrs
  PyramidImages* m_ptrImgTnrStaOut;  // indicates to output of Tnrs

  bool m_isCSCenable;
}; /* class MfllCore7p1 */
}; /* namespace mfll */

#endif  // FEATURE_MFNR_CORE_7_1_MFLLCORE7P1_H_
