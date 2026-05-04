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
#ifndef FEATURE_MFNR_MODULES_MEMC_2_0_MFLLMEMC_H_
#define FEATURE_MFNR_MODULES_MEMC_2_0_MFLLMEMC_H_

#include <mtkcam-core/feature/featurePipe/CaptureTuningProvider.h>
#include <mtkcam-core/feature/mfnr/IMfllMemc.h>

// NDD
#include <mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h>
#include <mtkcam-interfaces/utils/ndd/INdd.h>
// ALGORITHM
#include <libMfbllWrapper.h>


#include <memory>


#include "BasicModule/auto/isp/isp_db_Type.h"

namespace mfll {
class MfllMemc : public IMfllMemc {
 public:
  MfllMemc();

 public:
  enum MfllErr init();
  enum MfllErr getAlgorithmWorkBufferSize(size_t* size);
  enum MfllErr getAlgorithmConfMapSize(MSize& size);
  enum MfllErr getAlgorithmMotionVecSize(MSize& size);
  enum MfllErr getAlgorithmWarpMapSize(MSize& size);
  enum MfllErr motionEstimation();
  enum MfllErr motionCompensation();
  enum MfllErr setMfllCore(IMfllCore* c) {
    m_pCore = c;
    return MfllErr_Ok;
  }
  void setMotionVector(int x, int y) {
    m_globalMv.x = x;
    m_globalMv.y = y;
  }
  void setMotionEstimationResolution(const int& w, const int& h) {
    m_widthMe = w;
    m_heightMe = h;
    updateIsUsingFullMemc();
  }
  void setMotionCompensationResolution(const int& w, const int& h) {
    m_widthMc = w;
    m_heightMc = h;
    updateIsUsingFullMemc();
  }
  void setAlgorithmWorkingBuffer(std::shared_ptr<IMfllImageBuffer>& buffer) {
    m_imgWorkingBuffer = buffer;
  }
  void setMeBaseImage(std::shared_ptr<IMfllImageBuffer>& img) {
    m_imgSrcMe = img;
  }
  void setMeRefImage(std::shared_ptr<IMfllImageBuffer>& img) {
    m_imgRefMe = img;
  }
  void setMcRefImage(std::shared_ptr<IMfllImageBuffer>& img) {
    m_imgRefMc = img;
  }
  void setMcDstImage(std::shared_ptr<IMfllImageBuffer>& img) {
    m_imgDstMc = img;
  }
  void setMcThreadNum(const int& thread_num) { m_mcThreadNum = thread_num; }
  int isIgnoredMotionCompensation() { return m_isIgnoredMc; }
  void giveupMotionCompensation() { m_isIgnoredMc = 1; }

  void setMemcDump(int p, int r, int f) {
    m_dump_uniqueKey = p;
    m_dump_requestNum = r;
    m_dump_framNum = f;
  }

  /* To get the denominator value for Me size from algo define*/
  int32_t getMeDnRatio() {
    // defined in SRS
    if (m_pCore)
      return m_pCore->isMemcDownscale() ? 2 : 4;

    return PROC1_DN_RATIO;
  }

  /* To get the frame level confidence from ME */
  int32_t getMeFrameLevelConfidence() { return m_frameLevelConfidence; }

  /* To force Me setting as manual */
  bool getForceMe(void* param_addr, size_t param_size);

  /* To fill Me set proc param */
  bool fillMeSetProcParam(void* param_addr, size_t param_size);

  //
  // New APIs
  //
 public:
  void setConfidenceMapImage(std::shared_ptr<IMfllImageBuffer>& map) override {
    m_imgConfidenceMap = map;
  }

  void setMotionCompensationMvImage(
      std::shared_ptr<IMfllImageBuffer>& mv) override {
    m_imgMotionCompensationMv = mv;
  }

  void setWarpingMapImage(std::shared_ptr<IMfllImageBuffer>& wm) override {
    m_imgWarpingMap = wm;
  }

  void setBlendType(int type) override { m_bldType = type; }

  void setCurrentIso(int iso) override { m_currIso = iso; }

 private:
  inline void updateIsUsingFullMemc() {
    /* if resolution is different, try it as using full MC */
    m_isUsingFullMc =
        (m_widthMe == m_widthMc && m_heightMe == m_heightMc) ? 0 : 1;
  }

  void updateMeExif();

 private:
  IMfbll* m_mfbll;

  int m_widthMe;
  int m_heightMe;
  int m_widthMc;
  int m_heightMc;
  int m_mcThreadNum;

  MfllMotionVector_t m_globalMv;

  volatile int m_isUsingFullMc;
  volatile int m_isIgnoredMc;
  volatile int m_frameLevelConfidence;
  volatile int m_bldType;
  volatile int m_currIso;
  volatile int m_dump_uniqueKey;
  volatile int m_dump_requestNum;
  volatile int m_dump_framNum;

  /* image buffer of confidence map */
  std::shared_ptr<IMfllImageBuffer> m_imgConfidenceMap;
  std::shared_ptr<IMfllImageBuffer> m_imgMotionCompensationMv;
  std::shared_ptr<IMfllImageBuffer> m_imgWarpingMap;

  /* image buffers for algorithm working, decStrong after motionCompensation */
  std::shared_ptr<IMfllImageBuffer> m_imgWorkingBuffer;

  /* image buffers for ME, decStrong after motionEstimation() */
  std::shared_ptr<IMfllImageBuffer> m_imgSrcMe;
  std::shared_ptr<IMfllImageBuffer> m_imgRefMe;

  /* image buffers for MC, decStrong after motionCompensation */
  std::shared_ptr<IMfllImageBuffer> m_imgRefMc;
  std::shared_ptr<IMfllImageBuffer> m_imgDstMc;

  std::shared_ptr<isp_swme_Param> m_dbParam;

  IMfllCore* m_pCore;

  IMFBLL_GET_PROC_INFO_STRUCT m_WorkingBufInfo;

 public:
  virtual ~MfllMemc(void);
};
}; /* namespace mfll */

#endif  // FEATURE_MFNR_MODULES_MEMC_2_0_MFLLMEMC_H_
