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
 * MediaTek Inc. (C) 2015. All rights reserved.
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
#define LOG_TAG "MfllCore/Memc"

#include <mtkcam-core/feature/mfnr/IMfllMemc.h>
#include <mtkcam-core/feature/mfnr/MfllLog.h>

#include <memory>

namespace mfll {

class MfllMemc : public IMfllMemc {
 public:
  MfllMemc() {}

 public:
  enum MfllErr init() {
    return MfllErr_Ok;
  }
  enum MfllErr getAlgorithmWorkBufferSize(size_t* size) {
    if (size) *size = 100;
    return MfllErr_Ok;
  }
  enum MfllErr getAlgorithmConfMapSize(MSize& size) {
    size = MSize(100, 100);
    return MfllErr_Ok;
  }
  enum MfllErr getAlgorithmMotionVecSize(MSize& size) {
    size = MSize(100, 100);
    return MfllErr_Ok;
  }
  enum MfllErr getAlgorithmWarpMapSize(MSize& size) {
    size = MSize(100, 100);
    return MfllErr_Ok;
  }
  enum MfllErr motionEstimation() {
    //
    usleep(50 * 1000);
    mfllLogD("%s: Fake aldo, sleep only", __FUNCTION__);
    return MfllErr_Ok;
  }
  enum MfllErr motionCompensation() {
    //
    usleep(50 * 1000);
    mfllLogD("%s: Fake aldo, sleep only", __FUNCTION__);
    return MfllErr_Ok;
  }
  enum MfllErr setMfllCore(IMfllCore* c __attribute__((unused))) {
    return MfllErr_Ok;
  }
  void setMotionVector(int x __attribute__((unused)),
                       int y __attribute__((unused))) {}
  void setMotionEstimationResolution(const int& w __attribute__((unused)),
                                     const int& h __attribute__((unused))) {}
  void setMotionCompensationResolution(const int& w __attribute__((unused)),
                                       const int& h __attribute__((unused))) {}
  void setAlgorithmWorkingBuffer(std::shared_ptr<IMfllImageBuffer>& buffer
                                 __attribute__((unused))) {}
  void setMeBaseImage(std::shared_ptr<IMfllImageBuffer>& img
                      __attribute__((unused))) {}
  void setMeRefImage(std::shared_ptr<IMfllImageBuffer>& img
                     __attribute__((unused))) {}
  void setMcRefImage(std::shared_ptr<IMfllImageBuffer>& img
                     __attribute__((unused))) {}
  void setMcDstImage(std::shared_ptr<IMfllImageBuffer>& img
                     __attribute__((unused))) {}
  void setMcThreadNum(const int& thread_num __attribute__((unused))) {}
  int isIgnoredMotionCompensation() { return 1; }
  void giveupMotionCompensation() {}

  void setMemcDump(int p __attribute__((unused)),
                   int r __attribute__((unused)),
                   int f __attribute__((unused))) {}

  /* To get the denominator value for Me size from algo define*/
  int32_t getMeDnRatio() {
    return 4;
  }

  /* To get the frame level confidence from ME */
  int32_t getMeFrameLevelConfidence() { return 0; }

  /* To force Me setting as manual */
  bool getForceMe(void* param_addr __attribute__((unused)),
                  size_t param_size __attribute__((unused))) {
    return true;
  }

  /* To fill Me param from NVRAM */
  bool fillMeParamFromNvram(void* param_addr __attribute__((unused)),
                            size_t param_size __attribute__((unused))) {
    return true;
  }

  //
  // New APIs
  //
 public:
  void setConfidenceMapImage(std::shared_ptr<IMfllImageBuffer>& map
                             __attribute__((unused))) {}

  void setMotionCompensationMvImage(std::shared_ptr<IMfllImageBuffer>& mv
                                    __attribute__((unused))) {}

  void setWarpingMapImage(std::shared_ptr<IMfllImageBuffer>& wm
                                    __attribute__((unused))) {}

  void setBlendType(int type __attribute__((unused))) {}

  void setCurrentIso(int iso __attribute__((unused))) {}

 public:
  virtual ~MfllMemc(void) {}
};

std::shared_ptr<IMfllMemc> IMfllMemc::createInstance() {
  return std::shared_ptr<IMfllMemc>(new MfllMemc());
}

}  // namespace mfll
