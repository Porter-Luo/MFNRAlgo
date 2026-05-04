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
 * MediaTek Inc. (C) 2023. All rights reserved.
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

#ifndef FEATURE_AICOLOR_2_0_CAPTUREAICOLOR_H_
#define FEATURE_AICOLOR_2_0_CAPTUREAICOLOR_H_

#include <mtkcam-core/feature/AIColor/ICaptureAIColor.h>

#include <mtkcam-interfaces/isphal/IHalISPAdapter.h>
#include <mtkcam-interfaces/utils/TuningUtils/CommonRule.h>
#include <mtkcam-core/hw/imgstream/IImgStream.h>

#include <mutex>
#include <memory>
#include <future>
#include <atomic>
#include <unordered_map>
#include <condition_variable>

#include "BasicModule/auto/isp/isp_db_Type.h"

using mtk::ispcf::IHalISPAdapter;
using mcam::IImageBuffer;
using mcam::IImageBufferHeap;
using NSCam::NSImgStream::IImgStream;
using NSCam::NSImgStream::ImgParams;

namespace NSCam {
namespace CaptureAIColor {


struct AisegHalPack {
  std::shared_ptr<AisegHal> mAisegHal = nullptr;
  std::shared_ptr<IImgStream> mImgStream = nullptr;
  std::mutex mx;
  MINT32 sensorID = -1;  // Sensor ID for creating AisegHal
  bool isInit = false;  // Flag for init or not init.
  void* mModelParam = nullptr;  // Model Param from processCap_init
  ~AisegHalPack();
};

class AisegHalPackContainer {
 public:
  static std::shared_ptr<AisegHalPackContainer> getInstance();

  // If mEarlyInit and refcnt 0->1, create AisegHalPack with sensor id 0
  // The init is asynchronized.
  void init();

  // If refcnt 1-> 0, free all AisegHalPack
  void deInit();

  /**
   * Get the AisegHalPack instance with the specific sensorID. If can't get
   * the AisegHalPack with the specific sensorID, this function will create
   * a new AisegHalPack with the input sensorID and return it.
   * @param sensorID The sensorID to get corresponding AisegHalPack.
   * @param init The newly created AisegHalPack instance should be initialized
   * or not.
   * @note The returned AisegHalPack should not be nullptr if this
   * function is done successfully.
   */
  std::shared_ptr<struct AisegHalPack> getPack(MINT32 sensor, bool init);

 public:
  AisegHalPackContainer();
  ~AisegHalPackContainer() {}

 private:
  bool mModeReuse;
  bool mNeedEarlyInit;
  MINT32 mInitSleepTime;

  std::mutex mLock;

  // The following is protected by lock
  MUINT32 mRefCnt;
  std::unordered_map<MINT32, std::shared_ptr<AisegHalPack>> mMap;
};

class CaptureAIColor : public ICaptureAIColor {
 public:
  ProposeOutParam propose();
  bool init();
  ProcessStatus isProcessed();
  MVOID process(const ICaptureAIColor::ProcessInParam &in);
  MVOID getResult(std::shared_ptr<IImageBuffer> &label_map,
                  mtk::isphal::AiCaptureInfo &out);
  inline MINT32 getTimeStamp() {return mTimestamp;}
  inline bool isValid() {return mCreateValid;}

 public:
  explicit CaptureAIColor(const InitParam &init);
  ~CaptureAIColor();

 public:
  class EnquePackage {
   public:
    std::mutex mx;
    std::condition_variable cv;
    bool callbackDone = false;
  };

 private:
  struct P2Pack {
    // input metadata
    IMetadata* halMetadata = nullptr;
    IMetadata* appMetadata = nullptr;

    // input image buffer
    IImageBuffer* inputImage = nullptr;

    NSIspTuning::EStage_T stage;
    MINT32 sensorExp = -1;
  };
  P2Pack mPack = {};
  std::shared_ptr<IImageBuffer> mMetaBuf = nullptr;
  std::shared_ptr<IImageBuffer> mResizeBuf = nullptr;

 private:
  bool queryAisegHal();
  bool isEnableNR();
  bool isEnableEE();
  bool isEnableAIColor();
  bool onInit(const P2Pack& pack);
  bool prepareTuning(const P2Pack& pack);
  bool prepareImgParams(ImgParams* mParam, const P2Pack& pack);
  bool allocateSemanticMap();
  bool allocatePersonMap();
  bool allocateLabelMap();

 private:
  MINT32 mTimestamp = 0;
  MINT32 mIso = 0;
  MINT32 mLV = 0;
  MINT32 mSensorID = -1;
  MINT32 mSensorMode = -1;
  MINT32 mFrameID = 0;
  bool mEnableAIColor = false;
  bool mEnableNR = false;
  bool mEnableEE = false;
  bool isYUV3OValid = false;
  bool mCreateValid = true;
  std::atomic <ProcessStatus> mStatus = kNotCalled;
  std::future<void> mAsyncStatus;
  TIMING mTiming = TIMING_NONE;

 private:
  query_cap_out_t mQueryOut = {};
  aiseg_process_cap_out_t mCapRunOut = {};
  mtk::isphal::AiCaptureInfo mInfo = {};
  mtk_isp_buf_info mIsphalInfo = {};

 private:
  std::shared_ptr<IImageBufferHeap> mBufferHeap = nullptr;
  std::shared_ptr<IImageBuffer> mPersonMap = nullptr;
  std::shared_ptr<IImageBuffer> mSemanticMap = nullptr;
  std::shared_ptr<IImageBuffer> mLabelMap = nullptr;
  std::shared_ptr<isp_aicolorparam_Param> mTuningAIColorParam = nullptr;
  std::shared_ptr<isp_fwcsee_Param> mTuningEEParam = nullptr;
  std::shared_ptr<isp_fwcssnr_Param> mTuningNRParam = nullptr;
  std::shared_ptr<sem_t> mSem = nullptr;

 public:
  std::shared_ptr<AisegHalPack> mAisegHalPack = nullptr;
};  // class CaptureAIColor

};  // namespace CaptureAIColor
};  // namespace NSCam

#endif  // FEATURE_AICOLOR_2_0_CAPTUREAICOLOR_H_
