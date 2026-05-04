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
 * MediaTek Inc. (C) 2010. All rights reserved.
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

#ifndef FEATURE_CORE_FEATUREPIPE_STREAMING_MDPWRAPPER_H_
#define FEATURE_CORE_FEATUREPIPE_STREAMING_MDPWRAPPER_H_

#include <map>
#include <memory>
#include <queue>
#include <string>
#include <utility>
#include <vector>

#include "featurePipe/core/include/FatImageBufferPool.h"
#include "featurePipe/core/include/ImageBufferPool.h"
#include "mtkcam-core/hw/imgstream/IImgStream.h"
#include "mtkcam-interfaces/isphal/IHalISPAdapter.h"

#include "MDPWrapperBase.h"
#include "MtkHeader.h"

using mtk::ispcf::IHalISPAdapter;
using NSCam::NSImgStream::FrameParams;
using NSCam::NSImgStream::IImgStream;
using NSCam::NSImgStream::IMG_EXTRA_PARAM_ID_PQ_PORT_INFO;
using NSCam::NSImgStream::IMG_PORT;
using NSCam::NSImgStream::IMG_PORT_METAI;
using NSCam::NSImgStream::IMG_PORT_PIMGI;
using NSCam::NSImgStream::IMG_PORT_UNKNOW;
using NSCam::NSImgStream::IMG_PORT_WDMAO;
using NSCam::NSImgStream::IMG_PORT_WROTO;
using NSCam::NSImgStream::IMG_SCENARIO_NORMAL;
using NSCam::NSImgStream::IMG_SEC_DMA_TYPE_IMAGE;
using NSCam::NSImgStream::ImgInitParam;
using NSCam::NSImgStream::ImgParams;
using NSCam::NSImgStream::PortCaps;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

class MDPWrapperAsync final {
 public:
  explicit MDPWrapperAsync(const std::string name) : mName(name) {}
  ~MDPWrapperAsync() = default;

 public:
  inline std::unique_lock<std::mutex> uniqueLock() {
    return std::unique_lock<std::mutex>(mx);
  }
  inline std::mutex& getLocker() { return mx; }
  inline void lock() { mx.lock(); }
  inline void unlock() { mx.unlock(); }
  inline void notifyOne() { cv.notify_one(); }
  inline void notifyAll() { cv.notify_all(); }
  inline void wait(std::unique_lock<std::mutex>&& l) { cv.wait(l); }
  inline std::cv_status wait_for(std::unique_lock<std::mutex>&& l,
                                 int timeout) {
    return cv.wait_for(l, std::chrono::milliseconds(timeout));
  }
  inline void setStatus(bool Status) {
    status.store(Status, std::memory_order_relaxed);
  }
  inline bool getStatus() const {
    return status.load(std::memory_order_relaxed);
  }
  inline const char* getName() const { return mName.c_str(); }

 private:
  std::string mName;
  std::mutex mx;
  std::condition_variable cv;
  std::atomic<bool> status = false;
};

class MDPWrapper : public MDPWrapperBase {
 public:
  explicit MDPWrapper(const std::string& name, MBOOL useRecordTuning = MFALSE);
  virtual ~MDPWrapper();
  virtual MUINT32 getNumOutPort() const;
  virtual MBOOL init(MUINT32 maxFps, MUINT32 maxWidth, MUINT32 maxHeight,
    MBOOL isSecure = MFALSE);
  virtual MBOOL process(MUINT32 scenarioFPS,
                        mcam::IImageBuffer* src,
                        const PPIO_OUTPUT_ARRAY& dst,
                        bool printIO = false,
                        MUINT32 cycleTimeMs = 0,
                        bool tuningEnable = true);
  virtual MBOOL process(MUINT32 scenarioFPS,
                        mcam::IImageBuffer* src,
                        mcam::IImageBuffer* dst,
                        bool printIO = false,
                        MUINT32 cycleTimeMs = 0);
  static mtk::isphal::Buffer toISPHalBuffer(const mcam::IImageBuffer* img);

 private:
  std::shared_ptr<IHalISPAdapter> getIspHal(const MUINT32 sensorID);

  MBOOL configImgParams(std::shared_ptr<ImgParams>& imgParams,
                        const MUINT32 scenarioFPS);
  MBOOL configTuningPool(const PPIO_OUTPUT_ARRAY& ppioList);
  MBOOL configFrameParamsSrc(FrameParams& frameParams,
                             mcam::IImageBuffer* src,
                             bool printIO);
  MBOOL configFrameParamsDst(
      FrameParams& frameParams,
      const std::vector<std::pair<IMG_PORT, PPIO>>& pioList,
      bool printIO);
  MBOOL configFrameParamsPQ(
      FrameParams& frameParams,
      std::vector<std::shared_ptr<IIBuffer>>& tunBufList,
      const std::vector<std::pair<IMG_PORT, PPIO>>& ppioList,
      bool printIO);
  std::shared_ptr<IBufferPool> createTunPool(const char* name,
                                             const MSize& size);
  IMG_PORT getAvailableOutputPort(MUINT32& usedPort, const PPIO& ppio);
  MBOOL process(std::shared_ptr<ImgParams>& imgParams);

 private:
  const std::string mName;

  MBOOL mMDPWrapperDebug;
  MBOOL mMDPWrapperDisablePQ;

  std::shared_ptr<IImgStream> mImgStream;
  std::map<MUINT32, std::shared_ptr<IHalISPAdapter>> mIspHalMap;
  PortCaps mPortCapsWROTO;
  PortCaps mPortCapsWDMAO;
  MUINT32 mMaxMDPDsts = 0;

  MBOOL mUseFatPool = MFALSE;
  MBOOL mUseRecordTuning = MFALSE;
  const int maxTuningBufferNum = 4;
  std::shared_ptr<IBufferPool> mTuningPool;
  MDPWrapperAsync mAsync;
};

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_STREAMING_MDPWRAPPER_H_
