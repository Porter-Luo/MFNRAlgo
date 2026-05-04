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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#ifndef PIPELINE_HWNODE_PREPROCNODE_ADAPTER_EXTENDRAW_EXTENDRAW_H_
#define PIPELINE_HWNODE_PREPROCNODE_ADAPTER_EXTENDRAW_EXTENDRAW_H_

#include <future>
#include <memory>
#include <queue>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "mtkcam-core/pipeline/utils/PreProc/IPreProc.h"
#include "mtkcam-core/hw/imgstream/IImgStream.h"
#include "mtkcam-core/feature/sys/SttCli.h"
#include "mtkcam-interfaces/isphal/IHalISPAdapter.h"
#include "mtkcam-interfaces/utils/ndd/INdd.h"
#include "mtkcam-interfaces/utils/odt/IOnDeviceTuning.h"


#ifndef cc_likely
#define cc_likely(x) __builtin_expect(!!(x), 1)
#endif

#ifndef cc_unlikely
#define cc_unlikely(x) __builtin_expect(!!(x), 0)
#endif

namespace NSCam {
namespace v3 {
namespace pipeline {
namespace PreProc {

using NSCam::NSImgStream::FrameParams;
using NSCam::NSImgStream::PortInfo;
using NSCam::NSImgStream::IMG_PORT;
using NSCam::NSImgStream::IMG_PORT_UNKNOW;
using NSCam::NSImgStream::IMG_RESIZE_RATIO;
using IImgStream = NSCam::NSImgStream::IImgStream;
using mtk::ispcf::IHalISPAdapter;
using NSCam::TuningUtils::eModule;
using NSCam::TuningUtils::NddData;
using NSCam::TuningUtils::eCategory;
using NSCam::TuningUtils::eSensorId;
using NSCam::TuningUtils::INdd;
using NSCam::NSCamFeature::NSFeaturePipe::P2G::SttCli;
using NSCam::NSCamFeature::NSFeaturePipe::P2G::SttResult;
using NSCamFeature::NSFeaturePipe::P2G::eSttNotifyEvt;
using NSCamFeature::NSFeaturePipe::P2G::STT_NOTIFY_WAIT_FINISH;

class ImageBufferPool {
 public:
  struct PoolConfig {
    string mClientName;
    string mBufName;
    EImageFormat format = eImgFmt_UNKNOWN;
    MSize size = MSize(0, 0);
    size_t strideAlignInByte = 0;
    size_t poolSize = 0;
  };

  static std::shared_ptr<ImageBufferPool> create(PoolConfig config);
  explicit ImageBufferPool(PoolConfig config);
  void alloc();
  std::shared_ptr<IImageBuffer> acquireBuffer(uint32_t timeoutMs = 3000);
  void returnBuffer(std::shared_ptr<IImageBuffer>&& buffer);
  void waitUntilAllocDone();

 private:
  PoolConfig mConfig;
  std::vector<std::shared_ptr<IImageBuffer>> mBuffers;
  std::mutex mLock;
  std::condition_variable mCond;
};

class ExtendRaw : public IPreProc {
 public:
  static bool isSupportAPUDC(int format);

  int32_t init(const InitParam&) override;
  int32_t start() override;
  int32_t enque(uint32_t frameNo, const Request& request) override;
  int32_t deque(uint32_t frameNo, Result& result) { return 0; }
  int32_t stop() override;
  int32_t uninit() override;

 protected:
  struct OutputInfo {
    IImageBuffer* buffer;
    MRect crop;
    IMG_RESIZE_RATIO ratio;
    IMAGE_STREAM streamType;
  };

  struct ExtendRawPort {
    IMG_PORT port = IMG_PORT_UNKNOW;
    std::queue<OutputInfo> outputs;
  };

  struct TuningInfo {
    std::vector<std::shared_ptr<mcam::IImageBuffer>> tuningBufSet;
    int batchNum = 1;
  };

  struct ExtendRawEnqData {
    uint32_t frameNo = 0;
    ExtendRaw* extendRaw = nullptr;
    Request request;
    Result result;
    // hold life cycle
    TuningInfo tuningInfo;
    std::shared_ptr<mcam::IImageBuffer> dbgBuf;
  };

 protected:
  int32_t initImgStream(const InitParam& param);

  void initStreamIdMap(const InitParam& param);

  bool initSttCli(const uint32_t sensorID);

  void prepareOutputPort(FrameParams& frame,
                         IMG_PORT portIdx,
                         const OutputInfo& outInfo);

  IMG_RESIZE_RATIO getResizeRatio(IImageBuffer* f0, IImageBuffer* f1);

  MRect getCrop(const Request& request, const IMAGE_STREAM streamType);

  static void onImgStreamCallbackAsync(
    const std::shared_ptr<const NSImgStream::ImgParams> param);

  inline bool isValidCrop(const MRect& crop);

  mtk::isphal::Buffer toISPHalBuffer(const mcam::IImageBuffer* img);

  bool getTuning(const Request& request,
                 TuningInfo& tuningInfo);

  bool processXTRAW(uint32_t frameNo, const Request& request);

  void setNDDData(NddData &nddData,
                  const Request& req);

  void dumpNDD(NddData &nddData, const PortInfo& portInfo);
  void dumpNDD(const NSImgStream::ImgParams& params);

  void dumpP2IO(const NSImgStream::ImgParams& params);

  void dumpImgParam(const NSImgStream::ImgParams& params);

  inline eModule getModule(int32_t portIdx);

  inline const char* portIdxToName(int32_t portIdx);

  inline const char* ratioToName(IMG_RESIZE_RATIO ratio);

  void initBufferPool();

  void initFrameParams(FrameParams& frameParams, const Request& request);

  void prepareInputPort(FrameParams& frame,
                        IMG_PORT portIdx,
                        std::shared_ptr<IImageBuffer> buffer);
  inline bool needResize(OutputInfo& output);

  std::shared_ptr<IImageBuffer> refineInput(FrameParams& prev,
                                            FrameParams& curr);

 protected:
  std::shared_ptr<IImgStream> mpImgStream = nullptr;
  std::unordered_map<int32_t, std::shared_ptr<mtk::ispcf::IHalISPAdapter>>
    mHalIspMap;
  std::shared_ptr<SttCli> mSttCli = nullptr;
  std::array<StreamId_T, IMAGE_STREAM_NUM> mStreamIdMap = {};

  bool mNeedHistoryStt = false;
  std::atomic<bool> mSttWaitFinishNotify = false;
  INdd* mNDD = nullptr;
  std::shared_ptr<TuningUtils::IOdtUtils> mOdtUtil;
  MSize mInSize = MSize(0, 0);
  size_t mTunSize = 0;
  int mDebugDump = 0;
  int mLogLevel = 0;
  uint32_t mStage;
  std::mutex mMx;
  volatile bool mClosed = false;
  IPreProcNotify* mpPreProcNotify;
  int mFps = 30;
  int mTuningAction = 0;

  std::shared_ptr<ImageBufferPool> mTuningBufPool;
  std::future<void> mPoolAllocFuture;
};

}  // namespace PreProc
}  // namespace pipeline
}  // namespace v3
}  // namespace NSCam

#endif  // PIPELINE_HWNODE_PREPROCNODE_ADAPTER_EXTENDRAW_EXTENDRAW_H_
