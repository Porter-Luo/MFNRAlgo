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

#ifndef FEATURE_CORE_FEATUREPIPE_STREAMING_WPEWARPSTREAM_H_
#define FEATURE_CORE_FEATUREPIPE_STREAMING_WPEWARPSTREAM_H_

#include <mtkcam-core/hw/imgstream/IImgStream.h>
#include <memory>
#include <queue>
#include <string>
#include <list>
#include <thread>
#include <utility>
#include <vector>
#include <map>

#include "WPEWarp.h"
#include "WarpBase.h"
#include "WarpStream.h"

#include "ImgStreamBase.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

class WPEObj {
 public:
  NSImgStream::WPEInfo mWPEInfo;
};

class WPEEnqueData {
 public:
  WPEEnqueData() {}
  explicit WPEEnqueData(const std::shared_ptr<WarpParam>& warpParam) :
                        mWarpParam(warpParam) {}

 public:
  std::shared_ptr<WarpParam> mWarpParam;
  std::shared_ptr<WPEObj> mWPEObj;
  std::vector<std::shared_ptr<IIBuffer>> mTuningBufList;
};

class WPEWarpStream : public virtual WarpStream,
                      public virtual ImgStreamBase<WPEEnqueData> {
 public:
  static WPEWarpStream* createInstance(
      const NSImgStream::ImgInitParam& initParam);

 public:
  explicit WPEWarpStream(const NSImgStream::ImgInitParam& initParam);
  virtual ~WPEWarpStream();
  MBOOL init(const MUINT32& sensorIdx,
             const MUINT32& timerIdx,
             const MSize& maxImageSize,
             const MSize& maxWarpSize,
             bool isPreview);
  MVOID uninit() override;
  MBOOL enque(const std::shared_ptr<WarpParam>& param);

 private:
  std::list<unsigned> getTokenList(const P2G::LazyFenceList& hwFencelist);
  MVOID prepareImgParams(std::shared_ptr<NSImgStream::ImgParams>& param,
                         WPEEnqueData& data);
  MVOID enqueNormalStream(const NSImgStream::ImgParams& param,
                          const WPEEnqueData& data);
  virtual MVOID onImgStreamBaseCB(
                    const std::shared_ptr<const NSImgStream::ImgParams>& param,
                    const WPEEnqueData& data);

 private:
  MVOID setBasic(NSImgStream::FrameParams& fparam,
                 const std::shared_ptr<WarpParam>& warpParam);
  MVOID setInBuffer(NSImgStream::FrameParams& fparam,
                    const std::shared_ptr<WarpParam>& warpParam);
  MVOID setStandaloneOutput(NSImgStream::FrameParams& fparam,
                            const std::shared_ptr<WarpParam>& warpParam);
  MBOOL pushIO(NSImgStream::FrameParams& frame,
               const PPUtil::PPIO& io,
               const IMG_PORT& portID);
  std::shared_ptr<IBufferPool> createTunPool(const char* name,
                                             const MSize& size);
  std::shared_ptr<IHalISPAdapter> getIspHal(
    const MDPWrapper::PPIO_OUTPUT_ARRAY& ppioList, bool print);
  MBOOL pushPQ(NSImgStream::FrameParams& frame,
    WPEEnqueData& data,
    const std::vector<std::pair<IMG_PORT, PPIO>>& ppioList,
    std::shared_ptr<IHalISPAdapter> ispHal,
    MBOOL isRecord, bool print);
  // MBOOL pushPQ(NSImgStream::FrameParams &frame, WPEEnqueData &data, const
  // std::shared_ptr<PQObj> &pqObj,
  //    const PPIO &wdmao, const PPIO &wroto);
  MVOID setWPEImgParams(NSImgStream::FrameParams& fparam,
                        NSImgStream::WPEInfo& wpeInfo,
                        const std::shared_ptr<WarpParam>& warpParam);

  MVOID setWPEMode(NSImgStream::WPEInfo& wpeInfo);
  MVOID setWPECrop(NSImgStream::WPEInfo& wpeInfo,
                   const std::shared_ptr<WarpParam>& warpParam);
  MVOID setWPEBuffer(NSImgStream::FrameParams& fparam,
                     NSImgStream::WPEInfo& wpeInfo,
                     const std::shared_ptr<WarpParam>& warpParam);
  MVOID setHwAsyncTag();

  static MSize toWPEOutSize(const std::shared_ptr<WarpParam>& param);
  static MRectF toWPEScaleCrop(const MSize& wpeOutSize,
                               const MRectF& srcCrop,
                               bool print);

 private:
  class ProcessThread {
   public:
    explicit ProcessThread(const MUINT32& timerIdx, MUINT32 maxFps,
      MUINT32 maxWidth, MUINT32 maxHeight);
    virtual ~ProcessThread();
    MVOID threadEnque(const std::shared_ptr<WarpParam>& param);
    MVOID signalStop();

   public:
    bool readyToRun();
    bool threadLoop();
    void threadEntry();
    void run(const char* name);
    void join();

   private:
    MBOOL waitParam(std::shared_ptr<WarpParam>& param);
    MVOID processParam(std::shared_ptr<WarpParam>& param);

   private:
    std::queue<std::shared_ptr<WarpParam>> mQueue;
    std::mutex mThreadMutex;
    std::condition_variable mThreadCondition;
    MBOOL mStop;
    MDPWrapper mMDP;
    std::thread mThread;
    std::string mThreadName;
    MUINT32 mTimerIdx = 0;
  };

  std::shared_ptr<ProcessThread> mProcessThread;
  std::shared_ptr<NSImgStream::IImgStream> mImgStream = NULL;
  std::shared_ptr<IBufferPool> mTuningPool = NULL;
  std::map<MUINT32, std::shared_ptr<IHalISPAdapter>> mIspHalMap;
  NSImgStream::ImgInitParam mInitParam;
  const int maxTuningBufferNum = 4;
  std::string mHwAsyncTag;
  MBOOL mIsPreview = true;
  IMetadata mInHalMeta;
  IMetadata mInAppMeta;
  IMetadata mP2HalMeta;
  IMetadata mP2AppMeta;
};

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_STREAMING_WPEWARPSTREAM_H_

