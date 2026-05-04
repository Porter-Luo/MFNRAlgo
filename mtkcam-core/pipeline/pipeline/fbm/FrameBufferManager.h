/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly prohibited.
 */
/* MediaTek Inc. (C) 2010. All rights reserved.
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
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek Software")
 * have been modified by MediaTek Inc. All revisions are subject to any receiver's
 * applicable license agreements with MediaTek Inc.
 */

#ifndef PIPELINE_PIPELINE_FBM_FRAMEBUFFERMANAGER_H_
#define PIPELINE_PIPELINE_FBM_FRAMEBUFFERMANAGER_H_
//
#include <mtkcam-interfaces/pipeline/pipeline/IFrameBufferManager.h>
//
#include <list>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>
//
#include "mtkcam-interfaces/utils/debug/debug.h"
#include "mtkcam-interfaces/utils/std/Trace.h"
//
#include "BufferProducer.h"
#include "BufferProducerRuntime.h"


namespace NSCam::v3::pipeline {

/******************************************************************************
 *
 ******************************************************************************/
class FrameBufferManagerImpl
  : public IFrameBufferManager
  , public IPipelineFrameStreamBufferProvider
  , public IPipelineFrameHalResultProcessor
  , public IDebuggee {
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Definition.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  using ThisT = FrameBufferManagerImpl;

  ////    Configuration
  struct ConfigImageStream {
    std::shared_ptr<IImageStreamInfo>       pStreamInfo = nullptr;
    std::shared_ptr<IImageStreamInfo>       pAllocStreamInfo = nullptr;
    Attribute                               attribute;
    std::shared_ptr<BufferProducer>         pPool = nullptr;
    IImageStreamBufferProviderT             pProvider = nullptr;
  };

  struct ConfigMetaStream {
    std::shared_ptr<IMetaStreamInfo>        pStreamInfo = nullptr;
    Attribute                               attribute;
  };

 protected:  ////    Data
  struct InFlightBufferSet {
    uint32_t                                frameNo = 0;
    uint32_t                                requestNo = 0;
    int64_t                                 sensorTimestamp = 0;
    std::vector<std::shared_ptr<IImageStreamBuffer>>
                                            vpHalImageStreamBuffers;
    std::vector<std::shared_ptr<IMetaStreamBuffer>>
                                            vpHalMetaStreamBuffers;
    std::vector<std::shared_ptr<IMetaStreamBuffer>>
                                            vpAppMetaStreamBuffers;
    std::vector<std::shared_ptr<IMetaStreamBuffer>>
                                            vpHalPrivateMetaStreamBuffers;
    //
    std::shared_ptr<TrackFrameResultParams const>
                                            trackParams;
    size_t                                  trackCnt = 0;

    // user-declared ctor
    InFlightBufferSet(
        uint32_t frameNo,
        uint32_t requestNo,
        std::shared_ptr<TrackFrameResultParams const>const& trackParams)
      : frameNo(frameNo), requestNo(requestNo), trackParams(trackParams) {
      vpHalImageStreamBuffers.reserve(trackParams->halImageStreams.size());
      vpHalMetaStreamBuffers.reserve(trackParams->halMetaStreams.size());
      vpAppMetaStreamBuffers.reserve(trackParams->appMetaStreams.size());
      trackCnt = trackParams->halImageStreams.size() +
                 trackParams->halMetaStreams.size() +
                 trackParams->appMetaStreams.size();
    }
    // defalut ctor
    InFlightBufferSet() = default;
    // move ops (copy ops = delete)
    InFlightBufferSet(InFlightBufferSet&&) = default;
    InFlightBufferSet& operator=(InFlightBufferSet&&) = default;
  };

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Data Members.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:                           // Constant
  const std::string                   mName;
  std::weak_ptr<ThisT>                mWeakThis;
  const int32_t                       mLogLevel;
  const int32_t                       mTraceLevel;

  std::shared_ptr<IDebuggeeCookie>    mDebuggeeCookie{nullptr};

 protected:                           // Configuration
  mutable std::mutex                  mConfigLock;  // read-write lock
  mutable std::mutex                  mFlushSetLock;

  /**
   * A list of stream sets; the streams in a set share the same buffer pool.
   */
  std::shared_ptr<std::vector<std::set<StreamId_T>>>
                                      mConfigPoolSharedStreams;

  std::map<StreamId_T, std::shared_ptr<ConfigImageStream>>
                                      mConfigImageStreams;

  std::map<StreamId_T, std::shared_ptr<ConfigMetaStream>>
                                      mConfigMetaStreams;

  std::set<StreamId_T> mFlushBufferStreamSet;

  std::shared_ptr<IPrinter>           mConfigPrinter;
  std::list<std::string>              mConfigLogs;
  std::mutex                          mConfigLogsLock;

 protected:                           // Runtime
  std::map<StreamId_T, std::shared_ptr<BufferProducerRuntime>>
                                      mRuntimeImageStreams;
  std::mutex                          mAllocateLock;

 protected:                           // Data
  std::list<InFlightBufferSet>        mInFlightList;
  mutable std::timed_mutex            mInFlightLock;

  std::list<HistoryBufferSet>         mReadyList;
  mutable std::timed_mutex            mReadyLock;
  // if shared streams, use first streamId as key
  std::map<StreamId_T, int32_t>       mReadyStreamCounters;

  const int32_t                       mAcquireTimeoutMS;
  mutable std::timed_mutex            mInSelectLock;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Implementation
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  ////////  Instantiation

  explicit FrameBufferManagerImpl(char const* name);
        ~FrameBufferManagerImpl();
  auto  initialize(std::shared_ptr<ThisT> sp) -> bool;

 public:
  ////////  Attributes

  auto  getName() const -> char const* { return mName.c_str(); }

  auto  queryConfigImageStream(StreamId_T streamId) const
          -> std::shared_ptr<ConfigImageStream>;

 protected:
  ////////  Operation

  struct AddImageStreams {
    std::vector<std::shared_ptr<IImageStreamInfo>>
                                        vStreamInfo;
    Attribute                           attribute;
    IImageStreamBufferProviderT         pProvider = nullptr;
  };
  auto  addImageStreams(AddImageStreams const& arg) -> int;

  auto  configureImageStreams(
          std::vector<AddImageStream> const& streams,
          std::vector<std::set<StreamId_T>> const* streamsWithSharedPool)
          -> int;

 protected:
  ////////  Operation

  /**
   * addSharedImage does shallow-copy of an image stream buffer from source to
   * target. This function uses shareSB() provided by BufferProducer to
   * create a target buffer with the same buffer heap shared with the given
   * source buffer.
   */
  auto  addSharedImage(
          std::shared_ptr<IImageStreamBuffer>&& src,
          std::vector<std::shared_ptr<IImageStreamBuffer>>& target) -> void;
  /**
   * addSharedImages has the same functionality as
   * `addSharedImage(
   *    std::shared_ptr<IImageStreamBuffer>&& src,
   *    std::vector<std::shared_ptr<IImageStreamBuffer>>& target) -> void;`,
   * but provides the method to pass multiple source image buffers in a vector.
   */
  auto  addSharedImages(
          std::vector<std::shared_ptr<IImageStreamBuffer>> const& src,
          std::vector<std::shared_ptr<IImageStreamBuffer>>& target) -> void;

  /**
   * addCopiedMeta does deep-copy of a metadata stream buffer from source to
   * target.
   */
  auto  addCopiedMeta(
          std::shared_ptr<IMetaStreamBuffer>&& src,
          std::vector<std::shared_ptr<IMetaStreamBuffer>>& target) -> void;

  /**
   * addCopiedMetas has the same functionality as
   * `auto  addCopiedMeta(
   *    std::shared_ptr<IMetaStreamBuffer>&& src,
   *    std::vector<std::shared_ptr<IMetaStreamBuffer>>& target) -> void;`,
   * but provides the method to pass multiple source meta buffers in a vector.
   */
  auto  addCopiedMetas(
          std::vector<std::shared_ptr<IMetaStreamBuffer>> const& src,
          std::vector<std::shared_ptr<IMetaStreamBuffer>>& target) -> void;

 protected:
  ////////  Operation

  template <typename T>
  auto  releaseOneBufferSet(T& bufferSet) -> void;

  template <typename T>
  auto  releaseBufferSets(T& bufferSets) -> void;

  auto  tryReleaseHistoryBufferSets(
          StreamId_T streamId,
          int32_t const releaseCnt,
          bool bDumpLog) -> void;

  auto  increaseReadyCounters(HistoryBufferSet const& hbs, int32_t const step)
          -> void;

  auto  getPoolStreams(StreamId_T const streamId) -> std::set<StreamId_T>;

  auto  allocateHalImageStreamBufferRuntime(
          const std::shared_ptr<IImageStreamInfo>& pStreamInfo,
          std::shared_ptr<IImageStreamBuffer>& rpStreamBuffer) -> int;

 protected:
  ////////  Debugging

  auto  dumpConfigStreams(IPrinter& printer) -> void;
  auto  dumpBufferPools(IPrinter& printer) -> void;
  auto  dumpInFlightListLocked(IPrinter& printer) -> void;
  auto  dumpReadyListLocked(IPrinter& printer) -> void;
  auto  dumpFlushBufferStreamSet(IPrinter& printer) -> void;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IPipelineFrameStreamBufferProvider Interface.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  auto  requestStreamBuffer(
          requestStreamBuffer_cb cb,
          RequestStreamBuffer const& arg)
          -> int override;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IPipelineFrameHalResultProcessor Interface.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  auto  returnResult(ReturnResult const& arg) -> void override;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IFrameBufferManager Interface.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  ////////  Attributes

  auto  getPipelineFrameBufferProvider() const
          -> std::shared_ptr<IPipelineFrameStreamBufferProvider> override {
          return mWeakThis.lock();
        }

  auto  getPipelineFrameResultProcessor() const
          -> std::shared_ptr<IPipelineFrameHalResultProcessor> override {
          return mWeakThis.lock();
        }

 public:
  ////////  Configuration

  auto beginConfigure() -> void override;
  auto endConfigure() -> int override;

  auto addImageStream(AddImageStream const& arg) -> int override;
  auto addMetaStream(AddMetaStream const& arg) -> int override;
  auto configureStreams(ConfigureStreams const& arg) -> int override;

  auto triggerBufferPool(StreamId_T id) -> int32_t override;

  auto updateBufferPoolMaxBufCount(
                      StreamId_T id, int32_t& maxBuf) -> int32_t override;

  auto getBufferPoolMaxBufCount(
                      StreamId_T id, int32_t& maxBuf,
                      int32_t& allocatedCount) -> int32_t override;

 public:
  ////////  (Frame) Operation

  auto  trackFrameResult(TrackFrameResult const& arg) -> int override;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IHistoryBufferProvider Interface.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  ////////  (Frame) Operation

  auto  enableFrameResultRecyclable(
          uint32_t frameNo,
          bool forceToRecycle)
          -> void override;

 public:
  ////////  Select

  auto  beginSelect() -> std::list<HistoryBufferSet> override;

  auto  endSelect() -> void override;

  auto  returnUnselectedSet(ReturnUnselectedSet&& arg) -> void override;

  auto  cloneHBS(HistoryBufferSet const& sourceHbs)
          -> HistoryBufferSet override;

  auto  peekInflights() const
          -> std::map<uint32_t, std::map<uint32_t,
                      std::shared_ptr<TrackFrameResultParams const>>> override;

 public:
  ////////  Flush history buffers

  auto beginFlushHistoryBufferSets(StreamId_T const& id)
          -> int32_t override;

  auto endFlushHistoryBufferSets(StreamId_T const& id)
          -> int32_t override;

 public:
  ////////  Debugging

  auto  dumpState(IPrinter& printer) -> void override;
  auto  dumpBufferState(IPrinter& printer) -> void override;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IDebuggee Interfaces.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  auto  debuggeeName() const -> std::string override;
  auto  debug(
          IPrinter* printer,
          const std::vector<std::string>& options)
          -> void override;
};


/******************************************************************************
 *
 ******************************************************************************/
};      // namespace NSCam::v3::pipeline
#endif  // PIPELINE_PIPELINE_FBM_FRAMEBUFFERMANAGER_H_

