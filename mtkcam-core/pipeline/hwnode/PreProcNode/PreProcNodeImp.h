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

#ifndef PIPELINE_HWNODE_PREPROCNODE_PREPROCNODEIMP_H_
#define PIPELINE_HWNODE_PREPROCNODE_PREPROCNODEIMP_H_

#include <pthread.h>
#include <optional>
#include <cstddef>
#include <mutex>
#include <thread>
#include <utility>
#include <condition_variable>
#include <functional>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include <memory>
#include <queue>
#include <tuple>
#include <array>
#include <string>
#include <type_traits>

#include "mtkcam-core/pipeline/hwnode/BaseNode.h"
#include "mtkcam-interfaces/utils/sys/GyroMVProvider.h"
#include "mtkcam-interfaces/pipeline/hwnode/PreProcNode.h"
#include "mtkcam-interfaces/pipeline/stream/StreamId.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"
#include "mtkcam-interfaces/pipeline/stream/IStreamBuffer.h"
#include "mtkcam-core/include/mtkcam-core/pipeline/utils/PreProc/IPreProc.h"

namespace mcam {
class IImageBuffer;
class IImageBufferHeap;
}  // namespace mcam
namespace NSCam {
namespace Utils {
class SensorProvider;
}  // namespace Utils
namespace v3 {
class IMetaStreamInfo;
class IImageStreamInfo;
class IImageStreamBuffer;
class IMetaStreamBuffer;
namespace pipeline {
namespace PreProc {
class IPreProc;

class PreProcNodeImp : public BaseNode,
                       public PreProcNode,
                       public IPreProcNotify,
                       public std::enable_shared_from_this<PreProcNodeImp> {
 private:
  template <const char* Str, typename Func, typename... Args>
  class TaskThread {
   public:
    template <typename TFunc>
    explicit TaskThread(TFunc&& f) : mFunc(std::forward<TFunc>(f)) {
    }
    ~TaskThread() {
      stop();
    }
    void start() {
      {
        std::lock_guard lock(mMtx);
        if (!mExit) {
          return;
        }
        mExit = false;
      }
      mThread = std::thread(&TaskThread::handle, this);
    }
    void stop() {
      {
        std::lock_guard lock(mMtx);
        if (mExit) {
          return;
        }
        mExit = true;
      }
      mCV.notify_one();
      if (mThread.joinable()) {
        mThread.join();
      }
    }
    template<typename... TArgs>
    void submit(TArgs&&... args) {
      {
        std::lock_guard lock(mMtx);
        mQueue.emplace(std::forward<TArgs>(args)...);
      }
      mCV.notify_one();
    }
    void handle() {
      (void)pthread_setname_np(pthread_self(), Str);
      std::unique_lock lock(mMtx);
      while (true) {
        mCV.wait(lock, [this]() {
          return !mQueue.empty() || mExit;
        });
        if (!mQueue.empty()) {
          auto& first = mQueue.front();
          lock.unlock();
          std::apply(mFunc, std::move(first));
          lock.lock();
          mQueue.pop();
        } else {
          return;
        }
      }
    }

   private:
    Func mFunc;
    std::queue<std::tuple<std::decay_t<Args>...>> mQueue;
    mutable std::mutex mMtx;
    std::condition_variable mCV;
    bool mExit = true;
    std::thread mThread;
  };

  struct ImageBufferData {
    const IImageStreamInfo* pStreamInfo = nullptr;
    std::shared_ptr<IImageStreamBuffer> pStreamBuffer;
    std::shared_ptr<IImageBufferHeap> pBufferHeap;
    std::shared_ptr<mcam::IImageBuffer> pBuffer;
    bool isWriteUsage = false;
    bool lock = false;
  };

  struct MetaBufferData {
    const IMetaStreamInfo* pStreamInfo = nullptr;
    std::shared_ptr<IMetaStreamBuffer> pStreamBuffer;
    IMetadata* pMeta = nullptr;
    bool isWriteUsage = false;
  };

  struct Data {
    explicit Data(std::shared_ptr<IPipelineFrame>&& pFrame)
    : pFrame(std::move(pFrame)) {}
    const std::shared_ptr<IPipelineFrame> pFrame;
    std::array<ImageBufferData, IMAGE_STREAM_NUM> imageDataArr;
    std::array<MetaBufferData, META_STREAM_NUM> metaDataArr;
    std::vector<ImageBufferData> bypassImageDataVec;
    std::vector<MetaBufferData> bypassMetaDataVec;
    std::unordered_map<StreamId_T, MRect> cropMap;
    std::unordered_map<StreamId_T, std::pair<MRect, MSize>> cropSizeMap;
    MINT32 sensorId = -1;
    bool isOk = false;
    std::atomic_flag isReadyErase = ATOMIC_FLAG_INIT;
    std::condition_variable mCV_early;
    std::optional<IMetadata> mOptEarlyHalMeta;
    mutable std::mutex mDataMtx;
  };

  struct SensorDataHelper{
    bool mbEnableOis = false;
    NSCam::Utils::eSensorType mOisType =
        NSCam::Utils::SENSOR_TYPE_SOIS_WIDE_DATA;
    std::unordered_map<StreamId_T,
        std::shared_ptr<NSCam::Utils::GyroMVProvider>> mGyroMVProviderMap;
    std::shared_ptr<NSCam::Utils::SensorProvider> mSensorDataProvider;
  };

  int32_t config(const ConfigParams& rParams) override;
  int32_t init(const InitParams& init) override;
  int32_t uninit() override;
  int32_t flush() override;
  int32_t flush(const std::shared_ptr<IPipelineFrame>& pFrame) override;
  int32_t queue(std::shared_ptr<IPipelineFrame> pFrame) override;
  int32_t setNodeCallBack(
      std::shared_ptr<INodeCallbackToPipeline> pCallback) override;

 private:
  int32_t startThread();
  int32_t stopThread();
  int32_t waitDrain();
  void setupData(Data&);
  int32_t acquireImg(
      const IPipelineFrame& frame,
      const IPipelineFrame::StreamInfoSet& streamInfoSet,
      const IImageStreamInfo* pStreamInfo,
      bool isWriteUsage, bool bypass, ImageBufferData& image);
  int32_t acquireMeta(
      const IPipelineFrame& frame,
      const IPipelineFrame::StreamInfoSet& streamInfoSet,
      const IMetaStreamInfo* pStreamInfo,
      bool isWriteUsage, bool bypass, MetaBufferData& meta);
  int32_t releaseImg(const IPipelineFrame& frame,
      const ImageBufferData& image, STREAM_BUFFER_STATUS::E status);
  int32_t releaseMeta(const IPipelineFrame& frame,
      const MetaBufferData& meta, STREAM_BUFFER_STATUS::E status);
  void convertCropMap(std::pair<const uint32_t, Data>& dataPair,
                      IMetadata* pMeta);
  void releaseTask(std::pair<const uint32_t, Data>& dataPair,
                   STREAM_BUFFER_STATUS::E status);
  int32_t enqueueTask(std::pair<const uint32_t, Data>& dataPair);
  IPreProc* choosePreProc(const IMetadata& meta);
  int32_t deliverTask(std::pair<const uint32_t, Data>& dataPair,
                      bool enqueSuccess);
  static std::string createEnqLogStr(const Data& data,
    const std::unordered_map<StreamId_T, MRect>& cropMap);
  static std::string createDeqLogStr(const Data& data,
      const std::unordered_map<StreamId_T, std::pair<MRect, MSize>>&
      cropSizeMap);
  bool isActive() const {
    std::lock_guard lock(mActiveMtx);
    return mActive;
  }
  void setActive(bool active) {
    std::lock_guard lock(mActiveMtx);
    mActive = active;
  }
  void handleFlush();
  void initGyroMV(MINT32 openId, SensorDataHelper& sensorDataHelper);
  bool initGyroMV(MINT32 openId, int sensorMode, const MSize& sensorSize,
      SensorDataHelper& sensorDataHelper);
  bool initGyroMV(MINT32 openId, int sensorMode, const MSize& sensorSize,
      uint16_t dma, const MSize& dmaSize, StreamId_T streamId,
      SensorDataHelper& sensorDataHelper);
  void unInitGyroMV();
  void enableSensor(MINT32 openId, SensorDataHelper& sensorDataHelper);
  void disableSensor();
  // Ois Sensor
  void setOisSensorType(MINT32& openId, SensorDataHelper& sensorDataHelper);
  //
  static bool isGyroMVDma(uint16_t dma);

 private:
  std::weak_ptr<INodeCallbackToPipeline> mCallback;
  struct MetaIndex {
    SensorId sensorId;
    META_STREAM index;
  };
  struct ImageIndex {
    SensorId sensorId;
    IMAGE_STREAM index;
  };
  // config
  NSCam::IMetadata mCfgAppMeta{};
  NSCam::IMetadata mCfgHalMeta{};
  // meta config
  std::unordered_map<SensorId, std::array<std::shared_ptr<IMetaStreamInfo>,
    META_STREAM_NUM>> mMetaStreamInfoMap;
  std::unordered_map<StreamId_T, MetaIndex> mMetaIndexMap;
  // image config
  std::unordered_map<SensorId, std::array<std::shared_ptr<IImageStreamInfo>,
    IMAGE_STREAM_NUM>> mImageStreamInfoMap;
  std::unordered_map<StreamId_T, ImageIndex> mImageIndexMap;

  std::vector<int32_t> mSensorIdList;
  bool mNeedHistoryStt = false;  // for yuv sensor preisp mode
  //
  std::unique_ptr<IPreProc> mpExtendRaw;
  std::unique_ptr<IPreProc> mpP1Offline;
  //
  mutable std::mutex mReqMtx;
  std::condition_variable mReqCV;
  std::unordered_map<uint32_t, Data> mReqMap;
  //
  mutable std::mutex mPublicMtx;
  //
  mutable std::mutex mActiveMtx;
  bool mActive = false;
  bool mIsRawIn = false;
  bool mEnableGyroMV  = false;
  bool mbNeedMultiGyroMV = false;
  bool mEarlyDispatch = false;

  std::unordered_map<MINT32, SensorDataHelper> mSensorDataHelperMap;
  // <sensorId, sensorMode>
  std::unordered_map<int32_t, int32_t> mSensorModeMap;
  bool mForceExtendRaw = false;

  static constexpr char deliverThreadName[] = "PreProc_Deliver";
  static constexpr char enqueueThreadName[] = "PreProc_Enqueue";

  TaskThread<deliverThreadName, decltype(&PreProcNodeImp::deliverTask),
    PreProcNodeImp*,
      std::reference_wrapper<std::pair<const uint32_t, Data>>, bool>
      mDeliverThread = decltype(mDeliverThread)(
          &PreProcNodeImp::deliverTask);

  TaskThread<enqueueThreadName, decltype(&PreProcNodeImp::enqueueTask),
    PreProcNodeImp*, std::reference_wrapper<std::pair<const uint32_t, Data>>>
      mEnqueueThread = decltype(mEnqueueThread)(
          &PreProcNodeImp::enqueueTask);
 public:
  void dropTask(std::uint32_t frameNo) override;
  void dequeTask(std::uint32_t frameNo, IPreProc::Result& result) override;
};

}  // namespace PreProc
}  // namespace pipeline
}  // namespace v3
}  // namespace NSCam


#endif  // PIPELINE_HWNODE_PREPROCNODE_PREPROCNODEIMP_H_
