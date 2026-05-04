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

#ifndef INCLUDE_MTKCAM_CORE_PIPELINE_UTILS_STREAMINFO_IMAGESTREAMINFO_H_
#define INCLUDE_MTKCAM_CORE_PIPELINE_UTILS_STREAMINFO_IMAGESTREAMINFO_H_
//
#include <mtkcam-interfaces/pipeline/stream/IStreamInfo.h>
#include <mtkcam-interfaces/pipeline/stream/IStreamInfoBuilder.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
//
#include <memory>
#include <string>
#include <tuple>
#include <utility>


/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace v3 {
namespace Utils {

class ImageStreamInfoBuilder;

/**
 * image stream info.
 */
class ImageStreamInfo : public IImageStreamInfo {
  friend ImageStreamInfoBuilder;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Implementations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:  ////
  /**
   * Data definitions.
   *
   * These data are allowed to be shared between the stream infos with the same
   * stream id if not change.
   */
  struct SharedData0 {
    std::string mStreamName{"unknown"};
    StreamId_T mStreamId{-1L};
    uint32_t mStreamType{0};
    int mPhysicalCameraId{-1};
  };

  struct SharedData1 {
    uint32_t mUsageForAllocator{0}; /**< usage for buffer allocator. */
    uint32_t mUsageForConsumer{0};
    int mAllocImgFormat{0};
    StreamId_T mBundleId{-1L};
    BufPlanes_t mvAllocBufPlanes;
    SecureInfo mSecureInfo{SecureInfo()};
  };

  using DataTupleT =
      std::tuple<std::shared_ptr<SharedData0>, std::shared_ptr<SharedData1> >;
  DataTupleT mDataTuple;

  /**
   * Data definitions.
   *
   * These data have a standalone copy of it for each stream info.
   */
  struct NonSharedData {
    PrivateData_t mPrivData;
    uint32_t mPrivDataId{0};

    size_t mMaxBufNum{0};
    size_t mMinInitBufNum{0};

    uint32_t mTransform{0};
    uint32_t mDataSpace{0};

    int64_t mDynamicRangeProfile{
        MTK_REQUEST_AVAILABLE_DYNAMIC_RANGE_PROFILES_MAP_STANDARD};

    int64_t mStreamUseCase{
        MTK_SCALER_AVAILABLE_STREAM_USE_CASES_DEFAULT};

    bool mAllocOnDemand{false};

    // Request Stage Info
    ImageBufferInfo mImageBufferInfo;
  };
  NonSharedData mData;

 private:
  static auto cloneData(IImageStreamInfo const* pInfo, SharedData0& data)
      -> void {
    if (pInfo != nullptr) {
      data.mStreamName = pInfo->getStreamName();
      data.mStreamId = pInfo->getStreamId();
      data.mStreamType = pInfo->getStreamType();
      data.mPhysicalCameraId = pInfo->getPhysicalCameraId();
    }
  }

  static auto cloneData(IImageStreamInfo const* pInfo, SharedData1& data)
      -> void {
    if (pInfo != nullptr) {
      data.mUsageForAllocator = pInfo->getUsageForAllocator();
      data.mUsageForConsumer = pInfo->getUsageForConsumer();
      data.mAllocImgFormat = pInfo->getAllocImgFormat();
      data.mvAllocBufPlanes = pInfo->getAllocBufPlanes();
      data.mSecureInfo = pInfo->getSecureInfo();
      data.mBundleId = pInfo->getBundleId();
    }
  }

  static auto cloneNonSharedData(IImageStreamInfo const* pInfo,
                                 NonSharedData& data) -> void {
    if (pInfo != nullptr) {
      data.mMaxBufNum = pInfo->getMaxBufNum();
      data.mMinInitBufNum = pInfo->getMinInitBufNum();
      data.mTransform = pInfo->getTransform();
      data.mDataSpace = pInfo->getDataSpace();
      data.mImageBufferInfo = pInfo->getImageBufferInfo();
      data.mAllocOnDemand = pInfo->getAllocOnDemand();
      data.mDynamicRangeProfile = pInfo->getDynamicRangeProfile();
      data.mStreamUseCase = pInfo->getStreamUseCase();
      {
        auto const& priv = pInfo->queryPrivateData();
        data.mPrivData = priv.privData;
        data.mPrivDataId = priv.privDataId;
      }
    }
  }

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  ImageStreamInfo Interface.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  ////    Operations.
  static auto castFrom(IStreamInfo const* pInfo) -> ImageStreamInfo const*;

 public:
  ImageStreamInfo() = default;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  IStreamInfo Interface.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  ////    Attributes.
  static const uint64_t kClassId =
      // mtkcam-core/pipeline/utils/streaminfo/ImageStreamInfo
      MAKE8CC<'C', 'P', 'U', 'S', 'I', 'S', 'I'>::value;
  virtual auto getClassId() const -> uint64_t { return kClassId; }
  virtual auto getNativeHandle() const -> void const* { return this; }

 public:  ////                    Attributes.
  virtual auto getStreamName() const -> char const*;

  virtual auto getStreamId() const -> StreamId_T;

  auto getBundleId() const -> StreamId_T override;

  virtual auto getStreamType() const -> uint32_t;

  virtual auto getMaxBufNum() const -> size_t;

  virtual auto setMaxBufNum(size_t count) -> void;

  virtual auto getMinInitBufNum() const -> size_t;

  virtual auto getAllocOnDemand() const -> bool;

  virtual auto setAllocOnDemand(bool isAlloc) -> void;

  virtual auto queryPrivateData() const -> QueryPrivateData;

  auto toString() const -> std::string override;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  IImageStreamInfo Interface.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  ////    Attributes.
  virtual auto getUsageForConsumer() const -> uint64_t;

  virtual auto getUsageForAllocator() const -> uint64_t;

  virtual auto getImgFormat() const -> int;

  virtual auto getOriImgFormat() const -> int;

  virtual auto getImgSize() const -> MSize;

  virtual auto getBufCount() const -> size_t;

  virtual auto getBufPlanes() const -> BufPlanes_t const&;

  virtual auto getTransform() const -> uint32_t;

  virtual auto setTransform(uint32_t transform) -> int;

  virtual auto getDataSpace() const -> uint32_t;

  /* not support*/
  virtual auto setDataSpace(uint32_t datasapce __unused) -> void {}

  virtual auto getDynamicRangeProfile() const -> int64_t;

  virtual auto getStreamUseCase() const -> int64_t;

  auto isSecure() const -> bool override;

  auto getSecureInfo() const -> SecureInfo const& override;

  auto getPhysicalCameraId() const -> int override;

  virtual auto getAllocBufPlanes() const -> BufPlanes_t const&;

  virtual auto getAllocImgFormat() const -> int;

  virtual auto getImageBufferInfo() const -> ImageBufferInfo const&;
};

/**
 * image stream info builder.
 */
class ImageStreamInfoBuilder
    : public virtual NSCam::v3::IImageStreamInfoBuilder {
 public:  ////    Definitions.
  using PrivateData_t = IStreamInfo::PrivateData_t;
  using DataTupleT = ImageStreamInfo::DataTupleT;

 protected:  ////    Definitions.
  static constexpr size_t DataTupleNum = std::tuple_size<DataTupleT>::value;
  using NonSharedData = ImageStreamInfo::NonSharedData;

 protected:  ////    Data Members.
  ImageStreamInfo::NonSharedData mData;
  DataTupleT mDataTuple;
  bool mUseSharedData[DataTupleNum] = {0};

 private:  ////    Operations.
  template <size_t I>
  auto acquireClonedData() -> typename std::tuple_element_t<I, DataTupleT>;

 public:  ////    Operations.
  explicit ImageStreamInfoBuilder(IImageStreamInfo const* pInfo = nullptr);
  auto build() const -> std::shared_ptr<IImageStreamInfo>;

 public:
  /**********************************************************************
   * Allocation Stage
   */

  auto setStreamName(std::string&& name) -> void override {
    acquireClonedData<0>()->mStreamName = std::move(name);
  }

  auto setStreamId(StreamId_T streamId) -> void override {
    acquireClonedData<0>()->mStreamId = streamId;
  }

  auto setStreamType(uint32_t streamType) -> void override {
    acquireClonedData<0>()->mStreamType = streamType;
  }

  auto setMaxBufNum(size_t maxBufNum) -> void override {
    mData.mMaxBufNum = maxBufNum;
  }

  auto setMinInitBufNum(size_t minInitBufNum) -> void override {
    mData.mMinInitBufNum = minInitBufNum;
  }

  auto setUsageForAllocator(uint32_t usage) -> void override {
    acquireClonedData<1>()->mUsageForAllocator = usage;
  }

  auto setUsageForConsumer(uint32_t usage) -> void override {
    acquireClonedData<1>()->mUsageForConsumer = usage;
  }

  auto setAllocImgFormat(int format) -> void override {
    acquireClonedData<1>()->mAllocImgFormat = format;
  }

  auto setAllocBufPlanes(IImageStreamInfo::BufPlanes_t const& bufPlanes)
      -> void override {
    acquireClonedData<1>()->mvAllocBufPlanes = bufPlanes;
  }

  auto setAllocBufPlanes(IImageStreamInfo::BufPlanes_t&& bufPlanes)
      -> void override {
    acquireClonedData<1>()->mvAllocBufPlanes = bufPlanes;
  }

  auto setSecureInfo(SecureInfo const& secureInfo) -> void override {
    acquireClonedData<1>()->mSecureInfo = secureInfo;
  }

  auto setBundleId(StreamId_T const id) -> void override {
    acquireClonedData<1>()->mBundleId = id;
  }

  /**********************************************************************
   * (Default) Request Stage
   */

  auto setImgFormat(int format) -> void override {
    mData.mImageBufferInfo.imgFormat = format;
  }
  auto getImgFormat() const -> int { return mData.mImageBufferInfo.imgFormat; }

  auto setImgSize(MSize const& imgSize) -> void override {
    mData.mImageBufferInfo.imgWidth = imgSize.w;
    mData.mImageBufferInfo.imgHeight = imgSize.h;
  }
  auto getImgSize() const -> MSize {
    return MSize(mData.mImageBufferInfo.imgWidth,
                 mData.mImageBufferInfo.imgHeight);
  }

  virtual auto setBufPlanes(IImageStreamInfo::BufPlanes_t const& bufPlanes)
      -> void {
    mData.mImageBufferInfo.bufPlanes = bufPlanes;
  }

  auto setBufPlanes(IImageStreamInfo::BufPlanes_t&& bufPlanes)
      -> void override {
    mData.mImageBufferInfo.bufPlanes = bufPlanes;
  }

  auto setBufCount(size_t const count) -> void override {
    mData.mImageBufferInfo.count = count;
  }

  auto setBufStartOffset(size_t const startOffset) -> void override {
    mData.mImageBufferInfo.startOffset = startOffset;
  }

  auto setBufStep(size_t const bufStep) -> void override {
    mData.mImageBufferInfo.bufStep = bufStep;
  }

  auto setImageBufferInfo(ImageBufferInfo&& info) -> void override {
    mData.mImageBufferInfo = std::move(info);
  }

  virtual auto setImageBufferInfo(ImageBufferInfo const& info) -> void {
    mData.mImageBufferInfo = info;
  }

  auto setDataSpace(uint32_t dataSpace) -> void override {
    mData.mDataSpace = dataSpace;
  }

  auto setTransform(uint32_t transform) -> void override {
    mData.mTransform = transform;
  }

  auto setDynamicRangeProfile(int64_t profile) -> void override {
    mData.mDynamicRangeProfile = profile;
  }

  auto setStreamUseCase(int64_t useCase) -> void override {
    mData.mStreamUseCase = useCase;
  }

  auto setAllocOnDemand(bool isAlloc) -> void override {
    mData.mAllocOnDemand = isAlloc;
  }

  /**********************************************************************
   * Private
   */

  auto setPrivateData(SetPrivateData const& arg) -> void override {
    mData.mPrivData = arg.privData;
    mData.mPrivDataId = arg.privDataId;
  }
};

/******************************************************************************
 *
 ******************************************************************************/
};      // namespace Utils
};      // namespace v3
};      // namespace NSCam
#endif  // INCLUDE_MTKCAM_CORE_PIPELINE_UTILS_STREAMINFO_IMAGESTREAMINFO_H_
