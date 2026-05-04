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

#define LOG_TAG "mtkcam-streaminfo"
//
#include "mtkcam-core/pipeline/utils/streaminfo/ImageStreamInfo.h"
//
#include <inttypes.h>
#include <stdint.h>
//
#include <iomanip>
#include <ios>
#include <memory>
#include <sstream>
#include <string>
#include <type_traits>
//
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/utils/std/Format.h"
#include "mtkcam-halif/device/1.x/graphics-base.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPELINE_UTILITY);


/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...) do { if (cond) { MY_LOGV(__VA_ARGS__); } }while(0)
#define MY_LOGD_IF(cond, ...) do { if (cond) { MY_LOGD(__VA_ARGS__); } }while(0)
#define MY_LOGI_IF(cond, ...) do { if (cond) { MY_LOGI(__VA_ARGS__); } }while(0)
#define MY_LOGW_IF(cond, ...) do { if (cond) { MY_LOGW(__VA_ARGS__); } }while(0)
#define MY_LOGE_IF(cond, ...) do { if (cond) { MY_LOGE(__VA_ARGS__); } }while(0)
#define MY_LOGF_IF(cond, ...) do { if (cond) { MY_LOGF(__VA_ARGS__); } }while(0)


namespace NSCam {
namespace v3 {
namespace Utils {


/******************************************************************************
 *
 ******************************************************************************/
namespace {
template <std::size_t I>
using const_data_t = typename
      std::tuple_element_t<I, ImageStreamInfo::DataTupleT>::element_type;
};  // namespace


/******************************************************************************
 *
 ******************************************************************************/
namespace {
template <class T>
constexpr size_t type2index() {
  using DataTupleT = ImageStreamInfoBuilder::DataTupleT;
  if        constexpr (std::is_same_v<T, std::tuple_element_t<0, DataTupleT>>) {
    return 0;
  } else if constexpr (std::is_same_v<T, std::tuple_element_t<1, DataTupleT>>) {
    return 1;
  } else {
    static_assert(std::is_same_v<T, T*>, "Bad type");
  }
}
};  // namespace


/******************************************************************************
 *
 ******************************************************************************/
template <size_t I>
auto
ImageStreamInfoBuilder::
acquireClonedData() -> typename std::tuple_element_t<I, DataTupleT> {
  auto& rptr = std::get<I>(mDataTuple);
  if ( mUseSharedData[I] ) {
    mUseSharedData[I] = false;  // replace shared with clone
    auto temp = std::make_shared<const_data_t<I>>();
    *temp = *rptr;
    rptr = temp;
  }
  return rptr;
}


/******************************************************************************
 *
 ******************************************************************************/
std::unique_ptr<IImageStreamInfoBuilder>
makeImageStreamInfoBuilder(IImageStreamInfo const* pInfo) {
  return std::make_unique<ImageStreamInfoBuilder>(pInfo);
}


/******************************************************************************
 *
 ******************************************************************************/
ImageStreamInfoBuilder::
ImageStreamInfoBuilder(IImageStreamInfo const* pInfo) {
  auto initializeData = [&, this](auto& dummy){
      using T = typename std::remove_reference<decltype(dummy)>::type;
      constexpr size_t I = type2index<T>();

      if ( pInfo != nullptr ) {
        if (auto pSharedStreamInfo = ImageStreamInfo::castFrom(pInfo)) {
          // share with pInfo
          mUseSharedData[I] = true;
          std::get<I>(mDataTuple) = std::get<I>(pSharedStreamInfo->mDataTuple);
        } else {
          // clone from pInfo
          mUseSharedData[I] = false;
          auto temp = std::get<I>(mDataTuple) =
                      std::make_shared<typename T::element_type>();
          MY_LOGF_IF(temp == nullptr, "Fail on make_shared");
          ImageStreamInfo::cloneData(pInfo, *temp);
        }
      } else {
          // clone with default values
          mUseSharedData[I] = false;
          auto temp = std::get<I>(mDataTuple) =
                      std::make_shared<typename T::element_type>();
          MY_LOGF_IF(temp == nullptr, "Fail on make_shared");
      }
  };

  initializeData(std::get<0>(mDataTuple));
  initializeData(std::get<1>(mDataTuple));
  if ( pInfo != nullptr ) {
    ImageStreamInfo::cloneNonSharedData(pInfo, mData);
  }
}


/******************************************************************************
 *
 ******************************************************************************/
auto
ImageStreamInfoBuilder::
build() const -> std::shared_ptr<IImageStreamInfo> {
  auto pStreamInfo = std::make_shared<ImageStreamInfo>();
  if (pStreamInfo == nullptr) {
    MY_LOGE("Fail on build a new ImageStreamInfo(%s)",
      std::get<0>(mDataTuple)->mStreamName.c_str());
    return nullptr;
  }

  pStreamInfo->mDataTuple = mDataTuple;
  pStreamInfo->mData = mData;
  return pStreamInfo;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
ImageStreamInfo::
castFrom(IStreamInfo const* pInfo) -> ImageStreamInfo const* {
  if (!pInfo) {
    return nullptr;
  }

  if (pInfo->getClassId() != kClassId) {
    MY_LOGW("castFrom(%s) - mismatch classId(%#" PRIx64 " != %#" PRIx64 ")",
      pInfo->getStreamName(), pInfo->getClassId(), kClassId);
    return nullptr;
  }

  return reinterpret_cast<ImageStreamInfo const*>(pInfo->getNativeHandle());
}


/******************************************************************************
 *
 ******************************************************************************/
char const*
ImageStreamInfo::
getStreamName() const {
  return std::get<0>(mDataTuple)->mStreamName.c_str();
}


/******************************************************************************
 *
 ******************************************************************************/
IStreamInfo::StreamId_T
ImageStreamInfo::
getStreamId() const {
  return std::get<0>(mDataTuple)->mStreamId;
}


/******************************************************************************
 *
 ******************************************************************************/
uint32_t
ImageStreamInfo::
getStreamType() const {
  return std::get<0>(mDataTuple)->mStreamType;
}


/******************************************************************************
 *
 ******************************************************************************/
size_t
ImageStreamInfo::
getMaxBufNum() const {
  return mData.mMaxBufNum;
}


/******************************************************************************
 *
 ******************************************************************************/
void
ImageStreamInfo::
setMaxBufNum(size_t count) {
  mData.mMaxBufNum = count;
}

/******************************************************************************
 *
 ******************************************************************************/
bool
ImageStreamInfo::
getAllocOnDemand() const {
  return mData.mAllocOnDemand;
}

/******************************************************************************
 *
 ******************************************************************************/
void
ImageStreamInfo::
setAllocOnDemand(bool isAlloc) {
  mData.mAllocOnDemand = isAlloc;
}

/******************************************************************************
 *
 ******************************************************************************/
size_t
ImageStreamInfo::
getMinInitBufNum() const {
  return  mData.mMinInitBufNum;
}


/******************************************************************************
 *
 ******************************************************************************/
uint64_t
ImageStreamInfo::
getUsageForConsumer() const {
  return std::get<1>(mDataTuple)->mUsageForConsumer;
}


/******************************************************************************
 *
 ******************************************************************************/
uint64_t
ImageStreamInfo::
getUsageForAllocator() const {
  return std::get<1>(mDataTuple)->mUsageForAllocator;
}


/******************************************************************************
 *
 ******************************************************************************/
int
ImageStreamInfo::
getImgFormat() const {
  return mData.mImageBufferInfo.imgFormat;
}

/******************************************************************************
 *
 ******************************************************************************/
int
ImageStreamInfo::
getOriImgFormat() const {
  MY_LOGW("ImageStreamInfo::getOriImgFormat() not implement!");
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
MSize
ImageStreamInfo::
getImgSize() const {
  return MSize(
          mData.mImageBufferInfo.imgWidth,
          mData.mImageBufferInfo.imgHeight);
}


/******************************************************************************
 *
 ******************************************************************************/
size_t
ImageStreamInfo::
getBufCount() const {
  return mData.mImageBufferInfo.count;
}


/******************************************************************************
 *
 ******************************************************************************/
IImageStreamInfo::BufPlanes_t const&
ImageStreamInfo::
getBufPlanes() const {
  return mData.mImageBufferInfo.bufPlanes;
}


/******************************************************************************
 *
 ******************************************************************************/
uint32_t
ImageStreamInfo::
getTransform() const {
  return mData.mTransform;
}

/******************************************************************************
 *
 ******************************************************************************/
int
ImageStreamInfo::
setTransform(uint32_t transform) {
  mData.mTransform = transform;
  return 0;
}


/******************************************************************************
 *
 ******************************************************************************/
uint32_t
ImageStreamInfo::
getDataSpace() const {
  return mData.mDataSpace;
}

/******************************************************************************
 *
 ******************************************************************************/
int64_t
ImageStreamInfo::
getDynamicRangeProfile() const {
  return mData.mDynamicRangeProfile;
}

/******************************************************************************
 *
 ******************************************************************************/
int64_t
ImageStreamInfo::
getStreamUseCase() const {
  return mData.mStreamUseCase;
}

/******************************************************************************
 *
 ******************************************************************************/
bool
ImageStreamInfo::
isSecure() const {
  return std::get<1>(mDataTuple)->mSecureInfo.type != SecType::mem_normal;
}


/******************************************************************************
 *
 ******************************************************************************/
SecureInfo const&
ImageStreamInfo::
getSecureInfo() const {
  return std::get<1>(mDataTuple)->mSecureInfo;
}

/******************************************************************************
 *
 ******************************************************************************/
IStreamInfo::StreamId_T
ImageStreamInfo::
getBundleId() const {
  return std::get<1>(mDataTuple)->mBundleId;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
ImageStreamInfo::
toString() const -> std::string {
  auto toString_BufPlanes = [](const BufPlanes_t& o) {
    std::string os;
    os += "[";
    for (size_t i = 0; i < o.count; i++) {
      auto const& plane = o.planes[i];
      os += ' ';
      os += std::to_string(plane.rowStrideInBytes);
      os += '/';
      os += std::to_string(plane.sizeInBytes);
    }
    os += " ]";
    return os;
  };


  std::ostringstream oss;

  oss << std::setfill(' ') << std::setw(10) << std::right
      << std::hex << std::showbase << getStreamId() << std::dec;

  // default/request settings
  oss << std::setfill(' ')
      << ' ' << std::setw(4) << std::right << getImgSize().w
      << 'x' << std::setw(4) << std::left << getImgSize().h;

  oss << " ImgFormat:" << std::hex << std::showbase << getImgFormat()
      << std::dec
      << '('
      << NSCam::Utils::Format::queryImageFormatName(getImgFormat()).c_str()
      << ')';

  oss << " BufPlanes(strides/sizeInBytes):"
      << toString_BufPlanes(getBufPlanes());

  oss << " startOffset:" << getImageBufferInfo().startOffset
      << " bufStep:" << getImageBufferInfo().bufStep
      << " t:" << getTransform();

  // alloc settings
  auto streamName =
    (getStreamName() != nullptr)? getStreamName() : "null";
  oss << " maxBuffers:" << getMaxBufNum()
      << " minInitBufNum:" << getMinInitBufNum()
      << ' ' << streamName;

  oss << " AllocImgFormat:" << std::hex << std::showbase << getAllocImgFormat()
      << std::dec
      << '('
      << NSCam::Utils::Format::queryImageFormatName(getAllocImgFormat()).c_str()
      << ')';

  oss << " d/s:" << std::hex << std::showbase << getDataSpace()
      << std::dec
      << '('
      << mcam::queryDataspaceName(getDataSpace()).c_str()
      << ')';

  oss << " AllocBufPlanes(strides/sizeInBytes):"
      << toString_BufPlanes(getAllocBufPlanes());

  oss << " Bundle streamID:"
      << std::setfill(' ') << std::setw(10) << std::right
      << std::hex << std::showbase << getBundleId() << std::dec;

  oss << " Private{exist?"
      << NSCam::plugin::streaminfo::has_data(mData.mPrivData)
      << " id:" << mData.mPrivDataId
      << "}";

  oss << " StreamUseCase:" << getStreamUseCase();

  return oss.str();
}


/******************************************************************************
 *
 ******************************************************************************/
int
ImageStreamInfo::
getPhysicalCameraId() const {
  // Hal Image: N/A
  return std::get<0>(mDataTuple)->mPhysicalCameraId;
}


/******************************************************************************
 *
 ******************************************************************************/
int
ImageStreamInfo::
getAllocImgFormat() const {
  return std::get<1>(mDataTuple)->mAllocImgFormat;
}


/******************************************************************************
 *
 ******************************************************************************/
IImageStreamInfo::BufPlanes_t const&
ImageStreamInfo::
getAllocBufPlanes() const {
  return std::get<1>(mDataTuple)->mvAllocBufPlanes;
}


/******************************************************************************
 *
 ******************************************************************************/
ImageBufferInfo const&
ImageStreamInfo::
getImageBufferInfo() const {
  return mData.mImageBufferInfo;
}


/******************************************************************************
 *
 ******************************************************************************/
auto
ImageStreamInfo::
queryPrivateData() const -> QueryPrivateData {
  return {
          .privData   = mData.mPrivData,
          .privDataId = mData.mPrivDataId,
      };
}


};  // namespace Utils
};  // namespace v3
};  // namespace NSCam

