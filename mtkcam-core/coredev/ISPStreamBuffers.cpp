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
 * MediaTek Inc. (C) 2020. All rights reserved.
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
#define LOG_TAG "MtkCam/ISPStreamBuffers"
//
#include "coredev/ISPStreamBuffers.h"
//
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
//
#include <mtkcam-interfaces/pipeline/utils/stream/Factory.h>
//
#include <memory>
#include <string>

namespace NSCam {
namespace v3 {
/******************************************************************************
 *
 ******************************************************************************/
CAM_ULOG_DECLARE_MODULE_ID(MOD_ISP_HAL_SERVER);
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)

//
#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)

/******************************************************************************
 *
 ******************************************************************************/

ISPImageStreamBuffer::Allocator::Allocator(
    std::shared_ptr<IStreamInfoT> const& pStreamInfo)
    : mpStreamInfo(pStreamInfo) {}

/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<ISPImageStreamBuffer::StreamBufferT>
ISPImageStreamBuffer::Allocator::operator()(
    std::shared_ptr<mcam::IImageBufferHeap> pHeap,
    std::shared_ptr<IStreamInfoT> const& pStreamInfo) {
  if (pHeap == nullptr) {
    MY_LOGE("NULL mcam::IImageBufferHeap: %s", mpStreamInfo->getStreamName());
    return nullptr;
  }
  //
  return std::make_shared<StreamBufferT>(
      pStreamInfo ? pStreamInfo : mpStreamInfo, pHeap);
}

/******************************************************************************
 *
 ******************************************************************************/
ISPImageStreamBuffer::ISPImageStreamBuffer(
    std::shared_ptr<IStreamInfoT> pStreamInfo,
    std::shared_ptr<mcam::IImageBufferHeap> pImageBufferHeap)
    : mStreamBuffer(NSCam::v3::Utils::makeHalImageStreamBuffer(
          NSCam::v3::Utils::MakeHalImageStreamBuffer{
              .pStreamInfo = pStreamInfo,
              .pImageBufferHeap = pImageBufferHeap})) {}

/******************************************************************************
 *
 ******************************************************************************/
ISPImageStreamBuffer::~ISPImageStreamBuffer() {
  mImageBufferHeap = nullptr;
}

/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<mcam::IImageBufferHeap>
ISPImageStreamBuffer::getImageBufferHeap() const {
  std::lock_guard<std::timed_mutex> _l(mBufMutex);
  //
  return mImageBufferHeap;
}

/******************************************************************************
 *
 ******************************************************************************/
MINT ISPImageStreamBuffer::getAcquireFence() const {
  std::lock_guard<std::timed_mutex> _l(mBufMutex);
  //
  return -1;
}

/******************************************************************************
 *
 ******************************************************************************/
MVOID
ISPImageStreamBuffer::setAcquireFence(MINT fence) {}

/******************************************************************************
 *
 ******************************************************************************/
MINT ISPImageStreamBuffer::getReleaseFence() const {
  std::lock_guard<std::timed_mutex> _l(mBufMutex);
  //
  return -1;
}

/******************************************************************************
 *
 ******************************************************************************/
MVOID
ISPImageStreamBuffer::setReleaseFence(MINT fence) {}

/******************************************************************************
 *
 ******************************************************************************/
auto ISPImageStreamBuffer::toString() const -> std::string {
  std::ostringstream oss;
  oss << mStreamBuffer->toString();
  return oss.str();
}

/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<ISPErrorImageStreamBuffer::StreamBufferT>
ISPErrorImageStreamBuffer::Allocator::operator()(
    std::shared_ptr<IStreamInfoT> pStreamInfo,
    MINT dupReleaseFence) {
  return std::make_shared<ISPErrorImageStreamBuffer>(pStreamInfo,
                                                     dupReleaseFence);
}

/******************************************************************************
 *
 ******************************************************************************/
ISPErrorImageStreamBuffer::ISPErrorImageStreamBuffer(
    std::shared_ptr<IStreamInfoT> pStreamInfo,
    MINT dupReleaseFence)
    : ISPImageStreamBuffer(pStreamInfo, nullptr) {
  mStreamBuffer->markStatus(STREAM_BUFFER_STATUS::ERROR);
}

/******************************************************************************
 *
 ******************************************************************************/
MINT ISPErrorImageStreamBuffer::getAcquireFence() const {
  return -1;
}

/******************************************************************************
 *
 ******************************************************************************/
MVOID
ISPErrorImageStreamBuffer::setAcquireFence(MINT fence) {
  MY_LOGE(
      "ISPErrorImageStreamBuffer::setAcquireFence - not supported, fence:%d",
      fence);
}

/******************************************************************************
 *
 ******************************************************************************/
MINT ISPErrorImageStreamBuffer::getReleaseFence() const {
  return -1;
}

/******************************************************************************
 *
 ******************************************************************************/
MVOID
ISPErrorImageStreamBuffer::setReleaseFence(MINT fence) {
  MY_LOGE(
      "ISPErrorImageStreamBuffer::setReleaseFence - not supported, fence:%d",
      fence);
}

/******************************************************************************
 *
 ******************************************************************************/
ISPMetaStreamBuffer::Allocator::Allocator(
    std::shared_ptr<IStreamInfoT> const& pStreamInfo)
    : mpStreamInfo(pStreamInfo) {}

/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<ISPMetaStreamBuffer::StreamBufferT>
ISPMetaStreamBuffer::Allocator::operator()() {
  return std::make_shared<StreamBufferT>(mpStreamInfo, nullptr);
}

/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<ISPMetaStreamBuffer::StreamBufferT>
ISPMetaStreamBuffer::Allocator::operator()(NSCam::IMetadata const& metadata) {
  return std::make_shared<StreamBufferT>(mpStreamInfo, &metadata);
}

/******************************************************************************
 *
 ******************************************************************************/
ISPMetaStreamBuffer::ISPMetaStreamBuffer(
    std::shared_ptr<IStreamInfoT> pStreamInfo,
    NSCam::IMetadata const* metadata)
    : mStreamBuffer(NSCam::v3::Utils::makeHalMetaStreamBuffer(
          NSCam::v3::Utils::MakeHalMetaStreamBuffer{.pStreamInfo = pStreamInfo,
                                                    .metadata = metadata})) {}

};  // namespace v3
};  // namespace NSCam
