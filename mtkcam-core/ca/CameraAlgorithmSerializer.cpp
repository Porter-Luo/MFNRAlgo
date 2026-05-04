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

#define LOG_TAG "CameraAlgorithmSerializer"

#include <mtkcam-core/ipc/utils/Log.h>

#include <internal/ca/CameraAlgorithmSerializer.h>

#include <type_traits>
#include <vector>

namespace NSCam {
namespace ca {

CAM_ULOG_DECLARE_MODULE_ID(MOD_CA_BASIC);

using ::NSCam::ipc::Message;

bool rejectMessageIfNotEmpty(const Message& message) {
  if (message.dataCount() || message.fileDescriptorCount()) {
    CAM_ULOGME(
        "reject write operation since there exists data (%u) "
        "and/or file descriptor (%u) in message",
        message.dataCount(), message.fileDescriptorCount());
    return true;
  }

  return false;
}

int32_t CameraAlgorithmSerializer::write(const void* src,
                                         std::size_t len,
                                         Message& dest) {
  if (!src) {
    CAM_ULOGME("invalid src buffer");
    return -1;
  }

  if (rejectMessageIfNotEmpty(dest)) {
    CAM_ULOGME("non-empty message, do nothing");
    return -1;
  }

  Message::Payload payload;

  // resize payload's data and fds size
  payload.data.resize(len);

  // fill payload with src buffer's content
  std::uint8_t* payloadBegin = static_cast<std::uint8_t*>(payload.data.data());

  // fill payload with std::uint8_t buffer
  std::memcpy(payloadBegin, src, len);

  // set payload into a message
  dest.setPayload(payload);

  return 0;
}

int32_t CameraAlgorithmSerializer::write(
    const std::vector<CameraAlgorithmBuffer>& src,
    Message& dest) {
  if (src.empty()) {
    CAM_ULOGME("empty buffer list, do nothing");
    return -1;
  }

  if (rejectMessageIfNotEmpty(dest)) {
    CAM_ULOGME("non-empty message, do nothing");
    return -1;
  }

  static_assert(
      std::is_same<Message::Payload::FdType,
                   decltype(CameraAlgorithmBuffer::Plane().fd)>::value,
      "mispatched file descriptor value type");

  Message::Payload payload;
  const std::size_t idSize = sizeof(CameraAlgorithmBuffer().id);
  const std::size_t fdSize = sizeof(CameraAlgorithmBuffer::Plane().fd);
  const std::size_t planeSize = sizeof(CameraAlgorithmBuffer::Plane().size);

  // compute payload's data size in byte
  const std::size_t numData = [&src]() {
    std::size_t count = sizeof(std::size_t);  // Buffer_Count
    std::for_each(src.cbegin(), src.cend(), [&count](const auto& buffer) {
      count += idSize + sizeof(std::size_t);      // idSize + Plane_Count
      count += planeSize * buffer.planes.size();  // planeSize
    });
    return count;
  }();
  const std::size_t numFds = fdSize * src.size();

  // resize payload's data and fds size
  payload.data.resize(numData);
  payload.fds;

  // fill payload with CameraAlgorithmBuffer
  uint8_t* payloadBegin = static_cast<std::uint8_t*>(payload.data.data());
  std::size_t payloadOffset = 0;

  // fill Buffer_Count(std::size_t)
  const std::size_t bufferCount = src.size();
  std::memcpy(payloadBegin + payloadOffset, &bufferCount, sizeof(bufferCount));
  payloadOffset += sizeof(bufferCount);

  // fill with Buffer_Layout
  std::for_each(src.cbegin(), src.cend(), [&](const auto& buffer) {
    // fill CameraAlgorithmBuffer::id
    std::memcpy(payloadBegin + payloadOffset, &buffer.id, idSize);
    payloadOffset += idSize;
    // fill Plane_Count(std::size_t)
    const std::size_t planeCount = buffer.planes.size();
    std::memcpy(payloadBegin + payloadOffset, &planeCount, sizeof(planeCount));
    payloadOffset += sizeof(planeCount);

    // fill with CameraAlgorithmBuffer::planes
    std::for_each(
        buffer.planes.cbegin(), buffer.planes.cend(), [&](const auto& plane) {
          // fill with CameraAlgorithmBuffer::Plane::fd
          payload.fds.push_back(plane.fd);
          // fill with CameraAlgorithmBuffer::Plane::size
          std::memcpy(payloadBegin + payloadOffset, &plane.size, planeSize);
          payloadOffset += planeSize;
        });
  });

  CAM_ULOGM_ASSERT(payload.data.size() == payloadOffset,
                   "mispatched data offset, please check it!");

  // set payload into a message
  dest.setPayload(payload);

  return 0;
}

int32_t CameraAlgorithmSerializer::write(const CameraAlgorithmRequest& src,
                                         Message& dest) {
  if (rejectMessageIfNotEmpty(dest)) {
    CAM_ULOGME("non-empty message, do nothing");
    return -1;
  }

  Message::Payload payload;

  const std::size_t operationSize = sizeof(CameraAlgorithmRequest().operation);
  const std::size_t headerSize = src.header.size() / sizeof(uint8_t);

  // resize payload's data size
  payload.data.resize(operationSize + headerSize);

  uint8_t* payloadBegin = static_cast<std::uint8_t*>(payload.data.data());
  std::size_t payloadOffset = 0;

  // fill CameraAlgorithmRequest::operation
  std::memcpy(payloadBegin + payloadOffset, &src.operation, operationSize);
  payloadOffset += operationSize;

  // fill CameraAlgorithmRequest::header
  std::memcpy(payloadBegin + payloadOffset, src.header.data(), headerSize);
  payloadOffset += headerSize;

  CAM_ULOGM_ASSERT(payload.data.size() == payloadOffset,
                   "mispatched data offset, please check it!");

  // set payload into a message
  dest.setPayload(payload);

  return 0;
}

int32_t CameraAlgorithmSerializer::read(const Message& src,
                                        void*& dest,
                                        std::size_t len) {
  if (!dest) {
    CAM_ULOGME("invalid dest buffer");
    return -1;
  }

  if (src.dataCount() != len) {
    CAM_ULOGME("mispatched buffer size: src data size(%u) len(%zu)",
               src.dataCount(), len);
    return -1;
  }

  // construct dest buffer from payload
  Message::Payload payload = src.payload();

  const uint8_t* payloadBegin =
      static_cast<const std::uint8_t*>(payload.data.data());

  // parse std::uint8_t buffer from payload
  std::memcpy(dest, payloadBegin, len);

  return 0;
}

int32_t CameraAlgorithmSerializer::read(
    const Message& src,
    std::vector<CameraAlgorithmBuffer>& dest) {
  dest.clear();

  // construct CameraAlgorithmBuffer from payload
  Message::Payload payload = src.payload();
  const std::size_t idSize = sizeof(CameraAlgorithmBuffer().id);
  const std::size_t fdSize = sizeof(CameraAlgorithmBuffer::Plane().fd);
  const std::size_t planeSize = sizeof(CameraAlgorithmBuffer::Plane().size);

  const uint8_t* payloadBegin =
      static_cast<const std::uint8_t*>(payload.data.data());
  std::size_t payloadOffset = 0;

  // parse Buffer_Count(std::size_t)
  const std::size_t bufferCount =
      *reinterpret_cast<const std::size_t*>(payloadBegin + payloadOffset);
  SB_LOGD("bufferCount(%zu)", bufferCount);
  payloadOffset += sizeof(bufferCount);

  // parse Buffer_Layout
  dest.resize(bufferCount);
  std::for_each(dest.begin(), dest.end(), [&](auto& buffer) {
    // parse CameraAlgorithmBuffer::id
    buffer.id = *reinterpret_cast<const decltype(buffer.id)*>(payloadBegin +
                                                              payloadOffset);
    payloadOffset += idSize;
    // parse Plane_Count(std::size_t)
    const std::size_t planeCount =
        *reinterpret_cast<const std::size_t*>(payloadBegin + payloadOffset);
    SB_LOGD("planeCount(%zu)", planeCount);
    payloadOffset += sizeof(planeCount);

    // parse CameraAlgorithmBuffer::planes
    buffer.planes.resize(planeCount);
    auto it = payload.fds.begin();
    std::for_each(buffer.planes.begin(), buffer.planes.end(), [&](auto& plane) {
      // parse CameraAlgorithmBuffer::Plane::fd
      plane.fd = (*it)++;
      // parse CameraAlgorithmBuffer::Plane::size
      plane.size = *reinterpret_cast<const decltype(plane.size)*>(
          payloadBegin + payloadOffset);
      payloadOffset += planeSize;
    });

    // remove parsed file descriptors from payload
    payload.fds.erase(payload.fds.cbegin(),
                      payload.fds.cbegin() + buffer.planes.size());
  });

  CAM_ULOGM_ASSERT(payload.data.size() == payloadOffset,
                   "mispatched data offset, please check it!");
  CAM_ULOGM_ASSERT(payload.fds.empty(),
                   "open file descriptor leakage, pleae check it!");

  return 0;
}

int32_t CameraAlgorithmSerializer::read(const Message& src,
                                        CameraAlgorithmRequest& dest) {
  // construct CameraAlgorithmRequest from payload
  Message::Payload payload = src.payload();
  const std::size_t operationSize = sizeof(CameraAlgorithmRequest().operation);
  const std::size_t headerSize = dest.header.size() / sizeof(uint8_t);

  const uint8_t* payloadBegin =
      static_cast<const std::uint8_t*>(payload.data.data());
  std::size_t payloadOffset = 0;

  // parse CameraAlgorithmRequest::operation
  std::memcpy(&dest.operation, payloadBegin + payloadOffset, operationSize);
  payloadOffset += operationSize;

  // parse CameraAlgorithmRequest:header:
  std::memcpy(dest.header.data(), payloadBegin + payloadOffset, headerSize);
  payloadOffset += headerSize;

  CAM_ULOGM_ASSERT(payload.data.size() == payloadOffset,
                   "mispatched data offset, please check it!");

  return 0;
}

}  // namespace ca
}  // namespace NSCam
