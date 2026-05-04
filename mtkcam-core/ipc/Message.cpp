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

#define LOG_TAG "Message"

#include <stdlib.h>

#include <mtkcam-interfaces/utils/std/TypeTraits.h>

#include <mtkcam-core/ipc/utils/Log.h>
#include <mtkcam-core/ipc/Message.h>
#include <mtkcam-core/ipc/MessageHandler.h>

#include <algorithm>
#include <memory>
#include <utility>
#include <vector>

#define DEBUG_MODE
#ifdef DEBUG_MODE
#undef DEBUG_MODE
#endif

namespace NSCam {
namespace ipc {

CAM_ULOG_DECLARE_MODULE_ID(MOD_IPC_BASIC);

using std::chrono_literals::operator""s;
using ::NSCam::ipc::MessageHandler;

Message::Message(std::shared_ptr<MessageHandler> handler)
    : mStorage(kHeaderSize, 0) {
  mHandler = handler ? handler : std::move(std::make_shared<MessageHandler>());
}

Message::~Message() {}

Message::Message(Message&& rhs) {
  std::lock_guard<std::mutex> _l(rhs.mStorageLock);
  mStorage = std::move(rhs.mStorage);
  mHandler.swap(rhs.mHandler);
}

Message& Message::operator=(Message&& rhs) {
  if (this != &rhs) {
    std::unique_lock<std::mutex> _l(mStorageLock, std::defer_lock);
    std::unique_lock<std::mutex> _r(rhs.mStorageLock, std::defer_lock);
    std::lock(_l, _r);
    mStorage = std::move(rhs.mStorage);
    mHandler.swap(rhs.mHandler);
  }

  return *this;
}

uint32_t Message::id() const {
  std::lock_guard<std::mutex> _l(mStorageLock);
  return reinterpret_cast<const Header*>(mStorage.data())->id;
}

uint32_t Message::type() const {
  std::lock_guard<std::mutex> _l(mStorageLock);
  return reinterpret_cast<const Header*>(mStorage.data())->type;
}

uint32_t Message::flags() const {
  std::lock_guard<std::mutex> _l(mStorageLock);
  return reinterpret_cast<const Header*>(mStorage.data())->flags;
}

uint32_t Message::dataCount() const {
  std::lock_guard<std::mutex> _l(mStorageLock);
  return reinterpret_cast<const Header*>(mStorage.data())->num_data;
}

uint16_t Message::fileDescriptorCount() const {
  std::lock_guard<std::mutex> _l(mStorageLock);
  return reinterpret_cast<const Header*>(mStorage.data())->num_fds;
}

uint32_t Message::clearFlags() {
  std::lock_guard<std::mutex> _l(mStorageLock);
  Header* header = reinterpret_cast<Header*>(mStorage.data());
  uint32_t flags = header->flags;
  header->flags = Flag::NONE;
  return flags;
}

std::pair<const void*, std::size_t> Message::header() const {
  std::lock_guard<std::mutex> _l(mStorageLock);
  return std::make_pair(reinterpret_cast<const void*>(mStorage.data()),
                        kHeaderSize);
}

Message::Payload Message::payload() const {
  std::lock_guard<std::mutex> _l(mStorageLock);

  if (mStorage.size() == kHeaderSize) {
    CAM_ULOGMW("no payload exists");
    return Payload();
  }

  // copy message payload into a new one
  const Header* header = reinterpret_cast<const Header*>(mStorage.data());
  const void* payload_begin = mStorage.data() + kHeaderSize;

  SB_LOGD("num_data(%u) num_fds(%u)", header->num_data, header->num_fds);

#ifdef DEBUG_MODE
  size_t data_offset = header->num_data * sizeof(Message::Payload::DataType);
  for (size_t i = 0; i < data_offset; ++i) {
    SB_LOGD(
        "(0) payload data at position %zu: data(0x%x)", i,
        *(reinterpret_cast<const Message::Payload::DataType*>(payload_begin) +
          i));
  }
#endif

  return Payload(payload_begin, header->num_data, header->num_fds);
}

void Message::setHeader(uint32_t num_data, uint16_t num_fds) {
  setHeader(0, 0, Message::Flag::NONE, num_data, num_fds);
}
void Message::setHeader(uint32_t id,
                        uint32_t type,
                        uint32_t flags,
                        uint32_t num_data,
                        uint16_t num_fds) {
  std::lock_guard<std::mutex> _l(mStorageLock);

  Header* header = reinterpret_cast<Header*>(mStorage.data());
  header->id = id;
  header->type = type;
  header->flags = flags;
  header->num_data = num_data;
  header->num_fds = num_fds;
}

void Message::setHeader(const std::vector<std::uint8_t>& blob) {
  CAM_ULOGM_ASSERT(blob.size() == kHeaderSize,
                   "the data size(%zu) is not the same as the header size(%zu)",
                   blob.size(), kHeaderSize);

  const Header* header = reinterpret_cast<const Header*>(blob.data());
  setHeader(header->id, header->type, header->flags, header->num_data,
            header->num_fds);
}

void Message::setPayload(const Payload& payload) {
  std::lock_guard<std::mutex> _l(mStorageLock);

  auto& pd = payload.data;
  auto& pfds = payload.fds;

  // enlarge the storage to accommodate header and payload
  const size_t data_offset = pd.size() * sizeof(Payload::DataType);
  const size_t fds_offset = pfds.size() * sizeof(Payload::FdType);
  const size_t originalSize = mStorage.size();
  const size_t newSize = kHeaderSize + data_offset + fds_offset;

  // adjust the storage size before memory copy
  mStorage.resize(newSize);
  SB_LOGD("adjust storage size from %zu to %zu", originalSize,
             mStorage.size());

  const uint8_t* storage_begin =
      reinterpret_cast<const uint8_t*>(mStorage.data());
  uint8_t* payload_begin = const_cast<uint8_t*>(storage_begin) + kHeaderSize;
  Header* header = reinterpret_cast<Header*>(mStorage.data());
  size_t payload_offset = 0;

  // copy data
  if (!pd.empty()) {
    header->num_data = pd.size();
    std::memcpy(payload_begin + payload_offset, pd.data(), data_offset);
    payload_offset += data_offset;
  }

  // copy fds
  if (!pfds.empty()) {
    header->num_fds = pfds.size();
    std::memcpy(payload_begin + payload_offset, pfds.data(), fds_offset);
    payload_offset += fds_offset;
  }
}

void Message::setMessageHandler(
    std::shared_ptr<::NSCam::ipc::MessageHandler> handler) {
  if (mHandler) {
    CAM_ULOGMW("message handler(0x%" PRIxPTR ") is going to be removed",
               reinterpret_cast<intptr_t>(mHandler.get()));
  }

  mHandler = handler;
}

bool Message::isAsync() const {
  std::lock_guard<std::mutex> _l(mStorageLock);
  const Header* header = reinterpret_cast<const Header*>(mStorage.data());
  return (header->flags & Flag::ASYNC) == Flag::ASYNC;
}

bool Message::isReply() const {
  std::lock_guard<std::mutex> _l(mStorageLock);
  const Header* header = reinterpret_cast<const Header*>(mStorage.data());
  return (header->flags & Flag::REPLY) == Flag::REPLY;
}

void Message::waitResponse() {
  std::unique_lock<std::mutex> _l(mResponseLock);
  mResponseCondition.wait_for(_l, 1s, [this] {
    CAM_ULOGMW("waitResponse timed out, message ID(%u) isReply(%d)", id(),
               isReply());
    return isReply() ? true : false;
  });
}

void Message::signalResponse() {
  mResponseCondition.notify_one();
}

Message::Payload::Payload() : data(), fds() {}

Message::Payload::Payload(const void* payload,
                          uint32_t num_data,
                          uint16_t num_fds) {
  const uint8_t* payload_begin =
      reinterpret_cast<const Payload::DataType*>(payload);
  size_t payload_offset = 0;

  // copy data
  if (num_data > 0) {
    size_t data_offset = num_data * sizeof(Payload::DataType);
    data.resize(num_data);

#ifdef DEBUG_MODE
    for (size_t i = 0; i < data_offset; ++i) {
      SB_LOGD("(1) payload data at position %zu: data(0x%x)", i,
                 *(payload_begin + i));
    }
#endif

    SB_LOGD("data_offset(%zu)", data_offset);

    const uint8_t* payload_data_begin = payload_begin + payload_offset;
    std::copy(payload_data_begin, payload_data_begin + data_offset,
              reinterpret_cast<uint8_t*>(data.data()));

#ifdef DEBUG_MODE
    for (size_t i = 0; i < data.size(); ++i) {
      SB_LOGD("(2) payload data at position %zu: data(0x%x)", i, data.at(i));
    }
#endif

    payload_offset += data_offset;
  }

  // copy fds
  if (num_fds > 0) {
    size_t fds_offset = num_fds * sizeof(Payload::FdType);
    fds.resize(num_fds);

    SB_LOGD("fds_offset(%zu)", fds_offset);

    const uint8_t* payload_fds_begin = payload_begin + payload_offset;
    std::copy(payload_fds_begin, payload_fds_begin + fds_offset,
              reinterpret_cast<uint8_t*>(fds.data()));

#ifdef DEBUG_MODE
    for (size_t i = 0; i < fds.size(); ++i) {
      SB_LOGD("(2) payload fds at position %zu: fd(0x%x)", i, fds.at(i));
    }
#endif

    payload_offset += fds_offset;
  }
}

}  // namespace ipc
}  // namespace NSCam
