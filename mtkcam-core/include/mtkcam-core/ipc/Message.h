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

#ifndef INCLUDE_MTKCAM_CORE_IPC_MESSAGE_H_
#define INCLUDE_MTKCAM_CORE_IPC_MESSAGE_H_

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <utility>
#include <vector>

namespace NSCam {
namespace ipc {

class MessageHandler;

// Message encapsulates sender's information
// (user-defined data and open file descriptors) and then sent to the
// underlying socket for transmission and is recovered
// from the socket receiving side.
// The user-defined data is copied while the lifetime of open file descriptors
// is still managed by the sender.
class Message {
 public:
  explicit Message(
    std::shared_ptr<::NSCam::ipc::MessageHandler> handler = nullptr);
  virtual ~Message();

  // Disallow copyable ones to reduce performance degradation
  Message(const Message& rhs) = delete;
  Message& operator=(const Message& rhs) = delete;

  // move constructor/assignment operator
  Message(Message&& rhs);
  Message& operator=(Message&& rhs);

  // IPC call are asynchronous by default
  enum Flag {
    NONE = 0x0,
    ASYNC = 0x1,  // specify this IPC call is asynchronous
    REPLY = 0x2,  // specify this is a reply IPC call
  };

  // The essential data stored after the message header.
  // NOTE: The data is precedence over fds in the form of continuous memory.
  // To avoid file descriptor leakage,
  // it is the responsibility of a message owner to
  // close the open file descriptors in a payload receiving from a socket.
  // TODO(MTK): add Creator and setter/gatter to increase the Payload usability.
  struct Payload {
    typedef uint8_t DataType;
    typedef int32_t FdType;
    std::vector<DataType> data;  // the number of data in byte of a payload
    std::vector<FdType>
        fds;  // the number of open file descriptors of a payload

    // A default constructor.
    Payload();

    // A copy constructor with data and open file descriptors.
    Payload(const void* payload, uint32_t num_data, uint16_t num_fds);
  };

  // @return Returns the current user-defined message ID.
  uint32_t id() const;

  // @return Returns the current user-defined message type.
  uint32_t type() const;

  // @return Returns the current control flags.
  uint32_t flags() const;

  // @return Returns the amount ot data in Message payload.
  uint32_t dataCount() const;

  // @return Returns the amount ot file descriptors in Message payload.
  uint16_t fileDescriptorCount() const;

  // Sets flags to Flag::NONE and return its original flags.
  uint32_t clearFlags();

  // @return Returns the hader in a blob format with its size.
  std::pair<const void*, std::size_t> header() const;

  // @return Returns the Message payload.
  Message::Payload payload() const;

  // Usually being used by the message creator.
  void setHeader(uint32_t num_data, uint16_t num_fds);
  void setHeader(uint32_t id,
                 uint32_t type,
                 uint32_t flags,
                 uint32_t num_data,
                 uint16_t num_fds);

  // A helper that converts a blob from a Message::header() call
  // into a message header.
  void setHeader(const std::vector<std::uint8_t>& blob);

  // A helper that sets a Message's payload into a message's storage.
  // The message header is also updated to reflect the number of data and/or
  // open file descriptors.
  // NOTE: If there is an existing payload, it is discarded and replaced
  // with the new payload.
  void setPayload(const Payload& payload);

  // set a custom message handler and the old one is replaced
  void setMessageHandler(std::shared_ptr<::NSCam::ipc::MessageHandler> handler);

  // @return Indicates that the Message is asynchronous or not.
  bool isAsync() const;

  // @return Indicates that the Message is a reply one or not.
  bool isReply() const;

  // wait for a response from the message sender
  void waitResponse();
  // response to the message to the message receiver
  void signalResponse();

 private:
  friend class MessageLoop;

  // alignas() is only guaranteed since C++17, so we use #pragma.
#pragma pack(push, 4)
  struct Header {
    uint32_t id;          // user-defined message id
    uint32_t type;        // user-defined message type
    uint32_t flags;       // control flags of the message
    uint32_t num_data;    // the number of data in byte of a payload
    uint16_t num_fds;     // the number of open file descriptors of a payload
    uint8_t reserved[6];  // reserved for future expansion
  };
#pragma pack(pop)

  const size_t kHeaderSize = sizeof(Header);

  // valid until the message is destroyed
  mutable std::mutex mStorageLock;
  std::vector<uint8_t> mStorage;

  // (optional) a message handler that process the message instance
  std::shared_ptr<::NSCam::ipc::MessageHandler> mHandler;

  // used for blocking wait for a response from another thread
  mutable std::mutex mResponseLock;
  std::condition_variable mResponseCondition;
};  // class message

}  // namespace ipc
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_IPC_MESSAGE_H_
