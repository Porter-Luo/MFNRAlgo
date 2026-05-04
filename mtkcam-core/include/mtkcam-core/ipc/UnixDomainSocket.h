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

#ifndef INCLUDE_MTKCAM_CORE_IPC_UNIXDOMAINSOCKET_H_
#define INCLUDE_MTKCAM_CORE_IPC_UNIXDOMAINSOCKET_H_

#include <mtkcam-core/ipc/Message.h>
#include <mtkcam-core/ipc/Poller.h>
#include <mtkcam-interfaces/utils/sys/FileDescriptor.h>

#include <utility>

namespace NSCam {
namespace ipc {

using ::NSCam::ipc::Message;
using ::NSCam::ipc::Poller;
using ::NSCam::utils::sys::FileDescriptor;

class SocketPair : public std::pair<FileDescriptor, FileDescriptor> {
 public:
  explicit SocketPair(int first = -1, int second = -1);
  SocketPair(const SocketPair& sockets);
};  // class SocketPair

class UnixDomainSocket {
 public:
  // The default socket buffer size is 512 KB currently.
  static constexpr size_t SOCKET_BUFFER_DEFAULT_SIZE = 512 * 1024;

  UnixDomainSocket();
  virtual ~UnixDomainSocket() = default;

  // Create an unmained pair of connected sockets.
  // @return Upon successful completion, this function returns a valid socket
  // pair; otherwise, a negative value shall be returned as -errno in the first
  // element of the returned pair.
  static SocketPair createPairedSocket(
      size_t rcvbuf = SOCKET_BUFFER_DEFAULT_SIZE,
      size_t sndbuf = SOCKET_BUFFER_DEFAULT_SIZE,
      bool isOneway = false);

  // Bind a socket file descriptor to UnixDomainSocket.
  // The ownership of sockfd is transferred to the UnixDomainSocket instance
  // and sockfd becomes invalid after the bind() call.
  void bind(FileDescriptor&& sockfd);

  // True if this UnixDomainSocket object is bound to a socket file descriptor.
  bool isBound() const;

  // Send message header, generic data and/or file descriptors on a UNIX domain
  // socket. This function is only valid after a successful bind() call.
  // @return 0 on success. Otherwise -errno is returned.
  int send(const Message& message);

  // Receive message header, generic data and/or file descriptors from a UNIX
  // domain socket. The number of file descriptors and the size data must be
  // adjusted ahead. This function is only valid after a successful bind() call.
  // @return 0 on success. Otherwise -errno is returned.
  int recv(Message* message);

  // A helper that returnes a Poller instance with a socket file descriptor
  // owned by the UnixDomainSocket instance and pollEvents registered.
  // @param pollEvent A bit mask specifying the events of interest.
  // @return A Poller instance that is valid during
  // the UnixDomainSocket instance's lifetime.
  Poller getPoller(int16_t pollEvents) const;

 private:
  // the default socket buffer minimum size is 4 KB currently
  // NOTE: tune this value betwen low latency and realibility
  static constexpr size_t SOCKET_BUFFER_MINIMUM_SIZE = 4 * 1024;

  // Unix domain socket file descriptor
  FileDescriptor mSocketFd;

  // Send generic data and/or file descriptors on a UNIX domain socket.
  // This function is only valid after a successful bind() call.
  // @return 0 on success. Otherwise -errno is returned.
  int send(const Message::Payload& payload);

  // Receive generic data and/or file descriptors from a UNIX domain socket.
  // The number of file descriptors and the size data must be adjusted ahead.
  // This function is only valid after a successful bind() call.
  // @return 0 on success. Otherwise -errno is returned.
  int recv(Message::Payload* payload);

  // Send generic data and/or file descriptors on a UNIX domain socket.
  // This function is only valid after a successful bind() call.
  // @param sockfd The file descriptor of a sending socket.
  // @param fds The file descriptor(s) to a sending socket.
  // @param data An optional parameter as a message to another socket.
  // A placeholder character '\\0' is used if no available data.
  // @param len The length of a message. The default length is 1 for
  // the placeholder character if no available data.
  // @return 0 on success. Otherwise -errno is returned.
  int sendDataAndFileDescriptors(const int* fds,
                                 size_t n_fds,
                                 const void* data,
                                 size_t len);

  // Receive generic data and/or file descriptors from a UNIX domain socket.
  // This function is only valid after a successful bind() call.
  // @param sockfd The file descriptor of a receiving socket.
  // @param fds The received file descriptor(s) from a receiving ocket.
  // @param n_fds The number of received file descriptor(s) from a receiving
  // ocket.
  // @param data The base virtual address of an receiving buffer.
  // @param len The length of the receiving buffer.
  // @return 0 on success. Otherwise -errno is returned.
  int receiveDataAndFileDescriptors(int* fds,
                                    size_t n_fds,
                                    void* data,
                                    size_t len);
};  // class UnixDomainSocket

}  // namespace ipc
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_IPC_UNIXDOMAINSOCKET_H_
