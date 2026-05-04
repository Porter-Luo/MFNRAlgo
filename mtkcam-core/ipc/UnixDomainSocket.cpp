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

#define LOG_TAG "UnixDomainSocket"

#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>

#include <mtkcam-core/ipc/UnixDomainSocket.h>
#include <mtkcam-core/utils/Compiler.h>
#include <mtkcam-core/ipc/utils/Log.h>

#include <cstring>
#include <utility>

CAM_ULOG_DECLARE_MODULE_ID(MOD_IPC_BASIC);

namespace NSCam {
namespace ipc {

SocketPair::SocketPair(int first, int second)
    : std::pair<FileDescriptor, FileDescriptor>(first, second) {}

SocketPair::SocketPair(const SocketPair& sockets)
    : std::pair<FileDescriptor, FileDescriptor>(sockets.first.dup(),
                                                sockets.second.dup()) {}

UnixDomainSocket::UnixDomainSocket() : mSocketFd(-1) {}

SocketPair UnixDomainSocket::createPairedSocket(size_t rcvbuf,
                                                size_t sndbuf,
                                                bool isOneway) {
  // Unnamed UNIX domain sockets
  // create a unnamed, two-way connection-based data transmission path for
  // datagrams of fixed maximum length; a consumer is required to
  // read an entire packet with each input system call.

  // reference: https://man7.org/linux/man-pages/man2/socket.2.html
  int sockets[2] { -1, -1 };
  if (socketpair(AF_UNIX, SOCK_SEQPACKET, 0, sockets) != 0) {
    CAM_ULOGME("create paired sockets failed(%s)", strerror(errno));
    return SocketPair(-errno, -1);
  }

  // set socket the maximum receive/send buffer in bytes
  // reference: https://man7.org/linux/man-pages/man7/socket.7.html
  if (UNLIKELY(setsockopt(
    sockets[0], SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf)) < 0)) {
    CAM_ULOGME("set sockets failed(%s)", strerror(errno));
    return SocketPair(-errno, -1);
  }

  if (UNLIKELY(setsockopt(
    sockets[1], SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf)) < 0)) {
    CAM_ULOGME("set sockets failed(%s)", strerror(errno));
    return SocketPair(-errno, -1);
  }

  if (isOneway) {
    // sockets[0] as a sender and no need a send buffer
    // sockets[1] as a receiver and no need a receive buffer
    // reduce the return channel to small since we do not use it
    auto minbuf = SOCKET_BUFFER_MINIMUM_SIZE;
    if (UNLIKELY(setsockopt(
      sockets[0], SOL_SOCKET, SO_SNDBUF, &minbuf, sizeof(minbuf)) < 0)) {
      CAM_ULOGME("set sockets failed(%s)", strerror(errno));
      return SocketPair(-errno, -1);
    }

    if (UNLIKELY(setsockopt(
      sockets[1], SOL_SOCKET, SO_RCVBUF, &minbuf, sizeof(minbuf)) < 0)) {
      CAM_ULOGME("set sockets failed(%s)", strerror(errno));
      return SocketPair(-errno, -1);
    }
  } else {
    // both sockets[0] and sockets[1] need send and receive buffers
    if (UNLIKELY(setsockopt(
      sockets[0], SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf)) < 0)) {
      CAM_ULOGME("set sockets failed(%s)", strerror(errno));
      return SocketPair(-errno, -1);
    }

    if (UNLIKELY(setsockopt(
      sockets[1], SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf)) < 0)) {
      CAM_ULOGME("set sockets failed(%s)", strerror(errno));
      return SocketPair(-errno, -1);
    }
  }

  SB_LOGD("socketpair created (%d, %d)", sockets[0], sockets[1]);

  return SocketPair(sockets[0], sockets[1]);
}

void UnixDomainSocket::bind(FileDescriptor&& sockfd) {
  mSocketFd = std::move(sockfd);
}

bool UnixDomainSocket::isBound() const {
  return mSocketFd.valid();
}

int UnixDomainSocket::send(const Message& message) {
  // send message header
  auto header = message.header();
  int retval =
      sendDataAndFileDescriptors(nullptr, 0, header.first, header.second);

  if (UNLIKELY(retval < 0)) {
    CAM_ULOGME("send message header failed (%s)", strerror(errno));
    return retval;
  }

  // send message payload
  return send(message.payload());
}

int UnixDomainSocket::send(const Message::Payload& payload) {
  return sendDataAndFileDescriptors(payload.fds.data(), payload.fds.size(),
                                    payload.data.data(), payload.data.size());
}

int UnixDomainSocket::recv(Message* message) {
  if (UNLIKELY(!message)) {
    CAM_ULOGME("invalid message");
    return -EFAULT;
  }

  // receive message header
  auto headerBlob = message->header();
  int retval = receiveDataAndFileDescriptors(
      nullptr, 0, const_cast<void*>(headerBlob.first), headerBlob.second);

  if (UNLIKELY(retval < 0)) {
    CAM_ULOGME("recv message header failed (%s)", strerror(errno));
    return retval;
  }

  // receive message payload
  Message::Payload receivedPayload;
  receivedPayload.data.resize(message->dataCount());
  receivedPayload.fds.resize(message->fileDescriptorCount());
  retval = recv(&receivedPayload);
  if (UNLIKELY(retval < 0)) {
    CAM_ULOGME("receive file descriptors and message failed (%s)",
               strerror(errno));
    return retval;
  }
  message->setPayload(receivedPayload);

  return 0;
}

int UnixDomainSocket::recv(Message::Payload* payload) {
  if (UNLIKELY(!payload)) {
    CAM_ULOGME("The data size is not aligned to sizeof(int)");
    return -EFAULT;
  }

  return receiveDataAndFileDescriptors(payload->fds.data(), payload->fds.size(),
                                       payload->data.data(),
                                       payload->data.size());
}

int UnixDomainSocket::sendDataAndFileDescriptors(const int* fds,
                                                 size_t n_fds,
                                                 const void* data,
                                                 size_t len) {
  if (!isBound())
    return -ENOENT;

  SB_LOGD("socketFd(%d)", mSocketFd.get());

  const size_t FDS_CMSG_SIZE = sizeof(int) * n_fds;
  // NOTE: please refer to man 3 cmsg for CMSG_* macros
  // the size of an ancillary data object
  const size_t kCmsgSpace = CMSG_SPACE(FDS_CMSG_SIZE);
  // value to store in cmsg_len
  const size_t cmsg_len = CMSG_LEN(FDS_CMSG_SIZE);

  SB_LOGD("cmsg_space(%zu) cmsg_len(%zu)", kCmsgSpace, cmsg_len);

  // gatter output
  struct iovec iov = {.iov_base = const_cast<void*>(data), .iov_len = len};

  // generic data are sent using msg_iov and msg_iovlen
  // ancillary data are sent using msg_control and msg_controllen
  char cmsg_buf[kCmsgSpace];
  struct msghdr msg_hdr = {.msg_name = nullptr,
                           .msg_namelen = 0,
                           .msg_iov = &iov,
                           .msg_iovlen = 1,
                           .msg_control = cmsg_buf,
                           .msg_controllen = kCmsgSpace,
                           .msg_flags = 0};

  // reference: https://man7.org/linux/man-pages/man7/unix.7.html
  struct cmsghdr* cmsg_hdr = CMSG_FIRSTHDR(&msg_hdr);
  CAM_ULOGM_ASSERT(cmsg_hdr, "invalid struct cmsghdr, please check it");
  cmsg_hdr->cmsg_len = cmsg_len;
  cmsg_hdr->cmsg_level = SOL_SOCKET;
  cmsg_hdr->cmsg_type = SCM_RIGHTS;

  // copy only for valid size
  if (FDS_CMSG_SIZE > 0)
    std::memcpy(CMSG_DATA(cmsg_hdr), fds, FDS_CMSG_SIZE);

  // Retry if being signaled before any data was transmitted.
  ssize_t bytes_sent = 0;
  do {
    bytes_sent = ::sendmsg(mSocketFd.get(), &msg_hdr, 0);
  } while (bytes_sent == -1 && errno == EINTR);

  // Return if failed to send message after retries.
  int ret = 0;
  if (bytes_sent == -1) {
    ret = -errno;
    if (ret != -EAGAIN) {
      CAM_ULOGME("sendmsg failed (%s)", strerror(-ret));
    }
    return ret;
  }

  SB_LOGD("bytes_sent(%zd) FDS_CMSG_SIZE(%zu)", bytes_sent, FDS_CMSG_SIZE);

  return 0;
}

int UnixDomainSocket::receiveDataAndFileDescriptors(int* fds,
                                                    size_t n_fds,
                                                    void* data,
                                                    size_t len) {
  if (!isBound())
    return -ENOENT;

  SB_LOGD("socketFd(%d)", mSocketFd.get());

  const size_t FDS_CMSG_SIZE = sizeof(int) * n_fds;
  const size_t kCmsgSpace = CMSG_SPACE(FDS_CMSG_SIZE);
  const bool hasAncillaryData = kCmsgSpace > CMSG_SPACE(0);

  SB_LOGD("hasAncillaryData(%s) cmsg_space(%zu)",
             hasAncillaryData ? "yes" : "no", kCmsgSpace);

  // scatter input
  struct iovec iov = {.iov_base = data, .iov_len = len};

  char cmsg_buf[kCmsgSpace];
  struct msghdr msg_hdr = {.msg_name = nullptr,
                           .msg_namelen = 0,
                           .msg_iov = &iov,
                           .msg_iovlen = 1,
                           .msg_control = cmsg_buf,
                           .msg_controllen = kCmsgSpace,
                           .msg_flags = 0};

  // The receiving process is as follows:
  // 1. Receive a message from a socket.
  //
  // Retry if being signaled before any data was transmitted.
  // TODO(MTK): Check if MSG_NOSIGNAL is a valid flag to recvmsg, since the
  // latest Linux kernel documentation still not describe this flag.
  // reference: https://bugzilla.kernel.org/show_bug.cgi?id=137351
  ssize_t bytes_received = 0;
  do {
    bytes_received = ::recvmsg(mSocketFd.get(), &msg_hdr, 0);
  } while (bytes_received == -1 && errno == EINTR);

  // 2. Return if no available bytes received after retries.
  int ret = 0;
  if (bytes_received == -1) {
    ret = -errno;
    if (ret != -EAGAIN) {
      CAM_ULOGME("recvmsg failed (%s)", strerror(-ret));
    }
    return ret;
  }

  if (!hasAncillaryData) {
    CAM_ULOGMW("no ancillary data, do not handle the cmsg part");
    return ret;
  }

  // receive ancillary data

  // The data size = CMSG_LEN(len) - CMSG_LEN(0)
  const size_t cmsg_len = reinterpret_cast<struct cmsghdr*>(cmsg_buf)->cmsg_len;
  const size_t cmsg_data_size = cmsg_len - CMSG_LEN(0);
  const size_t cmsg_n_fds = cmsg_data_size / sizeof(int);

  SB_LOGD("cmsg_len(%zu) CMSG_LEN(0)(%zu) cmsg_data_size(%zu)", cmsg_len,
             CMSG_LEN(0), cmsg_data_size);

  if (UNLIKELY(cmsg_data_size % sizeof(int) != 0)) {
    CAM_ULOGME("The data size is not aligned to sizeof(int)");
    ret = -EBADMSG;
  }

  if (UNLIKELY(cmsg_n_fds > n_fds)) {
    CAM_ULOGME("The number of received fds is larger than expected");
    ret = -EMSGSIZE;
  }

  // 3. Receive file descriptor(s) from the payload.
  std::memcpy(fds, CMSG_DATA(cmsg_buf), cmsg_data_size);

  SB_LOGD("FDS_CMSG_SIZE(%zu)", FDS_CMSG_SIZE);

  // 4. Set error if the control message level is not SOL_SOCKET or
  //    the control message type is not SCM_RIGHTS.
  struct cmsghdr* cmsg_hdr = nullptr;
  for (cmsg_hdr = CMSG_FIRSTHDR(&msg_hdr); cmsg_hdr != nullptr;
       cmsg_hdr = CMSG_NXTHDR(&msg_hdr, cmsg_hdr)) {
    if (cmsg_hdr->cmsg_level != SOL_SOCKET ||
        cmsg_hdr->cmsg_type != SCM_RIGHTS) {
      CAM_ULOGME("unexpected control message level(%d) type(%d)",
                 cmsg_hdr->cmsg_level, cmsg_hdr->cmsg_type);
      ret = -EBADMSG;
      continue;
    }
  }

  // 5. Close received and return if error occurs
  if (ret != 0) {
    for (size_t i = 0; i < cmsg_n_fds; ++i) {
      ::close(fds[i]);
      fds[i] = -1;
    }
    return ret;
  }

  return 0;
}

Poller UnixDomainSocket::getPoller(int16_t pollEvents) const {
  Poller poller;
  poller.registerPollEvent(mSocketFd.get(), pollEvents);
  return poller;
}

}  // namespace ipc
}  // namespace NSCam
