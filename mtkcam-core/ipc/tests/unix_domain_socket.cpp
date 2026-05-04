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

#define LOG_TAG "unix_domain_socket"

#include <sys/mman.h>
#include <sys/socket.h>
#include <unistd.h>

#include <mtkcam-core/ipc/Message.h>
#include <mtkcam-core/ipc/UnixDomainSocket.h>
#include <mtkcam-core/utils/Compiler.h>
#include <mtkcam-core/ipc/utils/Thread.h>
#include <mtkcam-core/ipc/utils/Log.h>

#include <mtkcam-interfaces/utils/sys/FileDescriptor.h>
#include <mtkcam-interfaces/utils/sys/SharedMemory.h>
#include <mtkcam-interfaces/utils/std/TypeTraits.h>

#include <internal/ipc/tests/TestBase.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cassert>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <functional>
#include <memory>
#include <utility>
#include <vector>
#include <string>

CAM_ULOG_DECLARE_MODULE_ID(MOD_CAMERA_HAL_SERVER);

namespace {
enum State { IDLE, RUNNING, QUITTING };

// A server state for signalHandler() and EchoServer::run() for cleanup task
// before its termination.
volatile std::sig_atomic_t gState = State::IDLE;

// A signal handler having C linkage
extern "C" void signalHandler(int signal);
}  // namespace

extern "C" void signalHandler(int signal) {
  CAM_ULOGMD("signal(%d) +", signal);

  switch (signal) {
    case SIGINT: {
      CAM_ULOGMD("server (PID: %d) is going to exit now...", getpid());

      // cleanup: let EchoServer::run() to exit gracefully before exit
      gState = State::QUITTING;
      break;
    }
    case SIGCHLD: {
      pid_t childPid = -1;
      int status = 0;
      // since SIGCHLD indicates that at least one child process exit
      // we adopt -1 to wait for any child process
      while ((childPid = waitpid(-1, &status, WNOHANG)) > 0) {
        if (WIFEXITED(status)) {
          CAM_ULOGMD("server (PID: %d) exited status(%d)", childPid,
                     WEXITSTATUS(status));
        } else if (WIFSTOPPED(status)) {
          CAM_ULOGMD("server (PID: %d) stopped status(%d)", childPid,
                     WSTOPSIG(status));
        } else if (WIFSIGNALED(status)) {
          CAM_ULOGMD("server (PID: %d) exited due to signal status(%d)",
                     childPid, WTERMSIG(status));
        } else {
          CAM_ULOGME("waitpid failed (%s)", strerror(errno));
        }
      }
      break;
    }
    default:
      CAM_ULOGMW("unhandled signal (%d)", signal);
  }

  CAM_ULOGMD("signal(%d) -", signal);
}

namespace NSCam {
namespace testing {

using std::chrono_literals::operator""s;

using ::NSCam::ipc::Message;
using ::NSCam::ipc::Poller;
using ::NSCam::ipc::SocketPair;
using ::NSCam::ipc::UnixDomainSocket;
using ::NSCam::utils::sys::FileDescriptor;
using ::NSCam::utils::sys::SharedMemory;
using ::NSCam::ipc::utils::Runnable;
using ::NSCam::ipc::utils::Thread;

class EchoServer : private Runnable {
 public:
  virtual ~EchoServer();
  // Copy constructor that creates a copy of FileDescriptor object.
  // More precisely, create copies of socket file descriptors
  // in the given SocketPair object.
  explicit EchoServer(const FileDescriptor& fd);

  // Start EchoServer by forking a child process.
  // @return On success, the PID of the child process is returned for the
  // parent process, and should never exit this function for a child process.
  // Otherwise -1 is return.
  pid_t start();

  // Have the server to exit.
  void stop(pid_t pid);

 private:
  // The size of the buffer associated with read().
  static constexpr std::size_t kReceivingBufferSize = 4 * 1024;

  // Run an infinite loop in a child process.
  void run() override;

  // Reset the SIGINT handler to SIG_DFL and kill myself with a SIGINT signal.
  void resetInterruptSignalAndKillMyself();

  UnixDomainSocket mUds;
};  // class EchoServer

/**
 * This test fixture is for testing class UnixDomainSocket.
 */
class UnixDomainSocketTest : public TestBase {};  // class UnixDomainSocketTest

EchoServer::~EchoServer() {
  CAM_ULOGMD("EchoServer dtor");
}

EchoServer::EchoServer(const FileDescriptor& fd) {
  if (fd.get() < 0) {
    std::cerr << "invalid socket file descriptor" << std::endl;
    assert(0);
  }

  mUds.bind(std::move(FileDescriptor(fd.dup())));

  std::signal(SIGINT, signalHandler);
  std::signal(SIGCHLD, signalHandler);
}

void EchoServer::run() {
  CAM_ULOGMD("state(%d) running?(%s)", gState,
             gState == State::RUNNING ? "yes" : "no");

  Poller poller = mUds.getPoller(POLLIN);

  while (true) {
    CAM_ULOGMD("state(%d) quitting?(%s)", gState,
               gState == State::QUITTING ? "yes" : "no");

    bool needFlush = false;

    // exit if receiving a exit event
    if (gState == State::QUITTING) {
      CAM_ULOGMD("server worker thread is quitting now, flush socket");
      needFlush = true;
    }

    Message receivedMessage;
    std::vector<Poller::PollEvent> resultPollfds = poller.poll(3s);
    if (!resultPollfds.empty() && (mUds.recv(&receivedMessage) == 0)) {
      Message::Payload receivedPayload = receivedMessage.payload();
      std::string message(
          reinterpret_cast<const char*>(receivedPayload.data.data()),
          receivedPayload.data.size());
      CAM_ULOGMD("received message: %s", message.c_str());
    } else if (!needFlush) {
      CAM_ULOGMD("NO AVAILABLE MESSAGE (%s)", strerror(errno));
    } else {
      CAM_ULOGMD("There is no more data to read, worker thread exit");
      break;
    }
  }

  CAM_ULOGMD("state(%d) quitting?(%s)", gState,
             gState == State::QUITTING ? "yes" : "no");
}

void EchoServer::resetInterruptSignalAndKillMyself() {
  // Well, the child process does not actually exit by a custom SIGINT handler,
  // even the parent process did wait()/waitpid(). We need to reset
  // the SIGINT handler to SIG_DFL, then send the signal SIGKILL again for
  // termination.
  std::signal(SIGINT, SIG_DFL);
  ::kill(getpid(), SIGINT);
}

pid_t EchoServer::start() {
  // create a child process
  pid_t childPid = fork();
  if (childPid == -1) {
    std::cerr << "create a child process failed(" << strerror(errno) << ")"
              << std::endl;
    return -1;
  }

  if (!childPid) {
    // child process
    CAM_ULOGMD("I'm the child process PID(%d)", getpid());

    if (gState == State::IDLE) {
      CAM_ULOGMD("change state(%d) to RUNNING(%d)", gState, State::RUNNING);
      gState = State::RUNNING;
    } else {
      // NOTE: this case happens when the stop() call from the parent process
      // finished earlier than the the child process execute to here.
      CAM_ULOGMW("state(%d) is not IDLE(%d), retain state", gState,
                 State::IDLE);
    }

    Thread worker(this, false);
    // child process's main thread waits for child process's worker thead to
    // exit
    worker.start();

    CAM_ULOGMD("wait for server worker thread to exit...");
    worker.wait();
    CAM_ULOGMD("server worker thread exited done");

    CAM_ULOGMD("server has exited");
    resetInterruptSignalAndKillMyself();

    CAM_ULOGM_ASSERT(false, "should never reach here for a child process");
  } else {
    // parent process
    CAM_ULOGMD("Server PID(%d) started", childPid);
  }

  return childPid;
}

void EchoServer::stop(pid_t pid) {
  if (UNLIKELY(pid == 0)) {
    CAM_ULOGMW("a child process stops itself, do nothing");
    return;
  }

  CAM_ULOGMD("childPid(%d) +", pid);

  if (::kill(pid, SIGINT) == -1) {
    CAM_ULOGME("failed to kill the child process (%s)", strerror(errno));
  }

  CAM_ULOGMD("childPid(%d) -", pid);
}

TEST_F(UnixDomainSocketTest, CreateEchoServerAndSendMessage) {
  const pid_t parentPID = getpid();

  // create a pair of connected sockets
  SocketPair socketPair = UnixDomainSocket::createPairedSocket();
  ASSERT_GE(socketPair.first.get(), 0);

  // start child process
  // TODO(MTK): remove unused socket fd to reduce the usage of file descriptors
  // reference:
  // https://unix.stackexchange.com/questions/16300/whos-got-the-other-end-of-this-unix-socketpair
  EchoServer server(socketPair.first);
  // close unused socket
  socketPair.first.reset(-1);
  const pid_t childPid = server.start();
  ASSERT_NE(childPid, -1) << "start() failed";
  ASSERT_EQ(parentPID, getpid()) << "child process should never reach here";

  CAM_ULOGMD("I'm the parent process PID(%d)", getpid());

  UnixDomainSocket uds;
  uds.bind(std::move(socketPair.second));
  EXPECT_TRUE(uds.isBound()) << "bind socket file descriptor failed";

  {
    auto sendMessage = [&uds](const void* vaddr, size_t size) {
      Message message;
      message.setHeader(size, 0);
      Message::Payload payload(vaddr, size, 0);
      message.setPayload(payload);
      int retval = uds.send(message);
      EXPECT_TRUE(retval == 0)
          << "send message failed(" << strerror(errno) << ")";
      if (retval == 0) {
        CAM_ULOGMD("send message: %s", static_cast<const char*>(vaddr));
      } else {
        CAM_ULOGME("send message failed (%s)", strerror(errno));
      }
    };

    std::string message("Hi, I'm Gruu.");
    sendMessage(message.c_str(), message.length() + 1);

    message.assign("Nice to meet you.");
    sendMessage(message.c_str(), message.length() + 1);

    message.assign("bye");
    sendMessage(message.c_str(), message.length() + 1);
  }

  CAM_ULOGMD("parent process exit");

  // stop server
  server.stop(childPid);
}

TEST_F(UnixDomainSocketTest, CheckSharedMemoryByFileDescriptor) {
  const std::string NAME("shmem-example");
  const std::array<int, 3> TEST_DATA = {1, 2, 3};
  const int MEMORY_PROT_RW = (PROT_READ | PROT_WRITE);

  // 1. create shared memory file descriptor
  FileDescriptor shmFd = SharedMemory::allocate(NAME, TEST_DATA.size());

  CAM_ULOGMD("shared memory file descriptor: %d", shmFd.get());

  // 2. write test data
  {
    std::unique_ptr<int, std::function<void(int*)>> data(
        reinterpret_cast<int*>(mmap(0, TEST_DATA.size(), MEMORY_PROT_RW,
                                    MAP_SHARED, shmFd.get(), 0)),
        [&TEST_DATA](int* ptr) { munmap(ptr, TEST_DATA.size()); });
    CAM_ULOGMD("sender mapped address (0x%" PRIxPTR ")",
               reinterpret_cast<intptr_t>(data.get()));

    CAM_ULOGMD("send data via file descriptor: ");
    for (int i = 0; i < TEST_DATA.size(); ++i) {
      data.get()[i] = TEST_DATA[i];
      CAM_ULOGMD("%d ", data.get()[i]);
    }
  }

  UnixDomainSocket udsSender;
  UnixDomainSocket udsReceiver;
  // 3. send and receive file descriptor over socket pairs
  {
    SocketPair socketPair = UnixDomainSocket::createPairedSocket();
    ASSERT_GE(socketPair.first.get(), 0);
    udsSender.bind(std::move(socketPair.first));

    ASSERT_GE(socketPair.second.get(), 0);
    udsReceiver.bind(std::move(socketPair.second));
  }

  // send to socket
  std::string message("hello socket!");
  const size_t msgSizeIncludingTerminatingNull = message.size() + 1;
  Message::Payload payload;
  {
    payload.data.resize(msgSizeIncludingTerminatingNull);
    payload.fds.resize(1);
    std::copy(message.c_str(),
              message.c_str() + msgSizeIncludingTerminatingNull,
              payload.data.begin());
    payload.fds[0] = shmFd.get();
  }
  Message myMessage;
  myMessage.setHeader(payload.data.size(), payload.fds.size());
  myMessage.setPayload(payload);

  ASSERT_TRUE(udsSender.send(myMessage) == 0)
      << "send file descriptors and message failed (" << strerror(errno) << ")";

  // receive from socket
  Message receivedMessage;
  ASSERT_TRUE(udsReceiver.recv(&receivedMessage) == 0)
      << "receive message failed (" << strerror(errno) << ")";
  Message::Payload receivedPayload = receivedMessage.payload();

  // 4. show and verify test data
  if (receivedPayload.fds[0] == -1) {
    EXPECT_TRUE("no available file descriptor");
  } else {
    int fd_(receivedPayload.fds[0]);
    std::unique_ptr<int, std::function<void(int*)>> received_data(
        reinterpret_cast<int*>(
            mmap(0, TEST_DATA.size(), MEMORY_PROT_RW, MAP_SHARED, fd_, 0)),
        [&TEST_DATA](int* ptr) { munmap(ptr, TEST_DATA.size()); });

    CAM_ULOGMD("received data from file descriptor: ");
    bool isValidTestData = true;
    for (int i = 0; i < TEST_DATA.size(); ++i) {
      EXPECT_TRUE(received_data.get()[i] == TEST_DATA[i])
          << "invalid received data (" << received_data.get()[i] << ")";
      isValidTestData = false;
      CAM_ULOGMD("%d ", received_data.get()[i]);
    }

    CAM_ULOGMD("received message: %s", receivedPayload.data.data());

    EXPECT_TRUE(message.compare(reinterpret_cast<const char*>(
                    receivedPayload.data.data())) == 0)
        << "the received message is not the same.";
  }
}

}  // namespace testing
}  // namespace NSCam
