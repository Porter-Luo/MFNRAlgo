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

#define LOG_TAG "ca_test"

#include <sys/mman.h>

#include <mtkcam-core/ca/CameraAlgorithmProxy.h>
#include <mtkcam-core/ca/ICameraAlgorithm.h>
#include <mtkcam-core/ipc/UnixDomainSocket.h>
#include <mtkcam-core/ipc/utils/Process.h>
#include <mtkcam-core/ipc/IPCCommon.h>
#include <mtkcam-core/ipc/utils/Log.h>

#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/sys/FileDescriptor.h>
#include <mtkcam-interfaces/utils/sys/SharedMemory.h>
#include <mtkcam-interfaces/utils/std/TypeTraits.h>

#include <internal/ipc/tests/TestBase.h>

#include <array>
#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <ctime>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

CAM_ULOG_DECLARE_MODULE_ID(MOD_CA);

namespace NSCam {
namespace testing {

namespace {

std::condition_variable sCBCondition;
std::mutex sCBConditionLock;

void map_buffers_cb(int32_t status) {
  CAM_ULOGMD("mapBuffers callback!!! status(%d)", status);
  EXPECT_TRUE(status) << "map buffers callback failed";
  std::unique_lock<std::mutex> _l(sCBConditionLock);
  sCBCondition.notify_one();
}

void upmap_buffers_cb(int32_t status) {
  CAM_ULOGMD("upmap_buffers_cb callback!!! status(%d)", status);
  EXPECT_TRUE(status) << "map buffers callback failed";
  std::unique_lock<std::mutex> _l(sCBConditionLock);
  sCBCondition.notify_one();
}

void process_event_cb(int32_t status,
                      const NSCam::ca::CameraAlgorithmRequest& request) {
  CAM_ULOGMD("process_event_cb callback!!! status(%d)", status);
  EXPECT_TRUE(request.operation) << "request operation value is zero";
  EXPECT_TRUE(status) << "process event callback failed";
  std::unique_lock<std::mutex> _l(sCBConditionLock);
  sCBCondition.notify_one();
}

}  // anonymous namespace

/**
 * This test fixture is for testing class CATest.
 */
class CATest : public TestBase {};  // class CATest

TEST_F(CATest, CameraAlgorithm) {
  NSCam::ipc::utils::Process parentProcess(
      NSCam::ipc::utils::Process::current());

  // create a pair of connected sockets
  NSCam::ipc::SocketPair socketPair =
      NSCam::ipc::UnixDomainSocket::createPairedSocket();
  int retval = socketPair.first.get();
  ASSERT_GE(retval, 0) << "create socket pair failed: " << strerror(-retval);

  // send socket file descriptor to the child process
  const std::string filename("/vendor/bin/hw/camerahalipcserver");
  const std::vector<std::string> argv{std::to_string(socketPair.first.get())};

  // spawn a IPC server process
  parentProcess.create(
      filename, argv,
      std::vector<int>({0 /* stdin */, 1 /* stdout */, 2 /* stderr */,
                        socketPair.first.get() /* socket file descriptor */}));

  // close the socket file descriptor since the remote side owns it
  socketPair.first.reset(-1);

  // get CameraAlgorithm instance
  auto& cameraAlgorithm = NSCam::ca::CameraAlgorithmFactory::createInstance(
      NSCam::ca::CameraAlgorithmFactory::Backend::PROXY);
  {
    // test if two users get the same instance
    auto& _user = NSCam::ca::CameraAlgorithmFactory::createInstance(
        NSCam::ca::CameraAlgorithmFactory::Backend::PROXY);
    ASSERT_EQ(&cameraAlgorithm, &_user);
  }

  // bind socket file descriptor with proxy
  static_cast<NSCam::ca::CameraAlgorithmProxy&>(cameraAlgorithm)
      .bind(std::move(socketPair.second));

  // start camera algorithm proxy
  cameraAlgorithm.start();

  // enable debug mode
  NSCam::Utils::Properties::property_set("vendor.debug.cameraipc.mode", "2");
  ASSERT_EQ(NSCam::Utils::Properties::property_get_int32(
                "vendor.debug.cameraipc.mode", 0),
            toLiteral(NSCam::ipc::IPC_PLATFORM_TYPE::IPC_PLATFORM_TYPE_DUMMY));
  CAM_ULOGMD("set camera ipc mode success");

  // test flow: client writes test data, process event by proxy
  // and then check the process result
  {
    // map buffer
    const unsigned int BUFFER_ID = UINT_MAX;
    const std::array<int, 7> TEST_DATA = {1, 2, 3, 4, 5, 6, 7};
    ::NSCam::utils::sys::FileDescriptor shmFd =
        ::NSCam::utils::sys::SharedMemory::allocate(LOG_TAG, TEST_DATA.size());
    CAM_ULOGMD("allocate shared memory success");

    // write test data
    {
      std::unique_ptr<int, std::function<void(int*)>> data(
          reinterpret_cast<int*>(mmap(0, TEST_DATA.size(),
                                      (PROT_READ | PROT_WRITE), MAP_SHARED,
                                      shmFd.get(), 0)),
          [&TEST_DATA](int* ptr) { munmap(ptr, TEST_DATA.size()); });
      for (int i = 0; i < TEST_DATA.size(); ++i)
        data.get()[i] = TEST_DATA[i];
    }
    CAM_ULOGMD("write test data success");

    std::vector<NSCam::ca::CameraAlgorithmBuffer> buffers;
    {
      NSCam::ca::CameraAlgorithmBuffer::Plane plane{shmFd.get(),
                                                    TEST_DATA.size()};
      NSCam::ca::CameraAlgorithmBuffer buffer;
      buffer.id = BUFFER_ID;
      buffer.planes.push_back(std::move(plane));
      buffers.push_back(std::move(buffer));
    }
    cameraAlgorithm.mapBuffers(buffers, map_buffers_cb);
    {
      CAM_ULOGMD("+ mapBuffers");
      std::unique_lock<std::mutex> _l(sCBConditionLock);
      sCBCondition.wait(_l);
      CAM_ULOGMD("- mapBuffers");
    }

    // process event
    NSCam::ca::CameraAlgorithmRequest request{UINT_MAX, {1, 2, 3, 4, 5}};
    cameraAlgorithm.processEvent(request, process_event_cb);
    {
      CAM_ULOGMD("+ processEvent");
      std::unique_lock<std::mutex> _l(sCBConditionLock);
      sCBCondition.wait(_l);
      CAM_ULOGMD("- processEvent");
    }

    // TODO(MTK): check the result of a shared file descriptor

    // unmap buffer
    std::vector<unsigned int> bufferHandles{BUFFER_ID};
    cameraAlgorithm.unmapBuffers(bufferHandles, upmap_buffers_cb);
    {
      CAM_ULOGMD("+ unmapBuffers");
      std::unique_lock<std::mutex> _l(sCBConditionLock);
      sCBCondition.wait(_l);
      CAM_ULOGMD("- unmapBuffers");
    }

    // show test data (before and after)
    {
      std::unique_ptr<int, std::function<void(int*)>> data(
          reinterpret_cast<int*>(mmap(0, TEST_DATA.size(),
                                      (PROT_READ | PROT_WRITE), MAP_SHARED,
                                      shmFd.get(), 0)),
          [&TEST_DATA](int* ptr) { munmap(ptr, TEST_DATA.size()); });
      for (int i = 0; i < TEST_DATA.size(); ++i) {
        CAM_ULOGMD("data content[%d]: before(%d) after(%d)", i, TEST_DATA[i],
                   data.get()[i]);
      }
    }
  }

  // disable debug mode
  NSCam::Utils::Properties::property_set("vendor.debug.cameraipc.mode", "1");
  ASSERT_EQ(NSCam::Utils::Properties::property_get_int32(
                "vendor.debug.cameraipc.mode", 0),
            toLiteral(NSCam::ipc::IPC_PLATFORM_TYPE::IPC_PLATFORM_TYPE_MTK));

  // stop camera algorithm proxy
  cameraAlgorithm.stop([](int status) {
    CAM_ULOGMD("stop cameraAlgorithm!!! status(%d)", status);
  });

  // terminate child process
  ASSERT_TRUE(parentProcess.terminateAllChildProcess());
}

}  // namespace testing
}  // namespace NSCam
