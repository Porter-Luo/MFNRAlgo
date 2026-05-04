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

#define LOG_TAG "serializer_test"

#include <sys/mman.h>

#include <internal/ca/CameraAlgorithmSerializer.h>
#include <mtkcam-core/ipc/Message.h>
#include <mtkcam-core/ipc/utils/Log.h>
#include <mtkcam-interfaces/utils/sys/FileDescriptor.h>
#include <mtkcam-interfaces/utils/sys/SharedMemory.h>

#include <internal/ipc/tests/TestBase.h>

#include <cstdint>
#include <cstdlib>
#include <ctime>
#include <memory>
#include <utility>
#include <vector>

CAM_ULOG_DECLARE_MODULE_ID(MOD_CA);

namespace NSCam {
namespace testing {

using ::NSCam::ca::CameraAlgorithmBuffer;
using ::NSCam::ca::CameraAlgorithmSerializer;
using ::NSCam::ipc::Message;
using ::NSCam::utils::sys::FileDescriptor;
using ::NSCam::utils::sys::SharedMemory;

auto mmapHelper(int fd, size_t size) {
  return std::unique_ptr<uint8_t, std::function<void(uint8_t*)>>(
      reinterpret_cast<uint8_t*>(
          mmap(0, size, (PROT_READ | PROT_WRITE), MAP_SHARED, fd, 0)),
      [size](uint8_t* ptr) { munmap(ptr, size); });
}

void writeRandomTestData(int fd, size_t size) {
  std::unique_ptr<uint8_t, std::function<void(uint8_t*)>> data(
      reinterpret_cast<uint8_t*>(
          mmap(0, size, (PROT_READ | PROT_WRITE), MAP_SHARED, fd, 0)),
      [size](uint8_t* ptr) { munmap(ptr, size); });

  // generate test data
  std::srand(std::time(nullptr));
  for (std::size_t i = 0; i < size; ++i)
    data.get()[i] = std::rand();
}

void compareContent(int srcFd, int destFd, std::size_t size) {
  auto srcData = mmapHelper(srcFd, size);
  auto destData = mmapHelper(destFd, size);

  for (std::size_t i = 0; i < size; ++i) {
    ASSERT_EQ(srcData.get()[i], destData.get()[i])
        << "mispatched srcData(" << srcData.get()[i] << ") and destData("
        << destData.get()[i] << ") at index " << i;
  }
}

/**
 * This test fixture is for testing class CameraAlgorithmSerializer.
 */
class SerializerTest : public TestBase {};  // class SerializerTest

TEST_F(SerializerTest, writeAndRead) {
  // use case: write and read CameraAlgorithmBuffer
  {
    decltype(CameraAlgorithmBuffer().id) handleID = 0;
    std::vector<CameraAlgorithmBuffer> srcBuffers, destBuffers;

    auto addCameraAlgorithmBuffer =
        [&srcBuffers, &handleID](int fd, size_t size, size_t planeCount) {
          writeRandomTestData(fd, size);
          NSCam::ca::CameraAlgorithmBuffer::Plane plane{fd, size};
          CameraAlgorithmBuffer buffer;
          buffer.id = ++handleID;
          buffer.planes.push_back(std::move(plane));
          srcBuffers.push_back(std::move(buffer));
          ASSERT_EQ(srcBuffers.size(), buffer.id);
          ASSERT_EQ(srcBuffers.back().planes.size(), planeCount);
        };

    // buffer: YUV420, 640x480, one plane
    const size_t yuvSize = 640 * 480 * 1.5;
    FileDescriptor yuvFd = SharedMemory::allocate(LOG_TAG, yuvSize);
    addCameraAlgorithmBuffer(yuvFd.get(), yuvSize, 1);

    // buffer: RAW10, 4000x3000, one plane
    const size_t raw10Size = (4000 * 3000) * 10 / 8;
    FileDescriptor raw10Fd = SharedMemory::allocate(LOG_TAG, raw10Size);
    addCameraAlgorithmBuffer(raw10Fd.get(), raw10Size, 1);

    // buffer serialization/unserialization
    Message message;
    ASSERT_EQ(CameraAlgorithmSerializer::write(srcBuffers, message), 0)
        << "write CameraAlgorithmBuffer failed";
    ASSERT_EQ(CameraAlgorithmSerializer::read(message, destBuffers), 0)
        << "read CameraAlgorithmBuffer failed";

    // bit-true validation test
    ASSERT_TRUE(srcBuffers.size() == destBuffers.size());
    for (std::size_t i = 0; i < srcBuffers.size(); ++i) {
      const auto& srcBuffer(srcBuffers[i]);
      const auto& destBuffer(destBuffers[i]);
      ASSERT_EQ(srcBuffer.id, destBuffer.id);
      ASSERT_EQ(srcBuffer.planes.size(), destBuffer.planes.size());
      for (std::size_t j = 0; j < srcBuffer.planes.size(); ++j) {
        const auto& srcPlane(srcBuffer.planes[j]);
        const auto& destPlane(destBuffer.planes[j]);
        ASSERT_EQ(srcPlane.size, destPlane.size);
        compareContent(srcPlane.fd, destPlane.fd, srcPlane.size);
      }
    }
  }

  // use case: write and read unsigned integral array
  {
    const std::vector<unsigned int> srcBufferIDs{0, 1, 2, 3, 4, 5, 6, 7};

    // buffer serialization/unserialization
    Message message;
    ASSERT_EQ(CameraAlgorithmSerializer::write(
                  srcBufferIDs.data(),
                  srcBufferIDs.size() * sizeof(srcBufferIDs[0]), message),
              0)
        << "write integral array failed";

    std::vector<unsigned int> destBufferIDs(message.dataCount() /
                                            sizeof(unsigned int));
    void* destBuffer = reinterpret_cast<void*>(destBufferIDs.data());
    ASSERT_EQ(CameraAlgorithmSerializer::read(message, destBuffer,
                                              message.dataCount()),
              0)
        << "read integral array failed";

    // bit-true validation test
    ASSERT_TRUE(srcBufferIDs == destBufferIDs);
  }

  // use case: write and read CameraAlgorithmRequest
  {
    NSCam::ca::CameraAlgorithmRequest srcRequest{UINT_MAX, {0}};

    // generate test data
    std::srand(std::time(nullptr));
    for (auto&& item : srcRequest.header)
      item = std::rand();

    // buffer serialization/unserialization
    Message message;
    ASSERT_EQ(CameraAlgorithmSerializer::write(srcRequest, message), 0)
        << "write CameraAlgorithmRequest failed";

    NSCam::ca::CameraAlgorithmRequest destRequest;
    ASSERT_EQ(CameraAlgorithmSerializer::read(message, destRequest), 0)
        << "read CameraAlgorithmRequest failed";

    // bit-true validation test
    ASSERT_TRUE(srcRequest == destRequest);
  }
}

}  // namespace testing
}  // namespace NSCam
