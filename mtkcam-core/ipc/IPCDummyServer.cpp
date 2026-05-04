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

#define LOG_TAG "IPCDummyServer"

#include <errno.h>
#include <sys/mman.h>

#include <mtkcam-core/ipc/utils/Log.h>

#include <internal/ipc/IPCDummyServer.h>

#include <functional>
#include <memory>
#include <utility>
#include <vector>

CAM_ULOG_DECLARE_MODULE_ID(MOD_IPC_BASIC);

namespace NSCam {
namespace ipc {

using ::NSCam::ca::CameraAlgorithmBuffer;
using ::NSCam::ca::CameraAlgorithmOps;
using ::NSCam::ca::CameraAlgorithmRequest;

IPCDummyServer::IPCDummyServer() {
  // TODO(MTK): add implementation
}

IPCDummyServer::~IPCDummyServer() {
  // TODO(MTK): add implementation
}

int32_t IPCDummyServer::init() {
  int32_t retval = -1;

  // TODO(MTK): add implementation

  return retval;
}

int32_t IPCDummyServer::registerBuffer(
    const std::vector<CameraAlgorithmBuffer>& buffers) {
  int32_t retval = -1;

  // TODO(MTK): test code only and must be removed
#if 1
  for (const auto& buffer : buffers) {
    SB_LOGD("buffer id(%u)", buffer.id);
    for (const auto& plane : buffer.planes) {
      std::unique_ptr<int, std::function<void(int*)>> data(
          reinterpret_cast<int*>(mmap(0, plane.size, (PROT_READ | PROT_WRITE),
                                      MAP_SHARED, plane.fd, 0)),
          [&plane](int* ptr) { munmap(ptr, plane.size); });

      SB_LOGD("plane size(%zu)", plane.size);

      CAM_ULOGM_ASSERT(data.get() != MAP_FAILED, "mmap failed(%s)",
                       strerror(errno));

      for (int i = 0; i < plane.size; ++i)
        SB_LOGD("plane content[%d]: before(%d)", i, data.get()[i]);

      // swap plane's content in reversed order
      std::size_t first = 0;
      std::size_t last = plane.size - 1;
      while (first < last) {
        std::swap(data.get()[first], data.get()[last]);
        ++first;
        --last;
      }

      for (int i = 0; i < plane.size; ++i)
        SB_LOGD("plane content[%d]: after(%d)", i, data.get()[i]);
    }
  }

  // retval = 0;
#endif

  // TODO(MTK): add implementation


  return retval;
}

int32_t IPCDummyServer::deregisterBuffer(const std::vector<unsigned int>& ids) {
  // TODO(MTK): add implementation
  (void)ids;

  int32_t retval = -1;

  // TODO(MTK): add implementation


  return retval;
}

int32_t IPCDummyServer::handleRequest(const CameraAlgorithmRequest& request) {
  // TODO(MTK): add implementation
  (void)request;

  int32_t retval = -1;

  // TODO(MTK): add implementation


  return retval;
}

CameraAlgorithmOps IPCDummyServer::getCameraAlgorithmOps() {
  return {.map_buffers = std::bind(&IPCDummyServer::registerBuffer, this,
                                   std::placeholders::_1),
          .unmap_buffers = std::bind(&IPCDummyServer::deregisterBuffer, this,
                                     std::placeholders::_1),
          .process_event = std::bind(&IPCDummyServer::handleRequest, this,
                                     std::placeholders::_1)};
}

}  // namespace ipc
}  // namespace NSCam
