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

#ifndef INCLUDE_MTKCAM_CORE_CA_ICAMERAALGORITHM_H_
#define INCLUDE_MTKCAM_CORE_CA_ICAMERAALGORITHM_H_

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace NSCam {
namespace ca {

struct CameraAlgorithmBuffer {
  unsigned int id;

  struct Plane {
    // plane file descriptor
    int fd;
    // plane length in bytes
    std::size_t size;
  };  // struct Plane

  std::vector<Plane> planes;
};  // struct CameraAlgorithmBuffer

struct CameraAlgorithmRequest {
  // size in byte
  unsigned int operation;
  // request header
  std::array<uint8_t, 512> header;

  bool operator==(const CameraAlgorithmRequest& rhs) const {
    return (this->operation == rhs.operation) && (this->header == rhs.header);
  }
};  // struct CameraAlgorithmRequest

struct CameraAlgorithmOps {
  using map_buffers_ops =
      std::function<int32_t(const std::vector<CameraAlgorithmBuffer>& buffers)>;
  map_buffers_ops map_buffers;

  using unmap_buffers_ops =
      std::function<int32_t(const std::vector<unsigned int>& ids)>;
  unmap_buffers_ops unmap_buffers;

  using process_event_ops =
      std::function<int32_t(const CameraAlgorithmRequest& request)>;
  process_event_ops process_event;
};  // class CameraAlgorithmOps

class ICameraAlgorithm {
 public:
  virtual ~ICameraAlgorithm() = default;

  // TODO(MTK): define returned error code
  virtual int start() = 0;
  using stop_cb = std::function<void(int status)>;
  virtual void stop(stop_cb cb) = 0;

  using map_buffers_cb = std::function<void(int32_t status)>;
  virtual void mapBuffers(const std::vector<CameraAlgorithmBuffer>& buffers,
                          map_buffers_cb cb) = 0;
  using unmap_buffers_cb = std::function<void(int32_t status)>;
  virtual void unmapBuffers(const std::vector<unsigned int>& ids,
                            unmap_buffers_cb cb) = 0;

  using process_event_cb =
      std::function<void(int32_t status,
                         const CameraAlgorithmRequest& request)>;
  virtual void processEvent(const CameraAlgorithmRequest& request,
                            process_event_cb cb) = 0;

 protected:
  enum class Command : uint32_t {
    FIRST_TRANSACTION = 0x00000001,
    MAP_BUFFERS = FIRST_TRANSACTION,
    UNMAP_BUFFERS,
    PROCESS_EVENT,
  };

  static std::string toString(Command cmd) {
    switch (cmd) {
      case Command::MAP_BUFFERS:
        return "mapBuffers";
      case Command::UNMAP_BUFFERS:
        return "unmapBuffers";
      case Command::PROCESS_EVENT:
        return "processEvent";
      default:
        return "unknown";
    }
  }
};  // class ICameraAlgorithm

class CameraAlgorithmFactory {
 public:
  enum class Backend {
    // lives in a child process created by the ICameraAlgorithm client's process
    PROXY,
    // lives in a process that the ICameraAlgorithm client resides in
    WRAPPER,
    // prototyping and testing only
    FAKE,
  };  // enum class Backend

  // Creates the ICameraAlgorithm instance per backend.
  // @param backend The CameraAlgorithm backend
  // @return The ICameraAlgorithm instance.
  static ICameraAlgorithm &createInstance(Backend backend);
};  // class CameraAlgorithmFactory

}  // namespace ca
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_CA_ICAMERAALGORITHM_H_
