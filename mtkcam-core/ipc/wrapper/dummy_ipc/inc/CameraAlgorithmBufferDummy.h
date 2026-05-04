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
#ifndef IPC_WRAPPER_DUMMY_IPC_INC_CAMERAALGORITHMBUFFERDUMMY_H_
#define IPC_WRAPPER_DUMMY_IPC_INC_CAMERAALGORITHMBUFFERDUMMY_H_

#include <stdint.h>
#include <array>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <queue>
#include <thread>
#include <utility>
#include <vector>

namespace NSCam {
namespace ipc {
namespace wrapper {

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
  static ICameraAlgorithm* getInstance();

  virtual ~ICameraAlgorithm() = default;

  virtual int open(const CameraAlgorithmOps& callback);
  virtual int start() = 0;
  using stop_cb = std::function<void(int status)>;
  virtual void stop(stop_cb cb) = 0;

  // TODO(MTK): for what parameters we want to pass?
  virtual void configure() = 0;

  using map_buffers_cb = std::function<void(int status)>;
  virtual void mapBuffers(const std::vector<CameraAlgorithmBuffer>& buffers,
                          map_buffers_cb cb) = 0;
  using unmap_buffers_cb = std::function<void(int status)>;
  virtual void unmapBuffers(const std::vector<unsigned int>& ids,
                            unmap_buffers_cb cb) = 0;

  using process_event_cb =
      std::function<void(int32_t status,
                         const CameraAlgorithmRequest& request)>;
  virtual void processEvent(const CameraAlgorithmRequest& request,
                            process_event_cb cb) = 0;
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
  static ICameraAlgorithm& createInstance(Backend backend);
};  // class CameraAlgorithmFactory

class CameraAlgorithmFake : public ICameraAlgorithm {
 public:
  CameraAlgorithmFake();
  virtual ~CameraAlgorithmFake();

  // register CameraAlgorithmOps implementations
  virtual int open(const CameraAlgorithmOps& callback);
  virtual int start();
  using stop_cb = std::function<void(int status)>;
  virtual void stop(stop_cb cb);

  // TODO(MTK): for what parameters we want to pass?
  virtual void configure();

  using map_buffers_cb = std::function<void(int status)>;
  virtual void mapBuffers(const std::vector<CameraAlgorithmBuffer>& buffers,
                          map_buffers_cb cb);
  using unmap_buffers_cb = std::function<void(int status)>;
  virtual void unmapBuffers(const std::vector<unsigned int>& ids,
                            unmap_buffers_cb cb);

  virtual void processEvent(const CameraAlgorithmRequest& request,
                            process_event_cb cb);

 private:
  struct MapBufferParam {
    std::vector<CameraAlgorithmBuffer> buffers;
    map_buffers_cb cb;

    MapBufferParam() {}
  };

  struct UnMapBufferParam {
    std::vector<unsigned int> ids;
    unmap_buffers_cb cb;

    UnMapBufferParam() {}
  };

  void procReqThreadLoop();
  void mapBufThreadLoop();
  void unmapBufThreadLoop();

  using ProcessEventType = std::pair<CameraAlgorithmRequest, process_event_cb>;

  bool m_Running;
  std::thread* m_pRequestThread;
  std::thread* m_pMapBufThread;
  std::thread* m_pUnMapBufThread;

  std::mutex m_ProcReqestMutex;
  std::mutex m_ProcReqestQueueMutex;
  std::condition_variable m_RequestCV;
  std::mutex m_MapBufMutex;
  std::condition_variable m_MapBufCV;
  std::mutex m_UnMapBufMutex;
  std::condition_variable m_UnMapBufCV;

  std::queue<ProcessEventType> m_RequestQ;
  std::queue<MapBufferParam> m_MapBufQ;
  std::queue<UnMapBufferParam> m_UnMapBufQ;
  CameraAlgorithmOps m_ServerCb;

  int32_t m_DbgLog;
};

}  // namespace wrapper
}  // namespace ipc
}  // namespace NSCam

#endif  // IPC_WRAPPER_DUMMY_IPC_INC_CAMERAALGORITHMBUFFERDUMMY_H_
