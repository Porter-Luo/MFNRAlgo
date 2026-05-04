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
#define LOG_TAG "IPCCameraAlgorithmDummy"

#include <CameraAlgorithmBufferDummy.h>
#include <IPCLog.h>
#include <common/include/Property.h>
#include <unistd.h>
#include <utility>
#include <vector>

namespace NSCam {
namespace ipc {
namespace wrapper {

ICameraAlgorithm& CameraAlgorithmFactory::createInstance(Backend backend) {
  return *(ICameraAlgorithm::getInstance());
}

ICameraAlgorithm* ICameraAlgorithm::getInstance() {
  static ICameraAlgorithm* pInstance = new CameraAlgorithmFake;
  return pInstance;
}

CameraAlgorithmFake::CameraAlgorithmFake()
    : m_Running(false),
      m_pRequestThread(NULL),
      m_pMapBufThread(NULL),
      m_pUnMapBufThread(NULL),
      m_DbgLog(0) {}

CameraAlgorithmFake::~CameraAlgorithmFake() {
  /*if (m_RequestThread.joinable()) {
      m_RequestThread.join();
  }
  if (m_MapBufThread.joinable()) {
      m_MapBufThread.join();
  }
  if (m_UnMapBufThread.joinable()) {
      m_UnMapBufThread.join();
  }*/
}

int CameraAlgorithmFake::open(const CameraAlgorithmOps& callback) {
  GET_PROP(IPC_DEBUG_LOG_PROPERTY, m_DbgLog, 0);
  IPC_LOGD("m_DbgLog:%d", m_DbgLog);

  m_ServerCb = callback;
  return 0;
}

int CameraAlgorithmFake::start() {
  if (m_Running) {
    return 0;
  }

  m_Running = true;

  m_pRequestThread =
      new std::thread(&CameraAlgorithmFake::procReqThreadLoop, this);
  if (m_pRequestThread == NULL) {
    IPC_LOGE("Unable to create thread for requests");
    return -1;
  }

  m_pMapBufThread =
      new std::thread(&CameraAlgorithmFake::mapBufThreadLoop, this);
  if (m_pMapBufThread == NULL) {
    IPC_LOGE("Unable to create thread for mapping buffers");
    return -1;
  }

  m_pUnMapBufThread =
      new std::thread(&CameraAlgorithmFake::unmapBufThreadLoop, this);
  if (m_pUnMapBufThread == NULL) {
    IPC_LOGE("Unable to create thread for requests");
    return -1;
  }

  return 0;
}

void CameraAlgorithmFake::stop(stop_cb cb) {
  m_Running = false;

  // Clear all elements in queue.
  while (!m_RequestQ.empty())
    m_RequestQ.pop();
  while (!m_MapBufQ.empty())
    m_MapBufQ.pop();
  while (!m_UnMapBufQ.empty())
    m_UnMapBufQ.pop();

  m_RequestCV.notify_all();
  m_MapBufCV.notify_all();
  m_UnMapBufCV.notify_all();

  usleep(500 * 1000);

  if (m_pRequestThread != NULL) {
    delete m_pRequestThread;
    m_pRequestThread = NULL;
  }
  if (m_pMapBufThread != NULL) {
    delete m_pMapBufThread;
    m_pMapBufThread = NULL;
  }
  if (m_pUnMapBufThread != NULL) {
    delete m_pUnMapBufThread;
    m_pUnMapBufThread = NULL;
  }
}

void CameraAlgorithmFake::configure() {}

void CameraAlgorithmFake::mapBuffers(
    const std::vector<CameraAlgorithmBuffer>& buffers,
    map_buffers_cb cb) {
  IPC_LOGD_IF(m_DbgLog, "# of buffers:%zu", buffers.size());

  MapBufferParam param;
  param.buffers = buffers;
  param.cb = cb;

  m_MapBufQ.push(param);
  m_MapBufCV.notify_all();
}

void CameraAlgorithmFake::unmapBuffers(const std::vector<unsigned int>& ids,
                                       unmap_buffers_cb cb) {
  UnMapBufferParam param;
  param.ids = ids;
  param.cb = cb;

  m_UnMapBufQ.push(param);
  m_UnMapBufCV.notify_all();
}

void CameraAlgorithmFake::processEvent(const CameraAlgorithmRequest& request,
                                       process_event_cb cb) {
  m_ProcReqestQueueMutex.lock();
  m_RequestQ.push(std::make_pair(request, cb));
  IPC_LOGD_IF(m_DbgLog, "after adding element, request size:%zu",
              m_RequestQ.size());
  m_ProcReqestQueueMutex.unlock();
  m_RequestCV.notify_all();
}

void CameraAlgorithmFake::procReqThreadLoop() {
  std::unique_lock<std::mutex> lock(m_ProcReqestMutex);

  IPC_LOGD_IF(m_DbgLog, "++, m_Running:%d", m_Running);

  do {
    int32_t status = 0;

    if (m_RequestQ.size() > 0) {
      IPC_LOGD_IF(m_DbgLog,
          "Got requests to send, size:%zu", m_RequestQ.size());

      m_ProcReqestQueueMutex.lock();
      ProcessEventType processEventCall = m_RequestQ.front();
      m_RequestQ.pop();
      m_ProcReqestQueueMutex.unlock();

      CameraAlgorithmRequest& request =
          (CameraAlgorithmRequest&)(processEventCall.first);
      IPC_LOGD_IF(m_DbgLog, "operation:0x%x", request.operation);
      status = m_ServerCb.process_event(processEventCall.first);
      processEventCall.second(status, processEventCall.first);
    } else {
      m_RequestCV.wait(lock);
    }
  } while (m_Running);

  IPC_LOGD_IF(m_DbgLog, "--");
}

void CameraAlgorithmFake::mapBufThreadLoop() {
  int status;
  std::unique_lock<std::mutex> lock(m_MapBufMutex);

  IPC_LOGD_IF(m_DbgLog, "++, m_Running:%d", m_Running);

  do {
    if (m_MapBufQ.size() > 0) {
      IPC_LOGD_IF(m_DbgLog, "Got buffers to map, m_Running:%d, size:%zu",
                  m_Running, m_MapBufQ.size());

      MapBufferParam param = m_MapBufQ.front();
      m_MapBufQ.pop();

      status = m_ServerCb.map_buffers(param.buffers);

      usleep(1000);
      param.cb(status);
    } else {
      m_MapBufCV.wait(lock);
    }
  } while (m_Running);

  IPC_LOGD_IF(m_DbgLog, "--");
}

void CameraAlgorithmFake::unmapBufThreadLoop() {
  int status;
  std::unique_lock<std::mutex> lock(m_UnMapBufMutex);

  IPC_LOGD_IF(m_DbgLog, "++, m_Running:%d", m_Running);

  do {
    m_UnMapBufCV.wait(lock);

    if (m_UnMapBufQ.size() > 0) {
      IPC_LOGD_IF(m_DbgLog, "Got buffers to unmap, m_Running:%d, size:%zu",
                  m_Running, m_MapBufQ.size());

      UnMapBufferParam param = m_UnMapBufQ.front();
      m_UnMapBufQ.pop();

      status = m_ServerCb.unmap_buffers(param.ids);
      param.cb(status);
    } else {
      m_UnMapBufCV.wait(lock);
    }
  } while (m_Running);

  IPC_LOGD_IF(m_DbgLog, "--");
}

}  // namespace wrapper
}  // namespace ipc
}  // namespace NSCam
