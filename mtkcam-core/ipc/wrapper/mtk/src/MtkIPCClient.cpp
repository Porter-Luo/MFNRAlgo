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
#define LOG_TAG "MtkIPCClient"
#include <IPCLog.h>
#include <MtkIPCClient.h>
#include <assert.h>
#include <common/include/Property.h>
#include <memory>
#include <utility>
#include <vector>

namespace NSCam {
namespace ipc {
namespace wrapper {

MtkIPCClient::MtkIPCClient()
    : m_Inited(false),
#ifdef USE_FAKE_MTK_IPC
      m_pIPC(CameraAlgorithmFactory::createInstance(
          CameraAlgorithmFactory::Backend::WRAPPER)),
#else
      m_pIPC(CameraAlgorithmFactory::createInstance(
          CameraAlgorithmFactory::Backend::PROXY)),
#endif
      m_DbgLog(0) {
}

MtkIPCClient::~MtkIPCClient() {
  m_pIPC.stop(NULL);
}

int32_t MtkIPCClient::init(int i4SensorOpenIndex) {
  std::lock_guard<std::mutex> lock(m_Lock);

  GET_PROP(IPC_DEBUG_LOG_PROPERTY, m_DbgLog, 0);
  IPC_LOGD("m_DbgLog:%d", m_DbgLog);

  if (m_Inited)
    return 0;

#if 0  // USE_FAKE_MTK_IPC
  // create a pair of connected sockets
  NSCam::ipc::SocketPair socketPair =
    NSCam::ipc::UnixDomainSocket::createPairedSocket();

  int retval = socketPair.first.get();

  IPC_LOGA(retval >= 0,
      "create socket pair failed: %s", strerror(-retval));

  // bind socket file descriptor with proxy

  static_cast<NSCam::ca::CameraAlgorithmProxy*>(
      m_pIPC.bind(std::move(socketPair.second));
#endif

#ifndef USE_FAKE_MTK_IPC
    // m_pIPC.start();
#endif

  m_Inited = true;
  return 0;
}

int32_t MtkIPCClient::createServerInstance(uint32_t sensorIdx,
                                           IPC_USER user,
                                           int32_t handle,
                                           uint32_t group) {
  int32_t ret = 0;
  uint32_t ipc_cmd = 0;
  CameraAlgorithmRequest request;
  IPCHeader header;
  uint32_t ipcCmd = 0;
  IPC_RUNNER_MAP_KEY key;

  IPC_LOGD_IF(
      m_DbgLog,
      "Creating server instance, sensorIdx:%u, user:%d, handle:%d, group:%d",
      sensorIdx, user, handle, group);

  GEN_IPC_CMD(0, IPC_CMD_CREATE_INSTANCE, ipcCmd);

  m_Lock.lock();
  key.set(sensorIdx, user, group);
  if (m_RunnerMap.find(key) == m_RunnerMap.end()) {
    m_RunnerMap[key] = std::make_unique<Runner>(sensorIdx, user, group);
  }
  m_Lock.unlock();

  m_RunnerMap[key]->lock();
  request.operation = ipcCmd;
  header.set(sensorIdx, user, handle, group);
  header.copyTo(request.header);

  m_pIPC.processEvent(request,
                      std::bind(&MtkIPCClient::processEventCb, this,
                                std::placeholders::_1, std::placeholders::_2));

  IPC_LOGD_IF(m_DbgLog, "waiting for request sync callback...");
  ret = waitRequestSyncCb(sensorIdx, user, ipcCmd, group);
  if (ret < 0) {
    // Error handling
    return -1;
  }

  return ret;
}

int32_t MtkIPCClient::destroyServerInstance(uint32_t sensorIdx,
                                            IPC_USER user,
                                            int32_t handle,
                                            uint32_t group) {
  int32_t ret = 0;
  uint32_t ipc_cmd = 0;
  CameraAlgorithmRequest request;
  IPCHeader header;
  uint32_t ipcCmd = 0;
  IPC_RUNNER_MAP_KEY key;

  IPC_LOGD_IF(
      m_DbgLog,
      "Destroy server instance, sensorIdx:%u, user:%d, handle:%d, group:%d",
      sensorIdx, user, handle, group);

  GEN_IPC_CMD(0, IPC_CMD_DESTROY_INSTANCE, ipcCmd);

  m_Lock.lock();
  key.set(sensorIdx, user, group);
  if (m_RunnerMap.find(key) == m_RunnerMap.end()) {
    m_RunnerMap[key] = std::make_unique<Runner>(sensorIdx, user, group);
  }
  m_Lock.unlock();

  m_RunnerMap[key]->lock();
  request.operation = ipcCmd;
  header.set(sensorIdx, user, handle, group);
  header.copyTo(request.header);

  m_pIPC.processEvent(request,
                      std::bind(&MtkIPCClient::processEventCb, this,
                                std::placeholders::_1, std::placeholders::_2));

  IPC_LOGD_IF(m_DbgLog, "waiting for request sync callback...");
  ret = waitRequestSyncCb(sensorIdx, user, ipcCmd, group);
  if (ret < 0) {
    // Error handling
    return -1;
  }

  return ret;
}

int32_t MtkIPCClient::registerBuffer(uint32_t bufferFd,
                                     uint32_t& bufferHandle,
                                     uint32_t bufferSize) {
  int res = 0;
  CameraAlgorithmBuffer buf;

  std::lock_guard<std::mutex> lock(m_Lock);

  buf.id = bufferHandle;

  CameraAlgorithmBuffer::Plane plane = {static_cast<int>(bufferFd),
                                        static_cast<std::size_t>(bufferSize)};
  buf.planes.push_back(plane);

  res = _registerBuffers(buf);

  return res;
}

int32_t MtkIPCClient::registerBuffer(ShmMemInfo& shmMem) {
  int res = 0;
  CameraAlgorithmBuffer buf;

  IPC_LOGD_IF(m_DbgLog, "++");

  std::lock_guard<std::mutex> lock(m_Lock);

  buf.id = shmMem.mHandle;

  CameraAlgorithmBuffer::Plane plane = {static_cast<int>(shmMem.mFd),
                                        shmMem.mSize};
  buf.planes.push_back(plane);

  res = _registerBuffers(buf);
  if (res < 0) {
    return res;
  }

  shmMem.mHandle = buf.id;

  IPC_LOGD_IF(m_DbgLog, "--");

  return res;
}

int32_t MtkIPCClient::registerBuffer(std::vector<ShmMemInfo>& shmMems) {
  int res = 0;

  std::lock_guard<std::mutex> lock(m_Lock);
  std::vector<CameraAlgorithmBuffer> bufs;

  for (ShmMemInfo& shmMem : shmMems) {
    CameraAlgorithmBuffer buf;
    buf.id = shmMem.mHandle;

    CameraAlgorithmBuffer::Plane plane = {static_cast<int>(shmMem.mFd),
                                          shmMem.mSize};
    buf.planes.push_back(plane);
    bufs.push_back(buf);
  }
  res = _registerBuffers(bufs);

  return res;
}

int32_t MtkIPCClient::_registerBuffers(CameraAlgorithmBuffer buffer) {
  int res = 0;
  int32_t bufferHandle = 0;
  std::vector<CameraAlgorithmBuffer> buffers;

  IPC_LOGD_IF(m_DbgLog, "++");

  m_BufferRegisterDone = false;
  buffers.push_back(buffer);

  m_pIPC.mapBuffers(buffers, std::bind(&MtkIPCClient::mapBufferCb, this,
                                       std::placeholders::_1));

  IPC_LOGD_IF(m_DbgLog, "waiting for buffer registration callback...");

  res = waitMapBufferCb(bufferHandle);
  if (res < 0) {
    // Error handling
    return -1;
  }

  IPC_LOGD_IF(m_DbgLog, "--");

  return res;
}

int32_t MtkIPCClient::_registerBuffers(
    std::vector<CameraAlgorithmBuffer> buffers) {
  int res = 0;
  int32_t bufferHandle = 0;

  IPC_LOGD_IF(m_DbgLog, "++");

  m_BufferRegisterDone = false;
  m_pIPC.mapBuffers(buffers, std::bind(&MtkIPCClient::mapBufferCb, this,
                                       std::placeholders::_1));

  IPC_LOGD_IF(m_DbgLog, "waiting for buffer registration callback...");

  res = waitMapBufferCb(bufferHandle);
  if (res < 0) {
    // Error handling
    return -1;
  }

  IPC_LOGD_IF(m_DbgLog, "--");

  return res;
}

int32_t MtkIPCClient::deregisterBuffers(std::vector<ShmMemInfo> shmMems) {
  int res = 0;
  std::vector<unsigned int> handlesBuf;

  std::lock_guard<std::mutex> lock(m_Lock);

  if (shmMems.size() == 0) {
    IPC_LOGD_IF(m_DbgLog, "No buffer to release.");
    return 0;
  }

  for (ShmMemInfo shmInfo : shmMems) {
    m_BufferDeRegisterDone = false;
    handlesBuf.push_back(shmInfo.mHandle);
  }

  m_pIPC.unmapBuffers(handlesBuf, std::bind(&MtkIPCClient::unmapBufferCb, this,
                                            std::placeholders::_1));

  IPC_LOGD_IF(m_DbgLog,
              "waiting for buffer de-registration callback..., size:%zu",
              handlesBuf.size());

  res = waitUnmapBufferCb();
  if (res < 0) {
    // Error handling
    return -1;
  }

  return res;
}

int32_t MtkIPCClient::requestSync(uint32_t sensorIdx,
                                  IPC_USER user,
                                  uint32_t cmd,
                                  std::vector<int32_t> handles,
                                  uint32_t group) {
  int ret = 0;
  CameraAlgorithmRequest request;
  IPCHeader header;
  uint32_t ipcCmd = 0;
  IPC_RUNNER_MAP_KEY key;

  IPC_LOGD_IF(
      m_DbgLog, "sensorIDx:%d, user:%d, cmd:0x%x, handle num:%zu, group:%d",
      sensorIdx, static_cast<uint32_t>(user), cmd, handles.size(), group);

  m_Lock.lock();
  key.set(sensorIdx, user, group);
  if (m_RunnerMap.find(key) == m_RunnerMap.end()) {
    m_RunnerMap[key] = std::make_unique<Runner>(sensorIdx, user, group);
  }
  m_Lock.unlock();

  m_RunnerMap[key]->lock();
  GEN_IPC_CMD(cmd, IPC_CMD_NONE, ipcCmd);
  request.operation = ipcCmd;
  header.set(sensorIdx, user, handles, group);
  header.copyTo(request.header);

  m_pIPC.processEvent(request,
                      std::bind(&MtkIPCClient::processEventCb, this,
                                std::placeholders::_1, std::placeholders::_2));

  IPC_LOGD_IF(m_DbgLog, "waiting for request sync callback...");
  ret = waitRequestSyncCb(sensorIdx, user, cmd, group);
  if (ret < 0) {
    // Error handling
    return -1;
  }

  return ret;
}

int32_t MtkIPCClient::requestSync(uint32_t sensorIdx,
                                  IPC_USER user,
                                  uint32_t cmd,
                                  int32_t handle,
                                  uint32_t group) {
  int ret = 0;
  CameraAlgorithmRequest request;
  IPCHeader header;
  uint32_t ipcCmd = 0;
  IPC_RUNNER_MAP_KEY key;

  IPC_LOGD_IF(m_DbgLog, "sensorIDx:%d, user:%d, cmd:0x%x, handle:%d, group:%d",
              sensorIdx, static_cast<uint32_t>(user), cmd, handle, group);

  m_Lock.lock();
  key.set(sensorIdx, user, group);
  if (m_RunnerMap.find(key) == m_RunnerMap.end()) {
    m_RunnerMap[key] = std::make_unique<Runner>(sensorIdx, user, group);
  }
  m_Lock.unlock();

  m_RunnerMap[key]->lock();
  GEN_IPC_CMD(cmd, IPC_CMD_NONE, ipcCmd);
  request.operation = ipcCmd;
  header.set(sensorIdx, user, handle, group);
  header.copyTo(request.header);

  m_pIPC.processEvent(request,
                      std::bind(&MtkIPCClient::processEventCb, this,
                                std::placeholders::_1, std::placeholders::_2));

  IPC_LOGD_IF(m_DbgLog, "waiting for request sync callback...");
  ret = waitRequestSyncCb(sensorIdx, user, cmd, group);
  if (ret < 0) {
    // Error handling
    return -1;
  }

  return ret;
}

int32_t MtkIPCClient::waitRequestSyncCb(uint32_t sensorIdx,
                                        IPC_USER user,
                                        uint32_t cmd,
                                        uint32_t group) {
  IPC_RUNNER_MAP_KEY key;

  key.set(sensorIdx, user, group);

  int32_t ret = m_RunnerMap[key]->wait(PROCESS_EVENT_TIMEOUT_MS);
  m_RunnerMap[key]->unlock();

  if (ret < 0) {
    // Error handling
    IPC_LOGE("sensorIdx:%d, cmd:%d, group:%d, timeoutPeriod:%d, ret:%d",
             sensorIdx, cmd, group, PROCESS_EVENT_TIMEOUT_MS, ret);
    return -1;
  }

  return 0;
}

void MtkIPCClient::mapBufferCb(int status) {
  m_BufferRegisterStatus = status;
  m_BufferRegisterDone = true;
  m_CV.notify_all();
}

int32_t MtkIPCClient::waitMapBufferCb(int32_t& bufferHandle) {
  std::unique_lock<std::mutex> mLock(m_WaitBufLock);

  if (m_BufferRegisterDone == false) {
    std::cv_status status =
        m_CV.wait_for(mLock, std::chrono::milliseconds(MAP_BUFFER_TIMEOUT_MS));
    if (status == std::cv_status::timeout) {
      // Error handling
      return -1;
    }
  }

  if (m_BufferRegisterStatus < 0) {
    IPC_LOGE("Register buffer failed. status:%d",
             static_cast<int32_t>(m_BufferRegisterStatus));
    return -1;
  }

  return 0;
}

void MtkIPCClient::unmapBufferCb(int status) {
  m_BufferDeRegisterStatus = status;
  m_BufferDeRegisterDone = true;
  m_CV.notify_all();
}

int32_t MtkIPCClient::waitUnmapBufferCb() {
  std::unique_lock<std::mutex> mLock(m_WaitBufLock);

  if (m_BufferDeRegisterDone == false) {
    std::cv_status status =
        m_CV.wait_for(mLock, std::chrono::milliseconds(MAP_BUFFER_TIMEOUT_MS));
    if (status == std::cv_status::timeout) {
      // Error handling
      return -1;
    }
  }

  if (m_BufferDeRegisterStatus < 0) {
    IPC_LOGE("De-register buffer failed. status:%d",
             static_cast<int32_t>(m_BufferDeRegisterStatus));
    return -1;
  }
  return 0;
}

void MtkIPCClient::processEventCb(int32_t status,
                                  const CameraAlgorithmRequest& request) {
  IPCHeader header;
  uint32_t group;
  uint32_t user;
  int32_t sensorIdx;
  IPC_RUNNER_MAP_KEY key;

  header.copyFrom(request.header);
  header.get(sensorIdx, user, group);
  IPC_LOGD_IF(m_DbgLog, "processEventCb, [%d, %d, %d, %d, %d]", sensorIdx, user,
              request.operation, group, status);

  key.set(sensorIdx, (IPC_USER)user, group);
  m_RunnerMap[key]->notify(static_cast<uint32_t>(status));
}

}  // namespace wrapper
}  // namespace ipc
}  // namespace NSCam
