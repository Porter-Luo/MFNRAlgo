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
 * MediaTek Inc. (C) 2023. All rights reserved.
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

#define LOG_TAG "BASIC_THREAD"
#define CAM_ULOG_MODULE_ID "MOD_ULOG"

#include "mtkcam-core/aaa/aaahal/source/test/basicFunction.h"
#include <chrono>
#include <vector>
#include <memory>
#include <string>
#include "gtest/gtest.h"
#include "common/include/3a_hal_log.h"
#include "mtkcam-halif/device/1.x/IMtkcamDevice.h"
#include "mtkcam-halif/provider/1.x/IMtkcamProvider.h"
#include "mtkcam-core/aaa/aaahal/source/Hal3AFlowCtrl/v1.0/IHal3AFlowCtrlImp.h"

using mcam::IMtkcamProvider;

namespace mtk {
namespace hal3a {

basicThread::basicThread(const std::string thread_name) :
  m_thread_name(thread_name),
  m_rand_seed(0),
  m_program_running(true) {
  mThread = std::thread([&] () {
    HAL_LLD1("thread %s is created", m_thread_name.c_str());
    m_rand_seed =
      time(NULL) ^ std::hash<std::thread::id>{}(std::this_thread::get_id());
    while (true) {
      {
        std::unique_lock<std::mutex> lock(m_lock);
        mCV.wait(lock, [&]() {
          return !m_program_running || !m_task_queue.empty();
        });
      }

      if (!m_program_running) break;

      uint64_t delayed_time = m_task_queue.front();
      m_task_queue.pop_front();
      std::this_thread::sleep_for(std::chrono::microseconds(delayed_time));
      execute();
    }
  });
}

basicThread::~basicThread() {
  {
    std::lock_guard<std::mutex> lock(m_lock);
    m_program_running = false;
  }
  mCV.notify_one();

  if (mThread.joinable()) {
    mThread.join();
    HAL_LLD1("thread %s is closed", m_thread_name.c_str());
  }
}

void basicThread::pushTask(uint64_t delayed_time) {
  {
    std::lock_guard<std::mutex> lock(m_lock);
    m_task_queue.push_back(delayed_time);
  }
  mCV.notify_one();
}

void basicThread::clearTask() {
  {
    std::lock_guard<std::mutex> lock(m_lock);
    m_task_queue.clear();
  }
  mCV.notify_one();
}

std::vector<int32_t> _getMultiCamId() {
  IProviderCreationParams params;
  auto deviceProvider = getMtkcamProviderInstance(&params);
  std::vector<int32_t> camIds;
  if (deviceProvider) {
    std::vector<int32_t> deviceIdList;
    auto ret = deviceProvider->getCameraIdList(deviceIdList);
    if (!(ret == 0 && deviceIdList.size() > 0))
      HAL_LLE0("deviceIdList is not available, ret=%d\n", ret);

    int32_t cameraId = deviceIdList[0];
    std::shared_ptr<mcam::IMtkcamDevice> device;
    if (deviceProvider->getDeviceInterface(cameraId, device) != 0) return {};

    NSCam::IMetadata staticMeta;
    device->getCameraCharacteristics(staticMeta);
    auto entry = staticMeta.entryFor(MTK_LOGICAL_MULTI_CAMERA_PHYSICAL_IDS);

    for (uint32_t index = 0; index < entry.count(); ++index) {
      auto camID_char = entry.itemAt(index, NSCam::Type2Type<MUINT8>());
      if (camID_char) {
        camIds.emplace_back(camID_char - '0');
        HAL_LLD0("get CamId %d", camIds.back());
      }
    }
    if (entry.count() == 0) {
      camIds.emplace_back(cameraId);
      HAL_LLD0("entry.count=%d, get CamId %d", entry.count(), camIds.back());
    }
  } else {
    HAL_LLE1("deviceProvider is null");
  }
  return camIds;
}

const std::vector<int32_t>& getMultiCamId() {
  static std::vector<int32_t> camIds = _getMultiCamId();
  return camIds;
}

}  // namespace hal3a
}  // namespace mtk
