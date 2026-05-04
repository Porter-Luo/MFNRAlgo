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
 * MediaTek Inc. (C) 2010. All rights reserved.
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

#define LOG_TAG "imgstream-SceneManager"

#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "IDeviceEnumerator.h"
#include "ImgS-LogTool.h"
#include "ImgS-MyLogs.h"
#include "ImgS-Trace.h"
#include "PipeControl.h"
#include "PipeFactory.h"
#include "SceneControl.h"
#include "SceneManager.h"

namespace NSCam {
namespace NSImgStream {

/******************************************************************************
 *
 ******************************************************************************/
int64_t determineDiffTimespecInNs(const timespec& e, const timespec& s) {
  return ((int64_t)e.tv_sec  - (int64_t)s.tv_sec) * 1000000000L
       + ((int64_t)e.tv_nsec - (int64_t)s.tv_nsec);
}

/******************************************************************************
 *
 ******************************************************************************/
static auto toString(const SceneDebugInfo& o) -> std::string {
  std::ostringstream oss;
  oss << "{";

  oss << " streamOn("
      << convertToFormattedLogTime(o.ts[SceneDebugInfo::TS_STREAMON_START])
      << '+'
      << (determineDiffTimespecInNs(
              o.ts[SceneDebugInfo::TS_STREAMON_END],
              o.ts[SceneDebugInfo::TS_STREAMON_START]) / 1000)
      << "us)";

  oss << " streamOff("
      << convertToFormattedLogTime(o.ts[SceneDebugInfo::TS_STREAMOFF_START])
      << '+'
      << (determineDiffTimespecInNs(
              o.ts[SceneDebugInfo::TS_STREAMOFF_END],
              o.ts[SceneDebugInfo::TS_STREAMOFF_START]) / 1000)
      << "us)";

  oss << " }";
  return oss.str();
}

/******************************************************************************
 *
 ******************************************************************************/
void
SceneManager::
dumpState(NSCam::IPrinter* printer) const {
  // Scenes
  {
    auto scenes = [this]() {
      std::lock_guard<std::mutex> _l(mScenesLock);
      return mScenes;
    }();
    for (auto const& item : scenes) {
      auto scene = item.second;
      if (!scene)
        continue;
      scene->dumpState(printer);
      printer->printLine("");
    }
  }
  // SceneDebugInfo
  {
    auto map = [this]() {
      std::lock_guard<std::mutex> _l(mSceneDebugInfoLock);
      return mSceneDebugInfo;
    }();
    for (auto const& item : map) {
      printer->printFormatLine("Scene:\'%s\' %s",
          item.first.c_str(), toString(*item.second).c_str());
      printer->printLine("");
    }
  }

  mEnumerator.dumpState(printer);

  // Pipes
  {
    auto pipes = [this]() {
      std::lock_guard<std::mutex> _l(mPipeMapLock);
      return mPipeMap;
    }();
    printer->printLine("");
    for (auto const& item : pipes) {
      if (auto pipe = item.second) {
        pipe->dumpState(printer);
        printer->printLine("");
      }
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
SceneManager::SceneManager()
    : mEnumerator(IDeviceEnumerator::instance()) {}

/******************************************************************************
 *
 ******************************************************************************/
int SceneManager::init() {
  IMGS_TRACE_NAME(I_INIT, "SceneManager::init");
  MY_LOGE_IF(!mScenes.empty(), "there're still %zu scenes!", mScenes.size());
  MY_LOGI("+ SceneManager::init");
  CpuTimeProfiler ctpf(true);

  auto& pipeFactory = PipeFactory::Instance();
  const std::vector<std::string> names = pipeFactory.GetList();
  for (auto& name : names) {
    IMGS_TRACE_FMT_NAME(I_INIT, "pipe: %s", name.c_str());
    auto pipe = pipeFactory.Create(name, *this);
    MY_LOGF_IF(!pipe, "Bad pipe");
    int ret = pipe->init();
    if (ret) {
      return ret;
    }
    {
      std::lock_guard<std::mutex> _l(mPipeMapLock);
      mPipeMap[name] = pipe;
    }
  }
  MY_LOGI("- SceneManager::init (cputime %s ns)",
          std::to_string(ctpf.elapsedTime()).c_str());
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
void SceneManager::uninit() {
  IMGS_TRACE_NAME(I_INIT, "SceneManager::uninit");
  MY_LOGI("+ SceneManager::uninit");
  CpuTimeProfiler ctpf(true);
  {
    decltype(mPipeMap) pipes;
    {
      std::lock_guard<std::mutex> _l(mPipeMapLock);
      pipes.swap(mPipeMap);
    }
    for (auto const& pipe : pipes) {
      pipe.second->uninit();
    }
    pipes.clear();
    MY_LOGE_IF(!mScenes.empty(), "there're still %zu scenes!", mScenes.size());
  }
  MY_LOGI("- SceneManager::uninit (cputime %s ns)",
          std::to_string(ctpf.elapsedTime()).c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
auto SceneManager::getDebugInfo(const std::string& name)
    -> std::shared_ptr<SceneDebugInfo> {
  std::lock_guard<std::mutex> _l(mSceneDebugInfoLock);
  auto& info = mSceneDebugInfo[name];
  if (!info) {
    info = std::make_shared<SceneDebugInfo>();
    MY_LOGF_IF(!info, "std::make_shared<SceneDebugInfo>");
  }
  return info;
}

/******************************************************************************
 *
 ******************************************************************************/
auto SceneManager::getDevice(const std::string& name)
    -> std::shared_ptr<IMediaDevice> {
  IMGS_TRACE_FMT_NAME(I_INIT, "SceneManager::getDevice %s", name.c_str());
  MY_LOGF("Unsupported");
  return nullptr;
}

auto SceneManager::getDevice(const std::vector<std::string>& entities __unused)
    -> std::shared_ptr<IMediaDevice> {
  IMGS_TRACE_NAME(I_INIT, "SceneManager::getDevice");
  MY_LOGF("Unsupported");
  return nullptr;
}

/******************************************************************************
 *
 ******************************************************************************/
int SceneManager::addScene(
    const std::string& name,
    std::shared_ptr<IScene> scene) {
  IMGS_TRACE_NAME(I_INIT, "SceneManager::addScene");
  bool isAlreadyExisted = [&, this]() {
    std::lock_guard<std::mutex> _l(mScenesLock);
    auto ret = mScenes.try_emplace(name, scene);
    return !ret.second;
  }();
  MY_LOGE_IF(isAlreadyExisted, "Scene %s has already existed", name.c_str());
  MY_LOGI("Add scene %s to map", name.c_str());
/*
  {
    std::lock_guard<std::mutex> _l(mSceneDebugInfoLock);
    mSceneDebugInfo[name] = scene->getDebugInfo();
  }
*/
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
int SceneManager::delScene(const std::string& name) {
  std::lock_guard<std::mutex> _l(mScenesLock);
  mScenes.erase(name);
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
auto SceneManager::getScene(const std::string& name) const
    -> std::shared_ptr<IScene> {
  IMGS_TRACE_NAME(I_INIT, "SceneManager::getScene");
  {
    std::lock_guard<std::mutex> _l(mScenesLock);
    auto it = mScenes.find(name);
    if (it != mScenes.end()) {
      MY_LOGI("Get scene %s", name.c_str());
      return it->second;
    }
  }
  MY_LOGE("Not found scene %s", name.c_str());
  return nullptr;
}

};  // namespace NSImgStream
};  // namespace NSCam
