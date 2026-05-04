/*
 * Copyright (C) 2021 MediaTek Inc.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#define LOG_TAG "MtkCam/ExternalIspLoader"

#include <dlfcn.h>

#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-core/hw/external/IExternalIsp.h>

#include <memory>
#include <string>

#define LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)

CAM_ULOG_DECLARE_MODULE_ID(MOD_PHASED_OUT)

namespace NSCam {
namespace external {

// static
IExternalIsp* IExternalIsp::loadModule() {
  constexpr const char* externalIspLib = "libmtkcam_externalisp.so";
  static const std::unique_ptr<void, int(*)(void*)> handle(
      dlopen(externalIspLib, RTLD_NOW), dlclose);
  static IExternalIsp* const pInstance = []() -> IExternalIsp* {
    if (handle == nullptr) {
      LOGE("cannot load %s, please check it", externalIspLib);
      return nullptr;
    }
    return static_cast<IExternalIsp*>(dlsym(handle.get(),
                                            "externalIspInstance"));
  }();
  return pInstance;
}

// static
bool IExternalIsp::isExternalIspSupported() {
  return loadModule() != nullptr;
}

}  // namespace external
}  // namespace NSCam
