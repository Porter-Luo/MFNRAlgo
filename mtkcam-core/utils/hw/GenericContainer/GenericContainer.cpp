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
 * MediaTek Inc. (C) 2018. All rights reserved.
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

#define LOG_TAG "mtkcam-GenericContainer"

#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <unordered_map>

#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/hw/IGenericContainer.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPELINE_UTILITY);

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...) do { if (cond) { MY_LOGV(__VA_ARGS__); } }while(0)
#define MY_LOGD_IF(cond, ...) do { if (cond) { MY_LOGD(__VA_ARGS__); } }while(0)
#define MY_LOGI_IF(cond, ...) do { if (cond) { MY_LOGI(__VA_ARGS__); } }while(0)
#define MY_LOGW_IF(cond, ...) do { if (cond) { MY_LOGW(__VA_ARGS__); } }while(0)
#define MY_LOGE_IF(cond, ...) do { if (cond) { MY_LOGE(__VA_ARGS__); } }while(0)
#define MY_LOGF_IF(cond, ...) do { if (cond) { MY_LOGF(__VA_ARGS__); } }while(0)


/******************************************************************************
 *
 ******************************************************************************/
static auto getDebugLogLevel() -> int32_t {
  return NSCam::Utils::Properties::property_get_int32(
      "persist.vendor.debug.camera.GenericContainer", 0);
}
static int32_t gDebugLevel = getDebugLogLevel();

/******************************************************************************
 *
 ******************************************************************************/
namespace {
static const char kDebuggeeName[] = "NSCam::IGenericContainerManager";
class GenericContainerManagerImpl : public NSCam::IGenericContainerManager {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Definitions.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  using ContainerMapT =
      std::unordered_map<uint64_t,  // main key (timestamp, usually)
                         std::unordered_map<uint64_t,              // sub key
                                            std::shared_ptr<void>  // container
                                            >>;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Members.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  std::mutex mLock;
  ContainerMapT mMap;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  static auto toString(Key const& o) -> std::string {
    return std::to_string(o.k0) + "|" + std::to_string(o.k1);
  }

 public:  ////
  static auto make() -> std::shared_ptr<GenericContainerManagerImpl> {
    auto pInst = std::make_shared<GenericContainerManagerImpl>();
    if (__ulog_unlikely(pInst == nullptr)) {
      MY_LOGE("Bad instance");
      return nullptr;
    }

    return pInst;
  }

  virtual ~GenericContainerManagerImpl() { MY_LOGI("-"); }

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  IGenericContainerManager Interfaces.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  virtual auto lock() -> void { mLock.lock(); }

  virtual auto unlock() -> void { mLock.unlock(); }

  virtual auto queryLocked(Key const& key, std::string const& userName)
      -> std::shared_ptr<void> {
    auto const& m0 = mMap;
    auto found0 = m0.find(key.k0);
    if (found0 == m0.end()) {
      return nullptr;
    }

    auto const& m1 = (*found0).second;
    auto found1 = m1.find(key.k1);
    if (found1 == m1.end()) {
      return nullptr;
    }

    MY_LOGD_IF(gDebugLevel >= 2, "key=%s user:%s", toString(key).c_str(),
               userName.c_str());
    return found1->second;
  }

  virtual auto insertLocked(Key const& key,
                            std::shared_ptr<void> const& container,
                            std::string const& userName) -> bool {
    auto& m0 = mMap;
    auto result0 = m0.emplace(std::piecewise_construct,
                              std::forward_as_tuple(key.k0),
                              std::forward_as_tuple());
    auto& it0 = result0.first;
    MY_LOGF_IF(it0 == m0.end(), "Failed on emplace - key=%s (user:%s)",
               toString(key).c_str(), userName.c_str());

    auto& m1 = (*it0).second;
    auto result1 = m1.emplace(key.k1, container);
    auto& it1 = result1.first;
    auto& inserted1 = result1.second;
    MY_LOGF_IF(!inserted1, "The container of key=%s already exists",
               toString(key).c_str());
    MY_LOGF_IF(it1 == m1.end(),
               "The container of key=%s couldn't be inserted (user:%s)",
               toString(key).c_str(), userName.c_str());

    MY_LOGD_IF(gDebugLevel >= 2, "key=%s user:%s", toString(key).c_str(),
               userName.c_str());
    return true;
  }

  virtual auto cleanup(Key const& key) -> void {
    std::lock_guard<std::mutex> _l(mLock);
    mMap.erase(key.k0);
  }

  virtual auto dumpState() -> void {
    auto map = [this]() {
      std::lock_guard<std::mutex> _l(mLock);
      return mMap;
    }();

    MY_LOGI("The number of container map: #%zu", map.size());
    for (auto const& v0 : map) {
      std::ostringstream msg;
      msg << std::hex << "0x" << v0.first;
      for (auto const& v1 : v0.second) {
        msg << std::hex << " 0x" << v1.first;
        msg << std::dec << " use_count:" << v1.second.use_count();
        MY_LOGI("%s", msg.str().c_str());
      }
    }
  }
};
}  // namespace

/******************************************************************************
 *
 ******************************************************************************/
auto NSCam::IGenericContainerManager::get()
    -> std::shared_ptr<IGenericContainerManager> {
  static auto singleton = GenericContainerManagerImpl::make();
  return singleton;
}
