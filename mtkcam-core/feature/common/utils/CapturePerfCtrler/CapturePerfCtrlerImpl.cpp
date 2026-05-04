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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#define LOG_TAG "CapturePerfCtrler"

#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-core/feature/featurePipe/CapturePerfCtrler.h>

#include <dlfcn.h>
#include <fcntl.h>
#include <mtkperf_resource.h>

#include <string>
#include <mutex>
#include <memory>
#include <vector>
#include <future>

#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/Trace.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_UTILS);

#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSCapture {

using perfLockAcqFunc = int (*)(int, int, int[], int);
using perfLockRelFunc = int (*)(int);

static int g_boost_en = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.capture.boost.en", 1);

class CapturePerfCtrlerImpl : public CapturePerfCtrler {
 public:
  CapturePerfCtrlerImpl(const char* user, uint32_t type);
  ~CapturePerfCtrlerImpl();

  bool perfBoost(uint32_t timeout_ms);
  bool perfRelease();
  bool destRelease();

 private:
  int handle_;
  uint32_t ref_cnt_;
  std::string user_;
  uint32_t type_;
  std::mutex lock_;
  std::future<int> fu;
  std::vector<int> cmd;

  perfLockAcqFunc perf_acquire_func_;
  perfLockRelFunc perf_release_func_;
};

static void loadPerfAPI(perfLockAcqFunc& lockAcq, perfLockRelFunc& lockRel) {
  static void* libHandle = NULL;
  static void* funcA = NULL;
  static void* funcR = NULL;
  const char* perfLib = "libmtkperf_client_vendor.so";

  if (libHandle == NULL) {
    libHandle = dlopen(perfLib, RTLD_NOW);

    if (libHandle == NULL) {
      MY_LOGE("dlopen fail: %s\n", dlerror());
      return;
    }
    MY_LOGD("load lib");
  }

  if (funcA == NULL) {
    funcA = dlsym(libHandle, "perf_lock_acq");

    if (funcA == NULL) {
      MY_LOGE("perfLockAcq error: %s\n", dlerror());
      dlclose(libHandle);
      libHandle = NULL;
      return;
    }
    MY_LOGD("load funcA");
  }

  if (funcR == NULL) {
    funcR = dlsym(libHandle, "perf_lock_rel");

    if (funcR == NULL) {
      MY_LOGE("perfLockRel error: %s\n", dlerror());
      dlclose(libHandle);
      libHandle = NULL;
      funcA = NULL;
      return;
    }
    MY_LOGD("load funcR");
  }

  lockAcq = reinterpret_cast<perfLockAcqFunc>(funcA);
  lockRel = reinterpret_cast<perfLockRelFunc>(funcR);

  return;
}

CapturePerfCtrlerImpl::
CapturePerfCtrlerImpl(const char* user, uint32_t type)
  : ref_cnt_(0)
  , type_(type)
  , handle_(0)
  , perf_acquire_func_(nullptr)
  , perf_release_func_(nullptr) {
  if (user != nullptr && strlen(user) != 0) {
    user_ = user;
  } else {
    user_ = "unknown";
  }
  loadPerfAPI(perf_acquire_func_, perf_release_func_);
}

bool CapturePerfCtrlerImpl::perfBoost(uint32_t timeout_ms) {
  if (g_boost_en <= 0 || perf_acquire_func_ == nullptr) {
    return false;
  }

  {
    std::lock_guard<std::mutex> lk(lock_);


    #if MTKCAM_PLATFORM == 0
      cmd = {PERF_RES_CPUFREQ_PERF_MODE, 1,
          PERF_RES_DRAM_OPP_MIN, 0,
          PERF_RES_SCHED_PREFER_IDLE_FG, 1, PERF_RES_SCHED_PREFER_IDLE_TA, 1};
      MY_LOGD("%s boost with type:%d, timeout:%u, refcnt:%u, CPU Perf Mode: 1",
          user_.c_str(), type_, timeout_ms, ref_cnt_);
    #else
      #if MTKCAM_PLATFORM == 6989
      int cpuFreqCluster0 = 2000000;
      int cpuFreqCluster1 = 1400000;
      int cpuFreqCluster2 = 2200000;
      #else
      int cpuFreqCluster0 = 2000000;
      int cpuFreqCluster1 = 2000000;
      int cpuFreqCluster2 = 2000000;
      #endif

      int forceCpuFreqCluster0 = NSCam::Utils::Properties::property_get_int32(
              "vendor.debug.camera.capturePerf.boost.cpu.freq.cluster0", 0);
      int forceCpuFreqCluster1 = NSCam::Utils::Properties::property_get_int32(
              "vendor.debug.camera.capturePerf.boost.cpu.freq.cluster1", 0);
      int forceCpuFreqCluster2 = NSCam::Utils::Properties::property_get_int32(
              "vendor.debug.camera.capturePerf.boost.cpu.freq.cluster2", 0);
      if (forceCpuFreqCluster0 != 0) {
        cpuFreqCluster0 = forceCpuFreqCluster0;
      }
      if (forceCpuFreqCluster1 != 0) {
        cpuFreqCluster1 = forceCpuFreqCluster1;
      }
      if (forceCpuFreqCluster2 != 0) {
        cpuFreqCluster2 = forceCpuFreqCluster2;
      }

      cmd = {PERF_RES_CPUFREQ_MIN_CLUSTER_0, cpuFreqCluster0,
          PERF_RES_CPUFREQ_MIN_CLUSTER_1, cpuFreqCluster1,
          PERF_RES_CPUFREQ_MIN_CLUSTER_2, cpuFreqCluster2,
          PERF_RES_DRAM_OPP_MIN, 0,
          PERF_RES_SCHED_PREFER_IDLE_FG, 1, PERF_RES_SCHED_PREFER_IDLE_TA, 1};

      MY_LOGD("%s boost with type:%d, timeout:%u, refcnt:%u, "
          "CPU frequency cluster 0/1/2: %d/%d/%d",
          user_.c_str(), type_, timeout_ms, ref_cnt_, cpuFreqCluster0,
          cpuFreqCluster1, cpuFreqCluster2);
    # endif

    ref_cnt_++;

    CAM_TRACE_BEGIN("capturePerfCtrler: boost CPU");
    fu = std::async(perf_acquire_func_, handle_, timeout_ms, cmd.data(),
        cmd.size());

    CAM_TRACE_END();
  }

  return true;
}

bool CapturePerfCtrlerImpl::perfRelease() {
  if (g_boost_en <= 0 || perf_release_func_ == nullptr) {
    return false;
  }

  {
    std::lock_guard<std::mutex> lk(lock_);
    MY_LOGD("%s release boost, refcnt:%u", user_.c_str(), ref_cnt_);

    if (ref_cnt_ == 0) {
      MY_LOGW("%s not boost", user_.c_str());
      return false;
    }

    if (fu.valid()) {
      int handle_ = fu.get();
      if (handle_ == 0) {
        MY_LOGW("%s invalid handle_", user_.c_str());
        return false;
      }
    } else {
      MY_LOGW("%s invalid future", user_.c_str());
      return false;
    }

    ref_cnt_--;
    if (ref_cnt_ == 0) {
      perf_release_func_(handle_);
      handle_ = 0;
    }
  }

  return true;
}

bool CapturePerfCtrlerImpl::destRelease() {
  if (g_boost_en <= 0 || perf_release_func_ == nullptr) {
    return false;
  }

  {
    std::lock_guard<std::mutex> lk(lock_);
    MY_LOGD("%s release boost, refcnt:%u", user_.c_str(), ref_cnt_);

    if (ref_cnt_ == 0) {
      MY_LOGW("%s not boost", user_.c_str());
      return false;
    }

    if (fu.valid()) {
      int handle_ = fu.get();
      if (handle_ == 0) {
        MY_LOGW("%s invalid handle_", user_.c_str());
        return false;
      }
    } else {
      MY_LOGW("%s invalid future", user_.c_str());
      return false;
    }

    ref_cnt_--;
    if (ref_cnt_ == 0) {
      perf_release_func_(handle_);
      handle_ = 0;
    }
  }

  return true;
}

CapturePerfCtrlerImpl::~CapturePerfCtrlerImpl() {
  MY_LOGD("dtor");
  destRelease();
  if (handle_ != 0 && perf_release_func_) {
    perf_release_func_(handle_);
  }
}

std::shared_ptr<CapturePerfCtrler> CapturePerfCtrler::createInstance(
        const char* user, uint32_t type) {
  return std::make_shared<CapturePerfCtrlerImpl>(user, type);
}

};  // namespace NSCapture
};  // namespace NSFeaturePipe
};  // namespace NSCamFeature
};  // namespace NSCam
