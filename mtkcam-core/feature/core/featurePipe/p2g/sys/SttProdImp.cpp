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
 * MediaTek Inc. (C) 2017. All rights reserved.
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
#include <chrono>
#include <thread>
#include <memory>
#include <unordered_map>
#include "p2g/sys/SttProdImp.h"

#undef LOG_TAG
#define LOG_TAG "SttProdImp"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"

#define AEE_SUPPORT 0  // mk_todo
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2G_STT_PROVIDER);

#undef MY_LOGV
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#undef MY_LOGD
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#undef MY_LOGI
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#undef MY_LOGW
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#undef MY_LOGE
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#undef MY_LOGD_IF
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#undef MY_LOGI_IF
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#undef MY_LOGW_IF
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#undef MY_LOGE_IF
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)


#if 0
#define FUNC_START MY_LOGD("+")
#define FUNC_END MY_LOGD("-")
#else
#define FUNC_START
#define FUNC_END
#endif

using NSCam::NSCamFeature::NSFeaturePipe::P2G::SttProd;
using NSCam::NSCamFeature::NSFeaturePipe::P2G::SttProdImp;

using std::chrono::duration;
using std::chrono::duration_cast;

// === Global variables ===
static std::mutex gLock;
static std::unordered_map<unsigned, std::weak_ptr<SttProdImp>> gSttProdMap;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

static IImageBuffer* getImgBuf(const LazyImg& img) {
  return img ? img->getBufferPtr() : NULL;
}

static MINT32* getVA(const IImageBuffer *buffer, size_t plane) {
  return buffer ? reinterpret_cast<MINT32*>(buffer->getBufVA(plane)) : NULL;
}

static MINT32* getVA(const LazyImg &img, size_t plane) {
  IImageBuffer *ptr = img.get() ? img->getBufferPtr() : NULL;
  return (ptr ? getVA(ptr, plane) : NULL);
}

std::shared_ptr<SttProdImp> SttProdImp::getInstance(
  const char* user, uint32_t sensorID) {
  bool ret = true;
  if (user == NULL) {
    MY_LOGE("sttProd: !!err: User is NULL");
    ret = false;
  }

  MY_LOGD("sttProd: trying to get SttProdInst for sensor(%u)", sensorID);
  if (ret) {
    std::lock_guard<std::mutex> lock(gLock);

    std::weak_ptr<SttProdImp>& wpProd = gSttProdMap[sensorID];
    std::shared_ptr<SttProdImp> spInst = wpProd.lock();
    if (spInst == NULL) {
      spInst = std::make_shared<SttProdImp>(user, sensorID);
      gSttProdMap[sensorID] = spInst;
    }

    MY_LOGD("sttProd: spInst(%p), sID(%u)", spInst.get(), sensorID);
    return spInst;
  }
  return NULL;
}

SttProdImp::SttProdImp(const char* user, uint32_t sensorID)
  : mUser(user ? user : "unknown"),
    mSensorID(sensorID) {
  FUNC_START;

  MBOOL ret = MTRUE;

  mLogLevel = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.sttProd.loglevel", 0);

  MY_LOGD("sttProd: SttProdImp constructed: user(%s)/sID(%u)",
    mUser.c_str(), sensorID);
  FUNC_END;
}

SttProdImp::~SttProdImp() {
  FUNC_START;

  if (mSttStarted) {
    // mk_todo: assert
    MY_LOGE("sttProd: !!err: User(%s) hasn't stopStt", mUser.c_str());
    stopStt();
  }
  mUser = "";
  FUNC_END;
}

void SttProdImp::printAllSttClis() {
  FUNC_START;

  MY_LOGD("sttProd: --- print All Stt Cients: start ---");
  for (auto it : mSttClis) {
    it->printSttCliInfo();
  }
  MY_LOGD("sttProd: --- print All Stt Cients: end ---");
  FUNC_END;
}

bool SttProdImp::registerSttCli(const std::shared_ptr<SttCli>& cli) {
  FUNC_START;

  std::lock_guard<std::mutex> lock(mLock);

  bool ret = (mSttStarted && cli != NULL);

  if (ret) {
    auto& l = mSttClis;
    auto it = std::find(l.begin(), l.end(), cli);
    if (it == l.end()) {
      mSttClis.emplace_back(cli);
      MY_LOGD("sttProd: user(%s:%p) is registered",
        cli->getUserName(), cli.get());
      if (mLogLevel) printAllSttClis();
    } else {
      MY_LOGW("sttProd: !!warn: SttCli(%s:%p) has already registered",
        cli->getUserName(), cli.get());
    }
  } else {
    MY_LOGW("sttProd: !!warn: SttStart(%d), cli(%p)",
      mSttStarted, cli.get());
  }

  FUNC_END;
  return ret;
}

bool SttProdImp::unregisterSttCli(const std::shared_ptr<SttCli>& cli) {
  FUNC_START;

  std::lock_guard<std::mutex> lock(mLock);

  bool ret = (cli != NULL);  // no need to use SttStart to filter

  if (ret) {
    auto& l = mSttClis;
    auto it = std::find(l.begin(), l.end(), cli);
    if (it != l.end()) {
      MY_LOGD("sttProd: User(%s:%p) is unregistered",
        cli->getUserName(), cli.get());
      l.erase(it);
      ret = true;
    } else {
      MY_LOGW("sttProd: !!warn: SttCli(%s:%p) NOT found",
        cli->getUserName(), cli.get());
    }
  }

  FUNC_END;
  return ret;
}

const char* SttProdImp::getUserName() {
  return mUser.c_str();
}

bool SttProdImp::startStt() {
  FUNC_START;

  std::lock_guard<std::mutex> lock(mLock);

  bool ret = true;
  if (mSttStarted) {
    MY_LOGW("sttProd: already started Stt (%s:ptr_%p)",
      mUser.c_str(), this);
  } else {
    MY_LOGD("sttProd: user(%s:ptr_%p) startStt ok", mUser.c_str(), this);

    mSttStarted = true;
  }

  FUNC_END;
  return mSttStarted;
}

bool SttProdImp::stopStt() {
  FUNC_START;

  mSttStarted = false;  // set false to avoid registerSttCli(..) working

  bool ret = true;
  bool needWait = false;
  {
    std::lock_guard<std::mutex> lock(mLock);
    if (!mSttStarted) {
      MY_LOGW("SttProdImp: NOT yet startStt");
      ret = false;
    } else {
      // call each User's fpNotify to inform release bufe
      for (auto& cli : mSttClis) {
        if (cli) {
          const TimePoint tpStart = Clock::now();
          cli->notify(STT_NOTIFY_WAIT_FINISH);
          const TimePoint tpEnd = Clock::now();
          duration<double> timeSpanMs = duration_cast<duration<double>>
              (tpEnd - tpStart) * 1000;
          if (timeSpanMs.count() >
                static_cast<double>(STTCLI_MAX_WAIT_NOTIFY_TIME)) {
            MY_LOGE("sttCli: !!err: User(%s)'s process fpNotify > %d ms "
                    "(%lf ms) TOO LONG!!",
              getUserName(), STTCLI_MAX_WAIT_NOTIFY_TIME, timeSpanMs.count());
          }
          if (!needWait) {
            needWait = !cli->isSttInfosEmpty();
          }
        }
      }
    }
  }

  if (needWait) {
    size_t numSttClis = mSttClis.size();
    uint32_t totalWaitTimeMs = numSttClis * STTCLI_MAX_WAIT_RELEASE_TIME;
    MY_LOGD_IF(mLogLevel >= 1, "sttProd: wait %dms for users to release buf",
      totalWaitTimeMs);
    std::this_thread::sleep_for(std::chrono::milliseconds(totalWaitTimeMs));
    {
      std::lock_guard<std::mutex> lock(mLock);
      for (auto& cli : mSttClis) {
        if (!cli->isSttInfosEmpty()) {
          MY_LOGE("sttProd: !!err: User(%s) uses SttInfo TOO LONG",
            cli->getUserName());
          // mk_todo: to assert
          cli->printSttInfos();
          if (ret) ret = false;
        }
      }
    }
  }

  {
    if (!mSttClis.empty()) {
      size_t numSttClis = mSttClis.size();
      uint32_t totalWaitTimeMs = numSttClis * STTCLI_MAX_WAIT_UNREGISTER_TIME;
      MY_LOGD_IF(mLogLevel >= 1, "sttProd: wait %dms for Stt users "
        "to unregister", totalWaitTimeMs);
      std::this_thread::sleep_for(std::chrono::milliseconds(totalWaitTimeMs));
      std::lock_guard<std::mutex> lock(mLock);

      for (auto& cli : mSttClis) {
        MY_LOGE("sttCli: !!err: SttCli(%s)'s hasn't unregistered, TOO SLOW",
          getUserName());
        cli->printSttCliInfo();
      }
      MY_LOGE("sttCli: !!err: force to clear all SttClis");
      mSttClis.clear();
    }
  }

  FUNC_END;
  return ret;
}

static bool isValid(const SttResHolder &res) {
  return res.mFrameNo ? true : false;
}

void SttProdImp::printSttInfo(const SttResHolder &res) {
  MY_LOGD_IF(mLogLevel >= 1, "SttProdImp: SttResHolder(%p) tracking: "
           "User(%s), frameNo(%u), "
           "trawStt(%ld:sp_%p/imgp_%p)",
           &res,
           mUser.c_str(), res.mFrameNo,
           res.mTrawStt.use_count(), res.mTrawStt.get(),
             getImgBuf(res.mTrawStt));
}

void SttProdImp::printAllSttInfos() {
  FUNC_START;
  MY_LOGD("sttProd:: --- %s: start ---", __FUNCTION__);
  for (auto it : mSttClis) {
    it->printSttInfos();
  }
  MY_LOGD("--- sttProd: %s: end ---", __FUNCTION__);

  FUNC_END;
}

bool SttProdImp::pushSttInfo(const SttResHolder& sttRes) {
  FUNC_START;

  std::lock_guard<std::mutex> lock(mLock);

  bool ret = mSttStarted && sttRes.mFrameNo;
  if (ret) {
    mLatestSttInfo = sttRes;

    if (mLogLevel >= 1) {
      printAllSttInfos();

      MY_LOGD("sttProd: --- %s: tracking LatestStt: start ---", __FUNCTION__);
      printSttInfo(mLatestSttInfo);
      MY_LOGD("sttProd: --- %s: tracking LatestStt: end ---", __FUNCTION__);
    }
  }
  FUNC_END;
  return ret;
}

bool SttProdImp::getLatestSttInfo(SttResHolder& resH) {
  FUNC_START;

  bool ret = mSttStarted;
  if (ret) {
    std::lock_guard<std::mutex> lock(mLock);
    if ((ret = mLatestSttInfo.isValid())) {
      resH = mLatestSttInfo;
    } else {
      ret = false;
    }
  } else {
    MY_LOGW_IF(mLogLevel >= 1, "sttProd(%s): NOT started yet", mUser.c_str());
  }

  FUNC_END;

  return ret;
}

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

