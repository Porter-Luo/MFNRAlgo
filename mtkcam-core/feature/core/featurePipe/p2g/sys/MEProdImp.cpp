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
#include "p2g/sys/MEProdImp.h"

#undef LOG_TAG
#define LOG_TAG "MEProdImp"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"

#define AEE_SUPPORT 0  // mk_todo
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2G_ME_PROVIDER);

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
#undef MY_LOGF
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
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

using NSCam::NSCamFeature::NSFeaturePipe::P2G::MEProd;
using NSCam::NSCamFeature::NSFeaturePipe::P2G::MEProdImp;

using std::chrono::duration;
using std::chrono::duration_cast;

// === Global variables ===
static std::mutex gLock;
static std::unordered_map<unsigned, std::weak_ptr<MEProdImp>> gMEProdMap;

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

static const char* toName(MEProdImp::Status status) {
  using Status = MEProdImp::Status;

  switch (status) {
    case Status::INIT:    return "INIT";
    case Status::START:   return "START";
    case Status::UNINIT:  return "UNINIT";
    default:              return "N/A";
  }
}

std::shared_ptr<MEProdImp> MEProdImp::getInstance(
  const char* user, uint32_t sensorID) {
  bool ret = true;
  if (user == NULL) {
    MY_LOGE("meProd: !!err: User is NULL");
    ret = false;
  }

  MY_LOGD("meProd: trying to get MEProdInst for sensor(%u)", sensorID);
  if (ret) {
    std::lock_guard<std::mutex> lock(gLock);

    std::weak_ptr<MEProdImp>& wpProd = gMEProdMap[sensorID];
    std::shared_ptr<MEProdImp> spInst = wpProd.lock();
    if (!spInst || spInst->getStatusLocked() == Status::UNINIT) {
      spInst = std::make_shared<MEProdImp>(user, sensorID);
      gMEProdMap[sensorID] = spInst;
    }

    MY_LOGD("meProd: spInst(%p), sID(%u)", spInst.get(), sensorID);
    return spInst;
  }
  return NULL;
}

MEProdImp::MEProdImp(const char* user, uint32_t sensorID)
  : mUser(user ? user : "unknown"),
    mSensorID(sensorID) {
  FUNC_START;

  MBOOL ret = MTRUE;

  mLogLevel = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.meProd.loglevel", 0);

  MY_LOGD("meProd: MEProdImp constructed: user(%s)/sID(%u)",
    mUser.c_str(), sensorID);
  FUNC_END;
}

MEProdImp::~MEProdImp() {
  FUNC_START;

  if (getStatusLocked() == Status::START) {
    // mk_todo: assert
    MY_LOGE("meProd: !!err: User(%s) hasn't stopME", mUser.c_str());
    stopME();
  }
  mUser = "";
  FUNC_END;
}

void MEProdImp::printAllMEClis() {
  FUNC_START;

  MY_LOGD("meProd: --- print All ME Cients: start ---");
  for (auto it : mMEClis) {
    it->printMECliInfo();
  }
  MY_LOGD("meProd: --- print All ME Cients: end ---");
  FUNC_END;
}

bool MEProdImp::registerMECli(const std::shared_ptr<MECli>& cli) {
  FUNC_START;

  std::lock_guard<std::mutex> lock(mLock);

  bool ret = (mStatus == Status::START && cli != NULL);

  if (ret) {
    auto& l = mMEClis;
    auto it = std::find(l.begin(), l.end(), cli);
    if (it == l.end()) {
      mMEClis.emplace_back(cli);
      MY_LOGD("meProd: user(%s:%p) is registered",
        cli->getUserName(), cli.get());
      if (mLogLevel) printAllMEClis();
    } else {
      MY_LOGW("meProd: !!warn: MECli(%s:%p) has already registered",
        cli->getUserName(), cli.get());
    }
  } else {
    MY_LOGW("meProd: !!warn: status(%s), cli(%p)",
      toName(mStatus), cli.get());
  }

  FUNC_END;
  return ret;
}

bool MEProdImp::unregisterMECli(const std::shared_ptr<MECli>& cli) {
  FUNC_START;

  std::lock_guard<std::mutex> lock(mLock);

  bool ret = (cli != NULL);  // no need to use MEStart to filter

  if (ret) {
    auto& l = mMEClis;
    auto it = std::find(l.begin(), l.end(), cli);
    if (it != l.end()) {
      MY_LOGD("meProd: User(%s:%p) is unregistered",
        cli->getUserName(), cli.get());
      l.erase(it);
      ret = true;
    } else {
      MY_LOGW("meProd: !!warn: MECli(%s:%p) NOT found",
        cli->getUserName(), cli.get());
    }
  }

  FUNC_END;
  return ret;
}

const char* MEProdImp::getUserName() {
  return mUser.c_str();
}

bool MEProdImp::startME() {
  FUNC_START;

  std::lock_guard<std::mutex> lock(mLock);

  bool ret = true;

  switch (mStatus) {
  case Status::INIT:
    MY_LOGD("meProd: user(%s:ptr_%p) startME ok", mUser.c_str(), this);
    mStatus = Status::START;
    break;
  case Status::START:
    MY_LOGW("meProd: already started (%s:ptr_%p)", mUser.c_str(), this);
    break;
  case Status::UNINIT:
    MY_LOGW("meProd: already uninit (%s:ptr_%p)", mUser.c_str(), this);
    break;
  default:
    MY_LOGF("meProd: Unknown state when startME (%s:ptr_%p)",
      mUser.c_str(), this);
    break;
  }

  FUNC_END;
  return mStatus == Status::START;
}

void MEProdImp::notifyCli(const std::shared_ptr<MECli>& cli,
                          MENotifyEvent evt) {
  FUNC_START;

  if (cli) {
    const TimePoint tpStart = Clock::now();
    cli->notify(evt);
    const TimePoint tpEnd = Clock::now();
    duration<double> timeSpanMs = duration_cast<duration<double>>
        (tpEnd - tpStart) * 1000;
    if (timeSpanMs.count() >
        static_cast<double>(MECLI_MAX_WAIT_NOTIFY_TIME)) {
      MY_LOGE("meCli: !!err: User(%s)'s process fpNotify > "
              "%d ms(%lf ms)TOO LONG!!",
              cli->getUserName(),
              MECLI_MAX_WAIT_NOTIFY_TIME,
              timeSpanMs.count());
    }
  }

  FUNC_END;
}

bool MEProdImp::stopME() {
  FUNC_START;

  bool ret = true;
  bool needWait = false;
  {
    std::lock_guard<std::mutex> lock(mLock);

    switch (mStatus) {
    case Status::INIT:
      MY_LOGW("MEProdImp: NOT yet startME");
      ret = false;
      break;
    case Status::START:
      mStatus = Status::UNINIT;

      // call each User's fpNotify to inform release bufe
      for (auto& cli : mMEClis) {
        notifyCli(cli, MENotifyEvent{.eType = ME_NOTIFY_WAIT_FINISH});
        if (cli && !needWait) {
          needWait = !cli->isMEInfosEmpty();
        }
      }

      break;
    case Status::UNINIT:
      break;
    default:
      MY_LOGF("meProd: Unknown state when stopME (%s:ptr_%p)",
        mUser.c_str(), this);
      break;
    }
  }

  if (needWait) {
    size_t numMEClis = mMEClis.size();
    uint32_t totalWaitTimeMs = numMEClis * MECLI_MAX_WAIT_RELEASE_TIME;
    MY_LOGD_IF(mLogLevel >= 1, "meProd: wait %dms for ME users to release buf",
      totalWaitTimeMs);
    std::this_thread::sleep_for(std::chrono::milliseconds(totalWaitTimeMs));
    {
      std::lock_guard<std::mutex> lock(mLock);
      for (auto& cli : mMEClis) {
        if (!cli->isMEInfosEmpty()) {
          MY_LOGE("meProd: !!err: User(%s) uses MEInfo TOO LONG",
            cli->getUserName());
          // mk_todo: to assert
          cli->printMEInfos();
          if (ret) ret = false;
        }
      }
    }
  }

  {
    if (!mMEClis.empty()) {
      size_t numMEClis = mMEClis.size();
      uint32_t totalWaitTimeMs = numMEClis * MECLI_MAX_WAIT_UNREGISTER_TIME;
      MY_LOGD_IF(mLogLevel >= 1, "meProd: wait %dms for #MEClients(%zu) "
        "to unregister", totalWaitTimeMs, numMEClis);
      std::this_thread::sleep_for(std::chrono::milliseconds(totalWaitTimeMs));
      std::lock_guard<std::mutex> lock(mLock);

      for (auto& cli : mMEClis) {
        MY_LOGE("meCli: !!err: MECli(%s)'s hasn't unregistered, TOO SLOW",
          cli->getUserName());
        cli->printMECliInfo();
      }
      MY_LOGE("meCli: !!err: force to clear all MEClis");
      mMEClis.clear();
    }
  }

  FUNC_END;
  return ret;
}

static bool isValid(const MEResHolder &res) {
  return res.mFrameNo ? true : false;
}

#define ARG(img) img.use_count(), img.get(), getImgBuf(img)

void MEProdImp::printMEInfo(const MEResHolder &res) {
  MY_LOGD_IF(mLogLevel >= 1, "MEProdImp: MEResHolder(%p) tracking: "
           "User(%s), frameNo(%u), "
           "reserved_1(%ld:sp_%p/imgp_%p), "
           "reserved_2(%ld:sp_%p/imgp_%p), "
           "reserved_3(%ld:sp_%p/imgp_%p), "
           "reserved_4(%ld:sp_%p/imgp_%p), "
           "reserved_5(%ld:sp_%p/imgp_%p), "
           "me_mmap(%ld:sp_%p/imgp_%p), "
           "me_L0_Size(%ux%u)",
           &res,
           mUser.c_str(), res.mFrameNo,
           ARG(res.mReserved_1),
           ARG(res.mReserved_2),
           ARG(res.mReserved_3),
           ARG(res.mReserved_4),
           ARG(res.mReserved_5),
           ARG(res.mME_MMAP),
           res.mME_L0_Size.w, res.mME_L0_Size.h);
}

#undef ARG

void MEProdImp::printAllMEInfos() {
  FUNC_START;
  MY_LOGD("meProd:: --- %s: start ---", __FUNCTION__);
  for (auto it : mMEClis) {
    it->printMEInfos();
  }
  MY_LOGD("--- meProd: %s: end ---", __FUNCTION__);

  FUNC_END;
}

bool MEProdImp::pushMEInfo(const MEResHolder& meRes) {
  FUNC_START;

  std::lock_guard<std::mutex> lock(mLock);

  bool ret = mStatus == Status::START;
  if (ret) {
    mLatestMEInfo = meRes;
    mPrevFrameNo = mCurrFrameNo;
    mCurrFrameNo = mLatestMEInfo.mFrameNo;

    if (mLogLevel >= 1) {
      printAllMEInfos();

      MY_LOGD("meProd: --- %s: tracking LatestME: start ---", __FUNCTION__);
      printMEInfo(mLatestMEInfo);
      MY_LOGD("meProd: --- %s: tracking LatestME: end ---", __FUNCTION__);
    }

    for (auto& cli : mMEClis) {
      notifyCli(cli, MENotifyEvent{
        .eType = ME_NOTIFY_UPDATE,
        .prevFrameNo = mPrevFrameNo,
        .currFrameNo = mCurrFrameNo,
      });
    }
  }

  FUNC_END;
  return ret;
}

bool MEProdImp::getLatestMEInfo(MEResHolder& resH) {
  FUNC_START;

  bool ret = mStatus == Status::START;
  if (ret) {
    std::lock_guard<std::mutex> lock(mLock);
    if ((ret = mLatestMEInfo.isValid())) {
      resH = mLatestMEInfo;
    } else {
      ret = false;
    }
  } else {
    MY_LOGW("meProd(%s): NOT in start state yet: %s",
      mUser.c_str(), toName(mStatus));
  }

  FUNC_END;

  return ret;
}

MEProdImp::Status MEProdImp::getStatusLocked() const {
  Status ret = Status::INIT;
  {
    std::lock_guard<std::mutex> _(mLock);
    ret = mStatus;
  }
  return ret;
}

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

