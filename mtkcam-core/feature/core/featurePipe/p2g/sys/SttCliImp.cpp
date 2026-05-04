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
#include <memory>
#include "mtkcam-core/feature/utils/p2/P2Trace.h"
#include "p2g/sys/SttCliImp.h"

#undef LOG_TAG
#define LOG_TAG "SttCliImp"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2G_STT_PROVIDER);

#if defined(MK_P2G_USE_AEE)
#include <mtkcam-interfaces/utils/std/Aee.h>
#define AEE_ASSERT(fmt, arg...)                                             \
  do {                                                                      \
    char aeeStr[256];                                                       \
    if (snprintf(aeeStr, sizeof(aeeStr)-1, "AEE_ASSERT: " fmt, ##arg) > 0) { \
      NSCam::Utils::Aee::triggerAeeException(LOG_TAG, NULL, aeeStr);        \
    } else {                                                                \
      MY_LOGE("allocate buf snprintf FAIL!");                               \
    }                                                                       \
  } while (0)
#else
#define AEE_ASSERT(fmt, arg...)
#endif

#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)

#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)

#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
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

using std::chrono::duration;
using std::chrono::duration_cast;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {


static IImageBuffer* getImgBuf(const LazyImg& img) {
  return img ? img->getBufferPtr() : NULL;
}

void SttResult::print() {
  MY_LOGD("sttCli: SttResult: frameNo(%u), trawStt(imgp_%p)",
           frameNo, pTrawStt);
}

/*******************************************************************************
*
********************************************************************************/
SttCliImp::SttCliImp(
  const char* user, uint32_t sensorID,
  const std::function<void(eSttNotifyEvt)>& fpNotify)
  : mUser(user ? user : "unknwon"),
    mSensorID(sensorID), mFpNotify(fpNotify) {
  FUNC_START;

  mspSttProd = SttProd::createInstance(user, sensorID);
  if (mspSttProd) {
    MY_LOGD("sttCli: user(%s:s%u) gets MEProdInst(%p)",
      mUser.c_str(), mSensorID, mspSttProd.get());
  } else {
    MY_LOGE("sttCli: !!err: user(%s:s%u): MEProd == NULL",
      mUser.c_str(), mSensorID);
  }
  mLogLevel = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.sttCli.loglevel", 0);
  mAcquireChk = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.sttCli.acquireChk", 1);
  FUNC_END;
}

bool SttCliImp::doRegister(const std::shared_ptr<SttCli>& cli) {
  FUNC_START;

  bool ret = true;
  std::lock_guard<std::mutex> lock(mLock);

  ret = mspSttProd ? mspSttProd->registerSttCli(cli) : false;
  if (ret) {
    mInit = true;
  }

  MY_LOGE_IF(!ret, "sttCli: !!err: %s failed: MEProdInst(%p), user(%s:s%u:%p)",
      __FUNCTION__, mspSttProd.get(), cli->getUserName(),
      cli->getSensorID(), cli.get());
  return ret;
}

bool SttCliImp::doUnregister(const std::shared_ptr<SttCli>& cli) {
  FUNC_START;

  bool ret = true;

  std::lock_guard<std::mutex> lock(mLock);
  if (mInit) {
    if (!cli->isSttInfosEmpty()) {
      MY_LOGE("sttCli: !!err: User(%s:s%u) hasn't released all MEInfos",
        cli->getUserName(), cli->getSensorID());
      printSttInfos();
      // mk_todo: assert
      ret = false;
    }

    auto& spSttProd = this->mspSttProd;
    ret = spSttProd ? spSttProd->unregisterSttCli(cli) : false;
    MY_LOGE_IF(!ret, "sttCli: !!err: user(%s:s%u:%p) unregister failed: "
      "MEProd(%p), ",
      cli->getUserName(), cli->getSensorID(), cli.get(), spSttProd.get());

    spSttProd = NULL;  // early release to avoid SttProd sp being held
    mInit = false;
  }

  FUNC_END;
  return ret;
}

SttResult SttCliImp::acquire() {
  FUNC_START;

  std::lock_guard<std::mutex> lock(mLock);

  bool ret = true;
  if (!mInit) {
    MY_LOGE("sttCli: !!err: user(%s:s%u) hasn't inited yet",
      getUserName(), mSensorID);
    ret = false;
  }

  if (mSttInfos.size() >= STTCLI_MAX_ACQUIRE_CNT) {
    MY_LOGE("sttCli: !!err: user(%s:s%u) can only acquire %d times in a row, "
      "NO MORE is allowd", getUserName(), mSensorID, STTCLI_MAX_ACQUIRE_CNT);
    ret = false;
  }

  SttResult res;
  if (ret) {
    SttResHolder resH;
    ret = mspSttProd ? mspSttProd->getLatestSttInfo(resH) : false;
    ret = ret && resH.isValid();
    if (ret) {
      res.pTrawStt = getImgBuf(resH.mTrawStt);
      res.timestamp = resH.mTimestamp;
      res.frameNo = resH.mFrameNo;
      res.valid = true;

      P2_CAM_TRACE_FMT_BEGIN(TRACE_ADVANCED, "SttCli(%s:s%u):acq_f(%u)",
                             getUserName(), mSensorID, resH.mFrameNo);
      P2_CAM_TRACE_END(TRACE_ADVANCED);
      if (mAcquireChk) {
        resH.mTpAcquire = Clock::now();
      }
      mSttInfos.emplace_back(resH);
    } else {
      MY_LOGW("sttCli: !!warn: User(%s) getLatestSttInfo fail: mspSttProd(%p), "
        "SttResHolder::valid(%d)", getUserName(), mspSttProd.get(),
        resH.isValid());
      ret = false;
    }
  }

  FUNC_END;
  return res;
}

bool SttCliImp::release(const SttResult& res) {
  FUNC_START;

  std::lock_guard<std::mutex> lock(mLock);

  bool ret = true;
  if (!mInit) {
    MY_LOGE("sttCli: !!err: User(%s) hasn't inited yet", getUserName());
    ret = false;
  }

  if (ret) {
    auto& l = mSttInfos;
    auto it = std::find(l.begin(), l.end(), res);
    if (it != l.end()) {
      unsigned frameNo = it->mFrameNo;
      const TimePoint tpAcquire = it->mTpAcquire;

      if (mLogLevel >= 1) {
        it->print();
      }

      mSttInfos.erase(it);

      P2_CAM_TRACE_FMT_BEGIN(TRACE_ADVANCED, "SttCli(%s:s%u):rel_f(%u)",
                             getUserName(), mSensorID, frameNo);
      P2_CAM_TRACE_END(TRACE_ADVANCED);
      if (mAcquireChk) {
        const TimePoint tpNow = Clock::now();
        duration<double> timeSpanMs = duration_cast<duration<double>>
            (tpNow - tpAcquire) * 1000;
        if (timeSpanMs.count() > STTCLI_MAX_ACQUIRE_TIME) {
          MY_LOGE("sttCli: !!err: User(%s) holds SttInfo(frm(%u)) for "
            "OVER %d ms (%lf ms), the remaining #acquiredBuf = %zu",
            getUserName(), frameNo, STTCLI_MAX_ACQUIRE_TIME,
            timeSpanMs.count(), mSttInfos.size());
        }
        if (timeSpanMs.count() > STTCLI_MAX_ACQUIRE_TIME_AEE) {
          AEE_ASSERT("SttCli(%s:s%u): holds SttInfo(frm(%u)) "
                     "for OVER %d ms (%lf ms)",
                getUserName(), mSensorID, frameNo,
                STTCLI_MAX_ACQUIRE_TIME_AEE, timeSpanMs.count());
        }
      }
    } else {
      MY_LOGW_IF(mLogLevel >= 1, "sttCli: !!warn: User(%s)'s "
        "SttResult(fNo(%u)) NOT found", mUser.c_str(), res.frameNo);
      ret = false;
    }
  }
  FUNC_END;
  return ret;
}

void SttCliImp::notify(eSttNotifyEvt evt) {
  FUNC_START;

  if (mFpNotify) {
    mFpNotify(evt);
  }
  FUNC_END;
}

void SttCliImp::printSttCliInfo() {
  FUNC_START;
  MY_LOGD("SttCliInfo(user(%s:s%u:%p)", getUserName(), mSensorID, this);
  FUNC_END;
}

void SttCliImp::printSttInfo(const SttResHolder &res) {
  MY_LOGD_IF(mLogLevel >= 1, "sttCli: SttResHolder(%p) tracking: "
           "user(%s:s%u:%p): frameNo(%u), "
           "trawStt(%ld:sp_%p/imgp_%p)",
           &res,
           mUser.c_str(), mSensorID, this, res.mFrameNo,
           res.mTrawStt.use_count(), res.mTrawStt.get(),
             getImgBuf(res.mTrawStt));
}

void SttCliImp::printSttInfos() {
  FUNC_START;

  MY_LOGD("--- User(%s:s%u)'s SttInfos: start ----", mUser.c_str(), mSensorID);
  auto& l = mSttInfos;
  for (auto it : l) {
    printSttInfo(it);
  }
  MY_LOGD("--- User(%s:s%u)'s SttInfos: end ----", mUser.c_str(), mSensorID)
  FUNC_END;
}

SttCliImp::~SttCliImp() {
  FUNC_START;

  mspSttProd = NULL;
  if (mInit) {
    // no calling uninit();
    MY_LOGE("sttCli: !!err: user(%s:s%u) hasn't uninited yet",
      SttCliImp::getUserName(), mSensorID);
  }  else {
     MY_LOGD("User(%s:s%u) gracefully destructed",
             SttCliImp::getUserName(), mSensorID);
  }

  FUNC_END;
}

bool SttCliImp::isSttInfosEmpty() {
  FUNC_START;
  FUNC_END;

  return mSttInfos.empty();
}

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

