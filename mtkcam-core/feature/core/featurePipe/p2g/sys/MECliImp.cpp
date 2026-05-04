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
#include "p2g/sys/MECliImp.h"

#undef LOG_TAG
#define LOG_TAG "MECliImp"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2G_ME_PROVIDER);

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

#define MY_LOGF(fmt, arg...) \
  CAM_ULOG_FATAL(__ULOG_MODULE_ID, "[%s] " fmt, __FUNCTION__, ##arg)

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

void MEResult::print() {
  MY_LOGD("meCli: MEResult: "
           "frameNo(%u), "
           "reserved_1(imgp_%p), "
           "reserved_2(imgp_%p), "
           "reserved_3(imgp_%p), "
           "reserved_4(imgp_%p), "
           "reserved_5(imgp_%p),"
           "me_mmap(imgp_%p),"
           "me_l0_size(%dx%d)",
           frameNo,
           pReserved_1,
           pReserved_2,
           pReserved_3,
           pReserved_4,
           pReserved_5,
           pME_MMAP,
           mME_L0_Size.w,
           mME_L0_Size.h);
}

/*******************************************************************************
*
********************************************************************************/
MECliImp::MECliImp(
  const char* user, uint32_t sensorID,
  const std::function<void(MENotifyEvent)>& fpNotify)
  : mUser(user ? user : "unknwon"),
    mSensorID(sensorID), mFpNotify(fpNotify) {
  FUNC_START;

  mspMEProd = MEProd::createInstance(user, sensorID);
  if (mspMEProd) {
    MY_LOGD("meCli: user(%s:s%u) gets MEProdInst(%p)",
      mUser.c_str(), mSensorID, mspMEProd.get());
  } else {
    MY_LOGE("meCli: !!err: user(%s:s%u): MEProd == NULL",
      mUser.c_str(), mSensorID);
  }
  mLogLevel = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.meCli.loglevel", 0);
  mAcquireChk = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.meCli.acquireChk", 1);
  FUNC_END;
}

bool MECliImp::doRegister(const std::shared_ptr<MECli>& cli) {
  FUNC_START;

  bool ret = true;
  std::lock_guard<std::mutex> lock(mLock);

  ret = mspMEProd ? mspMEProd->registerMECli(cli) : false;
  if (ret) {
    mInit = true;
  }

  MY_LOGE_IF(!ret, "meCli: !!err: %s failed: MEProdInst(%p), user(%s:s%u:%p)",
      __FUNCTION__, mspMEProd.get(), cli->getUserName(),
      cli->getSensorID(), cli.get());
  FUNC_END;
  return ret;
}

bool MECliImp::doUnregister(const std::shared_ptr<MECli>& cli) {
  FUNC_START;

  bool ret = true;

  std::lock_guard<std::mutex> lock(mLock);
  if (mInit) {
    if (!cli->isMEInfosEmpty()) {
      MY_LOGE("meCli: !!err: User(%s:s%u) hasn't released all MEInfos",
        cli->getUserName(), cli->getSensorID());
      printMEInfos();
      // mk_todo: assert
      ret = false;
    }

    auto& spMEProd = this->mspMEProd;
    ret = spMEProd ? spMEProd->unregisterMECli(cli) : false;
    MY_LOGE_IF(!ret, "meCli: !!err: user(%s:s%u:%p) unregister failed: "
      "MEProd(%p), ",
      cli->getUserName(), cli->getSensorID(), cli.get(), spMEProd.get());

    spMEProd = NULL;  // early release to avoid MEProd sp being held
    mInit = false;
  }

  FUNC_END;
  return ret;
}

MEResult MECliImp::acquire() {
  FUNC_START;

  std::lock_guard<std::mutex> lock(mLock);

  bool ret = true;
  if (!mInit) {
    MY_LOGE("meCli: !!err: user(%s:s%u) hasn't inited yet",
      getUserName(), mSensorID);
    ret = false;
  }

  if (mMEInfos.size() >= MECLI_MAX_ACQUIRE_CNT) {
    MY_LOGE("meCli: !!err: user(%s:s%u) can only acquire %d times in a row, "
      "NO MORE is allowd", getUserName(), mSensorID, MECLI_MAX_ACQUIRE_CNT);
    ret = false;
  }

  MEResult res;
  if (ret) {
    MEResHolder resH;
    ret = mspMEProd ? mspMEProd->getLatestMEInfo(resH) : false;
    ret = ret && resH.isValid();
    if (ret) {
      res.pReserved_1 = getImgBuf(resH.mReserved_1);
      res.pReserved_2 = getImgBuf(resH.mReserved_2);
      res.pReserved_3 = getImgBuf(resH.mReserved_3);
      res.pReserved_4 = getImgBuf(resH.mReserved_4);
      res.pReserved_5 = getImgBuf(resH.mReserved_5);
      res.pME_MMAP = getImgBuf(resH.mME_MMAP);
      res.mME_L0_Size = resH.mME_L0_Size;
      res.timestamp = resH.mTimestamp;
      res.frameNo = resH.mFrameNo;
      res.valid = true;

      P2_CAM_TRACE_FMT_BEGIN(TRACE_ADVANCED, "MECli(%s:s%u):acq_f(%u)",
                             getUserName(), mSensorID, resH.mFrameNo);
      P2_CAM_TRACE_END(TRACE_ADVANCED);
      if (mAcquireChk) {
        resH.mTpAcquire = Clock::now();
      }
      mMEInfos.emplace_back(resH);
    } else {
      MY_LOGW("meCli: !!warn: User(%s) getLatestMEInfo fail: mspMEProd(%p), "
        "MEResHolder::valid(%d)", getUserName(), mspMEProd.get(),
        resH.isValid());
      ret = false;
    }
  }

  FUNC_END;
  return res;
}

bool MECliImp::release(const MEResult& res) {
  FUNC_START;

  std::lock_guard<std::mutex> lock(mLock);

  bool ret = true;
  if (!mInit) {
    MY_LOGE("meCli: !!err: User(%s) hasn't inited yet", getUserName());
    ret = false;
  }

  if (ret) {
    auto& l = mMEInfos;
    auto it = std::find(l.begin(), l.end(), res);
    if (it != l.end()) {
      unsigned frameNo = it->mFrameNo;
      const TimePoint tpAcquire = it->mTpAcquire;

      if (mLogLevel >= 1) {
        it->print();
      }

      mMEInfos.erase(it);

      P2_CAM_TRACE_FMT_BEGIN(TRACE_ADVANCED, "MECli(%s:s%u):rel_f(%u)",
                             getUserName(), mSensorID, frameNo);
      P2_CAM_TRACE_END(TRACE_ADVANCED);
      if (mAcquireChk) {
        const TimePoint tpNow = Clock::now();
        duration<double> timeSpanMs = duration_cast<duration<double>>
            (tpNow - tpAcquire) * 1000;
        if (timeSpanMs.count() > MECLI_MAX_ACQUIRE_TIME) {
          MY_LOGE("meCli: !!err: User(%s) holds MEInfo(frm(%u)) for "
            "OVER %d ms (%lf ms), the remaining #acquiredBuf = %zu",
            getUserName(), frameNo, MECLI_MAX_ACQUIRE_TIME,
            timeSpanMs.count(), mMEInfos.size());
        }
        if (timeSpanMs.count() > MECLI_MAX_ACQUIRE_TIME_AEE) {
          MY_LOGF("MECli(%s:s%u): holds MEInfo(frm(%u)) "
                     "for OVER %d ms (%lf ms)",
                getUserName(), mSensorID, frameNo,
                MECLI_MAX_ACQUIRE_TIME_AEE, timeSpanMs.count());
        }
      }
    } else {
      MY_LOGW("meCli: !!warn: User(%s)'s MEResult(fNo(%u)) NOT found",
        mUser.c_str(), res.frameNo);
      ret = false;
    }
  }
  FUNC_END;
  return ret;
}

void MECliImp::notify(MENotifyEvent evt) {
  FUNC_START;

  if (mFpNotify) {
    mFpNotify(evt);
  }
  FUNC_END;
}

void MECliImp::printMECliInfo() {
  FUNC_START;
  MY_LOGD("MECliInfo(user(%s:s%u:%p)", getUserName(), mSensorID, this);
  FUNC_END;
}

#define ARG(img) img.use_count(), img.get(), getImgBuf(img)

void MECliImp::printMEInfo(const MEResHolder &res) {
  MY_LOGD_IF(mLogLevel >= 1, "meCli: MEResHolder(%p) tracking: "
           "user(%s:s%u:%p): frameNo(%u), "
           "reserved_1(%ld:sp_%p/imgp_%p), "
           "reserved_2(%ld:sp_%p/imgp_%p), "
           "reserved_3(%ld:sp_%p/imgp_%p), "
           "reserved_4(%ld:sp_%p/imgp_%p), "
           "reserved_5(%ld:sp_%p/imgp_%p), "
           "me_mmap(%ld:sp_%p/imgp_%p), "
           "me_L0_Size(%ux%u)",
           &res,
           mUser.c_str(), mSensorID, this, res.mFrameNo,
           ARG(res.mReserved_1),
           ARG(res.mReserved_2),
           ARG(res.mReserved_3),
           ARG(res.mReserved_4),
           ARG(res.mReserved_5),
           ARG(res.mME_MMAP),
           res.mME_L0_Size.w, res.mME_L0_Size.h);
}

#undef ARG

void MECliImp::printMEInfos() {
  FUNC_START;

  MY_LOGD("--- User(%s:s%u)'s MEInfos: start ----", mUser.c_str(), mSensorID);
  auto& l = mMEInfos;
  for (auto it : l) {
    printMEInfo(it);
  }
  MY_LOGD("--- User(%s:s%u)'s MEInfos: end ----", mUser.c_str(), mSensorID)
  FUNC_END;
}

MECliImp::~MECliImp() {
  FUNC_START;

  mspMEProd = NULL;
  if (mInit) {
    // no calling uninit();
    MY_LOGE("meCli: !!err: user(%s:s%u) hasn't uninited yet",
      MECliImp::getUserName(), mSensorID);
  }  else {
     MY_LOGD("User(%s:s%u) gracefully destructed",
             MECliImp::getUserName(), mSensorID);
  }

  FUNC_END;
}

bool MECliImp::isMEInfosEmpty() {
  FUNC_START;
  FUNC_END;

  return mMEInfos.empty();
}

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

