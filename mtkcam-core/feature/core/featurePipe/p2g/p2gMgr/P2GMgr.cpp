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
 * MediaTek Inc. (C) 2016. All rights reserved.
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

#include "p2gMgr/P2GMgr.h"

#include <mtkcam-interfaces/feature/mcnr/MCNRRule.h>
#include <mtkcam-interfaces/feature/mcnr/MCNRPlatform.h>
#include <mtkcam-core/feature/pputil/LogString.h>
#include <mtkcam-core/feature/pputil/PropUtil.h>
#include <mtkcam-core/feature/pputil/FormatUtil.h>
#include <mtkcam-core/feature/pputil/TimerUtil.h>
#include <mtkcam-core/feature/utils/p2/P2Trace.h>
#include <mtkcam-core/hw/imgstream/IImgStream.h>
#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>
#include <mtkcam-interfaces/utils/std/Format.h>
#include <p2g/p2gMgr/PrintQ.h>
#include <p2g/wrapper/StageUtil.h>
#include <p2g/wrapper/Wrapper.h>
#include <p2g/wrapper/ReadbackUtil.h>
#include <p2g/wrapper/WMRUtil.h>
#include <p2g/wrapper/ImgStreamCtrlMetaUtil.h>
#include <p2g/common/BufferReleaseHandler.h>

#include <algorithm>
#include <functional>
#include <memory>
#include <thread>
#include <utility>
#include <vector>
#include <list>
#include <string>
#include <type_traits>

#include "../DebugControl.h"
#define PIPE_CLASS_TAG "P2GMgr"
#define PIPE_TRACE TRACE_P2G_MGR
#include "fpipe/PipeLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2G_P2GMGR);

using NSCam::FWMVP::IFWMVPAdapter;
using NSCam::NSImgStream::IImgStream;
using NSCam::NSImgStream::IMG_PORT_ME_L0_RMVI;
using NSCam::NSImgStream::IMG_PORT_ME_L1_RMVI;
using NSCam::PPUtil::SENSOR_ID;
using NSCam::PPUtil::ClipInfo;
using NSCam::TuningUtils::IOdtUtils;
using NSCam::TuningUtils::NddData;
using NSCam::TuningUtils::eCategory;
using NSCam::TuningUtils::eModule;
using NSCam::NSImgStream::EWPE_HW_LITE;
using NSCam::NSImgStream::IMG_DIP_HW_VERSION_7S;
using NSCam::NSImgStream::IMG_DIP_HW_VERSION_7SP;
using NSCam::NSImgStream::IMG_SYS_INFO_DIPVERSION;
using NSCam::NSImgStream::IMG_SYS_INFO_WPE_TUNING;
using NSCam::NSImgStream::IMG_SYS_INFO_WPE_HW;
using NSCam::NSImgStream::IMG_SYS_INFO_TRAW_HW_SUPPORT;
using NSCam::NSImgStream::IMG_SYS_INFO_FUNCTION_SUPPORT;
using NSCam::NSImgStream::IMG_SYS_INFO_ME_HW_SUPPORT;
using NSCam::NSImgStream::IMG_TRAW_HW_DSMAP;
using NSCam::NSImgStream::IMG_FUNCTION_SECURITY;
using NSCam::NSImgStream::IMG_ME_HW_LOW_QUALITY_MMG;
using NSCam::NSImgStream::IMG_ME_HW_HIGH_QUALITY_MMG;
using NSCam::NSImgStream::IMG_ME_HW_NO_L1_BUFFER;
using NSCam::NSImgStream::IMG_SYS_INFO_KERNEL_FENCE_SUPPORT;

#define P2G_IMG3O_NO_RT_BUF_NUM (1)

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

// Instantiate static thread
BufferReleaseHandler<BufferPoolCtrl> gBufferReleaseHandler;

bool validCrop(const MRectF& rect) {
  return rect.s.w && rect.s.h;
}

bool queryWPEISupport(const EImageFormat& fmt) {
  return IImgStream::queryPortFmtSupport(NSImgStream::IMG_PORT_WPE_WPEI, fmt);
}

std::shared_ptr<IP2GMgr> IP2GMgr::createInstance(const UserID& name) {
  TRACE_FUNC_ENTER();
  MY_LOGF_IF(!name.isValid(), "invalid username");
  TRACE_FUNC_EXIT();
  return std::make_shared<P2GMgr>(name);
}

P2GMgr::P2GMgr(const UserID& user)
  : mUser(user) {
  TRACE_FUNC_ENTER();
  char propVal[PPUtil::MTK_PROPERTY_KEY_MAX] = {'\0'};
  PPUtil::property_get(KEY_PRINT_TARGET, propVal, "");
  bool needPrint = !propVal[0] || user.match(propVal);
  mPrintIO = needPrint && PPUtil::property_get_bool(KEY_PRINT_MGR,
                                              VAL_PRINT_MGR || TRACE_P2G_MGR);
  mPrintBPMap = !!PPUtil::property_get_int32(KEY_PRINT_BPMAP, VAL_PRINT_BPMAP);
  mUseFatPool = PPUtil::property_get_int32(KEY_USE_FAT_POOL, VAL_USE_FAT_POOL);
  mUsePoolCB = PPUtil::property_get_int32(KEY_USE_POOL_CB, VAL_USE_POOL_CB);
  mForcePPPool = PPUtil::property_get_int32(KEY_USE_PP_POOL, VAL_USE_PP_POOL);
  mBufferRound = PPUtil::property_get_int32(KEY_BUFFER_ROUND, VAL_BUFFER_ROUND);
  mBatchTuning = PPUtil::property_get_int32(KEY_BATCH_TUNING, VAL_BATCH_TUNING);
  mForceWpeTuning = PPUtil::property_get_int32(KEY_WPE_TUNING, VAL_WPE_TUNING);
  mForceLWpe = PPUtil::property_get_int32(KEY_LWPE, VAL_LWPE);
  mForceHwMvp = PPUtil::property_get_int32(KEY_HW_MVP, VAL_HW_MVP);
  mForceHwMM = PPUtil::property_get_int32(KEY_HW_MM, VAL_HW_MM);
  mForceHwMEL1 = PPUtil::property_get_int32(KEY_HW_MEL1, VAL_HW_MEL1);
  mForceHwMMGyro = PPUtil::property_get_int32(KEY_HW_MM_GYRO, VAL_HW_MM_GYRO);
  mForceIspVer = PPUtil::property_get_int32(KEY_ISP_VER, VAL_ISP_VER);
  mForceSecure = PPUtil::property_get_int32(KEY_SECURE, VAL_SECURE);
  mForceSeqEnq = PPUtil::property_get_int32(KEY_SEQ_ENQ, VAL_SEQ_ENQ);
  initReleaseType();
  mForceNRX = PPUtil::property_get_int32(KEY_FORCE_NRX, -1);
  mForceNRXCost = PPUtil::property_get_int32(KEY_FORCE_NRX_COST, 0);
  mForceIsoThres = PPUtil::property_get_int32(KEY_FORCE_ISO_THRES, -1);
  mForceIsoOffset = PPUtil::property_get_int32(KEY_FORCE_ISO_OFFSET, -1);
  mForcePowerMode = PPUtil::property_get_int32(KEY_FORCE_POWER_MODE, -1);
  mForceRingBuf = PPUtil::property_get_int32(KEY_FORCE_RING_BUFFER, -1);
  mForceTncCurr = PPUtil::property_get_int32(KEY_FORCE_TNC_CURR, 0);
  mForceCsmcsoN2 = PPUtil::property_get_int32(KEY_FORCE_CSMCSO_N2, 0);
  mForceGyroLatest = PPUtil::property_get_bool(KEY_FORCE_GYRO_LATEST, 0);
  mForceFWCost = PPUtil::property_get_bool(KEY_FORCE_FW_COST, 0);
  mIDIRemoval = PPUtil::property_get_bool(KEY_IDI_REMOVAL, 1);

  struct Table {
    const char* key;
    bool val;
    LogLevel::Mask level;
  } table[] = {
    { KEY_PRINT_IMGSTREAM,  VAL_PRINT_IMGSTREAM,  LogLevel::IMGSTREAM },
    { KEY_PRINT_ISPHAL,     VAL_PRINT_ISPHAL,     LogLevel::ISPHAL },
    { KEY_PRINT_FWMVP,      VAL_PRINT_FWMVP,      LogLevel::FWMVP },
    { KEY_PRINT_WMR,        VAL_PRINT_WMR,        LogLevel::WMR },
    { KEY_PRINT_GYRO,       VAL_PRINT_GYRO,       LogLevel::GYRO },
    { KEY_PRINT_FPMAPPINGINFO, VAL_PRINT_FPMAPPINGINFO,
      LogLevel::FPMAPPINGINFO },
    { KEY_PRINT_ISPMAPPINGINFO, VAL_PRINT_ISPMAPPINGINFO,
      LogLevel::ISPMAPPINGINFO },
  };
  for (const Table& t : table) {
    mLogLevel.add((needPrint && PPUtil::property_get_bool(t.key, t.val))
                      ? t.level : LogLevel::NONE);
  }
  TRACE_FUNC_EXIT();
}

P2GMgr::~P2GMgr() {
}

bool P2GMgr::init(const Config& config) {
  TRACE_FUNC_ENTER();
  bool ret = false;
  if (mState == State::NONE) {
    ret = checkName() &&
          initPlatInfo() &&
          initConfig(config) &&
          initUsage() &&
          initSwitchCache() &&
          initISPHal() &&
          initFWMVPLib() &&
          initAISegHal() &&
          initGyroMVProvider() &&
          initPool() &&
          initPoolSize() &&
          initISPMetaInfoHelper() &&
          initImgStreamCtrlMetaUtil() &&
          initP2Skip() &&
          initEngine();
    if (ret) {
      startBufferThread();
    }
    // for unit bufferpool used
    if (mReleaseType == ReleaseType::STATIC_RELEASE) {
      gBufferReleaseHandler.init();
    }
    mState = ret ? State::READY : State::FAIL;
  }
  MY_LOGF_IF(mState != State::READY, "P2GMgr init FAIL!");
  mpGSyncMonitor = std::make_shared<GSyncMonitor>(mUser.c_str(), this);
  printCATLog(mMCNRUsageMap);
  TRACE_FUNC_EXIT();
  return ret;
}

void P2GMgr::uninit() {
  TRACE_FUNC_ENTER();
  if (mState != State::NONE) {
    stopBufferThread();
    uninitEngine();
    uninitP2Skip();
    if (mConfig.mProvideME)
      mSensorContextMap.earlyReleaseMEProd();
    if (mConfig.mProvideStt)
      mSensorContextMap.earlyReleaseSttProd();
    mImg4oF0Static.mIMG4O_F0_R = NULL;
    mImg4oF0Static.mIMG4O_F0_W = NULL;
    uninitImgStreamCtrlMetaUtil();
    uninitISPMetaInfoHelper();
    uninitPool();
    uninitGyroMVProvider();
    uninitFWMVPLib();
    uninitAISegHal();
    uninitISPHal();
    mState = State::NONE;
  }
  TRACE_FUNC_EXIT();
}

void P2GMgr::earlyReleaseMEProd() {
  TRACE_FUNC_ENTER();
  mSensorContextMap.earlyReleaseMEProd();
  TRACE_FUNC_EXIT();
}

void P2GMgr::earlyReleaseSttProd() {
  TRACE_FUNC_ENTER();
  mSensorContextMap.earlyReleaseSttProd();
  TRACE_FUNC_EXIT();
}

LogLevel P2GMgr::getLogLevel() const {
  return mLogLevel;
}

unsigned P2GMgr::getNumPhase() const {
  return mUsage.mNumPhase;
}

MSize P2GMgr::getP2F0Size(const SENSOR_ID& sID) const {
  return mMCNRUsageMap.count(sID) ? mMCNRUsageMap.at(sID).mFnSizes[0]
                                  : MSize();
}
DomainTransform P2GMgr::getP2F0Trans(const SENSOR_ID& sID,
                               const MSize& inSize,
                               const MRectF& warpCrop,
                               const DomainTransform& f0Tran,
                               const MRectF& warpSrcZoomROI,
                               const MRectF& warpDstZoomROI,
                               const Feature::ILog &log) const {
  DomainTransform p2Tran = f0Tran;
  if (mMCNRUsageMap.count(sID)) {
    const MCNR::P2Usage& p2Usage = mMCNRUsageMap.at(sID);
    // TODO(P2G): if IN_XF0 Mode, need add transform to P1F0
    if (validCrop(warpDstZoomROI) && validCrop(warpSrcZoomROI)) {
      p2Tran.accumulate("p2F0", log, warpSrcZoomROI, warpDstZoomROI,
                        MSizeF(p2Usage.mFnSizes[0]));
    } else if (validCrop(warpCrop)) {
      p2Tran.accumulate("p2F0", log, inSize, warpCrop, p2Usage.mFnSizes[0]);
    }
  }
  return p2Tran;
}

const MCNR::P2UsageMap P2GMgr::getMCNRUsageMap() const {
  return mMCNRUsageMap;
}

IO::LoopData P2GMgr::makeInitLoopData() const {
  TRACE_FUNC_ENTER();
  IO::LoopData loop = IO::makeLoopData();
  loop->mTNRFrameNo = 0;
  TRACE_FUNC_EXIT();
  return loop;
}

void P2GMgr::allocate(BufferType) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

ImgBuffer P2GMgr::requestFullImgBuffer() {
  ImgBuffer buffer;
  if (mState == State::READY) {
    buffer = mPool.mFull.request();
  }
  return buffer;
}

EImageFormat stripUFBC(EImageFormat fmt) {
  if (!NSCam::isHalUfbcYuv2PFormat(fmt)) {
    return fmt;
  } else if (fmt == eImgFmt_UFBC_NV12) {
    return eImgFmt_NV21;
  } else if (fmt == eImgFmt_UFBC_YUV_P010 || fmt == eImgFmt_UFBC_YVU_P010) {
    return eImgFmt_MTK_YUV_P010;
  } else {
    MY_LOGF("Invalid UFBC format(%d)", fmt);
    return eImgFmt_UNKNOWN;
  }
}

void reserveValidIO(IO& io, const MCNR::P2Usage& p2Usage) {
  // clear invalid io that InMode not specified
  MCNR::InMode inMode = p2Usage.mProperty.mInMode;
  MCNR::OutMode outMode = p2Usage.mProperty.mOutMode;
  const MCNR::IOInfo& ioInfo = p2Usage.mIOInfo;
  if (ioInfo.mNeedGenP1F0) io.mIn.mP1_F0 = NULL;
  if (ioInfo.mNeedGenP1F1) io.mIn.mP1_F1 = NULL;
  if (ioInfo.mNeedGenP1ME) io.mIn.mP1_ME = NULL;
  // Inline always no need P1 ME_L0_PREV because it is generated by MCNR
  if (p2Usage.mProperty.mIsInWarp) io.mIn.mP1_ME_PREV = NULL;
}

void checkBuffer(const char* name, const LazyImg& img, const MSize& refSize) {
  MY_LOGF_IF(!img, "%s in buffer should not NULL!", name);
  MY_LOGF_IF(img->getImgSize() != refSize, "%s %dx%d != ref(%dx%d)", name,
              img->getImgSize().w, img->getImgSize().h, refSize.w, refSize.h);
}

void checkIO(const IO& io, const MCNR::P2Usage& p2Usage) {
  const MCNR::OutMode& outMode = p2Usage.mProperty.mOutMode;
  const MCNR::IOInfo& ioInfo = p2Usage.mIOInfo;

  if (ioInfo.mNeedP1F0 && !ioInfo.mNeedGenP1F0) {
    checkBuffer("P1F0", io.mIn.mP1_F0, p2Usage.mP1F0Size);
  }
  if (ioInfo.mNeedP1F1 && !ioInfo.mNeedGenP1F1 && !ioInfo.mMayLostP1F1) {
    checkBuffer("P1F1", io.mIn.mP1_F1, p2Usage.mP1F1Size);
    unsigned configRatio = MCNR::toFnRatio(p2Usage.mConfig.mDSMode, 0);
    MY_LOGF_IF(configRatio != p2Usage.mP1DSRatio,
              "Current not support config dsRatio(%d) != P1F0/F1 ratio(%d)!!",
              configRatio, p2Usage.mP1DSRatio);
  }
  if (ioInfo.mNeedP1ME && !ioInfo.mNeedGenP1ME && !ioInfo.mMayLostP1ME) {
    checkBuffer("P1ME", io.mIn.mP1_ME, p2Usage.mP1MESize);
  }
  if (p2Usage.mProperty.mIsInWarp) {
    checkBuffer("WMPF0", io.mIn.mWMP_F0, p2Usage.mWMPSize);
  }
  if (outMode == MCNR::OutMode::MCNR &&
      !io.mFrameSetting.mPassData->mP1F0Desc.valid()) {
    PPUtil::AutoLog log(MAKE_PRINTER_E());
    io.mFrameSetting.mPassData->print(log, "PassData: ");
    MY_LOGF("PassData F0 Description invalid!!");
  }
  if (p2Usage.mProperty.mIsBokeh) {
    // checkBuffer("BlurF0", io.mIn.mBMP_F0, p2Usage.mBMPF0Size);
    // checkBuffer("BlurF1", io.mIn.mBMP_F1, p2Usage.mBMPF1Size);
  }
}


void P2GMgr::refineOdtIn(IO::InData& in) {
#pragma push_macro("CREATE_ODT_POOL")
#define CREATE_ODT_POOL(poolInfo) \
  mPool.mOdt_ ## poolInfo = createOdtPool(\
    toName(PoolEnum::Odt_ ## poolInfo), \
    PoolEnum::Odt_ ## poolInfo, in.m ## poolInfo);

  if (in.mP1_F0 != nullptr) {
    if (!mPool.mOdt_P1_F0.isValid()) {
      CREATE_ODT_POOL(P1_F0)
    }
    in.mP1_F0 = Hide::makeLazyBindPool(in.mP1_F0, mPool.mOdt_P1_F0);
  }
  if (in.mP1_F1 != nullptr) {
    if (!mPool.mOdt_P1_F1.isValid()) {
      CREATE_ODT_POOL(P1_F1)
    }
    in.mP1_F1 = Hide::makeLazyBindPool(in.mP1_F1, mPool.mOdt_P1_F1);
  }
  if (in.mP1_ME != nullptr) {
    if (!mPool.mOdt_P1_ME.isValid()) {
      CREATE_ODT_POOL(P1_ME)
    }
    in.mP1_ME = Hide::makeLazyBindPool(in.mP1_ME, mPool.mOdt_P1_ME);
  }
  if (in.mP1_ME_PREV != nullptr) {
    if (!mPool.mOdt_P1_ME_PREV.isValid()) {
      CREATE_ODT_POOL(P1_ME_PREV)
    }
    in.mP1_ME_PREV =
          Hide::makeLazyBindPool(in.mP1_ME_PREV, mPool.mOdt_P1_ME_PREV);
  }
  if (in.mAISEGMAP != nullptr) {
    if (!mPool.mOdt_AISEGMAP.isValid()) {
      CREATE_ODT_POOL(AISEGMAP)
    }
    in.mAISEGMAP = Hide::makeLazyBindPool(in.mAISEGMAP, mPool.mOdt_AISEGMAP);
  }
  if (in.mWMP_F0 != nullptr) {
    if (!mPool.mOdt_WMP_F0.isValid()) {
      CREATE_ODT_POOL(WMP_F0)
    }
    in.mWMP_F0 = Hide::makeLazyBindPool(in.mWMP_F0, mPool.mOdt_WMP_F0);
  }
  if (in.mBMP_F0 != nullptr) {
    if (!mPool.mOdt_BMP_F0.isValid()) {
      CREATE_ODT_POOL(BMP_F0)
    }
    in.mBMP_F0 = Hide::makeLazyBindPool(in.mBMP_F0, mPool.mOdt_BMP_F0);
  }
  if (in.mBMP_F1 != nullptr) {
    if (!mPool.mOdt_BMP_F1.isValid()) {
      CREATE_ODT_POOL(BMP_F1)
    }
    in.mBMP_F1 = Hide::makeLazyBindPool(in.mBMP_F1, mPool.mOdt_BMP_F1);
  }
}

PathTable P2GMgr::calcPath(const std::vector<IO> &ioList,
                           const Feature::ILog &log) {
  P2_CAM_TRACE_CALL(TRACE_DEFAULT);
  TRACE_FUNC_ENTER();
  PathTable *pPathTable = nullptr;

  if (mState == State::READY) {
    std::vector<IO> newIOList;
    newIOList.reserve(ioList.size());

    PPUtil::SENSOR_ID sID(SENSOR_ID::INVALID);
    PPUtil::SENSOR_ID prevSID(SENSOR_ID::INVALID);
    MUINT32 ioIdx = 0;
    MBOOL cacheUpdate = MFALSE;
    for (auto io : ioList) {
      sID = io.mFrameSetting.mSensorID;
      if (prevSID && sID != prevSID) {
        MY_LOGE("smvr: reqNo(%d), sensorID change: prev(%u) vs curr(%u)",
          io.mFrameSetting.mReqNo, prevSID.u32(), sID.u32());
      }

      if (io.mLoopIn && io.mLoopOut && io.mFrameSetting.mPassData
          && mEngines.count(sID) && mMCNRUsageMap.count(sID)) {
        const auto& usage = mMCNRUsageMap.at(sID);
        auto& cache = mSwitchMap[sID];
        reserveValidIO(io, usage);
        checkIO(io, usage);
        if (mOdt_enable) ReadbackUtil::readbackSwData(io, mOdtMap[sID]);
        if (!cacheUpdate) {
          updateSwitchCache(cache, io, log);
          cacheUpdate = MTRUE;
        }
        io.mFrameSetting = resetFrameSetting(io, cache, usage, sID);

        if (mAISegInfo.mAISegEnable) {
          unsigned frameID = io.mFrameSetting.mPassData->mLog.getLogMWFrameID();
          const auto& p1f0Clip = io.mFrameSetting.mPassData->mP1F0Desc.mTGClip;
          io.mIn.mAISEGMAP = Hide::makeAISegMapImg(mAisegContainer,
                                                   mAISegInfo.mAiSegMapIdx,
                                                   sID, p1f0Clip, frameID);

          if (ioIdx == 0) {
            io.mIn.mAISEGMAP->acquire();
            mDummyAISegMap = io.mIn.mAISEGMAP;
          } else {
            if (mDummyAISegMap) {
              io.mIn.mAISEGMAP = mDummyAISegMap;
            } else {
              io.mIn.mAISEGMAP->acquire();
              mDummyAISegMap = io.mIn.mAISEGMAP;
            }
          }
        }
        if (mOdt_enable) {
          refineOdtIn(io.mIn);
        }
        updateFrameSetting(io, usage);
        io.mFrameSetting.mNumBatchRun = ioList.size();
        io.updateBatchIdx(ioIdx);
        updateIOIn(io, usage);

        if (mIsNDD) P2G::dumpSwData(io);

        newIOList.push_back(io);
        if (mPrintIO) {
          printQ(log, io);
        }
      } else {
        MY_LOGW("%s: invalid IO loopIn=%d loopOut=%d passData=%d sID(%d) "
                "hasEngine(%zu), hasP2Usage(%zu)",
                mUser.c_str(),
                static_cast<bool>(io.mLoopIn), static_cast<bool>(io.mLoopOut),
                static_cast<bool>(io.mFrameSetting.mPassData), sID.u32(),
                mEngines.count(sID), mMCNRUsageMap.count(sID));
      }
      prevSID = sID;
      ioIdx++;
    }
    // P2 SKIP
    auto& setting = newIOList[0].mFrameSetting;
    setting.mCluster = &mSkipMgr->getCluster(newIOList[0]);
    setting.mIsRepeating = isRepeating(setting.mCluster->mNRHint);
    setting.mIsCtrlCache = setting.mCluster->mIsCtrlCache;

    pPathTable = &(newIOList[0].mFrameSetting.mCluster->mTable);
    if (setting.mIsRepeating) {
      mEngines.at(sID).calculate_skip(newIOList);
    } else {
      Path path = mEngines.at(sID).calculate(newIOList);
      mUsage.mPhase = mConfig.mPhase;
      *pPathTable = mUsage.mPhase.parse(std::move(path));
    }
    if (mOdt_enable) {
      for (auto& refPath : (*pPathTable).mPaths) {
        if (!setting.mIsRepeating) {
          ReadbackUtil::refillReadbackBuffer(newIOList, *(refPath.mpPath));
        }
        ReadbackUtil::acquireBuffer(newIOList, *(refPath.mpPath));
      }
    }
    mSkipMgr->handleCalcPath(newIOList[0], *(setting.mCluster));
    if (mPrintIO) {
      printQ(log, *pPathTable);
    }
  }
  TRACE_FUNC_EXIT();
  return pPathTable ? *pPathTable : PathTable();
}

void P2GMgr::recycle(const RefPath& path, unsigned frameID,
                     const char* name) {
  mSkipMgr->recycle(path, frameID, name);
}


bool P2GMgr::callISPHal(const ISPParams& params,
                        const RunInfo& runInfo) {
  TRACE_FUNC_ENTER();
  bool ret = false;
  SENSOR_ID sensor;
  SensorContextPtr ctx;
  if (mState == State::READY) {
    sensor = runInfo.mFrameSetting.mSensorID;
    ctx = mSensorContextMap.find(sensor);
    if (ctx) {
      if (mBatchTuning) {
        ret = P2G::callISPHalBatch(ctx->mISPHal, params);
      } else {
        ret = P2G::callISPHal(ctx->mISPHal, params);
      }
    }
    if (!ret) {
      MY_LOGE("runSetISP fail: data=%p sensor=%d ctx=%p",
              runInfo.mFrameSetting.mPassData.get(), sensor.i32(), ctx.get());
    }
  }
  TRACE_FUNC_EXIT();
  return ret;
}

ClipInfo P2GMgr::parseWarpPts(const LazyImg& f0WMP, const FrameSetting& setting,
                              const MCNR::P2Usage& p2Usage) {
  ClipInfo out = setting.mPassData->mP1F0Desc.mWarpInfo.mPts;
  if (mOdt_enable && f0WMP) {
    PEU peu;
    peu.mStage = HW_WPEX2_PQDIP_F0;  // TODO(MTK): check wpe 3rdparty or notCap
    auto img = Hide::makeCopyLazyImg(f0WMP);
    if (img == nullptr) {
      MY_LOGE("makeCopyLazyImg FAIL!");
    } else {
      peu.mHWIn.mVECI = img;
      peu.mHWIn.mVECI.get()->acquire();
    }
    peu.mType = toType(peu.mStage);
    peu.mDSInfo = p2Usage.mDSInfos[0];
    ReadbackUtil::tryReadback(setting, peu);
    if (img) out = WMRUtil::extractClipInfo(img->getBufferPtr());
  } else if (f0WMP) {
    out = WMRUtil::extractClipInfo(f0WMP->getBufferPtr());
  }
  return out;
}

WarpInfo P2GMgr::prepareInlineWarpInfo(const LazyImg& f0WMP,
                                       const FrameSetting& setting,
                                       const MCNR::P2Usage& p2Usage) {
  WarpInfo info;
  info.mInSize = p2Usage.mP1F0Size;
  info.mOutSize = p2Usage.mFnSizes[0];
  info.mPts = parseWarpPts(f0WMP, setting, p2Usage);
  info.mAutoGen = true;
  return info;
}

bool P2GMgr::callFWMVP(const FWMVPParams& params,
                       const RunInfo& runInfo) {
  TRACE_FUNC_ENTER();
  (void)runInfo;
  bool ret = false;
  if (mState == State::READY) {
    ret = P2G::callFWMVP(mFWMVPAdapter, params);
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool P2GMgr::callWMR(const WMRParams& params,
                     const RunInfo& runInfo) {
  TRACE_FUNC_ENTER();
  (void)runInfo;
  bool ret = false;
  if (mState == State::READY) {
    ret = P2G::callWMR(params);
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool P2GMgr::callGyro(const GyroParams& params,
                      const RunInfo& runInfo) {
  TRACE_FUNC_ENTER();
  (void)runInfo;
  bool ret = false;
  if (mState == State::READY) {
    if (mForceGyroLatest) {
      ret = P2G::callGyro(mpGyroMVProvider.get(), params);
    } else {
      ret = P2G::callGyro(mpGyroMVProvider.get(), params,
                          runInfo.mFrameSetting.mPassData->mP1FrameStartTS);
    }
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool P2GMgr::checkName() {
  bool ret = mUser.isValid();
  if (!ret) {
    MY_LOGE("invalid user name");
  }
  return ret;
}

bool P2GMgr::initPlatInfo() {
  mMCNRPlat.mHasXTRAW = false;
  mMCNRPlat.mHasLWPE = false;
  mMCNRPlat.mHasWPETun = false;
  mMCNRPlat.mHasHWMVP = false;
  mMCNRPlat.mHasHWMM = false;
  MUINT32 ispVer = 0;
  MUINT32 queryWPETun = 0;
  MUINT32 supWPEType = 0;
  MUINT32 supTRAWType = 0;
  MUINT32 supSecure = 0;
  MUINT32 supMEType = 0;

  NSImgStream::IImgStream::queryImgsysInfo(IMG_SYS_INFO_DIPVERSION,
                                           ispVer);
  NSImgStream::IImgStream::queryImgsysInfo(IMG_SYS_INFO_WPE_TUNING,
                                           queryWPETun);
  NSImgStream::IImgStream::queryImgsysInfo(IMG_SYS_INFO_WPE_HW,
                                           supWPEType);
  NSImgStream::IImgStream::queryImgsysInfo(IMG_SYS_INFO_TRAW_HW_SUPPORT,
                                           supTRAWType);
  NSImgStream::IImgStream::queryImgsysInfo(IMG_SYS_INFO_FUNCTION_SUPPORT,
                                           supSecure);
  NSImgStream::IImgStream::queryImgsysInfo(IMG_SYS_INFO_ME_HW_SUPPORT,
                                           supMEType);

#define GET_SUP(f, query) ((f == 1) ? true : (f == 2) ? false : !!(query))
  mMCNRPlat.mHasWPETun = GET_SUP(mForceWpeTuning, queryWPETun);
  mMCNRPlat.mHasLWPE = GET_SUP(mForceLWpe, (supWPEType & EWPE_HW_LITE));
  mMCNRPlat.mHasHWMVP = GET_SUP(mForceHwMvp, (supTRAWType & IMG_TRAW_HW_DSMAP));
  mMCNRPlat.mHasHWMM =
    GET_SUP(mForceHwMM, (supMEType & IMG_ME_HW_LOW_QUALITY_MMG));
  mMCNRPlat.mHasHWMEL1 =
    GET_SUP(mForceHwMEL1, !(supMEType & IMG_ME_HW_NO_L1_BUFFER));
  mMCNRPlat.mHwIspVer =
    (mForceIspVer != VAL_ISP_VER) ? static_cast<MCNR::ISPVer>(mForceIspVer) :
    (ispVer == IMG_DIP_HW_VERSION_7SP) ? MCNR::ISPVer::ISP7SP :
    (ispVer == IMG_DIP_HW_VERSION_7S)  ? MCNR::ISPVer::ISP7S :
    MCNR::ISPVer::UNKNOWN;
  MY_LOGF_IF((mMCNRPlat.mHwIspVer == MCNR::ISPVer::UNKNOWN),
             "Fatal fail: Unknown ISPVer, not support MCNR!");
  mMCNRPlat.mSupportSecure = GET_SUP(mForceSecure,
                                     (supSecure & IMG_FUNCTION_SECURITY));
#undef GET_SUP

  PPUtil::LogString log;
  mMCNRPlat.print(log);
  MY_LOGI("user(%s), %s", mUser.c_str(), log.c_str());
  return true;
}

void P2GMgr::setConfig(const Config& config) {
  mConfig = config;

  const auto& hint = MCNR::MCNRPlatform::getInstance()->getPathengineHint();

  // MCNRConfig
  for (auto& [sid, cfg] : mConfig.mMCNRConfigs) {
    cfg.mUseHWMM = cfg.mUseHWMM && mMCNRPlat.mHasHWMM;
  }

  // MCNRProperty
  mConfig.mMCNRProperty.mMIN1 = hint.min1;
  mConfig.mMCNRProperty.mMIN2 = hint.min2;
  mConfig.mMCNRProperty.mUseNRX = (mForceNRX != -1) ? mForceNRX :
                                                      hint.useNRX;
  mConfig.mMCNRProperty.mUseNRXCost =
    (mForceNRXCost != -1) ? mForceNRXCost :
                            mConfig.mMCNRProperty.mUseNRX &&
                            mConfig.mMCNRProperty.mCostInfo.mIs8K &&
                            mConfig.mMCNRProperty.mCostInfo.mNeedCost;
  mConfig.mMCNRProperty.mUseZeroTNRWO = hint.useZeroTNRWO;
  mConfig.mMCNRProperty.mSupportTNROff = hint.supportTNROff;
  NSCam::TuningUtils::INdd* ndd = NSCam::TuningUtils::INdd::getInstance();
  mIsNDD = ndd && ndd->is_enable_ndd();
  initOdtMap(config);
  mConfig.mMCNRProperty.mUseRingBuffer = mConfig.mMCNRProperty.mIsSMVR &&
    ((mForceRingBuf != -1) ? !!mForceRingBuf : !mIsNDD);
  mConfig.mMCNRProperty.mCostInfo.mUseHWCost =
    mForceFWCost ? false :
                   hint.supportHWCost;
  mConfig.mMCNRProperty.mUseCsmcsoN1For60Fps =
            MCNR::MCNRPlatform::getInstance()->getMCNRSupportCsmcsoN1For60Fps();
}

void P2GMgr::initReleaseType() {
  int choice = PPUtil::property_get_int32(KEY_FORCE_TH_RELEASE, 2);
  switch (choice) {
    case 2:
      MY_LOGI("choose static release");
      mReleaseType = ReleaseType::STATIC_RELEASE;
      break;
    case 1:
      MY_LOGI("choose partial release");
      mReleaseType = ReleaseType::PARTIAL_RELEASE;
      break;
    default:
      MY_LOGI("choose default release");
      mReleaseType = ReleaseType::NONE;
      break;
  }
}

bool P2GMgr::initConfig(const Config& config) {
  TRACE_FUNC_ENTER();
  bool ret = false;
  PPUtil::LogString log;
  config.print(log);
  MY_LOGI("user(%s), %s", mUser.c_str(), log.c_str());
  auto previewFPS = config.mPrevFps ? config.mPrevFps : 30;
  int batchNum = (config.mFPS < 90) ? 1
                    : std::max(static_cast<int>(config.mFPS/previewFPS), 1);
  setConfig(config);
  if (MCNR::validate(mConfig.mMCNRInSizes, mConfig.mMCNRConfigs,
                     mConfig.mMCNRProperty, config.mFPS)) {
    mBatchNum = batchNum;
    mImg3oFmt = (mConfig.mImg3oFormat != eImgFmt_UNKNOWN) ?
        mConfig.mImg3oFormat : eImgFmt_MTK_YUV_P010;

    if (mConfig.mIsSecure && !mMCNRPlat.mSupportSecure) {
      MY_LOGF("secure: Platform doesn't support secure");
    }
    mConfig.mMCNRProperty.mIDIRemoval = mIDIRemoval;
    mUsePPPool = mForcePPPool
                 && !(mIsNDD || mOdt_enable || mConfig.mMCNRProperty.mIsSMVR)
                 && mConfig.mMCNRProperty.mOutMode == MCNR::OutMode::MCNR;
    mSeqEnq = mForceSeqEnq || mConfig.mIsSecure
                 || mConfig.mMaxInSize.w < VAL_SEQ_ENQ_MAX_WIDTH
                 || mConfig.mMCNRProperty.mOutMode == MCNR::OutMode::ME;
    ret = true;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool P2GMgr::initUsage() {
  TRACE_FUNC_ENTER();
  mMCNRUsageMap = MCNR::toP2UsageMap(mConfig.mMCNRInSizes,
                                     mConfig.mMCNRConfigs,
                                     mConfig.mMCNRProperty,
                                     mMCNRPlat);
  bool ret = mMCNRUsageMap.size();
  mUsage.mMaxLayer = 0;
  for (const auto& it : mMCNRUsageMap) {
    if (!MCNR::validate(it.second)) {
      MY_LOGW("invalid mcnr usage sID(%d)", it.first.u32());
      ret = false;
    } else {
      if (it.second.mConfig.mLayer > mUsage.mMaxLayer)
        mUsage.mMaxLayer = it.second.mConfig.mLayer;

      if (mForcePowerMode != -1) {
        const_cast<MCNR::LowPowerMode&>(it.second.mConfig.mLowPowerMode) =
          static_cast<MCNR::LowPowerMode>(mForcePowerMode);
      }
    }
  }
  mUsage.mPhase = mConfig.mPhase;
  mUsage.mNumPhase = mUsage.mPhase.getNumPhase();

#pragma push_macro("GET_BIT_MASK")
#define GET_BIT_MASK(tag)                         \
  [this]() -> unsigned {                          \
    unsigned bitMask = 0;                         \
    for (auto& it : mMCNRUsageMap) {              \
      unsigned sID = it.first.u32();              \
      if (it.second.mConfig.mUse ## tag) {        \
        bitMask |= (1 << (sID & 0x1F));           \
      }                                           \
    }                                             \
    return bitMask;                               \
  }();

  // set enable mask by sensorID
  mUsePFTMask = GET_BIT_MASK(PFT);
  mAISegInfo.mUseAISegMask = GET_BIT_MASK(AISeg);
  mAISegInfo.mUseAIColorMask = GET_BIT_MASK(AIColor);

#pragma pop_macro("GET_BIT_MASK")

  TRACE_FUNC_EXIT();
  return ret;
}

bool P2GMgr::initSwitchCache() {
  TRACE_FUNC_ENTER();
  for (const auto& it : mMCNRUsageMap) {
    const auto& sID = it.first;
    const auto& cfg = it.second.mConfig;
    mSwitchMap[sID].init(mForceIsoThres, mForceIsoOffset,
                        cfg.mIsoThreshold, cfg.mIsoOffset);
  }
  TRACE_FUNC_EXIT();
  return true;
}

bool P2GMgr::initOdtMap(const Config& config) {
  for (const SENSOR_ID& id : config.mSensorIDs) {
    mOdtMap[id] = IOdtUtils::getInstance(id.u32());
    if (mOdtMap[id] && mOdtMap[id]->is_enable()) mOdt_enable = true;
  }
  return true;
}

bool P2GMgr::initISPHal() {
  TRACE_FUNC_ENTER();
  bool ret = true;
  UserID user =
      (mConfig.mType == Config::TYPE_RECORD) ? UserID("p2g_rec")
      : (mConfig.mType == Config::TYPE_PREVIEW) ? UserID("p2g_prv")
      : mUser;
  mSensorContextMap.init(user, mConfig.mSensorIDs,
                    mConfig.mProvideME, mConfig.mProvideStt);
  SensorContextPtr ctx = mSensorContextMap.find(mConfig.mMasterID);
  if (ctx && ctx->mISPHal && ctx->mISPHal->queryISPBufferInfo(&mISPHalInfo)) {
    mTunBufSize = mISPHalInfo.imgsys_streaming_meta_size;
    mSttBufSize = mISPHalInfo.imgsys_stat_size;
    mFstBufSize = mISPHalInfo.hwme_stat_fst_size;
    mFmb0BufSize = mISPHalInfo.hwme_stat_fmb_size;
    mFmb1BufSize = mISPHalInfo.hwme_stat_fmb_size;

    mSWHistBufSize = mISPHalInfo.imgsys_hist_buf_size;
    mFWMEFstSize = mISPHalInfo.fwme_fst_meta_size;
    mFWMMFstSize = mISPHalInfo.fwmm_mmg_fbfst_meta_size;
    mFWMMMilSize = mISPHalInfo.fwmm_mil_meta_size;

    mCsmcsoSize = mISPHalInfo.imgsys_ai_color_streaming_stat_size;

    MY_LOGD("me20: TunBuf_size(%zu), SttBufSize(%zu), "
      "HWME_size(FST(%zu), FMB0/1(%zu)), SWHistBuf_size(%zu), "
      "FWME_size(FST(%zu)), FWMM_size(FST(%zu), MIL(%zu) "
      "CSMCSO_size(%zu)",
      mTunBufSize, mSttBufSize,
      mFstBufSize, mFmb0BufSize, mSWHistBufSize,
      mFWMEFstSize, mFWMMFstSize, mFWMMMilSize,
      mCsmcsoSize);
  } else {
    MY_LOGE("missing isp hal info: ctx=%p, ctx->mISPHal=%p",
            ctx.get(), (ctx ? ctx->mISPHal.get() : NULL));
    ret = false;
  }

  StageUtil::TuningType type = (mConfig.mType == Config::TYPE_RECORD)
                      ? StageUtil::TuningType::RECORD
                      : StageUtil::TuningType::PREVIEW;
  mTuningAction = StageUtil::toISPAction(type);
  TRACE_FUNC_EXIT();
  return ret;
}

void P2GMgr::uninitISPHal() {
  TRACE_FUNC_ENTER();
  P2_CAM_TRACE_CALL(TRACE_DEFAULT);
  mSensorContextMap.uninit();
  TRACE_FUNC_EXIT();
}

bool P2GMgr::initFWMVPLib() {
  TRACE_FUNC_ENTER();
  bool ret = true;
  mFWMVPAdapter = IFWMVPAdapter::createInstance("p2g");
  if (!mFWMVPAdapter) {
    MY_LOGF("ME: can't create lib(FWMVP) instance");
    ret = false;
  }
  IFWMVPAdapter::InitParam initParam;
  initParam.batchNum = mBatchNum;
  mFWMVPAdapter->init(initParam);
  TRACE_FUNC_EXIT();
  return ret;
}

void P2GMgr::uninitFWMVPLib() {
  TRACE_FUNC_ENTER();
  P2_CAM_TRACE_CALL(TRACE_DEFAULT);
  if (mFWMVPAdapter) {
    mFWMVPAdapter->uninit();
    mFWMVPAdapter = NULL;
  }
  TRACE_FUNC_EXIT();
}

bool P2GMgr::initAISegHal() {
  TRACE_FUNC_ENTER();
  bool ret = true;
  bool hasGetConfig = false;

  for (auto& it : mMCNRUsageMap) {
    const auto& sID = it.first;
    MCNR::P2Usage& p2Usage = it.second;
    if (p2Usage.mConfig.mUseAISeg) {
      auto aisegHal = AisegHal::createInstance(sID.u32());
      if (!aisegHal) {
        MY_LOGF("sid:%d, Fail to create aisegHal instance", sID.u32());
        ret = false;
      }
      if (!hasGetConfig) {
        aisegHal->getConfig(mAISegInfo.mAiSegConfigInfo);
        hasGetConfig = true;
      }
      mAisegHalMap[sID] = aisegHal;
      p2Usage.mAISegMapSize = MSize(mAISegInfo.mAiSegConfigInfo.p2_map_width,
                                    mAISegInfo.mAiSegConfigInfo.p2_map_height);
    }
  }

  if (mAISegInfo.mUseAISegMask) {
    mAisegContainer = IAisegContainer::createInstance(mUser.c_str(),
                IAisegContainer::eAISegContainer_Opt::eAISegContainer_Opt_Read);
    if (!mAisegContainer) {
      MY_LOGF("Fail to create aisegContainer instance");
      ret = false;
    }
  }
  TRACE_FUNC_EXIT();
  return ret;
}

void P2GMgr::uninitAISegHal() {
  TRACE_FUNC_ENTER();
  P2_CAM_TRACE_CALL(TRACE_DEFAULT);
  mDummyAISegMap = nullptr;
  for (const auto& it : mMCNRUsageMap) {
    const auto& sID = it.first;
    mAisegHalMap[sID] = nullptr;
  }
  mAisegHalMap.clear();

  if (mAISegInfo.mHasRegisterAISeg) {
    mAisegContainer->unregister_user(mUserAiSeg.c_str());
  }
  mAisegContainer = nullptr;
  TRACE_FUNC_EXIT();
}

bool P2GMgr::initGyroMVProvider() {
  TRACE_FUNC_ENTER();
  bool ret = true;
  mpGyroMVProvider = Utils::GyroMVProvider::createInstance(PIPE_CLASS_TAG);
  if (mpGyroMVProvider) {
    MUINT32 bufSize, validNum;
    if (mpGyroMVProvider->queryGyroMVInfo(bufSize, validNum)) {
      mGyroBufSize = bufSize;
      mValidGyroNum = validNum;
      if (mpGyroMVProvider->queryGyroMVSize(mGyroMVSize)) { /* dummy */}
    }

    MY_LOGD("gyro: bufSize(%zu) validNum(%zu), mvSize(%dx%d)",
      mGyroBufSize, mValidGyroNum, mGyroMVSize.w, mGyroMVSize.h);
  } else {
    MY_LOGW("gyro: GyroMVProvider create failed");
    ret = false;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

void P2GMgr::uninitGyroMVProvider() {
  TRACE_FUNC_ENTER();
  P2_CAM_TRACE_CALL(TRACE_DEFAULT);
  mpGyroMVProvider = NULL;
  TRACE_FUNC_EXIT();
}

MSize toUnion(const MCNR::P2UsageMap& map,
              const std::function<MSize(const MCNR::P2Usage)>& fn) {
  MSize out;
  for (const auto& it : map) {
    MSize size = fn(it.second);
    out.w = out.w < size.w ? size.w : out.w;
    out.h = out.h < size.h ? size.h : out.h;
  }
  return out;
}

bool P2GMgr::initPool() {
  TRACE_FUNC_ENTER();
#pragma push_macro("GET_UNION")
#define GET_UNION(name)                                                     \
                 toUnion(mMCNRUsageMap,                                     \
                          [&](const MCNR::P2Usage& usage) -> MSize {        \
                            return usage.name;                              \
                          });
  MSize p1F0Size = GET_UNION(mP1F0Size);
  MSize p1F1Size = GET_UNION(mP1F1Size);
  MSize aiSegSize = GET_UNION(mAISegMapSize);
  MSize wmpSize = GET_UNION(mWMPSize);
  MSize meGyroFstSize = MSize(2, 1);
  const MSize& tnrConfSize = GET_UNION(mME.mConfSize);
  const MSize& tnrMMapSize = GET_UNION(mME.mMMapSizes[0]);
  MSize idiSize = GET_UNION(mIDISize);
  MSize vbiSize = GET_UNION(mVBISizes[1]);
  MSize wtSize = GET_UNION(mWTSizes[0]);
  MSize soSize = MSize(40, 1);
  MSize f0Size = GET_UNION(mFnSizes[0]);
  MSize f1Size = GET_UNION(mFnSizes[1]);
  MSize csmcsoSize = MSize(mCsmcsoSize/4, 1);
  MSize sttSize(mSttBufSize, 1);

  MSize tunSize(mTunBufSize, 1);
  MSize histSize(mSWHistBufSize, 1);
  MSize inkSize = (mConfig.mMCNRProperty.mInkMode < 0 ||
                   mConfig.mMCNRProperty.mInkMode >= mUsage.mMaxLayer) ?
                   MSize(1, 1) :
                   GET_UNION(mFnSizes[mConfig.mMCNRProperty.mInkMode]);

  MSize fwmeFstSize = MSize(mFWMEFstSize, 1);
  MSize lastReciSize = GET_UNION(
    mFnSizes[std::min<size_t>(mUsage.mMaxLayer, MCNR::MAX_MCNR_LAYER - 1)]);

  const MSize& meL0Size = GET_UNION(mME.mL0Size);
  const MSize& meMV0Size = GET_UNION(mME.mMV0Size);
  const MSize& meMV1Size = GET_UNION(mME.mMV1Size);
  const MSize& meFstSize = MSize(1, 112);
  const MSize& meConfSize = GET_UNION(mME.mConfSize);
  const MSize& meMMapSize = GET_UNION(mME.mMMapSizes[0]);
  const MSize& fmb0Size = GET_UNION(mME.mFmb0Size);
  const MSize& fmb1Size = GET_UNION(mME.mFmb1Size);
  const MSize& mmMilSize = GET_UNION(mME.mMILSize);
  const MSize& mmFstSize = MSize(mFWMMFstSize/4, 1);

  constexpr PoolAttr IMG =  { .mAlign = true, .mBatch = false,
                              .mSingle = true, .mFat = true};
  constexpr PoolAttr IMGNF =  { .mAlign = true, .mBatch = false,
                              .mSingle = true, .mFat = false};
  constexpr PoolAttr NIMG = { .mAlign = false, .mBatch = false,
                              .mSingle = true, .mFat = true};
  constexpr PoolAttr UIMG = { .mAlign = true, .mBatch = false,
                              .mSingle = false, .mFat = false};
  constexpr PoolAttr PPIMG = { .mAlign = true, .mBatch = false,
                              .mSingle = true, .mFat = false,
                              .mPingPong = true};
  constexpr PoolAttr IMG16 = { .mStrideAlign = ByteAlign::ALIGN_16_Byte,
                              .mAlign = false,
                              .mBatch = false,
                              .mSingle = true,
                              .mFat = true};
  constexpr PoolAttr IMGNF16 = { .mStrideAlign = ByteAlign::ALIGN_16_Byte,
                                 .mAlign = false,
                                 .mBatch = false,
                                 .mSingle = true,
                                 .mFat = false};
  constexpr PoolAttr IMG8 = { .mStrideAlign = ByteAlign::ALIGN_8_Byte,
                              .mAlign = false,
                              .mBatch = false,
                              .mSingle = true,
                              .mFat = true};
  constexpr PoolAttr TUN = { .mAlign = false, .mBatch = false,
                             .mSingle = true, .mFat = true};
  constexpr PoolAttr TUNNF = { .mAlign = false, .mBatch = false,
                               .mSingle = true, .mFat = false};

  PoolAttr ME16 = { .mStrideAlign = ByteAlign::ALIGN_16_Byte,
                    .mAlign = false,
                    .mBatch = false,
                    .mSingle = true,
                    .mFat = true,
                    .mPingPong = true};
  constexpr PoolAttr ME16NF = { .mStrideAlign = ByteAlign::ALIGN_16_Byte,
                                .mAlign = false,
                                .mBatch = false,
                                .mSingle = true,
                                .mFat = false,
                                .mPingPong = true};

  mNeedRegFWMVP = mFWMVPAdapter->needRegister();

  ME16.mNeedRegisterFWMVP = mNeedRegFWMVP;

  PoolAttr IMG4O_F0_IMG = mUsePPPool ? PPIMG : UIMG;

  int ufoImg4o =
      PPUtil::property_get_int32(KEY_UFO_IMG4O, FORCE_AUTO);
  EImageFormat img4oFmt = ((ufoImg4o != FORCE_OFF) &&
      (mConfig.mEnableUFBCYUV || ufoImg4o == FORCE_ON)) ?
      eImgFmt_UFBC_YUV_P010 : eImgFmt_MTK_YUV_P010;

  EImageFormat p1F0Fmt = queryWPEISupport(mConfig.mP1F0Format) ?
    mConfig.mP1F0Format : eImgFmt_MTK_YUV_P010;
  EImageFormat p1F1Fmt = queryWPEISupport(mConfig.mP1F1Format) ?
    mConfig.mP1F1Format : eImgFmt_MTK_YUV_P012;
  int p1f0Bit = Utils::Format::queryPlaneBitsPerPixel(
                                            static_cast<int>(p1F0Fmt), 0);
  bool genMeByF1 = p1F1Size.w >= meL0Size.w &&
                   p1F1Size.h >= meL0Size.h;
  EImageFormat wpeoFmt = stripUFBC(p1F0Fmt);
  EImageFormat wpetoFmt = stripUFBC(img4oFmt);
  EImageFormat wpeoMeL0Fmt_F0 = stripUFBC(p1F0Fmt);
  EImageFormat wpeoMeL0Fmt_F1 = stripUFBC(p1F1Fmt);
  MY_LOGD("p1f0Fmt(%s), p1f0Bit(%d), wpeoFmt(%s), img4oFmt(%s), wpetoFmt(%s), "
          "wpeoMeL0Fmt_F0(%s), wpeoMeL0Fmt_F1(%s)",
          PPUtil::toFmtName(p1F0Fmt), p1f0Bit, PPUtil::toFmtName(wpeoFmt),
          PPUtil::toFmtName(img4oFmt), PPUtil::toFmtName(wpetoFmt),
          PPUtil::toFmtName(wpeoMeL0Fmt_F0), PPUtil::toFmtName(wpeoMeL0Fmt_F1));

  bool needCost = mConfig.mMCNRProperty.mCostInfo.mNeedCost;

// { attr, mPool.m##poolInfo, #plInfo, size, eImgFmt_##fmt },
#pragma push_macro("PTABLE")
#define PTABLE(attr, poolInfo, size, fmt) \
  { attr, mPool.m ## poolInfo, PoolEnum::poolInfo, \
      size, fmt },

  struct Table {
    PoolAttr attr;
    LazyImgPool& pool;
    PoolEnum poolEnum;
    MSize size;
    EImageFormat fmt;
  };
  Table table[] = {
    PTABLE(IMGNF16, WMP_F1, wmpSize, eImgFmt_WARP_2PLANE)
    PTABLE(IMGNF16, WMP_ME, wmpSize, eImgFmt_WARP_2PLANE)
    PTABLE(IMGNF16, WMP_AISEG, wmpSize, eImgFmt_WARP_2PLANE)
    PTABLE(UIMG, P1_F0, p1F0Size, p1F0Fmt)
    PTABLE(IMG, P1_F1, p1F1Size, p1F1Fmt)

    // ME / MM
    PTABLE(ME16, IMG2O_PFT, meL0Size, eImgFmt_Y8)
    PTABLE(ME16, ME_IN, meL0Size, eImgFmt_Y8)
    PTABLE(ME16, ME_MV0, meMV0Size, eImgFmt_STA_4BYTE)
    PTABLE(ME16, ME_MV1, meMV1Size, eImgFmt_STA_4BYTE)
    PTABLE(TUN, ME_FST, meFstSize, eImgFmt_STA_4BYTE)  // 112 is aligned to 16
    PTABLE(ME16, ME_CONF, meConfSize, eImgFmt_Y8)
    PTABLE(needCost ? ME16NF : ME16, ME_MMAP, meMMapSize, eImgFmt_WARP_2PLANE)
    PTABLE(ME16, ME_MMAP_HACK, meMMapSize, eImgFmt_WARP_2PLANE)
    PTABLE(ME16, ME_MMAP_DIP, meMMapSize, eImgFmt_WARP_2PLANE)
    PTABLE(ME16NF, ME_FMB0, fmb0Size, eImgFmt_STA_4BYTE)
    PTABLE(ME16, ME_FMB1, fmb1Size, eImgFmt_STA_4BYTE)
    PTABLE(IMG16, ME_GYRO, mGyroMVSize, eImgFmt_STA_4BYTE)
    PTABLE(ME16NF, MM_MIL, mmMilSize, eImgFmt_Y8)
    PTABLE(IMG16, MM_FST, mmFstSize, eImgFmt_STA_4BYTE)

    PTABLE(TUN, FWME_FST, fwmeFstSize, eImgFmt_BLOB)
    PTABLE(TUN, ME_GYRO_FST, meGyroFstSize, eImgFmt_STA_4BYTE)
    PTABLE(ME16, TNR_CONF, tnrConfSize, eImgFmt_Y8)
    PTABLE(IMGNF16, TNR_MMAP, tnrMMapSize, eImgFmt_WARP_2PLANE)
    PTABLE(IMG, IDI, idiSize, eImgFmt_NV21)
    PTABLE(IMGNF, WT0, wtSize, eImgFmt_Y8)
    PTABLE(IMG, WT1, wtSize, eImgFmt_Y8)
    PTABLE(UIMG, NRX, f1Size, eImgFmt_MTK_YUV_P012)
    PTABLE(NIMG, TNR_SO, soSize, eImgFmt_STA_4BYTE)
    PTABLE(IMG4O_F0_IMG, IMG4O_F0, f0Size, img4oFmt)
    PTABLE(IMG, IMG4O_F1, f1Size, eImgFmt_MTK_YUV_P012)
    PTABLE(IMG, IMG2O_INK, inkSize, eImgFmt_NV21)
    PTABLE(IMG, IMG3O_RECI, lastReciSize, eImgFmt_MTK_YUV_P012)
    PTABLE(TUNNF, CSMCSO, csmcsoSize, eImgFmt_STA_4BYTE)
    PTABLE(IMG, WPEO, f0Size, wpeoFmt)
    PTABLE(IMG, WPETO, f0Size, wpetoFmt)
    PTABLE(IMG, WPEO_MEL0_F0, f0Size, wpeoMeL0Fmt_F0)
    PTABLE(IMG, WPEO_MEL0_F1, f1Size, wpeoMeL0Fmt_F1)
    PTABLE(UIMG, WPEO_F1, f1Size, p1F1Fmt)
    PTABLE(IMGNF, WPEO_AISEG, aiSegSize, eImgFmt_Y8_2PLANE)
    PTABLE(IMG, F0_MASKO, f0Size, eImgFmt_Y8)
    PTABLE(TUNNF, TRAW_STT, sttSize, eImgFmt_BLOB)

    PTABLE(TUN, DIP_TUN, tunSize, eImgFmt_ISP_TUNING)
    PTABLE(TUN, PMDP_TUN, tunSize, eImgFmt_ISP_TUNING)
    PTABLE(TUN, PQDIP_TUN, tunSize, eImgFmt_ISP_TUNING)
    PTABLE(TUN, TRAW_TUN, tunSize, eImgFmt_ISP_TUNING)
    PTABLE(TUN, ME_TUN, tunSize, eImgFmt_ISP_TUNING)
    PTABLE(TUN, WPE_TUN, tunSize, eImgFmt_ISP_TUNING)

    PTABLE(TUN, SW_HIST, histSize, eImgFmt_BLOB)
    PTABLE(IMG, CNRO_F0, f0Size, eImgFmt_MTK_YUV_P012)
    PTABLE(IMG, CNRO_F1, f1Size, eImgFmt_MTK_YUV_P012)
    PTABLE(IMG, BOKMO_F0, f0Size, eImgFmt_Y8)
    PTABLE(IMG, BOKMO_F1, f1Size, eImgFmt_Y8)
  };
  for (const Table &t : table) {
    t.pool = createPool(t.attr, t.poolEnum, toName(t.poolEnum), t.size, t.fmt);
  }

  for (unsigned i = 0; i < mUsage.mMaxLayer; ++i) {
    MSize fnSize = GET_UNION(mFnSizes[i]);
    MSize vbiSize = (i == 0) ? MSize(1, 1) : GET_UNION(mVBISizes[i]);
    EImageFormat fmt = (i == 0) ? mImg3oFmt : eImgFmt_MTK_YUV_P012;
    Table layerTable[] = {
      { UIMG,  mPool.mIMG2O_FN[i], PoolEnum::IMG2O_FN, fnSize,  eImgFmt_NV21 },
      { UIMG,  mPool.mIMG3O_FN[i], PoolEnum::IMG3O_FN, fnSize,  fmt },
      { IMG16,  mPool.mTNRMO_FN[i], PoolEnum::TNRMO_FN, fnSize, eImgFmt_Y8 },
      { IMG16,  mPool.mVBI_FN[i], PoolEnum::VBI_FN, vbiSize, eImgFmt_Y8 },
    };
    for (const Table &t : layerTable) {
      char str[20] = {};
      int n = snprintf(str, sizeof(str), "%s_%d", toName(t.poolEnum), i);
      t.pool = createPool(t.attr, t.poolEnum,
                          n > 0 ? str : toName(t.poolEnum), t.size, t.fmt);
    }
  }

#pragma pop_macro("PTABLE")
#pragma pop_macro("GET_UNION")

  mPool.mFull = mPool.mIMG3O_FN[0];
  TRACE_FUNC_EXIT();
  return true;
}

void P2GMgr::uninitPool() {
  P2_CAM_TRACE_CALL(TRACE_DEFAULT);

  std::thread releaseThread;
  std::list<BufferPoolCtrl> bufCtrlList;
  if (mReleaseType == ReleaseType::PARTIAL_RELEASE) {
    releaseThread = std::thread(releasePartialBuffers, std::ref(mPool));
  }
  PPUtil::Timer timer(MTRUE);
  #pragma push_macro("POOLDECISION")
  #define POOLDECISION(ctrl)                               \
    if (mReleaseType == ReleaseType::STATIC_RELEASE)       \
        bufCtrlList.emplace_back(ctrl);                    \
    else                                                   \
        ctrl.destroy();                                    \

  POOLDECISION(mPool.mWMP_F1);
  POOLDECISION(mPool.mWMP_ME);
  POOLDECISION(mPool.mWMP_AISEG);
  POOLDECISION(mPool.mP1_F0);
  POOLDECISION(mPool.mP1_F1);
  POOLDECISION(mPool.mOdt_P1_F0);
  POOLDECISION(mPool.mOdt_P1_F1);
  POOLDECISION(mPool.mOdt_P1_ME);
  POOLDECISION(mPool.mOdt_AISEGMAP);
  POOLDECISION(mPool.mOdt_WMP_F0);
  POOLDECISION(mPool.mFWME_FST);
  POOLDECISION(mPool.mME_GYRO_FST);

  // ME / MM
  POOLDECISION(mPool.mIMG2O_PFT);
  POOLDECISION(mPool.mME_IN);
  POOLDECISION(mPool.mME_MV0);
  POOLDECISION(mPool.mME_MV1);
  POOLDECISION(mPool.mME_FST);
  POOLDECISION(mPool.mME_CONF);
  POOLDECISION(mPool.mME_MMAP);
  POOLDECISION(mPool.mME_MMAP_HACK);
  POOLDECISION(mPool.mME_MMAP_DIP);
  POOLDECISION(mPool.mME_FMB0);
  POOLDECISION(mPool.mME_FMB1);
  POOLDECISION(mPool.mME_GYRO);
  POOLDECISION(mPool.mMM_MIL);
  POOLDECISION(mPool.mMM_FST);

  POOLDECISION(mPool.mTNR_CONF);
  POOLDECISION(mPool.mTNR_MMAP);
  POOLDECISION(mPool.mIDI);
  POOLDECISION(mPool.mWT0);
  POOLDECISION(mPool.mWT1);
  POOLDECISION(mPool.mTNR_SO);
  POOLDECISION(mPool.mIMG4O_F0);
  POOLDECISION(mPool.mIMG4O_F1);
  POOLDECISION(mPool.mNRX);
  POOLDECISION(mPool.mIMG2O_INK);
  POOLDECISION(mPool.mIMG3O_RECI);
  POOLDECISION(mPool.mCSMCSO);
  POOLDECISION(mPool.mWPEO);
  POOLDECISION(mPool.mWPETO);
  POOLDECISION(mPool.mWPEO_MEL0_F0);
  POOLDECISION(mPool.mWPEO_MEL0_F1);
  POOLDECISION(mPool.mWPEO_F1);
  POOLDECISION(mPool.mCNRO_F0);
  POOLDECISION(mPool.mCNRO_F1);
  POOLDECISION(mPool.mBOKMO_F0);
  POOLDECISION(mPool.mBOKMO_F1);
  POOLDECISION(mPool.mWPEO_AISEG);
  POOLDECISION(mPool.mF0_MASKO);

  POOLDECISION(mPool.mTRAW_STT);
  POOLDECISION(mPool.mDIP_TUN);
  POOLDECISION(mPool.mPMDP_TUN);
  POOLDECISION(mPool.mPQDIP_TUN);
  POOLDECISION(mPool.mSW_HIST);
  POOLDECISION(mPool.mME_TUN);
  POOLDECISION(mPool.mTRAW_TUN);
  POOLDECISION(mPool.mWPE_TUN);

  MY_LOGI("release main buffer cost (%d)ms", timer.getRunningMS());
  timer.start();
  switch (mReleaseType) {
    case ReleaseType::PARTIAL_RELEASE:
      MY_LOGI("Run partial release");
      releaseThread.join();
      break;
    case ReleaseType::STATIC_RELEASE: {
      MY_LOGI("Run static release");
      if (bufCtrlList.size()) {
        pushPartialBuffer(mPool, bufCtrlList);
        gBufferReleaseHandler.freeBufferList(bufCtrlList);
      }
      break;
    }
    default:
      MY_LOGI("Run normal release");
      releasePartialBuffers(mPool);
      break;
  }
  MY_LOGI("wait partial buffer release cost (%d)ms, use thread(%d)",
          timer.getRunningMS(), mReleaseType);
  #pragma pop_macro("POOLDECISION")
}

void P2GMgr::releasePartialBuffers(PoolTable& table) {
#pragma push_macro("DESTROY")
#define DESTROY(pools) for (auto& p : pools) { p.destroy(); }
  TRACE_FUNC_ENTER();
  P2_CAM_TRACE_CALL(TRACE_DEFAULT);
  table.mFull.destroy();
  DESTROY(table.mIMG2O_FN);
  DESTROY(table.mIMG3O_FN);
  DESTROY(table.mTNRMO_FN);
  DESTROY(table.mVBI_FN);
  TRACE_FUNC_EXIT();
#pragma pop_macro("DESTROY")
}

void P2GMgr::pushPartialBuffer(const PoolTable& table,
                      std::list<BufferPoolCtrl>& list) {
#pragma push_macro("PUSH")
#define PUSH(pools) for (auto& p : pools) { list.emplace_back(p); }
  TRACE_FUNC_ENTER();
  P2_CAM_TRACE_CALL(TRACE_ADVANCED);
  list.emplace_back(table.mFull);
  PUSH(table.mIMG2O_FN);
  PUSH(table.mIMG3O_FN);
  PUSH(table.mTNRMO_FN);
  PUSH(table.mVBI_FN);
  TRACE_FUNC_EXIT();
#pragma pop_macro("PUSH")
}

bool P2GMgr::initPoolSize() {
  TRACE_FUNC_ENTER();
  unsigned layer = mUsage.mMaxLayer;
  MY_LOGF_IF(layer < 2, "MCNR layer cannot be smaller than 2");

  unsigned tnrLayer =
    mIDIRemoval && layer < MCNR::MAX_MCNR_LAYER ? layer :  layer - 1;

  const MCNR::InMode& in = mConfig.mMCNRProperty.mInMode;
  const MCNR::OutMode& out = mConfig.mMCNRProperty.mOutMode;
  const MCNR::MayLostMode& lost = mConfig.mMCNRProperty.mMayLostMode;

  const bool& isInWarp = mConfig.mMCNRProperty.mIsInWarp;
  const bool& isOutMCNR = out == MCNR::OutMode::MCNR;

  size_t p1f1 = (MCNR::needGenP1F1(in, out) || MCNR::mayLostP1F1(lost)) ? 1 : 0;
  size_t wmpf1 = isInWarp && MCNR::needP1F1(in, out) ? 1 : 0;
  size_t wmpme = isInWarp && MCNR::needP1ME(in, out) ? 1 : 0;
  size_t wmpaiseg = isInWarp && mAISegInfo.mUseAISegMask ? 1 : 0;
  size_t wpeof1 = isInWarp && MCNR::needP1F1(in, out) ? 1 : 0;
  size_t wpeoaiseg = isInWarp && mAISegInfo.mUseAISegMask ? 1 : 0;
  size_t needInk = mConfig.mMCNRProperty.mInkMode >= 0 && isOutMCNR ? 1 : 0;
  size_t needAIInk = mConfig.mMCNRProperty.mIsAIInkMode && isOutMCNR ? 1 : 0;
  size_t probeWpeo = mConfig.mMCNRProperty.mProbeDL && isOutMCNR ? 1 : 0;
  size_t wt1Layer = isOutMCNR ? tnrLayer - 1 : 0;
  size_t nrx = mConfig.mMCNRProperty.mUseNRX && isOutMCNR ? 1 : 0;

  size_t round = mBufferRound * mBatchNum;
  size_t lpRnd = round+1;
  // todo: Due to performance issue, we temporarily enlarge the ME buffer count
  size_t meRnd = mBufferRound;
  size_t ppRnd = mUsePPPool ? 2 : lpRnd;
  size_t bokehNeed = mConfig.mMCNRProperty.mIsBokeh ? 1 : 0;
  size_t bokehDebug = mIsNDD && mConfig.mMCNRProperty.mIsBokeh ? 1 : 0;

#define SMVR_REFINE(asis, tobe) \
    static_cast<size_t>(mConfig.mMCNRProperty.mIsSMVR ? tobe : asis)

#define RING_REFINE(asis, tobe) \
    static_cast<size_t>(mConfig.mMCNRProperty.mUseRingBuffer ? tobe : asis)

#define HWME_REFINE(asis) \
    static_cast<size_t>(out == MCNR::OutMode::ME ? 0 : asis)

  size_t p1f0Rnd = MCNR::needGenP1F0(in, out) ? round : 0;
  bool noRT = mConfig.mFullNoRT;
  size_t fullRnd = (mConfig.mMCNRProperty.mProbeDL || mConfig.mNeedFull)
                ? round
                : (mConfig.mMaxOutNum > 2 && noRT) ? P2G_IMG3O_NO_RT_BUF_NUM
                : (mConfig.mMaxOutNum > 2) ? round
                : 0;
  size_t ringRnd = RING_REFINE(round, meRnd);
  size_t trsttRnd = mConfig.mMCNRProperty.mIsEarlyEnque ? ringRnd + 1 : ringRnd;
  size_t meFeatExtra = (mConfig.mProvideME ? 2 : 0);
  size_t sttFeatExtra = (mConfig.mProvideStt ? 2 : 0);
  size_t trawExtra =
    (MCNR::needGenP1F1(in, out) && MCNR::needGenP1ME(in, out)) ? 3 : 0;

  size_t lastReciBufs = static_cast<size_t>(layer == tnrLayer);
  // tnrso use same buffer for all dip module when using idi
  size_t tnrsoBufs = static_cast<size_t>(layer != tnrLayer);
  size_t idiBufs = static_cast<size_t>(layer != tnrLayer);
  // Extra buf if any sensor uses pft/aicolor
  size_t pftBufs = mUsePFTMask ? 1 : 0;
  size_t csmcsoBufs = mAISegInfo.mUseAIColorMask ? 1 : 0;

  if (mOdt_enable) {
    round = round << 1;
    meRnd = meRnd << 1;
    p1f0Rnd = p1f0Rnd << 1;
    fullRnd = fullRnd << 1;
  }

  struct Table {
    LazyImgPool& pool;
    size_t round;
    size_t buf_per_round;
    size_t extra;
  };

  Table table[] = {
    { mPool.mFull,        fullRnd, HWME_REFINE(1),                    0, },
    { mPool.mWMP_F1,      round,  wmpf1,                              0, },
    { mPool.mWMP_ME,      round,  wmpme,                              0, },
    { mPool.mWMP_AISEG,   round,  wmpaiseg,                           0, },
    { mPool.mP1_F0,       p1f0Rnd, HWME_REFINE(1),                    0, },
    { mPool.mP1_F1,       round,  p1f1,                               0, },
    { mPool.mFWME_FST,    meRnd,  2,                                  0, },
    { mPool.mME_GYRO_FST, meRnd,  1,                                  0, },

    // ME / MM
    { mPool.mIMG2O_PFT,     lpRnd,  pftBufs,                     0, },
    { mPool.mME_IN,         lpRnd,  2+pftBufs,         meFeatExtra, },
    { mPool.mME_MV0,        SMVR_REFINE(meRnd, ringRnd),
      SMVR_REFINE(4*2, 4),  meFeatExtra, },
    { mPool.mME_MV1,        SMVR_REFINE(meRnd, ringRnd),
      SMVR_REFINE(4*2, 4),  meFeatExtra, },
    { mPool.mME_FST,        round,  SMVR_REFINE(2*2, 2),         0, },
    { mPool.mME_CONF,       SMVR_REFINE(meRnd, round),
      1 + needInk,          meFeatExtra, },
    { mPool.mME_MMAP,       SMVR_REFINE(meRnd, round),
      1,                    meFeatExtra, },
    { mPool.mME_MMAP_HACK,  meRnd,  SMVR_REFINE(1, 0),           0, },
    { mPool.mME_MMAP_DIP,   1,      1,                           0, },
    { mPool.mME_FMB0,       round,  SMVR_REFINE(2, 1), meFeatExtra, },
    { mPool.mME_FMB1,       round,  SMVR_REFINE(2, 1),           0, },
    { mPool.mME_GYRO,       meRnd,  1,                           0, },
    { mPool.mMM_MIL,        round,  2,                           0, },
    { mPool.mMM_FST,        round,  2,                           0, },

    { mPool.mTNR_CONF,    SMVR_REFINE(meRnd, round),    tnrLayer,     0, },
    { mPool.mTNR_MMAP,    SMVR_REFINE(meRnd, round),    3,            0, },
    { mPool.mIDI,         round,  HWME_REFINE(idiBufs),               0, },
    { mPool.mWT0,         lpRnd,  HWME_REFINE(2),                     0, },
    { mPool.mWT1,         lpRnd,  wt1Layer * 2,                       0, },
    { mPool.mTNR_SO,      lpRnd,  HWME_REFINE(tnrsoBufs),             0, },
    { mPool.mIMG4O_F0,    RING_REFINE(ppRnd, 2), HWME_REFINE(1),      0, },
    { mPool.mIMG4O_F1,    RING_REFINE(lpRnd, 2), HWME_REFINE(1),      0, },
    { mPool.mNRX,         RING_REFINE(round, meRnd), nrx,             0, },
    { mPool.mIMG2O_INK,   round,  needInk,                            0, },
    { mPool.mIMG3O_RECI,  round,  HWME_REFINE(lastReciBufs),          0, },
    { mPool.mCSMCSO,      lpRnd,  csmcsoBufs,                         0, },
    { mPool.mWPEO,        round,  probeWpeo,                          0, },
    { mPool.mWPETO,       round,  probeWpeo,                          0, },
    { mPool.mWPEO_MEL0_F0, round, probeWpeo ,                         0, },
    { mPool.mWPEO_MEL0_F1, round, probeWpeo ,                         0, },
    { mPool.mWPEO_F1,     round,  wpeof1,                             0, },
    { mPool.mWPEO_AISEG,  round,  wpeoaiseg,                          0, },
    { mPool.mF0_MASKO,    round,  probeWpeo,                          0, },
    { mPool.mTRAW_STT,    trsttRnd,
      HWME_REFINE(SMVR_REFINE(1+sttFeatExtra+2, 1)),                  0, },
    { mPool.mDIP_TUN,     meRnd,  HWME_REFINE(layer + bokehNeed),     0, },
    { mPool.mPMDP_TUN,    round,  1,                                  0, },
    { mPool.mPQDIP_TUN,   round,  SMVR_REFINE(1, (needInk?1:0)),      0, },
    { mPool.mSW_HIST,     round,  4,                                  0, },
    { mPool.mME_TUN,      meRnd,  SMVR_REFINE(3, 1),                  0, },
    { mPool.mTRAW_TUN,    meRnd,  5 + trawExtra,                      0, },
    { mPool.mWPE_TUN,     meRnd,  2,                                  0, },
    { mPool.mCNRO_F0,     round,  bokehDebug,                         0, },
    { mPool.mCNRO_F1,     round,  bokehNeed,                          0, },
    { mPool.mBOKMO_F0,    round,  bokehDebug,                         0, },
    { mPool.mBOKMO_F1,    round,  bokehNeed,                          0, },
  };
  for (const Table& t : table) {
    t.pool.addNeed(t.round * t.buf_per_round + t.extra);
    t.pool.setAutoAllocateCount(t.buf_per_round);
  }

  struct MSTable {
    MCNRPoolArray& pools;
    size_t round;
    size_t buf_per_round;
    unsigned beginIndex;
  } msTable[] = {
    { mPool.mIMG2O_FN,  round,               needAIInk, 0, },
    { mPool.mIMG3O_FN,  RING_REFINE(round, meRnd),   3, 1, },
    { mPool.mTNRMO_FN,  RING_REFINE(round, meRnd),   1, 1, },
    { mPool.mVBI_FN,    RING_REFINE(round, meRnd),   1, 1, },
  };
  if (isOutMCNR) {
    for (const MSTable& t : msTable) {
      for (unsigned i = t.beginIndex; i < mUsage.mMaxLayer; ++i) {
        t.pools[i].addNeed(t.round * t.buf_per_round);
        t.pools[i].setAutoAllocateCount(t.buf_per_round);
      }
    }
    if (nrx) mPool.mIMG3O_FN[1].addNeed(1);
  }

  TRACE_FUNC_EXIT();
  return true;
}

void P2GMgr::allocateBuffer(const std::atomic<bool>& abort,
                            const Usage& usage, PoolTable& table) {
  TRACE_FUNC_ENTER();
  P2_CAM_TRACE_CALL(TRACE_DEFAULT);

  BufferPoolCtrl* singleTable[] = {
    &table.mFull,
    &table.mWMP_F1,
    &table.mWMP_ME,
    &table.mWMP_AISEG,
    &table.mP1_F0,
    &table.mP1_F1,
    &table.mFWME_FST,
    &table.mME_GYRO_FST,

    // ME / MM
    &table.mIMG2O_PFT,
    &table.mME_IN,
    &table.mME_MV0,
    &table.mME_MV1,
    &table.mME_FST,
    &table.mME_CONF,
    &table.mME_MMAP,
    &table.mME_MMAP_HACK,
    &table.mME_MMAP_DIP,
    &table.mME_FMB0,
    &table.mME_FMB1,
    &table.mME_GYRO,
    &table.mMM_MIL,
    &table.mMM_FST,

    &table.mTNR_CONF,
    &table.mTNR_MMAP,
    &table.mIDI,
    &table.mWT0,
    &table.mWT1,
    &table.mTNR_SO,
    &table.mIMG4O_F0,
    &table.mIMG4O_F1,
    &table.mNRX,
    &table.mIMG2O_INK,
    &table.mIMG3O_RECI,
    &table.mCSMCSO,
    &table.mWPEO,
    &table.mWPETO,
    &table.mWPEO_MEL0_F0,
    &table.mWPEO_MEL0_F1,
    &table.mWPEO_F1,
    &table.mWPEO_AISEG,
    &table.mF0_MASKO,
    &table.mTRAW_STT,
    &table.mDIP_TUN,
    &table.mPMDP_TUN,
    &table.mPQDIP_TUN,
    &table.mSW_HIST,
    &table.mME_TUN,
    &table.mTRAW_TUN,
    &table.mWPE_TUN,
    &table.mCNRO_F0,
    &table.mCNRO_F1,
    &table.mBOKMO_F0,
    &table.mBOKMO_F1,
  };

  MCNRPoolArray* multiTable[] = {
    &table.mIMG2O_FN,
    &table.mIMG3O_FN,
    &table.mTNRMO_FN,
    &table.mVBI_FN,
  };

  unsigned count = 0;
  do {
    count = 0;
    for (const auto& pool : singleTable) {
      if (abort) {
        break;
      }
      count += pool->autoAllocate();
    }

    for (const auto& pools : multiTable) {
      for (unsigned i = 0; i < usage.mMaxLayer; ++i) {
        if (abort) {
          break;
        }
        count += (*pools)[i].autoAllocate();
      }
    }
  } while (count && !abort);

  TRACE_FUNC_EXIT();
}

bool P2GMgr::initEngine() {
  bool ret = true;
  for (const auto& it : mMCNRUsageMap) {
    const auto& sID = it.first;
    mEngines.emplace(sID, PathEngine(mUser));
    PathEngine& engine = mEngines[sID];
    PathEngine::Config config;
    config.mSensorID = sID.i32();
    config.mFPS = mConfig.mFPS;
    config.mPrevFps = mConfig.mPrevFps;
    config.mIsSMVR = mConfig.mMCNRProperty.mIsSMVR;
    config.mIsBokeh = mConfig.mMCNRProperty.mIsBokeh;
    config.mMaxInSize = mConfig.mMaxInSize;
    config.mMCNRPlat = mMCNRPlat;
    config.mMCNRUsage = it.second;
    config.mProvideME = mConfig.mProvideME;
    config.mProvideStt = mConfig.mProvideStt;
    config.mIsGroupA = (mConfig.mType == IP2GMgr::Config::TYPE_PREVIEW);
    config.mIsGroupB = (mConfig.mType == IP2GMgr::Config::TYPE_RECORD);
    config.mUseNRX = mConfig.mMCNRProperty.mUseNRX;
    config.mUseNRXCost = mConfig.mMCNRProperty.mUseNRXCost;
    config.mNeedCost = mConfig.mMCNRProperty.mCostInfo.mNeedCost;
    config.mUseZeroTNRWO = mConfig.mMCNRProperty.mUseZeroTNRWO;
    config.mUseRingBuffer = mConfig.mMCNRProperty.mUseRingBuffer;
    config.mIsNDD = mIsNDD;
    config.mIsODT = mOdt_enable;
    config.mIsSecure = mConfig.mIsSecure;
    config.mIsSeqEnque = mSeqEnq;
    config.mUseHWMM = mMCNRPlat.mHasHWMM && it.second.mConfig.mUseHWMM;
    config.mUseHWMMGyro = config.mUseHWMM && !!mForceHwMMGyro;
    config.mUsePFT = it.second.mConfig.mUsePFT;
    config.mIDIRemoval = mIDIRemoval;
    config.mUseTncPrev = mForceTncCurr ? 0 : it.second.mConfig.mPreviousTNC;
    bool csmcsoN1For60Fps = mConfig.mMCNRProperty.mUseCsmcsoN1For60Fps;
    config.mUseCsmcsoN2 = (mForceCsmcsoN2 || (mConfig.mFPS == 60 &&
                                              !csmcsoN1For60Fps)) ? 1 :
                          0;
    ret = engine.init(config, mPool) && ret;
  }
  return ret;
}

void P2GMgr::uninitEngine() {
  P2_CAM_TRACE_CALL(TRACE_DEFAULT);
  for (auto& it : mEngines) {
    it.second.uninit();
  }
  mEngines.clear();
}

bool P2GMgr::initISPMetaInfoHelper() {
  mISPFrameInfoUtil = std::make_unique<ISPFrameInfoUtil>();
  return mISPFrameInfoUtil != nullptr;
}

void P2GMgr::uninitISPMetaInfoHelper() {
  mISPFrameInfoUtil = nullptr;
}

bool P2GMgr::initP2Skip() {
  SkipMgr::Config config;
  static const bool forceStopMode =
      PPUtil::property_get_bool(KEY_FORCE_P2SKIP_MODE, false);
  config.mMode = (mConfig.mMCNRProperty.mIsSMVR ||
                  forceStopMode) ?
                 SKIP_MODE::STOP : SKIP_MODE::NORMAL;
  config.mUser = mUser.c_str();
  config.mIsNDD = mIsNDD;
  mSkipMgr = std::make_unique<SkipMgr>();
  if (mSkipMgr) {
    mSkipMgr->config(config);
    return true;
  }
  return false;
}

void P2GMgr::uninitP2Skip() {
  mSkipMgr = nullptr;
}

bool P2GMgr::initImgStreamCtrlMetaUtil() {
  ImgStreamCtrlMetaUtil::CtrlMeta_Config cfg;
  cfg.mSeqEnque = mSeqEnq;
  for (const auto& it : mMCNRUsageMap) {
    cfg.mSensorIds.emplace_back(it.first);
  }
  mCtrlMetaUtil = std::make_shared<ImgStreamCtrlMetaUtil>();
  if (mCtrlMetaUtil) {
    return mCtrlMetaUtil->config(cfg);
  }
  return false;
}

void P2GMgr::uninitImgStreamCtrlMetaUtil() {
  mCtrlMetaUtil = nullptr;
}

void P2GMgr::startBufferThread() {
  mBufferThreadAbort = false;
  mBufferThread = std::thread(allocateBuffer,
                              std::cref(mBufferThreadAbort), std::cref(mUsage),
                              std::ref(mPool));
}

void P2GMgr::stopBufferThread() {
  mBufferThreadAbort = true;
  if (mBufferThread.joinable()) {
    mBufferThread.join();
  }
}

MSize P2GMgr::refineAlign(const MSize& hint) const {
  TRACE_FUNC_ENTER();
  constexpr unsigned align = 63;
  MSize size = hint;
  size.w = (hint.w + align) & ~align;
  size.h = (hint.h + align) & ~align;
  TRACE_FUNC_EXIT();
  return size;
}

BufferPoolCtrl P2GMgr::createOdtPool(const char* name,
                                     const PoolEnum& poolEnum,
                                     LazyImg& img) {
  auto bufptr = img->getBufferPtr();
  if (!bufptr) {
    MY_LOGW("%s can't create pool because get null BufferPtr ", name);
    return BufferPoolCtrl();
  }

  auto fmt = img->getImgFormat();
  auto colorspace = static_cast<mcam::Dataspace>(bufptr->getColorSpace());
  size_t bufCnt = mBufferRound << 1;
  std::vector<MUINT32> strides;

  bool needFat = isUFBC(img) ? false : true;
  const PoolAttr IMG = { .mAlign = false, .mBatch = false,
                         .mSingle = true, .mFat = needFat};

  for (size_t i = 0; i < bufptr->getPlaneCount(); i++) {
    strides.emplace_back(bufptr->getBufStridesInBytes(i));
  }
  auto pool = createPool(IMG, poolEnum, name,
      bufptr->getImgSize(), static_cast<NSCam::EImageFormat>(fmt),
      colorspace, strides);
  pool.addNeed(bufCnt);
  pool.setAutoAllocateCount(bufCnt);
  pool.autoAllocate();

  return pool;
}

BufferPoolCtrl P2GMgr::createPool(const PoolAttr& attr,
                                  const PoolEnum& poolEnum,
                                  const char* name,
                                  const MSize& size,
                                  const EImageFormat& fmt,
                                  const Dataspace& colorspace,
                                  const std::vector<MUINT32>& strides) const {
  TRACE_FUNC_ENTER();
  std::shared_ptr<IBufferPool> pool;
  PoolConfig config;
  if (!size.size()) {
    MY_LOGW("invalid size %s(%dx%d)", name, size.w, size.h);
    return BufferPoolCtrl();
  }

  config.pixelAlign = attr.mAlign ? PixelAlign::ALIGN_64_PIXEL
                                  : PixelAlign::NONE;
  config.size = attr.mAlign ? refineAlign(size) : size;
  config.format = fmt;
  config.usage = PoolConfig::USAGE_HW_AND_SW;
  config.strideByteAlign = attr.mStrideAlign;
  config.singleBuffer = attr.mSingle ? MTRUE : MFALSE;
  config.needFat = attr.mFat;
  if (strides.size()) config.strideHint = std::move(strides);

  if (mUsePoolCB) {
    if (attr.mNeedRegisterFWMVP) {
      config.allocateCB =
        [=](const mcam::IImageBuffer* img, const PoolConfig::CBParam& param) {
          this->allocateCB(img, param);
          if (this->mFWMVPAdapter) {
            this->mFWMVPAdapter->registerBuffer(img, param.mTotalHeapSize);
          }
        };
    } else {
      config.allocateCB = allocateCB;
    }

    config.releaseCB = releaseCB;
  }
  config.color = (colorspace != Dataspace::UNKNOWN) ? colorspace :
                                                      mConfig.mColorSpace;
  if (mConfig.mIsSecure && mSecPolicy.needSecure(poolEnum)) {
    config.secType = mConfig.mSecType;
    pool = SecureBufferPool::create(mUser.c_str(), name, config);
  } else if ((mBatchNum > 1) && attr.mBatch) {
    config.batchNum = mBatchNum;
    pool = BatchBufferPool::create(mUser.c_str(), name, config);
  } else if (attr.mPingPong) {
    pool = ResizableBufferPool::create(mUser.c_str(), name, config);
  } else if (mUseFatPool && attr.mFat) {
    pool = FatImageBufferPool::create(mUser.c_str(), name, config);
  } else {
    pool = ImageBufferPool::create(mUser.c_str(), name, config);
  }

  TRACE_FUNC_EXIT();
  return pool;
}

LazyImg P2GMgr::makeZeroImg(const BufferPoolCtrl& pool,
                            const MSize& size) const {
  TRACE_FUNC_ENTER();
  LazyImg img;
  if (mState == State::READY) {
    img = GImg::make(pool.getPool(), GImg::ERASE, OutAttr(size));
  }
  TRACE_FUNC_EXIT();
  return img;
}

LazyImg P2GMgr::makeSWZeroImg(const BufferPoolCtrl& pool,
                              const MSize& size) const {
  TRACE_FUNC_ENTER();
  LazyImg img;
  if (mState == State::READY) {
    img = GImg::make(pool.getPool(), GImg::SW_ERASE, OutAttr(size));
  }
  TRACE_FUNC_EXIT();
  return img;
}

MRectF P2GMgr::calF0Roi(const FrameSetting& setting,
                        const MCNR::P2Usage& p2Usage) {
  TRACE_FUNC_ENTER();
  MRectF out = setting.mPassData->mZoomROI;
  const MRectF& warpCrp = setting.mPassData->mP1F0Desc.mInlineTrans.mWarpCrop;
  const MRectF& dstZoomRoi =
          setting.mPassData->mP1F0Desc.mInlineTrans.mWarpZoomRoi;
  if (setting.mPassData->mZoomROIDomain == ZOOM_DOMAIN_P1F0
          && (validCrop(warpCrp) || validCrop(dstZoomRoi))) {
    DomainTransform trans;
    if (validCrop(dstZoomRoi)) {
      trans.accumulate("p2gf0", setting.mPassData->mLog,
                       out, dstZoomRoi, MSizeF(p2Usage.mFnSizes[0]));
    } else {
      trans.accumulate("p2gf0", setting.mPassData->mLog,
                     p2Usage.mP1F0Size, warpCrp, p2Usage.mFnSizes[0]);
    }
    out = trans.applyTo(out);
  }
  TRACE_FUNC_EXIT();
  return out;
}

void P2GMgr::printCATLog(const MCNR::P2UsageMap& usages) const {
  if (CamAutoTestLogger::checkEnable()) {
    for (const auto& it : usages) {
      const auto& fn = it.second.mFnSizes;
      MSize me0 = it.second.mME.mL0Size;
      unsigned idiLayer = it.second.mIDILayer;
      unsigned idi2Layer = (idiLayer > 0)
                            ? (idiLayer -1)
                            : 0;
      MSize idi = it.second.mIDISize;
      MSize idi2 = fn[idi2Layer];
      MSize min1 = it.second.mMIN1;
      MSize min2 = it.second.mMIN2;
      const auto& usage = it.second;
      const auto& me = usage.mME;
      const auto& ds = usage.mConfig.mDSMode == MCNR::DSMode::D4  ? 4 :
                       usage.mConfig.mDSMode == MCNR::DSMode::D42 ? 42 :
                       usage.mConfig.mDSMode == MCNR::DSMode::D2  ? 2 : 0;
      CAT_LOGD("[CAT][MCNR] sid:%d me0_w:%d me0_h:%d "
               "idiL:%d idi_w:%d idi_h:%d min1_w:%d min1_h:%d "
               "idi2L:%d idi2_w:%d idi2_h:%d min2_w:%d min2_h:%d "
               "p1f0_w:%d p1f0_h:%d p2f0_w:%d p2f0_h:%d "
               "inWarp:%d pft_orig:%d pft_fin:%d ds:%d preview:%d "
               "p1me_w:%d p1me_h:%d me1_w:%d me1_h:%d mil_w:%d mil_h:%d "
               "conf_w:%d conf_h:%d mv0_w:%d mv0_h:%d mv1_w:%d mv1_h:%d "
               "fmb0_w:%d fmb0_h:%d fmb1_w:%d fmb1_h:%d mmap_w:%d mmap_h:%d "
               "hwmm:%d ",
               it.first.u32(), me0.w, me0.h,
               idiLayer, idi.w, idi.h, min1.w, min1.h,
               idi2Layer, idi2.w, idi2.h, min2.w, min2.h,
               usage.mP1F0Size.w, usage.mP1F0Size.h, fn[0].w, fn[0].h,
               usage.mProperty.mIsInWarp,
               mConfig.mMCNRConfigs.at(it.first).mUsePFT, usage.mConfig.mUsePFT,
               ds, !!mConfig.mMCNRInSizes.at(it.first).mP1ME,
               usage.mP1MESize.w, usage.mP1MESize.h, me.mL1Size.w, me.mL1Size.h,
               me.mMILSize.w, me.mMILSize.h, me.mConfSize.w, me.mConfSize.h,
               me.mMV0Size.w, me.mMV0Size.h, me.mMV1Size.w, me.mMV1Size.h,
               me.mFmb0Size.w, me.mFmb0Size.h, me.mFmb1Size.w, me.mFmb1Size.h,
               me.mMMapSizes[0].w, me.mMMapSizes[0].h,
               it.second.mConfig.mUseHWMM);
    }
  }
}

void P2GMgr::prepareMESyncHandler(FrameSetting& setting,
    const std::shared_ptr<MEProdImp>& meProd) {
  TRACE_FUNC_ENTER();

  setting.mpMEInfo = std::make_shared<MEInfo>();

  auto& sensorContextMap = mSensorContextMap;
  std::function<GSyncCall::Fn> fn_hwme_b_CB =
    [setting, meProd,
     &mMCNRUsageMap = std::as_const(mMCNRUsageMap)]() {
      uint32_t sID = setting.mSensorID.u32();
      bool ret = true;
      if (ret && meProd == NULL) {
        MY_LOGE("meProd: !!err: meProd == NULL");
        ret = false;
      }

      int32_t logLevel = meProd ? meProd->getLogLevel() : 0;
      MY_LOGD_IF(logLevel >= 1, "meProd: [fn_hwme_b_CB] +");

      auto timestamp = setting.mPassData->mTimestamp;
      ret = ret && setting.mpMEInfo && timestamp && setting.mpMEInfo->isValid();
      if (ret) {
        MEResHolder meRes;
        meRes.mReserved_1 = setting.mpMEInfo->mME_L1;
        meRes.mReserved_2 = setting.mpMEInfo->mME_A_MV_L1;
        meRes.mReserved_3 = setting.mpMEInfo->mME_B_MV_L0;
        meRes.mReserved_4 = setting.mpMEInfo->mME_CONF;
        meRes.mReserved_5 = setting.mpMEInfo->mME_B_FMB_L0;
        meRes.mTimestamp = timestamp;
        meRes.mFrameNo = setting.mPassData->mLog.getLogMWFrameID();
        meRes.mME_MMAP = setting.mpMEInfo->mME_MMAP;
        meRes.mME_L0_Size = mMCNRUsageMap.at(setting.mSensorID).mME.mL0Size;
        meRes.mHasReserved_1 = setting.mpMEInfo->mHasHWMEL1;

        if (!meProd->pushMEInfo(meRes)) {
          MY_LOGW("meProd: !!warn: pushMEInfo failed: sID(%u)", sID);
        }
      } else {
        MY_LOGW("meProd: !!warn: mpMEInfo NG: "
          "ts(%" PRId64 "), mpMEInfo(%p), ME_L1(%p), "
          "ME_A_MV_L1(%p), ME_B_MV_L0(%p), "
          "ME_CONF(%p), ME_B_FMB_L0(%p), ME_MMAP(%p), HasHWMEL1(%d)",
          timestamp, setting.mpMEInfo.get(),
          setting.mpMEInfo ? setting.mpMEInfo->mME_L1.get() : NULL,
          setting.mpMEInfo ? setting.mpMEInfo->mME_A_MV_L1.get() : NULL,
          setting.mpMEInfo ? setting.mpMEInfo->mME_B_MV_L0.get() : NULL,
          setting.mpMEInfo ? setting.mpMEInfo->mME_CONF.get() : NULL,
          setting.mpMEInfo ? setting.mpMEInfo->mME_B_FMB_L0.get() : NULL,
          setting.mpMEInfo ? setting.mpMEInfo->mME_MMAP.get() : NULL,
          setting.mpMEInfo ? setting.mpMEInfo->mHasHWMEL1 : 0);

        ret = false;
      }
      MY_LOGD_IF(logLevel >= 1, "meProd: [fn_hwme_b_CB] -");
    };

  setting.mNotifyHWME_B_CB = P2G::GSyncCall::make("me_b_CB",
                                setting.mReqNo, fn_hwme_b_CB);
  TRACE_FUNC_EXIT();
}

void P2GMgr::prepareSttSyncHandler(FrameSetting& setting,
    const std::shared_ptr<SttProdImp>& sttProd) {
  TRACE_FUNC_ENTER();

  setting.mpSttInfo = std::make_shared<SttInfo>();

  auto& sensorContextMap = mSensorContextMap;
  std::function<GSyncCall::Fn> fn_dsCur_CB =
    [setting, sttProd]() {
      uint32_t sID = setting.mSensorID.u32();
      bool ret = true;
      if (ret && sttProd == NULL) {
        MY_LOGE("sttProd: !!err: sttProd == NULL");
        ret = false;
      }

      int32_t logLevel = sttProd ? sttProd->getLogLevel() : 0;
      MY_LOGD_IF(logLevel >= 1, "sttProd: [fn_dsCur_CB] +");

      auto timestamp = setting.mPassData->mTimestamp;
      ret = ret && setting.mpSttInfo && timestamp &&
                   setting.mpSttInfo->isValid();
      if (ret) {
        syncCache(setting.mpSttInfo->mTrawStt, mcam::eCACHECTRL_INVALID);

        SttResHolder sttRes;
        sttRes.mTrawStt = setting.mpSttInfo->mTrawStt;
        sttRes.mTimestamp = timestamp;
        sttRes.mFrameNo = setting.mPassData->mLog.getLogMWFrameID();

        if (!sttProd->pushSttInfo(sttRes)) {
          MY_LOGW_IF(logLevel >= 1, "sttProd: !!warn: pushSttInfo failed: "
              "sID(%u)", sID);
        }
      } else {
        MY_LOGW_IF(logLevel >= 1, "sttProd: !!warn: mpSttInfo NG: "
          "ts(%" PRId64 "), TRAW_STT(%p) ",
          timestamp,
          setting.mpSttInfo ? setting.mpSttInfo->mTrawStt.get() : NULL);

        ret = false;
      }
      MY_LOGD_IF(logLevel >= 1, "sttProd: [fn_dsCur_CB] -");
    };

  setting.mNotifyDSCur_CB = P2G::GSyncCall::make("dsCurCB",
                                setting.mReqNo, fn_dsCur_CB);
  TRACE_FUNC_EXIT();
}

void P2GMgr::updateSwitchCache(MCNR::SwitchCache& cache, const IO& io,
                               const Feature::ILog &log) {
  if (mConfig.mMCNRProperty.mSupportTNROff ||
      mConfig.mMCNRProperty.mSupportSS) {
    bool forceOff = io.mFrameSetting.mTNROff;
    MUINT32 sID = io.mFrameSetting.mSensorID.u32();
    MINT32 iso = io.mFrameSetting.mPassData->mISO;
    bool isoAllow = (iso >= cache.mIsoH) || (cache.mRun && iso >= cache.mIsoL);
    cache.mLastRun = cache.mRun;
    cache.mRun = !forceOff && isoAllow;
    MY_S_LOGI_IF((cache.mLastRun != cache.mRun) || !cache.mInit, log,
                "sID(%d) iso(%d) forceOff(%d) "
                "LowPowerSwitch (%d)->(%d) isoH(%d)",
                 sID, iso, forceOff, !cache.mLastRun, !cache.mRun, cache.mIsoH);
    if (iso <= 0) {
      MY_S_LOGW(log, "iso(%d) error, run = lastRun(%d)", iso, cache.mLastRun);
      cache.mRun = cache.mLastRun;
    }
    cache.mInit = true;
    if (mPrintIO) {
      PPUtil::AutoLog printer(MAKE_PRINTER_D());
      printer.print("%s sID(%d) iso(%d) forceOff(%d)",
                    log.getLogStr(), sID, iso, forceOff);
      cache.print(printer, " SwitchCache:");
    }
  } else {
    cache.mRun = true;
    cache.mLastRun = cache.mRun;
  }
}

void P2GMgr::updateStaticPassValue(const FrameSetting& setting,
                                   const MCNR::P2Usage& p2Usage) {
  auto& mStaticPassValue = mStaticPassValueMap[setting.mSensorID];

  if (!mStaticPassValue) {
    mStaticPassValue = std::make_shared<StaticPassValue>();

    mStaticPassValue->mDSMode = p2Usage.mConfig.mDSMode;
    mStaticPassValue->mHwIspVer = mMCNRPlat.mHwIspVer;
    mStaticPassValue->mF0DipInSize = p2Usage.mFnSizes[0];
    mStaticPassValue->mF1DipInSize = p2Usage.mFnSizes[1];
    mStaticPassValue->mP1F1Size = p2Usage.mP1F1Size;
    mStaticPassValue->mME0Size = p2Usage.mME.mL0Size;
    mStaticPassValue->mWMPSize = p2Usage.mWMPSize;
    mStaticPassValue->mGyroMVSize = mGyroMVSize;
    mStaticPassValue->mIsNDD = mIsNDD;
    mStaticPassValue->mIsInlineWarp = p2Usage.mProperty.mIsInWarp;
    mStaticPassValue->mPFTEnable = p2Usage.mConfig.mUsePFT;
    mStaticPassValue->mMMG_Mode = p2Usage.mConfig.mUseHWMM;
    mStaticPassValue->mIDIRemoval = mIDIRemoval;
    mStaticPassValue->mUseNRXCost = p2Usage.mProperty.mUseNRXCost;
    mStaticPassValue->mIsOutME = p2Usage.mIOInfo.mIsOutME;
    mStaticPassValue->mIsPureME = p2Usage.mIOInfo.mIsPureME;
    mStaticPassValue->mDisableAPL = !mMCNRPlat.mHasHWMEL1;

    mStaticPassValue->mConfScaleRatio = p2Usage.mME.mConfScaleRatio;
    mStaticPassValue->mCostInfo = p2Usage.mProperty.mCostInfo;
    mStaticPassValue->mMmapDs1Zero = mMmapDs1ZeroCur;
    mStaticPassValue->mOdtUtil = mOdtMap[setting.mSensorID];
    mStaticPassValue->mSensorFmtOrder =
      mConfig.mCamInfoMap[setting.mSensorID.u32()].sensorFormatOrder;
  }
}

FrameSetting P2GMgr::resetFrameSetting(const IO& io,
                                        MCNR::SwitchCache& switchCache,
                                        const MCNR::P2Usage& p2Usage,
                                        const SENSOR_ID sID) {
  TRACE_FUNC_ENTER();
  bool dynSize = mConfig.mMCNRProperty.mEnDynSize;
  bool earlyEnq = mConfig.mMCNRProperty.mIsEarlyEnque;
  bool resetSensor = (io.mFrameSetting.mSensorID != io.mLoopIn->mSensorID);
  bool resetSize = false;
  FrameSetting setting = io.mFrameSetting;
  const PassData& pass = io.mFrameSetting.mPassData;

  setting.mReqNo = pass->mLog.getLogRequestID();
  setting.mTNRFrameNo = std::min<unsigned>(io.mLoopIn->mTNRFrameNo, 255);
  if (io.mFrameSetting.mInSize != io.mLoopIn->mInSize) {
    if (!dynSize) {
      MY_LOGE("%s %s: EnDynSize is (%d) but in size changed (%dx%d)=>(%dx%d)",
             pass->mLog.getLogStr(), mUser.c_str(), dynSize,
             io.mLoopIn->mInSize.w, io.mLoopIn->mInSize.h,
             io.mFrameSetting.mInSize.w, io.mFrameSetting.mInSize.h);
    }
    resetSize = dynSize;
  }

  if (resetSensor) {
    auto res = std::find_if(std::begin(mMmapDs1Zeros), std::end(mMmapDs1Zeros),
      [&p2Usage](const std::pair<MSize, LazyImg>& p) {
        return p.first == p2Usage.mME.mL0Size;
      });

    if (res != std::end(mMmapDs1Zeros)) {
      mMmapDs1ZeroCur = res->second;
    } else {
      auto pair = mMmapDs1Zeros.emplace_back(
        p2Usage.mME.mL0Size,
        makeZeroImg(mPool.mME_MMAP_DIP, p2Usage.mME.mMMapSizes[2]));
      mMmapDs1ZeroCur = pair.second;
    }
  }

  MBOOL resetME = !p2Usage.mIOInfo.mNeedGenP1ME && !io.mIn.mP1_ME_PREV &&
                  !p2Usage.mProperty.mIsInWarp && !p2Usage.mIOInfo.mMayLostP1ME;
  MBOOL turnOnSwitch =
    p2Usage.mConfig.mLowPowerMode != MCNR::LowPowerMode::OFF &&
    switchCache.isSwitchOn();
  if (resetSize || setting.mResetTNR || setting.mTNRFrameNo == 0
      || turnOnSwitch || resetSensor || resetME) {
    MY_LOGI("%s %s: Enter Reset! TNR(%d): #(%d) reset(%d) size change(%d)"
            "  sID(%d->%d) turnOnSwitch(%d) resetME(%d)",
            pass->mLog.getLogStr(), mUser.c_str(), switchCache.mRun,
            setting.mTNRFrameNo, setting.mResetTNR, resetSize,
            io.mLoopIn->mSensorID.u32(), io.mFrameSetting.mSensorID.u32(),
            turnOnSwitch, resetME);
    setting.mResetTNR = true;
    setting.mTNRFrameNo = 0;
    updateStaticPassValue(setting, p2Usage);

    if (mAISegInfo.mUseAISegMask & (1 << (sID.u32() & 0x1F))) {
      aiseg_info_in_t aiSegInfoIn;
      aiseg_info_out_t aiSegInfoOut;
      aiSegInfoIn.p2_size = p2Usage.mP1F0Size;
      mAisegHalMap[sID]->queryInfo(aiSegInfoIn, aiSegInfoOut);
      mAISegInfo.mAiSegMapIdx = aiSegInfoOut.p2_map_index;
      mAISegInfo.mAISegEnable =
                      aiSegInfoOut.enable &&
                      (mAISegInfo.mAiSegMapIdx != AISEG_MAP_NOT_SUPPORT) &&
                      (mAISegInfo.mAiSegMapIdx < AISEG_MAP_INDEX_NUM);
      mAISegInfo.mAIColorEnable =
                      mAISegInfo.mAISegEnable &&
                      (mAISegInfo.mUseAIColorMask & (1 << (sID.u32() & 0x1F)));
      if (mAISegInfo.mAISegEnable && !mAISegInfo.mHasRegisterAISeg) {
        mUserAiSeg += std::string(mUser.c_str()) + "_" +
                      std::to_string(sID.u32());
        mAisegContainer->register_user(mUserAiSeg.c_str());
        mAISegInfo.mHasRegisterAISeg = true;
      }
    } else {
      mAISegInfo.mAISegEnable = false;
      mAISegInfo.mAIColorEnable = false;
    }
    MY_LOGI("After Reset. AISegEnable(%d), AIColorEnable(%d), AISegMapIdx(%d)",
            mAISegInfo.mAISegEnable, mAISegInfo.mAIColorEnable,
            mAISegInfo.mAiSegMapIdx);

    if (mUsePPPool) {
      auto& in4O_F0_R = mImg4oF0Static.mIMG4O_F0_R;
      auto& in4O_F0_W = mImg4oF0Static.mIMG4O_F0_W;
      if (!mImg4oF0Static.valid()) {
        if (!in4O_F0_R) {
          MY_LOGD("in4O_F0_R = nullptr, pool available(%u)",
                  mPool.mIMG4O_F0.getPool()->peakAvailableSize());
          in4O_F0_R = mPool.mIMG4O_F0.getPool()->requestIIBuffer();
        }
        if (!in4O_F0_W) {
          MY_LOGD("in4O_F0_W = nullptr, pool available(%u)",
                  mPool.mIMG4O_F0.getPool()->peakAvailableSize());
          in4O_F0_W = mPool.mIMG4O_F0.getPool()->requestIIBuffer();
        }
      }

      {
        auto remake = in4O_F0_R->remakeBuffer(p2Usage.mFnSizes[0]);
        in4O_F0_R = remake ? remake : in4O_F0_R;
      }

      {
        auto remake = in4O_F0_W->remakeBuffer(p2Usage.mFnSizes[0]);
        in4O_F0_W = remake ? remake : in4O_F0_W;
      }
    }
  }

  setting.mAISegEnable = mAISegInfo.mAISegEnable;
  setting.mAIColorEnable = mAISegInfo.mAIColorEnable;
  setting.mResetTNC = resetSensor || setting.mResetTNC;
  setting.mTNROff = !switchCache.mRun &&
                    p2Usage.mConfig.mLowPowerMode == MCNR::LowPowerMode::VLPNR;
  setting.mLowPowerSwitch = !switchCache.mRun;
  setting.mpGSyncMonitor = mpGSyncMonitor;

  TRACE_FUNC_EXIT();
  return setting;
}
void P2GMgr::updateFrameSetting(IO& io,
                                const MCNR::P2Usage& p2Usage) {
  TRACE_FUNC_ENTER();
  FrameSetting& setting = io.mFrameSetting;
  PassData_write pass = makePassData(io.mFrameSetting.mPassData);

  pass->mStaticPassValue = mStaticPassValueMap.at(setting.mSensorID);

  if (mAISegInfo.mAISegEnable) {
    if (io.mIn.mAISEGMAP && io.mIn.mAISEGMAP->getBufferPtr()) {
      setting.mAISegMapValid = io.mIn.mAISEGMAP->isBufValid();
      pass->mAisegInfo = io.mIn.mAISEGMAP->getAISegInfo();
      if (mPrintIO) {
        PPUtil::AutoLog log(MAKE_PRINTER_I());
        pass->mAisegInfo->print(log);
      }
    } else {
      MY_LOGF("Fatal error! io.mIn.mAISEGMAP(%d) or AISegMap(%d) is null",
              !!io.mIn.mAISEGMAP, !!io.mIn.mAISEGMAP->getBufferPtr());
    }
  }

  pass->mF0DipZoomROI = calF0Roi(setting, p2Usage);
  if (MCNR::hasMCNR(pass->mStaticPassValue->mDSMode)) {
    const auto& f0 = pass->mF0DipZoomROI;
    unsigned ratio = p2Usage.mF0DsRatio;
    pass->mF1DipZoomROI = MRectF(MPointF(f0.p.x / ratio, f0.p.y / ratio),
                                 MSizeF(f0.s.w / ratio, f0.s.h / ratio));
  }
  pass->mTuningAction = (pass->mTuningAction == -1)? mTuningAction :
                                                     pass->mTuningAction;
  pass->mNDDData.action = static_cast<int>(pass->mTuningAction);
  pass->mCtrlMetaUtil = mCtrlMetaUtil;

  setting.mPassData = pass;
  if (!setting.mPassData->mP1F0Desc.mWarpInfo.valid()) {
    if (mConfig.mMCNRProperty.mIsInWarp) {
      pass->mP1F0Desc.mWarpInfo =
        prepareInlineWarpInfo(io.mIn.mWMP_F0, setting, p2Usage);
    } else {
      pass->mP1F0Desc.mWarpInfo.mInSize = p2Usage.mP1F0Size;
      pass->mP1F0Desc.mWarpInfo.mOutSize = p2Usage.mFnSizes[0];
    }
  }

  if (mConfig.mProvideME) {
    SensorContextPtr ctx = mSensorContextMap.find(setting.mSensorID);
    const std::shared_ptr<MEProdImp>& meProd = ctx ? ctx->mMEProd : NULL;
    if (meProd) {
      prepareMESyncHandler(setting, meProd);
    } else {
      MY_LOGE("meProd: !!err: sID(%u), sensorContext(%p), meProd(%p)",
        setting.mSensorID.u32(), ctx.get(), meProd.get());
    }
  }

  if (mConfig.mProvideStt) {
    SensorContextPtr ctx = mSensorContextMap.find(setting.mSensorID);
    const std::shared_ptr<SttProdImp>& sttProd = ctx ? ctx->mSttProd : NULL;
    if (sttProd) {
      prepareSttSyncHandler(setting, sttProd);
    } else {
      MY_LOGE("sttProd: !!err: sID(%u), sensorContext(%p), sttProd(%p)",
              setting.mSensorID.u32(), ctx.get(), sttProd.get());
    }
  }

  if (mBatchTuning) {
    const auto &frameMeta = pass->mISPFrameMetaInfo = mISPFrameInfoUtil->update(
        setting, p2Usage.mDSInfos[0], p2Usage.mConfig.mLowPowerMode);
    const auto& mcnr_isp_info = frameMeta ?
      frameMeta->mcnr_isp_info : mtk::isphal::MCNRIspInfo{};

    if (CamAutoTestLogger::checkEnable()) {
      CAT_LOGD("[CAT][MCNR] tnr_total_scale:%d sw_ds_mode:%d "
               "mcnr_isp_info_in_warp:%d mcnr_isp_info_pft:%d "
               "mcnr_isp_info_mmg_mode:%d mcnr_isp_info_vlpnr:%d "
               "mcnr_isp_info_idi_off:%d ",
               frameMeta ? frameMeta->tnr_total_scale : 0,
               frameMeta ? frameMeta->sw_ds_mode : 0,
               mcnr_isp_info.INLINE_WARP, mcnr_isp_info.PFT_EN,
               mcnr_isp_info.MMG_MODE, mcnr_isp_info.VLPNR_EN,
               mcnr_isp_info.IDI_OFF);
    }
  }

  TRACE_FUNC_EXIT();
}

void P2GMgr::updateIOIn(IO& io, const MCNR::P2Usage& p2Usage) {
  TRACE_FUNC_ENTER();

  const auto& sID = io.mFrameSetting.mSensorID;

  io.mIn.mSW_HIST = makeSWZeroImg(mPool.mSW_HIST);
  io.mIn.mSW_HIST->acquire();

  const auto& inMode = p2Usage.mProperty.mInMode;
  const auto& outMode = p2Usage.mProperty.mOutMode;
  const auto& l0Size = p2Usage.mME.mL0Size;

  if (inMode == MCNR::InMode::ME_L0_L1 && outMode == MCNR::OutMode::ME) {
    if (!mMEStatic.valid()) {
      mMEStatic.mMV0 = makeZeroImg(mPool.mME_MV0, p2Usage.mME.mMV0Size);
      mMEStatic.mMV1 = makeZeroImg(mPool.mME_MV1, p2Usage.mME.mMV1Size);
      mMEStatic.mMV0_PREV = makeZeroImg(mPool.mME_MV0, p2Usage.mME.mMV0Size);
      mMEStatic.mMV1_PREV = makeZeroImg(mPool.mME_MV1, p2Usage.mME.mMV1Size);
      mMEStatic.mFMB0 = makeZeroImg(mPool.mME_FMB0, p2Usage.mME.mFmb0Size);
      mMEStatic.mFMB1 = makeZeroImg(mPool.mME_FMB1, p2Usage.mME.mFmb1Size);
    }

    io.mIn.mME_MV0 = mMEStatic.mMV0;
    io.mIn.mME_MV1 = mMEStatic.mMV1;
    io.mIn.mME_MV0_PREV = mMEStatic.mMV0_PREV;
    io.mIn.mME_MV1_PREV = mMEStatic.mMV1_PREV;
    io.mIn.mME_FMB0 = mMEStatic.mFMB0;
    io.mIn.mME_FMB1 = mMEStatic.mFMB1;

    MY_LOGF_IF(!mMEStatic.valid(),
               "Failed to make ImgBuffer, sID(%u), InMode=%s, OutMode=%s",
               sID.u32(), toName(inMode), toName(outMode));
  }

  if (mUsePPPool) {
    io.mIn.mIMG4O_F0_R = mImg4oF0Static.mIMG4O_F0_R;
    io.mIn.mIMG4O_F0_W = mImg4oF0Static.mIMG4O_F0_W;

    auto tempImg4oBuf = mImg4oF0Static.mIMG4O_F0_R;
    mImg4oF0Static.mIMG4O_F0_R = mImg4oF0Static.mIMG4O_F0_W;
    mImg4oF0Static.mIMG4O_F0_W = tempImg4oBuf;
  }
  TRACE_FUNC_EXIT();
}

bool P2GMgr::MEStaticData::valid() const {
  return mMV0 && mMV1 && mMV0_PREV && mMV1_PREV && mFMB0 && mFMB1;
}

bool P2GMgr::Img4oF0StaticData::valid() const {
  return mIMG4O_F0_R && mIMG4O_F0_W;
}

void P2GMgr::allocateCB(const mcam::IImageBuffer* img,
                        const PoolConfig::CBParam& cbParam) {
  {
    (void) cbParam;
    P2_CAM_TRACE_CALL(TRACE_DEFAULT);
    NSImgStream::IImgStream::registerImgBuf(img);
  }
  // MY_LOGD("allocation callback: img=%p", img);
}

void P2GMgr::releaseCB(const mcam::IImageBuffer* img,
                       const PoolConfig::CBParam& cbParam) {
  {
    (void) cbParam;
    P2_CAM_TRACE_CALL(TRACE_DEFAULT);
    NSImgStream::IImgStream::unRegisterImgBuf(img);
  }
  // MY_LOGD("release callback: img=%p", img);
}

void P2GMgr::dumpStatus(IPrinter& printer) const {
  if (mpGSyncMonitor) {
    mpGSyncMonitor->dumpGSyncStatus(printer);
  }
}

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

