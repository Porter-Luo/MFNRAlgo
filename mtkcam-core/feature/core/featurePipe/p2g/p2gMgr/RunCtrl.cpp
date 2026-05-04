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

#include <p2g/p2gMgr/SkipMgr.h>
#include <p2g/p2gMgr/IP2GMgr.h>
#include <p2g/p2gMgr/RunCtrl.h>
#include <p2g/p2gMgr/PrintQ.h>
#include <mtkcam-core/feature/utils/p2/P2Trace.h>
#include <mtkcam-core/utils/Compiler.h>
#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>

#include <memory>
#include <string>
#include <sstream>
#include <set>

#include "../DebugControl.h"
#define PIPE_CLASS_TAG "RunCtrl"
#define PIPE_TRACE TRACE_P2G_RUN_CTRL
#include "fpipe/PipeLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2G_P2GMGR);

// define TRACE_DEBUG begin
#define TRACE_DEBUG(...)              \
  if (__builtin_expect(sDebug, 0)) {  \
    MY_LOGI(__VA_ARGS__);             \
  }                                   \
// define TRACE_DEBUG end

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

using NSImgStream::ImgParams;

// Note: CallType defined in RunInfo.h
const char* toName(CallType callType) {
#pragma push_macro("CASE")
#define CASE(type) case CallType::type: return #type
  switch (callType) {
  CASE(UNKNOWN);
  CASE(CTRL);
  CASE(IMG_STREAM);
  CASE(ISP_HAL);
  CASE(ME_GYRO);
  CASE(ME_FWMVP);
  CASE(WMR);
  default: return "UNKNOWN";
  }
#pragma pop_macro("CASE")
}

CallType toCallType(const PEU& peu) {
#pragma push_macro("CASE")
#define CASE(type, call) case PEU::Type::type: return CallType::call
  switch (peu.mType) {
  CASE(HW_DS, IMG_STREAM);
  CASE(HW_DIP, IMG_STREAM);
  CASE(HW_PQDIP, IMG_STREAM);
  CASE(HW_WPE, IMG_STREAM);
  CASE(HW_ME, IMG_STREAM);
  CASE(SW_DS, ISP_HAL);
  CASE(SW_DIP, ISP_HAL);
  CASE(SW_PQDIP, ISP_HAL);
  CASE(SW_WPE, ISP_HAL);
  CASE(SW_ME, ISP_HAL);
  CASE(SW_ME_GYRO, ME_GYRO);
  CASE(SW_ME_FWMVP, ME_FWMVP);
  CASE(SW_WMR, WMR);
  CASE(CTRL_TYPE, CTRL);
  default:  return CallType::UNKNOWN;
  }
#pragma pop_macro("CASE")
}

RunCtrl::RunCtrl() {
}

RunCtrl::RunCtrl(const PPUtil::UserID& name, const DumpInfo& dumpInfo)
  : mName(name)
  , mDumpInfo(dumpInfo) {
}

template <typename T>
bool check(const RunCtrl& ctrl, const T& cond, const char* msg) {
  bool ret = true;
  if (!cond) {
    MY_LOGE("%s: %s", ctrl.mName.c_str(), msg);
    ret = false;
  }
  return ret;
}

static bool check(const RefPath& path,
                  const P2GMgrPtr& p2gMgr,
                  const RunCtrl& ctrl) {
  TRACE_FUNC_ENTER();
  bool ret = !path.empty();
  if (ret) {
    ret = check(ctrl, ctrl.mName, "runCtrl.mName is NULL") && ret;
    ret = check(ctrl, ctrl.mFunc_ImgStreamAsync,
                      "ImgStreamAsync is NULL") && ret;
    ret = check(ctrl, ctrl.mFunc_ImgStreamBlocking,
                      "ImgStreamAsync is NULL") && ret;
    ret = check(ctrl, p2gMgr, "p2gMgr is NULL") && ret;
    ret = check(ctrl, path.getPassData(),
                      "passData is NULL") && ret;
  }

  TRACE_FUNC_EXIT();
  return ret;
}

static RunCtrl addDefaultFunc(const RunCtrl &usrCtrl,
                              const P2GMgrPtr& p2gMgr) {
  TRACE_FUNC_ENTER();
  RunCtrl ctrl = usrCtrl;

  ctrl.mLogLevel.add(p2gMgr->getLogLevel());

  if (!ctrl.mFunc_OverrideISPHal) {
    ctrl.mFunc_OverrideISPHal =
    [=](const P2G::ISPParams& params, const P2G::RunInfo& runInfo) {
      p2gMgr->callISPHal(params, runInfo);
    };
  }

  if (!ctrl.mFunc_OverrideGyro) {
    ctrl.mFunc_OverrideGyro =
    [=](const P2G::GyroParams& params, const P2G::RunInfo& runInfo) {
      p2gMgr->callGyro(params, runInfo);
    };
  }

  if (!ctrl.mFunc_OverrideFWMVP) {
    ctrl.mFunc_OverrideFWMVP =
    [=](const P2G::FWMVPParams& params, const P2G::RunInfo& runInfo) {
      p2gMgr->callFWMVP(params, runInfo);
    };
  }

  if (!ctrl.mFunc_OverrideWMR) {
    ctrl.mFunc_OverrideWMR =
    [=](const P2G::WMRParams& params, const P2G::RunInfo& runInfo) {
      p2gMgr->callWMR(params, runInfo);
    };
  }

  TRACE_FUNC_EXIT();
  return ctrl;
}

static void processHwEnqDump(const RunInfo& runs) {
  if (runs.needDump()) {
    DumpPath path = runs.extractDumpPath();
    path.runEnqDump();
  }
}

static void printCAT(const ImgParamsSP& params) {
  for (const auto& frame : params->mvFrameParams) {
    const auto& stage = static_cast<PEU_Stage>(frame.mStage);

    if (toType(stage) == PEU_Type::HW_ME) {
      std::ostringstream oss;
      bool print = false;

      oss << "[CAT][MCNR]";

#define HWME_STRIDE_CHECK(portInfo)                                        \
      if (portInfo.mPortIdx != NSImgStream::IMG_PORT_METAI &&              \
          portInfo.mPortIdx != NSImgStream::IMG_PORT_ME_FSTI &&            \
          portInfo.mPortIdx != NSImgStream::IMG_PORT_ME_FSTO &&            \
          portInfo.mPortIdx != NSImgStream::IMG_PORT_MM_FSTI &&            \
          portInfo.mPortIdx != NSImgStream::IMG_PORT_MM_MMG_FSTO) {        \
        const auto& imgInfo = PPUtil::getImgInfo(portInfo.mBuffer.get());  \
        for (const auto& stride : imgInfo.mStrideInBytes) {                \
          if (stride & 0xf) {                                              \
            oss << ' ' << toName(portInfo) << "_s:" << stride;             \
            print = true;                                                  \
            break;                                                         \
          }                                                                \
        }                                                                  \
      }

#define HWMM_IO_CHECK(portSet, portInfo) { portSet.erase(portInfo.mPortIdx); }

      std::set<MUINT32> hwmmPortSet = {
        NSImgStream::IMG_PORT_MM_GYRO_MVI,
        NSImgStream::IMG_PORT_ME_FSTO,  // Share port with HWME
        NSImgStream::IMG_PORT_ME_L0_FMBO,  // Share port with HWME
        NSImgStream::IMG_PORT_MM_MILO,
        NSImgStream::IMG_PORT_MM_MMG_FSTO,
      };

      for (const auto& port : frame.mvIn) {
        HWME_STRIDE_CHECK(port);
        HWMM_IO_CHECK(hwmmPortSet, port);
      }

      for (const auto& port : frame.mvOut) {
        HWME_STRIDE_CHECK(port);
        HWMM_IO_CHECK(hwmmPortSet, port);
      }

      if (stage == PEU_Stage::HW_ME_1PASS_MODE_3 ||
          stage == PEU_Stage::HW_ME_BATCH_MODE_3) {
        for (const auto& port : hwmmPortSet) {
          oss << ' ' << toName(static_cast<NSImgStream::IMG_PORT>(port))
              << ":" << 0;
          print = true;
        }
      }

      if (print) CAT_LOGD("%s", oss.str().c_str());
    }
  }
}

static void processImgStream(RunResult &result,
                             const RunInfo& p2hw,
                             const RunCtrl& runCtrl) {
  TRACE_FUNC_ENTER();
  P2_CAM_TRACE_FUNC(TRACE_DEFAULT, runCtrl.mName.c_str());
  ImgParamsSP params;
  if (p2hw.mFrameSetting.mIsRepeating &&
      runCtrl.mLogLevel.has(LogLevel::FPMAPPINGINFO)) {
    auto& mapping_infos =
      p2hw.mFrameSetting.mCluster->acquireMappingInfos_FP(
        *p2hw.mSubPath.front());
    printQ(p2hw.mFrameSetting.mPassData->mLog, mapping_infos);
  }
  if (p2hw.mNeedFill) {
    UtilResult utlRes;

    params = fillP2HW(utlRes, p2hw.mFrameSetting, p2hw.mSubPath);
    if (p2hw.mDumpInfo.mpCostPort) {
      p2hw.mDumpInfo.mpCostPort->mUseVeciCostDS = utlRes.mUseVeciCostDS;
      p2hw.mDumpInfo.mpCostPort->mUseVeciCostZero = utlRes.mUseVeciCostZero;
      p2hw.mDumpInfo.mpCostPort->mUseVeciTnrCostDS = utlRes.mUseVeciTnrCostDS;
      p2hw.mDumpInfo.mpCostPort->mUseVeciTnrCostZero =
                                                   utlRes.mUseVeciTnrCostZero;
    }
    if (p2hw.mDumpInfo.mpUseICGyroBuf)
      *p2hw.mDumpInfo.mpUseICGyroBuf = utlRes.mUseICGyroBuf;
    if (runCtrl.mP2Res && runCtrl.mPrevRes) {
      Feature::P2Util::RESGID gid =
                             runCtrl.mNeedResGpA ? Feature::P2Util::RESGID_A :
                             runCtrl.mNeedResGpB ? Feature::P2Util::RESGID_B :
                             Feature::P2Util::RESGID_INVALID;
      if (!runCtrl.mP2Res->setCostLevel(gid,
                                        utlRes.mCostLevel,
                                        runCtrl.mPrevRes->mCostLevel)) {
        MY_LOGE("setCostLevel error, gid:%d", gid);
      }
      runCtrl.mPrevRes->mCostLevel = utlRes.mCostLevel;
    }
  }
  if (runCtrl.mLogLevel.has(LogLevel::IMGSTREAM)) {
    printQ(p2hw.mFrameSetting.mPassData->mLog, params);
  }
  if (CamAutoTestLogger::checkEnable()) {
    printCAT(params ? params : std::make_shared<NSImgStream::ImgParams>());
  }
  processHwEnqDump(p2hw);
  if (p2hw.mNeedRun) {
    if (p2hw.mNeedBlocking) {
      runCtrl.mFunc_ImgStreamBlocking(params, p2hw);
    } else {
      runCtrl.mFunc_ImgStreamAsync(params, p2hw);
      result.markAsyncCall();
    }
  }
  TRACE_FUNC_EXIT();
}

static void processISPHal(RunResult &result,
                          const RunInfo& p2sw,
                          const RunCtrl& runCtrl) {
  TRACE_FUNC_ENTER();
  P2_CAM_TRACE_FUNC(TRACE_DEFAULT, runCtrl.mName.c_str());
  (void)result;
  // ISPParams params;
  ISPParams& params =
      p2sw.mFrameSetting.mCluster->acquireISPParams(*p2sw.mSubPath.front());
  MappingInfos_ISP& mapping_infos =
     p2sw.mFrameSetting.mCluster->acquireMappingInfos_ISP(
       *p2sw.mSubPath.front());
  if (p2sw.mFrameSetting.mIsRepeating &&
      runCtrl.mLogLevel.has(LogLevel::ISPMAPPINGINFO)) {
    printQ(p2sw.mFrameSetting.mPassData->mLog, mapping_infos);
  }
  if (p2sw.mNeedFill) {
    fillP2SW(p2sw.mFrameSetting, p2sw.mSubPath, params, mapping_infos);
  }
  if (runCtrl.mLogLevel.has(LogLevel::ISPHAL)) {
    printQ(p2sw.mFrameSetting.mPassData->mLog, params);
  }
  if (p2sw.mNeedRun) {
    runCtrl.mFunc_OverrideISPHal(params, p2sw);
  }
  TRACE_FUNC_EXIT();
}

static void processFWMVP(RunResult &result,
                         const RunInfo& fwmvp,
                         const RunCtrl& runCtrl) {
  TRACE_FUNC_ENTER();
  (void)result;
  // FWMVPParams params;
  FWMVPParams& params =
      fwmvp.mFrameSetting.mCluster->acquireFWMVPParams(*fwmvp.mSubPath.front());
  if (fwmvp.mNeedFill) {
    fillFWMVP(fwmvp.mFrameSetting, fwmvp.mSubPath, params);
  }

  if (runCtrl.mLogLevel.has(LogLevel::FWMVP)) {
    printQ(fwmvp.mFrameSetting.mPassData->mLog, params);
  }

  if (fwmvp.mNeedRun) {
    runCtrl.mFunc_OverrideFWMVP(params, fwmvp);
  }
  TRACE_FUNC_EXIT();
}

static void processWMR(RunResult &result,
                       const RunInfo& wmr,
                       const RunCtrl& runCtrl) {
  TRACE_FUNC_ENTER();
  (void)result;
  auto& peus = wmr.mSubPath;
  for (auto& peu : peus) {
    // WMRParams params;
    WMRParams& params = wmr.mFrameSetting.mCluster->acquireWMRParams(*peu);
    if (wmr.mNeedFill) {
      fillWMR(wmr.mFrameSetting, peu, params);
    }
    if (runCtrl.mLogLevel.has(LogLevel::WMR)) {
      printQ(wmr.mFrameSetting.mPassData->mLog, params);
    }
    if (wmr.mNeedRun) {
      runCtrl.mFunc_OverrideWMR(params, wmr);
    }
  }
  TRACE_FUNC_EXIT();
}

static void processGyro(RunResult &result,
                        const RunInfo& gyro,
                        const RunCtrl& runCtrl) {
  TRACE_FUNC_ENTER();
  (void)result;
  // GyroParams params;
  GyroParams& params =
      gyro.mFrameSetting.mCluster->acquireGyroParams(*gyro.mSubPath.front());
  auto& staticPass = gyro.mFrameSetting.mPassData->mStaticPassValue;
  if (gyro.mNeedFill) {
    fillGyro(gyro.mFrameSetting, gyro.mSubPath, params);
  }
  if (runCtrl.mLogLevel.has(LogLevel::GYRO)) {
    printQ(gyro.mFrameSetting.mPassData->mLog, params);
  }
  if (gyro.mNeedRun) {
    runCtrl.mFunc_OverrideGyro(params, gyro);
  }
  TRACE_FUNC_EXIT();
}

static void processNotify(const RunResult &result, const RunInfo& runs) {
  if (!result.hasAsyncCall()) {
    for (const PEU* peu : runs.mSubPath) {
      peu->mSWOut.mNotify.notify();
      // no need because Drv will do HW notify
      // peu->mHWOut.mNotify.notify();
    }
  }
}

static void processDump(const RunResult &result, const RunInfo& runs) {
  if (runs.needDump() && !result.hasAsyncCall()) {
    DumpPath path = runs.extractDumpPath();
    path.runDump();
  }
}

static void _executeRunInfo(RunInfo* runs,
                        RunCtrl* runCtrl) {
#pragma push_macro("GET_LOG")
#pragma push_macro("CASE")

#define GET_LOG(data) (data == NULL) ? "" : data->mLog.getLogStr()
#define CASE(type, cmd)                                            \
  case CallType::type:                                             \
  {                                                                \
    P2_CAM_TRACE_NAME_INFO(TRACE_TRACKING, toName(CallType::type), \
                GET_LOG(runs->mFrameSetting.mPassData) );           \
    cmd; break;                                                    \
  }

  RunResult& result = runs->mResult;

  TRACE_FUNC_ENTER();
  auto& callType = runs->mType;
  switch (callType) {
    CASE(IMG_STREAM, processImgStream(result, *runs, *runCtrl));
    CASE(ISP_HAL, processISPHal(result, *runs, *runCtrl));
    CASE(ME_GYRO, processGyro(result, *runs, *runCtrl));
    CASE(ME_FWMVP, processFWMVP(result, *runs, *runCtrl));
    CASE(WMR, processWMR(result, *runs, *runCtrl));
    default:
      MY_LOGF("unknown type (%d/%s)", callType, toName(callType));
  }
  // processDump(result, *runs);
  processNotify(result, *runs);
  runs->mExecuted = true;
  TRACE_FUNC_EXIT();

#pragma pop_macro("CASE")
#pragma pop_macro("GET_LOG")
}

static void executeRunCtrl(RunCtrl* runCtrl) {
  for (auto&& runs : runCtrl->mRunInfos) {
    if (!runs->mExecuted && runs->size()) {
      if (!runs->execute()) {
        return;
      }
    }
  }

  if (LIKELY(runCtrl->mFunc_RequestDecRef)) {
    runCtrl->mFunc_RequestDecRef();
  }
}

bool RunInfo::GSyncUpdate(bool onRegister) {
  bool ret = false;
  if ((--mWaitCount) == 0) {
    if (onRegister) {
      _executeRunInfo(this, mRunCtrl);
    } else {
      NSCam::CTM::CentralTaskMgr::asyncPost(mRunCtrl->mTaskQueue, [this]() {
        _executeRunInfo(this, mRunCtrl);
        executeRunCtrl(mRunCtrl);
      });
    }
    ret = true;
  }
  return ret;
}

bool RunInfo::execute() {
  size_t waitCount = 0;

  for (const PEU* peu : mSubPath) {
    waitCount += peu->mSWIn.mWait.size();
    waitCount += peu->mHWIn.mWait.size();
  }

  if (waitCount == 0) {
    TRACE_DEBUG("waitcount=0, exec (%s) req(%d) CallType(%s)",
      mRunCtrl->mName.c_str(), mFrameSetting.mReqNo, toName(mType));
    _executeRunInfo(this, mRunCtrl);
    return true;
  }

  mWaitCount = waitCount;

  if (LIKELY(mRunCtrl->mFunc_RequestIncRef)) {
    mRunCtrl->mFunc_RequestIncRef();
  }

  bool ret = false;
  for (PEU* peu : mSubPath) {
    ret |= peu->mSWIn.mWait.registerObserver(
      this, mFrameSetting.mpGSyncMonitor);
    ret |= peu->mHWIn.mWait.registerObserver(
      this, mFrameSetting.mpGSyncMonitor);
  }

  TRACE_DEBUG("wait total %zu, (%s) req(%d) CallType(%s)",
      waitCount, mRunCtrl->mName.c_str(), mFrameSetting.mReqNo, toName(mType));

  if (LIKELY(mRunCtrl->mFunc_RequestDecRef)) {
    mRunCtrl->mFunc_RequestDecRef();
  }

  return ret;
}

static bool needHwBlockingCall(const CallType& currType,
                               const CallType& lastType) {
  return lastType == CallType::IMG_STREAM &&
         currType != CallType::CTRL;
}

static void incEnqPackCnt(EnquePackCount& enqPackCnt, const CallType& type) {
  switch (type) {
    case CallType::IMG_STREAM:    ++enqPackCnt.mImgStrm;    break;
    case CallType::ISP_HAL:       ++enqPackCnt.mIspHal;     break;
    case CallType::ME_GYRO:       ++enqPackCnt.mMEGyro;     break;
    case CallType::ME_FWMVP:      ++enqPackCnt.mMeFWMVP;    break;
    case CallType::WMR:           ++enqPackCnt.mWMR;        break;
    default: break;
  }
}

static void processRunLoop(RefPath& path,
                             RunCtrl& runCtrl) {
  TRACE_FUNC_ENTER();

  CallType lastType = CallType::CTRL;
  EnquePackCount enqPackCnt;
  RunInfo* runs = runCtrl.mRunInfos.emplace_back(RunInfo::make(
          &runCtrl, path.getFrameSetting(), runCtrl.mDumpInfo)).get();

  for (PEU& peu : path) {
    CallType currType = toCallType(peu);

    if (currType == CallType::UNKNOWN) {
      MY_LOGF("unknown PEU call type");
    } else {
      if (currType != lastType && lastType != CallType::CTRL) {
        incEnqPackCnt(enqPackCnt, lastType);
        runs->mEnqPackCnt = enqPackCnt;
        runs->mNeedBlocking = needHwBlockingCall(currType, lastType);
        runs->mIsLastPack =
              (peu.mStage == PEU::Stage::CTRL_BREAK) ? true : false;
        runs->mNeedFill = runs->mNeedRun;
        runs->mType = lastType;
        if (runs->mNeedRun && runs->needDump()) {
          runs->mFrameDone +=
                    makeNDDFunc(runs->extractDumpPath(), path.getReqNo());
        }
        if (runs->mIsLastPack) {
          for (const PEU& peu : path) {
            for (int i = 0 ; i < peu.mFrameDone.size() ; i++) {
              runs->mFrameDone += peu.mFrameDone[i].get();
            }
            for (int i = 0 ; i < peu.mFrameDoneWait.size() ; i++) {
              runs->mFrameDoneWait += peu.mFrameDoneWait[i].get();
            }
          }
        }
        // push a new RunInfo
        runs = runCtrl.mRunInfos.emplace_back(RunInfo::make(
                    &runCtrl,
                    path.getFrameSetting(),
                    runCtrl.mDumpInfo)).get();
      }
      if (currType != CallType::CTRL) {
        runs->push_back(&peu);
        lastType = currType;
      }
    }
  }

  executeRunCtrl(&runCtrl);

  TRACE_FUNC_EXIT();
}

void run(RefPath& path,
           const std::shared_ptr<IP2GMgr>& mgr,
           RunCtrl& userCtrl) {
  TRACE_FUNC_ENTER();

  if (LIKELY(userCtrl.mFunc_RequestInitRef)) {
    userCtrl.mFunc_RequestInitRef();
  }

  if (check(path, mgr, userCtrl)) {
    userCtrl = addDefaultFunc(userCtrl, mgr);
    processRunLoop(path, userCtrl);
  } else if (LIKELY(userCtrl.mFunc_RequestDecRef)) {
    userCtrl.mFunc_RequestDecRef();
  }

  TRACE_FUNC_EXIT();
}

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

