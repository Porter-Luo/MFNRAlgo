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

#define LOG_TAG "MtkCam/Utils"
//
#include <string>

#include "MyUtils.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_UTILITY);

/******************************************************************************
 *
 *******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace Utils {

static std::string formatV(char const* const fmt, va_list arglist) {
  char* formattedString = nullptr;
  std::string result;
  if (vasprintf(&formattedString, fmt, arglist) >= 0) {
    if (formattedString != nullptr) {
      result = formattedString;
    }
  }
  if (formattedString != nullptr) {
    free(formattedString);
  }
  return result;
}

/******************************************************************************
 *
 ******************************************************************************/
DurationTool::DurationTool(char const* const szSubjectName)
    : ms8SubjectName(std::string(szSubjectName)),
      mi4Count(0),
      mnsStart(getSystemTime()),
      mnsEnd(getSystemTime()) {}

/******************************************************************************
 *
 ******************************************************************************/
DurationTool::DurationTool(char const* const szSubjectName,
                           int64_t nsInitTimestamp)
    : ms8SubjectName(std::string(szSubjectName)),
      mi4Count(0),
      mnsStart(nsInitTimestamp),
      mnsEnd(nsInitTimestamp) {}

/******************************************************************************
 *
 ******************************************************************************/
void DurationTool::reset() {
  reset(getSystemTime());
}

/******************************************************************************
 *
 ******************************************************************************/
void DurationTool::reset(int64_t nsInitTimestamp) {
  mi4Count = 0;
  mnsStart = nsInitTimestamp;
  mnsEnd = nsInitTimestamp;
}

/******************************************************************************
 *
 ******************************************************************************/
void DurationTool::update() {
  update(getSystemTime());
}

/******************************************************************************
 *
 ******************************************************************************/
void DurationTool::update(int64_t nsTimestamp) {
  mi4Count++;
  mnsEnd = nsTimestamp;
}

/******************************************************************************
 *
 ******************************************************************************/
void DurationTool::showFps() const {
  int64_t const nsDuration = mnsEnd - mnsStart;
  float const fFps = (static_cast<float>(mi4Count) / nsDuration) * 1000000000LL;
  MY_LOGD_IF(1, "[%s] fps: %d / %" PRId64 " ns = %3f", ms8SubjectName.c_str(),
             mi4Count, nsDuration, fFps);
}

/******************************************************************************
 *
 ******************************************************************************/
CamProfile::CamProfile(char const* const pszFuncName,
                       char const* const pszClassName)
    : mpszClassName(pszClassName),
      mpszFuncName(pszFuncName),
      mIdx(0),
      mi4StartUs(ns2us(getSystemTime())),
      mi4LastUs(ns2us(getSystemTime())),
      mfgIsProfile(false) {
  mfgIsProfile = true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool CamProfile::print(char const* const fmt /*= ""*/, ...) const {
  if (!mfgIsProfile) {
    return false;
  }

  int32_t const i4EndUs = ns2us(getSystemTime());
  if (0 == mIdx) {
    va_list args;
    va_start(args, fmt);
    std::string result(formatV(fmt, args));
    va_end(args);
    //
    CAM_ULOGMD(
        "{CamProfile}[%s::%s] %s: "
        "(%d-th) ===> [start-->now: %d ms]",
        mpszClassName, mpszFuncName, result.c_str(), mIdx++,
        (i4EndUs - mi4StartUs) / 1000);
  } else {
    va_list args;
    va_start(args, fmt);
    std::string result(formatV(fmt, args));
    va_end(args);
    //
    CAM_ULOGMD(
        "{CamProfile}[%s::%s] %s: "
        "(%d-th) ===> [start-->now: %d ms] [last-->now: %d ms]",
        mpszClassName, mpszFuncName, result.c_str(), mIdx++,
        (i4EndUs - mi4StartUs) / 1000, (i4EndUs - mi4LastUs) / 1000);
  }
  mi4LastUs = i4EndUs;
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool CamProfile::print_overtime(int32_t const msTimeInterval,
                                char const* const fmt /*= ""*/,
                                ...) const {
  if (!mfgIsProfile) {
    return false;
  }
  //
  bool ret = false;
  //
  int32_t const i4EndUs = ns2us(getSystemTime());
  if (0 == mIdx) {
    int32_t const msElapsed = (i4EndUs - mi4StartUs) / 1000;
    ret = (msTimeInterval < msElapsed);
    if (ret) {
      va_list args;
      va_start(args, fmt);
      std::string result(formatV(fmt, args));
      va_end(args);
      //
      CAM_ULOGMI(
          "{CamProfile}[%s::%s] %s: "
          "(%d-th) ===> (overtime > %d ms) [start-->now: %d ms]",
          mpszClassName, mpszFuncName, result.c_str(), mIdx, msTimeInterval,
          msElapsed);
      //
      goto lbExit;
    }
  } else {
    int32_t const msElapsed = (i4EndUs - mi4LastUs) / 1000;
    ret = (msTimeInterval < msElapsed);
    if (ret) {
      va_list args;
      va_start(args, fmt);
      std::string result(formatV(fmt, args));
      va_end(args);
      //
      CAM_ULOGMI(
          "{CamProfile}[%s::%s] %s: "
          "(%d-th) ===> ( overtime > %d ms) [start-->now: %d ms] [last-->now: "
          "%d ms]",
          mpszClassName, mpszFuncName, result.c_str(), mIdx, msTimeInterval,
          (i4EndUs - mi4StartUs) / 1000, msElapsed);
      //
      goto lbExit;
    }
  }
//
lbExit:
  mIdx++;
  mi4LastUs = i4EndUs;
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
bool CamProfile::print_overtime_with_func(int32_t const msTimeInterval,
                                constructString_cb cb) const {
  if (!mfgIsProfile) {
    return false;
  }
  //
  bool ret = false;
  //
  int32_t const i4EndUs = ns2us(getSystemTime());
  if (0 == mIdx) {
    int32_t const msElapsed = (i4EndUs - mi4StartUs) / 1000;
    ret = (msTimeInterval < msElapsed);
    if (ret) {
      CAM_ULOGMI(
          "{CamProfile}[%s::%s] %s: "
          "(%d-th) ===> (overtime > %d ms) [start-->now: %d ms]",
          mpszClassName, mpszFuncName, cb().c_str(), mIdx, msTimeInterval,
          msElapsed);
      goto lbExit;
    }
  } else {
    int32_t const msElapsed = (i4EndUs - mi4LastUs) / 1000;
    ret = (msTimeInterval < msElapsed);
    if (ret) {
      CAM_ULOGMI(
          "{CamProfile}[%s::%s] %s: "
          "(%d-th) ===> ( overtime > %d ms) [start-->now: %d ms] [last-->now: "
          "%d ms]",
          mpszClassName, mpszFuncName, cb().c_str(), mIdx, msTimeInterval,
          (i4EndUs - mi4StartUs) / 1000, msElapsed);
      goto lbExit;
    }
  }
//
lbExit:
  mIdx++;
  mi4LastUs = i4EndUs;
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
static ULog::DetailsType toULogPriority(char level) {
  switch (level) {
    case 'V':
      return ULog::DetailsType::DETAILS_VERBOSE;
    case 'D':
      return ULog::DetailsType::DETAILS_DEBUG;
    case 'I':
      return ULog::DetailsType::DETAILS_INFO;
    case 'W':
      return ULog::DetailsType::DETAILS_WARNING;
    case 'E':
      return ULog::DetailsType::DETAILS_ERROR;
    default:
      break;
  }
  return ULog::DetailsType::DETAILS_DEBUG;
}

/******************************************************************************
 *
 ******************************************************************************/
CameraProfile::CameraProfile(const char* logtag, const char* prefix)
    : mLogTag(logtag),
      mPrefix(prefix),
      mStartTimeNS(getSystemTime()),
      mLastTimeNS(mStartTimeNS) {}

/******************************************************************************
 *
 ******************************************************************************/
void CameraProfile::stopWatch() {
  mLastTimeNS = getSystemTime();
}

/******************************************************************************
 *
 ******************************************************************************/
void CameraProfile::print(char logLevel,
                          char const* const fmt /*= ""*/,
                          ...) const {
  auto const nowTimeNS = getSystemTime();
  {
    va_list args;
    va_start(args, fmt);
    std::string result(formatV(fmt, args));
    va_end(args);
    //
    std::ostringstream oss;
    oss << "@" << mIdx << " " << result
        << "[start-->now: " << ns2us(nowTimeNS - mStartTimeNS) << " us]";

    if (mStartTimeNS != mLastTimeNS) {
      oss << "[last-->now: " << ns2us(nowTimeNS - mLastTimeNS) << " us]";
    }
    std::string msg = oss.str();
    //
    if (logLevel == 'F') {
      MY_LOGF("%s", msg.c_str());
    } else {
      ULog::ULogPrinter printer(__ULOG_MODULE_ID, mLogTag,
                                toULogPriority(logLevel), mPrefix);
      printer.printLine(msg.c_str());
    }
  }
  //
  mIdx++;
  mLastTimeNS = nowTimeNS;
}

/******************************************************************************
 *
 ******************************************************************************/
void CameraProfile::print_overtime(char logLevel,
                                   int64_t const nsecs,
                                   char const* const fmt /*= ""*/,
                                   ...) const {
  auto const nowTimeNS = getSystemTime();
  auto const elapsed = (nowTimeNS - mLastTimeNS);
  bool isOvertime = (nsecs < elapsed);
  if (isOvertime) {
    va_list args;
    va_start(args, fmt);
    std::string result(formatV(fmt, args));
    va_end(args);
    //
    std::ostringstream oss;
    oss << "@" << mIdx << " " << result << " (overtime > " << nsecs
        << " ns) [start-->now: " << ns2us(nowTimeNS - mLastTimeNS) << " us]";
    if (mStartTimeNS != mLastTimeNS) {
      oss << "[last-->now: " << ns2us(nowTimeNS - mLastTimeNS) << " us]";
    }
    //
    std::string msg = oss.str();
    if (logLevel == 'F') {
      MY_LOGF("%s", msg.c_str());
    } else {
      ULog::ULogPrinter printer(__ULOG_MODULE_ID, mLogTag,
                                toULogPriority(logLevel), mPrefix);
      printer.printLine(msg.c_str());
    }
  }
  //
  mIdx++;
  mLastTimeNS = nowTimeNS;
}

};  // namespace Utils
};  // namespace NSCam
