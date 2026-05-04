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
 * MediaTek Inc. (C) 2020. All rights reserved.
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

#define LOG_TAG "ScenarioRecorder"

#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>
#include <mtkcam-interfaces/utils/ScenarioRecorder/IScenarioRecorder.h>
#include <mtkcam-interfaces/utils/TuningUtils/CommonRule.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/utils/ndd/INdd.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

#include <ScenarioRecorder/ConvertToStringTable.h>
#include <ScenarioRecorder/ScenarioRecorder.h>

#include <fcntl.h>
#include <sys/prctl.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <sys/sysinfo.h>
#include <sys/time.h>
#include <sys/types.h>

#include <dirent.h>  // directory
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <deque>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#define __LIKELY(exp) (__builtin_expect(!!(exp), true))
#define __UNLIKELY(exp) (__builtin_expect(!!(exp), false))

CAM_ULOG_DECLARE_MODULE_ID(MOD_UTILITY_SCENARIORECORDER);

#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGM_ASSERT("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)

#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGV(__VA_ARGS__);  \
    }                         \
  } while (0)
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);  \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGI(__VA_ARGS__);  \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGW(__VA_ARGS__);  \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGE(__VA_ARGS__);  \
    }                         \
  } while (0)
#define MY_LOGA_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGA(__VA_ARGS__);  \
    }                         \
  } while (0)
#define MY_LOGF_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGF(__VA_ARGS__);  \
    }                         \
  } while (0)

// Clang can not inline variable arguments well, we inline it manually.
#define BUILD_STRING(_buffer, _unusedSize, _fmt, _args...)         \
  do {                                                             \
    int _inUsed = ::snprintf(_buffer, _unusedSize, _fmt, ##_args); \
    if (_inUsed > 0) {                                             \
      _buffer += _inUsed;                                          \
      _unusedSize -= _inUsed;                                      \
    } else {                                                       \
      MY_LOGW("snprintf error");                                   \
    }                                                              \
  } while (0)

#define CHECK_POINTER(PTR, STR)         \
  {                                     \
    do {                                \
      if (__UNLIKELY(PTR == nullptr)) { \
        MY_LOGE("%s", STR);             \
        return SCEN_ERR;                \
      }                                 \
    } while (0);                        \
  }

using NSCam::Utils::Properties::property_get;
using NSCam::Utils::Properties::property_get_int32;

namespace NSCam {
namespace TuningUtils {
namespace scenariorecorder {

static clockid_t CLOCK_ID = CLOCK_REALTIME;          // define in time.h
static constexpr size_t MAX_LOG_BUFFER_SIZE = 1024;  // same as android log
static constexpr int BUFFER_EXPIRED_TIME = 10;

static const char* const SCE_REC_FOLDERPATH_PROP_NAME =
    "vendor.debug.camera.scenariorecorder.folder";
static const char* const SCE_REC_FOLDERPATH_DEFAULT =
    "/data/vendor/camera_dump";
static const char* const SCE_REC_FLUSHMS_PROP_NAME =
    "vendor.debug.camera.scenariorecorder.flushms";
static const char* const SCE_REC_SAVETOREMOVENUM_NAME =
    "vendor.debug.camera.scenariorecorder.saveToRemoveNum";

// Flush every 33 ms by default. However, this is only an active wake-up
// period. When a buffer is full, the flush thread will be also informed
// to wake up.
static const int SCE_REC_DEFAULT_FLUSH_MS = 33;
static const int SCE_REC_DEFAULT_FLUSH_CAP_MS = 5000;
static const int SCE_REC_DEFAULT_FLUSH_PREVIEW_MS = 2000;

// If the buffer is under writing when flush occurred, service thread will
// peek the buffer status frequently
static const int SCE_REC_WAIT_WRITING_INTERVAL_MS = 40;

// Save at least 110 capture fileWriters
static const int SCE_REC_SAVETOREMOVENUM = 110;

inline struct tm* setlocaltime_r(const time_t* clock, struct tm* logTm) {
  if (__UNLIKELY(localtime_r(clock, logTm) ==
                 NULL))  // Coverity may warn for the possible NULL return
    memset(logTm, 0, sizeof(struct tm));
  return logTm;  // Never return NULL
}

inline void setThreadName(const char* name) {
  ::prctl(PR_SET_NAME, name, 0, 0, 0);
}

inline void setNiceValue(int nice) {
  ::setpriority(PRIO_PROCESS, gettid(), nice);
}

FileWriter::FileWriter(int32_t uniqueKey, int32_t reqNo, int32_t frameNo,
    bool isCapture)
    : mBytesWritten(0),
      mFd(-1),
      mInSignal(false),
      mFileSerial(1),
      mUniquekey(uniqueKey),
      mRequestNo(reqNo),
      mFrameNo(frameNo) {
  mPid = static_cast<int>(getpid());
  mFileTag[0] = '\0';
  mSessionTimestamp[0] = '\0';
  mBufferFilled = 0;
  mBufferEmpty = getBufferBegin();
  mWriterId =
      ScenarioKeyGenerator(uniqueKey, reqNo, isCapture).getScenarioKey();
  ::clock_gettime(CLOCK_REALTIME, &mTimeStamp);
}

void FileWriter::reserveSpace(bool inSignal) {
  char filePath[512];
  size_t nPrinted = snprintf(filePath, sizeof(filePath), "%s/",
      mFolderPath.c_str());
  if (nPrinted <= 0) {
    MY_LOGE("filePath error");
    filePath[0] = '\0';
  }

  struct statvfs statOfStorage = {};
  if (statvfs(filePath, &statOfStorage) != 0)
    return;

  const std::int64_t TO_RESERVE = MAX_FILE_SIZE + 100 * 1024 * 1024;
  std::int64_t freeSpace = static_cast<std::int64_t>(statOfStorage.f_bsize) *
                           static_cast<std::int64_t>(statOfStorage.f_bfree);
  if (freeSpace > TO_RESERVE)
    return;

  DIR* dirp = opendir(filePath);  // Not guarantee signal-safe but we try
  if (dirp == NULL) {
    if (!inSignal) {
      MY_LOGE("Open folder %s failed", filePath);
    }
    return;
  }

  struct FileInfo {
    off_t st_size;
    time_t mtime_tv_sec;
    std::string filePath;

    inline FileInfo(off_t size, time_t mtime, const char* pathStr)
        : st_size(size), mtime_tv_sec(mtime) {
      if (pathStr) {
        filePath = pathStr;
      } else {
        filePath = SCE_REC_FOLDERPATH_DEFAULT;
      }
    }
  };
  std::vector<std::unique_ptr<FileInfo>> fileList;

  struct stat fileStat;
  for (;;) {
    struct dirent* direntp = readdir(dirp);
    if (direntp == NULL)
      break;

    size_t nPrinted = snprintf(filePath, sizeof(filePath), "%s/%s",
        mFolderPath.c_str(), direntp->d_name);
    if (nPrinted <= 0) {
      MY_LOGE("filePath error");
      filePath[0] = '\0';
    }

    if (stat(filePath, &fileStat) == 0) {
      if (S_ISREG(fileStat.st_mode)) {
        std::unique_ptr<FileInfo> fileInfo = std::make_unique<FileInfo>(
            fileStat.st_size, fileStat.st_mtim.tv_sec, filePath);
        fileList.emplace_back(std::move(fileInfo));
      }
    }
  }

  closedir(dirp);

  std::sort(fileList.begin(), fileList.end(),
            [](std::unique_ptr<FileInfo>& a, std::unique_ptr<FileInfo>& b) {
              return (a->mtime_tv_sec < b->mtime_tv_sec);
            });

  // Unlink oldest until sufficient space
  for (std::unique_ptr<FileInfo>& fileInfo : fileList) {
    if (unlink(fileInfo->filePath.c_str()) == 0) {
      if (!inSignal) {
        MY_LOGW("Storage full. Unlinked: %s", fileInfo->filePath.c_str());
      }
      freeSpace += static_cast<decltype(freeSpace)>(fileInfo->st_size);
      if (freeSpace > TO_RESERVE)
        break;
    }
  }
}

bool FileWriter::open(bool newSession, const char* fileTag, bool inSignal) {
  if (newSession) {
    timespec timeStamp;
    clock_gettime(CLOCK_ID, &timeStamp);
    struct tm logTm;
    size_t retStrftime = strftime(mSessionTimestamp, sizeof(mSessionTimestamp),
        "%Y_%m%d_%H%M%S", setlocaltime_r(&timeStamp.tv_sec, &logTm));
    if (retStrftime == 0) {
      mSessionTimestamp[0] = '\0';
    }

    mFileSerial = 1;
    if (fileTag != NULL) {
      strncpy(mFileTag, fileTag, sizeof(mFileTag));
      mFileTag[sizeof(mFileTag) - 1] = '\0';
    }
    mInSignal = inSignal;
  }

  reserveSpace(mInSignal);

  char filePath[512];
  filePath[0] = '\0';  // To avoid Coverity warning
  auto openNewFile = [&]() {
    size_t nPrinted = ::snprintf(filePath, sizeof(filePath),
        "%s/%s_%s_TuningLog_%02d.txt", mFolderPath.c_str(), mFileTag,
        mSessionTimestamp, mFileSerial);
    if (nPrinted <= 0) {
      MY_LOGE("filePath error");
      filePath[0] = '\0';
    }

    int fd = ::open(filePath, O_CREAT | O_WRONLY,
                    S_IRUSR | S_IWUSR | S_IRGRP | S_IROTH);
    if (fd >= 0) {
      mFilePath = filePath;
    }
    return fd;
  };

  mFd = openNewFile();
  if (mFd < 0) {
    if (!mInSignal) {
      MY_LOGE("File writer: file open failed %s", filePath);
    }

    mFolderPath = "/data/vendor";
    mFd = openNewFile();
    if (mFd < 0) {
      if (!mInSignal) {
        MY_LOGE(
            "Unable to open file. Please disable SELinux and restart "
            "camerahalserver. !!!");
      }
      return false;
    }
  }

  if (!mInSignal) {
    MY_LOGI("Write log to %s", filePath);
  }

  mFileSerial++;
  mBufferFilled = 0;
  mBufferEmpty = getBufferBegin();
  mBytesWritten = 0;

  return true;
}

void FileWriter::flush(bool deepFlush) {
  if (mBufferFilled > 0 && mFd >= 0) {
    ::write(mFd, getBufferBegin(), mBufferFilled);
    if (deepFlush)
      ::fsync(mFd);
  }
  mBufferFilled = 0;
  mBufferEmpty = getBufferBegin();
}

void FileWriter::close() {
  if (mFd >= 0) {
    flush(false);
    ::close(mFd);
    mFd = -1;
  }
}

inline void FileWriter::write(size_t size, bool isCompleted) {
  mBufferFilled += size;
  mBufferEmpty += size;
  if (__UNLIKELY(mBufferFilled + MAX_LOG_BUFFER_SIZE + 100 >= BUFFER_SIZE)) {
    flush(false);
  }

  mBytesWritten += size;
  if (__UNLIKELY(mBytesWritten > MAX_FILE_SIZE && isCompleted)) {
    close();
    open(false);

    if (mFd >= 0) {
      static const char* const BEGIN_TAG = "-- CONTINUED --\n";
      ::write(mFd, const_cast<char*>(BEGIN_TAG), strlen(BEGIN_TAG));
    }
  }
}

void FileWriter::onWriteLog(const char* log) {
  int32_t logLevel = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.scenariorecorder.log.level", 0);
  MY_LOGD_IF(logLevel, "onWriteLog(%s)", log);
  size_t nPrinted = ::snprintf(getBuffer(), getBufferSize(), "%s\n", log);
  if (nPrinted > 0) {
    write(nPrinted, true);
  }
}

IScenarioRecorder* IScenarioRecorder::getInstance() {
  static std::once_flag s_once;
  static std::unique_ptr<IScenarioRecorder> recorder = nullptr;
  if (recorder.get() == nullptr) {
    std::call_once(s_once,
                   []() { recorder = std::make_unique<ScenarioRecorder>(); });
  }
  return recorder.get();
}

ScenarioRecorder::ScenarioRecorder() : mLogSerial(0) {
  mbIsScenarioRecorderOn = !!NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.scenarioRecorder.enable", 0);
  mReadyToService.store(false, std::memory_order_release);
  mLogLevel = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.scenariorecorder.log.level", 0);
}

ScenarioRecorder::~ScenarioRecorder() {}

void ScenarioRecorder::init() {
  mContinueWorking.store(true, std::memory_order_release);
  mFlushThread = std::thread(&ScenarioRecorder::serviceThreadEntry, this);
  mReadyToService.store(true, std::memory_order_release);
}

void ScenarioRecorder::unInit() {
  MY_LOGD("unInit");
  if (mContinueWorking.load(std::memory_order_relaxed)) {
    {
      std::lock_guard<std::mutex> lock(mBufferMutex);
      mContinueWorking.store(false, std::memory_order_release);
      mBufferCond.notify_all();
    }

    mFlushThread.join();

    {
      std::lock_guard<std::mutex> lock(mBufferMutex);
      mLogTable.clear();
      mWritingList.clear();
      mToBeFlushed.clear();
    }
  }

  mReadyToService.store(false, std::memory_order_release);
}

void ScenarioRecorder::getFolderPath(char* folderPath, size_t bufferSize) {
  if (__UNLIKELY(folderPath == nullptr)) {
    MY_LOGE("folderPath is nullptr");
    return;
  }

  NSCam::Utils::Properties::property_get(
      SCE_REC_FOLDERPATH_PROP_NAME, folderPath, SCE_REC_FOLDERPATH_DEFAULT);

  mode_t mode = S_IRWXU | S_IRWXG | S_IXOTH;
  int ret = ::mkdir(folderPath, mode);
  if (ret == 0 || errno == EEXIST)
    return;

  MY_LOGE("mkdir(%s) failed, errno = %d", folderPath, errno);

  auto tryMkDir = [folderPath, bufferSize](const char* candidatePath) {
    if (__UNLIKELY(::strlcpy(folderPath, candidatePath, bufferSize) >=
                   bufferSize)) {
      MY_LOGE("candidatePath size is too long");
      return false;
    }

    int ret = mkdir(folderPath, S_IRWXU | S_IRWXG | S_IXOTH);
    if (ret == 0 || errno == EEXIST) {
      MY_LOGD("mkdir(%s) OK", folderPath);
      return true;
    }
    return false;
  };

  if (tryMkDir("/data/vendor/camera_dump"))
    return;

  if (tryMkDir("/data/vendor/scenario_recorder_log"))
    return;

  if (tryMkDir("/data/scenario_recorder_log"))
    return;

  strncpy(folderPath, "/data/vendor", bufferSize);
}

void ScenarioRecorder::writeNDDToHeadline(Buffer* pBuf,
                                          int32_t uniquekey,
                                          int32_t requestNo) {
  std::unique_ptr<char[]> strBuffer =
      std::make_unique<char[]>(MAX_LOG_BUFFER_SIZE);
  char* bufferPtr = strBuffer.get();
  int inUsed = 0, unUsed = MAX_LOG_BUFFER_SIZE;
  BUILD_STRING(bufferPtr, unUsed, "[UKey: %d][ReqNum: %d]", uniquekey,
               requestNo);
  inUsed = MAX_LOG_BUFFER_SIZE - unUsed;
  writeStringToHeadline(pBuf, strBuffer.get(), inUsed);
}

void ScenarioRecorder::writeStringToHeadline(Buffer* targetBuffer,
                                             const char* srcBuffer,
                                             int32_t contentSize) {
  std::lock_guard<std::mutex> lk(targetBuffer->mHeadLineMx);
  if (contentSize < targetBuffer->mEmptyHeadLineSize - 1) {
    char* headlineContent =
        reinterpret_cast<char*>(targetBuffer->mNextHeadLineEmpty);
    ::memcpy(headlineContent, srcBuffer, contentSize);

    targetBuffer->mNextHeadLineEmpty += contentSize;
    targetBuffer->mEmptyHeadLineSize -= contentSize;

    MY_LOGD_IF(mLogLevel, "LogHeadline:%s", targetBuffer->mHeadLineData);
  } else {
    MY_LOGW("Headline size is not enough");
  }
}

ScenarioError ScenarioRecorder::queryNddInfo(const IMetadata* pHalMeta,
                                             int32_t& ukey,
                                             int32_t& reqId,
                                             int32_t& frameId) {
  CHECK_POINTER(pHalMeta, "input metadata is nullptr, we can't parse key");

  auto pNdd = INdd::getInstance();
  CHECK_POINTER(pNdd, "pNdd is nullptr, we can't parse key");
  pNdd->query_uniquekey(*pHalMeta, ukey, reqId, frameId);

  return SCEN_OK;
}

void ScenarioRecorder::submitDecisionRecord(const DecisionParam& param,
                                            const char* reasonString) {
  if (!mReadyToService.load(std::memory_order_relaxed)) {
    return;
  }

  char strBuffer[MAX_LOG_BUFFER_SIZE];
  char* bufferPtr = strBuffer;
  int inUsed = 0, unUsed = MAX_LOG_BUFFER_SIZE;
  if (param.sensorId != -1) {
    uint32_t sensorDev = querySendorDevIdx(param.sensorId);
    BUILD_STRING(bufferPtr, unUsed, "[SensorDevName: %s]",
                 SENSOR_DEV_TO_STRING(sensorDev));
  }

  const DebugSerialNumInfo& dbgInfo = param.dbgNumInfo;
  if (dbgInfo.frameNum != -1) {
    BUILD_STRING(bufferPtr, unUsed, "[FrameNum: %d]", dbgInfo.frameNum);
  }

  auto stringConverter = ConvertToString::getInstance();
  const char* moduleName = stringConverter.getModuleName(param.moduleId);
  const char* decisonStr = stringConverter.getDecisionName(param.decisionType);
  BUILD_STRING(bufferPtr, unUsed, "[ModuleName: %s][Decision: %s]", moduleName,
               decisonStr);

  BUILD_STRING(bufferPtr, unUsed, " %s", reasonString);
  // MY_LOGD("%s", strBuffer);

  inUsed = MAX_LOG_BUFFER_SIZE - unUsed;

  LogHeader* header = nullptr;
  Buffer* activeBuffer;
  size_t contentSize = inUsed + 1;  // Reserve space for enf of string
  if (__UNLIKELY(contentSize > MAX_LOG_BUFFER_SIZE))
    contentSize = MAX_LOG_BUFFER_SIZE;

  if (__UNLIKELY(!allocLogSpace(dbgInfo.uniquekey, dbgInfo.reqNum,
      param.isCapture, sizeof(LogHeader) + contentSize, &header,
      &activeBuffer)))
    return;

  header->content = reinterpret_cast<char*>(
      reinterpret_cast<intptr_t>(header) + sizeof(LogHeader));
  safeStrncpy(header->content, strBuffer, contentSize);
  MY_LOGD_IF(mLogLevel, "req: %d. Content:%s", dbgInfo.reqNum, header->content);

  writeLogDone(activeBuffer);

  updateWriterLifeCycle(dbgInfo.uniquekey, dbgInfo.reqNum, param.isCapture);
}

void ScenarioRecorder::submitDecisionRecord(const IMetadata* pHalMeta,
                                            const DecisionInput& param,
                                            const char* reasonString) {
  DecisionParam decisionParams;
  DebugSerialNumInfo& dbgInfo = decisionParams.dbgNumInfo;
  queryNddInfo(pHalMeta, dbgInfo.uniquekey, dbgInfo.reqNum, dbgInfo.frameNum);

  decisionParams.sensorId = param.staticInfo.sensorId;
  decisionParams.decisionType = param.decisionType;
  decisionParams.moduleId = param.staticInfo.moduleId;
  decisionParams.isCapture = param.isCapture;
  submitDecisionRecord(decisionParams, reasonString);
}

void ScenarioRecorder::submitDecisionRecord(const int64_t nddKey,
                                            const DecisionInput& param,
                                            const char* reasonString) {
  DecisionParam decisionParams;
  DebugSerialNumInfo& dbgInfo = decisionParams.dbgNumInfo;
  auto pNdd = INdd::getInstance();
  pNdd->query_uniquekey(nddKey, dbgInfo.uniquekey, dbgInfo.reqNum,
                        dbgInfo.frameNum);

  decisionParams.sensorId = param.staticInfo.sensorId;
  decisionParams.decisionType = param.decisionType;
  decisionParams.moduleId = param.staticInfo.moduleId;
  decisionParams.isCapture = param.isCapture;
  submitDecisionRecord(decisionParams, reasonString);
}

void ScenarioRecorder::submitExecutionRecord(const ResultParam& param,
                                             const char* resultString) {
  if (!mReadyToService.load(std::memory_order_relaxed)) {
    return;
  }

  char strBuffer[MAX_LOG_BUFFER_SIZE];
  char* bufferPtr = strBuffer;
  int inUsed = 0, unUsed = MAX_LOG_BUFFER_SIZE;
  if (param.sensorId != -1) {
    uint32_t sensorDev = querySendorDevIdx(param.sensorId);
    BUILD_STRING(bufferPtr, unUsed, "[SensorDevName: %s]",
                 SENSOR_DEV_TO_STRING(sensorDev));
  }

  const DebugSerialNumInfo& dbgInfo = param.dbgNumInfo;
  if (dbgInfo.frameNum != -1) {
    BUILD_STRING(bufferPtr, unUsed, "[FrameNum: %d]", dbgInfo.frameNum);
  }

  auto stringConverter = ConvertToString::getInstance();
  const char* moduleName = stringConverter.getModuleName(param.moduleId);
  BUILD_STRING(bufferPtr, unUsed, "[ModuleName: %s]", moduleName);

  if (param.stageId != -1) {
    const char* stageStr = stringConverter.getStageName(param.stageId);
    BUILD_STRING(bufferPtr, unUsed, "[%s]", stageStr);
  } else {
    BUILD_STRING(bufferPtr, unUsed, "[INVALID_STAGE]");
  }

  const char* decStr = stringConverter.getDecisionName(param.decisionType);
  BUILD_STRING(bufferPtr, unUsed, "[Result: %s]", decStr);

  BUILD_STRING(bufferPtr, unUsed, " %s", resultString);
  // MY_LOGD("%s", strBuffer);

  inUsed = MAX_LOG_BUFFER_SIZE - unUsed;

  LogHeader* header = nullptr;
  Buffer* activeBuffer;
  size_t contentSize = inUsed + 1;  // Reserve space for enf of string
  if (__UNLIKELY(contentSize > MAX_LOG_BUFFER_SIZE))
    contentSize = MAX_LOG_BUFFER_SIZE;

  if (__UNLIKELY(!allocLogSpace(dbgInfo.uniquekey, dbgInfo.reqNum,
      param.isCapture, sizeof(LogHeader) + contentSize, &header,
      &activeBuffer)))
    return;

  header->content = reinterpret_cast<char*>(reinterpret_cast<intptr_t>(header) +
                                            sizeof(LogHeader));
  safeStrncpy(header->content, strBuffer, contentSize);
  MY_LOGD_IF(mLogLevel, "req: %d. Content:%s", dbgInfo.reqNum, header->content);

  if (param.writeToHeadline) {
    std::unique_ptr<char[]> strBuffer =
        std::make_unique<char[]>(MAX_LOG_BUFFER_SIZE);
    int unUsed = MAX_LOG_BUFFER_SIZE;
    char* str = strBuffer.get();
    BUILD_STRING(str, unUsed, ", %s", resultString);
    int inUsed = MAX_LOG_BUFFER_SIZE - unUsed;
    writeStringToHeadline(activeBuffer, strBuffer.get(), inUsed);
  }

  writeLogDone(activeBuffer);

  updateWriterLifeCycle(dbgInfo.uniquekey, dbgInfo.reqNum, param.isCapture);
}

void ScenarioRecorder::submitExecutionRecord(const IMetadata* pHalMeta,
                                             const ExecResultInput& param,
                                             const char* resultString) {
  ResultParam resultParam;
  DebugSerialNumInfo& dbgInfo = resultParam.dbgNumInfo;
  queryNddInfo(pHalMeta, dbgInfo.uniquekey, dbgInfo.reqNum, dbgInfo.frameNum);

  resultParam.sensorId = param.staticInfo.sensorId;
  resultParam.decisionType = param.decisionType;
  resultParam.stageId = param.stageId;
  resultParam.moduleId = param.staticInfo.moduleId;
  resultParam.writeToHeadline = param.writeToHeadline;
  resultParam.isCapture = param.isCapture;
  submitExecutionRecord(resultParam, resultString);
}

void ScenarioRecorder::submitExecutionRecord(const int64_t nddKey,
                                             const ExecResultInput& param,
                                             const char* resultString) {
  ResultParam resultParam;
  DebugSerialNumInfo& dbgInfo = resultParam.dbgNumInfo;
  auto pNdd = INdd::getInstance();
  pNdd->query_uniquekey(nddKey, dbgInfo.uniquekey, dbgInfo.reqNum,
                        dbgInfo.frameNum);

  resultParam.sensorId = param.staticInfo.sensorId;
  resultParam.decisionType = param.decisionType;
  resultParam.stageId = param.stageId;
  resultParam.moduleId = param.staticInfo.moduleId;
  resultParam.writeToHeadline = param.writeToHeadline;
  resultParam.isCapture = param.isCapture;
  submitExecutionRecord(resultParam, resultString);
}

uint32_t ScenarioRecorder::querySendorDevIdx(int32_t sensorIdx) {
  auto pIHalSensorList = IHalSensorList::get();
  if (!pIHalSensorList) {
    MY_LOGE("pIHalSensorList is nullptr");
    return 0;
  }
  uint32_t sensorDev = pIHalSensorList->querySensorDevIdx(sensorIdx);

  return sensorDev;
}

bool ScenarioRecorder::isScenarioRecorderOn() {
  return mbIsScenarioRecorderOn;
}

inline size_t ScenarioRecorder::safeStrlen(const char* str, size_t maxLen) {
  size_t n = 0;
  const char* c = str;
  while (*c != '\0' && n < maxLen) {  // Manually unroll
    n++;
    c++;
    if (*c == '\0')
      break;
    n++;
    c++;
    if (*c == '\0')
      break;
    n++;
    c++;
    if (*c == '\0')
      break;
    n++;
    c++;
  }

  return (n < maxLen) ? n : maxLen;
}

inline size_t ScenarioRecorder::safeStrncpy(char* dest,
                                            const char* src,
                                            size_t size) {
  // We have calculated the string length in size
  // and we use memcpy() for efficiency
  ::memcpy(dest, src, size);
  dest[size - 1] = '\0';
  // coverity[overflow_sink : FALSE]
  return size - 1;
}

inline std::unique_ptr<ScenarioRecorder::Buffer>
ScenarioRecorder::allocEmptyBuffer() {
  std::unique_ptr<Buffer> empty;

  if (mEmptyBuffers.empty()) {
    empty = std::make_unique<Buffer>();
    std::atomic_thread_fence(std::memory_order_release);
  } else {
    // LIFO for page locality
    empty = std::move(mEmptyBuffers.back());
    mEmptyBuffers.pop_back();
  }

  ::clock_gettime(CLOCK_REALTIME, &empty->mTimeStamp);

  return empty;
}

inline void ScenarioRecorder::writeLogDone(Buffer* activeBuffer) {
  if (__UNLIKELY(activeBuffer->mNumOfWriting.fetch_sub(
                     1, std::memory_order_release) == 1 &&
                 activeBuffer->mIsTerminated.load(std::memory_order_relaxed))) {
    // The last log to be written in the buffer, wake up flush thread
    mBufferCond.notify_one();
  }
}

bool ScenarioRecorder::allocLogSpace(int32_t uniquekey,
                                     int32_t reqNo,
                                     bool isCapture,
                                     size_t size,
                                     LogHeader** logSpace,
                                     Buffer** activeBuffer) {
  // compile-time optimized
  if (sizeof(void*) == 4)
    size = (size + 3) & ~(0x3);
  else
    size = (size + 7) & ~(0x7);

  if (__UNLIKELY(size > BUFFER_SIZE)) {
    MY_LOGF("Log size too large: %zu", size);
    return false;
  }

  LogHeader* header = nullptr;

  {
    // mBufferMutex is only to protect space allocation
    // Writing can be done simutaneously, but syncronized with mNumOfWriting
    std::unique_lock<std::mutex> lock(mBufferMutex);

    auto requestNewLogBuffer = [this](int64_t k, int32_t u,
                                      int32_t r, bool isCapture) -> Buffer* {
      std::unique_ptr<Buffer> empty = allocEmptyBuffer();
      Buffer* buf = empty.get();
      buf->mUniquekey = u;
      buf->mRequestNo = r;
      buf->mIsCapture = isCapture;
      writeNDDToHeadline(buf, u, r);
      if (!mLogTable.emplace(k, std::move(empty)).second) {
        MY_LOGF("Emplace log buffer fail");
      }
      mWritingList.push_back(k);

      return buf;
    };

    Buffer* buffer = nullptr;
    auto key =
        ScenarioKeyGenerator(uniquekey, reqNo, isCapture).getScenarioKey();
    auto find = mLogTable.find(key);
    if (find == mLogTable.end()) {
      buffer = requestNewLogBuffer(key, uniquekey, reqNo, isCapture);
    } else {
      buffer = find->second.get();
      while (buffer->mIsFull) {
        buffer = buffer->nextBuffer.get();
      }

      if (__UNLIKELY(buffer->mEmptySize < size)) {
        // Finish writing
        buffer->mIsTerminated.store(true, std::memory_order_release);
        buffer->mIsFull = true;
        buffer->nextBuffer = allocEmptyBuffer();

        // Use new buffer
        buffer = buffer->nextBuffer.get();
        buffer->mHasHeadline = false;
      }
    }

    if (__UNLIKELY(buffer == nullptr)) {
      MY_LOGF("buffer is nullptr");
      return false;
    }

    // Keep headline at the start of the buffer.
    if (buffer->hasData() == false
        && buffer->mHasHeadline) {
      LogHeader* headLineHeader =
          reinterpret_cast<LogHeader*>(buffer->mNextEmpty);
      headLineHeader->size = sizeof(LogHeader) + HEAD_CONTENT_MAX_SIZE;
      headLineHeader->content = reinterpret_cast<char*>(
          reinterpret_cast<intptr_t>(headLineHeader) + sizeof(LogHeader));

      buffer->mNextEmpty += headLineHeader->size;
      buffer->mEmptySize -= headLineHeader->size;
    }

    header = reinterpret_cast<LogHeader*>(buffer->mNextEmpty);
    header->size = size;
    *activeBuffer = buffer;
    buffer->mNumOfWriting.fetch_add(1, std::memory_order_relaxed);
    buffer->mNextEmpty += size;
    buffer->mEmptySize -= size;
  }

  *logSpace = header;

  MY_LOGD_IF(mLogLevel, "req: %d, size = %zu, %p of buffer %p",
      reqNo, size, *logSpace, *activeBuffer);

  return true;
}

std::shared_ptr<FileWriter> ScenarioRecorder::getFileWriterFromContainer(
    int32_t requestNo, int32_t uniquekey, bool isCapture) {
  std::lock_guard<std::mutex> lock(mFileWriterMutex);
  auto key =
      ScenarioKeyGenerator(uniquekey, requestNo, isCapture).getScenarioKey();

  auto captureFind = mCaptureFileWriterContainer.find(key);
  if (captureFind != mCaptureFileWriterContainer.end()) {
    return captureFind->second;
  }

  auto previewFind = mPreviewFileWriterContainer.find(uniquekey);
  if (previewFind != mPreviewFileWriterContainer.end()) {
    return previewFind->second;
  }

  auto fileWriter = std::make_shared<FileWriter>(-1, -1, -1, false);
  return fileWriter;
}

void ScenarioRecorder::updateWriterLifeCycle(int32_t uniquekey,
    int32_t requestNo, bool isCapture) {
  auto key =
      ScenarioKeyGenerator(uniquekey, requestNo, isCapture).getScenarioKey();
  auto writer = getFileWriterFromContainer(requestNo, uniquekey, isCapture);
  writer->updateTouchTime();

  {
    std::lock_guard<std::mutex> lk(mLifeMx);

    auto tableFind = mLifeTable.find(key);
    if (tableFind != mLifeTable.end()) {
      tableFind->second->updateTouchTime();
    }
  }
}

void ScenarioRecorder::openFileWriter(std::shared_ptr<FileWriter> fileWriter,
                                      const char* intent) {
  if (__UNLIKELY(fileWriter == nullptr)) {
    return;
  }

  int32_t uniquekey = fileWriter->getUniqueKey();
  int32_t reqNum = fileWriter->getRequestNo();
  int32_t frameNo = fileWriter->getFrameNo();
  char prefix[FILE_TAG_STRING_SIZE] = {};
  auto inUsed = ::snprintf(prefix, sizeof(prefix), "%09d_%04d_%04d_%s_",
                           uniquekey, reqNum, frameNo, intent);
  if (inUsed > 0) {
    char folderPath[128] = {};
    getFolderPath(folderPath, sizeof(folderPath));
    fileWriter->setFolder(folderPath);
    fileWriter->open(true, prefix);
  } else {
    MY_LOGW("snprintf for file name fail");
  }
}

void ScenarioRecorder::serviceThreadEntry() {
  setThreadName("ScenarioRecorder");

  static constexpr int PRIORITY_LEVEL[] = {19, 10, 0, -4};
  static constexpr int PRIORITY_LEVEL_HIGH_LOADING = 2;
  static constexpr int PRIORITY_LEVEL_MAX =
      sizeof(PRIORITY_LEVEL) / sizeof(PRIORITY_LEVEL[0]) - 1;
  int currentPriority = 0;
  setNiceValue(PRIORITY_LEVEL[currentPriority]);

  const int flushIntervalMs = NSCam::Utils::Properties::property_get_int32(
      SCE_REC_FLUSHMS_PROP_NAME, SCE_REC_DEFAULT_FLUSH_MS);
  const int saveToRemoveNum = NSCam::Utils::Properties::property_get_int32(
      SCE_REC_SAVETOREMOVENUM_NAME, SCE_REC_SAVETOREMOVENUM);

  MY_LOGI("saveToRemoveNum: %d", saveToRemoveNum);
  MY_LOGI("ScenarioRecorder is running; flushInterval = %d ms",
          flushIntervalMs);

  auto continueWorking = [this] {
    return (mContinueWorking.load(std::memory_order_relaxed) ||
            !mToBeFlushed.empty());
  };

  unsigned int nLogWritten = 0;
  unsigned int tick = 0;
  while (true) {
    Buffer* writingBuffer = nullptr;
    size_t toBeFlushedRemain = 0;
    tick++;

    {
      std::unique_lock<std::mutex> lock(mBufferMutex);

      while (continueWorking()) {
        if (mToBeFlushed.empty()) {
          if (currentPriority > 0) {
            // There is no log buffer to print.
            // Therefore we slow down daemon thread.
            currentPriority--;
            setNiceValue(PRIORITY_LEVEL[currentPriority]);
          }

          if (mContinueWorking.load(std::memory_order_relaxed)) {
            if (flushIntervalMs > 0)
              mBufferCond.wait_for(lock,
                                   std::chrono::milliseconds(flushIntervalMs));
            else
              std::this_thread::yield();

            if (!continueWorking())
              break;

            if (mToBeFlushed.empty() && !mLogTable.empty()) {
              /* In this section, service thread hasn't get a
                 log buffer to print. Therefore service thread finds an
                 appropriate writing buffer to put in flushed queue. */
              int64_t key = mWritingList.front();
              {
                std::lock_guard<std::mutex> lk(mLifeMx);

                auto tableFind = mLifeTable.find(key);
                if (tableFind != mLifeTable.end()) {
                  // keep writing it if it is not expired
                  // Capture log coud be keep for a few second
                  if (tableFind->second->isUnexpired()) {
                    if (tableFind->second->mIsCapture) {
                      mWritingList.pop_front();
                      mWritingList.push_back(key);
                    }
                    continue;
                  } else {
                    mLifeTable.erase(tableFind->first);
                  }
                } else {
                  int32_t reqNo = -100;
                  auto bufferPair = mLogTable.find(key);
                  if (bufferPair != mLogTable.end()) {
                    reqNo = bufferPair->second->mRequestNo;
                  }

                  if (reqNo < 0) {
                    MY_LOGW("req: %d < 0. Cannot find key in the lifeTable."
                        , reqNo);
                  } else {
                    MY_LOGW("req: %d. Cannot find key in the lifeTable. "
                        "Put it back in mWritingList again", reqNo);
                    mWritingList.pop_front();
                    mWritingList.push_back(key);
                    continue;
                  }
                }
              }

              // Put the writing buffer into flushed queue
              auto bufferPair = mLogTable.find(key);
              if (bufferPair != mLogTable.end() &&
                  bufferPair->second->hasData()) {
                MY_LOGD_IF(mLogLevel, "req: %d. push it into mToBeFlushed",
                    bufferPair->second->mRequestNo);
                mToBeFlushed.emplace_back(std::move(bufferPair->second));
                mLogTable.erase(bufferPair->first);
                mWritingList.pop_front();
              }
            }
          }
        } else {
          if (currentPriority < PRIORITY_LEVEL_MAX) {
            if (mToBeFlushed.size() > 10) {
              currentPriority = PRIORITY_LEVEL_MAX;
              setNiceValue(PRIORITY_LEVEL[currentPriority]);
            } else if (mToBeFlushed.size() > 3 &&
                       currentPriority < PRIORITY_LEVEL_HIGH_LOADING) {
              currentPriority = PRIORITY_LEVEL_HIGH_LOADING;
              setNiceValue(PRIORITY_LEVEL[currentPriority]);
            }
          }

          // Search final buffer and wait until it is written done
          Buffer *buf = mToBeFlushed.front().get();
          while (buf && buf->mIsFull) {
            buf = buf->nextBuffer.get();
          }
          if (buf) {
            // Ensure that log buffer has finished writing.
            while (buf->mNumOfWriting.load(
                      std::memory_order_acquire) > 0) {
              mBufferCond.wait_for(lock, std::chrono::milliseconds(
                                            SCE_REC_WAIT_WRITING_INTERVAL_MS));
            }
          }

          writingBuffer = mToBeFlushed.front().get();
          toBeFlushedRemain = mToBeFlushed.size() - 1;
          break;
        }
      }
    }

    // There is only one condition that "writingBuffer" is nullptr.
    // That is service daemon not to work anymore.
    if (writingBuffer == nullptr)
      break;

    auto fileWriter = getFileWriterFromContainer(writingBuffer->mRequestNo,
        writingBuffer->mUniquekey, writingBuffer->mIsCapture);
    if (fileWriter->isOpened()) {
      const LogHeader* header =
          reinterpret_cast<const LogHeader*>(writingBuffer->getData());
      Buffer *buf = writingBuffer;
      char *headLineContent = header->content;

      // first buffer's headline content size (-1: Reserve space for '\0')
      size_t headLineRemainingSize = HEAD_CONTENT_MAX_SIZE - 1;
      while (buf) {
        // Fill up headline before we start to write files
        std::lock_guard<std::mutex> lk(buf->mHeadLineMx);
        size_t currentBufHeadContentSize =
            HEAD_CONTENT_MAX_SIZE - buf->mEmptyHeadLineSize;
        size_t headContentSize = 0;
        // headContentSize cannot > headLineRemainingSize
        if (headLineRemainingSize > currentBufHeadContentSize) {
          headContentSize = currentBufHeadContentSize;
        } else {
          MY_LOGW("Set headContentSize %zu to %zu because of exceeding limit",
              currentBufHeadContentSize, headLineRemainingSize);
          headContentSize = headLineRemainingSize;
        }

        if (buf->nextBuffer.get() == nullptr) {
          headContentSize++;  // Reserve space for the end of line '\0'
          safeStrncpy(headLineContent, buf->mHeadLineData, headContentSize);
        } else {
          ::memcpy(headLineContent, buf->mHeadLineData, headContentSize);
        }

        headLineRemainingSize -= headContentSize;
        buf = buf->nextBuffer.get();
        headLineContent += headContentSize;
      }

      // Write content into file
      buf = writingBuffer;
      while (buf) {
        header =
          reinterpret_cast<const LogHeader*>(buf->getData());
        intptr_t filled = buf->mNextEmpty -
                          reinterpret_cast<intptr_t>(buf->getData());
        intptr_t printed = 0;
        while (printed < filled) {
          fileWriter->onWriteLog(header->content);
          printed += static_cast<intptr_t>(header->size);
          header = reinterpret_cast<const LogHeader*>(
              reinterpret_cast<intptr_t>(header) +
              static_cast<intptr_t>(header->size));
          nLogWritten++;
        }

        buf = buf->nextBuffer.get();
      }

      if (toBeFlushedRemain == 0) {
        fileWriter->flush(true);
      }
    } else {
      MY_LOGE_IF(mIsEnablePreviewLog, "Unable to open file. Please disable "
          "SELinux and restart camerahalserver. !!!");
    }

    {
      std::lock_guard<std::mutex> lock(mFileWriterMutex);
      auto pushKeyLifeIntoSetFromOldToYoug =
          [](std::pair<int64_t, time_t> keyLife,
          std::vector<std::pair<int64_t, time_t>>& keyLifeSet) {
        if (keyLifeSet.empty()) {
          keyLifeSet.push_back(keyLife);
        } else {
          for (auto it = keyLifeSet.begin(); it <= keyLifeSet.end(); it++) {
            if (it == keyLifeSet.end()) {
              keyLifeSet.push_back(keyLife);
              break;
            } else if (keyLife.second > it->second) {
              keyLifeSet.insert(it, keyLife);
              break;
            }
          }
        }
      };

      std::vector<std::pair<int64_t, time_t>> needRemoveKeyLifeSet {};
      for (auto&& writerPair : mCaptureFileWriterContainer) {
        int64_t key = writerPair.first;
        time_t life = writerPair.second->getLifeTime();
        std::pair keyLife(key, life);
        pushKeyLifeIntoSetFromOldToYoug(keyLife, needRemoveKeyLifeSet);
      }

      for (const auto& keyLife : needRemoveKeyLifeSet) {
        MY_LOGI("fileWriters in container: key: %" PRId64 ", life: %ld",
            keyLife.first, keyLife.second);
      }

      // always erase the older fileWriters over saveToRemoveNum
      // in mCaptureFileWriterContainer
      if (needRemoveKeyLifeSet.size() > saveToRemoveNum) {
        needRemoveKeyLifeSet.resize(
            needRemoveKeyLifeSet.size() - saveToRemoveNum);
      } else {
        needRemoveKeyLifeSet.clear();
      }

      for (const auto& keyLife : needRemoveKeyLifeSet) {
        MY_LOGI("Removed fileWriters in container: key: %" PRId64 ", life: %ld",
            keyLife.first, keyLife.second);
        mCaptureFileWriterContainer.erase(keyLife.first);
      }
    }

    {
      std::lock_guard<std::mutex> lock(mBufferMutex);

      writingBuffer->clear();
      if (mEmptyBuffers.size() >= 3)
        mEmptyBuffers.pop_front();
      mEmptyBuffers.emplace_back(std::move(mToBeFlushed.front()));

      mToBeFlushed.pop_front();

      MY_LOGD("mToBeFlushed(%zu), mWritingList(%zu), mEmptyBuffers(%zu)",
              mToBeFlushed.size(), mWritingList.size(), mEmptyBuffers.size());
    }
  }

  MY_LOGI("Scenario recorder stopped");
}

void ScenarioRecorder::recordNddInfo(int32_t uniqueKey,
                                     int32_t reqNo,
                                     int32_t frameNo,
                                     bool isCapture) {
  ScenarioKeyGenerator generator(uniqueKey, reqNo, isCapture);
  auto key = generator.getScenarioKey();
  {
    std::lock_guard<std::mutex> lock(mFileWriterMutex);
    if (isCapture) {
      auto find = mCaptureFileWriterContainer.find(key);
      if (find == mCaptureFileWriterContainer.end()) {
        std::shared_ptr<FileWriter> writer =
            std::make_shared<FileWriter>(uniqueKey, reqNo, frameNo, isCapture);
        openFileWriter(writer, "capture");
        mCaptureFileWriterContainer.emplace(key, writer);
      }
    } else {
      mIsEnablePreviewLog = NSCam::Utils::Properties::property_get_int32(
          "vendor.debug.camera.scenarioRecorder.isEnablePreviewLog", 1);
      if (mIsEnablePreviewLog) {
        auto find = mPreviewFileWriterContainer.find(uniqueKey);
        if (find == mPreviewFileWriterContainer.end()) {
          std::shared_ptr<FileWriter> writer =
              std::make_shared<FileWriter>(uniqueKey, reqNo, frameNo,
              isCapture);
          openFileWriter(writer, "preview");
          mPreviewFileWriterContainer.emplace(uniqueKey, writer);
        }
      }
    }
  }


  {
    std::lock_guard<std::mutex> lock(mLifeMx);
    int32_t flushTime = SCE_REC_DEFAULT_FLUSH_PREVIEW_MS;
    if (isCapture) {
      flushTime = property_get_int32(
          "vendor.debug.camera.scenarioRecorder.flushCapMs",
          SCE_REC_DEFAULT_FLUSH_CAP_MS);
      MY_LOGD("req: %d. Set capture flush time (ms): %d", reqNo, flushTime);
    } else {
      flushTime = property_get_int32(
          "vendor.debug.camera.scenarioRecorder.flushPreviewMs",
          SCE_REC_DEFAULT_FLUSH_PREVIEW_MS);
    }
    std::unique_ptr<LifeCycleControl> lifeCycle =
        std::make_unique<LifeCycleControl>(key, flushTime, isCapture);
    mLifeTable.emplace(key, std::move(lifeCycle));
  }
}

class ScenarioRecorderInitializerImpl {
 public:
  ScenarioRecorderInitializerImpl();
  ~ScenarioRecorderInitializerImpl();

 private:
  int32_t mEnable;
  ScenarioRecorder* mRecorder;
};

ScenarioRecorderInitializerImpl::ScenarioRecorderInitializerImpl() {
  mEnable = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.scenarioRecorder.enable", 0);
  if (mEnable == 1) {
    mRecorder =
        reinterpret_cast<ScenarioRecorder*>(IScenarioRecorder::getInstance());
    mRecorder->init();
  } else {
    mRecorder = nullptr;
  }
}

ScenarioRecorderInitializerImpl::~ScenarioRecorderInitializerImpl() {
  if (mEnable) {
    mRecorder->unInit();
  }
}

ScenarioRecorderInitializer::ScenarioRecorderInitializer() {
  mImpl = std::make_unique<ScenarioRecorderInitializerImpl>();
}

ScenarioRecorderInitializer::~ScenarioRecorderInitializer() = default;

}  // namespace scenariorecorder
}  // namespace TuningUtils
}  // namespace NSCam
