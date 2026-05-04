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

#ifndef UTILS_TUNINGUTILS_SCENARIORECORDER_SCENARIORECORDER_H_
#define UTILS_TUNINGUTILS_SCENARIORECORDER_SCENARIORECORDER_H_

#include <mtkcam-interfaces/utils/ScenarioRecorder/IScenarioRecorder.h>

#include <signal.h>
#include <time.h>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <map>
#include <utility>

#define FILE_TIME_STAMP_STRING_SIZE 40
#define FILE_TAG_STRING_SIZE 30

namespace NSCam {
namespace TuningUtils {
namespace scenariorecorder {

enum ScenarioError {
  SCEN_OK = 0,
  SCEN_ERR = 1,
};

struct LogHeader {
  size_t size;
  char* content;

  // Debug information
  DebugSerialNumInfo dbgInfo;

  LogHeader() : size(0), content(nullptr){}
};

class FileWriter {
 public:
  explicit FileWriter(int32_t uniqueKey, int32_t reqNo, int32_t frameNo,
      bool isCapture);

  ~FileWriter() {
    if (mFd >= 0)
      close();
  }

  void setFolder(const char* folderPath) {
    if (folderPath) {
      mFolderPath = folderPath;
    }
  }

  bool isOpened() { return (mFd >= 0); }

  const char* getCurrentFilePath() const { return mFilePath.c_str(); }
  inline int32_t getUniqueKey() const {
    return mUniquekey;
  }

  inline int32_t getRequestNo() const {
    return mRequestNo;
  }

  inline int32_t getFrameNo() const {
    return mFrameNo;
  }

  inline int64_t getWriterId() const {
    return mWriterId;
  }

  inline time_t getLifeTime() const {
    std::lock_guard<std::mutex> lk(mTimeMx);
    timespec currentTime;
    ::clock_gettime(CLOCK_REALTIME, &currentTime);
    return (currentTime.tv_sec - mTimeStamp.tv_sec);
  }

  inline void updateTouchTime() {
    std::lock_guard<std::mutex> lk(mTimeMx);
    ::clock_gettime(CLOCK_REALTIME, &mTimeStamp);
  }

  void reserveSpace(bool inSignal);
  bool open(bool newSession = true,
            const char* prefix = "",
            bool inSignal = false);
  void close();
  void flush(bool deepFlush);
  void onWriteLog(const char* log);

 private:
  static constexpr size_t MAX_FILE_SIZE = 180 * 1024 * 1024;  // 180 MB
  // FileWriter cache is 24 KB. It writes log into file when
  // it reaches almost 24 KB. But not deep flush.
  static constexpr size_t BUFFER_SIZE = 6 * 4096;  // 24 KB

  char* mBufferEmpty;
  size_t mBufferFilled;
  size_t mBytesWritten;
  int mPid;
  int mFd;
  char mBuffer[BUFFER_SIZE];
  std::string mFolderPath;
  std::string mFilePath;
  char mSessionTimestamp[FILE_TIME_STAMP_STRING_SIZE];  // Time string
  char mFileTag[FILE_TAG_STRING_SIZE];
  bool mInSignal;
  int mFileSerial;
  int64_t mWriterId;

  mutable std::mutex mTimeMx;
  timespec mTimeStamp;

  // NDD attributes
  int32_t mUniquekey;
  int32_t mRequestNo;
  int32_t mFrameNo;

  inline char* getBufferBegin() { return mBuffer; }

  inline char* getBuffer() { return mBufferEmpty; }

  inline size_t getBufferSize() const { return BUFFER_SIZE - mBufferFilled; }

  inline int getPid() const { return mPid; }

  void write(size_t size, bool isCompleted = false);
};

class ScenarioKeyGenerator {
 public:
  explicit ScenarioKeyGenerator(const int32_t timestamp,
      const int32_t requestId, const bool isCapture) {
        mScenarioKey = (static_cast<int64_t>(timestamp) << TIMESTAMP_SHIFT)
            | (static_cast<int64_t>(requestId) << REQUEST_ID_SHIFT)
            | (static_cast<int64_t>(isCapture) << ISCAPTURE_ID_SHIFT);
  }

  inline int64_t getScenarioKey() const {
    return mScenarioKey;
  }
 private:
  static constexpr int32_t ISCAPTURE_ID_SHIFT = 48;
  static constexpr int32_t TIMESTAMP_SHIFT = 16;
  static constexpr int32_t REQUEST_ID_SHIFT = 0;
  int64_t mScenarioKey;
};

class ScenarioRecorder : public IScenarioRecorder {
 public:
  /**
    *  Tell scenario recorder NddInformation. So that it
    *  could handle Ndd debug task by itself.
    *  @param uniqueKey          - Pipeline unique key.
    *  @param reqNo              - Pipeline request number.
    *  @param frameNo            - Pipeline frame number.
    */
  void recordNddInfo(int32_t uniqueKey, int32_t reqNo,
      int32_t frameNo, bool isCapture);
  /**
   *  Check if scenario recorder is enable or not.
   *  @return if true means that scenario recorder is available
   */
  bool isScenarioRecorderOn();
  /**
   *  Submit decision record to ScenarioRecorder to record log string.
   *  @param pHalMeta       - HalMetadata
   *  @param param          - Decision parameters.
   *  @param reasonString   - Reason string which user want to present.
   */
  void submitDecisionRecord(const IMetadata* pHalMeta,
                                  const DecisionInput& param,
                                  const char* reasonString);
  /**
   * @brief Submit decision record to ScenarioRecorder to record log string.
   *
   * @param nddKey         - NDD key generated by NDDUtils.
   * @param param          - Decision parameters.
   * @param reasonString   - Reason string which user want to present.
   */
  void submitDecisionRecord(const int64_t nddKey,
                                  const DecisionInput& param,
                                  const char* reasonString);

  /**
   *  Submit execution record to ScenarioRecorder to record log string.
   *  @param pHalMeta       - HalMetadata
   *  @param param          - Execution result parameters
   *  @param resultString   - Result string which user want to present.
   */
  void submitExecutionRecord(const IMetadata* pHalMeta,
                                  const ExecResultInput& param,
                                  const char* resultString);

  /**
   * @brief Submit execution record to ScenarioRecorder to record log string.
   *
   * @param nddKey         - NDD key generated by NDDUtils.
   * @param param          - Execution result parameters.
   * @param resultString   - Result string which user want to present.
   */
  void submitExecutionRecord(const int64_t nddKey,
                                    const ExecResultInput& param,
                                    const char* resultString);

  ScenarioRecorder(void);
  virtual ~ScenarioRecorder(void);

 private:
  // Ring buffer structure and information
  static constexpr size_t BUFFER_SIZE = 256 * 1024;
  static constexpr size_t MAX_STRING_LEN = 128;
  static constexpr size_t HEAD_CONTENT_MAX_SIZE = 1024;

  struct Buffer {
    std::atomic_bool mIsTerminated;
    std::atomic_int mNumOfWriting;
    intptr_t mNextEmpty;
    size_t mEmptySize;
    int32_t mUniquekey;
    int32_t mRequestNo;
    bool mIsCapture;
    void* mData[BUFFER_SIZE / sizeof(void*)];  // Buffer size 256 KB
    timespec mTimeStamp;
    bool mIsFull;
    bool mHasHeadline;
    std::unique_ptr<Buffer> nextBuffer;

    // Headline content;
    mutable std::mutex mHeadLineMx;
    intptr_t mNextHeadLineEmpty;
    char mHeadLineData[HEAD_CONTENT_MAX_SIZE];
    size_t mEmptyHeadLineSize;

    Buffer()
        : mIsTerminated(false),
          mNumOfWriting(0),
          mUniquekey(-1),
          mRequestNo(-1),
          mIsCapture(false),
          mIsFull(false),
          mHasHeadline(true) {
      mNextEmpty = reinterpret_cast<intptr_t>(getData());
      mEmptySize = BUFFER_SIZE;

      // Headline content initialization
      mNextHeadLineEmpty = reinterpret_cast<intptr_t>(&mHeadLineData);
      mEmptyHeadLineSize = sizeof(mHeadLineData);
      mTimeStamp.tv_sec = 0;
      mTimeStamp.tv_nsec = 0;
    }

    void* getData() { return &(mData[0]); }

    const void* getData() const { return &(mData[0]); }

    void clear() {
      mIsTerminated.store(false, std::memory_order_relaxed);
      mNextEmpty = reinterpret_cast<intptr_t>(getData());
      mEmptySize = BUFFER_SIZE;
      mIsFull = false;
      mHasHeadline = true;
      nextBuffer = nullptr;

      // Headline content initialization
      {
        std::lock_guard<std::mutex> lk(mHeadLineMx);
        mNextHeadLineEmpty = reinterpret_cast<intptr_t>(&mHeadLineData);
        mEmptyHeadLineSize = sizeof(mHeadLineData);
      }
    }

    bool hasData() const {
      return (mNextEmpty != reinterpret_cast<intptr_t>(getData()));
    }
  };

  static constexpr clockid_t mClockId = CLOCK_MONOTONIC;

  // mBufferMutex need to proteck the following
  std::mutex mBufferMutex;
  std::deque<std::unique_ptr<Buffer>> mToBeFlushed;
  std::deque<std::unique_ptr<Buffer>> mEmptyBuffers;
  std::unordered_map<int64_t, std::unique_ptr<Buffer>> mLogTable;
  std::deque<int64_t> mWritingList;

  struct LifeCycleControl {
    int64_t mNddKey;
    timespec mTimeStamp;
    int32_t mLifeTime;
    bool mIsCapture = false;

    explicit LifeCycleControl(int64_t key, int32_t flushTime, bool isCapture)
        : mNddKey(key) , mLifeTime(flushTime), mIsCapture(isCapture) {
      ::clock_gettime(CLOCK_REALTIME, &mTimeStamp);
    }

    inline time_t getLifeTime() const {
      timespec currentTime;
      ::clock_gettime(CLOCK_REALTIME, &currentTime);
      return (currentTime.tv_sec - mTimeStamp.tv_sec);
    }

    inline void updateTouchTime() {
      ::clock_gettime(CLOCK_REALTIME, &mTimeStamp);
    }

    inline bool isUnexpired() const {
      // mLifeTime unit is ms, so *1000
      return (getLifeTime()*1000 > mLifeTime) ? false : true;
    }
  };

  std::mutex mLifeMx;
  std::unordered_map<int64_t, std::unique_ptr<LifeCycleControl>> mLifeTable;

  // mBufferMutex end
  std::atomic_bool mContinueWorking;
  std::condition_variable mBufferCond;

  // File writer map
  std::mutex mFileWriterMutex;
  std::unordered_map<int64_t,
      std::shared_ptr<FileWriter>> mCaptureFileWriterContainer;
  std::unordered_map<int32_t,
      std::shared_ptr<FileWriter>> mPreviewFileWriterContainer;
  std::shared_ptr<FileWriter> getFileWriterFromContainer(int32_t requestNo,
      int32_t uniquekey, bool isCapture);
  void openFileWriter(std::shared_ptr<FileWriter> fileWriter,
                      const char* intent);

  friend ScenarioRecorderInitializerImpl;
  std::atomic_bool mReadyToService;  // Only control in init/unint stage
  void init();
  void unInit();

  bool allocLogSpace(int32_t uniquekey,
                     int32_t reqNo,
                     bool isCapture,
                     size_t size,
                     LogHeader** logSpace,
                     Buffer** activeBuffer);
  std::unique_ptr<Buffer> allocEmptyBuffer();
  // If "Buffer" is written done, notify write done condition.
  void writeLogDone(Buffer* activeBuffer);

  // String handling
  static size_t safeStrlen(const char* str, size_t maxLen = MAX_STRING_LEN);
  static size_t safeStrncpy(char* dest, const char* src, size_t size);
  void writeNDDToHeadline(Buffer *pBuf, int32_t uniquekey, int32_t requestNo);
  void writeStringToHeadline(Buffer* targetBuffer,
                             const char* srcBuffer,
                             int32_t contentSize);

  inline unsigned int getLogSerial() { return ++mLogSerial; }
  void getFolderPath(char* folderPath, size_t bufferSize);
  void serviceThreadEntry();
  void updateWriterLifeCycle(int32_t uniquekey, int32_t requestNo,
      bool isCapture);
  /**
   *  Submit decision record to ScenarioRecorder to record log string.
   *  @param param          - Decision parameter.
   *  @param reasonString   - Reason string which user want to present.
   */
  void submitDecisionRecord(const DecisionParam& param,
                                  const char* reasonString);
  /**
   *  Submit decision record to ScenarioRecorder to record log string.
   *  @param param          - Result parameter.
   *  @param resultString   - Result string which user want to present.
   */
  void submitExecutionRecord(const ResultParam& param,
                                  const char* resultString);
  /**
   * @brief Query NDD information from HAL metadata
   *
   * @param[in] pHalMeta metadata
   * @param[out] ukey uniquekey
   * @param[out] reqId request number
   * @param[out] frameId frame number
   * @return ScenarioError
   */
  ScenarioError queryNddInfo(const IMetadata* pHalMeta,
      int32_t &ukey, int32_t &reqId, int32_t &frameId);

  uint32_t querySendorDevIdx(int32_t sensorIdx);

 private:
  uint32_t mLogSerial;  // We are always in mutex to get serial (allocate)
  bool mbIsScenarioRecorderOn;
  bool mIsEnablePreviewLog = true;
  std::mutex mReqRegisterMapMx;
  std::unordered_map<int32_t, int32_t> mReqRegisterMap;
  std::thread mFlushThread;
  int32_t mLogLevel;
};

}  // namespace scenariorecorder
}  // namespace TuningUtils
}  // namespace NSCam

#endif  // UTILS_TUNINGUTILS_SCENARIORECORDER_SCENARIORECORDER_H_
