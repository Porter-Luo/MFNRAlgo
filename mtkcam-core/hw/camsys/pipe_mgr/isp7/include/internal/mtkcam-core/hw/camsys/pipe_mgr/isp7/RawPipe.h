/*
 * Copyright (C) 2021 MediaTek Inc.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef HW_CAMSYS_PIPE_MGR_ISP7_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_RAWPIPE_H_
#define HW_CAMSYS_PIPE_MGR_ISP7_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_RAWPIPE_H_

#include <unistd.h>

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7/Types.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/Error.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/IRawPipe.h>

#include <deque>
#include <memory>
#include <string>

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

class PipeMgr;
class PipeStream;
class RequestLicenseMgr;

class RawPipe final : public IRawPipe {
 public:
  RawPipe(uint32_t const& rawPipeId, std::shared_ptr<PipeMgr> pipeMgr);
  RawPipe(RawPipe&& rawPipe);
  RawPipe(const RawPipe&) = delete;
  RawPipe& operator=(const RawPipe&) = delete;
  ~RawPipe();

  /**
   * IRawPipe
   */
  uint32_t getId() override;
  int32_t start() override;
  int32_t start(std::shared_ptr<RawPipeJobListener_T> jobListener) override;
  int32_t stop(StopOption opt = RELEASE_ALL) override;
  int32_t drain() override;
  int32_t waitUntilDrain() override;
  int32_t enque(RawPipeJob& job,
                std::unique_ptr<IRequestLicense>&& requestLicense) override;
  int32_t deque(RawPipeJob& job) override;
  int32_t queryCoreInputSize(uint32_t& width, uint32_t& height) override;
  int32_t queryPixelMode(uint32_t& pixelMode) override;
  void cleanBufferCache(uint64_t nodeIds) override {};

  /**
   * IRequestLicenseOperator
   */
  std::unique_ptr<IRequestLicense> acquire() override;
  std::unique_ptr<IRequestLicense> duplicate(int32_t availableFd) override;
  void release(std::unique_ptr<IRequestLicense>&& reqLicense,
               bool synchronous, bool verbose) override;

  // set the PipeStream instance which is bound to the RawPipe instance
  void setBoundPipeStream(std::shared_ptr<PipeStream> boundPipeStream);

  class DataDumpJob {
   public:
    DataDumpJob() = default;
    virtual ~DataDumpJob() = default;

    int64_t frameIdx_ = 0;
    std::string dumpFileName_;
  };  // class DataDumpJob

  class PipeJobQue {
   public:
    PipeJobQue() = default;
    ~PipeJobQue() = default;

    bool get(int64_t reqJobId, PipeJob& reqJob, bool first = false);
    void add(PipeJob const& reqJob);
    void addFront(PipeJob const& reqJob);
    void del(int64_t reqJobId);
    int32_t size();

   private:
    mutable std::mutex queLock_;
    std::deque<PipeJob> que_;
  };    // class PipeJobQue

  friend class PipeMgr;

  // raw engine rawi2 id
  const uint32_t rawPipeId_;
  bool eventLooping_;

  /**
   * @brief RawPipe internal state
   * TODO(MTK): add doxygen annotation to generate DOT graphs
   *
   * Allowed state transitions:
   * digraph RawPipe_FSM {
   *  ENTRY[shape=doublecircle,label="start"];
   *  EXIT[shape=doublecircle,label="end"];
   *
   *  ENTRY->INIT [label="RawPipe construction"]
   *  INIT                          -> STREAM_ON              [label="start()"]
   *  INIT                          -> STREAM_OFF_WITH_FRAME  [label="enque()"]
   *  STREAM_ON                     -> STREAM_OFF             [label="stop()"]
   *  STREAM_ON                     -> STREAM_ON_WITH_FRAME   [label="enque()"]
   *  STREAM_OFF_WITH_FRAME         -> STREAM_ON_WITH_FRAME   [label="start()"]
   *  STREAM_OFF                    -> STREAM_ON              [label="start()"]
   *  STREAM_ON_WITH_FRAME          -> STREAM_OFF             [label="stop()"]
   *  STREAM_OFF                    -> STREAM_OFF_WITH_FRAME  [label="enque()"]
   *  STREAM_ON_WITH_FRAME          -> INACTIVE_WITH_SPARE_PIPE_STREAM
   *}
   */
  enum class State : uint32_t {
    INIT,
    STREAM_OFF,
    STREAM_OFF_WITH_FRAME,
    STREAM_ON,
    STREAM_ON_WITH_FRAME,
  };
  static std::string toString(RawPipe::State state);

  mutable std::mutex stateLock_;
  RawPipe::State state_;

  std::mutex lock_;
  std::mutex controlLock_;
  std::shared_ptr<PipeMgr> pipemgr_;
  char streamonTimeString_[TIMEVAL_USEC_L];

  mutable std::mutex pipeStreamLock_;
  std::shared_ptr<PipeStream> pipeStream_;

  bool dataDumping_;
  std::deque<DataDumpJob> dataDumpJobQue_;
  std::thread eventThread_;
  std::thread dataDumpThread_;
  std::mutex enqueueOpLock_;
  std::mutex dequeueOpLock_;
  std::mutex dequeueLock_;
  std::condition_variable dequeueCv_;
  std::mutex dataDumpLock_;
  std::condition_variable dataDumpCv_;
  std::mutex eventLock_;
  std::condition_variable eventCv_;
  PipeJobQue requestJobQue_;
  PipeJobQue dumpJobQue_;
  uint64_t lastFrameBoottime_;
  uint64_t lastFrameMonotime_;

  void eventLoop();

  void enqueDataDump(std::string& dumpFile, int64_t jobId, uint32_t& sequence);
  void startDataDump();
  void stopDataDump();
  void dataDumpHandler();
  int32_t dumpStream(std::string& from, std::string& to);

  void tryRecycle(int32_t requestFd);
};

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // HW_CAMSYS_PIPE_MGR_ISP7_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_RAWPIPE_H_
