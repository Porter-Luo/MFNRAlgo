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

#ifndef HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_TYPES_H_
#define HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_TYPES_H_

#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/PipeConfig.h>
#include <mtkcam-core/utils/Compiler.h>

#include <mc/MediaEntity.h>
#include <mc/v4l2_device/v4l2_device.h>

#include <array>
#include <bitset>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

static constexpr int MAX_BUFFD_NUM = 3;
static constexpr int DEFAULT_BUF_NUM = 16;
static constexpr int MAX_BUF_NUM = 64;

using SharedMediaEntity = std::shared_ptr<MediaEntity>;
using BufFdArray = std::array<int32_t, MAX_BUFFD_NUM>;

struct V4L2BufferPool {
  // filled at IPipeMgr::configure()
  mutable std::mutex streamInfoLock;
  std::shared_ptr<StreamInfo> streamInfo;
  // filled at PipeMgr::streamOn()
  mutable std::mutex videoNodeLock;
  std::shared_ptr<V4L2VideoNode> videoNode;
  // filled at PipeMgr::setupBuffer()
  mutable std::mutex bufPoolLock;
  // a V4L2Buffer pool that provides V4L2Buffer and
  // maintains the buffer's state thereof
  std::vector<V4L2Buffer> bufPool;

  // updated at ISensorPipe::enque(),
  // no need lock since only one enque thread is allowed.
  std::size_t enqueSlot { 0 };

  // filled at V4L2BufferPool::getV4L2Buffer()
  // key: DMA buffer open file descriptor, value: V4L2 buffer slot index
  // no need lock since only one enque thread is allowed.
  std::unordered_map<std::bitset<MAX_BUFFD_NUM * 32>, std::size_t> bufSlotMap;

  // updated at ISensorPipe::enque()/ISensorPipe::deque()
  std::atomic_size_t inFlightRequestSize { 0 };

  // no need lock since only one enque thread is allowed.
  std::bitset<MAX_BUF_NUM> toBeReplacedIndex {};

  void resetCacheMap() {
    if (bufSlotMap.size()) {  // means has enqueued before
      bufSlotMap.clear();
      for (std::size_t i = 0;
           i < toBeReplacedIndex.size() && i < bufPool.size(); ++i)
        toBeReplacedIndex.set(i);
    }
  }

  // get V4L2Buffer belonging to fd
  // no need lock since only one enque thread is allowed.
  const V4L2Buffer& getV4L2Buffer(const BufFdArray& fd) {
    // compute key for bufSlotMap
    std::bitset<MAX_BUFFD_NUM * 32> key = fd[0];
    for (int i = 1; i < fd.size(); ++i) {
      if (LIKELY(fd[i] == -1))
        break;
      key <<= 32;
      key |= fd[i];
    }

    if (UNLIKELY(toBeReplacedIndex.any())) {
      for (std::size_t i = 0; i < toBeReplacedIndex.size(); ++i) {
        if (toBeReplacedIndex[i] &&
            bufPool.at(i).isState(V4L2Buffer::BufferState::FREE)) {
          auto& buffer(bufPool.at(i));
          enqueSlot = i;
          toBeReplacedIndex.reset(i);
          bufSlotMap.insert_or_assign(key, enqueSlot);
          buffer.TransitState(V4L2Buffer::BufferState::ACQUIRED);
          return buffer;
        }
      }
    } else {
      auto search = bufSlotMap.find(key);
      // transit from FREE to ACQUIRED and then return the mapped buffer slot
      if (LIKELY(search != bufSlotMap.end())) {
        auto &buffer(bufPool.at(search->second));

        // NOTE: skip it if the buffer state is not FREE
        if (buffer.isState(V4L2Buffer::BufferState::FREE)) {
          buffer.TransitState(V4L2Buffer::BufferState::ACQUIRED);
          return buffer;
        }
      }
    }

    // NOTE: need to find a buffer index with FREE state;
    // V4L2 framework blocks it at VIDIOC_QBUF otherwise.
    while (!bufPool.at(enqueSlot).isState(V4L2Buffer::BufferState::FREE))
      enqueSlot = (enqueSlot + 1) % bufPool.size();

    // clear mapping table when too many fd_key->index relation exists
    if (UNLIKELY(bufSlotMap.size() > 64))
      bufSlotMap.clear();

    // add (fd_key, slot) mapping
    bufSlotMap.insert_or_assign(key, enqueSlot);
    auto& buffer(bufPool.at(enqueSlot));
    buffer.TransitState(V4L2Buffer::BufferState::ACQUIRED);
    return buffer;
  }

  // transit the buffer state of a V4L2Buffer instance in the buffer pool
  // NOTE: used for VIDIOC_DQBUF
  void transitState(const V4L2Buffer& buffer, V4L2Buffer::BufferState to) {
    bufPool.at(buffer.Index()).TransitState(to);
  }

  // transit the buffer state of a V4L2Buffer instance in the buffer pool
  void transitState(std::size_t index, V4L2Buffer::BufferState to) {
    bufPool.at(index).TransitState(to);
  }

  bool hasInflightRequest() const {
    return inFlightRequestSize.load(std::memory_order_relaxed) > 0;
  }

  void clear() {
    {
      std::lock_guard<std::mutex> _l(bufPoolLock);
      bufPool.clear();
    }
    enqueSlot = 0;
    bufSlotMap.clear();
    toBeReplacedIndex.reset();
    inFlightRequestSize = 0;
  }

  std::string msg() const {
    std::stringstream debugMsg;

    debugMsg << "bufferPool(index, bufIndex, state)={ ";
    for (std::size_t i = 0; i < bufPool.size(); ++i) {
      debugMsg << i << ":" << bufPool.at(i).Index() << ":"
      << toLiteral(bufPool.at(i).State()) << " ";
    }
    debugMsg << "} ";

    debugMsg << "enqueSlot(" << enqueSlot << ") ";

    return debugMsg.str();
  }
};  // struct V4L2BufferPool

/**
 * AE algo-aligned multi-exposure order definition
 *
 * Order starts from longer to shorter exposure.
 */
enum class EMultiExposure : int {
  L_EXPOSURE,
  M_EXPOSURE,  // Normal or Medium
  S_EXPOSURE,
  SS_EXPOSURE,
  SSS_EXPOSURE,
  MAX_EXPOSURE_NUM,
};

/**
 * divide stop flow into two phases due to links could
 * be merely disabled after all video nodes stopped
 */
typedef enum {
  SP_STREAM_OFF = 0,
  SP_UNBIND,
  SP_STATE_TRANSITION,
} StopPhase;

/**
 * Sensor control setting
 *
 * @id: control item name
 * @value: expected control value
 */
struct SensorControl {
  uint32_t id = 0;
  int64_t value = 0;
  int32_t request_fd = -1;
};

/**
 * Simultaneous Amount of multiple stream
 * @note Will enlarge it if more streams are supported in the future.
 */
// TODO(MTK): check if can deprecate this definition and replace it with
// the amount of PipeStream of RAW engine type
static const int RAW_STREAM_NUM = 2;

/**
 * Default image stream maximun width
 */
static const int DEFAULT_MAX_MAIN_STREAM_WIDTH = 5376;
static const int DEFAULT_MAX_YUVO_WIDTH = 2560;
static const int DEFAULT_MAX_CRZO1_WIDTH = 2560;

using JobInfoArray =
    std::array<std::array<std::pair<int64_t, int32_t>, CHANNEL_ID_MAX>,
               NODE_ID_MAX>;

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_TYPES_H_
