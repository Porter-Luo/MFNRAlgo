/*
 * Copyright (C) 2020 MediaTek Inc.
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

#ifndef INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_FRAMEJOB_H_
#define INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_FRAMEJOB_H_

#include <mtkcam-interfaces/def/ImageFormat.h>
#include <mtkcam-interfaces/def/UITypes.h>
#include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>
#include <mtkcam-interfaces/hw/camsys/pipe_mgr/ChannelId.h>
#include <mtkcam-interfaces/hw/camsys/pipe_mgr/PipeMgrDefs.h>

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

enum BufferState {
  // The buffer is not enqueued
  FRAME_UNDONE,
  // The buffer has been dequeued successfully and the data is intact
  FRAME_DONE_NO_ERROR,
  // The buffer has been dequeued successfully,
  // although the data might have been corrupted since an exception occurs
  // that prolongs the frame done process
  FRAME_DONE_ERROR,
};

enum SyncCache {
  // Default sync cache, determined by pipemgr
  SYNC_CACHE_DEFAULT,
  // Do sync cache
  SYNC_CACHE_ENABLE,
  // Do not sync cache
  SYNC_CACHE_DISABLE,
};

struct DataInfo {
  // to identify target video-device
  NodeId id = NodeId::NODE_ID_UNKNOWN;
  // to identify target PipeStream
  ChannelId channelId = CHANNEL_ID_IMG0;
  mcam::IImageBuffer* img_buf = nullptr;
  // TODO(MTK): only for UT, try to remove it if possible
  int32_t fd = -1;
  // updated according to dequeue status
  BufferState frame_done = BufferState::FRAME_UNDONE;

  NSCam::MRect crop_region;
  NSCam::MSize dst_size;
  uint64_t timestamp_boot = 0;
  uint64_t timestamp_mono = 0;
  // sync cache type of target video-device
  SyncCache sync_cache = SyncCache::SYNC_CACHE_DEFAULT;
  int pollRound = 0;
};

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_FRAMEJOB_H_
