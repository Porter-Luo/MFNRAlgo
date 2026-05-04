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

#ifndef HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_STRINGPROVIDER_H_
#define HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_STRINGPROVIDER_H_

#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/PipeConfig.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/PipeMgrDefs.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/PipeStream.h>
#include <video/mtk_camera-v4l2-controls-7sp.h>

#include <string>

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

class StringProvider final {
 public:
  static std::string toString(EngineType type);
  static std::string toString(NodeId nodeId);
  static std::string toString(CtrlId ctrlId);
  static std::string toString(PipeStream::EntityId entityId);
  static std::string toString(int32_t changes);
  static std::string toString(const StreamInfo& streamInfo);
  static std::string toString(SensorMode mode);
  static std::string toString(MstreamOrientation orientation);
  static std::string toString(HardwareMode mode);
  static std::string toString(const mtk_sensor_driver_control& setting);
  static std::string toString(BufferState state);
  static std::string toString(const mtk_cam_scen& scene);
  static std::string toString(const DynamicMetaParams& params);
  static std::string toString(const mtk_cam_scen_id& id);
  static std::string toString(const mtk_cam_mstream_type& type);
  static std::string toString(FrameSyncSwitch fs);
  static std::string toString(const mtk_cam_hdr_timestamp_info& ts);
  static std::string toString(const mtk_cam_exp_order& order);
  static std::string toString(const mtk_cam_frame_order& order);
  static std::string toString(const SyncCache type);
  static std::string toString(StopOption option);
  static std::string toString(const JobState state);
  static std::string toString(const APUPath path);
  static std::string toString(const mtk_cam_data_pattern& type);
  static std::string toString(const mtk_cam_stagger_type& type);
  static std::string toString(ExtendAction action);
};  // class StringProvider

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_STRINGPROVIDER_H_
