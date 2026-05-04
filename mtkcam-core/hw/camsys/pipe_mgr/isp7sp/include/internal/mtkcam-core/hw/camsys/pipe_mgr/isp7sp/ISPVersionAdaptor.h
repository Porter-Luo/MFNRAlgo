/*
 * Copyright (C) 2022 MediaTek Inc.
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

#ifndef HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_ISPVERSIONADAPTOR_H_
#define HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_ISPVERSIONADAPTOR_H_

#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/PipeConfig.h>
#include <video/mtk_camera-v4l2-controls-7sp.h>

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

class ISPVersionAdaptor final {
 public:
    // convert to ISP7S format
    static struct mtk_cam_scen toISP(
        const struct MWFormat::mtk_cam_scen& scen);
    static struct mtk_cam_resource_raw_v2 toISP(const RawResourceV2& raw_v2);
    static struct mtk_cam_hdr_timestamp_info toISP(
        const struct MWFormat::mtk_cam_hdr_timestamp_info info);

    // convert to MW format
    static struct MWFormat::mtk_cam_scen toMW(const struct mtk_cam_scen& scen);
    static RawResourceV2 toMW(const struct mtk_cam_resource_raw_v2& raw_v2);
    static struct MWFormat::mtk_cam_hdr_timestamp_info toMW(
        const struct mtk_cam_hdr_timestamp_info& info);
};  // class ISPVersionAdaptor

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_ISPVERSIONADAPTOR_H_
