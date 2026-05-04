#ifndef MTKCAM_THIRDPARTY_MTK_MFNR_YUV_POST_PIPELINE_H_
#define MTKCAM_THIRDPARTY_MTK_MFNR_YUV_POST_PIPELINE_H_

#include <vector>

#include <mtkcam-interfaces/thirdparty/plugin/PipelinePlugin.h>
#include <mtkcam-interfaces/thirdparty/plugin/PipelinePluginType.h>

namespace NSCam {
namespace plugin {
namespace mfnr {

void runYuvPostAlgoOnRequests(
    const std::vector<NSCam::NSPipelinePlugin::MultiFramePlugin::Request::Ptr>&
        requests);

}  // namespace mfnr
}  // namespace plugin
}  // namespace NSCam

#endif  // MTKCAM_THIRDPARTY_MTK_MFNR_YUV_POST_PIPELINE_H_
