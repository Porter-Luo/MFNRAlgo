#pragma once

#include <cstddef>
#include <memory>
#include <vector>

#include <mtkcam-interfaces/thirdparty/plugin/PipelinePlugin.h>
#include <mtkcam-interfaces/thirdparty/plugin/PipelinePluginType.h>

namespace NSCam {
namespace plugin {
class MFNRShotInfo;
class MFNRMonitor;
}  // namespace plugin
}  // namespace NSCam

class MFNRCoupledSelector final {
 public:
  using RequestPtr = NSCam::NSPipelinePlugin::MultiFramePlugin::Request::Ptr;

  std::vector<size_t> selectFrameOrder(const std::vector<RequestPtr>& requests,
                                       int requestCount,
                                       int fallbackSensorMode = -1) const;

  bool queueRequestToMfnrCore(const RequestPtr& request,
                              const std::shared_ptr<NSCam::plugin::MFNRShotInfo>& pShotInfo,
                              int queueIndex,
                              int yuvAlignW,
                              int yuvAlignH,
                              int qYuvAlignW,
                              int qYuvAlignH) const;

  bool selectAndQueueToMfnrCore(
      const std::vector<RequestPtr>& requests,
      const std::shared_ptr<NSCam::plugin::MFNRShotInfo>& pShotInfo,
      int requestCount,
      int yuvAlignW,
      int yuvAlignH,
      int qYuvAlignW,
      int qYuvAlignH,
      int* queuedCount) const;

  bool prepareCoupledExecution(
      const std::vector<RequestPtr>& requests,
      const std::shared_ptr<NSCam::plugin::MFNRShotInfo>& pShotInfo,
      const std::shared_ptr<NSCam::plugin::MFNRMonitor>& pMonitor,
      int requestCount,
      int yuvAlignW,
      int yuvAlignH,
      int qYuvAlignW,
      int qYuvAlignH) const;
};
