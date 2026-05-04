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

#define LOG_TAG "MtkCam/StringProvider"

#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/hw/camsys/P1_dma.h"
#include "mtkcam-interfaces/hw/camsys/pipe_mgr/PipeMgrDefs.h"
#include "mtkcam-core/hw/camsys/cam_coordinator/StringProvider.h"

#include "string"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P1_SYNCHELPER);

namespace NSCam {
namespace camsys {
namespace camcoordinator {
  std::string StringProvider::toString(
      const uint16_t nodeId) {
    switch (nodeId) {
      case p1dma::FULL_RAW :
        return "FULL_RAW";
      case p1dma::CAMSV_QBIN :
        return "CAMSV_QBIN";
      case p1dma::DRZB2N_R1 :
        return "DRZB2N_R1";
      case p1dma::FD :
        return "FD";
      case p1dma::ME :
        return "ME";
      case p1dma::DEPTH :
        return "DEPTH";
      case p1dma::FE :
        return "FE";
      case p1dma::AI_TRACKING :
        return "AI_TRACKING";
      case p1dma::CAMSV :
        return "CAMSV";
      case p1dma::FULL_YUV :
        return "FULL_YUV";
      case p1dma::RGBW_BAYER :
        return "RGBW_BAYER";
      case p1dma::RGBW_W :
        return "RGBW_W";
      case p1dma::YUV :
        return "YUV";
      case p1dma::YUV_R1 :
        return "YUV_R1";
      case p1dma::YUV_R2 :
        return "YUV_R2";
      case p1dma::YUV_R3 :
        return "YUV_R3";
      case p1dma::YUV_R4 :
        return "YUV_R4";
      case p1dma::YUV_R5 :
        return "YUV_R5";
      case p1dma::RAWI :
        return "RAWI";
      case p1dma::SV_IMGO_1 :
        return "SV_IMGO_1";
      case p1dma::CAMSV_MAIN :
        return "CAMSV_MAIN";
      case p1dma::CAMSV_EXT_MAIN0 :
        return "CAMSV_EXT_MAIN0";
      case p1dma::CAMSV_EXT_MAIN1 :
        return "CAMSV_EXT_MAIN1";
      case p1dma::STT :
        return "STT";
      default:
        return "UNKNOWN";
    }
  }

  std::string StringProvider::toString(
      const NSCam::camsys::pipemgr::isp7::NodeId nodeId) {
    switch (nodeId) {
      case NSCam::camsys::pipemgr::isp7::NODE_ID_UNKNOWN:
        return "UNKNOWN";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_META_STATS_CFG:
        return "META_STATS_CFG";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_RAWI_2:
        return "RAWI_2";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_RAWI_3:
        return "RAWI_3";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_MAIN_STREAM:
        return "MAIN_STREAM";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_PURE_RAW:
        return "NODE_ID_PURE_RAW";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_RESIZE_STREAM:
        return "RESIZE_STREAM";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_IPUO:
        return "IPUO";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_YUVO:
        return "YUVO";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_RSSO_1:
        return "RSSO_1";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_RSSO_2:
        return "RSSO_2";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_CRZO_1:
        return "CRZO_1";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_CRZO_2:
        return "CRZO_2";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_YUVO_1:
        return "YUVO_1";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_YUVO_2:
        return "YUVO_2";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_YUVO_3:
        return "YUVO_3";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_YUVO_4:
        return "YUVO_4";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_YUVO_5:
        return "YUVO_5";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_DRZS4NO_1:
        return "DRZS4NO_1";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_DRZS4NO_2:
        return "DRZS4NO_2";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_DRZS4NO_3:
        return "DRZS4NO_3";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_RZH1N2TO_1:
        return "RZH1N2TO_1";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_RZH1N2TO_2:
        return "RZH1N2TO_2";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_RZH1N2TO_3:
        return "RZH1N2TO_3";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_META_STATS_0:
        return "META_STATS_0";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_META_STATS_1:
        return "META_STATS_1";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_META_STATS_2:
        return "META_STATS_2";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_SVIMGO_1:
        return "SVIMGO_1";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_SVIMGO_2:
        return "SVIMGO_2";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_EXTMETA_STATS_0:
        return "EXTMETA_STATS_0";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_EXTMETA_STATS_1:
        return "EXTMETA_STATS_1";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_EXTMETA_STATS_2:
        return "EXTMETA_STATS_2";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_SV_MAIN_STREAM:
        return "SV_MAIN_STREAM";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_MRAW_META_STATS_CFG:
        return "MRAW_META_STATS_CFG";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_MRAW_META_STATS_0:
        return "MRAW_META_STATS_0";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_DRZB2NO_1:
        return "DRZB2NO_1";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_SV_EXT_STREAM:
        return "SV_EXT_STREAM";
      case NSCam::camsys::pipemgr::isp7::NODE_ID_MAX:
        return "MAX";
      default:
        return "UNKNOWN";
    }
  }

  std::string StringProvider::toString(
      const NSCam::camsys::camcoordinator::PrivateDma nodeId) {
    switch (nodeId) {
      case camcoordinator::PrivateDma::CFG:
        return "CFG";
      case camcoordinator::PrivateDma::Meta0:
        return "Meta0";
      case camcoordinator::PrivateDma::Meta1:
        return "Meta1";
      case camcoordinator::PrivateDma::AiAwb:
        return "AiAwb";
      case camcoordinator::PrivateDma::CamSV:
        return "CamSV";
      case camcoordinator::PrivateDma::RAWI:
        return "RAWI";
      case camcoordinator::PrivateDma::MRaw0:
        return "MRaw0";
      case camcoordinator::PrivateDma::MRawCFG:
        return "MRawCFG";
      case camcoordinator::PrivateDma::ExtMeta0:
        return "ExtMeta0";
      case camcoordinator::PrivateDma::IMGO:
        return "IMGO";
      default:
        return "UNKNOWN";
    }
  }

  std::string StringProvider::toString(
      const Bin bin) {
    switch (bin) {
      case BIN_AUTO:
        return "AUTO";
      case BIN_OFF:
        return "OFF";
      case BIN_ON:
        return "ON";
      case CBN_2X2_ON:
        return "CBN_2X2_ON";
      case CBN_3X3_ON:
        return "CBN_3X3_ON";
      case CBN_4X4_ON:
        return "CBN_4X4_ON";
      case QBND_ON:
        return "QBND_ON";
      default:
        return "UNKNOWN";
    }
  }

  std::string StringProvider::toString(
      const HardwareMode hwMode) {
    switch (hwMode) {
      case HARDWARE_MODE_DEFAULT:
        return "default";
      case HARDWARE_MODE_ON_THE_FLY:
        return "OTF";
      case HARDWARE_MODE_DCIF:
        return "DC";
      default:
        return "UNKNOWN";
    }
  }

  std::string StringProvider::toString(
      const TryBuildState state) {
    switch (state) {
      case TRYBUILD_ERROR:
        return "FatalError";
      case TRYBUILD_NONE:
        return "NONE";
      case TRYBUILD_OK:
        return "OK";
      case TRYBUILD_SUGGESTION_SENSORINFO:
        return "SensorInfoError";
      case TRYBUILD_SUGGESTION_RESOURCE:
        return "ResourceError";
      case TRYBUILD_SUGGESTION_STREAM:
        return "StreamError";
      default:
        return "UNKNOWN";
    }
  }

  std::string StringProvider::toString(
      const CamsysDeploymentType type) {
    switch (type) {
      case TRYBUILD:
        return "TryBuild";
      case CONFIGURE_SENSOR:
        return "ConfigSensor";
      case CONFIGURE_CAMSYS:
        return "ConfigCamsys";
      default:
        return "UNKNOWN";
    }
  }
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
