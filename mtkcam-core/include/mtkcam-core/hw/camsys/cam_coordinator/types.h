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

#ifndef INCLUDE_MTKCAM_CORE_HW_CAMSYS_CAM_COORDINATOR_TYPES_H_
#define INCLUDE_MTKCAM_CORE_HW_CAMSYS_CAM_COORDINATOR_TYPES_H_

#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "mtkcam-core/hw/camsys/dma_map/private_dma.h"
#include "mtkcam-core/hw/camsys/pipe_mgr/isp7/IPipeMgr.h"
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-interfaces/hw/camsys/pipe_mgr/ChannelId.h"
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/ICamCoordinator.h"
#include "mtkcam-core/hw/camsys/cam_coordinator/StringProvider.h"

namespace NSCam {
namespace camsys {
namespace camcoordinator {

#define M2MID_NONE 999

/******************************************************************************
 *
 ******************************************************************************/
struct SyncResultInputParams {
  int CamId = -1;
  int requestNum = -1;
  int frameNum = -1;
  IMetadata* AppControl = nullptr;
  IMetadata* HalControl = nullptr;
  uint64_t sofTimeStamp = 0;
  uint64_t expTimeStamp = 0;
  bool isFlush  = false;
  bool isBypass = false;
};
/******************************************************************************
 *
 ******************************************************************************/
enum ActiveState {
  ACTIVE_STATE_NONE = -1,
  ACTIVE_STATE_ON,
  ACTIVE_STATE_OFF,
  ACTIVE_STATE_RESUME,
  ACTIVE_STATE_SUSPEND
};
/******************************************************************************
 *
 ******************************************************************************/
enum StreamingOnState {
  STREAMING_ON_STATE_NONE = -1,
  STREAMING_ON_STATE_STREAMING,
  STREAMING_ON_STATE_STANDBY
};
/******************************************************************************
 *
 ******************************************************************************/
struct SyncResultOutputParams {
  IMetadata* HalDynamic = nullptr;
  IMetadata* AppDynamic = nullptr;
  bool bMasterCam = true;
};
/******************************************************************************
 *
 ******************************************************************************/
struct NodeInfo {
  MSize size;
  uint32_t stride;
  uint32_t format;
  uint32_t bufferDepth;
  pipemgr::isp7::NodeId drvNodeId;
  uint16_t vcFeature = VC_NONE;
  uint32_t sizeImage = 0;
  ImageDescRawType rawFormat = ImageDescRawType::eIMAGE_DESC_RAW_TYPE_PURE;
  uint32_t sensorFormatOrder = SENSOR_FORMAT_ORDER_NONE;  // only for raw type
  pipemgr::isp7::PDEInfo pdeInfo;
  uint32_t caci_size;
  uint32_t cac_w;
  uint32_t cac_h;
  uint32_t pdi_size;
  //
  uint8_t bufNum = 16;
  ExposureBufferType exposureBufferType = ExposureBuffer_ALL;

  std::string toStr() const {
    std::ostringstream oss;
    // format (drvNodeId,size,stride,format,bufferDepth,vcFeature,sizeImage,
    // rawFormat,sensorFormatOrder,cac size,bufNum,
    // pdeInfo(pdoMax,pdiMax,pdiMax,offset))
    oss << drvNodeId << "(" << StringProvider::toString(drvNodeId) << ")"
        << ",(" << size.w << "x" << size.h
        << ")," << stride
        << "," << format
        << "," << bufferDepth
        << "," << vcFeature
        << "," << sizeImage
        << "," << rawFormat
        << "," << sensorFormatOrder
        << ",cac(" << cac_w << "x" << cac_h
        << ")," << unsigned(bufNum)
        << "," << pdeInfo.pdo_max_size
        << "," << pdeInfo.pdi_max_size
        << "," << pdeInfo.table_offset << ")";
    return oss.str();
  }
};

using NodeInfoMap_T = std::unordered_map<PrivateDma, std::shared_ptr<NodeInfo>>;
using DrvNodeInfoMap_T =
  std::unordered_map<pipemgr::isp7::NodeId, std::shared_ptr<NodeInfo>>;
using ChannelId_T = NSCam::camsys::pipemgr::isp7::ChannelId;
template<typename Value_T>
using ChannelMap = std::unordered_map<ChannelId_T, Value_T>;
using NodeInfoVec_T = std::vector<std::shared_ptr<NodeInfo>>;
using ChannelNodeInfosMap_T = std::unordered_map<
                                ChannelId_T, std::shared_ptr<NodeInfoVec_T>>;
using TryBuildCamsysState_T = SensorMap<ChannelMap<TryBuildState>>;

/******************************************************************************
 *
 ******************************************************************************/
#define RAW_A 0x0001
#define RAW_B 0x0002
#define RAW_C 0x0004

struct InternalCamsysConfigParams {
  uint8_t raws = 0;
  uint8_t raws_must = 0;
  Bin bin = BIN_AUTO;
  HardwareMode hw_mode = HARDWARE_MODE_DEFAULT;
  uint32_t slb_size = 0;

  std::string toStr() const {
    std::ostringstream oss;
    oss << "raws(";
    if (raws & RAW_A) oss << "A";
    if (raws & RAW_B) oss << "B";
    if (raws & RAW_C) oss << "C";
    oss << ")"
        << " rawsMust(";
    if (raws_must & RAW_A) oss << "A";
    if (raws_must & RAW_B) oss << "B";
    if (raws_must & RAW_C) oss << "C";
    oss << ")"
        << " BIN(" << StringProvider::toString(bin) << ")"
        << " HwMode(" << StringProvider::toString(hw_mode) << ")"
        << " SlbSize(" << slb_size << ")";
    return oss.str();
  }
};

struct V2Wrap {
  std::shared_ptr<CamsysConfigParams> pFeatureParams = nullptr;
  // get from ResourceDecision
  std::shared_ptr<InternalCamsysConfigParams> pInternalParams = nullptr;

  std::string toStr() const {
    std::ostringstream oss;

    oss << "InternalParams:";
    if (pInternalParams) {
      oss << pInternalParams->toStr();
    } else {
      oss << "(NULL)";
    }

    oss << " FeatureParams:";
    if (pFeatureParams) {
      oss << paramToStr(*pFeatureParams);
    } else {
      oss << "(NULL)";
    }

    return oss.str();
  }
};

/******************************************************************************
 *
 ******************************************************************************/
struct DynamicMetaWrap {
  uint32_t cfg_dataformat = 0;
  uint32_t sensor_width = 0;
  uint32_t sensor_height = 0;
  Bin bin = BIN_OFF;
  uint8_t cac_support = 0;
  uint32_t aao_blk_num = 0;
  uint32_t afo_blk_num = 0;
  bool bRGBW = false;
  bool bIsPDE = false;
};

/******************************************************************************
 * output suitable value, if configure fail.
 ******************************************************************************/
struct OutResult_Stream {
  MSize size;
  // pixel
  uint32_t stride;
  uint32_t sizeImage;
};
/******************************************************************************
 * output suitable value, if configure fail.
 ******************************************************************************/
struct OutResult_DynamicMetaSize {
  uint32_t min_meta_cfg_size = 0;
  uint32_t min_meta0_size = 0;
  uint32_t min_meta1_size = 0;
  uint32_t caci_size = 0;
  uint32_t cac_w = 0;
  uint32_t cac_h = 0;
};
/******************************************************************************
 * output suitable value, if configure fail.
 * If pointer is nullptr, it means no error to this parameters.
 ******************************************************************************/
struct OutResult_P1Configure {
  std::shared_ptr<SensorInfo> sensorSetting;
  std::unordered_map<pipemgr::isp7::NodeId, std::shared_ptr<OutResult_Stream>>
                          vStreamInfoList;
  camcoordinator::PixelMode pixelMode;
  pipemgr::isp7::PDEInfo pdeInfo;
  uint32_t img_wbuf_size = 0;
  uint32_t poolSize = 0;
  uint32_t suggest_raws = 0;
  OutResult_DynamicMetaSize metaSizeResult;
  std::stringstream errMsg;
  uint32_t freq = 0;
  uint32_t slb_size = 0;
  uint8_t camsv_pixel_mode = 0;
};
/******************************************************************************
 * Store CamSys try build result
 ******************************************************************************/
struct TryBuildResult {
  SensorMap<
    ChannelMap<std::shared_ptr<OutResult_P1Configure>>
  > resultMap;
};

}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
/******************************************************************************
 *
 ******************************************************************************/

#endif  // INCLUDE_MTKCAM_CORE_HW_CAMSYS_CAM_COORDINATOR_TYPES_H_
