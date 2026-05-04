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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#define LOG_TAG "MtkCam/P1DrvInfoHelper"
//
#include "hw/camsys/cam_coordinator/P1DrvInfoHelper.h"
//
#include <memory>
#include <vector>
#include <unordered_map>

#include "mtkcam-core/hw/camsys/dma_map/dma_map.h"
#include "mtkcam-core/hw/camsys/pipe_mgr/isp7/ImageFormatExt.h"
#include "mtkcam-core/hw/camsys/pipe_mgr/isp7/IPipeMgr.h"
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

#include "hw/camsys/cam_coordinator/CamCoordinatorImp.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P1_SYNCHELPER);

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) \
  CAM_ULOGMV("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) \
  CAM_ULOGMD("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) \
  CAM_ULOGMI("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
//
#define MY_LOGV(fmt, arg...)  \
      CAM_ULOGMV("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...)  \
      CAM_ULOGMD("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...)  \
      CAM_ULOGMI("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...)  \
      CAM_ULOGMW("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...)  \
      CAM_ULOGME("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGV(__VA_ARGS__); } }while(0)
#define MY_LOGD_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGD(__VA_ARGS__); } }while(0)
#define MY_LOGI_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGI(__VA_ARGS__); } }while(0)
#define MY_LOGW_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGW(__VA_ARGS__); } }while(0)
#define MY_LOGE_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGE(__VA_ARGS__); } }while(0)
namespace NSCam {
namespace camsys {
namespace camcoordinator {

static
std::shared_ptr<pipemgr::isp7::IPipeCapability>
getPipeCapability() {
  auto pPipeMgr = pipemgr::isp7::IPipeMgr::getInstance();
  if (pPipeMgr == nullptr) {
    CAM_ULOGM_ASSERT(false, "pPipeMgr is nullptr");
  }
  auto pPipeCapability = pPipeMgr->getCapabilityConsultant();
  if (pPipeCapability == nullptr) {
    CAM_ULOGM_ASSERT(false, "pPipeCapability is nullptr");
  }
  return pPipeCapability;
}

P1DrvInfoHelper::P1DrvInfoHelper() {}
/******************************************************************************
 *
 ******************************************************************************/
P1DrvInfoHelper::~P1DrvInfoHelper() {}
/******************************************************************************
 *
 ******************************************************************************/
auto
P1DrvInfoHelper::
convertRawFormatToPipeFormat(
  ImageDescRawType const& rawFormat
) -> pipemgr::isp7::RawFormat {
  static std::unordered_map<ImageDescRawType,
                            pipemgr::isp7::RawFormat> const
                            gRawFormat = {
    {ImageDescRawType::eIMAGE_DESC_RAW_TYPE_INVALID, pipemgr::isp7::PURE_RAW},
    {ImageDescRawType::eIMAGE_DESC_RAW_TYPE_PURE, pipemgr::isp7::PURE_RAW},
    {ImageDescRawType::eIMAGE_DESC_RAW_TYPE_PROCESSED,
      pipemgr::isp7::PROCESSED_RAW},
  };
  pipemgr::isp7::RawFormat result = pipemgr::isp7::PURE_RAW;
  auto iter = gRawFormat.find(rawFormat);
  if (iter != gRawFormat.end()) {
    result = iter->second;
  } else {
    MY_LOGE("RawFormat (%d) cannot exist is map.", rawFormat);
  }
  return result;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
P1DrvInfoHelper::
convertBinToPipeBin(
  camcoordinator::Bin const binFlag
) -> pipemgr::isp7::BinSwitch {
  static std::unordered_map<camcoordinator::Bin,
                            pipemgr::isp7::BinSwitch> const
                            gBinFlag = {
    {camcoordinator::BIN_AUTO, pipemgr::isp7::BinSwitch::BIN_AUTO},
    {camcoordinator::BIN_OFF, pipemgr::isp7::BinSwitch::BIN_OFF},
    {camcoordinator::BIN_ON, pipemgr::isp7::BinSwitch::BIN_ON},
    {camcoordinator::CBN_2X2_ON, pipemgr::isp7::BinSwitch::CBN_2X2_ON},
    {camcoordinator::CBN_3X3_ON, pipemgr::isp7::BinSwitch::CBN_3X3_ON},
    {camcoordinator::CBN_4X4_ON, pipemgr::isp7::BinSwitch::CBN_4X4_ON},
    {camcoordinator::QBND_ON, pipemgr::isp7::BinSwitch::QBND_ON},
  };
  pipemgr::isp7::BinSwitch result = pipemgr::isp7::BinSwitch::BIN_AUTO;
  auto iter = gBinFlag.find(binFlag);
  if (iter != gBinFlag.end()) {
    result = iter->second;
  } else {
    MY_LOGE("bin (%d) cannot exist is map.", binFlag);
  }
  return result;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
P1DrvInfoHelper::
revertBinToCoordinatorBin(
  pipemgr::isp7::BinSwitch const binSwitch
) -> camcoordinator::Bin {
  static std::unordered_map<pipemgr::isp7::BinSwitch, camcoordinator::Bin>
        const gBinFlag = {
    {pipemgr::isp7::BinSwitch::BIN_AUTO    , camcoordinator::BIN_OFF        },
    {pipemgr::isp7::BinSwitch::BIN_OFF     , camcoordinator::BIN_OFF        },
    {pipemgr::isp7::BinSwitch::BIN_ON      , camcoordinator::BIN_ON         },
    {pipemgr::isp7::BinSwitch::CBN_2X2_ON  , camcoordinator::CBN_2X2_ON     },
    {pipemgr::isp7::BinSwitch::CBN_3X3_ON  , camcoordinator::CBN_3X3_ON     },
    {pipemgr::isp7::BinSwitch::CBN_4X4_ON  , camcoordinator::CBN_4X4_ON     },
    {pipemgr::isp7::BinSwitch::QBND_ON     , camcoordinator::QBND_ON        },
  };
  camcoordinator::Bin result = camcoordinator::Bin::BIN_AUTO;

  auto iter = gBinFlag.find(binSwitch);
  if (iter != gBinFlag.end()) {
    result = iter->second;
  } else {
    MY_LOGE("bin (%d) cannot exist is map.", binSwitch);
  }
  return result;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
P1DrvInfoHelper::
isRawBayerImageFormat(
  uint32_t const& format
) -> bool {
  auto pPipeCapability = getPipeCapability();
  if (pPipeCapability == nullptr) {
    // ignore check.
    return true;
  }
  return pPipeCapability->isBayerFormat(format);
}
/******************************************************************************
 *
 ******************************************************************************/
auto P1DrvInfoHelper::queryTotalRawNum() -> uint32_t {
  auto pPipeCapability = getPipeCapability();
  if (pPipeCapability == nullptr) {
    return 0;
  }

  return pPipeCapability->queryMaxRawNum();
}
/******************************************************************************
 *
 ******************************************************************************/
auto P1DrvInfoHelper::queryMetaFormat(pipemgr::isp7::NodeId drvNodeId,
                                      uint32_t& dataformat,
                                      uint32_t& buffersize) -> bool {
  auto pPipeCapability = getPipeCapability();
  if (pPipeCapability == nullptr) {
    return false;
  }
  auto metaFormat = pPipeCapability->queryMetaFormat(drvNodeId);
  if (metaFormat == nullptr) {
    MY_LOGD("query fail, node id(%d)", (int)drvNodeId);
    return false;
  }
  // for query API, data format will alwasy return blob.
  dataformat = NSCam::eImgFmt_BLOB;
  buffersize = metaFormat->buffersize;
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto P1DrvInfoHelper::queryMetaFormat(const uint32_t sensorId,
                                      const uint32_t scenario,
                                      const uint32_t pipelineSchema,
                                      uint32_t& dataformat,
                                      uint32_t& buffersize) -> bool {
  auto pPipeCapability = getPipeCapability();
  if (pPipeCapability == nullptr) {
    return false;
  }

  auto halSensorList = IHalSensorList::get();
  if (!halSensorList) {
    MY_LOGE("cannot get IHalSensorList !");
    return false;
  }

  auto sensorDevIdx = halSensorList->querySensorDevIdx(sensorId);
  auto drvSensorId = IMGSENSOR_SENSOR_IDX_MAP(sensorDevIdx);

  // for query API, data format will alwasy return blob.
  dataformat = NSCam::eImgFmt_BLOB;
  buffersize = pPipeCapability->querySensorExtMetaSize(
    drvSensorId, scenario, pipelineSchema);

  MY_LOGD("use sensorId(mw:%d, drv:%d) scenario(%d) pipelineSchema(%d) to query"
          " ExtMeta size(%d)",
          sensorId, drvSensorId, scenario, pipelineSchema, buffersize);
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto P1DrvInfoHelper::queryBufferDepth(uint32_t& depth) -> bool {
  auto pPipeCapability = getPipeCapability();
  if (pPipeCapability == nullptr) {
    return false;
  }
  depth = pPipeCapability->queryBufferDepth();
  return true;
}
/******************************************************************************
 *
 ********************************************************************************/
auto P1DrvInfoHelper::convertSensorRawFormatToDriver(MUINT16 const imageFormat,
                                    uint32_t& convertedFormat) -> bool {
  // PDAF format enum mapping
  static const std::unordered_map<MUINT16, uint32_t> formatEnumMap{
      {SENSOR_OUTPUT_FORMAT_RAW8_B, pipemgr::isp7::eImgFmt_BAYER8_BGGR},
      {SENSOR_OUTPUT_FORMAT_RAW8_Gb, pipemgr::isp7::eImgFmt_BAYER8_GBRG},
      {SENSOR_OUTPUT_FORMAT_RAW8_Gr, pipemgr::isp7::eImgFmt_BAYER8_GRBG},
      {SENSOR_OUTPUT_FORMAT_RAW8_R, pipemgr::isp7::eImgFmt_BAYER8_RGGB},
      {SENSOR_OUTPUT_FORMAT_RAW_B, pipemgr::isp7::eImgFmt_BAYER10_BGGR},
      {SENSOR_OUTPUT_FORMAT_RAW_Gb, pipemgr::isp7::eImgFmt_BAYER10_GBRG},
      {SENSOR_OUTPUT_FORMAT_RAW_Gr, pipemgr::isp7::eImgFmt_BAYER10_GRBG},
      {SENSOR_OUTPUT_FORMAT_RAW_R, pipemgr::isp7::eImgFmt_BAYER10_RGGB},
      {SENSOR_OUTPUT_FORMAT_RAW12_B, pipemgr::isp7::eImgFmt_BAYER12_BGGR},
      {SENSOR_OUTPUT_FORMAT_RAW12_Gb, pipemgr::isp7::eImgFmt_BAYER12_GBRG},
      {SENSOR_OUTPUT_FORMAT_RAW12_Gr, pipemgr::isp7::eImgFmt_BAYER12_GRBG},
      {SENSOR_OUTPUT_FORMAT_RAW12_R, pipemgr::isp7::eImgFmt_BAYER12_RGGB},
      {SENSOR_OUTPUT_FORMAT_RAW14_B, pipemgr::isp7::eImgFmt_BAYER14_BGGR},
      {SENSOR_OUTPUT_FORMAT_RAW14_Gb, pipemgr::isp7::eImgFmt_BAYER14_GBRG},
      {SENSOR_OUTPUT_FORMAT_RAW14_Gr, pipemgr::isp7::eImgFmt_BAYER14_GRBG},
      {SENSOR_OUTPUT_FORMAT_RAW14_R, pipemgr::isp7::eImgFmt_BAYER14_RGGB}};
  auto iter = formatEnumMap.find(imageFormat);
  if (iter == formatEnumMap.end()) {
    MY_LOGE(
        "Cant find corresponding format for input imageFormat(%d)",
        imageFormat);
    return false;
  } else {
    convertedFormat = iter->second;
  }
  return true;
}
/******************************************************************************
 *
 ********************************************************************************/
auto P1DrvInfoHelper::convertRawFormatToUnpackFormat(MUINT16 const imageFormat,
                                    uint32_t& convertedFormat) -> bool {
  // PDAF unpack format enum mapping
  static const std::unordered_map<MUINT16, uint32_t> formatEnumMap{
      {pipemgr::isp7::eImgFmt_BAYER10_BGGR,
       pipemgr::isp7::eImgFmt_BAYER10_BGGR_UNPAK},
      {pipemgr::isp7::eImgFmt_BAYER12_BGGR,
       pipemgr::isp7::eImgFmt_BAYER12_BGGR_UNPAK},
      {pipemgr::isp7::eImgFmt_BAYER14_BGGR,
       pipemgr::isp7::eImgFmt_BAYER14_BGGR_UNPAK}};
  auto iter = formatEnumMap.find(imageFormat);
  if (iter == formatEnumMap.end()) {
    MY_LOGE(
        "Cant find corresponding format for input imageFormat(%d)",
        imageFormat);
    return false;
  } else {
    convertedFormat = iter->second;
  }
  return true;
}

}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
