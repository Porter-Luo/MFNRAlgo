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

#define LOG_TAG "MtkCam/CamsysDeployBuilder"
//
#include "hw/camsys/cam_coordinator/CamsysDeploymentBuilder.h"

#include <unordered_map>
#include <memory>
#include <utility>
//
#include "mtkcam-core/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-core/hw/camsys/dma_map/dma_map.h"
//
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"

#include "hw/camsys/cam_coordinator/PipelineDeploymentBuilder.h"
#include "hw/camsys/cam_coordinator/CamCoordinatorImp.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P1_SYNCHELPER);

/******************************************************************************
 *
 ******************************************************************************/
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

//
#define MY_LONGSTR_LOGD(str)                                                   \
  do {                                                                         \
    if (isLOGDEnable) {                                                        \
      uint32_t start = 0;                                                      \
      uint32_t len = str.length();                                             \
      uint32_t maxCharNum = 1023;                                              \
                                                                               \
      while (start < len) {                                                    \
        MY_LOGD("%s", str.substr(start, maxCharNum).c_str());                  \
        start += maxCharNum;                                                   \
      }                                                                        \
    }                                                                          \
  } while (0)

namespace NSCam {
namespace camsys {
namespace camcoordinator {
/******************************************************************************
 *
 ******************************************************************************/
CamsysDeploymentBuilder::
CamsysDeploymentBuilder(const int32_t logLevel,
                        const CamsysDeploymentType deploymentType) {
  mLogLevel = logLevel;
  mDeploymentType = deploymentType;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamsysDeploymentBuilder::
build(
  SensorMap<ChannelMap<PipelineDeploymentBuilder::BuildParam>>
    const& buildParams,
  const std::shared_ptr<const pipemgr::isp7::ICamsysDeployment>
    pCurrentCamsysdeploy,
  std::shared_ptr<pipemgr::isp7::ICamsysDeployment> &pCamsysDeployment
) -> int32_t {
  dump(buildParams);

  int errorCode = 0;
  if (pCamsysDeployment == nullptr) {
    MY_LOGE("pCamsysDeployment is nullptr");
    return -1;
  }
  auto pPipeMgr = pipemgr::isp7::IPipeMgr::getInstance();
  if (pPipeMgr == nullptr) {
    CAM_ULOGM_ASSERT(false, "get pPipeMgr fail");
  }
  const auto& pDeployBuilder = pPipeMgr->getDeploymentBuilder();
  if (pDeployBuilder == nullptr) {
    CAM_ULOGM_ASSERT(false, "get pDeployBuilder fail.");
  }

  // create empty CamsysDeployment
  auto&& pConfigCamsysDeployment = pDeployBuilder->createCamsysDeployment();
  if (pConfigCamsysDeployment == nullptr) {
    MY_LOGE("pConfigCamsysDeployment(%p) is nullptr",
             pConfigCamsysDeployment.get());
    return -1;
  }

  for (const auto& [sensorId, channelMap] : buildParams) {
    std::ostringstream buildMsg;
    for (const auto& [channelId, buildParam] : channelMap) {
      std::shared_ptr<pipemgr::isp7::IPipelineDeployment> pPipeline;
      std::shared_ptr<pipemgr::isp7::IPipelineDeployment> pPreviousPipeline;
      int32_t __sensorId = sensorId;
      uint32_t m2mId = M2MID_NONE;
      uint32_t drvSensorId = 999;  // 999: NO_SENSOR


      if (sensorId != pipemgr::isp7::NO_SENSOR) {
        auto halSensorList = IHalSensorList::get();
        auto sensorDevIdx = halSensorList->querySensorDevIdx(sensorId);
        drvSensorId = IMGSENSOR_SENSOR_IDX_MAP(sensorDevIdx);

        pPipeline = pConfigCamsysDeployment->getPipeline(drvSensorId,
                                                         channelId);
        if (pCurrentCamsysdeploy) {
          pPreviousPipeline = pCurrentCamsysdeploy->tryGetPipeline(drvSensorId,
                                                                   channelId);
        }
      } else {
        // p1b(m2m) case, need to specify source sensor id
        if (buildParam.sourceSensorInfo) {
          __sensorId = buildParam.sourceSensorInfo->sensorId;
          MY_LOGD("use source sensorId(%d) to build PipelineDeploymentBuilder",
                  __sensorId);
        }
        m2mId = 0;  // only support single m2m raw so far
        pPipeline = pConfigCamsysDeployment->getM2mPipeline(m2mId);
        if (pCurrentCamsysdeploy) {
          pPreviousPipeline = pCurrentCamsysdeploy->tryGetM2mPipeline(m2mId);
        }
      }
      APPEND_LOGD(buildMsg, "[S:", sensorId, " DRV_S:", drvSensorId);
      APPEND_LOGD(buildMsg, " M2MID:", m2mId, " C:",  channelId, "]");


      PipelineDeploymentBuilder builder(mLogLevel,
          __sensorId, channelId, m2mId, drvSensorId, pPreviousPipeline);
      builder.build(buildParam, pPipeline);
      APPEND_LOGD(buildMsg, ":", builder.getBuildMsg());
    }
    MY_LOGD("%s", buildMsg.str().c_str());
  }

  pCamsysDeployment = pConfigCamsysDeployment;
  pConfigCamsysDeployment->dump();

  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamsysDeploymentBuilder::
dump(
  SensorMap<ChannelMap<PipelineDeploymentBuilder::BuildParam>>
    const& buildParams
) -> void {
  for (const auto& [sensorId, channelMap] : buildParams) {
    for (const auto& [channelId, buildParam] : channelMap) {
      std::stringstream ss;
      APPEND_LOGD(ss, "[", StringProvider::toString(mDeploymentType).c_str(),
          "] sensorId(", sensorId, ") channelId(", channelId, "): ",
          buildParam.toStr().c_str());
      MY_LONGSTR_LOGD(ss.str());
    }
  }
}

}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
