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

#ifndef HW_CAMSYS_CAM_COORDINATOR_PRIVATENODEHELPER_H_
#define HW_CAMSYS_CAM_COORDINATOR_PRIVATENODEHELPER_H_
//
#include <future>
#include <unordered_map>
#include <memory>
#include <utility>
#include <vector>
//
#include "hal/camera_af_assist/af_assist_pdp/inc/af_assist_pdp.h"
//
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-interfaces/hw/camsys/pipe_mgr/ChannelId.h"
#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3AAssist.h"
//
#include "mtkcam-core/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-core/hw/camsys/dma_map/private_dma.h"
#include "mtkcam-core/hw/camsys/resource_decision/IResourceDecision.h"
#include "mtkcam-core/hw/camsys/resource_decision/IResourceDecisionClient.h"
//
#include "CamsysManager.h"

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace camsys {
namespace camcoordinator {

using pipemgr::isp7::NodeId;

class PrivateNodeHelper {
 public:
  struct PrivateNodeHelperTryBuildInput {
    ChannelNodeInfosMap_T privateNodeInfos;
    DynamicMetaWrap dynamicMetaWrap;
  };

 private:
  struct DynamicMetaParam {
    bool bCacSupport = false;
    uint32_t aaoBlkNum = 0;
    uint32_t afoBlkNum = 0;
  };

 public:
  explicit PrivateNodeHelper(const int32_t logLevel);
  ~PrivateNodeHelper();

  static
  auto mapToDrvNodeId(
      const PrivateDma queryNodeId)
      -> NodeId;

  auto preSetup(
      const SensorMap<ModeMap<std::shared_ptr<const P1ConfigureParams>>>
         &container,
      const bool bNeedSuperSet,
      const uint32_t rawNum)
      -> void;

  auto setup(
      const SensorMap<ModeMap<std::shared_ptr<const P1ConfigureParams>>>
         &container,
      const SensorMap<std::shared_ptr<CamsysConfigParams>> featureParamMap,
      const std::pair<ExposureBufferType, uint32_t>
          &exposureBufferNumPair,
      const SensorMap<ModeMap<ChannelMap<
          std::shared_ptr<OutResult_P1Configure>>>>& tryBuildResultMap)
      -> void;

  auto getAllChannelIdNodeInfoMap(
      const uint32_t caller,
      const uint32_t frameNo,
      SensorMap<std::shared_ptr<const P1ConfigureParams>> const&
          p1ConfigParamsMap)
      -> SensorMap<ChannelNodeInfosMap_T>;
  auto getAllPrivateNodeInfo(
      const uint32_t sensorId,
      const PrivateDma mwNodeId)
      -> ModeMap<ChannelMap<std::shared_ptr<NodeInfo>>>;
  auto reconfigureAfAsst(
      const uint32_t rawNum)
      -> bool;
  auto getPrivateNodeHelperTryBuildInput(
      const uint32_t sensorId,
      const Mode_T mode,
      const ChannelId_T channelId,
      const std::shared_ptr<const P1ConfigureParams>& pP1Param,
      const std::shared_ptr<CamsysConfigParams> pFeatureParams,
      const Bin bin,
      const DynamicMetaInfo& dynamicMetaInfo)
      -> std::shared_ptr<PrivateNodeHelperTryBuildInput>;

 private:
  auto setupNodeInfos(
      const uint32_t sensorId,
      const std::shared_ptr<const P1ConfigureParams> &p1ConfigParams,
      const std::shared_ptr<CamsysConfigParams> featureParamMap,
      const std::pair<ExposureBufferType, uint32_t>&
          exposureBufferNumPair,
      const SensorMap<ModeMap<ChannelMap<
          std::shared_ptr<OutResult_P1Configure>>>>& tryBuildResultMap)
      -> void;

  auto addPrivateNodeLocked(
      const SensorId_T sensorId,
      const Mode_T mode,
      const ChannelId_T channelId,
      const PrivateDma mwNodeId,
      const std::shared_ptr<NodeInfo> pNodeInfo)
      -> int32_t;

  auto setupPrivateDmaSuperSetInfo(
        const SensorMap<ModeMap<ChannelMap<NodeInfoMap_T>>>& privateDmaMap)
      -> SensorMap<ModeMap<ChannelMap<NodeInfoMap_T>>>;

#define UNDEF 0xFFFF
  auto addPrivateNodeByQueryDrv(
      const uint32_t sensorId,
      const ChannelId_T channelId,
      const PrivateDma mwNodeId,
      const uint32_t scenario = UNDEF,
      const uint32_t pipelineSchema = UNDEF)
      -> int32_t;
  auto updateCfgMeta0Meta1Dma(
      const uint32_t sensorId,
      const Mode_T mode,
      const ChannelId_T channelId,
      const SensorMap<ModeMap<ChannelMap<
          std::shared_ptr<OutResult_P1Configure>>>>& tryBuildResultMap)
      -> void;
  auto getbufferDepth(
      const uint32_t sensorId,
      const PrivateDma mwNodeId)
      -> uint32_t;
  auto updateRawDma(
      const uint32_t sensorId,
      const Mode_T mode,
      const std::shared_ptr<const P1ConfigureParams> &p1ConfigParams,
      const std::pair<ExposureBufferType, uint32_t>&
          exposureBufferNumPair)
      -> void;
  auto updateRawiDma(
      const uint32_t sensorId,
      const Mode_T mode,
      const std::shared_ptr<const P1ConfigureParams> &p1ConfigParams)
      -> void;
  auto waitSetupDone()
      -> bool;
  auto updatePdInfo(
      const uint32_t sensorId,
      const std::shared_ptr<const P1ConfigureParams> &p1ConfigParams)
      -> bool;
  auto setupHal3aInfo(
      const uint32_t sensorId)
      -> void;
  auto setupMetaCfgMap(
      const uint32_t sensorId,
      const Mode_T mode,
      const std::shared_ptr<const P1ConfigureParams>& pP1Param)
      -> void;

  std::mutex mLock;
  std::mutex mDmaInfoMapLock;
  std::mutex mHal3aInfoMapLock;
  std::mutex mMetaCfgMapLock;

  std::shared_ptr<CamsysManager> mpCamsysMgr;

  SensorMap<ModeMap<ChannelMap<NodeInfoMap_T>>> mGlobalPrivateDmaMap;

  std::vector<std::future<void>> mCamSvComputeThreads;
  bool mEnableQueryCamsvPd = false;
  bool mbNeedSetupSuperSet = false;
  bool mAiseg_fo_enable = false;
  bool mbPerframeRawDumpEnable = false;
  bool mbPerframeCamCtrlDumpEnable = false;

  SensorMap<mtk::hal3a::mtk_hal3a_static_info> mHal3aInfoMap;
  std::vector<struct NSCamAfAsst::sensor_mode_info> mLastAfAsstData;
  // set need updateCfg Dma
  SensorMap<ModeMap<
        std::unordered_map<PrivateDma, std::shared_ptr<NodeInfo>>>> mMetaCfgMap;

 private:
  int32_t mLogLevel = 0;
};
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
/******************************************************************************
 *
 ******************************************************************************/

#endif  // HW_CAMSYS_CAM_COORDINATOR_PRIVATENODEHELPER_H_
