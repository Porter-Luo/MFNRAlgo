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

#define LOG_TAG "MtkCam/CamCtrl"

#include "../../../../hw/camsys/cam_ctrl/HandleModule/HandleIsp.h"

#include <memory>
#include <tuple>
#include <vector>

#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "tuning_mapping/cam_idx_struct_ext.h"
#include "mtkcam-core/hw/external/IExternalIsp.h"
// for define:IMGSENSOR_SENSOR_IDX2DUAL(idx)

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
namespace NSCam {
namespace camsys {
namespace camctrl {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// HandleIsp_HAL_T
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandleIsp_HAL_T::getModuleImpInstance(void) {
  LL1("[CAM_HANDLE][getInstance-HalISP]");
  HANDLE_GATE_OUT(kTbKeyOff, kTbMsFun>>1,
      kTbMsFun, "HAL_ISP::createInstance", mSensorID,
      kTraceLevel);
  mspISP = nullptr;
  auto isp = mtk::ispcf::IHalISPAdapter::createInstance(
      mSensorID, CAMSYS_USER_ID);  // 1/2/4/8 , 0/1/2/3
  mspISP = isp;
  HANDLE_GATE_RET();
  LL1("[CAM_HANDLE][getInstance-HalISP] done");
  Handle_Settle::setActive();
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandleIsp_HAL_T::putModuleImpInstance(void) {
  Handle_Settle::setInactiveAndWaitExeEnd();
  LL1("[CAM_HANDLE][putInstance-HalISP]");
  HANDLE_GATE_OUT(kTbKeyOff, kTbMsFun>>1,
          kTbMsFun, "HAL_ISP::destroyInstance",
          mSensorID, kTraceLevel);
  if (mspISP)
    mspISP.reset();
  HANDLE_GATE_RET();
  LL1("[CAM_HANDLE][putInstance-HalISP] done");
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandleIsp_HAL_T::config(HandleIspCfg const& rIspCfg) {
  mIspCfg = rIspCfg;
  LL1("[CAM_HANDLE][config-HalISP] setSensorMode(%d)", rIspCfg.sensor_mode);
  U_if(!mspISP) return;
  HANDLE_GATE_OUT(kTbKeyOff, kTbMsFun>>1,
                  kTbMsFun, "HAL_ISP::setSensorMode",
                  rIspCfg.sensor_mode, kTraceLevel);
  mspISP->setSensorMode(rIspCfg.sensor_mode);
  HANDLE_GATE_RET();
  //
  mCfgData.tg_width = rIspCfg.sensor_w;
  mCfgData.tg_height = rIspCfg.sensor_h;
  mCfgData.sub_sample_count = rIspCfg.subsample_count;
  mCfgData.direct_yuv_path = 0;
  mCfgData.yuv_after_rrz = 0;
  mCfgData._appMeta = rIspCfg.appMeta;
  mCfgData._halMeta = rIspCfg.halMeta;
  mCfgData.max_exposure_num = rIspCfg.mMaxVhdrExpNum;
  bool res = false;
  LL1("[CAM_HANDLE][config-HalISP] config(%dx%d)", rIspCfg.sensor_w,
      rIspCfg.sensor_h);
  logMeta(JOB_ID_UNDEF, &mCfgData._appMeta, "ISP.config-APP");
  logMeta(JOB_ID_UNDEF, &mCfgData._halMeta, "ISP.config-HAL");
  HANDLE_GATE_OUT(kTbKeyOff, kTbMsFun>>1,
        kTbMsFun, "HAL_ISP::config",
        rIspCfg.sensor_mode, kTraceLevel);
  res = mspISP->config4Camsys(mCfgData);
  HANDLE_GATE_RET();
  LL1("[CAM_HANDLE][config-HalISP] res(%d)", res);
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandleIsp_HAL_T::reConfig(HandleIspReCfg const& rIspReCfg) {
  mIspReCfg = rIspReCfg;
  const int32_t sensorMode = mIspReCfg.seamless_sensor_mode;
  LL1("[CAM_HANDLE][reConfig-HalISP] setSensorMode(%d)", sensorMode);
  U_if(!mspISP) return;
  HANDLE_GATE_OUT(kTbKeyOff, kTbMsFun>>1,
      kTbMsFun, "HAL_ISP::setSensorMode", sensorMode,
      kTraceLevel);
  mspISP->setSensorMode(sensorMode);
  HANDLE_GATE_RET();
  //
  mtk_isp_config cfg = mCfgData;
  cfg.tg_width = mIspReCfg.target_sensor_w;
  cfg.tg_height = mIspReCfg.target_sensor_h;
  cfg._appMeta = rIspReCfg.appMeta;
  cfg._halMeta = rIspReCfg.halMeta;
  bool res = false;
  LL1("[CAM_HANDLE][reConfig-HalISP] reConfig(%dx%d)",
      cfg.tg_width, cfg.tg_height);
  logMeta(JOB_ID_UNDEF, &cfg._appMeta, "ISP.reConfig-APP");
  logMeta(JOB_ID_UNDEF, &cfg._halMeta, "ISP.reConfig-HAL");
  HANDLE_GATE_OUT(kTbKeyOff, kTbMsFun>>1,
      kTbMsFun, "HAL_ISP::reConfig", sensorMode,
      kTraceLevel);
  res = mspISP->config4Camsys(cfg);
  HANDLE_GATE_RET();
  LL1("[CAM_HANDLE][config-HalISP] res(%d)", res);
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandleIsp_HAL_T::getTuning(std::vector<jobid_t> const& reqID,
                                uint64_t aaaFrmId,
                                std::vector<mtk_hal3a_metaset*> const& requestQ,
                                mtk::isphal::IspTuningCamsysControl const& ctrl,
                                mtk::isphal::IspTuningBufferP1& tuning_data) {
  if (reqID.empty()) {
    LL0("[CAM_HANDLE][getTuning-HalISP] empty");
    return;
  }
  // if (requestQ.empty()) { LL0("[CAM_HANDLE][getTuning-HalISP] Qempty");
  // return; }
  if (!requestQ.empty()) {
    logMeta(reqID[0], &requestQ[0]->appMeta, "ISP.getTuning-APP");
    logMeta(reqID[0], &requestQ[0]->halMeta, "ISP.getTuning-HAL");
  }
  LL3("[CAM_HANDLE][getTuning-HalISP] MetaSet(%zu) Due:%d Force:%d" JID_STR,
      requestQ.size(), ctrl.fgDue, ctrl.fgForce, JID_NUM(reqID[0]));
  L_if(mspISP) {
    HANDLE_GATE_SF_OUT(kTbKeyOff, kTbMsReq, "HAL_ISP::getCamSysMetaTuning",
                    reqID[0], kTraceLevel, mSensorID);
    mspISP->getCamSysMetaTuning((uint64_t)reqID[0], aaaFrmId, requestQ, ctrl,
                                tuning_data);
    HANDLE_GATE_SF_RET();
  }
  LL3("[CAM_HANDLE][getTuning-HalISP] done");
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandleIsp_HAL_T::getResult(
    std::vector<jobid_t> const& reqID,
    std::vector<mtk_hal3a_metaset*>& requestQ,
    std::shared_ptr<StorageBuffer::Subscriber>& spSubAao) {
  if (reqID.empty()) {
    LL0("[CAM_HANDLE][getResult-HalISP] empty");
    return;
  }
  if (requestQ.empty()) {
    LL0("[CAM_HANDLE][getResult-HalISP] Qempty");
    return;
  }
  mtk_frame_info frame_info;

  // to isphal buffer
  frame_info.camsys_statistics = mtk::isphal::Buffer(
      (intptr_t)(spSubAao->getAddr(0)),
      spSubAao->getFd(0),
      spSubAao->getOffset(0),
      spSubAao->getBufSize(0));

  if (mIspCfg.isExternalIsp) {
    if (auto pExternalIsp = NSCam::external::IExternalIsp::loadModule()) {
      frame_info.pIspDataResult = std::make_shared<external::IspDataResult>();
      uint32_t frameNo = JOB2REQ(reqID.front());
      LL0("External isp getIspResult");
      pExternalIsp->getIspResult(mSensorID, frameNo,
          *frame_info.pIspDataResult);
    }
  }
  LL3("[CAM_HANDLE][getResult-HalISP] " JID_STR, JID_NUM(reqID[0]));
  {
    HANDLE_GATE_OUT(kTbKeyExt, kTbMsFun_aaa>>1,
      kTbMsFun_aaa, "HAL_ISP::getResultByFrameID",
      reqID[0], kTraceLevel);
    mspISP->getResultByFrameID(
        (uint64_t)reqID[0], frame_info,
        requestQ[0]);  // [TODO] confirm: use pointer, not reference
    HANDLE_GATE_RET();
  }
  LL3("[CAM_HANDLE][getResult-HalISP] done");
  logMeta(reqID[0], &requestQ[0]->appMeta, "ISP.getResult-APP");
  logMeta(reqID[0], &requestQ[0]->halMeta, "ISP.getResult-HAL");
}

/******************************************************************************
 *
 ******************************************************************************/

HandleIspOffline::HandleIspOffline(const char* str,
                                   LogInfo const& rLog,
                                   const std::vector<int32_t>& sensorIdList) {
  HANDLE_SETUP(rLog, str, "CAMSYS=HAL_ISP");
  HANDLE_GATE_OUT(kTbKeyOff, kTbMsFun>>1,
      kTbMsFun, "HAL_ISP::createInstance", -1,
      kTraceLevel);
  for (auto sensorId : sensorIdList) {
    mIspMap.emplace(sensorId,
                    mtk::ispcf::IHalISPAdapter::createInstance(sensorId,
                    CAMSYS_USER_ID));
  }
  HANDLE_GATE_RET();
  Handle_Settle::setActive();
}

HandleIspOffline::~HandleIspOffline() {
  Handle_Settle::setInactiveAndWaitExeEnd();
}

void HandleIspOffline::getTuningResultant(
    int32_t sensorId,
    jobid_t const& reqID,
    mtk_halisp_metaset const& prevStageCtrlMeta,
    mtk_halisp_metaset const& thisStageCtrlMeta,
    mtk::isphal::IspTuningBufferP1& tuning_data,
    mtk_halisp_metaset& resultMeta) {
  HANDLE_PROCESS_PROTECT(RET_VOID);
  LL3("[CAM_HANDLE][getTuningResultant-HalISP] " JID_STR, JID_NUM(reqID));
  logMeta(reqID, prevStageCtrlMeta.appMeta, "ISP.getTuningRes_Prev-APP");
  logMeta(reqID, prevStageCtrlMeta.halMeta, "ISP.getTuningRes_Prev-HAL");
  logMeta(reqID, thisStageCtrlMeta.appMeta, "ISP.getTuningRes_This-APP");
  logMeta(reqID, thisStageCtrlMeta.halMeta, "ISP.getTuningRes_This-HAL");
  auto spIsp = findIsp(sensorId);
  L_if(spIsp) {
    mtk::isphal::IspTuningControl tuning_control;
    tuning_control.stage = NSIspTuning::EStage_P1_3rd;
    mtk_halisp_metaset* pResult = &resultMeta;
    HANDLE_GATE_OUT(kTbKeyOff, kTbMsReq>>1,
                    kTbMsReq, "HAL_ISP::getCamSysReprocMetaTuning",
                    reqID, kTraceLevel);
    spIsp->getCamSysReprocMetaTuning(prevStageCtrlMeta, thisStageCtrlMeta,
                                     tuning_control, tuning_data, pResult);
    HANDLE_GATE_RET();
  }
  logMeta(reqID, resultMeta.appMeta, "ISP.getTuningRes_End-APP");
  logMeta(reqID, resultMeta.halMeta, "ISP.getTuningRes_End-HAL");
  LL3("[CAM_HANDLE][getTuningResultant-HalISP] done");
}

mtk::ispcf::IHalISPAdapter* HandleIspOffline::findIsp(int32_t sensorId) {
  if (auto it = mIspMap.find(sensorId); it != mIspMap.end()) {
    return it->second.get();
  } else {
    MY_LOGE("sensor id not found in map");
    return nullptr;
  }
}

};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam
