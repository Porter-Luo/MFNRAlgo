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

#include "../../../../hw/camsys/cam_ctrl/HandleModule/HandleAaa.h"

#include <vector>
#include <string>
#include <memory>
#include <array>

#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
// for define:IMGSENSOR_SENSOR_IDX2DUAL(idx)

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
namespace NSCam {
namespace camsys {
namespace camctrl {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// HandleAaa_HAL_T
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandleAaa_HAL_T::getModuleImpInstance(void) {
  LL1("[CAM_HANDLE][getInstance-HalAAA]");
  //
  mspAaaFlowlCtrl.reset();
  mspAaaFlowlCtrl = mtk::hal3a::IHal3AFlowCtrl::createInstance(mSensorID);
  //
  L_if(mspAaaFlowlCtrl.get()) mp3A =
      mspAaaFlowlCtrl.get();  // MAKE_Hal3A(0, "");
  LL1("[CAM_HANDLE][getInstance-HalAAA] done");
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandleAaa_HAL_T::putModuleImpInstance(void) {
  LL1("[CAM_HANDLE][putInstance-HalAAA]");
  mp3A = nullptr;
  mspAaaFlowlCtrl.reset();
  LL1("[CAM_HANDLE][putInstance-HalAAA] done");
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
int32_t HandleAaa_HAL_T::config(void) {
  if (mp3A == nullptr)
    return -1;  // error code : different to HAL_3A::config() return value
  //
  int32_t ret = 0;
  {
    logMeta(JOB_ID_UNDEF, &mCfgData.appMeta, "3A.config-APP");
    logMeta(JOB_ID_UNDEF, &mCfgData.halMeta, "3A.config-HAL");
    LL0("[CAM_HANDLE][config-HalAAA] Execute config mCfgData.size(%zu)",
        sizeof(mCfgData));
    HANDLE_GATE_OUT(kTbKeyExt, kTbWMsFun_aaa, kTbMsFun_aaa,
      "HAL_AAA::config", 0, kTraceLevel);
    ret = mp3A->config(mCfgData);
    HANDLE_GATE_RET();
  }
  LL1("[CAM_HANDLE][config-HalAAA] done (%d)", ret);
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
int32_t HandleAaa_HAL_T::reConfig(CamCtrlPreStart const& rPreStart) {
  if (mp3A == nullptr)
    return -1;  // error code : different to HAL_3A::config() return value
  //
  int32_t ret = 0;
  {
    mtk_hal3a_config config = {};
    config.subsample_count = mCfgData.subsample_count;
    config.request_count = mCfgData.request_count;
    config.sensor_mode = rPreStart.mSensorMode;
    config.sensor_id = mSensorID;
    config.sensor_tg_width = rPreStart.mSensorSize.w;
    config.sensor_tg_height = rPreStart.mSensorSize.h;
    config.appMeta = rPreStart.mAppMeta;
    config.halMeta = rPreStart.mHalMeta;
    config.p_3a_listener = mCfgData.p_3a_listener;
    logMeta(JOB_ID_UNDEF, &config.appMeta, "3A.reConfig-APP");
    logMeta(JOB_ID_UNDEF, &config.halMeta, "3A.reConfig-HAL");
    LL0("[CAM_HANDLE][reConfig-HalAAA] Execute reConfig mCfgData.size(%zu)",
        sizeof(config));
    HANDLE_GATE_OUT(kTbKeyExt, kTbWMsFun_aaa, kTbMsFun,
      "HAL_AAA::LWReConfig", 0, kTraceLevel);
    ret = mp3A->lightWeightReConfig(config);
    HANDLE_GATE_RET();
  }
  LL1("[CAM_HANDLE][reConfig-HalAAA] done (%d)", ret);
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
int32_t HandleAaa_HAL_T::setControl(
    std::vector<jobid_t> const& reqID,
    std::vector<mtk_hal3a_metaset*> const& requestQ) {
  if (mp3A == nullptr)
    return -1;  // error code : different to HAL_3A::config() return value
  if (reqID.empty()) {
    LL0("[CAM_HANDLE][setControl-HalAAA] empty");
    return -1;
  }
  if (requestQ.empty()) {
    LL0("[CAM_HANDLE][setControl-HalAAA] Qempty");
    return -1;
  }
  LL3("[CAM_HANDLE][setControl-HalAAA] " JID_STR, JID_NUM(reqID[0]));
  logMeta(reqID[0], &requestQ[0]->appMeta, "3A.setControl-APP");
  logMeta(reqID[0], &requestQ[0]->halMeta, "3A.setControl-HAL");
  int32_t ret = 0;
  {
    HANDLE_GATE_SF_OUT(kTbKeyOff, kTbMsReq, "HAL_AAA::setControl",
            reqID[0], mbTraceDebug, mSensorID);
    ret = mp3A->setControl(reqID[0], *(requestQ[0]));
    HANDLE_GATE_SF_RET();
  }
  LL3("[CAM_HANDLE][setControl-HalAAA] done (%d)", ret);
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
int32_t HandleAaa_HAL_T::getSetting(std::vector<jobid_t> const& reqID,
                                    bool const& onReady,
                                    std::vector<mtk_hal3a_setting*>& requestQ,
                                    jobid_t altJobId) {
  if (mp3A == nullptr)
    return -1;  // error code : different to HAL_3A::config() return value
  if (reqID.empty()) {
    LL0("[CAM_HANDLE][getSetting-HalAAA] empty");
    return -1;
  }
  if (requestQ.empty() || requestQ[0] == nullptr) {
    LL0("[CAM_HANDLE][getSetting-HalAAA] Qempty");
    return -1;
  }
  LL3("[CAM_HANDLE][getSetting-HalAAA] Meta(%p) DrvS(%p) Ready(%d)" JID_STR,
      (void*)requestQ[0]->raw_meta_va, requestQ[0]->driver_setting, onReady,
      JID_NUM(reqID[0]));
  int32_t ret = 0;
  {
    HANDLE_GATE_SF_OUT(kTbKeyOff, kTbMsReq, "HAL_AAA::getSetting", reqID[0],
        kTraceLevel, mSensorID);
    ret = mp3A->getSetting(reqID[0], altJobId, onReady, *requestQ[0]);
    HANDLE_GATE_SF_RET();
  }
  {
    HANDLE_GATE_SFR_OUT(kTbKeyOff, kTbMsReq, "HAL_AAA::getSettingResult",
        reqID[0], kTraceLevel, mSensorID, ret);
    HANDLE_GATE_SFR_RET();
  }
  LL3("[CAM_HANDLE][getSetting-HalAAA] done (%d)", ret);
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
int32_t HandleAaa_HAL_T::getResult(std::vector<jobid_t> const& reqID,
                                   std::vector<mtk_hal3a_metaset*>& requestQ) {
  if (mp3A == nullptr)
    return -1;  // error code : different to HAL_3A::config() return value
  if (reqID.empty()) {
    LL0("[CAM_HANDLE][getResult-HalAAA] empty");
    return -1;
  }
  if (requestQ.empty()) {
    LL0("[CAM_HANDLE][getResult-HalAAA] Qempty");
    return -1;
  }
  LL3("[CAM_HANDLE][getResult-HalAAA] " JID_STR, JID_NUM(reqID[0]));
  int32_t ret = 0;
  {
    HANDLE_GATE_OUT(kTbKeyExt, kTbMsFun_aaa>>1,
      kTbMsFun_aaa, "HAL_AAA::getResult", reqID[0],
      kTraceLevel);
    ret = mp3A->getResult(reqID[0], requestQ[0]);
    HANDLE_GATE_RET();
  }
  logMeta(reqID[0], &requestQ[0]->appMeta, "3A.getResult-APP");
  logMeta(reqID[0], &requestQ[0]->halMeta, "3A.getResult-HAL");
  LL3("[CAM_HANDLE][getResult-HalAAA] done (%d)", ret);
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
int32_t HandleAaa_HAL_T::passSttBuffer(
    jobid_t id,
    const std::vector<jobid_t>& reqID,
    const std::array<std::shared_ptr<StorageBuffer::Subscriber>, CAM_BUF_NUM>&
      spSubArr,
    const std::array<std::shared_ptr<ExecutionContext::StoreBuffer>,
      CAM_BUF_NUM>& spBufArr,
    uint32_t passBufState,
    const PipeJobData_T& pipeJob) {
  if (mp3A == nullptr)
    return -1;  // error code : different to HAL_3A::config() return value
  if (reqID.empty())
    return -1;
  auto stats_number = reqID[0];
  mtk_hal3a_stt_info stt_info;
  stt_info.flag.request_id = stats_number;
  stt_info.flag.stt_active_items = 0;
  stt_info.sof_timestamp = 0;
  stt_info.is_reliable = true;
  auto pass_stt = [&](int32_t type) -> void {
    auto& spSub = spSubArr[type];
    auto& spBuf =
        spBufArr[type];
    U_if(!spSub || !spBuf) {
      LL3("return Buf[%d] spSub(%p) spBuf(%p)" JID_STR, type, spSub.get(),
          spBuf.get(), JID_NUM(id));
      return;
    }
    if (mLog.Lv >= LOG_LV1) {
      spSub->updateBufState(CAM_BUF_AAAHAL, type, id);
    }
    auto& spExp = spBuf->mspExport;
    U_if(!spExp) {
      LL3("return Buf[%d] spExp(%p)" JID_STR, type, spExp.get(),
          JID_NUM(id));
      return;
    }
    spExp->enroll(reqID[0], type, spSub);
    auto nodeId = spBuf->mNodeID;
    auto it = std::find_if(pipeJob.begin(), pipeJob.end(),
        [nodeId](const auto& x) {
          return x.id == nodeId;
        });
    if (it != pipeJob.end()) {
      switch (type) {
        case CAM_BUF_AIAWB:
          if (!mbEnableAiseg) {
            auto& crop = it->crop_region;
            stt_info.ai3ao.crop_rect_x = crop.p.x;
            stt_info.ai3ao.crop_rect_y = crop.p.y;
            stt_info.ai3ao.crop_rect_width = crop.s.w;
            stt_info.ai3ao.crop_rect_height = crop.s.h;
          }
          break;
        case CAM_BUF_META0:
        case CAM_BUF_META1:
          stt_info.sof_timestamp = it->timestamp_mono;
          // unreliable buffer should skip from 3A
          if (it->frame_done == pipemgr::isp7::FRAME_DONE_ERROR) {
            stt_info.is_reliable = false;
          }
      }
    }
    for (size_t i = 0, size = spSub->getSubSize(); i < size; ++i) {
      auto bufVA = spSub->getAddr(i);
      auto imgFd = spSub->getFd(i);
      auto chanId = spSub->getChannelId(i);
      auto featType = spSub->getFeatureType(i);
      auto bufSize = spSub->getBufSize(i);
      LL3("[CAM_HANDLE][passSttBuffer-HalAAA] type(%d) buf(0x%" PRIxPTR
          ") " JID_STR,
          type, bufVA, JID_NUM(reqID[0]));
      switch (type) {
        case CAM_BUF_META1:
          stt_info.afo.buf =
            reinterpret_cast<mtk_cam_uapi_meta_raw_stats_1*>(bufVA);
          stt_info.afo.fd = imgFd;
          stt_info.flag.stt_active_items |= mtk::hal3a::Mtk3ASttTypeId::kAFO;
          break;
        case CAM_BUF_META0:
          stt_info.aao.buf =
            reinterpret_cast<mtk_cam_uapi_meta_raw_stats_0*>(bufVA);
          stt_info.aao.fd = imgFd;
          stt_info.flag.stt_active_items |= mtk::hal3a::Mtk3ASttTypeId::kAAO;
          break;
        case CAM_BUF_METASV0:
          stt_info.multi_camsv[i].buf =
            reinterpret_cast<mtk_cam_uapi_meta_camsv_stats_0*>(bufVA);
          stt_info.multi_camsv[i].fd = imgFd;
          stt_info.multi_camsv[i].channel_id = chanId;
          stt_info.multi_camsv[i].feature_type = featType;
          stt_info.multi_camsv[i].node_id = nodeId;
          stt_info.flag.stt_active_items |= mtk::hal3a::Mtk3ASttTypeId::kCamsv;
          break;
        case CAM_BUF_AIAWB:
          stt_info.ai3ao.buf = reinterpret_cast<void*>(bufVA);
          stt_info.ai3ao.fd = imgFd;
          stt_info.flag.stt_active_items |= mtk::hal3a::Mtk3ASttTypeId::kAi3aO;
          break;
        case CAM_BUF_MRAW_META0:
          stt_info.multi_mraw[i].buf =
            reinterpret_cast<mtk_cam_uapi_meta_mraw_stats_0*>(bufVA);
          stt_info.multi_mraw[i].fd = imgFd;
          stt_info.multi_mraw[i].channel_id = chanId;
          stt_info.multi_mraw[i].feature_type = featType;
          stt_info.multi_mraw[i].node_id = nodeId;
          stt_info.flag.stt_active_items |= mtk::hal3a::Mtk3ASttTypeId::kMraw;
          break;
        case CAM_BUF_EXT_META0:
          stt_info.custom_aao.buf = reinterpret_cast<void*>(bufVA);
          stt_info.custom_aao.buf_size = bufSize;
          stt_info.flag.stt_active_items
            |= mtk::hal3a::Mtk3ASttTypeId::kCustomAAO;
      }
    }
  };
  for (uint32_t t = CAM_BUF_1ST; t < CAM_BUF_NUM; t++) {
    uint32_t buf_bit = (uint32_t)(0x1 << t);
    if (CAM_BIT(passBufState, buf_bit)) {
      pass_stt(t);
    }
  }
  int32_t ret = 0;
  HANDLE_GATE_OUT(kTbKeyExt, kTbMsFun_aaa>>1,
      kTbMsFun_aaa, "HAL_AAA::setSttBuffer",
      stats_number, kTraceLevel);
  ret = mp3A->setSttBuffer(stt_info);
  HANDLE_GATE_RET();
  LL3("[CAM_HANDLE][passSttBuffer-HalAAA] done (%d)", ret);

  return ret;
}

#if 0
/******************************************************************************
 *
 ******************************************************************************/
template <>
int32_t HandleAaa_HAL_T::recycleSttBuffer(uint32_t type, intptr_t buffer) {
  LL3("[CAM_HANDLE][recycleSttBuffer-HalAAA] type(%d) buf(0x%" PRIx64 ")", type,
      buffer);
  if (mp3A == nullptr)
    return -1;  // error code : different to HAL_3A::config() return value
  int32_t ret = 0;
  if (type == CAM_BUF_META1) {
    HANDLE_GATE_OUT(0, kTbMsReq, "HAL_AAA::releaseSttBuffer_1", buffer,
        kTraceLevel);
    ret = mp3A->releaseSttBuffer(
        reinterpret_cast<mtk_cam_uapi_meta_raw_stats_1*>(buffer));
    HANDLE_GATE_RET();
  } else if (type == CAM_BUF_META0) {
    HANDLE_GATE_OUT(0, kTbMsReq, "HAL_AAA::releaseSttBuffer_0", buffer,
        kTraceLevel);
    ret = mp3A->releaseSttBuffer(
        reinterpret_cast<mtk_cam_uapi_meta_raw_stats_0*>(buffer));
    HANDLE_GATE_RET();
  } else if (type == CAM_BUF_METASV0) {
    HANDLE_GATE_OUT(0, kTbMsReq, "HAL_AAA::releaseSttBuffer_SV0", buffer,
        kTraceLevel);
#if CC_CFG_ENABLE_STT_CAMSV0
    ret = mp3A->releaseSttBuffer(
        reinterpret_cast<mtk_cam_uapi_meta_camsv_stats_0*>(buffer));
#endif
    HANDLE_GATE_RET();
  }
  LL3("[CAM_HANDLE][recycleSttBuffer-HalAAA] done (%d)", ret);
  return ret;
}
#endif

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandleAaa_HAL_T::standby(uint64_t frameNo) {
  Handle_Settle::setInactiveAndWaitExeEnd();
  LL3("[CAM_HANDLE][standby-HalAAA]");
  HANDLE_GATE_OUT(kTbKeyOff, kTbMsFun>>1,
      kTbMsFun, "HAL_AAA::pause", 0, kTraceLevel);
  mp3A->pause(frameNo);
  HANDLE_GATE_RET();
  LL3("[CAM_HANDLE][standby-HalAAA] done");
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandleAaa_HAL_T::preStandby(uint64_t frameNo) {
  LL3("[CAM_HANDLE][preStandby-HalAAA]");
  HANDLE_GATE_OUT(kTbKeyOff, kTbMsFun>>1,
      kTbMsFun, "HAL_AAA::prePause", 0, kTraceLevel);
  mp3A->prePause(frameNo);
  HANDLE_GATE_RET();
  LL3("[CAM_HANDLE][preStandby-HalAAA] done");
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandleAaa_HAL_T::restreaming(void) {
  LL3("[CAM_HANDLE][restreaming-HalAAA]");
  HANDLE_GATE_OUT(kTbKeyOff, kTbMsFun>>1,
      kTbMsFun, "HAL_AAA::resume", 0, kTraceLevel);
  mp3A->resume();
  HANDLE_GATE_RET();
  LL3("[CAM_HANDLE][restreaming-HalAAA] done");
  if (!Handle_Settle::isActive())
    Handle_Settle::setActive();
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandleAaa_HAL_T::notifyPeripheralResume(void) {
  LL3("[CAM_HANDLE][notifyPeripheralResume-HalAAA]");
  HANDLE_GATE_OUT(kTbKeyOff, kTbMsFun>>1,
                  kTbMsFun, "HAL_AAA::notifyPeripheralResume", 0,
                  kTraceLevel);
  mp3A->notifyPeripheralResume();
  HANDLE_GATE_RET();
  LL3("[CAM_HANDLE][notifyPeripheralResume-HalAAA] done");
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandleAaa_HAL_T::waitPeripheralResumeDone(void) {
  LL3("[CAM_HANDLE][waitPeripheralResumeDone-HalAAA]");
  HANDLE_GATE_OUT(kTbKeyOff, kTbMsFun>>1,
                  kTbMsFun, "HAL_AAA::waitPeripheralResumeDone", 0,
                  kTraceLevel);
  mp3A->waitPeripheralResumeDone();
  HANDLE_GATE_RET();
  LL3("[CAM_HANDLE][waitPeripheralResumeDone-HalAAA] done");
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
int32_t HandleAaa_HAL_T::getSerialPrefix(void) {
  HANDLE_GATE_OUT(kTbKeyOff, kTbMsFun_aaa>>1,
      kTbMsFun_aaa, "HAL_AAA::getSerialPrefix", 0,
      kTraceLevel);
  return mp3A->getSerialPrefix();
  HANDLE_GATE_RET();
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandleAaa_HAL_T::notifyAbnormalFrmID(jobid_t const jobId) {
  int32_t ret = 0;
  LL3("[CAM_HANDLE][notifyAbnormalFrmID-HalAAA]");
  HANDLE_GATE_OUT(kTbKeyOff, kTbMsFun_aaa>>1,
      kTbMsFun_aaa, "HAL_AAA::notifyAbnormalFrmID", 0,
      kTraceLevel);
  ret = mp3A->notifyAbnormalFrmID(jobId);
  HANDLE_GATE_RET();
  LL3("[CAM_HANDLE][notifyAbnormalFrmID-HalAAA] done (%d)", ret);
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
jobid_t HandleAaa_HAL_T::getLatestSettingID(void) {
  HANDLE_GATE_OUT(kTbKeyOff, kTbMsFun_aaa>>1,
      kTbMsFun_aaa, "HAL_AAA::getLatestSettingID", 0,
      kTraceLevel);
  return mp3A->getLatestSettingID();
  HANDLE_GATE_RET();
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandleAaa_HAL_T::setCamsysInfo(mtk_camsys_info& info) {
  HANDLE_GATE_OUT(kTbKeyExt, kTbMsFun_aaa>>1,
      kTbMsFun_aaa, "HAL_AAA::notifyCamsysInfoChange", 0,
      kTraceLevel);
  mp3A->notifyCamsysInfoChange(info);
  HANDLE_GATE_RET();
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandleAaa_HAL_T::setInitInfo(uint64_t frameNo,
                                  const mtk_hal3a_metaset& metaSet) {
  HANDLE_GATE_OUT(kTbKeyExt, kTbMsFun_aaa>>1,
      kTbMsFun_aaa, "HAL_AAA::sync2ASetting", 0,
      kTraceLevel);
  LL3("[CAM_HANDLE][sync2ASetting-HalAAA] frameNo(%" PRId64 ")", frameNo);
  mp3A->sync2ASetting(frameNo, metaSet);
  LL3("[CAM_HANDLE][sync2ASetting-HalAAA] done");
  HANDLE_GATE_RET();
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandleAaa_HAL_T::acquireInitInfo(void) {
  HANDLE_GATE_OUT(kTbKeyExt, kTbMsFun_aaa>>1,
      kTbMsFun_aaa, "HAL_AAA::getInitialInfo", 0,
      kTraceLevel);
  L_if(mp3A) mp3A->getInitialInfo(mCfgData, mInitInfo);
  HANDLE_GATE_RET();
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
int32_t HandleAaa_HAL_T::streamOn(void) {
  int32_t ret = 0;
  HANDLE_GATE_OUT(kTbKeyExt, kTbWMsFun_aaa, kTbMsFun_aaa,
    "HAL_AAA::streamOn", 0, kTraceLevel);
  ret = mp3A->streamOn();
  HANDLE_GATE_RET();
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
int32_t HandleAaa_HAL_T::streamOff(void) {
  int32_t ret = 0;
  HANDLE_GATE_OUT(kTbKeyExt, kTbWMsFun_aaa, kTbMsFun_aaa,
    "HAL_AAA::streamOff", 0, kTraceLevel);
  ret = mp3A->streamOff();
  HANDLE_GATE_RET();
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
int32_t HandleAaa_HAL_T::notifyStartOfFrame(const mtk_hal3a_sof_info& info) {
  int32_t ret = 0;
  HANDLE_GATE_OUT(kTbKeyOff, kTbMsFun>>1,
                  kTbMsFun, "HAL_AAA::notifyStartOfFrame",
                  info.sof_id, mbTraceDebug);
  ret = mp3A->notifyStartOfFrame(info);
  HANDLE_GATE_RET();
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
bool HandleAaa_HAL_T::availableForNextRequest(void) {
  bool ret = true;
  TIME_TRACE_BEGIN(mbTraceDebug, "HAL_AAA::availableForNextRequest", mLog.Lv);
  ret = mp3A->availableForNextRequest();
  TIME_TRACE_END();
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
bool HandleAaa_HAL_T::isNeed3APaddingAndCount(uint64_t request_id) {
  bool ret = true;
  TIME_TRACE_BEGIN(mbTraceDebug, "HAL_AAA::isNeed3APaddingAndCount",
                   request_id);
  ret = mp3A->isNeed3APaddingAndCount(request_id);
  TIME_TRACE_END();
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandleAaa_HAL_T::notifyEnQRequestId(uint64_t request_id) {
  mp3A->notifyEnQRequestId(request_id);
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandleAaa_HAL_T::queryScenario(int32_t& scenario,
  std::vector<uint8_t>* const v_scen_param_buf) {
  mp3A->queryScenario(scenario, v_scen_param_buf);
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
std::string HandleAaa_HAL_T::getDebugInfo() {
  mtk::hal3a::v1_0::mtk_hal3a_debug debug;
  mp3A->getDebugInfo(debug);
  return debug.str;
}

};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam
