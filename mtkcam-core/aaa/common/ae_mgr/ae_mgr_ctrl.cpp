/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2010. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
"AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE
ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
PRINCIPLES.
 ************************************************************************************************/
#include <ae_mgr/ae_mgr.h>
#include <vector>  // for coding style check

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT AeMgr::updateAEManualSetting(AE_SENSOR_PARAM_T strSensorParams) {
  MUINT32 u4MinIsoGain = m_rAeHwCfgCurrent.mini_iso;
  MUINT32 u4MaxGain = m_rAeHwCfgCurrent.max_gain;

  // +++ fill exp table
  m_rAESettingManual.output_setting.cnt = 1;
  m_rAESettingManual.output_setting.table[AE_EXP_MODE_NE].mode = 1;

  m_rAESettingManual.output_setting.table[AE_EXP_MODE_NE].exposure_ns =
      strSensorParams.u8ExposureTime;
  if (m_i4FineIntegLine != 0) {
      m_rAESettingManual.output_setting.table[AE_EXP_MODE_NE].exposure_line =
        1000 *
        m_rAESettingManual.output_setting.table[AE_EXP_MODE_NE].exposure_ns /
        m_u4LineTime;
    } else {
      m_rAESettingManual.output_setting.table[AE_EXP_MODE_NE].exposure_line =
        m_rAESettingManual.output_setting.table[AE_EXP_MODE_NE].exposure_ns /
        m_u4LineTime;
    }

  m_rAESettingManual.output_setting.table[AE_EXP_MODE_NE].iso =
      strSensorParams.u4Sensitivity;

  // check if input iso is lower than sensor min iso
  if (m_rAESettingManual.output_setting.table[AE_EXP_MODE_NE].iso <
      u4MinIsoGain)
    m_rAESettingManual.output_setting.table[AE_EXP_MODE_NE].iso = u4MinIsoGain;
  m_rAESettingManual.output_setting.table[AE_EXP_MODE_NE].isp_gain =
      AE_GAIN_BASE_ISP;
  m_rAESettingManual.output_setting.table[AE_EXP_MODE_NE].afe_gain =
      (m_rAESettingManual.output_setting.table[AE_EXP_MODE_NE].iso *
        AE_GAIN_BASE_AFE) /
      m_rAeHwCfgCurrent.iso_base;
  if (m_rAESettingManual.output_setting.table[AE_EXP_MODE_NE].afe_gain >
      u4MaxGain) {
    m_rAESettingManual.output_setting.table[AE_EXP_MODE_NE].isp_gain =
        AE_GAIN_BASE_ISP *
        m_rAESettingManual.output_setting.table[AE_EXP_MODE_NE].afe_gain /
        u4MaxGain;
    m_rAESettingManual.output_setting.table[AE_EXP_MODE_NE].afe_gain =
      u4MaxGain;
  }
  if (m_rAESettingManual.output_setting.table[AE_EXP_MODE_NE].afe_gain <
      m_rAeHwCfgCurrent.min_gain)
    m_rAESettingManual.output_setting.table[AE_EXP_MODE_NE].afe_gain =
        m_rAeHwCfgCurrent.min_gain;
  m_rAESettingManual.output_setting.table[AE_EXP_MODE_NE].iso_base =
      m_rAeHwCfgCurrent.iso_base;
  m_rAESettingManual.output_setting.table[AE_EXP_MODE_NE].iris =
      m_rAeHwCfgCurrent.lens_fno_x100;
  // ---

  // +++ fill calc table
  m_rAESettingManual.output_calc.cnt = 1;
  m_rAESettingManual.output_calc.full_ratio = 1000;
  m_rAESettingManual.output_calc.table[AE_EXP_MODE_NE].mode = 1;
  m_rAESettingManual.output_calc.table[AE_EXP_MODE_NE].ratio = 1000;
  // ---

  AE_ALGO_COMMON_INFO AEExtInInfo = {0};
  AE_ALGO_COMMON_GROUP AEExtInGroup = {0};
  AEExtInGroup.count = 1;
  AEExtInGroup.group = &(AEExtInInfo);
  AEExtInInfo.header = AE_EXT_EV_TRANS_IN;
  AEExtInInfo.size = sizeof(ae_ext_ev_trans_in);
  AEExtInInfo.ptr = &m_rAESettingManual;

  AE_ALGO_COMMON_INFO AEExtOutInfo = {0};
  AE_ALGO_COMMON_GROUP AEExtOutGroup = {0};
  AEExtOutGroup.count = 1;
  AEExtOutGroup.group = &(AEExtOutInfo);
  AEExtOutInfo.header = AE_EXT_EV_TRANS_OUT;
  AEExtOutInfo.size = sizeof(ae_ext_ev_trans_out);
  AEExtOutInfo.ptr = &m_rAESettingManual;

  ae_algo_ext(AE_EXT_CTRL_GET_EV_INFO, m_i4SensorIdx,
              reinterpret_cast<MVOID*>(&(AEExtInGroup)),
              sizeof(AE_ALGO_COMMON_GROUP),
              reinterpret_cast<MVOID*>(&(AEExtOutGroup)),
              sizeof(AE_ALGO_COMMON_GROUP));

  // for manual setting, directly output real (not ideal) EV index
  // ideal EV index (from AE Info), is only for algo calculate AE Target
  m_i4EvIndex_x1000 =
    m_rAESettingManual.output_setting.table[AE_EXP_MODE_NE].ev;

  char Tablelog[512];
  getTableLog(&(m_rAESettingManual.output_setting), sizeof(ae_exp_setting_tbl),
    &(m_rAESettingManual.output_calc), sizeof(ae_calc_setting_tbl),
    Tablelog, sizeof(Tablelog));

  AE_LOG(
      AE_LOG_LV_2,
      "[normal manual] SensorDev:%d manual shutter/ISO:%lld/%d "
      "EvIdx:%d %s\n",
      m_eSensorDev,
      strSensorParams.u8ExposureTime,
      strSensorParams.u4Sensitivity,
      m_i4EvIndex_x1000, Tablelog);

  return S_AE_OK;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT AeMgr::bBlackLevelLock(MBOOL bLockBlackLevel) {
  if (m_bLockBlackLevel != bLockBlackLevel) {
    AE_LOG(AE_LOG_LV_3, "SensorDev:%d BlackLevel:%d->%d\n", m_eSensorDev,
           m_bLockBlackLevel, bLockBlackLevel);
    m_bLockBlackLevel = bLockBlackLevel;
  }

  return S_AE_OK;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT AeMgr::getSensorParams(AE_SENSOR_PARAM_T& a_rSensorInfo) {
  a_rSensorInfo = m_rSensorCurrentInfo;
  return S_AE_OK;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MVOID AeMgr::clearBufferInfo(BUF_CLEAR_TYPE_T clear_type) {
  if (clear_type == CLEAR_PERFRAME) {
    for (int i = FD_STT; i < MAX_STT; i++) {
      m_rBUF_INFO.stt[i].clear();
    }
    AE_LOG(AE_LOG_LV_2, "clear perframe m_rBUF_INFO address\n");
  } else {
    /* BUF_INFO: avoid using memset for shared_ptr */
    m_rBUF_INFO.last_stt_mag = 0;
    m_rBUF_INFO.last_stt_fid = 0;
    m_bIsAEStatReady = false;
    for (int i = LAST_STT; i < MAX_STT; i++) {
      m_rBUF_INFO.stt[i].clear();
    }
    m_rBUF_INFO.last_ai3a.clear();
    m_rBUF_INFO.sync_fov_stt.clear();
    AE_LOG(AE_LOG_LV_1, "clear all m_rBUF_INFO address\n");
  }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT AeMgr::sendBufferInfo(MINTPTR info_type, MINTPTR info_ptr) {
  switch (info_type) {
    case LAST_STT:
    case FOV_STT:
    case FD_STT:
    case SA_STT:
    case FS_STT: {
        std::lock_guard<std::mutex> autoLock(m_sync_update_stt);
        auto stt_out = reinterpret_cast<stt_output_ctrl::Value*>(info_ptr);
        if (stt_out != NULL) {
          const stt_output_info* stt_info =
              reinterpret_cast<const stt_output_info*>(stt_out->sp_vec->data());
          m_rBUF_INFO.stt[info_type].set(stt_out->sp_vec);  // set shared_ptr
          if (info_type == LAST_STT) {
            m_rBUF_INFO.last_stt_mag = stt_info->magic_num;
            m_rBUF_INFO.last_stt_fid = stt_info->driver_frame_id;
            m_bIsAEStatReady = (stt_info->ae_stat_info.is_stat_invalid) ?
              false : true;
          }
          if (m_rBUF_INFO.stt[info_type].data() != NULL) {
            AE_LOG(AE_LOG_LV_2, "[STT] info_type:%ld mag:%d raw:%p "
              "sp addr:%p use_count:%lld\n", info_type,
              m_rBUF_INFO.stt[info_type].data()->magic_num,
              m_rBUF_INFO.stt[info_type].data()->raw_stat,
              m_rBUF_INFO.stt[info_type].sp_vec.get(),
              m_rBUF_INFO.stt[info_type].sp_vec.use_count());
          } else {
            AE_LOG(AE_LOG_LV_2,
                   "[STT] m_rBUF_INFO.stt[info_type].data() is NULL\n");
          }
        } else {
          m_rBUF_INFO.stt[info_type].clear();  // clear shared_ptr
          if (info_type == LAST_STT) {
            m_rBUF_INFO.last_stt_mag = 0;
            m_rBUF_INFO.last_stt_fid = 0;
            m_bIsAEStatReady = false;
          }
          AE_LOG(AE_LOG_LV_2, "[STT] info_type:%lld info_ptr is NULL\n",
            info_type);
        }
      }
      break;
    case AI3A_DATA: {
        auto ai3a_out = reinterpret_cast<ai3a_output_ctrl::Value*>(info_ptr);
        if (ai3a_out != NULL) {
          m_rBUF_INFO.last_ai3a.set(ai3a_out->sp_vec);
          if (m_rBUF_INFO.last_ai3a.data() != NULL) {
            AE_LOG(AE_LOG_LV_2, "[AI3A_DATA] valid(sa/fs):%d/%d sp addr:%p "
              "use_count:%lld\n",
              m_rBUF_INFO.last_ai3a.data()->sa_output.sa_output_valid,
              m_rBUF_INFO.last_ai3a.data()->fs_output.fs_output_valid,
              m_rBUF_INFO.last_ai3a.sp_vec.get(),
              m_rBUF_INFO.last_ai3a.sp_vec.use_count());
          } else {
            AE_LOG(AE_LOG_LV_2,
                   "[AI3A_DATA] m_rBUF_INFO.last_ai3a.data() is NULL\n");
          }
        } else {
          m_rBUF_INFO.last_ai3a.clear();
          AE_LOG(AE_LOG_LV_2, "[AI3A_DATA] info_ptr is NULL\n");
        }
      }
      break;
    case TONE_DATA:
      break;
    default:
      AE_LOGE("not support info_type:%lld\n", info_type);
      break;
  }
  return S_AE_OK;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT AeMgr::sendAECtrl(EAECtrl_T eAECtrl, MINTPTR iArg1,
                          MINTPTR iArg2, MINTPTR iArg3,
                          MINTPTR iArg4) {
  MINT32 i4Ret = 0;
  switch (eAECtrl) {
    // --------------------------------- Get AE Info
    // ---------------------------------
    case EAECtrl_GetAAOLineByteSize:
      int32_t i4AAOLineByte;
      i4AAOLineByte =
          m_u4AAOWidth * (4 + 12 * AE_PARAM_AE_LINEAR_STAT_EN + 2 + 4);
      AE_LOG(AE_LOG_LV_3, "[EAECtrl_GetAAOLineByteSize] SensorDev:%d "
             "i4AAOLineByte:%d\n", m_eSensorDev, i4AAOLineByte);
      if (iArg1 != NULL)
        *(reinterpret_cast<MINT32*>(iArg1)) = i4AAOLineByte;
      if (iArg2 != NULL)
        *(reinterpret_cast<MINT32*>(iArg2)) = m_u4AAOWidth;
      if (iArg3 != NULL)
        *(reinterpret_cast<MINT32*>(iArg3)) = m_u4AAOHeight;
      break;
    case EAECtrl_GetFDMagicNO:
      *(reinterpret_cast<uint64_t*>(iArg1)) = m_eAEFDArea.fd_mag_num;
      break;
    case EAECtrl_GetDebugInfo:
      AE_LOG(AE_LOG_LV_3, "[EAECtrl_GetDebugInfo] \n");
      if (m_bEnableAE) {
        i4Ret = getAlgoDebugInfo();
      }
      break;
    case EAECtrl_GetSensorDeviceInfo:
      getSensorDeviceInfo(*reinterpret_cast<ae_device_info_unit*>(iArg1));
      break;
    case EAECtrl_GetSttStat:
      i4Ret = getSttStat(*reinterpret_cast<ae_sync_rt_stat*>(iArg1),
                         (MUINT32)iArg2, (MUINT32)iArg3);
      break;
    case EAECtrl_ClearSttStat:
      i4Ret = clearSttStat((MUINT32)iArg1);
      break;
    case EAECtrl_GetDualCamAEParams:
      i4Ret = getDualCamAEParams(*reinterpret_cast<DUALCAM_AE_PARAM_T*>(iArg1));
      break;
    case EAECtrl_GetInitSetting: {
      AEInitExpoSetting_T InitExpoSetting;
      InitExpoSetting.u4SensorMode = (MUINT32)iArg1;
      InitExpoSetting.u4AETargetMode =
          (MUINT32)iArg2;  // should receive new sensor/target mode here
      InitExpoSetting.i4ValidExpNum = iArg3;
      InitExpoSetting.u4Framerate = 0;  // should not update sensor
      InitExpoSetting.u4ScenarioId = (MUINT32)iArg1;
      InitExpoSetting.bIsBypassScenario = 0;
      InitExpoSetting.bIsContinuous = 1;
      InitExpoSetting.u4HDRMode =
          ((MUINT32)iArg1 == AE_MODE_MVHDR_TARGET ||
           (MUINT32)iArg1 == AE_MODE_4CELL_MVHDR_TARGET)
              ? MTRUE
              : MFALSE;
      i4Ret = getAEInitExpoSetting(InitExpoSetting);
      break;
    }
    case EAECtrl_GetPreconfigInfo:
      m_AEPreConfigInfo.ActWinXStart = 0;
      m_AEPreConfigInfo.ActWinXEnd = m_i4TgWidth - 1;
      m_AEPreConfigInfo.ActWinYStart = 0;
      m_AEPreConfigInfo.ActWinYEnd = m_i4TgHeight - 1;
      memcpy(reinterpret_cast<ae_pre_config_info*>(iArg1), &m_AEPreConfigInfo,
             sizeof(ae_pre_config_info));
      break;
    case EAECtrl_GetFastSwitchTransform:
      getFastSwitchTransform(reinterpret_cast<MVOID*>(iArg1),
        reinterpret_cast<MVOID*>(iArg2), reinterpret_cast<MVOID*>(iArg3),
        reinterpret_cast<dataForFST*>(iArg4));
      break;
    case EAECtrl_GetNeedHQCInfo:
      i4Ret = NeedHQC();
      break;
    // --------------------------------- Set AE Info
    // ---------------------------------
    case EAECtrl_SetSMBuffermode:
      if (m_bEnSWBuffMode != (MBOOL)iArg1) {
        AE_LOG(AE_LOG_LV_3,
               "[EAECtrl_SetSMBuffermode] Slow Motion AE Buffer Mode Enable "
               "%d -> %d , Sample = %d -> %d \n",
               m_bEnSWBuffMode, (MBOOL)iArg1, m_i4SMSubSamples, (MINT32)iArg2);
        m_bEnSWBuffMode = (MBOOL)iArg1;
        m_i4SMSubSamples = (MINT32)iArg2;
      }
      break;
    case EAECtrl_SetSWSubsamplemode:
      if ((MBOOL)iArg1 != m_i4SWSubSampleMode) {
        AE_LOG(AE_LOG_LV_3,
               "[EAECtrl_SetSWSubsamplemode] SW subsample Mode %d -> %d \n",
               m_i4SWSubSampleMode, (MBOOL)iArg1);
        m_i4SWSubSampleMode = (MBOOL)iArg1;
        m_bFPSChange = MTRUE;
      }
      break;
    case EAECtrl_SetSensorMode:
      AE_LOG(AE_LOG_LV_3, "sensorMode(%d) %d, %d", (MINT32)(iArg1),
             (MUINT32)(iArg2), (MUINT32)(iArg3));
      i4Ret = setSensorMode((MINT32)iArg1, (MUINT32)iArg2, (MUINT32)iArg3);
      break;
    case EAECtrl_SetPreviewParams:
      i4Ret = updatePreviewParams(
          reinterpret_cast<ae_exposure_setting_table*>(iArg1));
      break;
    case EAECtrl_SetDualCamAEParams:
      i4Ret =
          updateDualCamAEParams(*reinterpret_cast<DUALCAM_AE_PARAM_T*>(iArg1));
      break;
    case EAECtrl_SetSensorParams:
      i4Ret =
        updateAEManualSetting(*reinterpret_cast<AE_SENSOR_PARAM_T*>(iArg1));
      break;
    case EAECtrl_SetModuleLensID:
      break;
    case EAECtrl_EnableAE:
      if (m_bEnableAE != (MBOOL)iArg1) {
        m_bEnableAE = (MBOOL)iArg1;
        if (m_bEnableAE) {
          AE_LOG(AE_LOG_LV_1, "enableAE() \n");
        } else {
          AE_LOG(AE_LOG_LV_1, "disableAE()\n");
        }
      }
      break;
    case EAECtrl_IsDummyRequest:
      setIsDummyRequest((MBOOL)iArg1);
      break;
    case EAECtrl_SetFDenable:
      i4Ret = setFDenable((MBOOL)iArg1);
      break;
    case EAECtrl_SetAEMode:
      setAEMode((MUINT32)iArg1, MTRUE);
      m_bCCTEnable = (MBOOL)iArg2;
      AE_LOG(AE_LOG_LV_3, "[EAECtrl_SetAEMode] bCCTEnable:%d Aemode:%d \n",
             m_bCCTEnable, (MUINT32)iArg1);
      break;
    case EAECtrl_SetAEFrameRate:
      setAEMinMaxFrameRate((MINT32)iArg1, (MINT32)iArg2);
      AE_LOG(AE_LOG_LV_3, "[EAECtrl_SetAEFrameRate] min:%d max:%d \n",
             (MINT32)iArg1, (MINT32)iArg2);
      break;
    case EAECtrl_SetAEEVCompIndex:
      setAEEVCompIndex((MINT32)iArg1, (MFLOAT)iArg2);
      AE_LOG(AE_LOG_LV_3, "[EAECtrl_SetAEFrameRate] EV index:%d step:%f \n",
             (MINT32)iArg1, (MFLOAT)iArg2);
      break;
    case EAECtrl_SetFDSkipCalAE:
      if (m_bFDSkipCalAE != (MBOOL)iArg1) {
        AE_LOG(AE_LOG_LV_3,
               "[EAECtrl_SetFDSkipCalAE] SensorDev:%d m_bFDSkipCalAE:%d->%d\n",
               m_eSensorDev, m_bFDSkipCalAE, (MBOOL)iArg1);
        m_bFDSkipCalAE = (MBOOL)iArg1;
      }
      break;
    case EAECtrl_SetAESkipCalcMechanism:
      setAESkipCalcMechanism((AE_SKIP_CALC_TYPE)iArg1, (MUINT8)iArg2);
      break;
    case EAECtrl_EnableSuperNightShot:  // iArg1: enable; iArg2: AeCustParam
      AE_LOG(AE_LOG_LV_2,
             "[EAECtrl_EnableSuperNightShot] SensorDev:%d "
             "m_bSuperNightShotMode:%d->%d\n",
             m_eSensorDev, m_bSuperNightShotMode, (MBOOL)iArg1);
      m_bSuperNightShotMode = (MBOOL)iArg1;
      if (m_bSuperNightShotMode &&
          reinterpret_cast<AE_Cust_Param2_T*>(iArg2) != NULL) {
        memcpy(&m_AeCustParam,
               reinterpret_cast<AE_Cust_Param2_T*>(iArg2),
               sizeof(AE_Cust_Param2_T));
        AE_LOG(AE_LOG_LV_2, "[EAECtrl_EnableSuperNightShot] -\n");
      }
      break;
    case EAECtrl_SetAFMetaInfo2AE: {
      AE_STATIC_PARAM rAFMetainfo;
      rAFMetainfo = *reinterpret_cast<AE_STATIC_PARAM*>(iArg1);
      MUINT32 u4Fno = 0, u4FocaLength = 0;
      u4Fno = (MUINT32)(100 * rAFMetainfo.fFNum);
      u4FocaLength = (MUINT32)(100 * rAFMetainfo.fFocalLength);
      if ((u4FocaLength != m_rAeHwCfgCurrent.focus_length_x100) ||
          (u4Fno != m_rAeHwCfgCurrent.lens_fno_x100)) {
        AE_LOG(AE_LOG_LV_3,
               "[EAECtrl_SetAFMetaInfo2AE] FocusLength:%.3f->%d Fno:%.3f->%d",
               rAFMetainfo.fFocalLength, u4FocaLength, rAFMetainfo.fFNum,
               u4Fno);
        m_rAeHwCfgCurrent.focus_length_x100 = u4FocaLength;
        m_rAeHwCfgCurrent.lens_fno_x100 = u4Fno;
      }
      break;
    }
    case EAECtrl_SetAOVModeEnable:
      m_bIsAOVModeEnable = (MBOOL)iArg1;
      break;
    case EAECtrl_SetAiShutterEnable:
      i4Ret = setAiShutterEnable(((MBOOL)iArg1 & m_bAdbEnAiShutter));
      AE_LOG(AE_LOG_LV_1,
             "[EAECtrl_SetAiShutterEnable] enAiShutter: %d,"
             "m_bAdbEnAiShutter: %d\n", (MBOOL)iArg1, m_bAdbEnAiShutter);
      break;
    case EAECtrl_SetMeResult:
      i4Ret = updateAISMEInfo(*reinterpret_cast<strAiShutterMeInfo*>(iArg1));
      break;
    case EAECtrl_SetGyroMVResult:
      memcpy(&m_sAiShutterGyroInfo,
        reinterpret_cast<strAiShutterGyroInfo*>(iArg1),
        sizeof(strAiShutterGyroInfo));
      break;
    case EAECtrl_NotifyFlickerDetection: {
      bool AISFlickerModeChange = (m_u4AiShutterFlickerMode != (MUINT32)iArg1);
      bool vHDRFlickerModeChange = (m_u4vHDRFlickerMode != (MUINT32)iArg2);
      AE_LOG(AE_LOG_LV_2 && (AISFlickerModeChange || vHDRFlickerModeChange),
            "[EAECtrl_NotifyFlickerDetection] m_bFlickerEnabled: %d "
            "m_u4AiShutterMode: %d -> %d m_u4vHDRFlickerMode: %d -> %d\n",
            (MBOOL)iArg3,
            m_u4AiShutterFlickerMode, (MUINT32)iArg1,
            m_u4vHDRFlickerMode, (MUINT32)iArg2);
      if (m_pIAiShutterCalc) {
        MUINT32 u4AiShutterFlickerMode = (MUINT32)iArg1;
        m_pIAiShutterCalc->ctrl(AI_SHUTTER_CTRL_NOTIFY_FLICKER,
            reinterpret_cast<void*>(&u4AiShutterFlickerMode), NULL);
        m_u4AiShutterFlickerMode = u4AiShutterFlickerMode;
        m_bFlickerEnabled = (MBOOL)iArg3;
      }
      if (m_u4vHDRFlickerMode != (MUINT32)iArg2) {
          m_u4vHDRFlickerMode = (MUINT32)iArg2;
      }
      break;
    }
    case EAECtrl_UpdateOtInfo: {
      memcpy(&m_sAiShutterOtInfo, reinterpret_cast<strAiShutterOtInfo*>(iArg1),
        sizeof(strAiShutterOtInfo));
      if (m_sAiShutterOtInfo.bValidOT) {
        m_sAiShutterOtInfo.i4FullWidth = m_i4TgWidth;
        m_sAiShutterOtInfo.i4FullHeight = m_i4TgHeight;
        AE_LOG(AE_LOG_LV_3,
               "[EAECtrl_UpdateOtInfo] mag: %d, ot_box: %d/%d/%d/%d(%f)",
               m_sAiShutterOtInfo.i4FrameNum,
               m_sAiShutterOtInfo.i4TrackingBox[0],
               m_sAiShutterOtInfo.i4TrackingBox[1],
               m_sAiShutterOtInfo.i4TrackingBox[2],
               m_sAiShutterOtInfo.i4TrackingBox[3],
               m_sAiShutterOtInfo.fTrustValue);
      }
      break;
    }
    case EAECtrl_updateSensorDelayInfo:
      i4Ret = updateSensorDelayInfo(reinterpret_cast<MINT32*>(iArg1),
                                    reinterpret_cast<MINT32*>(iArg2),
                                    reinterpret_cast<MINT32*>(iArg3));
      break;
    case EAECtrl_SetSensorInfo: {
      setSensorInfo(reinterpret_cast<MVOID*>(iArg1),
          reinterpret_cast<MVOID*>(iArg2), reinterpret_cast<MVOID*>(iArg3));
      break;
    }
    case EAECtrl_PrepareCaptureParams: {
      prepareCapParams(reinterpret_cast<ae_exposure_setting_table*>(iArg1));
      break;
    }
    case EAECtrl_SetParamKey:
      UpdateMappingKey(reinterpret_cast<const MVOID*>(iArg1), MTRUE);
      break;
    case EAECtrl_SetCustomerDBPath: {
      const char* db_path = reinterpret_cast<const char*>(iArg1);
      if (db_path == NULL) {
       AE_LOGE("Customer DB Path is NULL!");
      } else {
       m_pCustomDBPath = reinterpret_cast<const char*>(iArg1);
      }
      break;
    }
    case EAECtrl_SetAWBPreConfigInfo: {
      awb_pre_config_info* awb_info =
        reinterpret_cast<awb_pre_config_info*>(iArg1);
      m_u4AAOWidth = awb_info->window_num_x;
      m_u4AAOHeight = awb_info->window_num_y;
      AE_LOG(AE_LOG_LV_3, "[EAECtrl_SetAWBPreConfigInfo] width:%d height:%d\n",
             m_u4AAOWidth, m_u4AAOHeight);
      break;
    }
    case EAECtrl_SetFlashSpeedUpEV:
      if (m_rAEResetIndexSetting.i4ResetEvIndex_x1000 != (MUINT32)iArg1) {
        AE_LOG(AE_LOG_LV_2, "[EAECtrl_SetFlashSpeedUpEV] EV %d -> %d\n",
               m_rAEResetIndexSetting.i4ResetEvIndex_x1000, (MUINT32)iArg1);
        m_rAEResetIndexSetting.bNeedResetIndex = MTRUE;
        m_rAEResetIndexSetting.i4ResetEvIndex_x1000 = (MUINT32)iArg1;
        m_rAEResetIndexSetting.i4ResetEvComp = 0;
      }
      break;
    case EAECtrl_SetNDDandODT:
      memcpy(&m_strNDD_ODT_INFO, reinterpret_cast<AE_NDD_ODT_INFO*>(iArg1),
       sizeof(AE_NDD_ODT_INFO));
      break;
  }
  return i4Ret;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MBOOL AeMgr::IsManualPlineEnable(LIB3A_AE_SCENE_T eAEScene,
                                 MUINT32 u4AEISOSpeedMode,
                                 MUINT32 u4AEISOSpeed,
                                 MUINT64 u8AEShutter) {
  MBOOL IsManual = MFALSE;

  if ((u4AEISOSpeed > 0) || (u4AEISOSpeedMode > 0) || (u8AEShutter > 0)) {
    IsManual = MTRUE;
  } else if (eAEScene == LIB3A_AE_SCENE_FIREWORKS) {
    IsManual = MTRUE;
  }

  return IsManual;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT AeMgr::setAEParams(const ae_input_info& ae_param) {
  MINT32 i4Ret = 0;
  auto rNewParam = ae_param.rAEParam;
  // Reset m_rAEResetIndexSetting to prevent control from previous frame
  memset(&m_rAEResetIndexSetting, 0, sizeof(AE_RESET_INDEX_SETTING));
  m_i4Sync2AMode = ae_param.i4Sync2AMode;
  m_i4MasterCamIdx = ae_param.i4MasterCamIdx;
  m_i4SubsampleSync = ae_param.i4Subsample_Sync;
  setRequestNum(ae_param.i4RequestNum);
  setAWBGainInfo(&ae_param.awb_pregain2);
  setFDenable(ae_param.fd_enable);
  // if 1. FD enable, first time FD ready, or
  //    2. FD not enable, trigger AE calculation
  if ((!ae_param.fd_enable || ae_param.bIsFDReady) && m_bFDSkipCalAE) {
    m_bFDSkipCalAE = MFALSE;
    AE_LOG(AE_LOG_LV_1, "m_bFDSkipCalAE:1->0. fd_enable:%d fd_ready:%d\n",
           ae_param.fd_enable, ae_param.bIsFDReady);
  }
  if (ae_param.bIsFDReady)
    setFDInfo(&ae_param.prFaces, m_i4TgWidth, m_i4TgHeight,
              ae_param.i8FaceDecTime);

  // flicker related
  m_i4FlickerScoreActive = ae_param.i4FlickerScoreActive;
  m_i4Flicker50HzScore = ae_param.i4FlickerScore50;
  m_i4Flicker60HzScore = ae_param.i4FlickerScore60;

  /* SetAFResult2AE */
  m_u4IsAFSearching = ae_param.cafSearchIng;
  m_u4AfEvDiff_x1000 = ae_param.cafReqDiffEv_x1000;

  UpdateMappingKey(reinterpret_cast<const MVOID*>(&ae_param.m_rMappingInfo));

  // AE mode off relative control (manual setting/priority mode)
  MBOOL bIsShutterISOPriority = MFALSE;
  if (rNewParam.u4AeMode == LIB3A_AE_MODE_OFF) {
    if (ae_param.i8ExposureTime < 1 || ae_param.i4Sensitivity < 1) {
      bIsShutterISOPriority = MTRUE;
    } else {
      AE_SENSOR_PARAM_T strSensorParams;
      strSensorParams.u4Sensitivity = ae_param.i4Sensitivity;
      strSensorParams.u8ExposureTime = ae_param.i8ExposureTime;
      strSensorParams.u8FrameDuration = ae_param.i8FrameDuration;
      updateAEManualSetting(strSensorParams);
    }
  }
  setAEPriorityParam(bIsShutterISOPriority,
                     ae_param.i8ExposureTime,
                     ae_param.i4Sensitivity);
  if (!bIsShutterISOPriority)
    setAEISOSpeed(rNewParam.i4IsoSpeedMode);

  AE_LOG(AE_LOG_LV_2,
         "SensorDev:%d Req:%d i4MinFps:%d i4MaxFps:%d u4AeMeterMode:%d "
         "i4RotateDegree:%d i4IsoSpeedMode:%d rMeteringAreas Cnt:%d Left:%d "
         "Top:%d Right:%d Bottom:%d Weight:%d bIsAELock:%d i4ExpIndex:%d "
         "fExpCompStep:%f u4AeMode:%d "
         "u4CamMode:%d u4ShotMode:%d u4SceneMode:%d "
         "bBlackLvlLock:%d u4ZoomXOffset:%d u4ZoomYOffset:%d"
         "u4ZoomWidth:%d u4ZoomHeight:%d i4ZoomRatio:%d "
         "u1HdrMode:%d MStreamHDRMode:%d i4ConvergenceSpeed:%d "
         "i4AE_custom_metering_table_mode:%d i4AE_clusive_roi_mode:%d "
         "i4Sync2AMode:%d i4MasterCamIdx:%d SubsampleSync:%d\n",
         m_eSensorDev, ae_param.i4RequestNum, rNewParam.i4MinFps,
         rNewParam.i4MaxFps, rNewParam.u4AeMeterMode, rNewParam.i4RotateDegree,
         rNewParam.i4IsoSpeedMode, rNewParam.rMeteringAreas.u4Count,
         rNewParam.rMeteringAreas.rAreas[0].i4Left,
         rNewParam.rMeteringAreas.rAreas[0].i4Top,
         rNewParam.rMeteringAreas.rAreas[0].i4Right,
         rNewParam.rMeteringAreas.rAreas[0].i4Bottom,
         rNewParam.rMeteringAreas.rAreas[0].i4Weight, rNewParam.bIsAELock,
         rNewParam.i4ExpIndex, rNewParam.fExpCompStep, rNewParam.u4AeMode,
         rNewParam.u4CamMode, rNewParam.u4ShotMode, rNewParam.u4SceneMode,
         rNewParam.bBlackLvlLock,
         rNewParam.u4ZoomXOffset, rNewParam.u4ZoomYOffset,
         rNewParam.u4ZoomWidth, rNewParam.u4ZoomHeight, rNewParam.i4ZoomRatio,
         rNewParam.u1HdrMode, rNewParam.i4MStreamHDRMode,
         rNewParam.i4ConvergenceSpeed,
         rNewParam.i4AE_custom_metering_table_mode,
         rNewParam.i4AE_clusive_roi_mode, m_i4Sync2AMode, m_i4MasterCamIdx,
         m_i4SubsampleSync);

  if ((rNewParam.i4MStreamHDRMode != m_i4MStreamHDRMode)) {
    AE_LOG(AE_LOG_LV_3, "MStreamHDRMode:%d->%d\n", m_i4MStreamHDRMode,
           rNewParam.i4MStreamHDRMode);
    m_i4MStreamHDRMode = rNewParam.i4MStreamHDRMode;
  }
  m_i4ExposureMode = rNewParam.vAEExpMode;
  if (m_rIRIspMode != ae_param.ir_isp_mode) {
    m_bIsIRStatusChange = MTRUE;
    m_rIRIspMode = ae_param.ir_isp_mode;
    AE_LOG(AE_LOG_LV_2, "m_rIRIspMode:%d->%d \n", m_rIRIspMode,
           ae_param.ir_isp_mode);
  }
  m_bExtSetConverge = ae_param.ext_set_converge;
  m_u4IrisState = ae_param.iris_status;
  m_u4IrisCurrentPos = ae_param.iris_current_pos;
  m_i4AWBcct = ae_param.awb_cct;
  m_u4UpdateAEInfoFrom = 0;
  for (int i = 0; i < 9; i++) {
     m_i4CCM[i] = ae_param.i4CCM[i];
  }
  m_u1EnAisZsl = ae_param.u1EnAisZsl;

  /* update Gyro Info */
  if (ae_param.gyro_valid && ae_param.gyro_time_stamp) {
    m_i4GyroInfo[0] = ae_param.gyro_value[0] * SENSOR_GYRO_SCALE;
    m_i4GyroInfo[1] = ae_param.gyro_value[1] * SENSOR_GYRO_SCALE;
    m_i4GyroInfo[2] = ae_param.gyro_value[2] * SENSOR_GYRO_SCALE;
    AE_LOG(AE_LOG_LV_3, "m_i4GyroInfo0/1/2:%d/%d/%d\n", m_i4GyroInfo[0],
             m_i4GyroInfo[1], m_i4GyroInfo[2]);
  } else {
    AE_LOG(AE_LOG_LV_3, "gyro data invaid:%d timestamp:%llu\n",
             ae_param.gyro_valid, ae_param.gyro_time_stamp);
  }
  /* update Acceleration Info */
  if (ae_param.acce_valid && ae_param.acce_time_stamp) {
    m_i4AcceInfo[0] = ae_param.acce_value[0] * SENSOR_ACCE_SCALE;
    m_i4AcceInfo[1] = ae_param.acce_value[1] * SENSOR_ACCE_SCALE;
    m_i4AcceInfo[2] = ae_param.acce_value[2] * SENSOR_ACCE_SCALE;
    AE_LOG(AE_LOG_LV_3, "m_i4AcceInfo 0/1/2 = %d/%d/%d \n",
           m_i4AcceInfo[0], m_i4AcceInfo[1], m_i4AcceInfo[2]);
  } else {
    AE_LOG(AE_LOG_LV_3, "gyro data invaid:%d timestamp:%llu\n",
             ae_param.gyro_valid, ae_param.gyro_time_stamp);
  }
  /* update light info */
  if (ae_param.light_valid && ae_param.light_time_stamp) {
    if (ae_param.light_value == 0) {
      m_i4LightInfo = 0;  // (0+3)*10
    } else {
      m_i4LightInfo =
        (static_cast<double>(log(ae_param.light_value)) / log(2) + 3) * 10;
    }
    AE_LOG(AE_LOG_LV_2, "m_i4LightInfo:%d log:%f light:%f\n", m_i4LightInfo,
           log(ae_param.light_value), ae_param.light_value);
  } else {
    AE_LOG(AE_LOG_LV_3, "Light InValid! lightDaVd:%d timestamp:%lld \n",
           ae_param.light_valid, ae_param.light_time_stamp);
  }

  i4Ret = SetAETargetMode(rNewParam.eAETargetMode, rNewParam.i4ValidExpNum) |
          SetNextAETargetMode(rNewParam.eAETargetModeNext,
                              rNewParam.i4ValidExpNumNext) |
          setAEMinMaxFrameRate(rNewParam.i4MinFps, rNewParam.i4MaxFps) |
          setAEMeteringMode(rNewParam.u4AeMeterMode) |
          setAERotateDegree(rNewParam.i4RotateDegree) |
          setAEMeteringArea(&rNewParam.rMeteringAreas) |
          setAELock(rNewParam.bIsAELock, APAELOCK) |
          setAEEVCompIndex(rNewParam.i4ExpIndex, rNewParam.fExpCompStep) |
          setAEMode(rNewParam.u4AeMode) |
          setFlickerFrequency(rNewParam.u4FlickerFrequency) |
          setSceneMode(rNewParam.u4SceneMode) |
          setSensorMode(rNewParam.eSensorMode, rNewParam.tg_width,
                                  rNewParam.tg_height) |
          SetSeamlessMode(rNewParam.bIsSeamless) |
          bBlackLevelLock(rNewParam.bBlackLvlLock) |
          setZoomInfo(rNewParam.u4ZoomXOffset, rNewParam.u4ZoomYOffset,
                      rNewParam.u4ZoomWidth, rNewParam.u4ZoomHeight,
                      rNewParam.i4ZoomRatio) |
          setAEHDRMode(rNewParam.u1HdrMode) |
          setAEConvergenceSpeed(rNewParam.i4ConvergenceSpeed) |
          setAEMeteringTable(rNewParam.i4AE_custom_metering_table_mode,
                             rNewParam.ae_custom_metering_table) |
          setAEClusiveRoi(rNewParam.i4AE_clusive_roi_mode,
                          rNewParam.ae_clusive_roi);

  IsAESync();
  IsManualAE();

  prepareCheckPline(rNewParam.bIsSeamless);
  if (rNewParam.bIsSeamless) {
    // update hist. cfg here in case of seamless switch
    gethistcfg();
  }

  return i4Ret;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MBOOL AeMgr::dumpBuf(char* fileName,
                     char* folderName,
                     const void* pBuf,
                     MUINT32 u4Size) {
  FILE* fp = fopen(fileName, "w");
  MINT32 ret1 = 1, ret2 = 1;
  if (NULL == fp) {
    AE_LOGE("fail to open file to save img: %s", fileName);
    MINT32 err = mkdir(folderName, S_IRWXU | S_IRWXG | S_IRWXO);
    AE_LOGE("err = %d", err);
    return MFALSE;
  } else {
    if (pBuf == NULL) {
      AE_LOGE("the desired dump buffer is NULL\n");
      ret2 = (fclose(fp) == 0) ? MTRUE : MFALSE;
      if (!ret2)
        AE_LOGE("close fp failed\n");
      return MFALSE;
    } else {
      ret1 =
          (fwrite(reinterpret_cast<const void*>(pBuf), 1, u4Size, fp) == u4Size)
              ? MTRUE
              : MFALSE;
      ret2 = (fclose(fp) == 0) ? MTRUE : MFALSE;
      return (ret1 && ret2);
    }
  }
}

MRESULT AeMgr::setAEStatPtr(MVOID* pAEStatBuf) {
  // clear stat output at first getting timing
  m_pAAOStatBuf = NULL;
  m_pAAHOStatBuf1 = NULL;
  m_pAAHOStatBuf2 = NULL;
  m_pAAHOStatBuf3 = NULL;

  AE_STAT_PTR_INPUT* stat_ptr_input =
      reinterpret_cast<AE_STAT_PTR_INPUT*>(pAEStatBuf);
  m_pAAOStatBuf = reinterpret_cast<const MVOID*>(stat_ptr_input->pAAOAddr);
  m_pAAHOStatBuf1 = reinterpret_cast<const MVOID*>(stat_ptr_input->pAAHOAddr1);
  m_pAAHOStatBuf2 = reinterpret_cast<const MVOID*>(stat_ptr_input->pAAHOAddr2);
  m_pAAHOStatBuf3 = reinterpret_cast<const MVOID*>(stat_ptr_input->pAAHOAddr3);
  MUINT32 u4HwMagicNum = stat_ptr_input->u4HwMagicNum;

  // dump aao data for debug
  if (m_bAAODumpEnable) {
    static MUINT32 count = 0;
    char fileName[FILE_NAME_SIZE];
    char folderName[FILE_NAME_SIZE];

    strncpy(folderName, "/data/vendor/camera_dump/aao", FILE_NAME_SIZE);
    if (snprintf(fileName, sizeof(fileName),
                 "/data/vendor/camera_dump/aao/aao_%d_%d_%d.raw", m_i4SensorIdx,
                 u4HwMagicNum, count)) {
      if (dumpBuf(fileName, folderName, m_pAAOStatBuf,
                  stat_ptr_input->u4AAOBufSize)) {
        AE_LOG(AE_LOG_LV_1, "%s\n", fileName);
      }
    } else {
      AE_LOG(AE_LOG_LV_1, "snprintf error\n");
    }
    if (snprintf(fileName, sizeof(fileName),
                 "/data/vendor/camera_dump/aao/aaho_%d_%d_%d.raw",
                 m_i4SensorIdx, u4HwMagicNum, count++)) {
      if (dumpBuf(fileName, folderName, m_pAAHOStatBuf1,
                  stat_ptr_input->u4AAHOBufSize)) {
        AE_LOG(AE_LOG_LV_1, "%s\n", fileName);
      }
    } else {
      AE_LOG(AE_LOG_LV_1, "snprintf error\n");
    }
  }

  AE_LOG(AE_LOG_LV_2,
         "Dev:%d Mag(stt/stt_mgr):%d/%d AAOAddr:%p AAHOAddr(1/2/3):%p/%p/%p "
         "size:%d/%d\n",
         m_eSensorDev, stat_ptr_input->u4HwMagicNum, m_rBUF_INFO.last_stt_mag,
         m_pAAOStatBuf, m_pAAHOStatBuf1, m_pAAHOStatBuf2, m_pAAHOStatBuf3,
         stat_ptr_input->u4AAOBufSize, stat_ptr_input->u4AAHOBufSize);

  return S_AE_OK;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// Get/Set Control
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/* set sensor mode */
MBOOL AeMgr::setSensorMode(MINT32 i4NewSensorMode,
                           MUINT32 width,
                           MUINT32 height) {
  AE_LOG(AE_LOG_LV_2, "m_eSensorMode:%d->%d tg(width/height):%d/%d->%d/%d\n",
         m_eSensorMode, i4NewSensorMode, m_i4TgWidth, m_i4TgHeight, width,
         height);
  m_i4TgWidth = width;
  m_i4TgHeight = height;

  if (m_eSensorMode != i4NewSensorMode) {
    // +++ todo: still need or not?
    if (m_pAEMapPlineTable != NULL) {
      switchSensorModeMaxBVSensitivityDiff(i4NewSensorMode, m_eSensorMode,
                                           m_i4DeltaSensitivityIdx,
                                           m_i4DeltaBVIdx);
    }
    // ---
    m_eSensorMode = i4NewSensorMode;
    m_bRequestMetaChange = MTRUE;
  }
  return MTRUE;
}

/* set AE Target mode */
MRESULT AeMgr::SetAETargetMode(eAETargetMODE eAETargetMode,
                               MINT32 i4ValidExpNum) {
  // +++ todo: add vhdr ctrl (mstream/stagger)
  if (m_eAETargetMode != eAETargetMode || m_i4ValidExpNum != i4ValidExpNum) {
    AE_LOG(AE_LOG_LV_2, "SensorDev:%d TargetMode:%d->%d ValidExpNum:%d->%d \n",
           m_eSensorDev, m_eAETargetMode, eAETargetMode, m_i4ValidExpNum,
           i4ValidExpNum);
    m_eAETargetMode = eAETargetMode;
    if (m_i4ValidExpNum != i4ValidExpNum) {
      m_bValidExpNumChange = MTRUE;
    }
    m_i4ValidExpNum = i4ValidExpNum;
    m_bRequestMetaChange = MTRUE;  // to update AETargetMode for Algo
    m_bDeviceInfoChange = MTRUE;  // to update ValidExpNum for Algo
  }
  // ---
  return S_AE_OK;
}

/* set next AE Target mode, for stagger */
MRESULT AeMgr::SetNextAETargetMode(eAETargetMODE eAETargetMode_next,
                                   MINT32 i4ValidExpNum_next) {
  if (m_eAETargetMode_next != eAETargetMode_next ||
      m_i4ValidExpNum_next != i4ValidExpNum_next) {
    AE_LOG(AE_LOG_LV_1,
           "SensorDev:%d TargetMode_next:%d->%d "
           "ValidExpNum_next:%d->%d\n",
           m_eSensorDev, m_eAETargetMode_next, eAETargetMode_next,
           m_i4ValidExpNum_next, i4ValidExpNum_next);

    m_eAETargetMode_next = eAETargetMode_next;
    m_i4ValidExpNum_next = i4ValidExpNum_next;

    m_bNextAETargetModeChange = MTRUE;
  }
  return S_AE_OK;
}

/* set Seamless mode */
MRESULT AeMgr::SetSeamlessMode(MBOOL bIsSeamless) {
  if (m_bPrevIsSeamless) {
    setAESkipCalcMechanism(E_SKIP_CALC, 0);
    m_bPrevIsSeamless = MFALSE;
    AE_LOG(AE_LOG_LV_2, "next frame after seamless, skip ae calculation\n");
  }
  if (bIsSeamless == MTRUE) {
      setAESkipCalcMechanism(E_SKIP_SYNC, 1);
      m_bPrevIsSeamless = bIsSeamless;
  }
  return S_AE_OK;
}

MRESULT AeMgr::setIsDummyRequest(MBOOL bIsDummyRequest) {
  m_bIsDummyRequest = bIsDummyRequest;
  return S_AE_OK;
}

/* set AE mode */
MRESULT AeMgr::setAEMode(MUINT32 u4NewAEMode, MBOOL isForce) {
  MUINT32 eNewAEMode = u4NewAEMode;
  LIB3A_AE_MODE_T eAEMode = m_eAEMode;
  AE_CONTROL_STATE_T eAEState = m_eAEState;

  if ((m_bCCTEnable == MTRUE) && (isForce == MFALSE)) {
    AE_LOG(AE_LOG_LV_2, "Skip AE MODE setting u4NewAEMode:%d\n", u4NewAEMode);
    return S_AE_OK;
  }

  // +++ todo: move AEMode with shutterISOpriority to AEMgrAdapt
  if (m_bShutterISOPriorityMode && eNewAEMode == LIB3A_AE_MODE_OFF) {
    eNewAEMode = LIB3A_AE_MODE_ON;
    AE_LOG(AE_LOG_LV_2, "shutter-ISO priority mode, force set AE_MODE_ON\n");
  }
  // ---

  if ((MINT32)eNewAEMode != (MINT32)m_eAEMode) {
    if (m_eAEMode == LIB3A_AE_MODE_OFF) {  // AE mode off -> on
      m_bSkipAiShutterCalc = MTRUE;  // skip AI-Shutter calculation once, since
                                     // motion data is invalid
    }
    eAEMode = (LIB3A_AE_MODE_T) eNewAEMode;
    switch (eNewAEMode) {
      case LIB3A_AE_MODE_OFF:
        eAEState = AE_STATE_INACTIVE;
        AE_LOG(AE_LOG_LV_2, "AE_MODE_OFF\n");
        break;
      case LIB3A_AE_MODE_ON:
        eAEState = AE_STATE_SEARCHING;
        break;
      case LIB3A_AE_MODE_ON_AUTO_FLASH:
        break;
      case LIB3A_AE_MODE_ON_ALWAYS_FLASH:
        break;
      case LIB3A_AE_MODE_ON_AUTO_FLASH_REDEYE:
        break;
      case LIB3A_AE_MODE_ON_EXTERNAL_FLASH:
        eAEState = AE_STATE_SEARCHING;
        break;
      default:
        AE_LOGW("Unsupport AE mode\n");
        break;
    }

    AE_LOG(AE_LOG_LV_2,
           "NewAEMode:%d m_eAEMode:%d->%d AEState:%d->%d bCCTEnable:%d "
           "isForce:%d\n",
           u4NewAEMode, m_eAEMode, eAEMode, m_eAEState, eAEState, m_bCCTEnable,
           isForce);
    m_eAEMode = eAEMode;
    m_eAEState = eAEState;
  }

  return S_AE_OK;
}

/* set AE lock */
MRESULT AeMgr::setAELock(MBOOL bAELock, AE_LOCK_TYPE_T i4AELockType) {
  if (i4AELockType == APAELOCK && m_bAPAELock != bAELock) {
    // APAELock
    AE_LOG(AE_LOG_LV_2, "m_bAPAELock:%d->%d\n", m_bAPAELock, bAELock);
    m_bAPAELock = bAELock;
    // if (m_bAPAELock) {
    //  prepareCapParams();
    // }
  }

  if (m_bAPAELock == MFALSE) {
    // AE unlock
    m_bAELock = MFALSE;
  } else {
    // AE lock
    m_bAELock = MTRUE;
  }
  return S_AE_OK;
}

/* set AE EVComp index */
MRESULT AeMgr::setAEEVCompIndex(MINT32 i4NewEVIndex, MFLOAT fStep) {
  MINT32 i4EVValue;

  if (m_i4EVCompIndex != i4NewEVIndex) {
    m_i4EVCompIndex = i4NewEVIndex;
    m_fEVCompStep = fStep;
    i4EVValue = (MINT32)(1000 * m_fEVCompStep * i4NewEVIndex);
    // eEVcomp = getEVCompensateIndex(i4EVValue);
    m_eAPEVcomp = i4EVValue;
    if (m_bAPAELock) {
      m_eAEState = AE_STATE_LOCKED;
    }

    AE_LOG(AE_LOG_LV_2,
           "m_i4EVCompIndex:%d EVComp:%d fEVCompStep:%f m_bAELock:%d\n",
           m_i4EVCompIndex, m_eAPEVcomp, m_fEVCompStep, m_bAELock);
  }
  return S_AE_OK;
}

/* set min/max fps */
MRESULT AeMgr::setAEMinMaxFrameRate(MINT32 i4NewAEMinFps,
                                    MINT32 i4NewAEMaxFps) {
  MINT32 i4NewMinFPS, i4NewMaxFPS, i4SensorMaxFPS;
  i4NewMinFPS = i4NewAEMinFps / 100;
  i4NewMaxFPS = i4NewAEMaxFps / 100;
  i4SensorMaxFPS = m_rAeHwCfgCurrent.max_frame_x10;
  AE_LOG(AE_LOG_LV_2,
         "SensorMaxFPS:%d NewFPS(Min/Max):%d/%d CurFPS(Min/Max):%d/%d\n",
         i4SensorMaxFPS, i4NewMinFPS, i4NewMaxFPS, m_i4AEMinFps, m_i4AEMaxFps);

  if (i4SensorMaxFPS != 0 && i4NewMaxFPS > i4SensorMaxFPS) {
    AE_LOG(AE_LOG_LV_2, "[Clipping] i4NewMaxFPS:%d->%d\n", i4NewMaxFPS,
           i4SensorMaxFPS);
    i4NewMaxFPS = i4SensorMaxFPS;
  }

  if ((i4NewMinFPS <= 0) ||
      (i4NewMaxFPS > LIB3A_AE_FRAMERATE_MODE_MAX)) {
    AE_LOGW("Unsupport AE frame rate range:%d~%d\n", i4NewMinFPS, i4NewMaxFPS);
    return S_AE_OK;
  } else if (i4NewMinFPS > i4NewMaxFPS) {
    AE_LOG(AE_LOG_LV_2, "[Clipping] i4NewMinFPS:%d->%d\n", i4NewMinFPS,
           i4NewMaxFPS);
    i4NewMinFPS = i4NewMaxFPS;
  }

  if ((m_i4AEMinFps != i4NewMinFPS) || (m_i4AEMaxFps != i4NewMaxFPS)) {
    m_bFPSChange = (m_i4AEMinFps != i4NewMinFPS) ? MTRUE : MFALSE;
    // regen Pline when minfps is changed
    m_u4PlineMappingChangeBy |= AE_PLINE_CHANGE_BY_DBKEY |
                                AE_PLINE_CHANGE_BY_MANUAL;
    m_i4AEMinFps = i4NewMinFPS;
    m_i4AEMaxFps = i4NewMaxFPS;
    AE_LOG(AE_LOG_LV_2,
           "m_i4AEMinFps:%d m_i4AEMaxFps:%d m_i4MStreamHDRMode:%d\n",
           m_i4AEMinFps, m_i4AEMaxFps, m_i4MStreamHDRMode);
  }
  return S_AE_OK;
}

/* set request number */
MRESULT AeMgr::setRequestNum(MUINT32 u4ReqNum) {
  AE_LOG(AE_LOG_LV_2, "SensorDev:%d m_u4RequestNum:%d->%d\n", m_eSensorDev,
         m_u4RequestNum, u4ReqNum);
  m_u4RequestNum = u4ReqNum;
  return S_AE_OK;
}

/* set zoom win/ratio info */
MRESULT AeMgr::setZoomInfo(MUINT32 u4XOffset,
                           MUINT32 u4YOffset,
                           MUINT32 u4Width,
                           MUINT32 u4Height,
                           MINT32 i4ZoomRatio) {
  if (m_i4ZoomRatio != i4ZoomRatio) {
    AE_LOG(AE_LOG_LV_2, "ZoomRatio:%d->%d\n", m_i4ZoomRatio, i4ZoomRatio);
    m_i4ZoomRatio = i4ZoomRatio;
  }

  // +++ todo: check range
  if (((u4XOffset <= 8192) &&
       (u4YOffset <= 8192) &&
       (u4Width <= 16384 && u4Width > 0) &&
       (u4Height <= 16384 && u4Height > 0)) ||
      (m_i4SensorIdx != m_i4MasterCamIdx)) {
    if ((m_eZoomWinInfo.u4XOffset != u4XOffset) ||
        (m_eZoomWinInfo.u4XWidth != u4Width) ||
        (m_eZoomWinInfo.u4YOffset != u4YOffset) ||
        (m_eZoomWinInfo.u4YHeight != u4Height)) {
      AE_LOG(AE_LOG_LV_2,
             "New WinX:%d %d New WinY:%d %d Old WinX:%d %d Old WinY:%d %d\n",
             u4XOffset, u4Width, u4YOffset, u4Height, m_eZoomWinInfo.u4XOffset,
             m_eZoomWinInfo.u4XWidth, m_eZoomWinInfo.u4YOffset,
             m_eZoomWinInfo.u4YHeight);

      m_eZoomWinInfo.bZoomChange = MTRUE;
      m_eZoomWinInfo.u4XOffset = u4XOffset;
      m_eZoomWinInfo.u4XWidth = u4Width;
      m_eZoomWinInfo.u4YOffset = u4YOffset;
      m_eZoomWinInfo.u4YHeight = u4Height;

      /* handle zoom window change */
      if (m_eZoomWinInfo.bZoomChange == MTRUE) {
        // +++ todo: set zoom window to algo & isp
        if (m_bIsPlatformSet) {
          // Update AE histogram window config
          AAA_TRACE_D("AeMgr_DoStatConfig");
          EZOOM_WINDOW_T eZoomWinInfo;
          memcpy(&eZoomWinInfo, &m_eZoomWinInfo, sizeof(AEZOOM_WINDOW_T));
          gethistcfg();
          AAA_TRACE_END_D;
          // ---
        } else {
          AE_LOGE("The platform is not set yet! line:%d\n", __LINE__);
        }
      }
      AE_LOGD_IF(
          m_bAutoTestEnable,
          "[CAT][AE] sensor_index:%d zoom_Req:%d tg_width:%d tg_height:%d "
          "zoom_xoffset:%d zoom_width:%d zoom_yoffset:%d zoom_height:%d\n",
          m_i4SensorIdx, m_u4RequestNum, m_i4TgWidth, m_i4TgHeight,
          m_eZoomWinInfo.u4XOffset, m_eZoomWinInfo.u4XWidth,
          m_eZoomWinInfo.u4YOffset, m_eZoomWinInfo.u4YHeight);

    } else {  // zoom window not change this frame
      m_eZoomWinInfo.bZoomChange = MFALSE;
    }
  } else {
    AE_LOGW("Wrong zoom window offest(X/Y):%d/%d width/height:%d/%d\n",
            u4XOffset, u4YOffset, u4Width, u4Height);
  }
  // ---
  return S_AE_OK;
}

/* set AE metering mode */
MRESULT AeMgr::setAEMeteringMode(MUINT32 u4NewAEMeteringMode) {
  AE_METERING_T eNewAEMeteringMode =
      static_cast<AE_METERING_T>(u4NewAEMeteringMode);
  LIB3A_AE_METERING_MODE_T eAEMeteringMode;

  if (eNewAEMeteringMode >= NUM_OF_AE_METER) {
    AE_LOGW("Unsupport AE Metering Mode:%d\n", eNewAEMeteringMode);
    return E_AE_UNSUPPORT_MODE;
  }

  switch (eNewAEMeteringMode) {
    case AE_METERING_MODE_SOPT:
      eAEMeteringMode = LIB3A_AE_METERING_MODE_SOPT;
      break;
    case AE_METERING_MODE_AVERAGE:
      eAEMeteringMode = LIB3A_AE_METERING_MODE_AVERAGE;
      break;
    case AE_METERING_MODE_CENTER_WEIGHT:
      eAEMeteringMode = LIB3A_AE_METERING_MODE_CENTER_WEIGHT;
      break;
    default:
      AE_LOGW(
          "AE metering mode enum is incorrect:%d, use default "
          "center_weight\n",
          eNewAEMeteringMode);
      eAEMeteringMode = LIB3A_AE_METERING_MODE_CENTER_WEIGHT;
      break;
  }

  if (m_eAEMeterMode != eAEMeteringMode) {
    AE_LOG(AE_LOG_LV_2, "m_eAEMeterMode:%d->%d\n", m_eAEMeterMode,
           eAEMeteringMode);
    m_eAEMeterMode = eAEMeteringMode;
    m_bRequestMetaChange = MTRUE;
  }
  return S_AE_OK;
}

/* set AE metering area */
MRESULT AeMgr::setAEMeteringArea(AEMeteringArea_T const* sNewAEMeteringArea) {
  char logString[1024] = {"\0"};
  char tmpString[128] = {"\0"};

  // if (!CUST_ENABLE_TOUCH_AE()) {
  // AE_LOG(AE_LOG_LV_2, "SensorDev:%d touch_AE is disable:%d\n", m_eSensorDev,
  //          CUST_ENABLE_TOUCH_AE());
  //   return E_AE_UNSUPPORT_MODE;
  // }

  AEMeteringArea_T meterArea = {0};
  memcpy(&meterArea, sNewAEMeteringArea, sizeof(AEMeteringArea_T));

  AEMeteringArea_T* sAEMeteringArea = &meterArea;
  if (sAEMeteringArea->u4Count <= 0 ||
      sAEMeteringArea->u4Count > MAX_3A_REGIONS_COUNT) {
    AE_LOGW("AE metering area cnt is incorrect:%d\n", sAEMeteringArea->u4Count);
    return E_AE_UNSUPPORT_MODE;
  }

  if (snprintf(logString, sizeof(logString),
               "TG(width/height):%d/%d TouchNum:%d->%d "
               "[Idx][Left/Right/Top/Bottom/Weight](TG/Display):",
               m_i4TgWidth, m_i4TgHeight, m_eAEMeterArea.u4Count,
               sAEMeteringArea->u4Count) < 0) {
    AE_LOGE("snprintf error\n");
  }

  // check whether AreaChange
  MBOOL bAreaChage = MFALSE;
  for (MUINT32 i = 0; i < sAEMeteringArea->u4Count; i++) {
    if (snprintf(tmpString, sizeof(tmpString), "[%d][%d/%d/%d/%d/%d]/", i,
                 sAEMeteringArea->rAreas[i].i4Left,
                 sAEMeteringArea->rAreas[i].i4Right,
                 sAEMeteringArea->rAreas[i].i4Top,
                 sAEMeteringArea->rAreas[i].i4Bottom,
                 sAEMeteringArea->rAreas[i].i4Weight) < 0) {
      AE_LOGE("snprintf error\n");
    }
    strncat(logString, tmpString, sizeof(logString) - strlen(logString) - 1);
    // if weight is zero, ignore the metering area
    if ((sAEMeteringArea->rAreas[i].i4Right >=
         sAEMeteringArea->rAreas[i].i4Left) &&
        (sAEMeteringArea->rAreas[i].i4Bottom >=
         sAEMeteringArea->rAreas[i].i4Top) &&
        (sAEMeteringArea->rAreas[i].i4Weight != 0) &&
        (m_i4TgWidth != 0 && m_i4TgHeight != 0)) {
      // check the count of side reaching boundary
      int counter = 0;
      // check if out-of-boundary
      if (sAEMeteringArea->rAreas[i].i4Left < 0) {
        sAEMeteringArea->rAreas[i].i4Left = 0;
        counter++;
      }
      if (sAEMeteringArea->rAreas[i].i4Right < 0) {
        sAEMeteringArea->rAreas[i].i4Right = 0;
        counter++;
      }
      if (sAEMeteringArea->rAreas[i].i4Top < 0) {
        sAEMeteringArea->rAreas[i].i4Top = 0;
        counter++;
      }
      if (sAEMeteringArea->rAreas[i].i4Bottom < 0) {
        sAEMeteringArea->rAreas[i].i4Bottom = 0;
        counter++;
      }
      if (sAEMeteringArea->rAreas[i].i4Left >= m_i4TgWidth) {
        sAEMeteringArea->rAreas[i].i4Left = m_i4TgWidth - 1;
        counter++;
      }
      if (sAEMeteringArea->rAreas[i].i4Right >= m_i4TgWidth) {
        sAEMeteringArea->rAreas[i].i4Right = m_i4TgWidth - 1;
        counter++;
      }
      if (sAEMeteringArea->rAreas[i].i4Top >= m_i4TgHeight) {
        sAEMeteringArea->rAreas[i].i4Top = m_i4TgHeight - 1;
        counter++;
      }
      if (sAEMeteringArea->rAreas[i].i4Bottom >= m_i4TgHeight) {
        sAEMeteringArea->rAreas[i].i4Bottom = m_i4TgHeight - 1;
        counter++;
      }

      // if counter > 2, the touch area is wrong
      if (counter > 2) {
        AE_LOGW(
            "touch area Idx:%d more than two sides reach boundary, "
            "counter:%d\n",
            i, counter);
      } else if ((sAEMeteringArea->rAreas[i].i4Left !=
                  m_eAEMeterArea.rAreas[i].i4Left) ||
                 (sAEMeteringArea->rAreas[i].i4Right !=
                  m_eAEMeterArea.rAreas[i].i4Right) ||
                 (sAEMeteringArea->rAreas[i].i4Top !=
                  m_eAEMeterArea.rAreas[i].i4Top) ||
                 (sAEMeteringArea->rAreas[i].i4Bottom !=
                  m_eAEMeterArea.rAreas[i].i4Bottom)) {
        m_eAEMeterArea.rAreas[i].i4Left = sAEMeteringArea->rAreas[i].i4Left;
        m_eAEMeterArea.rAreas[i].i4Right = sAEMeteringArea->rAreas[i].i4Right;
        m_eAEMeterArea.rAreas[i].i4Top = sAEMeteringArea->rAreas[i].i4Top;
        m_eAEMeterArea.rAreas[i].i4Bottom = sAEMeteringArea->rAreas[i].i4Bottom;
        m_eAEMeterArea.rAreas[i].i4Weight = sAEMeteringArea->rAreas[i].i4Weight;
        bAreaChage = MTRUE;
      }
    }

    memset(tmpString, 0, sizeof(char) * 128);
    if (snprintf(
            tmpString, sizeof(tmpString), "[%d/%d/%d/%d/%d] ",
            m_eAEMeterArea.rAreas[i].i4Left, m_eAEMeterArea.rAreas[i].i4Right,
            m_eAEMeterArea.rAreas[i].i4Top, m_eAEMeterArea.rAreas[i].i4Bottom,
            m_eAEMeterArea.rAreas[i].i4Weight) < 0) {
      AE_LOGE("snprintf error\n");
    }
    strncat(logString, tmpString, sizeof(logString) - strlen(logString) - 1);

    AE_LOGD_IF(
        m_bAutoTestEnable,
        "[CAT][AE]sensor_index:%d touch_left:%d touch_right:%d touch_top:%d "
        "touch_bottom:%d\n",
        m_i4SensorIdx, m_eAEMeterArea.rAreas[i].i4Left,
        m_eAEMeterArea.rAreas[i].i4Right, m_eAEMeterArea.rAreas[i].i4Top,
        m_eAEMeterArea.rAreas[i].i4Bottom);
  }

  if (bAreaChage) {
    m_bAFTouchROISet = MTRUE;
    m_eAEMeterArea.u4Count = sAEMeteringArea->u4Count;
  } else {
    m_bAFTouchROISet = MFALSE;
  }

  memset(tmpString, 0, sizeof(char) * 128);
  if (snprintf(tmpString, sizeof(tmpString), "bAreaChage:%d\n", bAreaChage) <
      0) {
    AE_LOGE("snprintf error\n");
  }
  strncat(logString, tmpString, sizeof(logString) - strlen(logString) - 1);
  AE_LOG(AE_LOG_LV_2, "%s", logString);
  return S_AE_OK;
}

/* set FD enable */
MRESULT AeMgr::setFDenable(MBOOL bFDenable) {
  if (bFDenable != m_bFDenable) {
    AE_LOG(AE_LOG_LV_2, "FDenable:%d->%d\n", m_bFDenable, bFDenable);
    if (bFDenable == MFALSE) {
      // FD node is turned off, clear FD info in AE Mgr
      AE_memset(&m_eAEFDArea, 0, sizeof(ae_algo_pf_face));
      AE_memset(&m_sAiShutterFdInfo, 0, sizeof(strAiShutterFdInfo));
    }
    m_bFDenable = bFDenable;
  }
  return S_AE_OK;
}

/* set FD area */
MRESULT AeMgr::setFDInfo(const ae_algo_pf_face* pFaces,
                         MINT32 i4tgwidth, MINT32 i4tgheight,
                         MINT64 i8FaceDecTime) {
  char logString[1024] = {"\0"};
  char tmpString[128] = {"\0"};

  // if (!CUST_ENABLE_FACE_AE()) {
  //   AE_LOG(AE_LOG_LV_2, "SensorDev:%d face_AE is disable:%d\n", m_eSensorDev,
  //          CUST_ENABLE_FACE_AE());
  //   return E_AE_UNSUPPORT_MODE;
  // }

  if (pFaces != NULL) {
    /* AI-Shutter: update FD info (part-1: reset info) */
    memset(&m_sAiShutterFdInfo, 0, sizeof(strAiShutterFdInfo));
    m_sAiShutterFdInfo.i8TimeStamp = i8FaceDecTime;
    m_sAiShutterFdInfo.i4FullWidth = i4tgwidth;
    m_sAiShutterFdInfo.i4FullHeight = i4tgheight;

    if (m_bFDenable == MTRUE) {
      if (m_i4AELogLevel & AE_LOG_LV_2) {
        char logString[1024] = {0};
        char tmpString[128] = {0};
        if (snprintf(logString, sizeof(logString),
                     "TG(width/height):%d/%d Mag:%d FaceNum:%d->%d ",
                     i4tgwidth, i4tgheight, m_eAEFDArea.fd_mag_num,
                     m_eAEFDArea.fd_win.count, pFaces->fd_win.count) < 0) {
          AE_LOGE("snprintf error\n");
        }
        if (pFaces->fd_win.count != 0) {
          strncat(logString, "[Idx][Left/Right/Top/Bottom/Race_idx/"
                     "Race_cv(UNKNOWN,ASIAN,WHITE,BLACK,INDIAN)]:",
                  sizeof(logString) - strlen(logString) - 1);
        }
        for (MUINT32 ifaceIdx = 0; ifaceIdx < pFaces->fd_win.count;
             ifaceIdx++) {
          memset(tmpString, 0, sizeof(char) * 128);
          if (snprintf(tmpString, sizeof(tmpString),
                      "[%d][%d/%d/%d/%d/%d/Race_cv(%d,%d,%d,%d,%d)]/"
                      "[%d/%d/%d/%d/%d/Race_cv(%d,%d,%d,%d,%d)] ", ifaceIdx,
                      pFaces->fd_win.areas[ifaceIdx].left,
                      pFaces->fd_win.areas[ifaceIdx].right,
                      pFaces->fd_win.areas[ifaceIdx].top,
                      pFaces->fd_win.areas[ifaceIdx].bottom,
                      pFaces->race_idx[ifaceIdx],
                      pFaces->race_cv[ifaceIdx][0],
                      pFaces->race_cv[ifaceIdx][1],
                      pFaces->race_cv[ifaceIdx][2],
                      pFaces->race_cv[ifaceIdx][3],
                      pFaces->race_cv[ifaceIdx][4],
                      m_eAEFDArea.fd_win.areas[ifaceIdx].left,
                      m_eAEFDArea.fd_win.areas[ifaceIdx].right,
                      m_eAEFDArea.fd_win.areas[ifaceIdx].top,
                      m_eAEFDArea.fd_win.areas[ifaceIdx].bottom,
                      m_eAEFDArea.race_idx[ifaceIdx],
                      m_eAEFDArea.race_cv[ifaceIdx][0],
                      m_eAEFDArea.race_cv[ifaceIdx][1],
                      m_eAEFDArea.race_cv[ifaceIdx][2],
                      m_eAEFDArea.race_cv[ifaceIdx][3],
                      m_eAEFDArea.race_cv[ifaceIdx][4]) < 0) {
            AE_LOGE("snprintf error\n");
          }
          strncat(logString, tmpString,
                  sizeof(logString) - strlen(logString) - 1);
        }
        AE_LOGD("%s\n", logString);
      }

      MUINT64 face_rec_time = 0;

      memcpy(&m_eAEFDArea, pFaces, sizeof(ae_algo_pf_face));

      /* AI-Shutter: update FD info (part-2: assign info) */
      if (m_bEnAiShutter) {
        m_sAiShutterFdInfo.bExistFd = MTRUE;
        memcpy(&(m_sAiShutterFdInfo.eAEFDArea), &(m_eAEFDArea.fd_win),
               sizeof(ae_metering_fd_area));
      }
      GETTIMESTAMP(face_rec_time);

      if (m_eAEFDArea.fd_win.count != 0) {
        AE_LOGD_IF(m_bAutoTestEnable,
          "[CAT][AE] sensor_index:%d FDMag:%d face_cnt:%d face_det_time:%ld "
          "face_rec_time:%ld face_left:%d face_right:%d face_top:%d "
          "face_bottom:%d rect_0:%d rect_1:%d rect_2:%d rect_3:%d\n",
          m_i4SensorIdx, m_eAEFDArea.fd_mag_num,
          m_eAEFDArea.fd_win.count, i8FaceDecTime, face_rec_time,
          m_eAEFDArea.fd_win.areas[0].left, m_eAEFDArea.fd_win.areas[0].right,
          m_eAEFDArea.fd_win.areas[0].top, m_eAEFDArea.fd_win.areas[0].bottom,
          pFaces->fd_win.areas[0].left, pFaces->fd_win.areas[0].right,
          pFaces->fd_win.areas[0].top, pFaces->fd_win.areas[0].bottom);
      }
    }
  }
  return S_AE_OK;
}

/* set AWB gain info */
MRESULT AeMgr::setAWBGainInfo(awb_gain_for_algo const* sNewAWBGainInfo) {
  memcpy(&m_strAWBGainInfo, sNewAWBGainInfo, sizeof(awb_gain_for_algo));
  // m_strAAOProcInfo.awb_gain_Unit = 512;
  AE_LOG(AE_LOG_LV_2, "awb_gain:%d/%d/%d\n", m_strAWBGainInfo.i4R,
         m_strAWBGainInfo.i4G, m_strAWBGainInfo.i4B);
  return S_AE_OK;
}

MRESULT AeMgr::UpdateMappingKey(const MVOID* ae_mapping_key, MBOOL is_init) {
  const ae_param_map_key* map_key =
      reinterpret_cast<const ae_param_map_key*>(ae_mapping_key);

  if ((map_key->db_app != m_rAEMapKey.db_app) ||
      (map_key->db_custom != m_rAEMapKey.db_custom) ||
      (map_key->db_custom_feature != m_rAEMapKey.db_custom_feature) ||
      (map_key->db_feature != m_rAEMapKey.db_feature) ||
      (map_key->db_flash != m_rAEMapKey.db_flash) ||
      (map_key->db_project != m_rAEMapKey.db_project) ||
      (map_key->db_sensor != m_rAEMapKey.db_sensor) ||
      (map_key->db_sensor_feature != m_rAEMapKey.db_sensor_feature) ||
      (map_key->db_sensor_mode != m_rAEMapKey.db_sensor_mode) ||
      (map_key->db_fps != m_rAEMapKey.db_fps) ||
      (map_key->db_camera_module != m_rAEMapKey.db_camera_module) ||
      is_init) {
    memcpy(&m_rAEMapKey, map_key, sizeof(ae_param_map_key));
    m_u4PlineMappingChangeBy |= AE_PLINE_CHANGE_BY_DBKEY |
                                AE_PLINE_CHANGE_BY_MANUAL;
    getAAIcfg();
    AE_LOG(AE_LOG_LV_2,
           "app/custom/cus_feture/feature:%d/%d/%d/%d "
           "flash/project/sensor/sensor_feature:%d/%d/%d/%d "
           "sensor mode/fps: %d/%d \n",
           m_rAEMapKey.db_app, m_rAEMapKey.db_custom,
           m_rAEMapKey.db_custom_feature, m_rAEMapKey.db_feature,
           m_rAEMapKey.db_flash, m_rAEMapKey.db_project, m_rAEMapKey.db_sensor,
           m_rAEMapKey.db_sensor_feature, m_rAEMapKey.db_sensor_mode,
           m_rAEMapKey.db_fps, m_rAEMapKey.db_camera_module);
  }
  return S_AE_OK;
}

// +++ HDR relative

/* set AE HDR mode */
MRESULT AeMgr::setAEHDRMode(MUINT32 u4NewAEHDRMode) {
  if (m_u4AEHDRMode != u4NewAEHDRMode) {
    AE_LOG(AE_LOG_LV_2, "AEHDRmode:%d->%d\n", m_u4AEHDRMode, u4NewAEHDRMode);
    m_u4AEHDRMode = u4NewAEHDRMode;
  }
  return S_AE_OK;
}

// ---

// +++ AE info & Setting

/* get preview params */
MRESULT AeMgr::getPreviewParams(AE_MODE_CFG_T& a_rPreviewInfo) {
  a_rPreviewInfo.u4Eposuretime =
      m_rAESettingPreview.output_setting.table[AE_EXP_MODE_NE].exposure_ns /
      1000;
  a_rPreviewInfo.u4AfeGain =
      m_rAESettingPreview.output_setting.table[AE_EXP_MODE_NE].afe_gain;
  a_rPreviewInfo.u4IspGain =
      m_rAESettingPreview.output_setting.table[AE_EXP_MODE_NE].isp_gain;
  a_rPreviewInfo.u4RealISO =
      m_rAESettingPreview.output_setting.table[AE_EXP_MODE_NE].iso;
  a_rPreviewInfo.u2FrameRate = 0;  // TEMP
  a_rPreviewInfo.u4CWValue = m_u4CWVY;
  a_rPreviewInfo.u4AvgY = m_u4RealAvgY;
  a_rPreviewInfo.u4AEFinerEVIdxBase = m_u4FinerEVIdxBase;
  AE_LOG(AE_LOG_LV_2,
         "SensorDev:%d Preview Shutter:%d Sensor gain:%d Isp gain:%d "
         "FrameRate:%d ISO:%d IdxBase:%d\n",
         m_eSensorDev, a_rPreviewInfo.u4Eposuretime, a_rPreviewInfo.u4AfeGain,
         a_rPreviewInfo.u4IspGain, a_rPreviewInfo.u2FrameRate,
         a_rPreviewInfo.u4RealISO, m_u4FinerEVIdxBase);
  return S_AE_OK;
}

/* update preview params */
MRESULT AeMgr::updatePreviewParams(
    ae_exposure_setting_table* previewParamsTableFromHAL) {
  // copy AE exposure table to AE algo structure
  copyAlgoAEExptableInfo(&m_rAESettingPreview.output_setting,
                                    previewParamsTableFromHAL);
  memset(&m_rAESettingPreview.output_calc, 0, sizeof(ae_calc_setting_tbl));

  AE_LOG(AE_LOG_LV_2,
         "SensorDev:%d Preview Shutter:%lu Sensor gain:%d Isp gain:%d "
         " ISO:%d \n",
         m_eSensorDev,
         m_rAESettingPreview.output_setting.table[AE_EXP_MODE_NE].exposure_ns /
             1000,
         m_rAESettingPreview.output_setting.table[AE_EXP_MODE_NE].afe_gain,
         m_rAESettingPreview.output_setting.table[AE_EXP_MODE_NE].isp_gain,
         m_rAESettingPreview.output_setting.table[AE_EXP_MODE_NE].iso);

  return S_AE_OK;
}

/* get capture params */
MRESULT AeMgr::getCaptureParams(AE_MODE_CFG_T& a_rCaptureInfo) {
  strAERealSetting rCapSetting;
  memset(&rCapSetting, 0, sizeof(strAERealSetting));
  a_rCaptureInfo.u4Eposuretime = rCapSetting.EvSetting.u4Eposuretime;
  a_rCaptureInfo.u4AfeGain = rCapSetting.EvSetting.u4AfeGain;
  a_rCaptureInfo.u4IspGain = rCapSetting.EvSetting.u4IspGain;
  a_rCaptureInfo.u2FrameRate = rCapSetting.u2FrameRate;
  a_rCaptureInfo.u4ExposureMode = rCapSetting.u4ExposureMode;
  a_rCaptureInfo.u4RealISO = rCapSetting.u4ISO;
  a_rCaptureInfo.bExistMotion = m_sAiShutterCalOut.bExistMotion;

  AE_LOG(AE_LOG_LV_2,
         "SensorDev:%d Capture Exp. mode:%d Shutter:%d Sensor gain:%d "
         "Isp gain:%d ISO:%d bExistMotion:%d\n",
         m_eSensorDev, a_rCaptureInfo.u4ExposureMode,
         a_rCaptureInfo.u4Eposuretime, a_rCaptureInfo.u4AfeGain,
         a_rCaptureInfo.u4IspGain, a_rCaptureInfo.u4RealISO,
         a_rCaptureInfo.bExistMotion);
  return S_AE_OK;
}

/* update capture params */
MRESULT AeMgr::updateCaptureParams(AE_MODE_CFG_T& a_rCaptureInfo) {
  MUINT32 u4FinalGain;
  MUINT32 u4PreviewBaseISO = 100;
  AE_EXP_GAIN_MODIFY_T rSensorInputData, rSensorOutputData;

  u4PreviewBaseISO = m_rAeHwCfgCurrent.iso_base;
  m_rAESettingCapture.output_setting.table[AE_EXP_MODE_NE].exposure_ns =
      (uint64_t) a_rCaptureInfo.u4Eposuretime * 1000;
  m_rAESettingCapture.output_setting.table[AE_EXP_MODE_NE].afe_gain =
      a_rCaptureInfo.u4AfeGain;
  m_rAESettingCapture.output_setting.table[AE_EXP_MODE_NE].isp_gain =
      a_rCaptureInfo.u4IspGain;

  u4FinalGain =
      (m_rAESettingCapture.output_setting.table[AE_EXP_MODE_NE].afe_gain *
       m_rAESettingCapture.output_setting.table[AE_EXP_MODE_NE].isp_gain) /
      AE_GAIN_BASE_ISP;
  m_rAESettingCapture.output_setting.table[AE_EXP_MODE_NE].iso =
      u4PreviewBaseISO * u4FinalGain / AE_GAIN_BASE_AFE;
  AE_LOG(AE_LOG_LV_2,
         "SensorDev:%d Capture Shutter:%lu Sensor gain:%d "
         "Isp gain:%d ISO:%d \n",
         m_eSensorDev,
         m_rAESettingCapture.output_setting.table[AE_EXP_MODE_NE].exposure_ns /
             1000,
         m_rAESettingCapture.output_setting.table[AE_EXP_MODE_NE].afe_gain,
         m_rAESettingCapture.output_setting.table[AE_EXP_MODE_NE].isp_gain,
         m_rAESettingCapture.output_setting.table[AE_EXP_MODE_NE].iso);

  if (m_bEnableAE) {
    AE_LOG(
        AE_LOG_LV_2,
        "SensorDev:%d Modify Capture Shutter:%lu Sensor "
        "gain:%d Isp gain:%d ISO:%d\n",
        m_eSensorDev,
        m_rAESettingCapture.output_setting.table[AE_EXP_MODE_NE].exposure_ns /
            1000,
        m_rAESettingCapture.output_setting.table[AE_EXP_MODE_NE].afe_gain,
        m_rAESettingCapture.output_setting.table[AE_EXP_MODE_NE].isp_gain,
        m_rAESettingCapture.output_setting.table[AE_EXP_MODE_NE].iso);
  }
  return S_AE_OK;
}

/* get stat mapping mag for fov align */
MRESULT AeMgr::getSttStat(ae_sync_rt_stat& rt_stat_info, MUINT32 mag_num,
                          MUINT32 cur_idx) {
  std::lock_guard<std::mutex> autoLock(m_sync_update_stt);
  rt_stat_info.is_valid = false;
  if (m_rBUF_INFO.stt[FOV_STT].data() != NULL) {
    m_rBUF_INFO.sync_fov_stt[cur_idx] = m_rBUF_INFO.stt[FOV_STT];
    rt_stat_info.is_valid =
      !(m_rBUF_INFO.stt[FOV_STT].data()->ae_stat_info.is_stat_invalid);
    rt_stat_info.ev_comp_stat =
      m_rBUF_INFO.stt[FOV_STT].data()->ae_stat_info.ev_compensate;
    rt_stat_info.ev_idx_stat =
      m_rBUF_INFO.stt[FOV_STT].data()->ae_stat_info.ev_index;
    // copy AE exposure table to AE algo structure
    copyAlgoAEExptableInfo(&(rt_stat_info.stat_setting),
      &(m_rBUF_INFO.stt[FOV_STT].data()->ae_stat_info.ae_exp_table));
    memcpy(&(rt_stat_info.stat_calc),
           &(m_rBUF_INFO.stt[FOV_STT].data()->ae_stat_info.ae_calc_table),
           sizeof(ae_calc_setting_tbl));
    rt_stat_info.raw_size = m_rBUF_INFO.stt[FOV_STT].data()->raw_stat_size;
    rt_stat_info.raw_stat = m_rBUF_INFO.stt[FOV_STT].data()->raw_stat;
    char SttTablelog[512];
    getTableLog(
      &(m_rBUF_INFO.stt[FOV_STT].data()->ae_stat_info.ae_exp_table),
      sizeof(ae_exposure_setting_table),
      &(m_rBUF_INFO.stt[FOV_STT].data()->ae_stat_info.ae_calc_table),
      sizeof(ae_calculation_setting_table), SttTablelog,
      sizeof(SttTablelog));
    rt_stat_info.mag_num = m_rBUF_INFO.stt[FOV_STT].data()->magic_num;
    AE_LOG(AE_LOG_LV_2,
           "query_mag:%d ret_mag:%d raw_stat:%p stt ev_comp:%d "
           "ev_idx:%d %sfov_aao_sp:%p use_count:%lld cur_idx:%d\n",
           mag_num, rt_stat_info.mag_num, rt_stat_info.raw_stat,
           rt_stat_info.ev_comp_stat, rt_stat_info.ev_idx_stat, SttTablelog,
           m_rBUF_INFO.sync_fov_stt[cur_idx].sp_vec.get(),
           m_rBUF_INFO.sync_fov_stt[cur_idx].sp_vec.use_count(),
           cur_idx);
  } else {
    rt_stat_info.is_valid = false;
    rt_stat_info.raw_stat = NULL;
    rt_stat_info.mag_num = mag_num;
    AE_LOGW("query_mag:%d is_valid:%d set stt to NULL\n", mag_num,
            rt_stat_info.is_valid);
  }
  return S_AE_OK;
}

/* clear fov stat after aesync */
MRESULT AeMgr::clearSttStat(MUINT32 cur_idx) {
  if (m_rBUF_INFO.sync_fov_stt[cur_idx].data() != NULL) {
    AE_LOG(AE_LOG_LV_2, "clear stt_mag:%d for cur_idx:%d\n",
      m_rBUF_INFO.sync_fov_stt[cur_idx].data()->magic_num, cur_idx);
    m_rBUF_INFO.sync_fov_stt[cur_idx].clear();
  }
  return S_AE_OK;
}

/* get multi cam AE params */
MRESULT AeMgr::getDualCamAEParams(DUALCAM_AE_PARAM_T& a_rDualCamAEParam) {
  // memcpy(&(a_rDualCamAEParam.ae_algo_out_info),
  //        &(m_rCPUCalOutput.mMainOutDataInfo), sizeof(ae_algo_main_out_info));
  a_rDualCamAEParam.cur_magic_num = m_rBUF_INFO.last_stt_mag;
  memcpy(&(a_rDualCamAEParam.ae_algo_out_exp),
         &(m_rCPUCalOutput.mMainOutDataExp), sizeof(ae_algo_main_out_exp));
  a_rDualCamAEParam.bIsPlineUpdated = m_isPlineUpdated;
  memcpy(&(a_rDualCamAEParam.ae_algo_out_pipe),
         &(m_rPipeOutput), sizeof(ae_pipe_main_out_info_v2));
  // main ctrl info
  a_rDualCamAEParam.main_ctrl_info.ev_idx = m_i4EvIndex_x1000;
  a_rDualCamAEParam.main_ctrl_info.ev_comp = m_eAlgoEVcomp;
  // perframe info
  a_rDualCamAEParam.pf_ctrl_info.target_mode = m_eAETargetMode;
  a_rDualCamAEParam.pf_ctrl_info.is_with_aao = m_bIsAEStatReady;
  a_rDualCamAEParam.zoom_ratio = m_i4ZoomRatio;
  a_rDualCamAEParam.bIsSkipSync = getAESkipCalcDecision(E_SKIP_SYNC);
  // runtime info
  a_rDualCamAEParam.rt_device_info.device_info = &(m_rAeHwCfgCurrent);
  a_rDualCamAEParam.rt_device_info.gain_tbl = &(m_rGainTbl);
  ae_algo_rt_nvram* dst_key = &(a_rDualCamAEParam.rt_nvram_info);
  FillInMappingKey(*dst_key, m_rAEMapKey);
  a_rDualCamAEParam.rt_stagger_info.valid_exp_num = m_i4ValidExpNum;
  a_rDualCamAEParam.rt_stagger_info.exp_offset_us = m_u4ExpOffset_us;
  a_rDualCamAEParam.rt_stagger_info.max_me_time_us = m_u4MaxMETime_us;
  a_rDualCamAEParam.rt_stagger_info.max_se_time_us = m_u4MaxSETime_us;
  a_rDualCamAEParam.rt_stagger_info.readout_time_ns = m_u4ReadoutTime_ns;
  a_rDualCamAEParam.rt_stagger_info.stagger_type = m_eAEStaggerType;
  AE_memcpy(&a_rDualCamAEParam.rt_pline_info.pline_info, &m_rCurrentPlineTable,
      sizeof(ae_pline_anchor_tbl));

  ae_algo_main_out_exp* pAERealSetting = &(a_rDualCamAEParam.ae_algo_out_exp);
  if (m_pAESettingCurrent == NULL) {
    AE_LOGW(
        "warning: m_pAESettingCurrent is NULL, assign m_rAESettingPreview as "
        "default\n");
    m_pAESettingCurrent = &m_rAESettingPreview;
  }
  memcpy(pAERealSetting, m_pAESettingCurrent, sizeof(ae_algo_main_out_exp));

  AE_LOG(
      AE_LOG_LV_2,
      "Exp/Afe/Isp/ISO:%lld/%d/%d/%d AETargetMode:%d is_with_aao:%d "
      "zoom_ratio:%d isPlineUpdated:%d\n",
      pAERealSetting->output_setting.table[AE_EXP_MODE_NE].exposure_ns / 1000,
      pAERealSetting->output_setting.table[AE_EXP_MODE_NE].afe_gain,
      pAERealSetting->output_setting.table[AE_EXP_MODE_NE].isp_gain,
      pAERealSetting->output_setting.table[AE_EXP_MODE_NE].iso,
      a_rDualCamAEParam.pf_ctrl_info.target_mode,
      a_rDualCamAEParam.pf_ctrl_info.is_with_aao,
      a_rDualCamAEParam.zoom_ratio,
      a_rDualCamAEParam.bIsPlineUpdated);

  m_isPlineUpdated = MFALSE;
  return S_AE_OK;
}

/* update multi cam AE params */
MRESULT AeMgr::updateDualCamAEParams(DUALCAM_AE_PARAM_T& a_rDualCamAEParam) {
  if (a_rDualCamAEParam.ae_algo_out_exp.output_setting.table[AE_EXP_MODE_NE]
              .exposure_ns != 0 &&
      a_rDualCamAEParam.ae_algo_out_exp.output_setting.table[AE_EXP_MODE_NE]
              .iso != 0) {
    // memcpy(&(m_rCPUCalOutput.mMainOutDataInfo),
    //        &(a_rDualCamAEParam.ae_algo_out_info),
    //        sizeof(ae_algo_main_out_info));
    memcpy(&(m_rCPUCalOutput.mMainOutDataExp),
           &(a_rDualCamAEParam.ae_algo_out_exp), sizeof(ae_algo_main_out_exp));
    if (m_pAESettingCurrent == NULL) {
      AE_LOGW(
          "warning: m_pAESettingCurrent is NULL, assign m_rAESettingPreview as "
          "default\n");
      m_pAESettingCurrent = &m_rAESettingPreview;
    }
    memcpy(m_pAESettingCurrent, &(a_rDualCamAEParam.ae_algo_out_exp),
           sizeof(ae_algo_main_out_exp));
    memcpy(&m_rPipeOutput, &(a_rDualCamAEParam.ae_algo_out_pipe),
           sizeof(ae_pipe_main_out_info_v2));
    // main ctrl info
    m_i4EvIndex_x1000 = a_rDualCamAEParam.main_ctrl_info.ev_idx;
    m_eAlgoEVcomp = a_rDualCamAEParam.main_ctrl_info.ev_comp;
    m_u4FullRatio = m_rCPUCalOutput.mMainOutDataExp.output_calc.full_ratio;

    AE_LOG(
        AE_LOG_LV_2, "Exp/Afe/Isp/ISO:%lld/%d/%d/%d EV(idx/Comp):%d/%d\n",
        m_pAESettingCurrent->output_setting.table[AE_EXP_MODE_NE].exposure_ns /
            1000,
        m_pAESettingCurrent->output_setting.table[AE_EXP_MODE_NE].afe_gain,
        m_pAESettingCurrent->output_setting.table[AE_EXP_MODE_NE].isp_gain,
        m_pAESettingCurrent->output_setting.table[AE_EXP_MODE_NE].iso,
        m_i4EvIndex_x1000, m_eAlgoEVcomp);
  } else {
    AE_LOG(
        AE_LOG_LV_2, "wrong Exp/Afe/Isp/ISO:%lld/%d/%d/%d EV(idx/Comp):%d/%d\n",
        a_rDualCamAEParam.ae_algo_out_exp.output_setting.table[AE_EXP_MODE_NE]
                .exposure_ns /
            1000,
        a_rDualCamAEParam.ae_algo_out_exp.output_setting.table[AE_EXP_MODE_NE]
            .afe_gain,
        a_rDualCamAEParam.ae_algo_out_exp.output_setting.table[AE_EXP_MODE_NE]
            .isp_gain,
        a_rDualCamAEParam.ae_algo_out_exp.output_setting.table[AE_EXP_MODE_NE]
            .iso,
        m_i4EvIndex_x1000, m_eAlgoEVcomp);
  }
  return S_AE_OK;
}

/* get FastSwitchTransform */
MRESULT AeMgr::getFastSwitchTransform(MVOID* rFastSwitchTransform,
                                      MVOID* ae_mapping_key,
                                      MVOID* sDevice_Info,
                                      dataForFST* ae_data_out) {
  // prepare FastSwitchTransform Info
  AE_FASTSWITCHTRANSFORM* pFastSwitchTransform =
      reinterpret_cast<AE_FASTSWITCHTRANSFORM*>(rFastSwitchTransform);
  MUINT32 u4SensorMode = pFastSwitchTransform->u4SensorMode;
  MUINT32 u4AEScene = pFastSwitchTransform->u4AEScene;
  MUINT32 u4AEISOSpeedMode = pFastSwitchTransform->u4AEISOSpeedMode;
  MUINT32 u4AEISOSpeed = pFastSwitchTransform->i4AEISOSpeed;
  MUINT64 u8AEShutter = pFastSwitchTransform->i8AEShutter;
  // SetParamKey Trans PlineTable
  ae_param_map_key* map_key =
      reinterpret_cast<ae_param_map_key*>(ae_mapping_key);
  ae_pline_anchor_tbl rFastSwitchPlineTable;
  ae_ext_exp_list_out rShutterTbl;
  checkAEPline(*map_key, rFastSwitchPlineTable, rShutterTbl,
               m_bFirstLaunchCam, m_i4EvIndex_x1000);
  // FastSwitchTransform Info Trans PlineTable
  AE_CONTROL_SCENE_MODE_T eNewAEScene =
      static_cast<AE_CONTROL_SCENE_MODE_T>(u4AEScene);
  LIB3A_AE_SCENE_T eAEScene;
  if (eNewAEScene == AE_SCENE_MODE_FIREWORKS)
    eAEScene = LIB3A_AE_SCENE_FIREWORKS;
  else
    eAEScene = LIB3A_AE_SCENE_AUTO;
  checkManualPline(u4SensorMode, eAEScene, u4AEISOSpeedMode,
                   u4AEISOSpeed, u8AEShutter, rFastSwitchPlineTable);

  ae_device_info_unit rAeHwCfgFastSwitch;
  MUINT32 u4BinSumRatio;
  memcpy(&rAeHwCfgFastSwitch, &m_rAeHwCfgCurrent,
    sizeof(ae_device_info_unit));
  SensorModeInfo& sSensorInfo =
      *reinterpret_cast<SensorModeInfo*>(sDevice_Info);
  rAeHwCfgFastSwitch.min_gain = sSensorInfo.min_gain;
  rAeHwCfgFastSwitch.max_gain = sSensorInfo.max_gain;
  rAeHwCfgFastSwitch.min_time_ns = sSensorInfo.min_time_ns;
  rAeHwCfgFastSwitch.exp_unit_ns =
      sSensorInfo.line_time * sSensorInfo.shutter_step;
  u4BinSumRatio = sSensorInfo.bin_sum_ratio;
  MFLOAT fTuning_ISOBase =
      (MFLOAT)rAeHwCfgFastSwitch.mini_iso *
      AE_GAIN_BASE_AFE / rAeHwCfgFastSwitch.min_gain + 0.5;

  rAeHwCfgFastSwitch.iso_base =
      fTuning_ISOBase * u4BinSumRatio / m_u4MaximumBinSumRatio;
  // prepare Transform Info
  ae_algo_main_out_exp rCaptureSetting = {0};
  AE_FLOW_CPU_EXT_INFO_T rExtInput = {0};
  prepareExtExpInputInfo(&(rExtInput.mExtExpInData),
                         &m_rCPUInitSetGroup.ExtInGroup,
                         m_i4EvIndex_x1000, m_i4AEMinFps);
  // replace ev index &  pline_info & device_info
  rExtInput.mExtExpInData.mExpDataDevice.device_info = &rAeHwCfgFastSwitch;
  rExtInput.mExtExpInData.mExpDataCtrl.ev_idx =
    ae_data_out->i4AECurrentEV_x1000;
  memcpy(&(rExtInput.mExtExpInData.mExpDataPline.pline_info),
         &rFastSwitchPlineTable,  sizeof(ae_pline_anchor_tbl));
  AE_FLOW_CPU_INIT_SET_INFO_T rCPUInitSetInfo = {0};
  prepareAlgoInitSettingInfo(&(rCPUInitSetInfo.mInitData),
                             &(m_rCPUInitSetGroup.InitInfoGroup));
  // get expo setting
  m_pIAeFlowCPU->getInitSetting(&m_rCPUInitSetGroup, &rCaptureSetting);
  // BinSumTransSetting
  if (rAeHwCfgFastSwitch.iso_base !=
      rCaptureSetting.output_setting.table[AE_EXP_MODE_NE].iso_base)
    getBinSumTransSetting(rAeHwCfgFastSwitch, &rCaptureSetting);
  // Get the result of the last conversion
  FillinAETable(ae_data_out->ae_exp_table, ae_data_out->ae_calc_table,
                rCaptureSetting, rAeHwCfgFastSwitch,
                sSensorInfo.fine_integ_line, sSensorInfo.line_time,
                u4BinSumRatio);
  // verify result

  char Tablelog_before[512] = {0};
  getTableLog(&(rCaptureSetting.output_setting), sizeof(ae_exp_setting_tbl),
              &(rCaptureSetting.output_calc), sizeof(ae_calc_setting_tbl),
              Tablelog_before, sizeof(Tablelog_before));
  char Tablelog_after[512] = {0};
  getTableLog(ae_data_out->ae_exp_table, sizeof(ae_exposure_setting_table),
              ae_data_out->ae_calc_table,
              sizeof(ae_calculation_setting_table),
              Tablelog_after, sizeof(Tablelog_after));
  AE_LOG(
      AE_LOG_LV_1,
      "SensorDev:%d sensor_mode:%d ratio:%d iso_base:%d "
      "before:%safter:%s\n",
      m_eSensorDev, u4SensorMode, u4BinSumRatio,
      rAeHwCfgFastSwitch.iso_base, Tablelog_before, Tablelog_after);
  return S_AE_OK;
}

/* get LV */
MINT32 AeMgr::getLVvalue(MBOOL isStrobeOn) {
  if (isStrobeOn == MTRUE) {
    return (m_i4BVvalue + 50);
  } else {
    return (m_i4BVvalueWOStrobe + 50);
  }
}

/* is LV change too much */
MBOOL AeMgr::isLVChangeTooMuch() {
  if (m_u4CWSY != 0 &&
      ABS((DOUBLE)m_u4CWVY - (DOUBLE)m_u4CWSY) / ((DOUBLE)m_u4CWSY) > 0.3) {
    AE_LOG(AE_LOG_LV_3, "CWY/CWS:%d/%d Change/Thres percentage:%d/%d\n",
           m_u4CWVY, m_u4CWSY,
           100 * ABS((MINT32)m_u4CWVY - (MINT32)m_u4CWSY) / ((MINT32)m_u4CWSY),
           30);
    return MTRUE;
  }
  return MFALSE;
}

/* get AE result */
MBOOL AeMgr::GetAEResult(AE_RESULT_T** pAeResultOut,
                         uint32_t mock_mode) {
  if (mock_mode) {
    m_AEPerFrameInfo.rAEISPInfo.i4BVvalue_x10 = 0;
    m_AEPerFrameInfo.rAEISPInfo.i4LightValue_x10 = 50;
    m_AEPerFrameInfo.rAEISPInfo.i4RealLightValue_x10 = 50;
    m_AEPerFrameInfo.rAEUpdateInfo.i4BVvalue_x10 = 0;
    m_AEPerFrameInfo.rAEUpdateInfo.i4AOECompLVvalue = 50;
    m_AEPerFrameInfo.rAEUpdateInfo.i4AEState = AE_STATE_CONVERGED;
  }
  for (auto i = 0; i < ALGO_DBG_SUPPORT; ++i) {
      m_sAeFinalResult.p_ae_alg_data[i] = m_pAlgoDebugData[i];
  }

  // *pAeResultOut will be parsed to ae_output_info in AeMgrAdapt
  *pAeResultOut = &m_sAeFinalResult;
  return MTRUE;
}

/* pipe algo check Need HQC */
MINT32 AeMgr::NeedHQC() {
  if (m_rBUF_INFO.stt[LAST_STT].data() == NULL) {
    AE_LOGE("No Last STT data");
    return 0;  // no need HQC
  }
  AE_FLOW_PIPE_HQC_INFO_T rPipeCalInput;
  memset(&rPipeCalInput, 0, sizeof(AE_FLOW_PIPE_HQC_INFO_T));
  AE_FLOW_PIPE_HQC_GROUP_T rPipeCalGroup;
  memset(&rPipeCalGroup, 0, sizeof(AE_FLOW_PIPE_HQC_GROUP_T));

  // +++ pipe main in
  ae_pipe_para_group *PipeMainInGroup = &(rPipeCalGroup.PipeMainInInfoGroup);
  PipeMainInGroup->group = &(rPipeCalGroup.PipeMainInInfo[0]);
  AE_FLOW_PIPE_MAIN_IN *pPipeMainIn = &(rPipeCalInput.mPipeMainIn);

  /* ae_pipe_main_in_common */
  pPipeMainIn->mMainInDataCommon.cur_cam_id = m_i4SensorIdx;
  pPipeMainIn->mMainInDataCommon.master_cam_id = m_i4MasterCamIdx;
  PACK_INFO_IN_GROUP(PipeMainInGroup, pPipeMainIn->mMainInDataCommon,
                     ae_pipe_main_in_common, AE_PIPE_MAIN_IN_COMMON);

  if (m_rBUF_INFO.stt[LAST_STT].data() != NULL) {
    /* ae_pipe_main_in_stat */
    pPipeMainIn->mMainInDataStat.raw_stat =
               m_rBUF_INFO.stt[LAST_STT].data()->raw_stat;
    pPipeMainIn->mMainInDataStat.raw_size = sizeof(aaa_stat_raw_data);
    PACK_INFO_IN_GROUP(PipeMainInGroup, pPipeMainIn->mMainInDataStat,
                     ae_pipe_main_in_stat, AE_PIPE_MAIN_IN_STAT);

    /* ae_pipe_main_in_hqc */
    // pPipeMainIn->mMainInDataHqc.ev_idx_ori; // current no use
    copyAlgoAEExptableInfo(&(pPipeMainIn->mMainInDataHqc.ori_setting),
               &(m_rBUF_INFO.stt[LAST_STT].data()->ae_stat_info.ae_exp_table));
    memcpy(&(pPipeMainIn->mMainInDataHqc.ori_calc),
      &(m_rBUF_INFO.stt[LAST_STT].data()->ae_stat_info.ae_calc_table),
      sizeof(ae_calc_setting_tbl));
  }

  // pPipeMainIn->mMainInDataHqc.ev_idx_new; // current no use
  memcpy(&(pPipeMainIn->mMainInDataHqc.new_setting),
    &(m_pAESettingCurrent->output_setting), sizeof(ae_exp_setting_tbl));
  memcpy(&(pPipeMainIn->mMainInDataHqc.new_calc),
    &(m_pAESettingCurrent->output_calc), sizeof(ae_calc_setting_tbl));
  PACK_INFO_IN_GROUP(PipeMainInGroup, pPipeMainIn->mMainInDataHqc,
                     ae_pipe_main_in_hqc, AE_PIPE_MAIN_IN_HQC);

  // ---

  // +++ pipe main out
  ae_pipe_para_group *PipeMainOutGroup = &(rPipeCalGroup.PipeMainOutInfoGroup);
  PipeMainOutGroup->group = &(rPipeCalGroup.PipeMainOutInfo[0]);

  /* ae_pipe_main_out_hqc */
  ae_pipe_main_out_hqc rPipeOutputHqc = {0};
  PACK_INFO_IN_GROUP(PipeMainOutGroup, rPipeOutputHqc,
                     ae_pipe_main_out_hqc, AE_PIPE_MAIN_OUT_HQC);
  // ---

  ae_pipe_main(m_i4SensorIdx,
               reinterpret_cast<VOID*>(PipeMainInGroup),
               sizeof(ae_pipe_para_group),
               reinterpret_cast<VOID*>(PipeMainOutGroup),
               sizeof(ae_pipe_para_group));

  char SttTablelog[512] = {'\0'};
  if (m_rBUF_INFO.stt[LAST_STT].data() != NULL) {
    getTableLog(
      &(m_rBUF_INFO.stt[LAST_STT].data()->ae_stat_info.ae_exp_table),
      sizeof(ae_exposure_setting_table),
      &(m_rBUF_INFO.stt[LAST_STT].data()->ae_stat_info.ae_calc_table),
      sizeof(ae_calculation_setting_table),
      SttTablelog, sizeof(SttTablelog));
  }

  char capTablelog[512] = {'\0'};
  getTableLog(
      &(m_pAESettingCurrent->output_setting), sizeof(ae_exp_setting_tbl),
      &(m_pAESettingCurrent->output_calc), sizeof(ae_calc_setting_tbl),
      capTablelog, sizeof(capTablelog));

  AE_LOG(AE_LOG_LV_2, "capture feature:%s hqc_enable:%d pre%scap%s\n",
    current_capture_feature, rPipeOutputHqc.hqc_enable,
    SttTablelog, capTablelog);
  return rPipeOutputHqc.hqc_enable;
}

/* get AE to AF info */
MRESULT AeMgr::getAE2AFInfo(AEMeterArea_T rAeWinSize, AE2AFInfo_T& rAEInfo) {
  MUINT8 iYvalue = 0;
  rAEInfo.iYvalue = (MINT64)iYvalue;
  rAEInfo.i4ISO = m_rSensorCurrentInfo.u4Sensitivity;
  rAEInfo.i4IsAEStable = m_bAEStable;
  rAEInfo.i4SceneLV = getLVvalue(MTRUE);
  AE_LOG(AE_LOG_LV_2, "rAEInfo.i4SceneLV:%d\n", rAEInfo.i4SceneLV);
  rAEInfo.ishutterValue =
      m_rAESettingPreview.output_setting.table[AE_EXP_MODE_NE].exposure_ns /
      1000;
  rAEInfo.i4DeltaBV = m_i4DeltaBV;
  memset(&rAEInfo.aeBlockV, 0, sizeof(rAEInfo.aeBlockV));
  MUINT16 u2YCnt = 0;
  rAEInfo.i4AEBlockAreaYCnt = (MINT32)0;
  rAEInfo.i4IsAELocked = m_bAELock || m_bAPAELock;
  return S_AE_OK;
}

// ---

// +++ sensor relative

/* get sensor device info */
MRESULT AeMgr::getSensorDeviceInfo(ae_device_info_unit& a_rDeviceInfo) {
  a_rDeviceInfo = m_rAeHwCfgCurrent;
  return S_AE_OK;
}

/* get sensor info from HAL */
MRESULT AeMgr::setSensorInfo(MVOID* sDevice_Info,
                             MVOID* sensor_mode,
                             MVOID* bIsConfig) {
  uint32_t SensorMode = *reinterpret_cast<uint32_t*>(sensor_mode);
  MBOOL isConfig = *reinterpret_cast<MBOOL*>(bIsConfig);
  /* if getSensorInfo() is called in config state, always update sensor info
     otherwise, check if sensor mode is changed before updating */
  if (!isConfig && SensorMode == m_eSensorMode) {
    AE_LOG(AE_LOG_LV_2, "SensorDev:%d isConfig:%d SensorMode:%d\n",
           m_eSensorDev, isConfig, SensorMode);
    return S_AE_OK;
  }

  SensorModeInfo& sSensorInfo =
      *reinterpret_cast<SensorModeInfo*>(sDevice_Info);

  m_rAeHwCfgCurrent.min_gain = sSensorInfo.min_gain;
  m_rAeHwCfgCurrent.max_gain = sSensorInfo.max_gain;
  if (isConfig)
    m_rAeHwCfgCurrent.mini_iso = sSensorInfo.gain_iSO;
  m_rAeHwCfgCurrent.gain_step_unit = sSensorInfo.gain_step_unit;
  /* device info for AIShutter */
  m_rHwCfgCurrent.min_dgain = sSensorInfo.min_dgain;
  m_rHwCfgCurrent.max_dgain = sSensorInfo.max_dgain;
  m_rHwCfgCurrent.dgain_step_unit = sSensorInfo.dgain_step_unit;
  /* ************************* */
  if (sSensorInfo.bin_sum_ratio < 1) {
    m_u4BinSumRatio = 1;  // error case
    AE_LOGE("query binning ratio < 1, set m_u4BinSumRatio = 1\n");
  } else {
    m_u4BinSumRatio = sSensorInfo.bin_sum_ratio;
  }
  m_u4MaximumBinSumRatio = sSensorInfo.max_bin_sum_ratio;
  MFLOAT fTuning_ISOBase =
      (MFLOAT)m_rAeHwCfgCurrent.mini_iso *
      AE_GAIN_BASE_AFE / m_rAeHwCfgCurrent.min_gain + 0.5;

  m_rAeHwCfgCurrent.tunning_iso = fTuning_ISOBase;
  m_rAeHwCfgCurrent.iso_base =
      fTuning_ISOBase * m_u4BinSumRatio / m_u4MaximumBinSumRatio;

  m_rAeHwCfgCurrent.min_time_ns = sSensorInfo.min_time_ns;
  m_u4LineTime = sSensorInfo.line_time;
  m_i4FineIntegLine = sSensorInfo.fine_integ_line;
  m_rAeHwCfgCurrent.exp_unit_ns =
      sSensorInfo.line_time * sSensorInfo.shutter_step;

  if (sSensorInfo.real_gain_table_size <= sizeof(uint32_t) * MAX_GAIN_ANCHOR) {
    m_rGainTbl.cnt = sSensorInfo.real_gain_table_size / sizeof(uint32_t);
    memcpy(&(m_rGainTbl.table), sSensorInfo.gain_table,
           sizeof(uint32_t) * MAX_GAIN_ANCHOR);
  } else {
    AE_LOGE("real table size(%d) exceed MAX_GAIN_ANCHOR(%d)\n",
            sSensorInfo.real_gain_table_size / sizeof(uint32_t),
            MAX_GAIN_ANCHOR);
  }

  m_rAeHwCfgCurrent.max_frame_x10 = sSensorInfo.fps;
  m_rAeHwCfgCurrent.margin_time_ns = (1000 * sSensorInfo.exp_margin
                               + m_u4LineTime-1) / m_u4LineTime * m_u4LineTime;


  m_i4SensorID = sSensorInfo.sensor_id;
  m_bDeviceInfoChange = MTRUE;

  // +++ stagger
  m_u4ExpOffset_us = sSensorInfo.exp_margin;
  m_u4MaxMETime_us = sSensorInfo.max_me_time_us;
  m_u4MaxSETime_us = sSensorInfo.max_se_time_us;
  m_u4ReadoutTime_ns = sSensorInfo.rolling_shutter;
  m_eAEStaggerType = sSensorInfo.eAEStaggerType;
  // ---

  AE_LOG_LV1("Dev:%d IsConfig:%d BinRatio(cur/Max):%d/%d MinTime:%d "
         "LineTime:%d FineIntegLine:%d shutter_step:%d exp_unit_ns:%d "
         "gain_type:%d,%d gain(min/max):%d/%d mini_iso:%d iso_base:%d "
         "gain_step_unit:%d fps:%d stagger_type:%d ExpOffset_us:%d "
         "Max(ME/SE)Time_us:%d/%d ReadoutTime_ns:%d margin_time_ns:%d "
         "dgain(min/max):%d/%d dgain_step_unit:%d\n",
         m_eSensorDev, isConfig, m_u4BinSumRatio, m_u4MaximumBinSumRatio,
         m_rAeHwCfgCurrent.min_time_ns, m_u4LineTime, m_i4FineIntegLine,
         sSensorInfo.shutter_step, m_rAeHwCfgCurrent.exp_unit_ns,
         sSensorInfo.gain_type, m_rGainTbl.table[0], m_rAeHwCfgCurrent.min_gain,
         m_rAeHwCfgCurrent.max_gain, m_rAeHwCfgCurrent.mini_iso,
         m_rAeHwCfgCurrent.iso_base, m_rAeHwCfgCurrent.gain_step_unit,
         m_rAeHwCfgCurrent.max_frame_x10, m_eAEStaggerType, m_u4ExpOffset_us,
         m_u4MaxMETime_us, m_u4MaxSETime_us, m_u4ReadoutTime_ns,
         m_rAeHwCfgCurrent.margin_time_ns, m_rHwCfgCurrent.min_dgain,
         m_rHwCfgCurrent.max_dgain, m_rHwCfgCurrent.dgain_step_unit);

  return S_AE_OK;
}

/* get sensor active cycle */
MRESULT AeMgr::getAESensorActiveCycle(MINT32* i4ActiveCycle) {
  *i4ActiveCycle = m_i4IspGainDelayFrames + ISP_GAIN_DELAY_OFFSET + 1;
  AE_LOG(AE_LOG_LV_2, "SensorDev:%d Cycle:%d\n", m_eSensorDev, *i4ActiveCycle);
  return S_AE_OK;
}

/* update sensor delay info */
MRESULT AeMgr::updateSensorDelayInfo(MINT32* i4SutterDelay,
                                     MINT32* i4SensorGainDelay,
                                     MINT32* i4IspGainDelay) {
  m_i4ShutterDelayFrames = *i4IspGainDelay - *i4SutterDelay;
  m_i4SensorGainDelayFrames = *i4IspGainDelay - *i4SensorGainDelay;
  if (*i4IspGainDelay > 2) {
    m_i4IspGainDelayFrames =
        *i4IspGainDelay - ISP_GAIN_DELAY_OFFSET;  // for CQ0 1 delay frame
  } else {
    m_i4IspGainDelayFrames = 0;  // for CQ0 1 delay frame
  }

  AE_LOG(AE_LOG_LV_2,
         "SensorDev:%d m_i4ShutterDelayFrames:%d "
         "m_i4SensorGainDelayFrames:%d Isp gain:%d %d %d %d\n",
         m_eSensorDev, m_i4ShutterDelayFrames, m_i4SensorGainDelayFrames,
         m_i4IspGainDelayFrames, *i4SutterDelay, *i4SensorGainDelay,
         *i4IspGainDelay);
  return S_AE_OK;
}

// ---

/* to enable AI-Shutter */
MRESULT AeMgr::setAiShutterEnable(MBOOL bEnAiShutter) {
  if (m_bEnAiShutter != bEnAiShutter) {
    AE_LOG(AE_LOG_LV_2, "m_bEnAiShutter: %d -> %d", m_bEnAiShutter,
           bEnAiShutter);
    m_bEnAiShutter = bEnAiShutter;
  }
  return S_AE_OK;
}

MRESULT AeMgr::setAESkipCalcMechanism(AE_SKIP_CALC_TYPE eAE_SKIP_CALC_TYPE,
                                      MUINT8 u4SkipCount) {
  MUINT32 u4SkipReqNum = m_u4RequestNum + u4SkipCount;
  AE_LOG(AE_LOG_LV_3, "m_eSensorDev:%d Type:%d SkipReqNum:%d -> %d\n",
         m_eSensorDev, eAE_SKIP_CALC_TYPE, m_u4RequestNum, u4SkipReqNum);
  switch (eAE_SKIP_CALC_TYPE) {
    case E_SKIP_CALC:
      if ((MINT32)u4SkipReqNum >
          m_rAESkipCalcMechanism.i4RequestNumSkipCalc)
        m_rAESkipCalcMechanism.i4RequestNumSkipCalc = u4SkipReqNum;
      break;
    case E_SKIP_SYNC:
      if ((MINT32)u4SkipReqNum >
          m_rAESkipCalcMechanism.i4RequestNumSkipSyncCalc)
        m_rAESkipCalcMechanism.i4RequestNumSkipSyncCalc = u4SkipReqNum;
      break;
  }
  return S_AE_OK;
}
MBOOL AeMgr::getAESkipCalcDecision(AE_SKIP_CALC_TYPE eAE_SKIP_CALC_TYPE) {
  MBOOL bRet = MFALSE;
  m_bSkipCalAE = MFALSE;
  switch (eAE_SKIP_CALC_TYPE) {
    case E_SKIP_CALC:
      if ((MINT32)m_u4RequestNum <=
          m_rAESkipCalcMechanism.i4RequestNumSkipCalc) {
        bRet = MTRUE;
        m_bSkipCalAE = MTRUE;
      }
      break;
    case E_SKIP_SYNC:
      if ((MINT32)m_u4RequestNum <=
          m_rAESkipCalcMechanism.i4RequestNumSkipSyncCalc) {
        bRet = MTRUE;
      }
      break;
  }
  if (bRet)
    AE_LOG(AE_LOG_LV_2,
           "m_eSensorDev:%d Type:%d m_u4RequestNum:%d Decision:%d\n",
           m_eSensorDev, eAE_SKIP_CALC_TYPE, m_u4RequestNum,
           m_rAESkipCalcMechanism.i4RequestNumSkipCalc);
  return bRet;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/* rotate degree */
MRESULT AeMgr::setAERotateDegree(MINT32 i4RotateDegree) {
  if (m_i4RotateDegree != i4RotateDegree) {
    AE_LOG(AE_LOG_LV_2, "SensorDev:%d m_i4RotateDegree:%d->%d\n", m_eSensorDev,
           m_i4RotateDegree, i4RotateDegree);
    m_i4RotateDegree = i4RotateDegree;
  }
  return S_AE_OK;
}

/* set AE convergence speed */
MRESULT AeMgr::setAEConvergenceSpeed(MINT32 i4NewConvergenceSpeed) {
  if ((i4NewConvergenceSpeed < -10) || (i4NewConvergenceSpeed > 10)) {
    AE_LOGW("Unsupport AE Convergence Speed:%d\n", i4NewConvergenceSpeed);
    return E_AE_UNSUPPORT_MODE;
  }

  if (m_i4ConvergenceSpeed != i4NewConvergenceSpeed) {
    AE_LOG(AE_LOG_LV_2, "m_i4ConvergenceSpeed:%d->%d \n", m_i4ConvergenceSpeed,
           i4NewConvergenceSpeed);
    m_i4ConvergenceSpeed = i4NewConvergenceSpeed;
    m_bIsConvergenceSpeedChange = MTRUE;
  }
  return S_AE_OK;
}

/* set AE metering table */
MRESULT AeMgr::setAEMeteringTable(
    MINT32 i4AECustomMeteringMode,
    std::vector<MUINT8> const& sNewAEMeteringTable) {
  if (m_rBUF_INFO.stt[LAST_STT].data() == NULL) {
    AE_LOGE("AAO is null, skip.");
    return MFALSE;
  }

  if (i4AECustomMeteringMode ==
      AE_CUSTOM_METERING_TABLE_ON_CHANGE) {
    if (sNewAEMeteringTable.size() != 16 * 16) {
      AE_LOGE("Unsupport AE metering table size:%lu\n",
              sNewAEMeteringTable.size());
      return E_AE_UNSUPPORT_MODE;
    }

    // calculate the scale up ratio based on the AAO config
    int row_scale_up = 0;
    int col_scale_up = 0;

    row_scale_up = (m_u4AAOHeight) / 16;  // floor
    col_scale_up = (m_u4AAOWidth) / 16;   // floor

    AE_LOG(AE_LOG_LV_3,
           "AEMeteringTable size = %lu, "
           "m_u4AAOWidth = %d, m_u4AAOHeight = %d, "
           "row_scale_up = %d, col_scale_up = %d",
           sNewAEMeteringTable.size(), m_u4AAOWidth, m_u4AAOHeight,
           row_scale_up, col_scale_up);

    // check if m_ae_custom_metering_table_array exist
    if (!m_ae_custom_metering_table_array) {
      AE_LOGE("m_ae_custom_metering_table_array is not exist");
      return E_AE_UNSUPPORT_MODE;
    }

    // mapping metering table to aao map, ex: 16*16 --> 128*96
    for (int i = 0; i < m_u4AAOHeight; i++) {
      for (int j = 0; j < m_u4AAOWidth; j++) {
        if (((i / row_scale_up) >= 16) || ((j / col_scale_up) >= 16)) {
          m_ae_custom_metering_table_array[i * m_u4AAOWidth + j] = 0;
        } else {
          m_ae_custom_metering_table_array[i * m_u4AAOWidth + j] =
              sNewAEMeteringTable[((i / row_scale_up) * 16) +
                                  (j / col_scale_up)];
        }
      }
    }
    m_bIsAEMeteringTableChange = MTRUE;
    m_i4AE_custom_metering_table_mode = i4AECustomMeteringMode;
  } else if (i4AECustomMeteringMode ==
             AE_CUSTOM_METERING_TABLE_ON_KEEP) {
    m_i4AE_custom_metering_table_mode = i4AECustomMeteringMode;
  } else {
    if (m_i4AE_custom_metering_table_mode != i4AECustomMeteringMode) {
      m_bIsAEMeteringTableChange = MTRUE;
    }
    m_i4AE_custom_metering_table_mode = i4AECustomMeteringMode;
  }

  return S_AE_OK;
}

/* set AE shutter/ISO priority parameter */
MRESULT AeMgr::setAEPriorityParam(MBOOL bIsPriority,
                                  MINT64 i8Shutter,
                                  MINT32 i4ISO) {
  m_u4AdbISOspeed = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.ae_mgr.ISOspeed", 0);
  if (m_u4AdbISOspeed > 0) { /*ADB to set specified ISO speed*/
    AE_LOG(AE_LOG_LV_1, "ADB ISO speed SensorDev:%d u4ISOspeed:%d\n",
           m_eSensorDev, m_u4AdbISOspeed);
    bIsPriority = MTRUE;
    i8Shutter = 0;
    i4ISO = m_u4AdbISOspeed;
  }
  AE_LOG(AE_LOG_LV_2, "mode:%d shutter:%lld iso:%d\n",
             bIsPriority, i8Shutter, i4ISO);

  if (bIsPriority) {
    if (i8Shutter <= 0 && i4ISO > 0 &&
        (m_u4AEISOSpeed != i4ISO)) {  // ISO priority
      m_bShutterISOPriorityMode = MTRUE;
      m_u4AEISOSpeed = i4ISO;
      m_u8AEShutter = 0;
      m_u4PlineMappingChangeBy |= AE_PLINE_CHANGE_BY_MANUAL;
    } else if (i8Shutter > 0 && i4ISO <= 0 && (m_u8AEShutter != i8Shutter)) {
      m_u4AEISOSpeed = 0;
      m_u8AEShutter = i8Shutter;
      if (i8Shutter <= MAX_MANUAL_EXP_VALUE) {  // shutter priority
        m_bShutterISOPriorityMode = MTRUE;
        m_u4PlineMappingChangeBy |= AE_PLINE_CHANGE_BY_MANUAL;
      } else {
        m_bShutterISOPriorityMode = MFALSE;
        AE_SENSOR_PARAM_T strSensorParams;
        strSensorParams.u8ExposureTime = i8Shutter;
        uint64_t temp = (m_rCPUCalOutput.mMainOutDataExp.output_setting
                             .table[AE_EXP_MODE_NE]
                             .exposure_ns *
                         m_rCPUCalOutput.mMainOutDataExp.output_setting
                             .table[AE_EXP_MODE_NE]
                             .iso) /
                        (strSensorParams.u8ExposureTime);
        strSensorParams.u4Sensitivity = (int32_t)temp;

        if (strSensorParams.u4Sensitivity < m_rAeHwCfgCurrent.mini_iso)
          strSensorParams.u4Sensitivity = m_rAeHwCfgCurrent.mini_iso;
        strSensorParams.u8FrameDuration = strSensorParams.u8ExposureTime;
        updateAEManualSetting(strSensorParams);
      }
    }
  } else {
    if (m_bShutterISOPriorityMode) {
      m_u4PlineMappingChangeBy |= AE_PLINE_CHANGE_BY_DBKEY |
                                  AE_PLINE_CHANGE_BY_MANUAL;
    }
    m_bShutterISOPriorityMode = MFALSE;
    m_u4AEISOSpeed = 0;
    m_u8AEShutter = 0;
  }
  return S_AE_OK;
}

/* set AE clusive roi */
MRESULT AeMgr::setAEClusiveRoi(MINT32 i4AEClusiveMode,
                               std::vector<int32_t> const& sNewAEClusiveRoi) {
  if (i4AEClusiveMode == AE_CLUSIVE_ROI_ON_CHANGE) {
    if (sNewAEClusiveRoi.size() != m_u4AAOWidth * m_u4AAOHeight) {
      AE_LOGE(
          "Unsupport AE clusive roi size:%lu, "
          "m_u4AAOWidth = %d, m_u4AAOHeight = %d",
          sNewAEClusiveRoi.size(), m_u4AAOWidth, m_u4AAOHeight);
      return E_AE_UNSUPPORT_MODE;
    }

    for (int i = 0; i < m_u4AAOWidth * m_u4AAOHeight; i++) {
      m_eAERoiMap[i] = sNewAEClusiveRoi[i];
    }

    m_u1AAIEnable = MTRUE;
    m_i4AE_clusive_roi_mode = i4AEClusiveMode;
  } else if (i4AEClusiveMode == AE_CLUSIVE_ROI_ON_KEEP) {
    m_u1AAIEnable = MTRUE;
    m_i4AE_clusive_roi_mode = i4AEClusiveMode;
  } else {
    // if setAEClusiveRoi is OFF, query tuning parameter for aai config
    if (m_i4AE_clusive_roi_mode != i4AEClusiveMode) {
      getAAIcfg();
    }
    m_i4AE_clusive_roi_mode = i4AEClusiveMode;
  }
  return S_AE_OK;
}
// ---
