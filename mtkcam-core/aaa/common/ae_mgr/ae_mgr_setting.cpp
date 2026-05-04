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
#include <ae_mgr.h>

MRESULT AeMgr::UpdateSensorISPParams(ae_algo_main_out_exp& rAERealSetting,
                                     MBOOL bNeedResetIndex,
                                     MBOOL bIsofflinesync) {
  getAEState();
  /* check setting convert */
  ae_algo_main_out_exp rSettingBeforeConv;  // setting before convert
  ae_algo_main_out_exp rSettingAfterConv;   // setting after  convert
  memcpy(&rSettingBeforeConv, &rAERealSetting, sizeof(ae_algo_main_out_exp));
  memcpy(&rSettingAfterConv, &rAERealSetting, sizeof(ae_algo_main_out_exp));
  /* customized transform function: binning sum transforamtion */
  if (m_rAeHwCfgCurrent.iso_base !=
      rSettingAfterConv.output_setting.table[AE_EXP_MODE_NE].iso_base)
    getBinSumTransSetting(m_rAeHwCfgCurrent, &rSettingAfterConv);
  /* customized transform function: super night shot transforamtion */
  if (m_bSuperNightShotMode) {
    AE_LOG(AE_LOG_LV_2,
           "super night shot transforamtion, SensorDev:%d u4FrameIndex:%d "
           "input rSettingBeforeConv:%lld/%d/%d(%d) input rSettingAfterConv:"
           "%lld/%d/%d(%d)\n",
           m_eSensorDev, m_AeCustParam.u4FrameIndex,
           rSettingBeforeConv.output_setting.table[AE_EXP_MODE_NE].exposure_ns,
           rSettingBeforeConv.output_setting.table[AE_EXP_MODE_NE].afe_gain,
           rSettingBeforeConv.output_setting.table[AE_EXP_MODE_NE].isp_gain,
           rSettingBeforeConv.output_setting.table[AE_EXP_MODE_NE].iso,
           rSettingAfterConv.output_setting.table[AE_EXP_MODE_NE].exposure_ns,
           rSettingAfterConv.output_setting.table[AE_EXP_MODE_NE].afe_gain,
           rSettingAfterConv.output_setting.table[AE_EXP_MODE_NE].isp_gain,
           rSettingAfterConv.output_setting.table[AE_EXP_MODE_NE].iso);
    transSuperNightShot(&m_AeCustParam, &m_rAeHwCfgCurrent,
                        &rSettingBeforeConv);
    transSuperNightShot(&m_AeCustParam, &m_rAeHwCfgCurrent, &rSettingAfterConv);
  }
  // +++ fill in m_rSensorCurrentInfo: AE setting before convert
  if (m_u8AEShutter > 0) {
    m_rSensorCurrentInfo.u8ExposureTime = m_u8AEShutter;
  } else {
    m_rSensorCurrentInfo.u8ExposureTime =
        /*1000L **/ rSettingBeforeConv.output_setting.table[AE_EXP_MODE_NE]
            .exposure_ns;
  }
  m_rSensorCurrentInfo.u8FrameDuration =
      getFrameDuration(m_rSensorCurrentInfo.u8ExposureTime);
  if (m_u4AEISOSpeed > 0) {
    m_rSensorCurrentInfo.u4Sensitivity = m_u4AEISOSpeed;
  } else if (m_u4AEISOSpeedMode > 0) {
    m_rSensorCurrentInfo.u4Sensitivity = m_u4AEISOSpeedMode;
  } else {
    m_rSensorCurrentInfo.u4Sensitivity =
        rSettingBeforeConv.output_setting.table[AE_EXP_MODE_NE].iso;
  }
  // ---
  m_u8FrameDurationPrevious = m_rSensorCurrentInfo.u8FrameDuration;

  char Tablelog_before[512];
  char Tablelog_after[512];

  getTableLog(&(rSettingBeforeConv.output_setting),
              sizeof(rSettingBeforeConv.output_setting),
              &(rSettingBeforeConv.output_calc),
              sizeof(rSettingBeforeConv.output_calc), Tablelog_before,
              sizeof(Tablelog_before));
  getTableLog(&(rSettingAfterConv.output_setting),
              sizeof(rSettingAfterConv.output_setting),
              &(rSettingAfterConv.output_calc),
              sizeof(rSettingAfterConv.output_calc), Tablelog_after,
              sizeof(Tablelog_after));

  AE_LOG(AE_LOG_LV_2,
         "SensorDev:%d std exif(FL/EXP/ISO):%lld/%lld/%d "
         "rSettingBeforeConv:%s rSettingAfterConv:%s\n",
         m_eSensorDev, (MUINT64)m_rSensorCurrentInfo.u8FrameDuration,
         (MUINT64)m_rSensorCurrentInfo.u8ExposureTime,
         m_rSensorCurrentInfo.u4Sensitivity, Tablelog_before, Tablelog_after);

  // update last result to algo
  AE_FLOW_CPU_RESULT_GROUP_T rResultGroup = {0};
  ae_algo_ret_common last_result_common;
  last_result_common.is_manual_exp =
      ((!m_bEnableAE) || m_bSuperNightShotMode) ||
      (AE_FLOW_STATE_CAPTURE == m_eAEFlowState) ||
      (AE_FLOW_STATE_MANUAL == m_eAEFlowState) ||
      (m_eAEFlowOption & AE_FLOW_OPTION_RESTORE) ||
      (m_i4SensorIdx != m_i4MasterCamIdx) ||
      (m_bAdbAEPreviewUpdate || m_bAdbAECaptureUpdate || m_u4VerifyCase);
  last_result_common.is_reset_ev = bNeedResetIndex;
  last_result_common.ev_idx_ret = (m_rAEResetIndexSetting.bNeedResetIndex)
                                 ? m_rAEResetIndexSetting.i4ResetEvIndex_x1000
                                 : m_i4EvIndex_x1000;
  last_result_common.ev_comp_ret = (m_rAEResetIndexSetting.bNeedResetIndex)
                                  ? m_rAEResetIndexSetting.i4ResetEvComp
                                  : m_eAlgoEVcomp;
  memcpy(&(last_result_common.ret_setting), &(rSettingAfterConv.output_setting),
         sizeof(ae_exp_setting_tbl));
  memcpy(&(last_result_common.ret_calc), &(rSettingAfterConv.output_calc),
         sizeof(ae_calc_setting_tbl));
  AE_ALGO_COMMON_GROUP *ResultGroup = &(m_rResultGroup.ResultInGroup);
  CLEAR_GROUP_INFO(ResultGroup);
  PACK_INFO_IN_GROUP(ResultGroup, last_result_common,
                     ae_algo_ret_common, AE_ALGO_RESULT_COMMON);

  m_pIAeFlowCPU->setLastResult2Algo(&m_rResultGroup);
  if (bNeedResetIndex || last_result_common.is_manual_exp) {
    // Don't get AE info if algo not start yet
    if (!m_bInitAEAlgo) {
      // can be removed if algo start earlier than get init setting
      m_pIAeFlowCPU->getAEInfoForISP(m_rAEInfo, m_rPipeCust);
      copyAEInfo2Mgr(&m_rAEInfo);
    }
  }
  //
  updateAEInfo2ISP(rSettingBeforeConv, rSettingAfterConv, bIsofflinesync);
  return S_AE_OK;
}

MRESULT AeMgr::updateRTVString(ae_output_isp_info_t& rAEISPInfo) {
  MINT32 RTVStingTotalLength = 0;
  // prepare the ae_rtv property
  // strlen > 92 (include '\0') can't show
  char stringBuffer[PROPERTY_STRING_LENGTH + 1] = {'\0'};
  char tmpString[40] = {"\0"};

  if (snprintf(tmpString, sizeof(tmpString), "AE[%d]ReqNum[%d]:", m_eSensorDev,
               rAEISPInfo.u4RequestNum) < 0) {
    AE_LOG(AE_LOG_LV_1, "[%s()] sprintf error occurs", __FUNCTION__);
  }

  if (strlen(tmpString) + 1 <= PROPERTY_STRING_LENGTH) {
    strncpy(stringBuffer, tmpString, PROPERTY_STRING_LENGTH);
  } else {
    AE_LOG(AE_LOG_LV_1,
           "[%s()] error: size of tmpstring is larger than "
           "PROPERTY_STRING_LENGTH",
           __FUNCTION__);
    return E_AE_PARAMETER_ERROR;
  }

  for (int i = 0; i < RTVMAXCOUNT; i++) {
    MINT32 tmpEnum = m_rtvId[i];
    MINT32 tmpValue = 0;
    memset(tmpString, 0, sizeof(char) * 40);

    switch (tmpEnum) {
      case E_RTV_AE_SHUTTER:
        tmpValue =
            m_AEPerFrameInfo.ae_exp_table.table[AE_EXP_MODE_NE].exposure_ns /
            1000L;
        break;
      case E_RTV_AE_ANALOG_GAIN:
        tmpValue = m_AEPerFrameInfo.ae_exp_table.table[AE_EXP_MODE_NE].afe_gain;
        break;
      case E_RTV_AE_DIGITAL_GAIN:
        tmpValue = m_AEPerFrameInfo.ae_exp_table.table[AE_EXP_MODE_NE].isp_gain;
        break;
      case E_RTV_AE_ISO:
        tmpValue = m_AEPerFrameInfo.ae_exp_table.table[AE_EXP_MODE_NE].iso;
        break;
      case E_RTV_AE_LV:
        tmpValue = rAEISPInfo.i4RealLightValue_x10;
        break;
      case E_RTV_AE_STATE:
        tmpValue = m_eAEState;
        break;
      case E_RTV_AE_CWV:
        tmpValue = m_AEPerFrameInfo.rAEISPInfo.u4CWValue;
        break;
      case E_RTV_AE_INDEXF:
        // tmpValue = m_AEPerFrameInfo.rAEUpdateInfo.u4AEidxCurrentF;
        break;
      case E_RTV_AE_STABLE:
        tmpValue = m_bAEStable;
        break;
      case E_RTV_AE_FACE_NUM:
        tmpValue = rAEISPInfo.u4FaceNum;
        break;
      case E_RTV_AE_FACE_TARGET:
        // tmpValue = rAEISPInfo.u4FaceFinalTarget;
        break;
      case E_RTV_AE_FINAL_TARGET:
        tmpValue = 0;
        break;
      case E_RTV_AE_AVGY:
        tmpValue = m_AEPerFrameInfo.rAEUpdateInfo.u4AvgY;
        break;
      case E_RTV_AE_PRE_PLINE:
        // tmpValue = m_pPreviewTableCurrent->eID;
        break;
      case E_RTV_AE_CAP_PLINE:
        // tmpValue = m_pCaptureTable->eID;
        break;
      case E_RTV_AE_HDR_RATIO:
        tmpValue = m_AEPerFrameInfo.ae_calc_table.full_ratio;
        break;
      case E_RTV_AE_MAGIC_NUM:
        tmpValue = m_rBUF_INFO.last_stt_mag;
        break;
      case E_RTV_AE_HDR_ISO:
        // tmpValue is updated from ISP Mgr
        break;
      default:
        tmpEnum = E_RTV_AE_INVALID;
        tmpValue = 0;
        break;
    }
    if (tmpEnum != E_RTV_AE_INVALID && tmpEnum < E_RTV_AE_ENUM_INDEX_MAX) {
      if (snprintf(tmpString, sizeof(tmpString), "%d,%d;", tmpEnum, tmpValue) <
          0) {
        AE_LOG(AE_LOG_LV_1, "[%s()] sprintf error occurs", __FUNCTION__);
      }
      if (static_cast<int>(PROPERTY_STRING_LENGTH - strlen(stringBuffer) -
                           strlen(tmpString) - 1) >= 0)
        // need enough space to attach next string
        strncat(stringBuffer, tmpString,
                PROPERTY_STRING_LENGTH - strlen(stringBuffer) - 1);
    }
  }
  RTVStingTotalLength = strlen(stringBuffer);
  AE_LOGD_IF(m_i4DgbRtvEnable, "total(%d): %s", RTVStingTotalLength,
             stringBuffer);

  if (RTVStingTotalLength > 0) {
    AE_LOG(AE_LOG_LV_2, "AERTV : %s", stringBuffer);
    NSCam::Utils::Properties::property_set("vendor.debug.ae_rtv.data_tmp",
                                           stringBuffer);
  } else {
    AE_LOG(AE_LOG_LV_1, "AERTV : no data ");
  }

  return S_AE_OK;
}

MRESULT AeMgr::updateAEInfo2ISP(ae_algo_main_out_exp& rSettingBeforeConv,
                                ae_algo_main_out_exp& rSettingAfterConv,
                                MBOOL bIsofflinesync) {
  AE_ALGO_INFO* pAEInfo2ISP = &m_rAEInfo;

  // Update to isp tuning
  ae_output_isp_info_t rAEISPInfo;
  memset(&rAEISPInfo, 0, sizeof(ae_output_isp_info_t));
  // req & mag
  rAEISPInfo.u4RequestNum = m_u4RequestNum;
  rAEISPInfo.u4MagicNumber = m_rBUF_INFO.last_stt_mag;
  // basic AE info
  rAEISPInfo.bAEStable = m_bAEStable;
  m_bIsAESoftStable = pAEInfo2ISP->ae_soft_stable;
  rAEISPInfo.i4AESoftStable = pAEInfo2ISP->ae_soft_stable;  // for zsl
  rAEISPInfo.u4CWValue = m_u4CWVY;
  rAEISPInfo.u4AvgY = m_u4RealAvgY;
  rAEISPInfo.i4AEPureCwr = pAEInfo2ISP->ae_pure_cwr;            // for ltm
  rAEISPInfo.i4AEDynamicRange = pAEInfo2ISP->ae_dynamic_range;  // for custom
  rAEISPInfo.i4LightValue_x10 = pAEInfo2ISP->ae_lv_x10;
  rAEISPInfo.i4RealLightValue_x10 = pAEInfo2ISP->ae_lv_real_x10;
  rAEISPInfo.i4BVvalue_x10 = m_i4BVvalue;
  rAEISPInfo.i4AEComp = pAEInfo2ISP->ae_ev_comp_x1000;
  rAEISPInfo.bAELock = m_bAELock;
  rAEISPInfo.bManualAE = (m_bIsManualAE || m_bAdbAEPreviewUpdate ||
                          m_bAdbAECaptureUpdate || m_u4VerifyCase ||
                          (!m_bEnableAE));
  rAEISPInfo.bAESubsample_en = pAEInfo2ISP->ae_subsample_en;
  rAEISPInfo.i4AECacheHit_en = pAEInfo2ISP->ae_cache_hit_en;
  rAEISPInfo.i4AEEV_Diff_x1000 = pAEInfo2ISP->ae_ev_diff_x1000;
  rAEISPInfo.i4AEReachBound = pAEInfo2ISP->ae_reach_bound;
  rAEISPInfo.i4NitsMappingVal = pAEInfo2ISP->nits_mapping_val;
  rAEISPInfo.i4NitsConfVal = pAEInfo2ISP->nits_conf_val;
  // face relative
  rAEISPInfo.bAETouchEnable = pAEInfo2ISP->ae_touch_en;
  rAEISPInfo.bEnableFaceAE = pAEInfo2ISP->ae_face_en;
  rAEISPInfo.bFaceAELCELinkEnable = pAEInfo2ISP->ae_face_link_en;
  rAEISPInfo.bOTFaceTimeOutLockAE = pAEInfo2ISP->ae_face_ot_time_out;
  rAEISPInfo.u4FaceAEStable = pAEInfo2ISP->ae_face_stable;
  rAEISPInfo.u4FaceRobustStable = pAEInfo2ISP->ae_face_robust_stable;
  rAEISPInfo.uFaceState = pAEInfo2ISP->ae_face_state;
  rAEISPInfo.u4FaceNum = m_eAEFDArea.fd_win.count;
  memcpy(&(rAEISPInfo.FDArea[0]), &(m_eAEFDArea.fd_win.areas[0]),
         sizeof(AEMeterAreaInfo) * MAX_AE_METER_AREAS);
  rAEISPInfo.i4Crnt_FDY = pAEInfo2ISP->ae_face_y;
  rAEISPInfo.u4MeterFDTarget = pAEInfo2ISP->ae_face_target;
  rAEISPInfo.u4MeterFDLinkTarget = pAEInfo2ISP->ae_face_link_target;
  rAEISPInfo.u4MaxGain = pAEInfo2ISP->ae_face_link_max_gain;
  rAEISPInfo.u4FaceRobustCnt = pAEInfo2ISP->ae_face_robust_cnt;
  rAEISPInfo.u4FaceRobustTrustCnt = pAEInfo2ISP->ae_face_robust_trust_cnt;
  rAEISPInfo.u4FD_Lock_MaxCnt = pAEInfo2ISP->ae_face_lock_max_cnt;
  rAEISPInfo.u4FDDropTempSmoothCnt = pAEInfo2ISP->ae_face_drop_smooth_cnt;
  rAEISPInfo.u4OTFaceTrustCnt = pAEInfo2ISP->ae_face_ot_truct_cnt;
  for (MUINT8 i = 0; i < 3; i++) {
    rAEISPInfo.u4AE_Face_v[i] = pAEInfo2ISP->ae_face_v[i];
    rAEISPInfo.u4AE_Face_H_v[i] = pAEInfo2ISP->ae_face_h_v[i];
    rAEISPInfo.u4AE_Face_L_v[i] = pAEInfo2ISP->ae_face_l_v[i];
  }
  rAEISPInfo.i4NitsMappingVal = pAEInfo2ISP->nits_mapping_val;
  rAEISPInfo.i4NitsConfVal = pAEInfo2ISP->nits_conf_val;

  /* AI-Shutter */
  rAEISPInfo.bAiShutIsConstrained = m_u4IsAFSearching;
  rAEISPInfo.bAiShutExistMotion = m_sAiShutterCalOut.bExistMotion;
  rAEISPInfo.u4AiShutMIP = m_sAiShutterCalOut.u4MIP;
  if (rAEISPInfo.bAiShutExistMotion) {
    rAEISPInfo.u4AiShutExposuretime_us =
        m_sAiShutterCalOut.sExpoSetting.exposure_ns / 1000;
    rAEISPInfo.u4AiShutSensorGain = m_sAiShutterCalOut.sExpoSetting.afe_gain;
    rAEISPInfo.u4AiShutDGNGain = m_sAiShutterCalOut.sExpoSetting.isp_gain;
    rAEISPInfo.u4AiShutRealISOValue = m_sAiShutterCalOut.sExpoSetting.iso;
  } else {
    rAEISPInfo.u4AiShutExposuretime_us =
        rSettingBeforeConv.output_setting.table[AE_EXP_MODE_NE].exposure_ns /
        1000;
    rAEISPInfo.u4AiShutSensorGain =
        rSettingBeforeConv.output_setting.table[AE_EXP_MODE_NE].afe_gain;
    rAEISPInfo.u4AiShutDGNGain =
        rSettingBeforeConv.output_setting.table[AE_EXP_MODE_NE].isp_gain;
    rAEISPInfo.u4AiShutRealISOValue =
        rSettingBeforeConv.output_setting.table[AE_EXP_MODE_NE].iso;
  }
  // Flicker
  rAEISPInfo.i4AEFlickerEnable = pAEInfo2ISP->ae_flicker_en;
  rAEISPInfo.i4DeFlicker = pAEInfo2ISP->de_flicker;

  // ROI related
  rAEISPInfo.u4ActWinXStart = m_AEPreConfigInfo.ActWinXStart;
  rAEISPInfo.u4ActWinXEnd = m_AEPreConfigInfo.ActWinXEnd;
  rAEISPInfo.u4ActWinYStart = m_AEPreConfigInfo.ActWinYStart;
  rAEISPInfo.u4ActWinYEnd = m_AEPreConfigInfo.ActWinYEnd;

  // request of AISeq
  rAEISPInfo.u8FrameDuration_ns = m_rSensorCurrentInfo.u8FrameDuration;

  // isp7s only
#if defined(PLATFORM_ISP7S)
  rAEISPInfo.u4OverExposureRatio = pAEInfo2ISP->oe_ratio;
  rAEISPInfo.u4MeterMaxValue = pAEInfo2ISP->meter_max_value;
  AE_LOG(AE_LOG_LV_3, "(isp7s only) from algo - "
         "oe_ratio/meter_max_value:%d/%d\n",
        pAEInfo2ISP->oe_ratio, pAEInfo2ISP->meter_max_value);
#endif
  ae_exposure_setting_table* ae_exp_table = &(m_AEPerFrameInfo.ae_exp_table);
  memset(ae_exp_table, 0, sizeof(ae_exposure_setting_table));

  ae_calculation_setting_table* ae_calc_table =
      &(m_AEPerFrameInfo.ae_calc_table);
  memset(ae_calc_table, 0, sizeof(ae_calculation_setting_table));

  FillinAETable(ae_exp_table, ae_calc_table, rSettingAfterConv,
  m_rAeHwCfgCurrent, m_i4FineIntegLine, m_u4LineTime, m_u4BinSumRatio);

  // copy expousre setting table of RGB to those of W
  memcpy(&(m_AEPerFrameInfo.ae_exp_table_w), ae_exp_table,
         sizeof(ae_exposure_setting_table));
  memcpy(&(m_AEPerFrameInfo.ae_calc_table_w), ae_calc_table,
         sizeof(ae_calculation_setting_table));

  m_AEPerFrameInfo.rAEUpdateInfo.u2FrameRate_x10 = m_i4AEMaxFps;
  m_AEPerFrameInfo.rAEUpdateInfo.u8FrameDuration_ns =
      m_rSensorCurrentInfo.u8FrameDuration;

  memcpy(&(m_AEPerFrameInfo.rAEISPInfo), &rAEISPInfo,
         sizeof(ae_output_isp_info_t));  // fill in ISP P1 info
  m_AEPerFrameInfo.rAEUpdateInfo.bAEOutputValid = m_bAEOutputValid;
  m_AEPerFrameInfo.rAEUpdateInfo.bAELock = m_bAELock;
  m_AEPerFrameInfo.rAEUpdateInfo.TgCtrlRight = 0 /*pAEInfo2ISP->TgCtrlRight*/;

  m_AEPerFrameInfo.rAEUpdateInfo.bEnableRAFastConverge =
      0 /*pAEInfo2ISP->bEnableRAFastConverge*/;
  m_AEPerFrameInfo.rAEUpdateInfo.bAPAELock = m_bAPAELock;
  m_AEPerFrameInfo.rAEUpdateInfo.bIsNeedUpdateCPUstatus = MTRUE;

  memset(&m_AEPerFrameInfo.rAEUpdateInfo.pu4AEBlock[0][0], 0,
         sizeof(MUINT32) * AE_BLOCK_NO * AE_BLOCK_NO);
  m_AEPerFrameInfo.rAEUpdateInfo.u4AvgY = m_u4CWVY;
  m_AEPerFrameInfo.rAEUpdateInfo.i4AECurrentEV_x1000 = m_i4EvIndex_x1000;
  m_AEPerFrameInfo.rAEUpdateInfo.i4DeltaBV = m_i4DeltaBV;
  m_AEPerFrameInfo.rAEUpdateInfo.u4AECondition = 0;
  m_AEPerFrameInfo.rAEUpdateInfo.i2AEFaceDiffIndex = 0;  // m_i2AEFaceDiffIndex;
  m_AEPerFrameInfo.rAEUpdateInfo.i4AEMode = static_cast<MINT32>(m_eAEMode);
  m_AEPerFrameInfo.rAEUpdateInfo.i4AEState = static_cast<MINT32>(m_eAEState);
  m_AEPerFrameInfo.rAEUpdateInfo.i4BVvalue_x10 = m_i4BVvalue;
  m_AEPerFrameInfo.rAEUpdateInfo.i4AOECompLVvalue = m_i4BVvalue + 50;
  m_AEPerFrameInfo.rAEUpdateInfo.u4LuxValue_x10000 =
      10000 * pow(2, (rAEISPInfo.i4LightValue_x10 / 10 - 3));

  m_AEPerFrameInfo.rAEUpdateInfo.i4FDEVdiff_prv =
      pAEInfo2ISP->fd_nor_evdx1000_prv;
  m_AEPerFrameInfo.rAEUpdateInfo.i4TouchEVdiff = pAEInfo2ISP->tch_nor_evdx1000;
  m_AEPerFrameInfo.rAEUpdateInfo.i4EVbarEVdiff = pAEInfo2ISP->evbar_evdx1024;
  m_strAHDRInfoIn.le_ne_evdx1000 = pAEInfo2ISP->le_ne_evdx1000;
  m_strAHDRInfoIn.ne_se_evdx1000 = pAEInfo2ISP->ne_se_evdx1000;
  m_AEPerFrameInfo.rAEUpdateInfo.u4Device_max_gain = m_rAeHwCfgCurrent.max_gain;
  m_AEPerFrameInfo.rAEUpdateInfo.u4Device_mini_iso = m_rAeHwCfgCurrent.mini_iso;
  m_AEPerFrameInfo.rAEUpdateInfo.bIsAESkip = m_bIsAESkip;
  memcpy(&(m_AEPerFrameInfo.rAEUpdateInfo.rPrvAEPlineTable),
         &m_rCurrentPlineTable, sizeof(ae_pline_anchor_tbl));
  // AF
  m_AEPerFrameInfo.rAEUpdateInfo.bAEStable = m_bAEStable;
  // m_AEPerFrameInfo.rAEUpdateInfo.bAEScenarioChange =
  //    pAEInfo2ISP->bAEScenarioChange;
  m_AEPerFrameInfo.rAEUpdateInfo.bLVChangeTooMuch = isLVChangeTooMuch();
  m_AEPerFrameInfo.rAEUpdateInfo.i4AETargetEVDiff_x1000 =
      pAEInfo2ISP->ae_ev_target_diff_x1000;
  MBOOL bWaitAlgoupdate =
      (((pAEInfo2ISP->ae_face_y == 0) && m_eAEFDArea.fd_win.count) ||
       ((pAEInfo2ISP->ae_face_y) && m_eAEFDArea.fd_win.count == 0));
  m_AEPerFrameInfo.rAEUpdateInfo.i4IsAENeedConverge = bWaitAlgoupdate;

  // for SAT
  m_AEPerFrameInfo.rAEUpdateInfo.bDisplayInvalid = m_bInvalidDisplay;
  // for flicker
  m_AEPerFrameInfo.rAEUpdateInfo.i4FlickerSrcSelect =
                                 pAEInfo2ISP->flicker_src_sel;
  m_AEPerFrameInfo.rAEUpdateInfo.i4FlickerEnableDetection =
                                 pAEInfo2ISP->ae_flicker_en;
  // for AIMUB
  m_AEPerFrameInfo.rAEUpdateInfo.bIsZslSuggestion = 0;  // wait algo done
  m_AEPerFrameInfo.rAEUpdateInfo.bIsAutoDetHDR = pAEInfo2ISP->auto_det_hdr;
  m_AEPerFrameInfo.rAEUpdateInfo.i4AEComp_x1000 = pAEInfo2ISP->ae_ev_comp_x1000;
  // for AWB
  m_AEPerFrameInfo.rAEUpdateInfo.u4MidToneGain = pAEInfo2ISP->mid_tone_gain;
  // for 3AHal
  m_AEPerFrameInfo.rAEUpdateInfo.bIsDummyRequest = m_bIsDummyRequest;

  char Tablelog[512];
  getTableLog(ae_exp_table, sizeof(ae_exposure_setting_table), ae_calc_table,
              sizeof(ae_calculation_setting_table), Tablelog, sizeof(Tablelog));

  char SttTablelog[512] = {'\0'};
  if (m_rBUF_INFO.stt[LAST_STT].data() != NULL) {
    getTableLog(
      &m_rBUF_INFO.stt[LAST_STT].data()->ae_stat_info.ae_exp_table,
      sizeof(ae_exposure_setting_table),
      &m_rBUF_INFO.stt[LAST_STT].data()->ae_stat_info.ae_calc_table,
      sizeof(ae_calculation_setting_table),
      SttTablelog, sizeof(SttTablelog));
  }

  AE_LOG_LV1(
      "[%s:%d] Dev:%d F:%d Req/Mag/Fid:%d/%d/%d "
      "AVGY/AVGYF/CWV/CWR/CWS:%d/%d/%d/%d/%d "
      "EvIdx:%d Stable:%d state:%d Show:%d "
      "Mode:%d Is(Skip/Manual/Sync):%d/%d/%d "
      "Algo:%lu/%d/%d(%d) %s std_exif(FL/EXP/ISO):%lld/%lld/%d "
      "SensorMode:%d TargetMode:%d ValidExpNum:%d FaceNum:%d Lock:%d Comp:%d "
      "IsDummy:%d "
      "min/maxfps:%d/%d iso_(min/b):%d/%d Bin_R:%d "
      "BV/LV/RealLV/Lux:%d/%d/%d/%d S_2A_M:%d MIdx:%d "
      "FlkFreq:%d FLK(ALS1/ALS2):%d/%d STT%s\n",
      current_doAE_type, m_eAEFlowState, m_eSensorDev, m_u4UpdateAEInfoFrom,
      m_AEPerFrameInfo.rAEISPInfo.u4RequestNum, m_rBUF_INFO.last_stt_mag,
     static_cast<int>(m_rBUF_INFO.last_stt_fid), m_u4RealAvgY, m_u4RealAvgYFull,
      m_u4CWVY, m_u4CWRY, m_u4CWSY, m_i4EvIndex_x1000, m_bAEStable, m_eAEState,
      !m_bInvalidDisplay, m_eAEMode, m_bIsAESkip, m_bIsManualAE, m_bIsAESync,
      m_rCPUCalOutput.mMainOutDataExp.output_setting.table[AE_EXP_MODE_NE]
              .exposure_ns /
          1000,
      m_rCPUCalOutput.mMainOutDataExp.output_setting.table[AE_EXP_MODE_NE]
          .afe_gain,
      m_rCPUCalOutput.mMainOutDataExp.output_setting.table[AE_EXP_MODE_NE]
          .isp_gain,
      m_rCPUCalOutput.mMainOutDataExp.output_setting.table[AE_EXP_MODE_NE].iso,
      Tablelog,
      (MUINT64)m_rSensorCurrentInfo.u8FrameDuration,
      (MUINT64)m_rSensorCurrentInfo.u8ExposureTime,
      m_rSensorCurrentInfo.u4Sensitivity, m_eSensorMode, m_eAETargetMode,
      m_i4ValidExpNum, m_AEPerFrameInfo.rAEISPInfo.u4FaceNum, m_bAELock,
      m_AEPerFrameInfo.rAEISPInfo.i4AEComp, m_bIsDummyRequest,
      m_i4AEMinFps, m_i4AEMaxFps,
      m_rAeHwCfgCurrent.mini_iso, m_rAeHwCfgCurrent.iso_base, m_u4BinSumRatio,
      m_i4BVvalue, m_AEPerFrameInfo.rAEISPInfo.i4LightValue_x10,
      m_AEPerFrameInfo.rAEISPInfo.i4RealLightValue_x10,
      m_AEPerFrameInfo.rAEUpdateInfo.u4LuxValue_x10000, m_i4Sync2AMode,
      m_i4MasterCamIdx, m_u4FlickerFrequency,
      m_u4AiShutterFlickerMode, m_u4vHDRFlickerMode, SttTablelog);

  AE_LOG(AE_LOG_LV_2,
         "bLVCTM:%d EVD(AE/FD/Th/EVBar/Tget):%d/%d/%d/%d/%d "
         "FD(Y/T/Link):%d/%d/%d Face(C/H/L)%d/%d/%d sub/cache:%d/%d "
         "AI-St(bMotion/bIsConstrained/MIP/exp/afe/isp/iso):"
         "%d/%d/%d/%d/%d/%d\n",
         m_AEPerFrameInfo.rAEUpdateInfo.bLVChangeTooMuch,
         m_AEPerFrameInfo.rAEISPInfo.i4AEEV_Diff_x1000,
         m_AEPerFrameInfo.rAEUpdateInfo.i4FDEVdiff_prv,
         m_AEPerFrameInfo.rAEUpdateInfo.i4TouchEVdiff,
         m_AEPerFrameInfo.rAEUpdateInfo.i4EVbarEVdiff,
         m_AEPerFrameInfo.rAEUpdateInfo.i4AETargetEVDiff_x1000,
         m_AEPerFrameInfo.rAEISPInfo.i4Crnt_FDY,
         m_AEPerFrameInfo.rAEISPInfo.u4MeterFDTarget,
         m_AEPerFrameInfo.rAEISPInfo.u4MeterFDLinkTarget,
         m_AEPerFrameInfo.rAEISPInfo.u4AE_Face_v[0],
         m_AEPerFrameInfo.rAEISPInfo.u4AE_Face_H_v[0],
         m_AEPerFrameInfo.rAEISPInfo.u4AE_Face_L_v[0],
         m_AEPerFrameInfo.rAEISPInfo.bAESubsample_en,
         m_AEPerFrameInfo.rAEISPInfo.i4AECacheHit_en,
         m_AEPerFrameInfo.rAEISPInfo.bAiShutExistMotion,
         m_AEPerFrameInfo.rAEISPInfo.bAiShutIsConstrained,
         m_AEPerFrameInfo.rAEISPInfo.u4AiShutMIP,
         m_AEPerFrameInfo.rAEISPInfo.u4AiShutExposuretime_us,
         m_AEPerFrameInfo.rAEISPInfo.u4AiShutSensorGain,
         m_AEPerFrameInfo.rAEISPInfo.u4AiShutDGNGain,
         m_AEPerFrameInfo.rAEISPInfo.u4AiShutRealISOValue);
  if (m_bAutoTestEnable) {
    char CatTablelog[512] = {'\0'};
    getTableLog(ae_exp_table, sizeof(ae_exposure_setting_table),
                ae_calc_table, sizeof(ae_calculation_setting_table),
                CatTablelog, sizeof(CatTablelog), 1);
    char SttCatTablelog[512] = {'\0'};
    if (m_rBUF_INFO.stt[LAST_STT].data() != NULL) {
      getTableLog(
        &m_rBUF_INFO.stt[LAST_STT].data()->ae_stat_info.ae_exp_table,
        sizeof(ae_exposure_setting_table),
        &m_rBUF_INFO.stt[LAST_STT].data()->ae_stat_info.ae_calc_table,
        sizeof(ae_calculation_setting_table),
        SttCatTablelog, sizeof(SttCatTablelog), 2);
    }

    MINT32 i4Req = m_AEPerFrameInfo.rAEISPInfo.u4RequestNum;
    MINT32 i4Mag = m_rBUF_INFO.last_stt_mag;

    // reset req & mag when get init setting or offline sync
    if (m_eAEFlowState == AE_FLOW_STATE_INIT || bIsofflinesync) {
      i4Req = -1;
      i4Mag = -1;
    }

    int32_t stt_ev_compensate = (m_rBUF_INFO.stt[LAST_STT].data() == NULL) ?
      0 : m_rBUF_INFO.stt[LAST_STT].data()->ae_stat_info.ev_compensate;
    uint32_t u4Flash_state = (m_rBUF_INFO.stt[LAST_STT].data() == NULL) ?
      0 : m_rBUF_INFO.stt[LAST_STT].data()->flash_state;

    AE_LOGD("[CAT][AE] sensor_index:%d Req:%d Mag:%d Fid:%d AVGY:%d "
            "AVGYF:%d FlowState:%d Stable:%d MasterCamIdx:%d %s%s"
            "off_sync:%d SensorMode:%d TargetMode:%d ValidExpNum:%d Lock:%d "
            "Comp:%d stt_Comp:%d Zoom:%d ZoomRA:%d Flash:%d "
            "IsDummy:%d EEC:%d\n",
            m_i4SensorIdx, i4Req, i4Mag,
            static_cast<int>(m_rBUF_INFO.last_stt_fid), m_u4RealAvgY,
            m_u4RealAvgYFull, m_eAEFlowState, m_bAEStable,
            m_i4MasterCamIdx, CatTablelog, SttCatTablelog, bIsofflinesync,
            m_eSensorMode, m_eAETargetMode, m_i4ValidExpNum, m_bAELock,
            m_AEPerFrameInfo.rAEISPInfo.i4AEComp, stt_ev_compensate,
            m_eZoomWinInfo.bZoomChange, m_i4ZoomRatio, u4Flash_state,
            m_bIsDummyRequest, m_bExpEffectCheckEnable);
  }
  if (m_i4DgbRtvEnable)
    updateRTVString(rAEISPInfo);

  updateVHDRReconfgInfo();
  m_u4UpdateAEInfoFrom = 0;

  // check if AE exposure count equals AE valid exposure number
  int i4ValidExpNumByTargetMode = 0;
  switch (m_eAETargetMode) {
    case AE_MODE_NORMAL:
      i4ValidExpNumByTargetMode = 1;
      break;
    case AE_MODE_MSTREAM_VHDR_TARGET:
      i4ValidExpNumByTargetMode = 2;
      break;
    case AE_MODE_MSTREAM_VHDR_RTO1X_TARGET:
      i4ValidExpNumByTargetMode = 1;
      break;
    case AE_MODE_STAGGER_2EXP_TARGET:
      i4ValidExpNumByTargetMode = 2;
      break;
    case AE_MODE_STAGGER_3EXP_TARGET:
      i4ValidExpNumByTargetMode = 3;
      break;
    default:
      AE_LOGE("Invalid target mode:%d", m_eAETargetMode);
      break;
  }
  if (i4ValidExpNumByTargetMode > 0) {
    if (ae_exp_table->cnt != i4ValidExpNumByTargetMode) {
      AEE_ASSERT_AE("Req/Mag/Fid:%d/%d/%d exp_cnt(%u)/valid_exp(%d) no match!",
          m_AEPerFrameInfo.rAEISPInfo.u4RequestNum, m_rBUF_INFO.last_stt_mag,
          static_cast<int>(m_rBUF_INFO.last_stt_fid), ae_exp_table->cnt,
          i4ValidExpNumByTargetMode);
    }
  }

  return S_AE_OK;
}
MRESULT AeMgr::FillinAETable(ae_exposure_setting_table* ae_exp_table,
                             ae_calculation_setting_table* ae_calc_table,
                             ae_algo_main_out_exp& pAERealSetting,
                             ae_device_info_unit& rAeHwCfgCurrent,
                             MINT32 i4FineIntegLine,
                             MUINT32 u4LineTime,
                             MUINT32 u4BinSumRatio) {
  MUINT32 u4MinExposureLine = 0;
  MUINT32 u4ValidLineStep = 1;
  if (i4FineIntegLine != 0) {
    u4MinExposureLine = 1000 * rAeHwCfgCurrent.min_time_ns / u4LineTime;
    u4ValidLineStep = 1000 * rAeHwCfgCurrent.exp_unit_ns / u4LineTime;
    m_u8DummyExposureLine = 1000L * m_u8DummyExposureNs / m_u4LineTime;
  } else {
    u4MinExposureLine = rAeHwCfgCurrent.min_time_ns / u4LineTime;
    u4ValidLineStep = rAeHwCfgCurrent.exp_unit_ns / u4LineTime;
    m_u8DummyExposureLine = m_u8DummyExposureNs / m_u4LineTime;
  }
  for (int i = AE_EXP_MODE_VVLE_T; i < AE_EXP_MODE_MAX_T; i++) {
    // ae_exp_setting_tbl
    ae_exp_table->table[i].mode =
        pAERealSetting.output_setting.table[i].mode;
    ae_exp_table->table[i].ev = pAERealSetting.output_setting.table[i].ev;
    ae_exp_table->table[i].exposure_ns =
        pAERealSetting.output_setting.table[i].exposure_ns;
    if (i4FineIntegLine != 0) {
      ae_exp_table->table[i].exposure_line =
          1000 * pAERealSetting.output_setting.table[i].exposure_ns /
          u4LineTime;
    } else {
      ae_exp_table->table[i].exposure_line =
          pAERealSetting.output_setting.table[i].exposure_ns / u4LineTime;
    }
    ae_exp_table->table[i].afe_gain =
        pAERealSetting.output_setting.table[i].afe_gain;
    ae_exp_table->table[i].isp_gain =
        pAERealSetting.output_setting.table[i].isp_gain;
    ae_exp_table->table[i].iris =
        pAERealSetting.output_setting.table[i].iris;
    ae_exp_table->table[i].iso = pAERealSetting.output_setting.table[i].iso;
    ae_exp_table->table[i].iso_base =
        pAERealSetting.output_setting.table[i].iso_base;
    // gainRA_x100 = 100 * SG * DG * m_u4BinSumRatio for isp tuning mapping
    if (u4BinSumRatio < 1000) {
      ae_exp_table->table[i].gainRA_x100 =
          100 *
          ((DOUBLE)ae_exp_table->table[i].afe_gain *
           ae_exp_table->table[i].isp_gain / AE_GAIN_BASE_ISP) /
          AE_GAIN_BASE_AFE * u4BinSumRatio;
    } else {
      ae_exp_table->table[i].gainRA_x100 =
          100 *
          ((DOUBLE)ae_exp_table->table[i].afe_gain *
           ae_exp_table->table[i].isp_gain / AE_GAIN_BASE_ISP) /
          AE_GAIN_BASE_AFE * u4BinSumRatio / 1000;
    }
    ae_exp_table->table[i].min_iso = m_rAeHwCfgCurrent.mini_iso;
    // ae_calc_setting_tbl
    ae_calc_table->table[i].mode = pAERealSetting.output_calc.table[i].mode;
    ae_calc_table->table[i].ratio =
        pAERealSetting.output_calc.table[i].ratio;
    ae_calc_table->table[i].dcg_gain =
        pAERealSetting.output_calc.table[i].dcg_gain;

    // check if current exposure line is the multiple integer of valid line step
    if (((ae_exp_table->table[i].exposure_line - u4MinExposureLine) %
             u4ValidLineStep !=
         0) &&
        (ae_exp_table->table[i].exposure_ns >= rAeHwCfgCurrent.min_time_ns)) {
      AE_LOGW(
          "WARNING: current exposure line is not the multiple integer of valid"
          " line step: "
          "index:%d curExpLine/minExpLine/ValidLineStep:%lu/%d/%d\n",
          i, ae_exp_table->table[i].exposure_line, u4MinExposureLine,
          u4ValidLineStep);
    }
  }
  ae_exp_table->cnt = pAERealSetting.output_setting.cnt;
  ae_calc_table->cnt = pAERealSetting.output_calc.cnt;
  // prevent full_ratio is zero
  ae_calc_table->full_ratio = (pAERealSetting.output_calc.full_ratio < 1000)
                                  ? 1000
                                  : pAERealSetting.output_calc.full_ratio;

  return S_AE_OK;
}

MBOOL AeMgr::updateVHDRReconfgInfo() {
  AE_VHDRReconfigInfo_T* p =
      &(m_AEPerFrameInfo.rAEUpdateInfo.ae_vhdr_reconfig_info);

  // Exp/ISO info
  p->u4Dr_Ratio = m_rAEInfo.dr_ratio;
  // ae info
  p->i4BVvalue = m_i4BVvalue;
  p->u4ConvergeState = m_rAEInfo.converge_state;
  // sensor info
  p->u4BinSumRatio = m_u4BinSumRatio;
  // flicker info
  p->bIsFlickerActive = 1;    // m_bIsFlickerScoreActive;
  p->i4Flicker50HzScore = 2;  // m_i4Flicker50HzScore;
  p->i4Flicker60HzScore = 3;  // m_i4Flicker60HzScore;
  p->i4FlickerResult = 4;     // m_u4AiShutterFlickerMode;
  p->i4DeFlicker = m_rAEInfo.de_flicker;
  p->i4FlickerFrequency = m_u4FlickerFrequency;

  // seamless smooth
  p->i4AESeamlessSmoothResult = m_rAEInfo.ae_seamless_result;
  // seamless next Exp/ISO info
  p->u4NextLEExpo = m_rAEInfo.next_le_exp;
  p->u4NextLE_Real_ISO = m_rAEInfo.next_le_iso;
  p->u4NextMEExpo = m_rAEInfo.next_me_exp;
  p->u4NextME_Real_ISO = m_rAEInfo.next_me_iso;
  p->u4NextSEExpo = m_rAEInfo.next_se_exp;
  p->u4NextSE_Real_ISO = m_rAEInfo.next_se_iso;
  p->u4NextVSEExpo = m_rAEInfo.next_vse_exp;
  p->u4NextVSE_Real_ISO = m_rAEInfo.next_vse_iso;
  p->seam_tun_para = m_rAEInfo.seam_tun_para;
  p->i4CurExpNum = m_rAEInfo.cur_exp_num;

  AE_LOG(
      AE_LOG_LV_2,
      "m_eSensorDev:%d SmoothResult:%d ConvergeState:%d "
      "Ratio(Dr/Bin):%d/%d "
      "next(LE/ME/SE/VSE)[Exp/ISO]:[%d/%d/%d/%d]/[%d/%d/%d/%d] "
      "flicker(Active/50HzScore/60HzScore/Result/DeFlicker/Freq.):%d/%d/%d/%d/"
      "%d/%d BV:%d seam_tun_para:%p exp_num:%d\n",
      m_eSensorDev, p->i4AESeamlessSmoothResult, p->u4ConvergeState,
      p->u4Dr_Ratio, p->u4BinSumRatio, p->u4NextLEExpo, p->u4NextMEExpo,
      p->u4NextSEExpo, p->u4NextVSEExpo, p->u4NextLE_Real_ISO,
      p->u4NextME_Real_ISO, p->u4NextSE_Real_ISO, p->u4NextVSE_Real_ISO,
      p->bIsFlickerActive, p->i4Flicker50HzScore, p->i4Flicker60HzScore,
      p->i4FlickerResult, p->i4DeFlicker, p->i4FlickerFrequency, p->i4BVvalue,
      p->seam_tun_para, p->i4CurExpNum);

  return 0;
}

MUINT32 AeMgr::transBinSumAlignGainList(MUINT32 u4AfeGain, MUINT32 u4IspGain) {
  ae_device_gain_tbl* gain_tbl = &m_rGainTbl;
  MUINT32 u4IndexMin = 0;
  MUINT32 u4IndexMax = 0;
  MUINT32 u4Middle = 0;  // init seed
  if (gain_tbl->cnt != 0) {
    // init
    u4IndexMax = gain_tbl->cnt - 1;
    u4Middle = (u4IndexMax - u4IndexMin) >> 1;
    AE_LOG(AE_LOG_LV_2, "init u4IndexMin: %d u4IndexMax: %d u4Middle: %d\n",
           u4IndexMin, u4IndexMax, u4Middle);
    // binary search
    while ((u4IndexMax - u4IndexMin) > 1) {
      if (gain_tbl->table[u4Middle] == u4AfeGain)
        break;
      if (gain_tbl->table[u4Middle] > u4AfeGain)
        u4IndexMax = u4Middle;
      else
        u4IndexMin = u4Middle;
      AE_LOG(AE_LOG_LV_3, "gain tbl: %d u4AfeGain: %d\n",
             gain_tbl->table[u4Middle], u4AfeGain);

      u4Middle = (u4IndexMax + u4IndexMin) >> 1;
      AE_LOG(AE_LOG_LV_3, "u4IndexMin: %d u4IndexMax: %d u4Middle: %d\n",
             u4IndexMin, u4IndexMax, u4Middle);
    }
    // check isp gain to find min. diff. sensor gain
    AE_LOG(AE_LOG_LV_2,
           "u4Middle: %d compare gain tbl: %d/%d target u4AfeGain: %d\n",
           u4Middle, gain_tbl->table[u4Middle], gain_tbl->table[u4Middle + 1],
           u4AfeGain);
    // u4IspGain/(gain_tbl->table[u4Middle + 1]/u4AfeGain) >= AE_GAIN_BASE_ISP
    if ((MUINT64)u4IspGain * u4AfeGain >=
        (MUINT64)gain_tbl->table[u4Middle + 1] * AE_GAIN_BASE_ISP) {
      if (ABS((MINT32)gain_tbl->table[u4Middle] - (MINT32)u4AfeGain) <=
          ABS((MINT32)gain_tbl->table[u4Middle + 1] - (MINT32)u4AfeGain))
        u4AfeGain = gain_tbl->table[u4Middle];
      else
        u4AfeGain = gain_tbl->table[u4Middle + 1];
    } else {
      u4AfeGain = gain_tbl->table[u4Middle];
    }
  } else {
    AE_LOG(AE_LOG_LV_2, "gain_tbl null,bypass u4AfeGain \n");
  }
  return u4AfeGain;
}
MRESULT AeMgr::getBinSumTransSetting(ae_device_info_unit& rAeHwCfgCurrent,
                                     ae_algo_main_out_exp* pAERealSetting) {
  AE_LOG(AE_LOG_LV_2, "AE_EXP_MODE_NE iso_base:%d\n",
         pAERealSetting->output_setting.table[AE_EXP_MODE_NE].iso_base);
  // === protection
  if (pAERealSetting->output_setting.table[AE_EXP_MODE_NE].iso_base == 0) {
    // replace with 1x Gain
    pAERealSetting->output_setting.table[AE_EXP_MODE_NE].iso_base =
        rAeHwCfgCurrent.iso_base;
  }
  MFLOAT f4Magnification =
      (MFLOAT)pAERealSetting->output_setting.table[AE_EXP_MODE_NE].iso_base /
      (MFLOAT)rAeHwCfgCurrent.iso_base;
  // Max sensor gain
  MUINT32 u4MaxAfeGain = rAeHwCfgCurrent.max_gain;
  MUINT32 u4TargetAfeGain = 0;
  MUINT64 u8ISOBase_1xGain = rAeHwCfgCurrent.iso_base,
          u8AfeGain = 0, u8IspGain = 0;
  ae_exp_setting_tbl* ae_exp_table = &(pAERealSetting->output_setting);
  ae_device_gain_tbl* gain_tbl = &m_rGainTbl;

  if (f4Magnification == 1)
    return S_AE_OK;
  AE_LOG(AE_LOG_LV_2, "f4Magnification:%f u4MaxAfeGain:%d\n", f4Magnification,
         u4MaxAfeGain);

  /* new scheme of binning sum transform:
       modify exposure parameters by multiplying (pre iso_base / cur iso_base
     )*/
  for (int i = AE_EXP_MODE_VVLE; i < AE_EXP_MODE_MAX; i++) {
    if (ae_exp_table->table[i].mode <= 0)
      continue;
    u4TargetAfeGain = (ae_exp_table->table[i].afe_gain) * f4Magnification;
    if (u4TargetAfeGain >= u4MaxAfeGain) {
      ae_exp_table->table[i].isp_gain *=
          ((MFLOAT)u4TargetAfeGain / (MFLOAT)u4MaxAfeGain);
      ae_exp_table->table[i].afe_gain = u4MaxAfeGain;
    } else {
      AE_LOG(AE_LOG_LV_3, "Target trans. u4AfeGain: %d \n", u4TargetAfeGain);
      if (gain_tbl->cnt != 0)
        ae_exp_table->table[i].afe_gain = transBinSumAlignGainList(
            u4TargetAfeGain, ae_exp_table->table[i].isp_gain);
      else
        ae_exp_table->table[i].afe_gain = u4TargetAfeGain;
      ae_exp_table->table[i].isp_gain *=
          ((MFLOAT)u4TargetAfeGain / (MFLOAT)ae_exp_table->table[i].afe_gain);
      AE_LOG(AE_LOG_LV_3, "after AlignGainList u4AfeGain: %d u4IspGain: %d \n",
             ae_exp_table->table[i].afe_gain, ae_exp_table->table[i].isp_gain);
    }
    // update ISO
    u8AfeGain = ae_exp_table->table[i].afe_gain;
    u8IspGain = ae_exp_table->table[i].isp_gain;
    ae_exp_table->table[i].iso = (u8ISOBase_1xGain * u8AfeGain * u8IspGain) /
                                 AE_GAIN_BASE_ISP / AE_GAIN_BASE_AFE;
    // update ISO_Base
    ae_exp_table->table[i].iso_base = rAeHwCfgCurrent.iso_base;
  }

  char Tablelog[512];
  getTableLog(&(pAERealSetting->output_setting),
              sizeof(pAERealSetting->output_setting),
              &(pAERealSetting->output_calc),
              sizeof(pAERealSetting->output_calc), Tablelog, sizeof(Tablelog));

  AE_LOG(
      AE_LOG_LV_2,
      "SensorDev:%d after binning sum transform:%s ISO_base:%d\n",
      m_eSensorDev, Tablelog, rAeHwCfgCurrent.iso_base);
  return S_AE_OK;
}

MINT64 AeMgr::getFrameDuration(MUINT64 u8ExposureTime) {
  MINT64 u8FrameRateX100 = (MINT64) 100 * m_i4AEMaxFps;
  MINT64 u8FrameDuration =
      (u8FrameRateX100 == 0) ? 33000000L : 1000500000000L / u8FrameRateX100;
  if (u8ExposureTime > u8FrameDuration)
    u8FrameDuration = u8ExposureTime;
  return u8FrameDuration;
}

MRESULT AeMgr::updateDualCamAESetting(
    MBOOL bIsMasterCam, DUALCAM_AE_SETTING_UPDATE_TYPE update_type) {
  if (m_pAESettingCurrent == NULL) {
    AE_LOGW(
        "warning: m_pAESettingCurrent is NULL, assign m_rAESettingPreview as "
        "default\n");
    m_pAESettingCurrent = &m_rAESettingPreview;
  }

  if (update_type == ONLINE_SYNC) {
    // in online sync phase and master has been calculated with aao,
    // disable invalid display of all cams
    m_bInvalidDisplay = MFALSE;
  } else if (update_type == OFFLINE_SYNC && !bIsMasterCam) {
    // in offline sync phase,
    // enable invalid display of all cams except master
    m_bInvalidDisplay = MTRUE;
  }

  UpdateSensorISPParams(*m_pAESettingCurrent, !bIsMasterCam,
                        update_type == OFFLINE_SYNC);

  AE_LOG(AE_LOG_LV_2,
         "update_type:%d isMasterCam:%d "
         "Delay(Max/EXP/AFE/ISP):%d/%d/%d/%d\n",
         update_type, bIsMasterCam, m_i4MaxDelayFrames,
         m_i4ShutterDelayFrames,
         m_i4SensorGainDelayFrames, m_i4IspGainDelayFrames);

  return S_AE_OK;
}


MRESULT AeMgr::getAEState() {
  // AE state control
  if (m_bIsManualAE) {
    m_eAEState = AE_STATE_INACTIVE;
  } else if (m_bExtSetConverge) {
    m_eAEState = AE_STATE_CONVERGED;
  } else if (m_bAPAELock) {
    m_eAEState = AE_STATE_LOCKED;
  } else if (m_eAEFlowState == AE_FLOW_STATE_PRECAP) {
    m_eAEState = AE_STATE_PRECAPTURE;
  } else if (m_bAEStable || m_u4AEMgrStateCPU == AE_MGR_STATE_DOCAPAE) {
    // TO DO: if (m_eAEFlowState == AE_FLOW_STATE_CAPTURE)
    // (for ITS) force assign AE state as CONVERGED when capture
    m_eAEState = AE_STATE_CONVERGED;
  } else {
    m_eAEState = AE_STATE_SEARCHING;
  }

  AE_LOG(AE_LOG_LV_2, "aeState:%d manualAE:%d extSetConverge:%d "
           "aeFlowState:%d APAELock:%d aeStable:%d aeMgrStateCPU:%d\n",
           m_eAEState, m_bIsManualAE, m_bExtSetConverge,
           m_eAEFlowState, m_bAPAELock, m_bAEStable, m_u4AEMgrStateCPU);
  return S_AE_OK;
}
