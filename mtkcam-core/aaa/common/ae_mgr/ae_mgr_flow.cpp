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

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++//
//                   prepare AE algo common information                       //
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++//

int AE_ALGO_LOGD(const char* format, ...) {
  char buffer[1024];
  va_list args;
  va_start(args, format);
  int len = vsnprintf(buffer, sizeof(buffer), format, args);
  if (len < 0) {
    CAM_ULOGMD("Err using AE_ALGO_LOGD, len:%d", len);
  } else {
    CAM_ULOGMD("%.*s", (MUINT32)len, buffer);
  }
  va_end(args);
  return 0;
}

int AE_ALGO_LOGI(const char* format, ...) {
  char buffer[1024];
  va_list args;
  va_start(args, format);
  int len = vsnprintf(buffer, sizeof(buffer), format, args);
  if (len < 0) {
    CAM_ULOGMI("Err using AE_ALGO_LOGD, len:%d", len);
  } else {
    CAM_ULOGMI("%.*s", (MUINT32)len, buffer);
  }
  va_end(args);
  return 0;
}

/* set flicker frequency decided by flicker algo */
MRESULT AeMgr::setFlickerFrequency(MUINT32 newFlickerFrequency) {
  if (newFlickerFrequency != m_u4FlickerFrequency) {
    if (m_bAELock) {
      AE_LOG(AE_LOG_LV_1, "AE lock, not changed\n");
    } else {
      AE_LOG(AE_LOG_LV_2, "flicker frequency changed: %u -> %u\n",
        m_u4FlickerFrequency, newFlickerFrequency);
      m_bRequestMetaChange = MTRUE;
      m_u4FlickerFrequency = newFlickerFrequency;
    }
  }
  return S_AE_OK;
}

/* prepare initialization information for AE algo */
MRESULT AeMgr::prepareAlgoInitInfo(AE_FLOW_ALGO_INIT* pInfo,
                                   AE_ALGO_COMMON_GROUP* InitInfoGroup) {
  CLEAR_GROUP_INFO(InitInfoGroup);
  memset(pInfo, 0, sizeof(AE_FLOW_ALGO_INIT));
  /* ae_algo_init_ext_func */
  pInfo->mInitDataExtFunc.func_set.print = &AE_ALGO_LOGD;
  pInfo->mInitDataExtFunc.func_set.printi = &AE_ALGO_LOGI;
  PACK_INFO_IN_GROUP(InitInfoGroup, pInfo->mInitDataExtFunc,
                     ae_algo_init_ext_func, AE_ALGO_INIT_EXT_FUNC);

  return S_AE_OK;
}

/* prepare initialization information for default AE algo */
MRESULT AeMgr::prepareAlgoInitSettingInfo(AE_FLOW_ALGO_INIT* pInfo,
                                          AE_ALGO_COMMON_GROUP* InitInfoGroup) {
  CLEAR_GROUP_INFO(InitInfoGroup);
  memset(pInfo, 0, sizeof(AE_FLOW_ALGO_INIT));
  /* ae_algo_init_common */
  pInfo->mInitDataCommon.ae_full_init = m_bInitAEAlgo;
  pInfo->mInitDataCommon.aao_max_block_width = m_u4AAOWidth;
  pInfo->mInitDataCommon.aao_max_block_height = m_u4AAOHeight;
  PACK_INFO_IN_GROUP(InitInfoGroup, pInfo->mInitDataCommon,
                     ae_algo_init_common, AE_ALGO_INIT_COMMON);

  /* ae_algo_init_ctrl */
  pInfo->mInitDataCtrl.ev_idx = m_i4EvIndex_x1000;
  pInfo->mInitDataCtrl.ev_comp = m_eAlgoEVcomp;
  PACK_INFO_IN_GROUP(InitInfoGroup, pInfo->mInitDataCtrl,
                     ae_algo_init_ctrl, AE_ALGO_INIT_CTRL);

  /* ae_algo_init_nvram */
  ae_algo_init_nvram* dst_key = &(pInfo->mInitDataNvram);
  FillInMappingKey(*dst_key, m_rAEMapKey);
  pInfo->mInitDataNvram.map_path =
      sqlitemod::getDBPathFromInstall(m_pCustomDBPath);
  pInfo->mInitDataNvram.param_path =
      sqlitemod::getDBPathFromInstall<db_kIdx_ae>(m_pCustomDBPath);
  PACK_INFO_IN_GROUP(InitInfoGroup, pInfo->mInitDataNvram,
                     ae_algo_init_nvram, AE_ALGO_INIT_NVRAM);

  return S_AE_OK;
}

MRESULT AeMgr::prepareExtExpInputInfo(AE_FLOW_ALGO_EXT_EXP_IN* pInfo,
                                      AE_ALGO_COMMON_GROUP* ExtInInfoGroup,
                                      MINT32 i4InputEv,
                                      MUINT32 u4MiniFPS) {
  CLEAR_GROUP_INFO(ExtInInfoGroup);
  memset(pInfo, 0, sizeof(AE_FLOW_ALGO_EXT_EXP_IN));

  pInfo->mExpDataCommon.target_mode = m_eAETargetMode;
  PACK_INFO_IN_GROUP(ExtInInfoGroup, pInfo->mExpDataCommon,
                     ae_ext_exp_common, AE_EXT_EXP_COMMON);

  pInfo->mExpDataCtrl.ev_idx = i4InputEv;
  pInfo->mExpDataCtrl.mini_fps = u4MiniFPS / 10;  // assume iuput fps 10x
  PACK_INFO_IN_GROUP(ExtInInfoGroup, pInfo->mExpDataCtrl,
                     ae_ext_exp_ctrl_in, AE_EXT_EXP_CTRL_IN);

  pInfo->mExpDataDevice.device_info = &m_rAeHwCfgCurrent;
  pInfo->mExpDataDevice.gain_tbl = &m_rGainTbl;
  PACK_INFO_IN_GROUP(ExtInInfoGroup, pInfo->mExpDataDevice,
                     ae_ext_exp_device_in, AE_EXT_EXP_DEVICE_IN);

  pInfo->mExpDataFlk.flicker_freq = m_u4FlickerFrequency;
  PACK_INFO_IN_GROUP(ExtInInfoGroup, pInfo->mExpDataFlk,
                     ae_ext_exp_flk_in, AE_EXT_EXP_FLICKER_IN);

  // pInfo->mExtInData.mExpDataNvram
  memcpy(&(pInfo->mExpDataPline.pline_info), &m_rCurrentPlineTable,
         sizeof(ae_pline_anchor_tbl));
  PACK_INFO_IN_GROUP(ExtInInfoGroup, pInfo->mExpDataPline,
                     ae_ext_exp_pline_in, AE_EXT_EXP_PLINE_IN);

  pInfo->mExpDataStagger.init_ratio = m_u4FullRatio;
  pInfo->mExpDataStagger.valid_exp_num = m_i4ValidExpNum;
  pInfo->mExpDataStagger.exp_offset_us = m_u4ExpOffset_us;
  pInfo->mExpDataStagger.max_me_time_us = m_u4MaxMETime_us;
  pInfo->mExpDataStagger.max_se_time_us = m_u4MaxSETime_us;
  pInfo->mExpDataStagger.readout_time_ns = m_u4ReadoutTime_ns;
  pInfo->mExpDataStagger.cit_margin_ns = m_u4ExpOffset_us;
  pInfo->mExpDataStagger.stagger_type = m_eAEStaggerType;

  PACK_INFO_IN_GROUP(ExtInInfoGroup, pInfo->mExpDataStagger,
                     ae_ext_exp_stagger_in, AE_EXT_EXP_STAGGER_IN);

  return S_AE_OK;
}

MRESULT AeMgr::prepareExtMshotInputInfo(ae_algo_main_out_exp* CapSetting,
                                        AE_FLOW_ALGO_EXT_MSHOT_IN* pInfo,
                                        AE_ALGO_COMMON_GROUP* ExtInInfoGroup) {
  CLEAR_GROUP_INFO(ExtInInfoGroup);
  /* group ext input info */
  memset(pInfo, 0, sizeof(AE_FLOW_ALGO_EXT_MSHOT_IN));

  pInfo->mMshotDataCommon.bv_x1000 = m_i4BVvalue_x1000;
  pInfo->mMshotDataCommon.mini_fps = m_i4AEMinFps;
  PACK_INFO_IN_GROUP(ExtInInfoGroup, pInfo->mMshotDataCommon,
                     ae_ext_mshot_common, AE_EXT_MSHOT_COMMON);

  ae_ext_mshot_nvram_in *dst_key = &(pInfo->mMshotDataNvram);
  FillInMappingKey(*dst_key, m_rAEMapKey);
  pInfo->mMshotDataNvram.map_path =
      sqlitemod::getDBPathFromInstall(m_pCustomDBPath);
  pInfo->mMshotDataNvram.param_path =
      sqlitemod::getDBPathFromInstall<db_kIdx_ae>(m_pCustomDBPath);
  PACK_INFO_IN_GROUP(ExtInInfoGroup, pInfo->mMshotDataNvram,
                     ae_ext_mshot_nvram_in, AE_EXT_MSHOT_NVRAM_IN);
  pInfo->mMshotDataDevice.device_info = &m_rAeHwCfgCurrent;
  pInfo->mMshotDataDevice.gain_tbl = &m_rGainTbl;
  PACK_INFO_IN_GROUP(ExtInInfoGroup, pInfo->mMshotDataDevice,
                     ae_ext_mshot_device_in, AE_EXT_MSHOT_DEVICE_IN);

  pInfo->mMshotDataFlk.flicker_freq = m_u4FlickerFrequency;
  PACK_INFO_IN_GROUP(ExtInInfoGroup, pInfo->mMshotDataFlk,
                     ae_ext_mshot_flk_in, AE_EXT_MSHOT_FLICKER_IN);

  memcpy(&(pInfo->mMshotDataFace.fd_win), &(m_eAEFDArea.fd_win),
            sizeof(ae_metering_fd_area));
  PACK_INFO_IN_GROUP(ExtInInfoGroup, pInfo->mMshotDataFace,
                     ae_ext_mshot_face, AE_EXT_MSHOT_FACE_IN);
  if (m_rBUF_INFO.stt[LAST_STT].data() != NULL) {
    pInfo->mMshotDataStat.raw_stat =
      m_rBUF_INFO.stt[LAST_STT].data()->raw_stat;
    pInfo->mMshotDataStat.raw_size =
      m_rBUF_INFO.stt[LAST_STT].data()->raw_stat_size;
    PACK_INFO_IN_GROUP(ExtInInfoGroup, pInfo->mMshotDataStat,
                       ae_ext_mshot_stat_in, AE_EXT_MSHOT_STAT_IN);
  }

  memcpy(&(pInfo->mMshotDataRefer.out_setting), &(CapSetting->output_setting),
         sizeof(ae_exp_setting_tbl));
  memcpy(&(pInfo->mMshotDataRefer.out_calc), &(CapSetting->output_calc),
         sizeof(ae_calc_setting_tbl));
  PACK_INFO_IN_GROUP(ExtInInfoGroup, pInfo->mMshotDataRefer,
                     ae_ext_mshot_refer_in, AE_EXT_MSHOT_REFER_IN);

  return S_AE_OK;
}

/* prepare frame sync information for AE algo */
MRESULT AeMgr::prepareAlgoFrameInfo(AE_FLOW_ALGO_PER_FRAME* pInfo,
                                    AE_ALGO_COMMON_GROUP* PerframeInfoGroup) {
  CLEAR_GROUP_INFO(PerframeInfoGroup);
  char logString[1024] = {"\0"};
  char tmpString[128] = {"\0"};

  memset(pInfo, 0, sizeof(AE_FLOW_ALGO_PER_FRAME));
  /* ae_algo_pf_common */
  pInfo->mPfDataCommon.req_num = m_u4RequestNum;
  pInfo->mPfDataCommon.mag_num = m_rBUF_INFO.last_stt_mag;
  PACK_INFO_IN_GROUP(PerframeInfoGroup, pInfo->mPfDataCommon,
                     ae_algo_pf_common, AE_ALGO_PER_FRAME_COMMON);
  // pInfo->ae_fps_max = m_i4AEMaxFps;
  // pInfo->ae_fps_min = m_i4AEMinFps;
  // pInfo->i4DeltaSensitivityIdx = m_i4DeltaSensitivityIdx;
  // pInfo->i4DeltaBVIdx          = m_i4DeltaBVIdx;
  /* ae_algo_pf_ctrl: assign AE control info */
  pInfo->mPfDataCtrl.ae_state = (AE_STATE_ENUM)(getAEAlgoState());
  pInfo->mPfDataCtrl.cycle_cnt = m_i4MaxDelayFrames + 1;
  pInfo->mPfDataCtrl.ev_comp = m_eAPEVcomp;
  pInfo->mPfDataCtrl.is_lock =
      (m_bAPAELock || m_bAdbAELock | m_bLockExposureSetting) ? MTRUE : MFALSE;

  bool is_stat_invalid = (m_rBUF_INFO.stt[LAST_STT].data() == NULL) ? true :
    m_rBUF_INFO.stt[LAST_STT].data()->ae_stat_info.is_stat_invalid;
  pInfo->mPfDataCtrl.is_calculate = !(!m_bEnableAE || m_bIsManualAE ||
                                      m_bFDSkipCalAE ||
                                      getAESkipCalcDecision(E_SKIP_CALC) ||
                                      is_stat_invalid ||
                                      m_bAdbAEPreviewUpdate ||
                                      m_bAdbAECaptureUpdate ||
                                      m_u4VerifyCase);
  pInfo->mPfDataCtrl.is_stat_invalid = is_stat_invalid;
  m_bIsAESkip = !(pInfo->mPfDataCtrl.is_calculate);
  // check ae calc or not
  m_bAEOutputValid = pInfo->mPfDataCtrl.is_calculate;
  // pInfo->mPfDataCtrl.is_slow_motion = m_bEnSWBuffMode;
  pInfo->mPfDataCtrl.is_af_doing = m_u4IsAFSearching;
  pInfo->mPfDataCtrl.af_ev_diff = m_u4AfEvDiff_x1000;
  pInfo->mPfDataCtrl.is_sub_sample = (m_i4SubsampleSync > 0)
                                         ? AE_ALGO_CENTRAL_CTRL_CALC
                                         : AE_ALGO_CENTRAL_CTRL_SKIP;
  PACK_INFO_IN_GROUP(PerframeInfoGroup, pInfo->mPfDataCtrl,
                     ae_algo_pf_ctrl, AE_ALGO_PER_FRAME_CTRL);
  if (m_rBUF_INFO.stt[LAST_STT].data() != NULL) {
    /* ae_algo_pf_stat */
    pInfo->mPfDataStat.ev_comp_stat =
      m_rBUF_INFO.stt[LAST_STT].data()->ae_stat_info.ev_compensate;
    pInfo->mPfDataStat.ev_idx_stat =
      m_rBUF_INFO.stt[LAST_STT].data()->ae_stat_info.ev_index;
    // copy AE exposure table to AE algo structure
    copyAlgoAEExptableInfo(&(pInfo->mPfDataStat.stat_setting),
      &(m_rBUF_INFO.stt[LAST_STT].data()->ae_stat_info.ae_exp_table));
    memcpy(&pInfo->mPfDataStat.stat_calc,
      &(m_rBUF_INFO.stt[LAST_STT].data()->ae_stat_info.ae_calc_table),
      sizeof(ae_calc_setting_tbl));
    PACK_INFO_IN_GROUP(PerframeInfoGroup, pInfo->mPfDataStat,
                       ae_algo_pf_stat, AE_ALGO_PER_FRAME_STAT);
  }

  /* ae_algo_pf_zoom */
  memcpy(&(pInfo->mPfDataZoom.aao_win), &(m_rAEStatHistCfg.aao_win),
         sizeof(ae_aao_win));
  pInfo->mPfDataZoom.zoom_win.offset_x = m_eZoomWinInfo.u4XOffset;
  pInfo->mPfDataZoom.zoom_win.offset_y = m_eZoomWinInfo.u4YOffset;
  pInfo->mPfDataZoom.zoom_win.width = m_eZoomWinInfo.u4XWidth;
  pInfo->mPfDataZoom.zoom_win.height = m_eZoomWinInfo.u4YHeight;
  PACK_INFO_IN_GROUP(PerframeInfoGroup, pInfo->mPfDataZoom,
                     ae_algo_pf_zoom, AE_ALGO_PER_FRAME_ZOOM);

  if (snprintf(logString, sizeof(logString),
               "Req/Mag:%d/%d eAEState:%d u4CycleCnt:%d bIsCalculate:%d "
               "bIsAELock:%d m_bSkipCalAE:%d m_bFDSkipCalAE:%d "
               "m_eAEMode:%d m_bEnableAE:%d "
               "AFDoing/EVdiff:%d/%d Comp:%d ",
               pInfo->mPfDataCommon.req_num, pInfo->mPfDataCommon.mag_num,
               pInfo->mPfDataCtrl.ae_state, pInfo->mPfDataCtrl.cycle_cnt,
               pInfo->mPfDataCtrl.is_calculate, pInfo->mPfDataCtrl.is_lock,
               m_bSkipCalAE, m_bFDSkipCalAE, m_eAEMode, m_bEnableAE,
               pInfo->mPfDataCtrl.is_af_doing,
               pInfo->mPfDataCtrl.af_ev_diff, pInfo->mPfDataCtrl.ev_comp) < 0) {
    AE_LOGE("snprintf error\n");
  }

  /* ae_algo_pf_face: assign FD info */
  memcpy(&(pInfo->mPfDataFace), &m_eAEFDArea, sizeof(ae_algo_pf_face));
  if (m_rBUF_INFO.stt[FD_STT].data() != NULL) {
    pInfo->mPfDataFace.ev_comp_fd =
      m_rBUF_INFO.stt[FD_STT].data()->ae_stat_info.ev_compensate;
    pInfo->mPfDataFace.ev_idx_fd =
      m_rBUF_INFO.stt[FD_STT].data()->ae_stat_info.ev_index;
  } else {
    pInfo->mPfDataFace.ev_comp_fd = 0;
    pInfo->mPfDataFace.ev_idx_fd = 0;
    pInfo->mPfDataFace.flash_state = 0;
  }
  pInfo->mPfDataFace.area_domain = LIB3A_AE_AREA_DOMAIN_TG;

  PACK_INFO_IN_GROUP(PerframeInfoGroup, pInfo->mPfDataFace,
                     ae_algo_pf_face, AE_ALGO_PER_FRAME_FACE);

  pInfo->mPfDataFlk.flicker_50hz_score = m_i4Flicker50HzScore;
  pInfo->mPfDataFlk.flicker_60hz_score = m_i4Flicker60HzScore;
  pInfo->mPfDataFlk.flicker_active = m_i4FlickerScoreActive;
  pInfo->mPfDataFlk.als_flk_result = m_u4vHDRFlickerMode;
  PACK_INFO_IN_GROUP(PerframeInfoGroup, pInfo->mPfDataFlk,
                     ae_algo_pf_flk, AE_ALGO_PER_FRAME_FLK);

  /* ae_algo_pf_gyro */
  for (MINT8 j = 0; j < 3; j++) {
    pInfo->mPfDataGyro.gyro_rot[j] = m_i4GyroInfo[j];
    pInfo->mPfDataGyro.gyro_acc[j] = m_i4AcceInfo[j];
  }

  if (snprintf(tmpString, sizeof(tmpString), "Gyro:%d/%d/%d Acc:%d/%d/%d ",
               pInfo->mPfDataGyro.gyro_rot[0], pInfo->mPfDataGyro.gyro_rot[1],
               pInfo->mPfDataGyro.gyro_rot[2], pInfo->mPfDataGyro.gyro_acc[0],
               pInfo->mPfDataGyro.gyro_acc[1],
               pInfo->mPfDataGyro.gyro_acc[2]) < 0) {
    AE_LOGE("snprintf error\n");
  }

  strncat(logString, tmpString, sizeof(logString) - strlen(logString) - 1);

  PACK_INFO_IN_GROUP(PerframeInfoGroup, pInfo->mPfDataGyro,
                     ae_algo_pf_gyro, AE_ALGO_PER_FRAME_GYRO);

  /* ae_algo_pf_touch: assign touch info */
  memset(&pInfo->mPfDataTouch, 0, sizeof(ae_algo_pf_touch));
  // assign area domain info
  pInfo->mPfDataTouch.area_domain = LIB3A_AE_AREA_DOMAIN_TG;
  pInfo->mPfDataTouch.touch_win.count = 0;
  strncat(logString, "touchArea [id][left/right/bottom/top/weight] ",
          sizeof(logString) - strlen(logString) - 1);
  if (m_eAEMeterArea.u4Count != 0) {
    for (MUINT8 i = 0; i < m_eAEMeterArea.u4Count; i++) {  // copy touch info
      pInfo->mPfDataTouch.touch_win.count = m_eAEMeterArea.u4Count;
      pInfo->mPfDataTouch.touch_win.areas[i].x_low =
          m_eAEMeterArea.rAreas[i].i4Left;
      pInfo->mPfDataTouch.touch_win.areas[i].x_high =
          m_eAEMeterArea.rAreas[i].i4Right;
      pInfo->mPfDataTouch.touch_win.areas[i].y_low =
          m_eAEMeterArea.rAreas[i].i4Top;
      pInfo->mPfDataTouch.touch_win.areas[i].y_high =
          m_eAEMeterArea.rAreas[i].i4Bottom;
      pInfo->mPfDataTouch.touch_win.areas[i].weight =
          m_eAEMeterArea.rAreas[i].i4Weight;
      memset(tmpString, 0, sizeof(char) * 128);
      if (snprintf(tmpString, sizeof(tmpString), "[%d][%d/%d/%d/%d/%d] ", i,
                   pInfo->mPfDataTouch.touch_win.areas[i].x_low,
                   pInfo->mPfDataTouch.touch_win.areas[i].x_high,
                   pInfo->mPfDataTouch.touch_win.areas[i].y_low,
                   pInfo->mPfDataTouch.touch_win.areas[i].y_high,
                   pInfo->mPfDataTouch.touch_win.areas[i].weight) < 0) {
        AE_LOGE("snprintf error\n");
      }
      strncat(logString, tmpString, sizeof(logString) - strlen(logString) - 1);
    }
  }
  PACK_INFO_IN_GROUP(PerframeInfoGroup, pInfo->mPfDataTouch,
                     ae_algo_pf_touch, AE_ALGO_PER_FRAME_TOUCH);
  /* ae_algo_pf_dbg: assign manual target for dualcam calibration */
  checkADBAlgoCfg(&(pInfo->mPfDataDbg));
  PACK_INFO_IN_GROUP(PerframeInfoGroup, pInfo->mPfDataDbg,
                     ae_algo_pf_dbg, AE_ALGO_PER_FRAME_DBG);
  /* ae_algo_pf_iris */
  if (m_u4IrisCurrentPos > 0) {  // sensor with iris control
    pInfo->mPfDataIris.iris_state = m_u4IrisState;
    pInfo->mPfDataIris.iris_x100 = m_u4IrisCurrentPos;
    PACK_INFO_IN_GROUP(PerframeInfoGroup, pInfo->mPfDataIris,
                       ae_algo_pf_iris, AE_ALGO_PER_FRAME_IRIS);
  }
  if (m_rBUF_INFO.last_ai3a.data() != NULL) {
    /* ae_algo_pf_aisa: assign SA info */
    if (m_rBUF_INFO.last_ai3a.data()->sa_output.sa_output_valid == 1 &&
        m_rBUF_INFO.last_ai3a.data()->sa_output.sa_buf != NULL) {
      pInfo->mPfDataAISA.tbl_size =
          m_rBUF_INFO.last_ai3a.data()->sa_output.sa_bufsize;
      pInfo->mPfDataAISA.map_tbl =
          m_rBUF_INFO.last_ai3a.data()->sa_output.sa_buf;
      if (m_rBUF_INFO.stt[SA_STT].data() != NULL) {
        pInfo->mPfDataAISA.ev_comp_sa =
            m_rBUF_INFO.stt[SA_STT].data()->ae_stat_info.ev_compensate;
        pInfo->mPfDataAISA.ev_idx_sa =
            m_rBUF_INFO.stt[SA_STT].data()->ae_stat_info.ev_index;
      }
      pInfo->mPfDataAISA.sa_mag_num =
          m_rBUF_INFO.last_ai3a.data()->sa_output.aao_magic_num;
      PACK_INFO_IN_GROUP(PerframeInfoGroup, pInfo->mPfDataAISA,
                         ae_algo_pf_aisa, AE_ALGO_PER_FRAME_AISA);
    } else {
        AE_LOG(AE_LOG_LV_1 &&
           (m_rBUF_INFO.last_ai3a.data()->sa_output.sa_output_valid != 0),
           "Attention AI3A valid(sa):%d sa_buf:%p",
           m_rBUF_INFO.last_ai3a.data()->sa_output.sa_output_valid,
           m_rBUF_INFO.last_ai3a.data()->sa_output.sa_buf);
    }
    /* ae_algo_pf_aifa: assign FS info */
    if (m_rBUF_INFO.last_ai3a.data()->fs_output.fs_output_valid == 1 &&
        m_rBUF_INFO.last_ai3a.data()->fs_output.fs_buf != NULL) {
      pInfo->mPfDataAIFA.tbl_size =
          m_rBUF_INFO.last_ai3a.data()->fs_output.fs_bufsize;
      pInfo->mPfDataAIFA.map_tbl =
          m_rBUF_INFO.last_ai3a.data()->fs_output.fs_buf;
      if (m_rBUF_INFO.stt[FS_STT].data() != NULL) {
        pInfo->mPfDataAIFA.ev_comp_fa =
            m_rBUF_INFO.stt[FS_STT].data()->ae_stat_info.ev_compensate;
        pInfo->mPfDataAIFA.ev_idx_fa =
            m_rBUF_INFO.stt[FS_STT].data()->ae_stat_info.ev_index;
      }
      pInfo->mPfDataAIFA.fa_mag_num =
          m_rBUF_INFO.last_ai3a.data()->fs_output.aao_magic_num;
      pInfo->mPfDataAIFA.rsv_info_count =
          m_rBUF_INFO.last_ai3a.data()->fs_output.fs_labelsize;
      pInfo->mPfDataAIFA.fa_win.count =
          m_rBUF_INFO.last_ai3a.data()->fs_output.fs_count;
      if (pInfo->mPfDataAIFA.rsv_info_count > MAX_FS_RSV_INFO)
        pInfo->mPfDataAIFA.rsv_info_count = MAX_FS_RSV_INFO;

      int32_t* dst_ptr = NULL;
      int32_t face_num = AIFA_MAX_FD_SUPPORT;
      for (int32_t face_idx = 0; face_idx < face_num; face_idx++) {
        pInfo->mPfDataAIFA.fa_win.areas[face_idx].enable =
            m_rBUF_INFO.last_ai3a.data()->fs_output.fs_fd_enable[face_idx];
        pInfo->mPfDataAIFA.fa_win.areas[face_idx].index =
            m_rBUF_INFO.last_ai3a.data()->fs_output.fd_idx[face_idx];
        pInfo->mPfDataAIFA.fa_win.areas[face_idx].start_x =
            m_rBUF_INFO.last_ai3a.data()->fs_output.fs_crop_x[face_idx];
        pInfo->mPfDataAIFA.fa_win.areas[face_idx].start_y =
            m_rBUF_INFO.last_ai3a.data()->fs_output.fs_crop_y[face_idx];
        pInfo->mPfDataAIFA.fa_win.areas[face_idx].end_x =
            m_rBUF_INFO.last_ai3a.data()->fs_output.fs_crop_x_end[face_idx];
        pInfo->mPfDataAIFA.fa_win.areas[face_idx].end_y =
            m_rBUF_INFO.last_ai3a.data()->fs_output.fs_crop_y_end[face_idx];

        for (int32_t i = 0; i < pInfo->mPfDataAIFA.rsv_info_count; i++) {
          dst_ptr = reinterpret_cast<int32_t*>(
              m_rBUF_INFO.last_ai3a.data()->fs_output.fs_y_buf[face_idx]);
          pInfo->mPfDataAIFA.fa_win.areas[face_idx].rsv_info_y[i] =
              *(dst_ptr + i);
        }
      }

      // use fs_count
      pInfo->mPfDataAIFA.fd_win.count =
          m_rBUF_INFO.last_ai3a.data()->fs_output.fs_count;
      if (pInfo->mPfDataAIFA.fd_win.count > MAX_FD_METER_AREAS)
        pInfo->mPfDataAIFA.fd_win.count = MAX_FD_METER_AREAS;

      for (int32_t fd_idx = 0; fd_idx < pInfo->mPfDataAIFA.fd_win.count;
           fd_idx++) {
        pInfo->mPfDataAIFA.fd_win.areas[fd_idx].left =
            m_rBUF_INFO.last_ai3a.data()->fs_output.fd_area[fd_idx].left;
        pInfo->mPfDataAIFA.fd_win.areas[fd_idx].top =
            m_rBUF_INFO.last_ai3a.data()->fs_output.fd_area[fd_idx].top;
        pInfo->mPfDataAIFA.fd_win.areas[fd_idx].right =
            m_rBUF_INFO.last_ai3a.data()->fs_output.fd_area[fd_idx].right;
        pInfo->mPfDataAIFA.fd_win.areas[fd_idx].bottom =
            m_rBUF_INFO.last_ai3a.data()->fs_output.fd_area[fd_idx].bottom;
        pInfo->mPfDataAIFA.fd_win.areas[fd_idx].weight =
            m_rBUF_INFO.last_ai3a.data()->fs_output.fd_area[fd_idx].weight;

        pInfo->mPfDataAIFA.fd_win.areas[fd_idx].id =
            m_rBUF_INFO.last_ai3a.data()->fs_output.fd_area[fd_idx].id;
        pInfo->mPfDataAIFA.fd_win.areas[fd_idx].type =
            m_rBUF_INFO.last_ai3a.data()->fs_output.fd_area[fd_idx].type;
        pInfo->mPfDataAIFA.fd_win.areas[fd_idx].motion[0] =
            m_rBUF_INFO.last_ai3a.data()->fs_output.fd_area[fd_idx].motion[0];
        pInfo->mPfDataAIFA.fd_win.areas[fd_idx].motion[1] =
            m_rBUF_INFO.last_ai3a.data()->fs_output.fd_area[fd_idx].motion[1];
        for (int32_t i = 0; i < 3; i++) {
          for (int32_t j = 0; j < 4; j++) {
            pInfo->mPfDataAIFA.fd_win.areas[fd_idx].landmark[i][j] =
                m_rBUF_INFO.last_ai3a.data()->fs_output.fd_area[fd_idx]
                    .landmark[i][j];
          }
        }
        pInfo->mPfDataAIFA.fd_win.areas[fd_idx].landmark_cv =
            m_rBUF_INFO.last_ai3a.data()->fs_output.fd_area[fd_idx]
                .landmark_cv;
        pInfo->mPfDataAIFA.fd_win.areas[fd_idx].landmark_rip =
            m_rBUF_INFO.last_ai3a.data()->fs_output.fd_area[fd_idx]
                .landmark_rip;
        pInfo->mPfDataAIFA.fd_win.areas[fd_idx].landmark_rop =
            m_rBUF_INFO.last_ai3a.data()->fs_output.fd_area[fd_idx]
                .landmark_rop;
      }
      PACK_INFO_IN_GROUP(PerframeInfoGroup, pInfo->mPfDataAIFA,
                         ae_algo_pf_aifa, AE_ALGO_PER_FRAME_AIFA);
    } else {
        AE_LOG(AE_LOG_LV_1 &&
           (m_rBUF_INFO.last_ai3a.data()->fs_output.fs_output_valid != 0),
           "Attention AI3A valid(fs):%d fs_buf:%p fs_y_buf:%p",
           m_rBUF_INFO.last_ai3a.data()->fs_output.fs_output_valid,
           m_rBUF_INFO.last_ai3a.data()->fs_output.fs_buf,
           m_rBUF_INFO.last_ai3a.data()->fs_output.fs_y_buf);
    }
  }
  pInfo->mPfDataColor.r = m_strAWBGainInfo.i4R;
  pInfo->mPfDataColor.g = m_strAWBGainInfo.i4G;
  pInfo->mPfDataColor.b = m_strAWBGainInfo.i4B;
  pInfo->mPfDataColor.cct = m_i4AWBcct;
  for (int i = 0; i < 9; i++) {
    pInfo->mPfDataColor.ccm[i] = m_i4CCM[i];
  }
  PACK_INFO_IN_GROUP(PerframeInfoGroup, pInfo->mPfDataColor,
                     ae_algo_pf_color, AE_ALGO_PER_FRAME_COLOR);
  AE_LOG(AE_LOG_LV_2, "%s\n", logString);

  return S_AE_OK;
}

/* prepare on-change information for AE algo */
MRESULT AeMgr::prepareAlgoOnchInfo(AE_FLOW_ALGO_RUN_TIME* pInfo,
                                   AE_ALGO_COMMON_GROUP* RunTimeInfoGroup) {
  CLEAR_GROUP_INFO(RunTimeInfoGroup);
  memset(pInfo, 0, sizeof(AE_FLOW_ALGO_RUN_TIME));
  AE_LOG(AE_LOG_LV_2, "%d/%d/%d/%d/%d/%d\n", m_bRequestMetaChange,
         m_bDeviceInfoChange, m_u4PlineMappingChangeFor, m_bFPSChange,
         m_bIsIRStatusChange, m_bIsConvergenceSpeedChange);
  /* ae_algo_rt_common */
  if (m_bRequestMetaChange) {
    pInfo->mRtDataCommon.ae_sensor_mode = m_eSensorMode;
    pInfo->mRtDataCommon.ae_metering_mode = m_eAEMeterMode;
    pInfo->mRtDataCommon.ae_scene_mode = m_eAEScene;
    pInfo->mRtDataCommon.ae_cam_mode = m_eAECamMode;
    pInfo->mRtDataCommon.ae_target_mode = m_eAETargetMode;
    pInfo->mRtDataCommon.flicker_freq = m_u4FlickerFrequency;
    pInfo->mRtDataCommon.pixel_width = m_i4TgWidth;
    pInfo->mRtDataCommon.pixel_height = m_i4TgHeight;
    PACK_INFO_IN_GROUP(RunTimeInfoGroup, pInfo->mRtDataCommon,
                       ae_algo_rt_common, AE_ALGO_RUN_TIME_COMMON);
    m_bRequestMetaChange = MFALSE;
  }

  /* ae_algo_rt_ctrl */
  // pInfo->mRtDataCtrl.subsample_cnt = m_i4SMSubSamples;
  // pInfo->mRtDataCtrl.ev_idx = m_i4EvIndex_x1000;
  // pInfo->mRtDataCtrl.
  // pInfo->mRtDataDevice.mRtDataDevice
  // GET_INFO_UNIT(Cnt, RuntimeInfo, ae_algo_rt_ctrl, AE_ALGO_RUN_TIME_CTRL,
  // pInfo->mRtDataCtrl);

  if (m_bNextAETargetModeChange) {
    /* ae_algo_rt_seamlessSwitch (for stagger) */
    pInfo->mRtDataSeamlessSwitch.next_target_mode = m_eAETargetMode_next;
    pInfo->mRtDataSeamlessSwitch.next_valid_exp_num = m_i4ValidExpNum_next;
    // pInfo->mRtDataSeamlessSwitch.next_pline_info = ?
    // pInfo->mRtDataSeamlessSwitch.next_sensor_feature = ?
    AE_LOG(AE_LOG_LV_1, "ready to transfer AE_ALGO_RUN_TIME_SEAMLESS");
    PACK_INFO_IN_GROUP(RunTimeInfoGroup, pInfo->mRtDataSeamlessSwitch,
                       ae_algo_rt_seamless, AE_ALGO_RUN_TIME_SEAMLESS);
    m_bNextAETargetModeChange = MFALSE;
  }

  if (m_bDeviceInfoChange) {
    /* ae_algo_rt_device */
    pInfo->mRtDataDevice.device_info = &m_rAeHwCfgCurrent;
    pInfo->mRtDataDevice.gain_tbl = &m_rGainTbl;
    PACK_INFO_IN_GROUP(RunTimeInfoGroup, pInfo->mRtDataDevice,
                       ae_algo_rt_device, AE_ALGO_RUN_TIME_DEVICE);
    /* ae_algo_rt_stagger */
    pInfo->mRtDataStagger.valid_exp_num = m_i4ValidExpNum;
    pInfo->mRtDataStagger.exp_offset_us = m_u4ExpOffset_us;
    pInfo->mRtDataStagger.max_me_time_us = m_u4MaxMETime_us;
    pInfo->mRtDataStagger.max_se_time_us = m_u4MaxSETime_us;
    pInfo->mRtDataStagger.readout_time_ns = m_u4ReadoutTime_ns;
    pInfo->mRtDataStagger.stagger_type = m_eAEStaggerType;
    PACK_INFO_IN_GROUP(RunTimeInfoGroup, pInfo->mRtDataStagger,
                       ae_algo_rt_stagger, AE_ALGO_RUN_TIME_STAGGER);
    m_bDeviceInfoChange = MFALSE;
  }
  /* ae_algo_rt_pline */
  if (m_u4PlineMappingChangeFor & AE_PLINE_CHANGE_FOR_ALGO) {
    memcpy(&pInfo->mRtDataPline.pline_info, &m_rCurrentPlineTable,
           sizeof(ae_pline_anchor_tbl));
    PACK_INFO_IN_GROUP(RunTimeInfoGroup, pInfo->mRtDataPline,
                       ae_algo_rt_pline, AE_ALGO_RUN_TIME_PLINE);

    ae_algo_rt_nvram* dst_key = &(pInfo->mRtDataNvram);
    FillInMappingKey(*dst_key, m_rAEMapKey);
    PACK_INFO_IN_GROUP(RunTimeInfoGroup, pInfo->mRtDataNvram,
                       ae_algo_rt_nvram, AE_ALGO_RUN_TIME_NVRAM);
    m_u4PlineMappingChangeFor &= ~AE_PLINE_CHANGE_FOR_ALGO;
  }
  if (m_bFPSChange) {
    pInfo->mRtDataCtrl.subsample_cnt =
        (m_i4SWSubSampleMode) ? (m_i4AEMaxFps / 300) : 0;  // sw subsample cnt
    pInfo->mRtDataCtrl.mini_fps = m_i4AEMinFps / 10;       // 300 -> 30fps
    PACK_INFO_IN_GROUP(RunTimeInfoGroup, pInfo->mRtDataCtrl,
                       ae_algo_rt_ctrl, AE_ALGO_RUN_TIME_CTRL);
    m_bFPSChange = MFALSE;
  }
  if (m_bIsIRStatusChange) {
    pInfo->mRtDataIR.ir_enable = (MUINT32)m_rIRIspMode;
    PACK_INFO_IN_GROUP(RunTimeInfoGroup, pInfo->mRtDataIR,
                       ae_algo_rt_ir, AE_ALGO_RUN_TIME_IR);
    m_bIsIRStatusChange = MFALSE;
  }
  /* ae_algo_rt_nvram */
  // GET_INFO_UNIT(Cnt, RuntimeInfo, ae_algo_rt_nvram, AE_ALGO_RUN_TIME_NVRAM,
  // pInfo->mRtDataNvram);

  /* ae_algo_rt_cust_ctrl */
  if (m_bIsConvergenceSpeedChange) {
    pInfo->mRtDataCustCtrl.converge_speed = m_i4ConvergenceSpeed;
    PACK_INFO_IN_GROUP(RunTimeInfoGroup, pInfo->mRtDataCustCtrl,
                       ae_algo_rt_cust_ctrl, AE_ALGO_RUN_TIME_CUST_CTRL);
    m_bIsConvergenceSpeedChange = MFALSE;
  }

  if (m_bIsAEMeteringTableChange) {
    if (m_i4AE_custom_metering_table_mode ==
        AE_CUSTOM_METERING_TABLE_ON_CHANGE) {
      pInfo->mRtDataCustCtrl.weight_width = m_u4AAOWidth;
      pInfo->mRtDataCustCtrl.weight_height = m_u4AAOHeight;
      pInfo->mRtDataCustCtrl.weight_tbl =
          static_cast<void*>(m_ae_custom_metering_table_array);
    } else if (m_i4AE_custom_metering_table_mode ==
               AE_CUSTOM_METERING_TABLE_OFF) {
      pInfo->mRtDataCustCtrl.weight_width = 0;
      pInfo->mRtDataCustCtrl.weight_height = 0;
      pInfo->mRtDataCustCtrl.weight_tbl = NULL;
    }
    PACK_INFO_IN_GROUP(RunTimeInfoGroup, pInfo->mRtDataCustCtrl,
                       ae_algo_rt_cust_ctrl, AE_ALGO_RUN_TIME_CUST_CTRL);
    m_bIsAEMeteringTableChange = MFALSE;
  }

  m_bValidExpNumChange = MFALSE;
  return S_AE_OK;
}

/* copy AE algo result to AE mgr */
MRESULT AeMgr::copyAEInfo2Mgr(AE_ALGO_INFO* ae_info) {
  if (m_eAETargetMode != AE_MODE_NORMAL) {
    m_u4CurVHDRratio = ae_info->ae_algo_ratio_x1000 / 10;
  }
  m_i4EvIndex_x1000 = ae_info->ae_ev_x1000;
  m_i4EvIndexReal_x1000 = ae_info->ae_ev_real_x1000;
  m_i4EvIndexOneShot_x1000 = ae_info->ae_ev_real_1shot_x1000;
  m_bAEStable = (m_eAEMode != LIB3A_AE_MODE_OFF) ? ae_info->ae_stable : MTRUE;
  // ae_info->ae_ev_comp_ap_x1000 may sync from other cam, or equal current ap
  // ev comp (m_eAPEVcomp)
  m_eAlgoEVcomp = ae_info->ae_ev_comp_ap_x1000;

  m_u4CWVY = ae_info->ae_cwv_y;
  m_u4RealAvgY = ae_info->ae_avg_y_real;
  m_u4RealAvgYFull = ae_info->ae_avg_y_full;
  if (m_bAEStable) {
    m_u4CWSY = m_u4CWVY;
  }
  m_u4CWRY = ae_info->ae_cwr_y;
  m_i4BVvalue = ae_info->ae_bv_x10;
  m_i4BVvalue_x1000 = ae_info->ae_bv_x1000;
  if (!m_bIsRestoreFrame) {
    m_i4BVvalueWOStrobe = ae_info->ae_bv_x10;
  }
  m_u4FullRatio = m_rCPUCalOutput.mMainOutDataExp.output_calc.full_ratio;

  char Tablelog[512];
  getTableLog(&(m_rCPUCalOutput.mMainOutDataExp.output_setting),
              sizeof(m_rCPUCalOutput.mMainOutDataExp.output_setting),
              &(m_rCPUCalOutput.mMainOutDataExp.output_calc),
              sizeof(m_rCPUCalOutput.mMainOutDataExp.output_calc), Tablelog,
              sizeof(Tablelog));

  AE_LOG(AE_LOG_LV_2,
         "CWV/CWR/CWS/AvgY/AvgYF:%d/%d/%d/%d/%d %s EvIndex:%d/%d/%d "
         "m_bAEStable:%d EVComp:%d "
         "BV_x1000/BV/BVwoStrobe/LV:%d/%d/%d/%d  IsRestoreFrame:%d\n",
         m_u4CWVY, m_u4CWRY, m_u4CWSY, m_u4RealAvgY, m_u4RealAvgYFull, Tablelog,
         m_i4EvIndex_x1000, m_i4EvIndexReal_x1000, m_i4EvIndexOneShot_x1000,
         m_bAEStable, m_eAlgoEVcomp, m_i4BVvalue_x1000,
         m_i4BVvalue, m_i4BVvalueWOStrobe, ae_info->ae_lv_real_x10,
         m_bIsRestoreFrame);
  m_bIsRestoreFrame = MFALSE;

  return S_AE_OK;
}

#define AETAG(module_id, tag, line_keep)                                     \
  ((int32_t)((uint32_t)(0x00000000) | (uint32_t)((module_id & 0xff) << 24) | \
             (uint32_t)((line_keep & 0x01) << 23) | (uint32_t)(tag & 0xffff)))

MRESULT AeMgr::set_ae_tag(AE_DEBUG_INFO_T* exif_info,
                          uint32_t tag,
                          uint32_t val) {
  exif_info->Tag[tag].u4FieldID = AETAG(AAA_DEBUG_AE_MODULE_ID, tag, 0);
  exif_info->Tag[tag].u4FieldValue = val;
  return S_AE_OK;
}

/* get AE algo EXIF debug information */
MRESULT AeMgr::getAlgoDebugInfo() {
  m_pIAeFlowCPU->getDebugInfo(&m_rAEDebugInfo);

  if (m_eAlgoType != E_AE_ALGO_CPU_CUSTOM) {
    AE_LOG(AE_LOG_LV_2,
           "AE_TAG_CWV_FINAL_TARGET:%d AE_TAG_PRV_SHUTTER_TIME:%d "
           "AE_TAG_PRV_SENSOR_GAIN:%d AE_TAG_PRV_ISP_GAIN:%d "
           "AE_TAG_PRV_ISO_REAL:%d AE_TAG_CWV:%d AE_TAG_FDY:%d\n",
           m_rAEDebugInfo.exif_info.Tag[AE_TAG_CWV_FINAL_TARGET].u4FieldValue,
           m_rAEDebugInfo.exif_info.Tag[AE_TAG_PRV_SHUTTER_TIME].u4FieldValue,
           m_rAEDebugInfo.exif_info.Tag[AE_TAG_PRV_SENSOR_GAIN].u4FieldValue,
           m_rAEDebugInfo.exif_info.Tag[AE_TAG_PRV_ISP_GAIN].u4FieldValue,
           m_rAEDebugInfo.exif_info.Tag[AE_TAG_PRV_ISO_REAL].u4FieldValue,
           m_rAEDebugInfo.exif_info.Tag[AE_TAG_CWV].u4FieldValue,
           m_rAEDebugInfo.exif_info.Tag[AE_TAG_FDY].u4FieldValue);

    if (m_bEnAiShutter) {
      set_ae_tag(&(m_rAEDebugInfo.exif_info), AE_TAG_AISHUTTER_MOTION,
                 m_sAiShutterCalOut.bExistMotion);
      set_ae_tag(&(m_rAEDebugInfo.exif_info), AE_TAG_AISHUTTER_EXSPOSURE_NS,
                 m_sAiShutterCalOut.sExpoSetting.exposure_ns);
      set_ae_tag(&(m_rAEDebugInfo.exif_info), AE_TAG_AISHUTTER_SENSOR_GAIN,
                 m_sAiShutterCalOut.sExpoSetting.afe_gain);
      set_ae_tag(&(m_rAEDebugInfo.exif_info), AE_TAG_AISHUTTER_DGN_GAIN,
                 m_sAiShutterCalOut.sExpoSetting.isp_gain);
      set_ae_tag(&(m_rAEDebugInfo.exif_info), AE_TAG_AISHUTTER_ISO_GAIN,
                 m_sAiShutterCalOut.sExpoSetting.iso);
      set_ae_tag(&(m_rAEDebugInfo.exif_info), AE_TAG_AISHUTTER_FINAL_MIP,
                 m_sAiShutterCalOut.u4MIP);
      set_ae_tag(&(m_rAEDebugInfo.exif_info), AE_TAG_AISHUTTER_FD_MIP,
                 m_sAiShutterCalOut.u4FdMIP);
      set_ae_tag(&(m_rAEDebugInfo.exif_info), AE_TAG_AISHUTTER_GYRO_MIP,
                 m_sAiShutterCalOut.u4GyroMIP);
      set_ae_tag(&(m_rAEDebugInfo.exif_info), AE_TAG_AISHUTTER_ME_MIP,
                 m_sAiShutterCalOut.u4MeMIP);
      set_ae_tag(&(m_rAEDebugInfo.exif_info), AE_TAG_AISHUTTER_FLICKER,
                 m_u4AiShutterFlickerMode);
      AE_LOG(AE_LOG_LV_2,
             "overwrite by AI-Shutter, bExistMotion: %d,"
             " u4FlickerMode: %d, u4MIP: %d\n",
             m_sAiShutterCalOut.bExistMotion, m_u4AiShutterFlickerMode,
             m_sAiShutterCalOut.u4MIP);
    }
  }
  return S_AE_OK;
}

/* get AE cycle count by scenerio */
MUINT32 AeMgr::getAECycleCnt() {
  MUINT32 u4CycleCnt = 3;
  // if (m_bEnSWBuffMode) u4CycleCnt = 1;
  return u4CycleCnt;
}

/* remapping AE_MGR_STATE to AE_ALGO_STATE */
MUINT32 AeMgr::getAEAlgoState() {
  MUINT32 u4AEAlgoState = AE_STATE_PREVIEW;

  switch (m_u4AEMgrStateCPU) {
    case AE_MGR_STATE_DOAFAE:
      u4AEAlgoState = AE_STATE_AFAE;
      break;
    case AE_MGR_STATE_DOPRECAPAE:
      u4AEAlgoState = AE_STATE_PRECAP;
      break;
    case AE_MGR_STATE_DOCAPAE:
      u4AEAlgoState = AE_STATE_POSTCAP;
      break;
    default:
      u4AEAlgoState = AE_STATE_PREVIEW;
      break;
  }

  return u4AEAlgoState;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++//
//                           CPU flow implement                               //
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++//
MRESULT AeMgr::SetAlgoPlatform() {
  AE_ALGO_PLATFORM_ENUM platform = AE_ALGO_PLATFORM_7_0;
  AE_PIPE_PLATFORM_ENUM pipe_platform = AE_PIPE_PLATFORM_7_0;

  #if defined(PLATFORM_ISP7S)
  platform = AE_ALGO_PLATFORM_7_0;
  pipe_platform = AE_PIPE_PLATFORM_7_0;
  #elif defined(PLATFORM_ISP71)
  platform = AE_ALGO_PLATFORM_7_0;
  pipe_platform = AE_PIPE_PLATFORM_7_0;
  #else
  platform = AE_ALGO_PLATFORM_7_0;
  pipe_platform = AE_PIPE_PLATFORM_7_0;
  #endif

  AE_ALGO_COMMON_INFO SetPlatformInfo = {};
  SetPlatformInfo.size = sizeof(AE_ALGO_PLATFORM_ENUM);
  SetPlatformInfo.ptr = &platform;
  ae_algo_ext((MUINT32)AE_EXT_CTRL_SET_PLATFORM, m_i4SensorIdx,
              reinterpret_cast<void*>(&(SetPlatformInfo)),
              sizeof(AE_ALGO_COMMON_INFO), 0, 0);

  ae_pipe_para_unit pipe_platform_info = {};
  pipe_platform_info.size = sizeof(AE_PIPE_PLATFORM_ENUM);
  pipe_platform_info.ptr = &pipe_platform;
  ae_pipe_ctrl(AE_PIPE_CTRL_SET_PLATFORM, m_i4SensorIdx,
               reinterpret_cast<void*>(&pipe_platform_info),
               sizeof(ae_pipe_para_unit), 0, 0);

  m_bIsPlatformSet = MTRUE;

  AE_ALGO_COMMON_INFO AEExtSetFunInInfo = {0};
  AE_ALGO_COMMON_GROUP AEExtSetFunInGroup = {0};
  AEExtSetFunInGroup.count = 1;
  AEExtSetFunInGroup.group = &AEExtSetFunInInfo;

  ae_ext_func_common ExtFuncCommon;
  ExtFuncCommon.func_set.print = &AE_ALGO_LOGD;
  ExtFuncCommon.func_set.printi = &AE_ALGO_LOGI;

  AEExtSetFunInInfo.header = AE_EXT_FUNC_COMMON;
  AEExtSetFunInInfo.size = sizeof(ae_ext_func_common);
  AEExtSetFunInInfo.ptr = &(ExtFuncCommon);

  ae_algo_ext((MUINT32)AE_EXT_CTRL_SET_FUNC, m_i4SensorIdx,
              reinterpret_cast<void*>(&(AEExtSetFunInGroup)),
              sizeof(AE_ALGO_COMMON_GROUP), 0, 0);

  ae_pipe_ctrl(AE_PIPE_CTRL_SET_EXT_FUNC, m_i4SensorIdx,
               reinterpret_cast<void*>(&AEExtSetFunInGroup),
               sizeof(ae_pipe_para_group), 0, 0);

  AE_LOG(AE_LOG_LV_2, "\n");
  return S_AE_OK;
}

/* CPU AE: prepare CPU initialization informatiion */
MRESULT AeMgr::prepareCPUInitInfo(AE_FLOW_CPU_INIT_INFO_T* pInfo,
                                  AE_FLOW_CPU_INIT_GROUP_T* pGroup) {
  pInfo->i4SensorIdx = m_i4SensorIdx;
  prepareAlgoInitInfo(&(pInfo->mInitData), &(pGroup->InitInfoGroup));

  return S_AE_OK;
}

/* CPU AE: prepare CPU initialization setting informatiion */
MRESULT AeMgr::prepareCPUInitSettingInfo(AE_FLOW_CPU_INIT_SET_INFO_T* pInfo,
                                         AE_FLOW_CPU_INIT_SET_GROUP_T* pGroup) {
  prepareExtExpInputInfo(&(pInfo->mExtExpInData), &pGroup->ExtInGroup,
                         m_i4EvIndex_x1000, m_i4AEMinFps);
  prepareAlgoInitSettingInfo(&(pInfo->mInitData),
                             &(pGroup->InitInfoGroup));

  return S_AE_OK;
}

/* CPU AE: prepare CPU start informatiion */
MRESULT AeMgr::prepareCPUStartInfo(AE_FLOW_CPU_START_INFO_T* pInfo,
                                   AE_FLOW_CPU_START_GROUP_T* pGroup) {
  // call prepare init setting (work around)
  prepareAlgoInitSettingInfo(&(pInfo->mInitData),
                             &(pGroup->InitInfoGroup));
  m_bFPSChange = MTRUE;          // force update min fps to algo at init stage
  m_bRequestMetaChange = MTRUE;  // force update common info to algo at init
  prepareAlgoOnchInfo(&(pInfo->mInitRunTimeInfo),
                      &(pGroup->InitRunTimeInfoGroup));

  return S_AE_OK;
}

/* CPU AE: initialize CPU AE */
MRESULT AeMgr::initializeCPUAE() {
  AE_LOG(AE_LOG_LV_1, "SensorDev:%d eCPUAlgoType:%d\n", m_eSensorDev,
         m_eAlgoType);

  AE_FLOW_CPU_INIT_INFO_T rCPUInitInfo = {0};

  prepareCPUInitInfo(&rCPUInitInfo, &m_rCPUInitGroup);
  if (!m_bIsPlatformSet) {
    SetAlgoPlatform();
    AE_LOGE("The platform is not set yet! line:%d\n", __LINE__);
  }

  m_pIAeFlowCPU->init(reinterpret_cast<MVOID*>(&m_rCPUInitGroup), m_eAlgoType);

  return S_AE_OK;
}

MRESULT AeMgr::getInitSettingCPUAE(ae_algo_main_out_exp* pOut) {
  AE_FLOW_CPU_INIT_SET_INFO_T rCPUInitSetInfo = {0};

  prepareCPUInitSettingInfo(&rCPUInitSetInfo, &m_rCPUInitSetGroup);

  m_pIAeFlowCPU->getInitSetting(&m_rCPUInitSetGroup, pOut);

  char Tablelog[512];
  getTableLog(&(pOut->output_setting), sizeof(ae_exp_setting_tbl),
              &(pOut->output_calc), sizeof(ae_calc_setting_tbl),
              Tablelog, sizeof(Tablelog));
  AE_LOG(AE_LOG_LV_2, "init AE setting %s\n", Tablelog);
  return S_AE_OK;
}

/* CPU AE: start CPU AE */
MRESULT AeMgr::startCPUAE() {
  AE_FLOW_CPU_START_INFO_T rCPUStartInfo = {0};

  prepareCPUStartInfo(&rCPUStartInfo, &m_rCPUStartGroup);
  getAlgoDbgData(MTRUE);
  gethistcfg();

  m_pIAeFlowCPU->start(reinterpret_cast<MVOID*>(&m_rCPUStartGroup));
  m_u4PlineMappingChangeFor = 0;

  doPipeInit();
  m_bInitAEAlgo = MFALSE;

  return S_AE_OK;
}

/* CPU AE: prepare CPU calculate infomation */
MRESULT AeMgr::prepareCPUCalculateInfo(AE_FLOW_CPU_CALCULATE_INFO_T* pInfo,
                                       AE_FLOW_CPU_CALCULATE_GROUP_T* pGroup) {
  /* update vsync/perframe information */
  prepareAlgoFrameInfo(&(pInfo->mPerframeInfo), &(pGroup->PerframeInfoGroup));
  m_pIAeFlowCPU->controltrigger(
      (MUINT32)E_AE_FLOW_CPU_TRIGGER_FRAME_INFO_UPDATE, MTRUE);

  prepareAlgoOnchInfo(&(pInfo->mRunTimeInfo), &(pGroup->RunTimeInfoGroup));
  m_pIAeFlowCPU->controltrigger((MUINT32)E_AE_FLOW_CPU_TRIGGER_ONCH_INFO_UPDATE,
                                MTRUE);
  /* OnDeviceTuning */
  readbackAEOUT(&(pInfo->mPerframeInfo), &(pInfo->mRunTimeInfo));
  /* update algo main in information */
  AE_ALGO_COMMON_GROUP *MainInInfoGroup = &(pGroup->MainInInfoGroup);
  CLEAR_GROUP_INFO(MainInInfoGroup);
  pInfo->mAEMainIn.mMainInDataCommon.cur_cam_id = m_i4SensorIdx;
  pInfo->mAEMainIn.mMainInDataCommon.master_cam_id = m_i4MasterCamIdx;

  PACK_INFO_IN_GROUP(MainInInfoGroup, pInfo->mAEMainIn.mMainInDataCommon,
                     ae_algo_main_in_common, AE_ALGO_MAIN_IN_COMMON);

  // Last  AAO
  if (m_rBUF_INFO.stt[LAST_STT].data() != NULL) {
    // check raw stat
    if (m_rBUF_INFO.stt[LAST_STT].data()->raw_stat != NULL) {
      pInfo->mAEMainIn.mMainInDataStat.raw_stat =
        m_rBUF_INFO.stt[LAST_STT].data()->raw_stat;
      pInfo->mAEMainIn.mMainInDataStat.raw_size =
        m_rBUF_INFO.stt[LAST_STT].data()->raw_stat_size;
      PACK_INFO_IN_GROUP(MainInInfoGroup, pInfo->mAEMainIn.mMainInDataStat,
                         ae_algo_main_in_stat, AE_ALGO_MAIN_IN_STAT);
      // trigger algo calculate only if raw stat exists
      m_pIAeFlowCPU->controltrigger(
        (MUINT32)E_AE_FLOW_CPU_TRIGGER_ALGO_CALCULATE, MTRUE);
    } else {
      AE_LOG(AE_LOG_LV_1, "raw_stat in AAO is NULL\n");
    }
  }
  // FD mapping AAO
  if (m_rBUF_INFO.stt[FD_STT].data() != NULL) {
    pInfo->mAEMainIn.mMainInDataFace.raw_stat =
      m_rBUF_INFO.stt[FD_STT].data()->raw_stat;
    pInfo->mAEMainIn.mMainInDataFace.raw_size =
      m_rBUF_INFO.stt[FD_STT].data()->raw_stat_size;
    PACK_INFO_IN_GROUP(MainInInfoGroup, pInfo->mAEMainIn.mMainInDataFace,
                       ae_algo_main_in_stat, AE_ALGO_MAIN_IN_FACE);
  }
  // SA BUF mapping AAO
  if (m_rBUF_INFO.stt[SA_STT].data() != NULL) {
    pInfo->mAEMainIn.mMainInDataAisa.raw_stat =
      m_rBUF_INFO.stt[SA_STT].data()->raw_stat;
    pInfo->mAEMainIn.mMainInDataAisa.raw_size =
      m_rBUF_INFO.stt[SA_STT].data()->raw_stat_size;
    PACK_INFO_IN_GROUP(MainInInfoGroup, pInfo->mAEMainIn.mMainInDataAisa,
                       ae_algo_main_in_stat, AE_ALGO_MAIN_IN_AISA);
  }
  // FS BUF mapping AAO
  if (m_rBUF_INFO.stt[FS_STT].data() != NULL) {
    pInfo->mAEMainIn.mMainInDataAifa.raw_stat =
      m_rBUF_INFO.stt[FS_STT].data()->raw_stat;
    pInfo->mAEMainIn.mMainInDataAifa.raw_size =
      m_rBUF_INFO.stt[FS_STT].data()->raw_stat_size;
    PACK_INFO_IN_GROUP(MainInInfoGroup, pInfo->mAEMainIn.mMainInDataAifa,
                       ae_algo_main_in_stat, AE_ALGO_MAIN_IN_AIFA);
  }

  AE_LOG(AE_LOG_LV_2,
         "SensorDev:%d master id:%d "
         "m_i4ShutterDelayFrames/m_i4SensorGainDelayFrames/"
         "m_i4IspGainDelayFrames:%d/%d/%d",
         m_eSensorDev, pInfo->mAEMainIn.mMainInDataCommon.master_cam_id,
         m_i4ShutterDelayFrames, m_i4SensorGainDelayFrames,
         m_i4IspGainDelayFrames);

  return S_AE_OK;
}

MRESULT AeMgr::doPipeInit() {
  AE_LOG(AE_LOG_LV_1, "+\n");
  AE_FLOW_PIPE_INIT_INFO_T rPipeInitInfo = {0};

  // +++ pipe init
  ae_pipe_para_group *PipeInitGroup = &(m_rPipeInitGroup.PipeInitInfoGroup);
  CLEAR_GROUP_INFO(PipeInitGroup);
  AE_FLOW_PIPE_INIT *pPipeInit = &(rPipeInitInfo.mPipeInitData);

  /* ae_pipe_init_common */
  pPipeInit->mInitDataCommon.ae_full_init = m_bInitAEAlgo;
  pPipeInit->mInitDataCommon.aao_max_block_width = m_u4AAOWidth;
  pPipeInit->mInitDataCommon.aao_max_block_height = m_u4AAOHeight;
  PACK_INFO_IN_GROUP(PipeInitGroup, pPipeInit->mInitDataCommon,
                     ae_pipe_init_common, AE_PIPE_INIT_COMMON);

  /* ae_pipe_init_nvram */
  ae_ext_nvram_type AEExtNvramInfo = {0};
  FillInMappingKey(AEExtNvramInfo, m_rAEMapKey);
  AEExtNvramInfo.map_path =
    sqlitemod::getDBPathFromInstall(m_pCustomDBPath);
  AEExtNvramInfo.param_path =
    sqlitemod::getDBPathFromInstall<db_kIdx_ae>(m_pCustomDBPath);

  AE_ALGO_COMMON_INFO AEExtInInfo = {0};
  AE_ALGO_COMMON_GROUP AEExtInGroup = {0};
  AEExtInGroup.count = 1;
  AEExtInGroup.group = &(AEExtInInfo);
  AEExtInInfo.header = AE_EXT_PARA_NVRAM_IN;
  AEExtInInfo.size = sizeof(ae_ext_nvram_type);
  AEExtInInfo.ptr = &(AEExtNvramInfo);

  AE_ALGO_COMMON_INFO AEExtOutInfo = {0};
  AE_ALGO_COMMON_GROUP AEExtOutGroup = {0};
  AEExtOutGroup.count = 1;
  AEExtOutGroup.group = &(AEExtOutInfo);
  AEExtOutInfo.header = AE_EXT_PARA_DB_OUT;
  AEExtOutInfo.size = sizeof(ae_ext_para_db_out);
  AEExtOutInfo.ptr = &(pPipeInit->mInitDataNvram);

  ae_algo_ext(AE_EXT_CTRL_GET_PARA_INFO, m_i4SensorIdx,
              reinterpret_cast<void*>(&(AEExtInGroup)),
              sizeof(AE_ALGO_COMMON_GROUP),
              reinterpret_cast<void*>(&(AEExtOutGroup)),
              sizeof(AE_ALGO_COMMON_GROUP));

  PACK_INFO_IN_GROUP(PipeInitGroup, pPipeInit->mInitDataNvram,
                     ae_pipe_init_nvram, AE_PIPE_INIT_NVRAM);
  // ---

  // +++ pipe runtime
  ae_pipe_para_group *PipeRTGroup =
    &(m_rPipeInitGroup.PipeInitRunTimeInfoGroup);
  CLEAR_GROUP_INFO(PipeRTGroup);
  AE_FLOW_PIPE_RUN_TIME *pPipeRunTime = &(rPipeInitInfo.mPipeInitRunTimeInfo);

  /* ae_pipe_rt_nvram */
  memcpy(&pPipeRunTime->mRtDataNvram.param_key, &m_rAEMapKey,
         sizeof(ae_pipe_param_map_key));
  PACK_INFO_IN_GROUP(PipeRTGroup, pPipeRunTime->mRtDataNvram, ae_pipe_rt_nvram,
                     AE_PIPE_RUN_TIME_NVRAM);
  // ---

  // ae pipe init
  AE_LOG(AE_LOG_LV_1, "ae pipe init started\n");
  AAA_TRACE_D("AeMgr_AePipeInit");
  ae_pipe_init(m_i4SensorIdx, reinterpret_cast<void*>(PipeInitGroup),
               sizeof(ae_pipe_para_group));
  AE_LOG(AE_LOG_LV_1, "ae pipe init ended\n");
  AAA_TRACE_END_D;
  // ae pipe ctrl, input onchange info
  ae_pipe_ctrl(AE_PIPE_CTRL_SET_RUN_TIME_INFO, m_i4SensorIdx,
               reinterpret_cast<void*>(PipeRTGroup), sizeof(ae_pipe_para_group),
               0, 0);
  AE_LOG(AE_LOG_LV_1, "-\n");
  return S_AE_OK;
}

MRESULT AeMgr::doPipeCal(AE_FLOW_CPU_CALCULATE_INFO_T* pInfo) {
  AE_FLOW_PIPE_CALCULATE_INFO_T rPipeCalInput = {0};

  // +++ pipe ext in
  AE_ALGO_COMMON_GROUP *PipeEIGroup = &(m_rPipeCalGroup.PipeExtInGroup);
  CLEAR_GROUP_INFO(PipeEIGroup);
  AE_FLOW_PIPE_EXT_IN *pPipeExtIn = &(rPipeCalInput.mPipeExtIn);

  /* ae_ext_pipe_common */
  pPipeExtIn->mExtPipeCommon.pixel_width = m_i4TgWidth;
  pPipeExtIn->mExtPipeCommon.pixel_height = m_i4TgHeight;
  PACK_INFO_IN_GROUP(PipeEIGroup, pPipeExtIn->mExtPipeCommon,
                     ae_ext_pipe_common, AE_EXT_PIPE_COMMON);

  /* ae_ext_pipe_ctrl_in */
  pPipeExtIn->mExtPipeCtrlIn.is_calculate =
      (m_eAlgoType == E_AE_ALGO_CPU_CUSTOM) ? MTRUE : MFALSE;
  PACK_INFO_IN_GROUP(PipeEIGroup, pPipeExtIn->mExtPipeCtrlIn,
                     ae_ext_pipe_ctrl_in, AE_EXT_PIPE_CTRL_IN);

  /* ae_ext_para_nvram_in */
  ae_ext_pipe_nvram_in* dst_key = &(pPipeExtIn->mExtPipeNvramIn);
  FillInMappingKey(*dst_key, m_rAEMapKey);
  pPipeExtIn->mExtPipeNvramIn.map_path =
      sqlitemod::getDBPathFromInstall(m_pCustomDBPath);
  pPipeExtIn->mExtPipeNvramIn.param_path =
      sqlitemod::getDBPathFromInstall<db_kIdx_ae>(m_pCustomDBPath);
  PACK_INFO_IN_GROUP(PipeEIGroup, pPipeExtIn->mExtPipeNvramIn,
                     ae_ext_pipe_nvram_in, AE_EXT_PIPE_NVRAM_IN);

  /* ae_ext_pipe_face_in */
  PACK_INFO_IN_GROUP(PipeEIGroup, pInfo->mPerframeInfo.mPfDataFace,
                     ae_ext_pipe_face_in, AE_EXT_PIPE_FACE_IN);

  if (m_rBUF_INFO.last_ai3a.data() != NULL) {
    /* ae_ext_pipe_aisa_in: assign SA info */
    if (m_rBUF_INFO.last_ai3a.data()->sa_output.sa_output_valid &&
        m_rBUF_INFO.last_ai3a.data()->sa_output.sa_buf != NULL) {
      PACK_INFO_IN_GROUP(PipeEIGroup, pInfo->mPerframeInfo.mPfDataAISA,
                         ae_ext_pipe_aisa_in, AE_EXT_PIPE_AISA_IN);
    }
    /* ae_ext_pipe_aifa_in: assign FS info */
    if (m_rBUF_INFO.last_ai3a.data()->fs_output.fs_output_valid &&
        m_rBUF_INFO.last_ai3a.data()->fs_output.fs_buf != NULL) {
      PACK_INFO_IN_GROUP(PipeEIGroup, pInfo->mPerframeInfo.mPfDataAIFA,
                         ae_ext_pipe_aifa_in, AE_EXT_PIPE_AIFA_IN);
    }
  }

  /* ae_ext_pipe_color_in */
  PACK_INFO_IN_GROUP(PipeEIGroup, pInfo->mPerframeInfo.mPfDataColor,
                         ae_ext_pipe_color_in, AE_EXT_PIPE_COLOR_IN);

  /* ae_ext_pipe_pf_stat */
  if (m_rBUF_INFO.stt[LAST_STT].data() != NULL) {
    pPipeExtIn->mExtPipeStatIn.raw_stat =
      m_rBUF_INFO.stt[LAST_STT].data()->raw_stat;
    pPipeExtIn->mExtPipeStatIn.raw_size =
      m_rBUF_INFO.stt[LAST_STT].data()->raw_stat_size;
    PACK_INFO_IN_GROUP(PipeEIGroup, pInfo->mPerframeInfo.mPfDataStat,
                       ae_ext_pipe_stat_exp, AE_EXT_PIPE_STAT_EXP);
  }
  /* ae_ext_pipe_pf_exp */
  PACK_INFO_IN_GROUP(PipeEIGroup, m_rCPUCalOutput.mMainOutDataExp,
                       ae_ext_pipe_pf_exp, AE_EXT_PIPE_PF_EXP);

  // FD mapping AAO
  if (m_rBUF_INFO.stt[FD_STT].data() != NULL) {
    pPipeExtIn->mExtPipeStatIn.face_stat =
      m_rBUF_INFO.stt[FD_STT].data()->raw_stat;
    pPipeExtIn->mExtPipeStatIn.face_size =
      m_rBUF_INFO.stt[FD_STT].data()->raw_stat_size;
  }
  // SA BUF mapping AAO
  if (m_rBUF_INFO.stt[SA_STT].data() != NULL) {
    pPipeExtIn->mExtPipeStatIn.aisa_stat =
      m_rBUF_INFO.stt[SA_STT].data()->raw_stat;
    pPipeExtIn->mExtPipeStatIn.aisa_size =
      m_rBUF_INFO.stt[SA_STT].data()->raw_stat_size;
  }
  // FS BUF mapping AAO
  if (m_rBUF_INFO.stt[FS_STT].data() != NULL) {
    pPipeExtIn->mExtPipeStatIn.aifa_stat =
      m_rBUF_INFO.stt[FS_STT].data()->raw_stat;
    pPipeExtIn->mExtPipeStatIn.aifa_size =
      m_rBUF_INFO.stt[FS_STT].data()->raw_stat_size;
  }

  PACK_INFO_IN_GROUP(PipeEIGroup, pPipeExtIn->mExtPipeStatIn,
                     ae_ext_pipe_stat_in, AE_EXT_PIPE_STAT_IN);
  // ---

  // +++ pipe ext calculation
  AE_ALGO_COMMON_INFO PipeExtOutInfo = {0};
  AE_ALGO_COMMON_GROUP PipeExtOutGroup = {0};
  PipeExtOutGroup.count = 1;
  PipeExtOutGroup.group = &PipeExtOutInfo;
  PipeExtOutInfo.header = AE_EXT_PIPE_INFO_OUT;
  PipeExtOutInfo.size = sizeof(ae_ext_pipe_info_out);
  PipeExtOutInfo.ptr = &(m_rPipeOutput);

  ae_algo_ext(AE_EXT_CTRL_GET_PIPE_INFO, m_i4SensorIdx,
              reinterpret_cast<void*>(PipeEIGroup),
              sizeof(AE_ALGO_COMMON_GROUP),
              reinterpret_cast<void*>(&(PipeExtOutGroup)),
              sizeof(AE_ALGO_COMMON_GROUP));
  // ---

  // +++ pipe perframe
  ae_pipe_para_group *PipePfGroup = &(m_rPipeCalGroup.PipePerframeInfoGroup);
  CLEAR_GROUP_INFO(PipePfGroup);
  AE_FLOW_PIPE_PER_FRAME *pPipePerframe = &(rPipeCalInput.mPipePerframeInfo);

  /* ae_pipe_pf_common */
  pPipePerframe->mPfDataCommon.req_num = m_u4RequestNum;
  pPipePerframe->mPfDataCommon.mag_num = m_rBUF_INFO.last_stt_mag;
  PACK_INFO_IN_GROUP(PipePfGroup, pPipePerframe->mPfDataCommon,
                     ae_pipe_pf_common, AE_PIPE_PER_FRAME_COMMON);

  /* ae_pipe_pf_dbg */
  char value[PROPERTY_VALUE_MAX] = {'\0'};
  NSCam::Utils::Properties::property_get("vendor.debug.ae.pipe.log.enable",
                                         value, "0");
  pPipePerframe->mPfDataDbg.log_enable = atoi(value);
  PACK_INFO_IN_GROUP(PipePfGroup, pPipePerframe->mPfDataDbg, ae_pipe_pf_dbg,
                     AE_PIPE_PER_FRAME_DBG);

  /* ae_pipe_pf_info */
  PACK_INFO_IN_GROUP(PipePfGroup, m_rPipeOutput, ae_pipe_pf_info,
                     AE_PIPE_PER_FRAME_INFO);

  /* ae_pipe_pf_cust */
  PACK_INFO_IN_GROUP(PipePfGroup, m_rPipeCust, ae_pipe_pf_cust,
                     AE_PIPE_PER_FRAME_CUST);

  // ---

  // +++ pipe runtime
  ae_pipe_para_group *PipeRtGroup = &(m_rPipeCalGroup.PipeRunTimeInfoGroup);
  CLEAR_GROUP_INFO(PipeRtGroup);
  if (m_u4PlineMappingChangeFor & AE_PLINE_CHANGE_FOR_PIPE) {
    AE_FLOW_PIPE_RUN_TIME* pPipeRunTime = &(rPipeCalInput.mPipeRunTimeInfo);

    /* ae_pipe_rt_nvram */
    memcpy(&pPipeRunTime->mRtDataNvram.param_key, &m_rAEMapKey,
           sizeof(ae_pipe_param_map_key));
    PACK_INFO_IN_GROUP(PipeRtGroup, pPipeRunTime->mRtDataNvram,
                       ae_pipe_rt_nvram, AE_PIPE_RUN_TIME_NVRAM);
  }
  // ---

  // +++ pipe main
  ae_pipe_para_group *PipeMainGroup = &(m_rPipeCalGroup.PipeMainInInfoGroup);
  CLEAR_GROUP_INFO(PipeMainGroup);
  AE_FLOW_PIPE_MAIN_IN *pPipeMainIn = &(rPipeCalInput.mPipeMainIn);

  /* ae_pipe_main_in_common */
  pPipeMainIn->mMainInDataCommon.cur_cam_id = m_i4SensorIdx;
  pPipeMainIn->mMainInDataCommon.master_cam_id = m_i4MasterCamIdx;
  PACK_INFO_IN_GROUP(PipeMainGroup, pPipeMainIn->mMainInDataCommon,
                     ae_pipe_main_in_common, AE_PIPE_MAIN_IN_COMMON);

  /* ae_pipe_main_in_stat */
  if (m_rBUF_INFO.stt[LAST_STT].data() != NULL) {
    pPipeMainIn->mMainInDataStat.raw_stat =
      m_rBUF_INFO.stt[LAST_STT].data()->raw_stat;
    pPipeMainIn->mMainInDataStat.raw_size =
      m_rBUF_INFO.stt[LAST_STT].data()->raw_stat_size;
    PACK_INFO_IN_GROUP(PipeMainGroup, pPipeMainIn->mMainInDataStat,
                       ae_pipe_main_in_stat, AE_PIPE_MAIN_IN_STAT);
  }
  /* ae_pipe_main_in_hqc */

  // ---

  // +++ pipe info calculation
  ae_pipe_ctrl(AE_PIPE_CTRL_SET_VSYNC_INFO, m_i4SensorIdx,
               reinterpret_cast<void*>(PipePfGroup),
               sizeof(ae_pipe_para_group), 0, 0);
  if (m_u4PlineMappingChangeFor & AE_PLINE_CHANGE_FOR_PIPE) {
    ae_pipe_ctrl(AE_PIPE_CTRL_SET_RUN_TIME_INFO, m_i4SensorIdx,
                 reinterpret_cast<void*>(PipeRtGroup),
                 sizeof(ae_pipe_para_group), 0, 0);
    m_u4PlineMappingChangeFor &= ~AE_PLINE_CHANGE_FOR_PIPE;
  }
  ae_pipe_para_unit PipeMainOutInfo = {0};
  ae_pipe_para_group PipeMainOutGroup = {0};
  PipeMainOutGroup.count = 1;
  PipeMainOutGroup.group = &PipeMainOutInfo;
  PipeMainOutInfo.header = AE_PIPE_MAIN_OUT_INFO;
  PipeMainOutInfo.size = sizeof(ae_pipe_main_out_info);
  PipeMainOutInfo.ptr = &(m_rPipeOutput);
  ae_pipe_main(m_i4SensorIdx,
               reinterpret_cast<void*>(PipeMainGroup),
               sizeof(ae_pipe_para_group),
               reinterpret_cast<void*>(&(PipeMainOutGroup)),
               sizeof(ae_pipe_para_group));
  AE_LOG(AE_LOG_LV_2, "pipe_info(0/1/2):%d/%d/%d\n",
    m_rPipeOutput.pipe_info[0], m_rPipeOutput.pipe_info[1],
    m_rPipeOutput.pipe_info[2]);

  // ---
  return S_AE_OK;
}

/* CPU AE: calculate CPU AE */
MRESULT AeMgr::calculateCPUAE(MBOOL bUpdateSetting) {
  AE_FLOW_CPU_CALCULATE_INFO_T rCPUCalInput;
  memset(&m_rCPUCalOutput, 0, sizeof(AE_FLOW_ALGO_MAIN_OUT));
  prepareCPUCalculateInfo(&rCPUCalInput, &m_rCPUCalGroup);

  if (m_pIAeFlowCPU->calculateAE(reinterpret_cast<MVOID*>(&m_rCPUCalGroup),
                                 reinterpret_cast<MVOID*>(&m_rCPUCalOutput))) {
    /* AI-Shutter */
    if (m_bEnAiShutter && m_eAEMode != LIB3A_AE_MODE_OFF &&
        !m_bSkipAiShutterCalc) {
      updateAiShutterCalcInfo();
      calcAiShutter(
          m_rCPUCalOutput.mMainOutDataExp.output_setting.table[AE_EXP_MODE_NE],
          &m_sAiShutterCalOut);
      AE_LOGD_IF(
          m_bAutoTestEnable,
          "[CAT][AIShutter]flk_enabled:%d flk_detect:%d "
          "flk_50hz:%d ae_shutter:%lld "
          "ai_shutter:%lld\n",
          m_bFlickerEnabled, m_u4AiShutterFlickerMode, MFALSE,
          m_rCPUCalOutput.mMainOutDataExp.output_setting.table[AE_EXP_MODE_NE]
                  .exposure_ns /
              1000,
          m_sAiShutterCalOut.sExpoSetting.exposure_ns / 1000);
    }
    if (m_bSkipAiShutterCalc) {
      m_bSkipAiShutterCalc = MFALSE;
    }

    if (!getAESkipCalcDecision(E_SKIP_CALC))
      checkADBCmdCtrl();

    if (m_bAdbAEPreviewUpdate || m_u4VerifyCase) {
      memcpy(&(m_rAESettingPreview), &(m_rADBAESetting),
             sizeof(ae_algo_main_out_exp));
    } else if (bUpdateSetting) {
      memcpy(&(m_rAESettingPreview), &(m_rCPUCalOutput.mMainOutDataExp),
             sizeof(ae_algo_main_out_exp));
    } else {
      AE_LOG(AE_LOG_LV_1, "Dummy request, only update AE info\n");
    }
    if (m_bAdbAECaptureUpdate) {
      memcpy(&(m_rAESettingCapture), &(m_rADBAESetting),
             sizeof(ae_algo_main_out_exp));
    }
    m_pIAeFlowCPU->getAEInfoForISP(m_rAEInfo, m_rPipeCust);
    copyAEInfo2Mgr(&m_rAEInfo);

    if (m_bEnAiShutter && !m_bSkipAiShutterCalc && m_u1EnAisZsl) {
      AE_LOG(AE_LOG_LV_3, "Enable AIS Zsl, m_u1EnAisZsl:%d, target:%d \n",
             m_u1EnAisZsl, m_eAETargetMode);
      if (m_eAETargetMode == AE_MODE_NORMAL) {
        memcpy(&(m_rAESettingPreview.output_setting.table[AE_EXP_MODE_NE]),
               &(m_sAiShutterCalOut.sExpoSettingSmooth),
               sizeof(ae_exp_setting));
      } else {
        getAiShutterExpoSetting(
            m_rCPUCalOutput.mMainOutDataExp.output_setting
                .table[AE_EXP_MODE_SE],
            &(m_rAESettingPreview.output_setting.table[AE_EXP_MODE_SE]), MTRUE);
      }
    }

    if (m_strNDD_ODT_INFO.bNDD_enable) {
      getAlgoDbgData();
      if ((m_pAlgoDebugData[m_u4AlgoDbgIdx % ALGO_DBG_SUPPORT] != nullptr)
        && (m_i4AlgoDebugSize > 0)) {
        memcpy(m_pAlgoDebugData[m_u4AlgoDbgIdx % ALGO_DBG_SUPPORT] +
               m_i4AlgoDebugSize,
               &rCPUCalInput.mPerframeInfo, sizeof(AE_FLOW_ALGO_PER_FRAME));
        memcpy(m_pAlgoDebugData[m_u4AlgoDbgIdx % ALGO_DBG_SUPPORT] +
               m_i4AlgoDebugSize + sizeof(AE_FLOW_ALGO_PER_FRAME),
               &rCPUCalInput.mRunTimeInfo, sizeof(AE_FLOW_ALGO_RUN_TIME));
      }
    }
    doPipeCal(&rCPUCalInput);

    // when ae sync mode is off, disable invalidDisaply by itself
    // (when ae sync mode is on, invalidDisaply is controlled by ae sync mgr)
    if (m_bInvalidDisplay && bUpdateSetting && !m_bIsAESync) {
        // bUpdateSetting true => not a dummy request
        m_bInvalidDisplay = MFALSE;
        AE_LOG(AE_LOG_LV_1, "SensorIdx:%d, disable m_bInvalidDisplay\n",
            m_i4SensorIdx);
    }
  } else {
    AE_LOGE("SensorDev:%d can't get AE algo result\n", m_eSensorDev);
  }
  clearBufferInfo(CLEAR_PERFRAME);
  return S_AE_OK;
}

/* CPU AE: get histogram window config*/
MRESULT AeMgr::gethistcfg() {
  // prepare common struct
  ae_ext_aaho_cfg_nvram_in cfg_nvram;
  FillInMappingKey(cfg_nvram, m_rAEMapKey);
  cfg_nvram.map_path = sqlitemod::getDBPathFromInstall(m_pCustomDBPath);
  cfg_nvram.param_path =
      sqlitemod::getDBPathFromInstall<db_kIdx_ae>(m_pCustomDBPath);
  ae_ext_aaho_cfg_v7_0_in cfg_aaho_param;
  memset(&cfg_aaho_param, 0, sizeof(ae_ext_aaho_cfg_v7_0_in));
  cfg_aaho_param.zoom_change = m_eZoomWinInfo.bZoomChange;
  cfg_aaho_param.offset_x = m_eZoomWinInfo.u4XOffset;
  cfg_aaho_param.offset_y = m_eZoomWinInfo.u4YOffset;
  cfg_aaho_param.win_width = m_eZoomWinInfo.u4XWidth;
  cfg_aaho_param.win_height = m_eZoomWinInfo.u4YHeight;
  cfg_aaho_param.pixel_width = m_i4TgWidth;
  cfg_aaho_param.pixel_height = m_i4TgHeight;
  cfg_aaho_param.aao_width = m_u4AAOWidth;
  cfg_aaho_param.aao_height = m_u4AAOHeight;
  AE_ALGO_COMMON_GROUP *CfgInGroup = &(m_rAEExtCfgGroup.AEExtCfgInGroup);
  CLEAR_GROUP_INFO(CfgInGroup);
  PACK_INFO_IN_GROUP(CfgInGroup, cfg_nvram,
                     ae_ext_aaho_cfg_nvram_in, AE_EXT_AAHO_CFG_NVRAM_IN);
  PACK_INFO_IN_GROUP(CfgInGroup, cfg_aaho_param,
                     ae_ext_aaho_cfg_v7_0_in, AE_EXT_AAHO_CFG_IN);

  AE_ALGO_COMMON_GROUP *CfgOutGroup = &(m_rAEExtCfgGroup.AEExtCfgOutGroup);
  CLEAR_GROUP_INFO(CfgOutGroup);
  PACK_INFO_IN_GROUP(CfgOutGroup, m_rAEStatHistCfg,
                     ae_ext_aaho_cfg_v7_0_out, AE_EXT_AAHO_CFG_OUT);
  ae_algo_ext((MUINT32)AE_EXT_CTRL_GET_AAHO_CFG, m_i4SensorIdx,
              reinterpret_cast<void*>(CfgInGroup),
              sizeof(AE_ALGO_COMMON_GROUP),
              reinterpret_cast<void*>(CfgOutGroup),
              sizeof(AE_ALGO_COMMON_GROUP));
  AE_LOG(AE_LOG_LV_1,
         "[input] aao_cfg "
         "zoom(change/offset_x/offset_y/width/height):%d/%d/%d/%d/%d "
         "[output] aao_win(x_low/x_hi/y_low/y_hi):%d/%d/%d/%d "
         "aaho_win "
         "enable/out_mode/bin_mode(le/se)/y_high/y_low/x_high/x_low/"
         "y_s_rto/y_e_rto/x_s_rto/x_e_rto(0/1/2/3/4/5):"
         "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%d/%d/%d)/"
         "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%d/%d/%d)/"
         "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%d/%d/%d)/"
         "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%d/%d/%d)/"
         "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%d/%d/%d)/"
         "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%d/%d/%d)\n",
         cfg_aaho_param.zoom_change, cfg_aaho_param.offset_x,
         cfg_aaho_param.offset_y, cfg_aaho_param.win_width,
         cfg_aaho_param.win_height, m_rAEStatHistCfg.aao_win.x_low,
         m_rAEStatHistCfg.aao_win.x_high, m_rAEStatHistCfg.aao_win.y_low,
         m_rAEStatHistCfg.aao_win.y_high, m_rAEStatHistCfg.aaho_win[0].enable,
         m_rAEStatHistCfg.aaho_win[0].out_mode,
         m_rAEStatHistCfg.aaho_win[0].bin_mode_le,
         m_rAEStatHistCfg.aaho_win[0].bin_mode_se,
         m_rAEStatHistCfg.aaho_win[0].hist_y_high,
         m_rAEStatHistCfg.aaho_win[0].hist_y_low,
         m_rAEStatHistCfg.aaho_win[0].hist_x_high,
         m_rAEStatHistCfg.aaho_win[0].hist_x_low,
         m_rAEStatHistCfg.aaho_cfg[0].hist_start_ratio_y,
         m_rAEStatHistCfg.aaho_cfg[0].hist_end_ratio_y,
         m_rAEStatHistCfg.aaho_cfg[0].hist_start_ratio_x,
         m_rAEStatHistCfg.aaho_cfg[0].hist_end_ratio_x,
         m_rAEStatHistCfg.aaho_win[1].enable,
         m_rAEStatHistCfg.aaho_win[1].out_mode,
         m_rAEStatHistCfg.aaho_win[1].bin_mode_le,
         m_rAEStatHistCfg.aaho_win[1].bin_mode_se,
         m_rAEStatHistCfg.aaho_win[1].hist_y_high,
         m_rAEStatHistCfg.aaho_win[1].hist_y_low,
         m_rAEStatHistCfg.aaho_win[1].hist_x_high,
         m_rAEStatHistCfg.aaho_win[1].hist_x_low,
         m_rAEStatHistCfg.aaho_cfg[1].hist_start_ratio_y,
         m_rAEStatHistCfg.aaho_cfg[1].hist_end_ratio_y,
         m_rAEStatHistCfg.aaho_cfg[1].hist_start_ratio_x,
         m_rAEStatHistCfg.aaho_cfg[1].hist_end_ratio_x,
         m_rAEStatHistCfg.aaho_win[2].enable,
         m_rAEStatHistCfg.aaho_win[2].out_mode,
         m_rAEStatHistCfg.aaho_win[2].bin_mode_le,
         m_rAEStatHistCfg.aaho_win[2].bin_mode_se,
         m_rAEStatHistCfg.aaho_win[2].hist_y_high,
         m_rAEStatHistCfg.aaho_win[2].hist_y_low,
         m_rAEStatHistCfg.aaho_win[2].hist_x_high,
         m_rAEStatHistCfg.aaho_win[2].hist_x_low,
         m_rAEStatHistCfg.aaho_cfg[2].hist_start_ratio_y,
         m_rAEStatHistCfg.aaho_cfg[2].hist_end_ratio_y,
         m_rAEStatHistCfg.aaho_cfg[2].hist_start_ratio_x,
         m_rAEStatHistCfg.aaho_cfg[2].hist_end_ratio_x,
         m_rAEStatHistCfg.aaho_win[3].enable,
         m_rAEStatHistCfg.aaho_win[3].out_mode,
         m_rAEStatHistCfg.aaho_win[3].bin_mode_le,
         m_rAEStatHistCfg.aaho_win[3].bin_mode_se,
         m_rAEStatHistCfg.aaho_win[3].hist_y_high,
         m_rAEStatHistCfg.aaho_win[3].hist_y_low,
         m_rAEStatHistCfg.aaho_win[3].hist_x_high,
         m_rAEStatHistCfg.aaho_win[3].hist_x_low,
         m_rAEStatHistCfg.aaho_cfg[3].hist_start_ratio_y,
         m_rAEStatHistCfg.aaho_cfg[3].hist_end_ratio_y,
         m_rAEStatHistCfg.aaho_cfg[3].hist_start_ratio_x,
         m_rAEStatHistCfg.aaho_cfg[3].hist_end_ratio_x,
         m_rAEStatHistCfg.aaho_win[4].enable,
         m_rAEStatHistCfg.aaho_win[4].out_mode,
         m_rAEStatHistCfg.aaho_win[4].bin_mode_le,
         m_rAEStatHistCfg.aaho_win[4].bin_mode_se,
         m_rAEStatHistCfg.aaho_win[4].hist_y_high,
         m_rAEStatHistCfg.aaho_win[4].hist_y_low,
         m_rAEStatHistCfg.aaho_win[4].hist_x_high,
         m_rAEStatHistCfg.aaho_win[4].hist_x_low,
         m_rAEStatHistCfg.aaho_cfg[4].hist_start_ratio_y,
         m_rAEStatHistCfg.aaho_cfg[4].hist_end_ratio_y,
         m_rAEStatHistCfg.aaho_cfg[4].hist_start_ratio_x,
         m_rAEStatHistCfg.aaho_cfg[4].hist_end_ratio_x,
         m_rAEStatHistCfg.aaho_win[5].enable,
         m_rAEStatHistCfg.aaho_win[5].out_mode,
         m_rAEStatHistCfg.aaho_win[5].bin_mode_le,
         m_rAEStatHistCfg.aaho_win[5].bin_mode_se,
         m_rAEStatHistCfg.aaho_win[5].hist_y_high,
         m_rAEStatHistCfg.aaho_win[5].hist_y_low,
         m_rAEStatHistCfg.aaho_win[5].hist_x_high,
         m_rAEStatHistCfg.aaho_win[5].hist_x_low,
         m_rAEStatHistCfg.aaho_cfg[5].hist_start_ratio_y,
         m_rAEStatHistCfg.aaho_cfg[5].hist_end_ratio_y,
         m_rAEStatHistCfg.aaho_cfg[5].hist_start_ratio_x,
         m_rAEStatHistCfg.aaho_cfg[5].hist_end_ratio_x);
  return S_AE_OK;
}

MRESULT AeMgr::getAAIcfg() {
  ae_ext_para_aai_in aai_in;
  aai_in.aao_height = m_u4AAOHeight;
  aai_in.aao_width = m_u4AAOWidth;
  AE_ALGO_COMMON_GROUP *AAIInGroup = &(m_rAEExtAAIGroup.ExtParaInGroup);
  CLEAR_GROUP_INFO(AAIInGroup);
  PACK_INFO_IN_GROUP(AAIInGroup, aai_in,
                     ae_ext_para_aai_in, AE_EXT_PARA_AAI_IN);

  ae_ext_para_aai_out aai_out;
  AE_ALGO_COMMON_GROUP *AAIOutGroup = &(m_rAEExtAAIGroup.ExtParaOutGroup);
  CLEAR_GROUP_INFO(AAIOutGroup);
  PACK_INFO_IN_GROUP(AAIOutGroup, aai_out,
                     ae_ext_para_aai_out, AE_EXT_PARA_AAI_OUT);
  ae_algo_ext((MUINT32)AE_EXT_CTRL_GET_PARA_INFO, m_i4SensorIdx,
              reinterpret_cast<void*>(AAIInGroup),
              sizeof(AE_ALGO_COMMON_GROUP),
              reinterpret_cast<void*>(AAIOutGroup),
              sizeof(AE_ALGO_COMMON_GROUP));

  m_u1AAIEnable = aai_out.map_mode;
  if (m_u1AAIEnable) {
    if (sizeof(aai_out.map_tbl) ==
        sizeof(uint8_t) * MTK_CAM_UAPI_ROI_MAP_BLK_NUM) {
      memcpy(&m_eAERoiMap, &(aai_out.map_tbl), sizeof(aai_out.map_tbl));
    } else {
      AE_LOGE("aai table size mismatch!\n");
    }
  }
  AE_LOG(AE_LOG_LV_2, "m_u1AAIEnable:%d aao w/h:%d/%d", m_u1AAIEnable,
         aai_out.aao_width, aai_out.aao_height);
  return S_AE_OK;
}

MRESULT AeMgr::readbackAEOUT(AE_FLOW_ALGO_PER_FRAME* pPerInfo,
                             AE_FLOW_ALGO_RUN_TIME* pRunInfo) {
  // 1.check OnDeviceTuning on/off
  if (m_strNDD_ODT_INFO.bODT_enable == 0) {
    AE_LOG(AE_LOG_LV_3, "OnDeviceTuning not enable\n");
    return E_AE_UNSUPPORT_MODE;
  }
  if (m_strNDD_ODT_INFO.bODT_AEOUT_enable == 0) {
    AE_LOG(AE_LOG_LV_3, "OnDeviceTuning kAE_OUT not enable\n");
    return E_AE_UNSUPPORT_MODE;
  }
  // 2.search AE_OUT file path
  if (m_strNDD_ODT_INFO.bODT_path_ready == MFALSE) {
    AE_LOG(AE_LOG_LV_1, "fail to find path of AE_OUT");
    return E_AE_UNSUPPORT_MODE;
  }
  // 3.open and read AE_OUT file
  FILE* pFile = fopen(m_strNDD_ODT_INFO.str_ODT_path.c_str(), "rb");
  if (!pFile) {
    AE_LOG(AE_LOG_LV_1, "fail to open file: %s ; erron = %d , reason = %s",
           m_strNDD_ODT_INFO.str_ODT_path.c_str(), errno, strerror(errno));
    return E_AE_UNSUPPORT_MODE;
  } else if (m_i4AlgoDebugSize > 0) {
    AE_LOG(AE_LOG_LV_1, "OnDeviceTuning replace patch: %s AlgoDebugSize:%d",
           m_strNDD_ODT_INFO.str_ODT_path.c_str(), m_i4AlgoDebugSize);
    if (fread(reinterpret_cast<void*>
        (m_pAlgoDebugData[m_u4AlgoDbgIdx % ALGO_DBG_SUPPORT]), 1,
        m_i4AlgoDebugSize, pFile) < m_i4AlgoDebugSize) {
      AE_LOG(AE_LOG_LV_1, "fread Debug error occurs ; erron = %d , reason = %s",
             errno, strerror(errno));
    }
    if (fread(reinterpret_cast<void*>(pPerInfo), 1,
              sizeof(AE_FLOW_ALGO_PER_FRAME),
              pFile) < sizeof(AE_FLOW_ALGO_PER_FRAME)) {
      AE_LOG(AE_LOG_LV_1, "fread PER error occurs ; erron = %d , reason = %s",
             errno, strerror(errno));
    }
    if (m_rBUF_INFO.last_ai3a.data() != NULL) {
        /* ae_algo_pf_aisa: assign SA info */
        if (m_rBUF_INFO.last_ai3a.data()->sa_output.sa_output_valid == 1 &&
            m_rBUF_INFO.last_ai3a.data()->sa_output.sa_buf != NULL) {
          pPerInfo->mPfDataAISA.tbl_size =
              m_rBUF_INFO.last_ai3a.data()->sa_output.sa_bufsize;
          pPerInfo->mPfDataAISA.map_tbl =
              m_rBUF_INFO.last_ai3a.data()->sa_output.sa_buf;
        }
        /* ae_algo_pf_aifa: assign FS info */
        if (m_rBUF_INFO.last_ai3a.data()->fs_output.fs_output_valid == 1 &&
            m_rBUF_INFO.last_ai3a.data()->fs_output.fs_buf != NULL) {
          pPerInfo->mPfDataAIFA.tbl_size =
              m_rBUF_INFO.last_ai3a.data()->fs_output.fs_bufsize;
          pPerInfo->mPfDataAIFA.map_tbl =
              m_rBUF_INFO.last_ai3a.data()->fs_output.fs_buf;
        }
    }
    AE_LOG(AE_LOG_LV_1, "OnDeviceTuning Req:%d Mag:%d\n",
      pPerInfo->mPfDataCommon.req_num, pPerInfo->mPfDataCommon.mag_num);
    if (fread(reinterpret_cast<void*>(pRunInfo), 1,
              sizeof(AE_FLOW_ALGO_RUN_TIME),
              pFile) < sizeof(AE_FLOW_ALGO_RUN_TIME)) {
      AE_LOG(AE_LOG_LV_1, "fread RUN error occurs ; erron = %d , reason = %s",
             errno, strerror(errno));
    }
    memset(&(pRunInfo->mRtDataDevice), 0, sizeof(ae_algo_rt_device));
    memset(&(pRunInfo->mRtDataCustCtrl), 0, sizeof(ae_algo_rt_cust_ctrl));
    memset(&(pRunInfo->mRtDataSeamlessSwitch), 0, sizeof(ae_algo_rt_seamless));

    if (EOF == fclose(pFile)) {
      AE_LOG(AE_LOG_LV_1, "fclose error occurs");
    }
    // 4.Provided to ae algo
    setAlgoDbgData();
  } else {
    AE_LOG(AE_LOG_LV_1, "AlgoDebugSize is 0");
    if (EOF == fclose(pFile)) {
      AE_LOG(AE_LOG_LV_1, "fclose error occurs");
    }
  }
  return S_AE_OK;
}
MRESULT AeMgr::setAlgoDbgData() {
  if (m_pAlgoDebugData[m_u4AlgoDbgIdx % ALGO_DBG_SUPPORT] != nullptr &&
    m_i4AlgoDebugSize > 0) {
  AE_ALGO_COMMON_GROUP *DbgGroup = &(m_rAECtrlDbgGroup.AECtrlDbgGroup);
  CLEAR_GROUP_INFO(DbgGroup);

  ae_algo_dbg_data dbg_in;
  dbg_in.dbg_size = m_i4AlgoDebugSize;
  dbg_in.dbg_info =
reinterpret_cast<void*>(m_pAlgoDebugData[m_u4AlgoDbgIdx % ALGO_DBG_SUPPORT]);

  PACK_INFO_IN_GROUP(DbgGroup, dbg_in, ae_algo_dbg_data, AE_ALGO_DBG_SET_DATA);
  ae_algo_ctrl((MUINT32)AE_ALGO_CTRL_DBG_INFO, m_i4SensorIdx,
               reinterpret_cast<void*>(DbgGroup),
               sizeof(AE_ALGO_COMMON_GROUP), NULL, NULL);
  }
  return S_AE_OK;
}

MRESULT AeMgr::getAlgoDbgData(MBOOL IsInit) {
  AE_ALGO_COMMON_GROUP *DbgGroup = &(m_rAECtrlDbgGroup.AECtrlDbgGroup);
  CLEAR_GROUP_INFO(DbgGroup);
  m_u4AlgoDbgIdx++;
  ae_algo_dbg_data dbg_in;
  dbg_in.dbg_size = m_i4AlgoDebugSize;
  dbg_in.dbg_info =
reinterpret_cast<void*>(m_pAlgoDebugData[m_u4AlgoDbgIdx % ALGO_DBG_SUPPORT]);

  PACK_INFO_IN_GROUP(DbgGroup, dbg_in, ae_algo_dbg_data, AE_ALGO_DBG_GET_DATA);
  ae_algo_ctrl((MUINT32)AE_ALGO_CTRL_DBG_INFO, m_i4SensorIdx, NULL, NULL,
               reinterpret_cast<void*>(DbgGroup),
               sizeof(AE_ALGO_COMMON_GROUP));

  if (m_pAlgoDebugData[m_u4AlgoDbgIdx % ALGO_DBG_SUPPORT] == nullptr
    && IsInit) {
    m_i4AlgoDebugSize = dbg_in.dbg_size;
    AE_LOG(AE_LOG_LV_3, "first init, get dbg size=%d", m_i4AlgoDebugSize);
    if ((m_i4AlgoDebugSize > 0) && m_strNDD_ODT_INFO.bNDD_enable) {
      m_i4AEDumpSize = m_i4AlgoDebugSize + sizeof(AE_FLOW_ALGO_PER_FRAME) +
                       sizeof(AE_FLOW_ALGO_RUN_TIME);
      for (int32_t i = 0; i < ALGO_DBG_SUPPORT; i++) {
        m_pAlgoDebugData[i] = new std::byte[m_i4AEDumpSize];
      }
      AE_LOG(AE_LOG_LV_3, "first init, %d %d", m_i4AlgoDebugSize,
             m_i4AEDumpSize);
    } else {
      AE_LOGE(
          "Failed to allocate memory for AlgoDebugData size(%d) "
          "is_enable_ndd(%d)",
          m_i4AlgoDebugSize, m_strNDD_ODT_INFO.bNDD_enable);
    }
  }

  return S_AE_OK;
}

MRESULT AeMgr::copyAlgoAEExptableInfo(ae_exp_setting_tbl* ae_algo_setting,
  const ae_exposure_setting_table* ae_flow_tbl) {
  ae_algo_setting->cnt = ae_flow_tbl->cnt;
  for (int i = AE_EXP_MODE_VVLE_T; i < AE_EXP_MODE_MAX_T; i++) {
    // ae_exp_setting_tbl
    ae_algo_setting->table[i].mode = ae_flow_tbl->table[i].mode;
    ae_algo_setting->table[i].ev = ae_flow_tbl->table[i].ev;
    ae_algo_setting->table[i].exposure_ns = ae_flow_tbl->table[i].exposure_ns;
    ae_algo_setting->table[i].exposure_line = 0;
    ae_algo_setting->table[i].afe_gain = ae_flow_tbl->table[i].afe_gain;
    ae_algo_setting->table[i].isp_gain = ae_flow_tbl->table[i].isp_gain;
    ae_algo_setting->table[i].iris = ae_flow_tbl->table[i].iris;
    ae_algo_setting->table[i].iso = ae_flow_tbl->table[i].iso;
    ae_algo_setting->table[i].iso_base = ae_flow_tbl->table[i].iso_base;
  }

  return S_AE_OK;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++//
//                     verification flow implement                            //
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++//

/* check if controlled by ADB cmd */
MRESULT AeMgr::checkADBCmdCtrl() {
  char value[PROPERTY_VALUE_MAX] = {'\0'};
  m_bAdbAELock = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.ae_mgr.lock", 0);
  m_bAdbAEPreviewUpdate = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.ae_mgr.preview.update", 0);
  m_bAdbAECaptureUpdate = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.ae_mgr.capture.update", 0);
  if (m_eAdbEVcompEnable) {
    m_eAPEVcomp = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.ae.ev_comp", 0);
  }
  MINT8 ais_zsl_en =
    AE_property_get_int32("vendor.debug.ae.aishutter.zsl.en", -1);
  // override EnAisZsl metata value if adb cmd is set to enable / disable
  m_u1EnAisZsl = (ais_zsl_en == -1) ? m_u1EnAisZsl : ais_zsl_en;

  if (m_bAdbAELock) {
    AE_LOG(AE_LOG_LV_1, "ADB AE lock, SensorDev:%d\n", m_eSensorDev);
  }
  if (m_bAdbAEPreviewUpdate || m_bAdbAECaptureUpdate) {
    uint32_t max_cnt = 0;
    switch (m_eAETargetMode) {
      case AE_MODE_STAGGER_3EXP_TARGET:
        max_cnt = 3;
        break;
      case AE_MODE_STAGGER_2EXP_TARGET:
      case AE_MODE_MSTREAM_VHDR_TARGET:
        max_cnt = 2;
        break;
      default:
        max_cnt = 1;
        break;
    }
    m_rADBAESetting.output_setting.cnt = 0;
    char* exp_mode[] = {"_vvle", "_vle", "_lle", "_le",  "",
                        "_me",   "_se",  "_sse", "_vse", "_vvse"};
    for (int i = AE_EXP_MODE_VVLE; i < AE_EXP_MODE_MAX; i++) {
      char property_exp[64] = {0};
      char property_afe[64] = {0};
      char property_isp[64] = {0};
      char property_iso[64] = {0};
      if (snprintf(property_exp, sizeof(property_exp),
                   "vendor.debug.ae_mgr.shutter") < 0) {
        AE_LOGE("property_exp snprintf error\n");
      }
      if (snprintf(property_afe, sizeof(property_afe),
                   "vendor.debug.ae_mgr.sensorgain") < 0) {
        AE_LOGE("property_afe snprintf error\n");
      }
      if (snprintf(property_isp, sizeof(property_isp),
                   "vendor.debug.ae_mgr.ispgain") < 0) {
        AE_LOGE("property_isp snprintf error\n");
      }
      if (snprintf(property_iso, sizeof(property_iso),
                   "vendor.debug.ae_mgr.iso") < 0) {
        AE_LOGE("property_iso snprintf error\n");
      }
      uint64_t exposure_ns_ne = (uint64_t)
        (1000 * NSCam::Utils::Properties::property_get_int64(property_exp, 0));
      exposure_ns_ne = (exposure_ns_ne == 0) ? 10000000 : exposure_ns_ne;
      uint32_t afe_gain_ne =
          NSCam::Utils::Properties::property_get_int32(property_afe, 0);
      afe_gain_ne = (afe_gain_ne == 0) ? 2048 : afe_gain_ne;
      uint32_t isp_gain_ne =
          NSCam::Utils::Properties::property_get_int32(property_isp, 0);
      isp_gain_ne = (isp_gain_ne == 0) ? 4096 : isp_gain_ne;
      uint32_t iso_ne =
          NSCam::Utils::Properties::property_get_int32(property_iso, 0);
      iso_ne = (iso_ne == 0) ? 200 : iso_ne;

      strncat(property_exp, exp_mode[i], 64 - strlen(property_exp) - 1);
      strncat(property_afe, exp_mode[i], 64 - strlen(property_afe) - 1);
      strncat(property_isp, exp_mode[i], 64 - strlen(property_isp) - 1);
      strncat(property_iso, exp_mode[i], 64 - strlen(property_iso) - 1);

      uint64_t exposure_ns = (uint64_t)
        (1000 * NSCam::Utils::Properties::property_get_int64(property_exp, 0));
      uint64_t afe_gain =
          NSCam::Utils::Properties::property_get_int32(property_afe, 0);
      uint64_t isp_gain =
          NSCam::Utils::Properties::property_get_int32(property_isp, 0);
      uint64_t iso =
          NSCam::Utils::Properties::property_get_int32(property_iso, 0);

      AE_LOG(AE_LOG_LV_2, "%s:%lu %s:%lu %s:%lu %s:%lu\n", property_exp,
             exposure_ns, property_afe, afe_gain, property_isp, isp_gain,
             property_iso, iso);
      // default assign exp mode = -1
      m_rADBAESetting.output_setting.table[i].mode = 0;

      // not to parse adb cmd value when entering following conditions
      // 1. cnt >= max_cnt
      // 2. stagger 3 exp, not NE/ME/SE
      // 3. stagger 2 exp, not NE/SE
      // 4. mstream, not NE/SE
      // 5. mstream reconfig, not NE
      // 6. 1 exp, not NE
      if (m_rADBAESetting.output_setting.cnt >= max_cnt ||
          (m_eAETargetMode == AE_MODE_STAGGER_3EXP_TARGET &&
           (i != AE_EXP_MODE_NE && i != AE_EXP_MODE_ME &&
            i != AE_EXP_MODE_SE)) ||
          ((m_eAETargetMode == AE_MODE_STAGGER_2EXP_TARGET ||
            m_eAETargetMode == AE_MODE_MSTREAM_VHDR_TARGET) &&
           (i != AE_EXP_MODE_NE && i != AE_EXP_MODE_SE)) ||
          (max_cnt == 1 && i != AE_EXP_MODE_NE))
        continue;

      if (exposure_ns > 0 && iso > 0) {
        // assign exp & iso
        m_rADBAESetting.output_setting.cnt += 1;
        m_rADBAESetting.output_setting.table[i].mode = 1;
        m_rADBAESetting.output_setting.table[i].exposure_ns = exposure_ns;
        m_rADBAESetting.output_setting.table[i].iso = iso;
        m_rADBAESetting.output_setting.table[i].iso_base =
            m_rAeHwCfgCurrent.iso_base;
        afe_gain = iso * AE_GAIN_BASE_AFE / m_rAeHwCfgCurrent.iso_base;
        isp_gain = AE_GAIN_BASE_ISP;
        if (afe_gain > m_rAeHwCfgCurrent.max_gain) {
          afe_gain = m_rAeHwCfgCurrent.max_gain;
          isp_gain = iso * AE_GAIN_BASE_AFE * AE_GAIN_BASE_ISP /
                     m_rAeHwCfgCurrent.iso_base / m_rAeHwCfgCurrent.max_gain;
        }
        m_rADBAESetting.output_setting.table[i].afe_gain = afe_gain;
        m_rADBAESetting.output_setting.table[i].isp_gain = isp_gain;
        AE_LOG(AE_LOG_LV_2, "case1 i:%d Exp/Afe/Isp/ISO:%llu/%llu/%llu/%llu\n",
          i, exposure_ns, afe_gain, isp_gain, iso);
      } else if (exposure_ns > 0 && afe_gain > 0 && isp_gain_ne > 0) {
        // assign exp & afe & isp
        m_rADBAESetting.output_setting.cnt += 1;
        m_rADBAESetting.output_setting.table[i].mode = 1;
        m_rADBAESetting.output_setting.table[i].exposure_ns = exposure_ns;
        m_rADBAESetting.output_setting.table[i].afe_gain = afe_gain;
        m_rADBAESetting.output_setting.table[i].isp_gain = isp_gain_ne;
        m_rADBAESetting.output_setting.table[i].iso_base =
            m_rAeHwCfgCurrent.iso_base;
        iso = afe_gain * isp_gain_ne * m_rAeHwCfgCurrent.iso_base /
              AE_GAIN_BASE_ISP / AE_GAIN_BASE_AFE;
        m_rADBAESetting.output_setting.table[i].iso = iso;
        AE_LOG(AE_LOG_LV_2, "case2 i:%d Exp/Afe/Isp/ISO:%llu/%llu/%d/%llu\n",
          i, exposure_ns, afe_gain, isp_gain_ne, iso);
      } else {
        if (!(m_eAETargetMode == AE_MODE_STAGGER_3EXP_TARGET &&
              (i == AE_EXP_MODE_NE || i == AE_EXP_MODE_ME ||
               i == AE_EXP_MODE_SE)) &&
            !((m_eAETargetMode == AE_MODE_STAGGER_2EXP_TARGET ||
               m_eAETargetMode == AE_MODE_MSTREAM_VHDR_TARGET) &&
              (i == AE_EXP_MODE_NE || i == AE_EXP_MODE_SE)) &&
            !(i == AE_EXP_MODE_NE))
          continue;
        AE_LOG(AE_LOG_LV_2,
               "not assign any setting, i:%d use default Exp/Afe/Isp/ISO:"
               "%llu/%d/%d/%d\n",
               i, exposure_ns_ne, afe_gain_ne, isp_gain_ne, iso_ne);
        m_rADBAESetting.output_setting.cnt += 1;
        m_rADBAESetting.output_setting.table[i].mode = 1;
        m_rADBAESetting.output_setting.table[i].exposure_ns = exposure_ns_ne;
        m_rADBAESetting.output_setting.table[i].afe_gain = afe_gain_ne;
        m_rADBAESetting.output_setting.table[i].isp_gain = isp_gain_ne;
        m_rADBAESetting.output_setting.table[i].iso_base =
            m_rAeHwCfgCurrent.iso_base;
        iso = afe_gain * isp_gain_ne * m_rAeHwCfgCurrent.iso_base /
              AE_GAIN_BASE_ISP / AE_GAIN_BASE_AFE;
        m_rADBAESetting.output_setting.table[i].iso = iso;
      }
    }

    if (m_eAETargetMode == AE_MODE_STAGGER_3EXP_TARGET) {
      m_rADBAESetting.output_calc.cnt = 2;
      m_rADBAESetting.output_calc.full_ratio =
          1000 *
          m_rADBAESetting.output_setting.table[AE_EXP_MODE_NE].exposure_ns *
          m_rADBAESetting.output_setting.table[AE_EXP_MODE_NE].afe_gain /
          m_rADBAESetting.output_setting.table[AE_EXP_MODE_SE].exposure_ns /
          m_rADBAESetting.output_setting.table[AE_EXP_MODE_SE].afe_gain;
      m_rADBAESetting.output_calc.table[AE_EXP_MODE_NE].mode = 1;
      m_rADBAESetting.output_calc.table[AE_EXP_MODE_NE].ratio =
          1000 *
          m_rADBAESetting.output_setting.table[AE_EXP_MODE_NE].exposure_ns *
          m_rADBAESetting.output_setting.table[AE_EXP_MODE_NE].afe_gain /
          m_rADBAESetting.output_setting.table[AE_EXP_MODE_ME].exposure_ns /
          m_rADBAESetting.output_setting.table[AE_EXP_MODE_ME].afe_gain;
      m_rADBAESetting.output_calc.table[AE_EXP_MODE_ME].mode = 1;
      m_rADBAESetting.output_calc.table[AE_EXP_MODE_ME].ratio =
          1000 *
          m_rADBAESetting.output_setting.table[AE_EXP_MODE_ME].exposure_ns *
          m_rADBAESetting.output_setting.table[AE_EXP_MODE_ME].afe_gain /
          m_rADBAESetting.output_setting.table[AE_EXP_MODE_SE].exposure_ns /
          m_rADBAESetting.output_setting.table[AE_EXP_MODE_SE].afe_gain;
    } else if (m_eAETargetMode == AE_MODE_STAGGER_2EXP_TARGET ||
               m_eAETargetMode == AE_MODE_MSTREAM_VHDR_TARGET) {
      m_rADBAESetting.output_calc.cnt = 1;
      m_rADBAESetting.output_calc.full_ratio =
          1000 *
          m_rADBAESetting.output_setting.table[AE_EXP_MODE_NE].exposure_ns *
          m_rADBAESetting.output_setting.table[AE_EXP_MODE_NE].afe_gain /
          m_rADBAESetting.output_setting.table[AE_EXP_MODE_SE].exposure_ns /
          m_rADBAESetting.output_setting.table[AE_EXP_MODE_SE].afe_gain;
      m_rADBAESetting.output_calc.table[AE_EXP_MODE_NE].mode = 1;
      m_rADBAESetting.output_calc.table[AE_EXP_MODE_NE].ratio =
          1000 *
          m_rADBAESetting.output_setting.table[AE_EXP_MODE_NE].exposure_ns *
          m_rADBAESetting.output_setting.table[AE_EXP_MODE_NE].afe_gain /
          m_rADBAESetting.output_setting.table[AE_EXP_MODE_SE].exposure_ns /
          m_rADBAESetting.output_setting.table[AE_EXP_MODE_SE].afe_gain;
    } else {
      m_rADBAESetting.output_calc.full_ratio = 1000;
      m_rADBAESetting.output_calc.cnt = 1;
      m_rADBAESetting.output_calc.table[AE_EXP_MODE_NE].mode = 1;
      m_rADBAESetting.output_calc.table[AE_EXP_MODE_NE].ratio = 1000;
    }

    char Tablelog[512];
    getTableLog(
        &m_rADBAESetting.output_setting, sizeof(m_rADBAESetting.output_setting),
        &m_rADBAESetting.output_calc, sizeof(m_rADBAESetting.output_calc),
        Tablelog, sizeof(Tablelog));
    AE_LOG(AE_LOG_LV_1, "%s\n", Tablelog);
  }
  verifyPerframeCtrl();
  return S_AE_OK;
}

/* perframe exposure control verification */
MRESULT AeMgr::verifyPerframeCtrl() {
  char value[PROPERTY_VALUE_MAX] = {'\0'};
  NSCam::Utils::Properties::property_get(
      "vendor.debug.ae_mgr.perframetest.enable", value, "0");
  MUINT32 u4AdbVerificationCase = atoi(value);

  if (u4AdbVerificationCase == 0) {
    m_u4VerifyCase = u4AdbVerificationCase;
    return S_AE_OK;
  } else if (m_u4VerifyCase != u4AdbVerificationCase) {
    // test begin after verify enable
    memcpy(&(m_rBaseAESetting), &(m_rCPUCalOutput.mMainOutDataExp),
      sizeof(ae_algo_main_out_exp));
    m_u4VerifyCase = u4AdbVerificationCase;
    m_u4IndexTestCnt = 0;
  }

  MUINT32 u4TestStep = 10;
  if (m_u4VerifyCase && m_u4IndexTestCnt < 150) {
    memcpy(&(m_rADBAESetting), &(m_rBaseAESetting),
      sizeof(ae_algo_main_out_exp));
    ae_exp_setting *s_NE =
      &(m_rBaseAESetting.output_setting.table[AE_EXP_MODE_NE]);
    ae_exp_setting *adb_NE =
      &(m_rADBAESetting.output_setting.table[AE_EXP_MODE_NE]);
    switch (u4AdbVerificationCase) {
      case 1:  // Shutter delay frames [Exp:1x <-> 2x]
        if (m_u4IndexTestCnt % 20 < u4TestStep) {
          memcpy(&(m_rADBAESetting), &(m_rBaseAESetting),
            sizeof(ae_algo_main_out_exp));
        } else {
          adb_NE->exposure_ns = s_NE->exposure_ns * 2;
        }
        break;
      case 2:  // Gain delay frames [Gain:1x <-> 2x]
        if (m_u4IndexTestCnt % 20 < u4TestStep) {
          memcpy(&(m_rADBAESetting), &(m_rBaseAESetting),
            sizeof(ae_algo_main_out_exp));
        } else {
          if (s_NE->afe_gain * 2 > m_rAeHwCfgCurrent.max_gain) {
            adb_NE->afe_gain = s_NE->afe_gain / 2;
            adb_NE->iso = s_NE->iso / 2;
          } else {
            adb_NE->afe_gain = s_NE->afe_gain * 2;
            adb_NE->iso = s_NE->iso * 2;
          }
        }
        break;
      case 3:  // Delay frames IT [2x 1/2x <-> 1/2x 2x]
        if (m_u4IndexTestCnt % 20 < u4TestStep) {  // 0-9 20ms/1x
          memcpy(&(m_rADBAESetting), &(m_rBaseAESetting),
            sizeof(ae_algo_main_out_exp));
        } else {  // 10-19 10ms/2x
          if (s_NE->afe_gain * 2 > m_rAeHwCfgCurrent.max_gain) {
            adb_NE->exposure_ns = s_NE->exposure_ns * 2;
            adb_NE->afe_gain = s_NE->afe_gain / 2;
            adb_NE->iso = s_NE->iso / 2;
          } else {
            adb_NE->exposure_ns = s_NE->exposure_ns / 2;
            adb_NE->afe_gain = s_NE->afe_gain * 2;
            adb_NE->iso = s_NE->iso * 2;
          }
        }
        break;
      case 4:  // Perframe shutter command [Exp:1x <-> 2x]
        if (m_u4IndexTestCnt % 2) {
          adb_NE->exposure_ns = s_NE->exposure_ns * 2;
        } else {
          memcpy(&(m_rADBAESetting), &(m_rBaseAESetting),
            sizeof(ae_algo_main_out_exp));
        }
        break;
      case 5:  // Perframe gain command [Gain:1x <-> 2x]
        if (m_u4IndexTestCnt % 2) {
          if (s_NE->afe_gain * 2 > m_rAeHwCfgCurrent.max_gain) {
            adb_NE->afe_gain = s_NE->afe_gain / 2;
            adb_NE->iso = s_NE->iso / 2;
          } else {
            adb_NE->afe_gain = s_NE->afe_gain * 2;
            adb_NE->iso = s_NE->iso * 2;
          }
        } else {
          memcpy(&(m_rADBAESetting), &(m_rBaseAESetting),
            sizeof(ae_algo_main_out_exp));
        }
        break;
      case 6:  // Perframe command IT [10ms/6x<->30ms/2x]
        if (m_u4IndexTestCnt % 2) {
          if (s_NE->afe_gain * 2 > m_rAeHwCfgCurrent.max_gain) {
            adb_NE->exposure_ns = s_NE->exposure_ns * 2;
            adb_NE->afe_gain = s_NE->afe_gain / 2;
            adb_NE->iso = s_NE->iso / 2;
          } else {
            adb_NE->exposure_ns = s_NE->exposure_ns / 2;
            adb_NE->afe_gain = s_NE->afe_gain * 2;
            adb_NE->iso = s_NE->iso * 2;
          }
        } else {
          memcpy(&(m_rADBAESetting), &(m_rBaseAESetting),
            sizeof(ae_algo_main_out_exp));
        }
        break;
      case 7:  // Perframe framerate command [10ms/5x <-> 50ms/1x]
        adb_NE->exposure_ns =
          s_NE->exposure_ns * s_NE->afe_gain * s_NE->isp_gain /
          AE_GAIN_BASE_AFE / AE_GAIN_BASE_ISP;
        if (adb_NE->exposure_ns < 50000000)
          adb_NE->exposure_ns = 50000000;
        adb_NE->isp_gain = AE_GAIN_BASE_ISP;
        if (m_u4IndexTestCnt % 2) {
          adb_NE->exposure_ns /= 5;
          adb_NE->afe_gain = AE_GAIN_BASE_AFE * 5;
        } else {
          adb_NE->afe_gain = AE_GAIN_BASE_AFE;
        }
        adb_NE->iso = adb_NE->afe_gain * adb_NE->isp_gain * s_NE->iso_base /
              AE_GAIN_BASE_ISP / AE_GAIN_BASE_AFE;
        break;
      case 8:  // Shutter Linearity
        adb_NE->exposure_ns =
            5000000 * ((m_u4IndexTestCnt % 160) / u4TestStep + 1);
        adb_NE->afe_gain = AE_GAIN_BASE_AFE;
        adb_NE->isp_gain = AE_GAIN_BASE_ISP;
        adb_NE->iso = adb_NE->afe_gain * adb_NE->isp_gain * s_NE->iso_base /
              AE_GAIN_BASE_ISP / AE_GAIN_BASE_AFE;
        break;
      case 9:  // Gain Linearity
        adb_NE->exposure_ns =
            10000000;
        adb_NE->afe_gain =
            AE_GAIN_BASE_AFE * ((m_u4IndexTestCnt % 160) / u4TestStep + 1);
        adb_NE->isp_gain = AE_GAIN_BASE_ISP;
        adb_NE->iso = adb_NE->afe_gain * adb_NE->isp_gain * s_NE->iso_base /
              AE_GAIN_BASE_ISP / AE_GAIN_BASE_AFE;
        break;
      default:
        AE_LOGW("Test item:%d isn't supported \n", u4AdbVerificationCase);
        break;
    }
    adb_NE->iso_base = s_NE->iso_base;
    m_u4IndexTestCnt++;
  }

  AE_LOG(
      AE_LOG_LV_1,
      "[CAT][AE] sensor_index:%d u4AdbVerificationCase:%d "
      "u4IndexTestCnt:%d test_exposure:%lu test_sensorgain:%d test_dgngain:%d "
      "CWV:%d m_u4VerifyCase:%d\n",
      m_i4SensorIdx, u4AdbVerificationCase, m_u4IndexTestCnt,
      m_rADBAESetting.output_setting.table[AE_EXP_MODE_NE].exposure_ns / 1000,
      m_rADBAESetting.output_setting.table[AE_EXP_MODE_NE].afe_gain,
      m_rADBAESetting.output_setting.table[AE_EXP_MODE_NE].isp_gain,
      m_AEPerFrameInfo.rAEISPInfo.u4CWValue, m_u4VerifyCase);
  return S_AE_OK;
}

/* check if controlled by ADB cmd */
MRESULT AeMgr::checkADBAlgoCfg(ae_algo_pf_dbg* pInfo) {
  char value[PROPERTY_VALUE_MAX] = {'\0'};
  NSCam::Utils::Properties::property_get("vendor.debug.ae.manual.target_en",
                                         value, "0");
  pInfo->man_target_en = atoi(value);
  NSCam::Utils::Properties::property_get("vendor.debug.ae.manual.target", value,
                                         "47");
  pInfo->man_target = atoi(value);
  // NSCam::Utils::Properties::property_get("vendor.debug.ae.calib_en", value,
  //                                      "0");
  // pInfo->bEableCalib = atoi(value);
  NSCam::Utils::Properties::property_get("vendor.debug.ae.log.enable", value,
                                         "0");
  pInfo->log_enable = atoi(value);

  if (pInfo->man_target_en) {
    AE_LOG(AE_LOG_LV_1, "bEableManualTarget:%d u4ManualTarget:%d \n",
           pInfo->man_target_en, pInfo->man_target);
  }

  return S_AE_OK;
}
