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
#define FILE_NAME_SIZE 128

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++//
//                        AI-Shutter Read DB                                  //
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++//

MVOID AeMgr::setAIShutterDB(MVOID* pFeatureDB) {
  AiShutter_db_group* pAIShutterDB = &m_sAIShutterDB;

  memcpy(pAIShutterDB, reinterpret_cast<AiShutter_db_group*>(pFeatureDB),
          sizeof(AiShutter_db_group));
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++//
//                        AI-Shutter Calculation                              //
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++//

MRESULT AeMgr::initializeAiShutter() {
  if (m_pIAiShutterCalc) {
    strAiShutterInitIn sAiShutterInitIn;

    AE_LOG(AE_LOG_LV_3,
           "[AIShut_db_common] en_aishutter:%d "
           "max_acpt_mip/ratio/iso:%d/%d/%d"
           " max_target_width/record_num/iso_check_num/"
           "en_zsl_smooth/zsl_smooth_ratio:%d/%d/%d/%d/%d"
           " iso_check_idx:%d/%d/%d/%d/%d/%d/%d/%d/%d/%d"
           " iso_check_value:%d/%d/%d/%d/%d/%d/%d/%d/%d/%d"
           " prv_iso_check_idx:%d/%d/%d/%d/%d/%d/%d/%d/%d/%d"
           " prv_iso_check_value:%d/%d/%d/%d/%d/%d/%d/%d/%d/%d"
           " dark_iso_check_idx:%d/%d/%d/%d/%d/%d/%d/%d/%d/%d"
           " dark_iso_check_value:%d/%d/%d/%d/%d/%d/%d/%d/%d/%d"
           " dark_iso_check_thres:%d/%d/%d/%d/%d/%d/%d/%d/%d/%d\n",
           m_sAIShutterDB.strAiShutter_common.en_aishutter,
           m_sAIShutterDB.strAiShutter_common.max_acpt_mip,
           m_sAIShutterDB.strAiShutter_common.max_acpt_mip_ratio,
           m_sAIShutterDB.strAiShutter_common.max_acpt_iso,
           m_sAIShutterDB.strAiShutter_common.max_target_width,
           m_sAIShutterDB.strAiShutter_common.max_record_num,
           m_sAIShutterDB.strAiShutter_common.max_iso_check_num,
           m_sAIShutterDB.strAiShutter_common.en_zsl_smooth,
           m_sAIShutterDB.strAiShutter_common.zsl_smooth_ratio,
           m_sAIShutterDB.strAiShutter_common.iso_check_idx[0],
           m_sAIShutterDB.strAiShutter_common.iso_check_idx[1],
           m_sAIShutterDB.strAiShutter_common.iso_check_idx[2],
           m_sAIShutterDB.strAiShutter_common.iso_check_idx[3],
           m_sAIShutterDB.strAiShutter_common.iso_check_idx[4],
           m_sAIShutterDB.strAiShutter_common.iso_check_idx[5],
           m_sAIShutterDB.strAiShutter_common.iso_check_idx[6],
           m_sAIShutterDB.strAiShutter_common.iso_check_idx[7],
           m_sAIShutterDB.strAiShutter_common.iso_check_idx[8],
           m_sAIShutterDB.strAiShutter_common.iso_check_idx[9],
           m_sAIShutterDB.strAiShutter_common.iso_check_value[0],
           m_sAIShutterDB.strAiShutter_common.iso_check_value[1],
           m_sAIShutterDB.strAiShutter_common.iso_check_value[2],
           m_sAIShutterDB.strAiShutter_common.iso_check_value[3],
           m_sAIShutterDB.strAiShutter_common.iso_check_value[4],
           m_sAIShutterDB.strAiShutter_common.iso_check_value[5],
           m_sAIShutterDB.strAiShutter_common.iso_check_value[6],
           m_sAIShutterDB.strAiShutter_common.iso_check_value[7],
           m_sAIShutterDB.strAiShutter_common.iso_check_value[8],
           m_sAIShutterDB.strAiShutter_common.iso_check_value[9],
           m_sAIShutterDB.strAiShutter_common.prv_iso_check_idx[0],
           m_sAIShutterDB.strAiShutter_common.prv_iso_check_idx[1],
           m_sAIShutterDB.strAiShutter_common.prv_iso_check_idx[2],
           m_sAIShutterDB.strAiShutter_common.prv_iso_check_idx[3],
           m_sAIShutterDB.strAiShutter_common.prv_iso_check_idx[4],
           m_sAIShutterDB.strAiShutter_common.prv_iso_check_idx[5],
           m_sAIShutterDB.strAiShutter_common.prv_iso_check_idx[6],
           m_sAIShutterDB.strAiShutter_common.prv_iso_check_idx[7],
           m_sAIShutterDB.strAiShutter_common.prv_iso_check_idx[8],
           m_sAIShutterDB.strAiShutter_common.prv_iso_check_idx[9],
           m_sAIShutterDB.strAiShutter_common.prv_iso_check_value[0],
           m_sAIShutterDB.strAiShutter_common.prv_iso_check_value[1],
           m_sAIShutterDB.strAiShutter_common.prv_iso_check_value[2],
           m_sAIShutterDB.strAiShutter_common.prv_iso_check_value[3],
           m_sAIShutterDB.strAiShutter_common.prv_iso_check_value[4],
           m_sAIShutterDB.strAiShutter_common.prv_iso_check_value[5],
           m_sAIShutterDB.strAiShutter_common.prv_iso_check_value[6],
           m_sAIShutterDB.strAiShutter_common.prv_iso_check_value[7],
           m_sAIShutterDB.strAiShutter_common.prv_iso_check_value[8],
           m_sAIShutterDB.strAiShutter_common.prv_iso_check_value[9],
           m_sAIShutterDB.strAiShutter_common.dark_iso_check_idx[0],
           m_sAIShutterDB.strAiShutter_common.dark_iso_check_idx[1],
           m_sAIShutterDB.strAiShutter_common.dark_iso_check_idx[2],
           m_sAIShutterDB.strAiShutter_common.dark_iso_check_idx[3],
           m_sAIShutterDB.strAiShutter_common.dark_iso_check_idx[4],
           m_sAIShutterDB.strAiShutter_common.dark_iso_check_idx[5],
           m_sAIShutterDB.strAiShutter_common.dark_iso_check_idx[6],
           m_sAIShutterDB.strAiShutter_common.dark_iso_check_idx[7],
           m_sAIShutterDB.strAiShutter_common.dark_iso_check_idx[8],
           m_sAIShutterDB.strAiShutter_common.dark_iso_check_idx[9],
           m_sAIShutterDB.strAiShutter_common.dark_iso_check_value[0],
           m_sAIShutterDB.strAiShutter_common.dark_iso_check_value[1],
           m_sAIShutterDB.strAiShutter_common.dark_iso_check_value[2],
           m_sAIShutterDB.strAiShutter_common.dark_iso_check_value[3],
           m_sAIShutterDB.strAiShutter_common.dark_iso_check_value[4],
           m_sAIShutterDB.strAiShutter_common.dark_iso_check_value[5],
           m_sAIShutterDB.strAiShutter_common.dark_iso_check_value[6],
           m_sAIShutterDB.strAiShutter_common.dark_iso_check_value[7],
           m_sAIShutterDB.strAiShutter_common.dark_iso_check_value[8],
           m_sAIShutterDB.strAiShutter_common.dark_iso_check_value[9],
           m_sAIShutterDB.strAiShutter_common.dark_iso_check_thres[0],
           m_sAIShutterDB.strAiShutter_common.dark_iso_check_thres[1],
           m_sAIShutterDB.strAiShutter_common.dark_iso_check_thres[2],
           m_sAIShutterDB.strAiShutter_common.dark_iso_check_thres[3],
           m_sAIShutterDB.strAiShutter_common.dark_iso_check_thres[4],
           m_sAIShutterDB.strAiShutter_common.dark_iso_check_thres[5],
           m_sAIShutterDB.strAiShutter_common.dark_iso_check_thres[6],
           m_sAIShutterDB.strAiShutter_common.dark_iso_check_thres[7],
           m_sAIShutterDB.strAiShutter_common.dark_iso_check_thres[8],
           m_sAIShutterDB.strAiShutter_common.dark_iso_check_thres[9]);

    AE_LOG(AE_LOG_LV_3,
          "[AIShut_db_fd] en_fd_motion:%d max_ref_num:%d "
          "fd_lmkcv_thl:%d\n",
          m_sAIShutterDB.strAiShutter_fd.en_fd_motion,
          m_sAIShutterDB.strAiShutter_fd.max_ref_num,
          m_sAIShutterDB.strAiShutter_fd.fd_lmkcv_thl);

    AE_LOG(AE_LOG_LV_3,
          "[AIShut_db_gyro] en_gyro_motion:%d max_ref_num:%d "
          "en_dist_comp:%d"
          " nest_dist_comp:%d inft_dist_comp:%d\n",
          m_sAIShutterDB.strAiShutter_gyro.en_gyro_motion,
          m_sAIShutterDB.strAiShutter_gyro.max_ref_num,
          m_sAIShutterDB.strAiShutter_gyro.en_dist_comp,
          m_sAIShutterDB.strAiShutter_gyro.nest_dist_comp,
          m_sAIShutterDB.strAiShutter_gyro.inft_dist_comp);

    AE_LOG(AE_LOG_LV_3,
          "[AIShut_db_me] en_me_motion:%d me_mode:%d en_seg_calculate:%d "
          "en_ot_calculate:%d blk_conf_thl:%d blk_mot_thl:%d "
          "blk_mv_diff_thl:%d dark_thl:%d bb_ratio:%d "
          "upIIRCoef=%d, downIIRCoef=%d "
          "DilW=%d, DilH=%d, TempConnCompMax=%d, FinalConnCompMax=%d "
          "HumanIndex=%d, HumanCntThlRatio=%d, MainBoxAreaThlRatio=%d "
          "AccuThl=%d, AccuShiftThl=%d, HistStillBins=%d "
          "MotionCntHighThlRatio=%d, MotionCntLowThlRatio=%d, "
          "enIIRBlending=%d\n",
          m_sAIShutterDB.strAiShutter_me.en_me_motion,
          m_sAIShutterDB.strAiShutter_me.me_mode,
          m_sAIShutterDB.strAiShutter_me.en_seg_calculate,
          m_sAIShutterDB.strAiShutter_me.en_ot_calculate,
          m_sAIShutterDB.strAiShutter_me.blk_conf_thl,
          m_sAIShutterDB.strAiShutter_me.blk_mot_thl,
          m_sAIShutterDB.strAiShutter_me.blk_mv_diff_thl,
          m_sAIShutterDB.strAiShutter_me.dark_thl,
          m_sAIShutterDB.strAiShutter_me.bb_ratio,
          m_sAIShutterDB.strAiShutter_me.aishutterme_up_iircoef,
          m_sAIShutterDB.strAiShutter_me.aishutterme_down_iircoef,
          m_sAIShutterDB.strAiShutter_me.aiseg_dilation_width,
          m_sAIShutterDB.strAiShutter_me.aiseg_dilation_height,
          m_sAIShutterDB.strAiShutter_me.aiseg_temp_conncomp_maximum,
          m_sAIShutterDB.strAiShutter_me.aiseg_final_conncomp_maximum,
          m_sAIShutterDB.strAiShutter_me.aiseg_human_index,
          m_sAIShutterDB.strAiShutter_me.aiseg_human_cnt_thl_ratio,
          m_sAIShutterDB.strAiShutter_me.aiseg_mainbox_area_thl_ratio,
          m_sAIShutterDB.strAiShutter_me.mv_accumulate_thl,
          m_sAIShutterDB.strAiShutter_me.mv_accumulate_shift_thl,
          m_sAIShutterDB.strAiShutter_me.mv_histogram_still_bins,
          m_sAIShutterDB.strAiShutter_me.mv_motion_cnt_high_thl_ratio,
          m_sAIShutterDB.strAiShutter_me.mv_motion_cnt_low_thl_ratio,
          m_sAIShutterDB.strAiShutter_me.en_iir_blending);

    sAiShutterInitIn.pDeviceInfo = &m_rAeHwCfgCurrent;
    sAiShutterInitIn.pDeviceInfo_II = &m_rHwCfgCurrent;
    sAiShutterInitIn.pAIShutterDB = &m_sAIShutterDB;
    sAiShutterInitIn.u4TgSizeW = m_i4TgWidth;
    sAiShutterInitIn.u4TgSizeH = m_i4TgHeight;
    sAiShutterInitIn.u8UniKey = m_u8AiShutterUniKey;
    m_pIAiShutterCalc->init(&sAiShutterInitIn);
    AE_LOG(AE_LOG_LV_1, "u4TgSizeW/H: %d/%d, u8UniKey: %ld ",
           sAiShutterInitIn.u4TgSizeW, sAiShutterInitIn.u4TgSizeH,
           sAiShutterInitIn.u8UniKey);
  }
  return S_AE_OK;
}

MRESULT AeMgr::updateAISMEInfo(strAiShutterMeInfo &sAiShutterMeInfo) {
  memcpy(&m_sAiShutterMeInfo, &sAiShutterMeInfo, sizeof(strAiShutterMeInfo));

  // AISA Info
  m_sAiShutterMeInfo.rAisaInfo.u4Orient =
                         m_rBUF_INFO.last_ai3a.data()->sa_output.orientation;
  m_sAiShutterMeInfo.rAisaInfo.u4SAMagNum =
                         m_rBUF_INFO.last_ai3a.data()->sa_output.aao_magic_num;
  m_sAiShutterMeInfo.rAisaInfo.u4SABufSize =
                         m_rBUF_INFO.last_ai3a.data()->sa_output.sa_bufsize;
  m_sAiShutterMeInfo.rAisaInfo.u4SAWidth = m_u4AAOWidth;
  m_sAiShutterMeInfo.rAisaInfo.u4SAHeight = m_u4AAOHeight;
  m_sAiShutterMeInfo.rAisaInfo.pSABuf =
              (unsigned char*)m_rBUF_INFO.last_ai3a.data()->sa_output.sa_buf;
  if (m_eZoomWinInfo.u4XWidth > 0) {
    m_sAiShutterMeInfo.u4ZoomRatio = 100*m_i4TgWidth/m_eZoomWinInfo.u4XWidth;
  } else {
    AE_LOG(AE_LOG_LV_2, "Zoom XWidth:%d YHeight:%d",
            m_eZoomWinInfo.u4XWidth, m_eZoomWinInfo.u4YHeight);
    m_sAiShutterMeInfo.u4ZoomRatio = 100;
  }

  // Other Info
  m_sAiShutterMeInfo.rFdInfo = m_sAiShutterFdInfo;
  m_sAiShutterMeInfo.rOtInfo = m_sAiShutterOtInfo;

  if (m_bAiShutterMeDump) {
    dumpAiShutterMeBuf(m_sAiShutterMeInfo);
    dumpAiShutterAisaBuf(m_sAiShutterMeInfo.rAisaInfo);
  }
  return S_AE_OK;
}

MRESULT AeMgr::updateAiShutterCalcInfo() {
  if (m_pIAiShutterCalc) {
    /* AI-Shutter: update FD info */
    m_pIAiShutterCalc->ctrl(AI_SHUTTER_CTRL_UPDATE_FD_INFO, &m_sAiShutterFdInfo,
                            NULL);

    /* AI-Shutter: update Gyro info */
    m_pIAiShutterCalc->ctrl(AI_SHUTTER_CTRL_UPDATE_GYRO_INFO,
                            &m_sAiShutterGyroInfo, NULL);

    /* AI-Shutter: update Common info */

    if (m_rBUF_INFO.stt[LAST_STT].data() != NULL) {
      m_sAiShutterComInfo.pAaaStatBuf =
        m_rBUF_INFO.stt[LAST_STT].data()->raw_stat;
      m_sAiShutterComInfo.i4AaaBufSize =
        m_rBUF_INFO.stt[LAST_STT].data()->raw_stat_size;
      m_pIAiShutterCalc->ctrl(AI_SHUTTER_CTRL_UPDATE_COM_INFO,
                            &m_sAiShutterComInfo, NULL);
    }

    /* AI-Shutter: update ME info */
    if (m_bAiShutterMeDump) {
      dumpAiShutterFDInfo(m_sAiShutterFdInfo);
      dumpAiShutterOTInfo(m_sAiShutterOtInfo);
      if (m_rBUF_INFO.stt[LAST_STT].data() != NULL) {
        dumpAiShutterAaaInfo(m_sAiShutterComInfo,
                           m_rBUF_INFO.stt[LAST_STT].data()->magic_num,
                           m_rBUF_INFO.stt[LAST_STT].data()->time_stamp);
      }
      m_u8AiShutterDumpCnt++;
    }
    m_pIAiShutterCalc->ctrl(AI_SHUTTER_CTRL_UPDATE_ME_INFO, &m_sAiShutterMeInfo,
                            NULL);
  }
  return S_AE_OK;
}

MRESULT AeMgr::calcAiShutter(ae_exp_setting& rExpoSettingIn,
                             strAiShutterCalOut* pAiShutterCalOut) {
  /* AI-Shutter: get calculation result */
  memset(pAiShutterCalOut, 0, sizeof(strAiShutterCalOut));
  if (m_pIAiShutterCalc) {
    strAiShutterCalIn sAiShutterCalIn;
    memcpy(&(sAiShutterCalIn.sExpoSetting),
           &(rExpoSettingIn), sizeof(ae_exp_setting));

    sAiShutterCalIn.pShutterTbl = &m_rShutterTbl;
    sAiShutterCalIn.pGainTbl = &m_rGainTbl;
    sAiShutterCalIn.u4FlickerFreq = m_u4FlickerFrequency;
    sAiShutterCalIn.u8PrevFrameLength = m_u8FrameDurationPrevious;
    sAiShutterCalIn.u4HwMagicNum = m_rBUF_INFO.last_stt_mag;
    sAiShutterCalIn.u4AisMode = m_eAETargetMode;
    sAiShutterCalIn.u4HDRRatio = m_u4FullRatio;
    sAiShutterCalIn.u4IsAFSearching = m_u4IsAFSearching;
    sAiShutterCalIn.bZoomChange = m_eZoomWinInfo.bZoomChange;
    sAiShutterCalIn.i4LightValue_x10 = m_rAEInfo.ae_lv_x10;
    m_pIAiShutterCalc->ctrl(AI_SHUTTER_CTRL_GET_CALC_RESULT, &sAiShutterCalIn,
                            pAiShutterCalOut);

    AE_LOG(AE_LOG_LV_2,
           "mode: %d, Mag: %d,"
           "bExistMotion/u4MIP/u4FdMIP/u4GyroMIP/u4MeMIP: %d/%d/%d/%d/%d, "
           "modify expo: %ld/%d/%d (%d) -> %ld/%d/%d (%d), smooth expo: "
           "%ld/%d/%d (%d), "
           "bZSLSuggest/bAFSearching/bZoomChange/LV/motionConf: "
           "%d/%d/%d/%d/%d\n",
           sAiShutterCalIn.u4AisMode,
           m_rBUF_INFO.last_stt_mag,
           pAiShutterCalOut->bExistMotion, pAiShutterCalOut->u4MIP,
           pAiShutterCalOut->u4FdMIP, pAiShutterCalOut->u4GyroMIP,
           pAiShutterCalOut->u4MeMIP, sAiShutterCalIn.sExpoSetting.exposure_ns,
           sAiShutterCalIn.sExpoSetting.afe_gain,
           sAiShutterCalIn.sExpoSetting.isp_gain,
           sAiShutterCalIn.sExpoSetting.iso,
           pAiShutterCalOut->sExpoSetting.exposure_ns,
           pAiShutterCalOut->sExpoSetting.afe_gain,
           pAiShutterCalOut->sExpoSetting.isp_gain,
           pAiShutterCalOut->sExpoSetting.iso,
           pAiShutterCalOut->sExpoSettingSmooth.exposure_ns,
           pAiShutterCalOut->sExpoSettingSmooth.afe_gain,
           pAiShutterCalOut->sExpoSettingSmooth.isp_gain,
           pAiShutterCalOut->sExpoSettingSmooth.iso,
           pAiShutterCalOut->bZSLSuggestion,
           sAiShutterCalIn.u4IsAFSearching,
           sAiShutterCalIn.bZoomChange,
           sAiShutterCalIn.i4LightValue_x10,
           pAiShutterCalOut->bMotionConfidence);
  }
  return S_AE_OK;
}

MRESULT AeMgr::getAiShutterExpoSetting(ae_exp_setting& rExpoSettingIn,
                                       ae_exp_setting* pExpoSettingOut,
                                       MBOOL isSmooth) {
  memcpy(pExpoSettingOut, &(rExpoSettingIn), sizeof(ae_exp_setting));
  if (m_pIAiShutterCalc) {
    strAiShutterCalOut sAiShutterCalOut;
    calcAiShutter(rExpoSettingIn, &sAiShutterCalOut);
    if (isSmooth) {
      memcpy(pExpoSettingOut, &(sAiShutterCalOut.sExpoSettingSmooth),
             sizeof(ae_exp_setting));
    } else if (sAiShutterCalOut.bExistMotion) {
      memcpy(pExpoSettingOut, &(sAiShutterCalOut.sExpoSetting),
             sizeof(ae_exp_setting));
    }
    AE_LOG(AE_LOG_LV_2,
           "isSmooth: %d, modify expo: %ld/%d/%d (%d) -> %ld/%d/%d (%d)",
           isSmooth,
           rExpoSettingIn.exposure_ns, rExpoSettingIn.afe_gain,
           rExpoSettingIn.isp_gain, rExpoSettingIn.iso,
           pExpoSettingOut->exposure_ns, pExpoSettingOut->afe_gain,
           pExpoSettingOut->isp_gain, pExpoSettingOut->iso);
  }
  return S_AE_OK;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++//
//                         AI-Shutter Dump Data                               //
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++//

MBOOL AeMgr::dumpInfo(char* fileName,
                         char* folderName,
                         strAiShutterMeBuf& rLastBuf) {
  FILE* fp = fopen(fileName, "w");
  MINT32 ret = 0;

  if (NULL == fp) {
    AE_LOGE("fail to open file to save img: %s", fileName);
    MINT32 err = mkdir(folderName, S_IRWXU | S_IRWXG | S_IRWXO);
    AE_LOGE("err = %d", err);
    return MFALSE;
  } else {
    ret = fwrite(reinterpret_cast<void*>(rLastBuf.pBuf),
        1, rLastBuf.u4BufSize, fp);
    if (ret == MFALSE) {
      AE_LOGE("dumpInfo fwrite err = %d", ret);
    }
    ret = fclose(fp);
    if (ret == 0) {
      return MTRUE;
    } else {
      AE_LOGE("dumpInfo fclose err = %d", ret);
      return MFALSE;
    }
  }
}

MRESULT AeMgr::dumpAiShutterMeBuf(strAiShutterMeInfo& rLastRet) {
  char fileName[FILE_NAME_SIZE] = {0};
  char folderName[FILE_NAME_SIZE] = {0};
  strncpy(folderName, "/data/vendor/camera_dump/mebuf", FILE_NAME_SIZE);

  memset(fileName, 0, sizeof(fileName));
  if (snprintf(fileName, FILE_NAME_SIZE,
      "/data/vendor/camera_dump/mebuf/Reserved_1_K%ld_C%ld_M%d_T%ld.bin",
      m_u8AiShutterUniKey, m_u8AiShutterDumpCnt, rLastRet.u4MagNum,
      rLastRet.u8Timestamp) < 0) {
    AE_LOG(AE_LOG_LV_1, "Reserved_1 snprintf error occurs\n", __FUNCTION__);
  }
  if (dumpInfo(fileName, folderName, rLastRet.Reserved_1)) {
    AE_LOG(AE_LOG_LV_1, "%s\n", fileName);
  }

  memset(fileName, 0, sizeof(fileName));
  if (snprintf(fileName, FILE_NAME_SIZE,
      "/data/vendor/camera_dump/mebuf/Reserved_3_K%ld_C%ld_M%d_T%ld.bin",
      m_u8AiShutterUniKey, m_u8AiShutterDumpCnt, rLastRet.u4MagNum,
      rLastRet.u8Timestamp) < 0) {
    AE_LOG(AE_LOG_LV_1, "Reserved_3 snprintf error occurs\n", __FUNCTION__);
  }
  if (dumpInfo(fileName, folderName, rLastRet.Reserved_3)) {
    AE_LOG(AE_LOG_LV_1, "%s\n", fileName);
  }

  memset(fileName, 0, sizeof(fileName));
  if (snprintf(fileName, FILE_NAME_SIZE,
      "/data/vendor/camera_dump/mebuf/Reserved_2_K%ld_C%ld_M%d_T%ld.bin",
      m_u8AiShutterUniKey, m_u8AiShutterDumpCnt, rLastRet.u4MagNum,
      rLastRet.u8Timestamp) < 0) {
    AE_LOG(AE_LOG_LV_1, "Reserved_2 snprintf error occurs\n", __FUNCTION__);
  }
  if (dumpInfo(fileName, folderName, rLastRet.Reserved_2)) {
    AE_LOG(AE_LOG_LV_1, "%s\n", fileName);
  }

  memset(fileName, 0, sizeof(fileName));
  if (snprintf(fileName, FILE_NAME_SIZE,
       "/data/vendor/camera_dump/mebuf/Reserved_4_K%ld_C%ld_M%d_T%ld.bin",
       m_u8AiShutterUniKey, m_u8AiShutterDumpCnt, rLastRet.u4MagNum,
       rLastRet.u8Timestamp) < 0) {
    AE_LOG(AE_LOG_LV_1, "Reserved_4 snprintf error occurs\n", __FUNCTION__);
  }
  if (dumpInfo(fileName, folderName, rLastRet.Reserved_4)) {
    AE_LOG(AE_LOG_LV_1, "%s\n", fileName);
  }

  memset(fileName, 0, sizeof(fileName));
  if (snprintf(fileName, FILE_NAME_SIZE,
       "/data/vendor/camera_dump/mebuf/Reserved_5_K%ld_C%ld_M%d_T%ld.bin",
       m_u8AiShutterUniKey, m_u8AiShutterDumpCnt, rLastRet.u4MagNum,
       rLastRet.u8Timestamp) < 0) {
    AE_LOG(AE_LOG_LV_1, "Reserved_5 snprintf error occurs\n", __FUNCTION__);
  }
  if (dumpInfo(fileName, folderName, rLastRet.Reserved_5)) {
    AE_LOG(AE_LOG_LV_1, "%s\n", fileName);
  }

  return S_AE_OK;
}

MRESULT AeMgr::dumpAiShutterAisaBuf(strAiShutterAisaInfo &rLastRet) {
  char fileName[FILE_NAME_SIZE] = {0};
  char folderName[FILE_NAME_SIZE] = {0};
  MINT32 ret = 0;
  strncpy(folderName, "/data/vendor/camera_dump/mebuf", FILE_NAME_SIZE);

  if (rLastRet.u4SAMagNum != 0 && rLastRet.pSABuf != NULL) {
    snprintf(fileName, FILE_NAME_SIZE,
             "/data/vendor/camera_dump/mebuf/AISA_K%ld_C%ld_M%d_R%d.bin",
             m_u8AiShutterUniKey, m_u8AiShutterDumpCnt, rLastRet.u4SAMagNum,
             rLastRet.u4Orient);

    FILE* fp = fopen(fileName, "w");
    if (NULL == fp) {
      AE_LOGE("fail to open file to save img: %s", fileName);
      MINT32 err = mkdir(folderName, S_IRWXU | S_IRWXG | S_IRWXO);
      AE_LOGE("err = %d", err);
      return S_AE_OK;
    } else {
      AE_LOG(AE_LOG_LV_1, "%s\n", fileName);
      ret = fwrite(reinterpret_cast<void*>(rLastRet.pSABuf), 1,
        rLastRet.u4SABufSize, fp);
      if (ret == MFALSE) {
          AE_LOGE("dumpAiShutterFDInfo fwrite err = %d", ret);
      }
      ret = fclose(fp);
      if (ret == 0) {
          return MTRUE;
      } else {
          AE_LOGE("dumpAiShutterFDInfo fclose err = %d", ret);
          return MFALSE;
      }
    }
  }
  return S_AE_OK;
}

MBOOL AeMgr::dumpAiShutterFDInfo(strAiShutterFdInfo& rLastRet) {
  char fileName[FILE_NAME_SIZE] = {0};
  char folderName[FILE_NAME_SIZE] = {0};
  MINT32 ret = 0;
  strncpy(folderName, "/data/vendor/camera_dump/mebuf", FILE_NAME_SIZE);

  if (snprintf(fileName, FILE_NAME_SIZE,
               "/data/vendor/camera_dump/mebuf/FD_K%ld_C%ld.bin",
               m_u8AiShutterUniKey, m_u8AiShutterDumpCnt) < 0) {
    AE_LOG(AE_LOG_LV_1, "snprintf error occurs\n", __FUNCTION__);
  }

  FILE* fp = fopen(fileName, "w");
  MINT32 err;
  if (NULL == fp) {
    AE_LOGE("fail to open file to save img: %s", fileName);
    err = mkdir(folderName, S_IRWXU | S_IRWXG | S_IRWXO);
    AE_LOGE("err = %d", err);
    return S_AE_OK;
  } else {
    MINT32 i4Exist = rLastRet.bExistFd;
    MINT32 i4Left = rLastRet.eAEFDArea.areas[0].left;
    MINT32 i4Top = rLastRet.eAEFDArea.areas[0].top;
    MINT32 i4Right = rLastRet.eAEFDArea.areas[0].right;
    MINT32 i4Bottom = rLastRet.eAEFDArea.areas[0].bottom;
    MINT32 i4FullW = rLastRet.i4FullWidth;
    MINT32 i4FullH = rLastRet.i4FullHeight;
    char FDInfo[100] = "";
    if (snprintf(FDInfo, sizeof(FDInfo),
                 "FDInfo_K%ld_C%ld_E%d_L%d_T%d_R%d_B%d_FW%d_FH%d \n",
                 m_u8AiShutterUniKey, m_u8AiShutterDumpCnt, i4Exist, i4Left,
                 i4Top, i4Right, i4Bottom, i4FullW, i4FullH) < 0) {
      AE_LOG(AE_LOG_LV_1, "sprintf error occurs", __FUNCTION__);
    }
    AE_LOG(AE_LOG_LV_1, "%s\n", fileName);
    ret = fwrite(FDInfo, 1, sizeof(FDInfo), fp);
    if (ret == MFALSE) {
        AE_LOGE("dumpAiShutterFDInfo fwrite err = %d", ret);
    }
    ret = fclose(fp);
    if (ret == 0) {
        return MTRUE;
    } else {
        AE_LOGE("dumpAiShutterFDInfo fclose err = %d", ret);
        return MFALSE;
    }
  }
  return S_AE_OK;
}

MBOOL AeMgr::dumpAiShutterOTInfo(strAiShutterOtInfo& rLastRet) {
  char fileName[FILE_NAME_SIZE] = {0};
  char folderName[FILE_NAME_SIZE] = {0};
  strncpy(folderName, "/data/vendor/camera_dump/mebuf", FILE_NAME_SIZE);
  MINT32 ret = 0;

  if (snprintf(fileName, FILE_NAME_SIZE,
               "/data/vendor/camera_dump/mebuf/OT_K%ld_C%ld.bin",
               m_u8AiShutterUniKey, m_u8AiShutterDumpCnt) < 0) {
    AE_LOG(AE_LOG_LV_1, "sprintf error occurs", __FUNCTION__);
  }

  FILE* fp = fopen(fileName, "w");
  MINT32 err;
  if (NULL == fp) {
    AE_LOGE("fail to open file to save img: %s", fileName);
    err = mkdir(folderName, S_IRWXU | S_IRWXG | S_IRWXO);
    AE_LOGE("err = %d", err);
    return S_AE_OK;
  } else {
    MINT32 bValidOT = rLastRet.bValidOT;
    MINT32 i4Left = rLastRet.i4TrackingBox[0];
    MINT32 i4Top = rLastRet.i4TrackingBox[1];
    MINT32 i4Right = rLastRet.i4TrackingBox[2];
    MINT32 i4Bottom = rLastRet.i4TrackingBox[3];
    MFLOAT fTrustValue = rLastRet.fTrustValue;
    MINT32 i4FullW = rLastRet.i4FullWidth;
    MINT32 i4FullH = rLastRet.i4FullHeight;
    char OTInfo[100] = "";
    if (snprintf(OTInfo, sizeof(OTInfo),
                 "OTInfo_K%ld_C%ld_V%d_L%d_T%d_R%d_B%d_TV%f_FW%d_FH%d \n",
                 m_u8AiShutterUniKey, m_u8AiShutterDumpCnt, bValidOT, i4Left,
                 i4Top, i4Right, i4Bottom, fTrustValue, i4FullW, i4FullH) < 0) {
      AE_LOG(AE_LOG_LV_1, "sprintf error occurs", __FUNCTION__);
    }
    AE_LOG(AE_LOG_LV_1, "%s\n", fileName);
    ret = fwrite(OTInfo, 1, sizeof(OTInfo), fp);
    if (ret == MFALSE) {
        AE_LOGE("dumpAiShutterOTInfo fwrite err = %d", ret);
    }
    ret = fclose(fp);
    if (ret == 0) {
        return MTRUE;
    } else {
        AE_LOGE("dumpAiShutterOTInfo fclose err = %d", ret);
        return MFALSE;
    }
  }
  return S_AE_OK;
}

MBOOL AeMgr::dumpAiShutterAaaInfo(strAiShutterComInfo& rLastAaaRet,
                                  uint32_t mag_num, uint64_t time_stamp) {
  char fileName[FILE_NAME_SIZE] = {0};
  char folderName[FILE_NAME_SIZE] = {0};
  strncpy(folderName, "/data/vendor/camera_dump/mebuf", FILE_NAME_SIZE);

  memset(fileName, 0, sizeof(fileName));
  snprintf(fileName, FILE_NAME_SIZE,
           "/data/vendor/camera_dump/mebuf/AaaTsfo_K%ld_C%ld_M%d_T%ld.bin",
           m_u8AiShutterUniKey, m_u8AiShutterDumpCnt, mag_num, time_stamp);
  FILE* fp = fopen(fileName, "w");
  if (NULL == fp) {
    AE_LOGE("fail to open file to save img: %s", fileName);
    MINT32 err = mkdir(folderName, S_IRWXU | S_IRWXG | S_IRWXO);
    AE_LOGE("err = %d", err);
  } else {
    fwrite(reinterpret_cast<const void*>(rLastAaaRet.pAaaStatBuf->tsfo.data),
           4, 3602, fp);
    fclose(fp);
  }
  return S_AE_OK;
}

MBOOL AeMgr::dumpHwBufAAO(char* fileName,
                          char* folderName,
                          AE_STAT_RAW_DATA& rLastBuf,
                          uint32_t width,
                          uint32_t height) {
  FILE* fp = fopen(fileName, "w");
  MINT32 err = 0;

  if (NULL == fp) {
    AE_LOGE("fail to open file to save img: %s", fileName);
    err = mkdir(folderName, S_IRWXU | S_IRWXG | S_IRWXO);
    AE_LOGE("err = %d", err);
    return MFALSE;
  } else {
    err = fwrite(reinterpret_cast<void*>(rLastBuf.aao_r), 1,
           sizeof(uint16_t) * width * height * 5, fp);
    if (err != sizeof(uint16_t) * width * height * 5) {
      AE_LOGE("fwrite number error = %d\n", err);
      return MFALSE;
    }
    err = fclose(fp);
    if (err < 0) {
      AE_LOGE("fail to close file\n", err);
      return MFALSE;
    }
    return MTRUE;
  }
}

MBOOL AeMgr::dumpHwBufAAHO(char* fileName,
                           char* folderName,
                           AE_STAT_RAW_DATA& rLastBuf) {
  FILE* fp = fopen(fileName, "w");
  MINT32 ret = 0;

  if (NULL == fp) {
    AE_LOGE("fail to open file to save img: %s", fileName);
    MINT32 err = mkdir(folderName, S_IRWXU | S_IRWXG | S_IRWXO);
    AE_LOGE("err = %d", err);
    return MFALSE;
  } else {
    ret = fwrite(reinterpret_cast<void*>(rLastBuf.hist_r_le), 1,
           sizeof(uint32_t) * AE_HIST_MAX_BIN * 12, fp);
    if (ret == MFALSE) {
        AE_LOGE("dumpHwBufAAHO fwrite err = %d", ret);
    }
    ret = fclose(fp);
    if (ret == 0) {
        return MTRUE;
    } else {
        AE_LOGE("dumpHwBufAAHO fclose err = %d", ret);
        return MFALSE;
    }
  }
}
