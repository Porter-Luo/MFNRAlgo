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
#define LOG_TAG "af_mgr"

extern "C" {
#include <af_algo_if.h>
}
#include <af_mgr.h>

#include <sys/stat.h>
#include <sys/time.h>

#include <algorithm>
#include <cinttypes>
#include <cmath>
#include <vector>

// #include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"

#define LASER_TOUCH_REGION_W 0
#define LASER_TOUCH_REGION_H 0

#define AF_ENLOG_STATISTIC 2
#define AF_ENLOG_ROI 4

#define GYRO_THRESHOLD 15
#define MAX_PDMOVING_COUNT 6
#define FD_VISIBLE_PERCENT_THR 60

MRESULT AfMgr::setAFMode(int32_t eAFMode, uint32_t u4Caller) {
  if (m_i4EnableAF <= 0) {
    return S_AF_OK;
  }

  if (m_eCurAFMode == eAFMode) {
    if (m_eCurAFMode != E_AF_CONTROL_MODE_EDOF)
      return S_AF_OK;
  }

  ///////////////////////////////////////////////////////////////////////////////
  // 2019/08 fsc init when mode switch
  // move to reset
  /*
  fscInfo.SttNum = 0;
  fscInfo.SetCount = 0;
  fscInfo.DACInfo[0].DAC_From = m_sCurLensInfo.current_pos;
  fscInfo.DACInfo[0].DAC_To = m_sCurLensInfo.current_pos;
  fscInfo.DACInfo[0].Percent = 0;
  AFMGR_LOGD_IF(LEVEL_FLOW, "%s init fscInfo, %d %d %d %d %d", __FUNCTION__,
                fscInfo.SttNum, fscInfo.SetCount, fscInfo.DACInfo[0].DAC_From,
                fscInfo.DACInfo[0].DAC_To, fscInfo.DACInfo[0].Percent);
  */
  ///////////////////////////////////////////////////////////////////////////////

  /**
   *  Before new af mode is set, setting af area command is sent.
   */
  if (u4Caller == AF_MGR_CALLER) {
    AFMGR_LOGD("#(%5d,%5d) %s Dev(%d):ctl_afmode(%d)", m_u4ReqMagicNum,
               m_u4StaMagicNum, __FUNCTION__, m_i4CurrSensorDev, eAFMode);
  } else if (u4Caller == AF_CMD_CALLER) {
    AFMGR_LOGD("#(%5d,%5d) cmd-%s Dev(%d):ctl_afmode(%d)", m_u4ReqMagicNum,
               m_u4StaMagicNum, __FUNCTION__, m_i4CurrSensorDev, eAFMode);
  } else if (u4Caller == AF_SYNC_CALLER) {
    AFMGR_LOGD("#(%5d,%5d) sync-%s Dev(%d):ctl_afmode(%d)", m_u4ReqMagicNum,
               m_u4StaMagicNum, __FUNCTION__, m_i4CurrSensorDev, eAFMode);
  }

  m_eCurAFMode = eAFMode;

  af_AlgoModeEnum preLib3A_AfMode = m_eLIB3A_AFMode;
  switch (m_eCurAFMode) {
    case E_AF_CONTROL_MODE_OFF:
      // API2:The auto-focus routine does not control the lens.
      // Lens  is controlled by the application.
      m_eLIB3A_AFMode = AF_ALGO_MODE_MF;
      break;
    case E_AF_CONTROL_MODE_AUTO:
      if (m_aCurEMAFFlag == 0) {
        // Auto Focus for Single shot
        if (m_i4DgbLogLv) {
          m_eLIB3A_AFMode = (PROPERTY_GET("vendor.debug.af_mgr.fullscan", 0))
                                ? AF_ALGO_MODE_FULLSCAN
                                : AF_ALGO_MODE_AFS;
          if (m_eLIB3A_AFMode == AF_ALGO_MODE_FULLSCAN)
            m_sAFInput->full_scan_step = 30;
        } else {
          m_eLIB3A_AFMode = AF_ALGO_MODE_AFS;
        }
      } else {
        // Engineer Mode: Full Scan
        if (m_aCurEMAFFlag == EM_AF_FLAG_FULLSCAN_NORMAL) {
          // Full Scan
          m_eLIB3A_AFMode = AF_ALGO_MODE_FULLSCAN;
        } else if (m_aCurEMAFFlag ==
                   (EM_AF_FLAG_FULLSCAN_NORMAL | EM_AF_FLAG_TEMP_CALI)) {
          // Temperature Calibration
          m_eLIB3A_AFMode = AF_ALGO_MODE_TEMP_CALI;
        }
      }
      break;
    case E_AF_CONTROL_MODE_MACRO:
      m_eLIB3A_AFMode = AF_ALGO_MODE_MACRO;
      break;
    case E_AF_CONTROL_MODE_CONTINUOUS_VIDEO:
      m_eLIB3A_AFMode = AF_ALGO_MODE_AFC_VIDEO;
      break;
    case E_AF_CONTROL_MODE_CONTINUOUS_PICTURE:
      m_eLIB3A_AFMode = AF_ALGO_MODE_AFC;
      break;
    case E_AF_CONTROL_MODE_EDOF:
      m_eLIB3A_AFMode = AF_ALGO_MODE_OFF;
      break;
    default:
      m_eLIB3A_AFMode = AF_ALGO_MODE_AFS;
      break;
  }

  // log only.
  if (u4Caller == AF_MGR_CALLER) {
    AFMGR_LOGD("#(%5d,%5d) %s Dev(%d):lib_afmode %d->%d", m_u4ReqMagicNum,
               m_u4StaMagicNum, __FUNCTION__, m_i4CurrSensorDev,
               preLib3A_AfMode, m_eLIB3A_AFMode);
  } else {
    AFMGR_LOGD("#(%5d,%5d) cmd-%s Dev(%d):lib_afmode %d->%d", m_u4ReqMagicNum,
               m_u4StaMagicNum, __FUNCTION__, m_i4CurrSensorDev,
               preLib3A_AfMode, m_eLIB3A_AFMode);
  }

  // update parameters and status.
  UpdateState(EVENT_CMD_CHANGE_MODE);
  return S_AF_OK;
}

MRESULT AfMgr::setPauseAF(bool bIsPause) {
  if (m_bPauseAF != bIsPause) {
    if (bIsPause == MTRUE) {
      AFMGR_LOGD("#(%5d,%5d) cmd-%s %d->%d (PAUSE)", m_u4ReqMagicNum,
                 m_u4StaMagicNum, __FUNCTION__, m_bPauseAF, bIsPause);

      LockAlgo(AF_CMD_CALLER);
    } else {
      if (m_i4UnPauseReqNum == 0) {
        m_i4UnPauseReqNum =
            m_u4ReqMagicNum;  // The unpause event wait to take effect.

        AFMGR_LOGD("#(%5d,%5d) cmd-%s %d->%d (WAIT TO UNPAUSE)",
                   m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__, m_bPauseAF,
                   bIsPause);
      } else {
        if (m_u4StaMagicNum >= m_i4UnPauseReqNum) {
          // The unpause event takes effect from ReqMagNum.
          AFMGR_LOGD("#(%5d,%5d) cmd-%s %d->%d (CONTINUE)", m_u4ReqMagicNum,
                     m_u4StaMagicNum, __FUNCTION__, m_bPauseAF, bIsPause);

          UnlockAlgo(AF_CMD_CALLER);
          m_i4UnPauseReqNum = 0;
        }
      }
    }
  }

  return S_AF_OK;
}

MVOID AfMgr::checkStaticProperty() {
  m_i4DgbDisableAF = PROPERTY_GET("vendor.debug.af.force.disable", 0);

  m_i4DgbRtvEnable = PROPERTY_GET("vendor.debug.af.rtv.enable", 0);
  if (m_i4DgbRtvEnable) {
    m_rtvId[0] = PROPERTY_GET("vendor.debug.af.rtv.id_1", E_RTV_AF_CTRL_MODE);
    m_rtvId[1] = PROPERTY_GET("vendor.debug.af.rtv.id_2", E_RTV_AF_CTRL_STATE);
    m_rtvId[2] = PROPERTY_GET("vendor.debug.af.rtv.id_3", E_RTV_AF_ROI_TYPE);
    m_rtvId[3] =
        PROPERTY_GET("vendor.debug.af.rtv.id_4", E_RTV_AF_SEARCH_STATE);
    m_rtvId[4] = PROPERTY_GET("vendor.debug.af.rtv.id_5", E_RTV_AF_SEARCH_TYPE);
    m_rtvId[5] = PROPERTY_GET("vendor.debug.af.rtv.id_6", E_RTV_AF_ALGO_MODE);
    m_rtvId[6] = PROPERTY_GET("vendor.debug.af.rtv.id_7", E_RTV_AF_ALGO_STATE);
    m_rtvId[7] = PROPERTY_GET("vendor.debug.af.rtv.id_8", E_RTV_AF_LENS_POS);
  }

  m_i4DgbNvramIdx = PROPERTY_GET("vendor.debug.af.nvram.idx", -1);

  m_i4DbgAfegainQueue = PROPERTY_GET("vendor.debug.afegainqueue", 0);
  m_i4DbgAdpAlarm = PROPERTY_GET("vendor.debug.af_mgr.adpalarm", 0);
  m_i4DbgAutoBitTrue = PROPERTY_GET("vendor.afo.autobittrue.enable", 0);

  // debug switch
  m_i4DgbLogLv = PROPERTY_GET("vendor.debug.af_mgr.enable", 0);  // af flow
  m_i4DbgPDVerifyEn =
      PROPERTY_GET("vendor.debug.pd_verify_flow.enable", 0);  // pd flow
  m_i4DbgOneShotLog =
      PROPERTY_GET("vendor.debug.af_mgr_oneshot.enable", 0);  // af-oneshot flow
  m_i4DgbOneLineLv =
      PROPERTY_GET("vendor.debug.af_mgr.log.level", 0);  // af one-line log

  // CAT
  m_i4CatLogEnable = PROPERTY_GET("vendor.autotesttool.enable", 0);
}

MVOID AfMgr::checkDynamicProperty() {
  if (m_i4DbgPDVerifyEn) {
    i4IsLockAERequest = PROPERTY_GET("vendor.debug.afassist.lockae", 0) == 1
                            ? E_AF_LOCK_AE_REQ_FORCE_LOCK
                            : E_AF_LOCK_AE_REQ_NO_LOCK;
  }

  if (m_i4DgbLogLv) {
    m_i4DbgAutoBitTrue = PROPERTY_GET("vendor.debug.af_mgr.lockAF", 0);
  }
}

MINT32 AfMgr::process_doCommand(const af_calc_info_t& p_calc_info) {
  MINT32 err = 0;

  char dbgBuf[DBG_MSG_BUF_SZ];
  if (LEVEL_FLOW) {
    if (snprintf(dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
             "#(%5d,%5d) %s Dev(%d) metacommand: ", m_u4ReqMagicNum,
             m_u4StaMagicNum, __FUNCTION__, m_i4CurrSensorDev) < 0)
        AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
          __FUNCTION__);
    if (snprintf(dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
             "reqNum = %4d, afMode = %1d, focusDistance = %f, mfPos = %4d, ",
             p_calc_info.cmd_request_num, p_calc_info.cmd_af_mode,
             p_calc_info.cmd_focus_distance, p_calc_info.cmd_manual_af_pos) < 0)
         AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
          __FUNCTION__);
    if (p_calc_info.cmd_af_regions.count > 0) {
      if (snprintf(dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
               "afRegions = Count(%d), [L,T,R,B] = [%4d, %4d, %4d, %4d], ",
               p_calc_info.cmd_af_regions.count,
               p_calc_info.cmd_af_regions.areas[0].left,
               p_calc_info.cmd_af_regions.areas[0].top,
               p_calc_info.cmd_af_regions.areas[0].right,
               p_calc_info.cmd_af_regions.areas[0].bottom) < 0)
          AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
          __FUNCTION__);
    }
    if (snprintf(
        dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
        "eAutofocus = %1d, ePrecapture = %1d, triggerAF = %1d, pauseAF = %1d, ",
        p_calc_info.cmd_autofocus, p_calc_info.cmd_precapture,
        p_calc_info.cmd_trigger_af, p_calc_info.cmd_pause_af) < 0)
        AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
          __FUNCTION__);
    if (snprintf(dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
             "cropRegion = %4d, %4d, %4d, %4d, ", p_calc_info.cmd_crop_region_x,
             p_calc_info.cmd_crop_region_y, p_calc_info.cmd_crop_region_w,
             p_calc_info.cmd_crop_region_h) < 0)
        AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
          __FUNCTION__);
  }

  // 0. check dynamic property
  if (!err) {
    checkDynamicProperty();
  }
  // 1. metaCommand -> algoCommand
  if (!err) {
    //===== Regular commands =====//
    // requestNum
    m_sDoAFInput.algoCommand.requestNum =
        p_calc_info.cmd_request_num;                // command.requestNum;
    m_u4ReqMagicNum = p_calc_info.cmd_request_num;  // command.requestNum;
    m_eEvent = EVENT_NONE;

    if (m_i4IsBgCamBypass) {  // Background Cam low fps bypass AP cmd
      uint32_t af_mode = p_calc_info.cmd_af_mode;

      // Keep only conti. picture or video mode
      if (af_mode != E_AF_CONTROL_MODE_CONTINUOUS_VIDEO) {
        af_mode = E_AF_CONTROL_MODE_CONTINUOUS_PICTURE;
      }
      setAFMode(af_mode, AF_CMD_CALLER);
      m_sDoAFInput.algoCommand.afLibMode = m_eLIB3A_AFMode;

      if (m_bForceUnlockAE) {
        // cancel the current search
        m_sDoAFInput.algoCommand.bCancel = true;
        m_bForceUnlockAE = false;
      }
    } else {
      // afMode->LibAfMode
      setAFMode(p_calc_info.cmd_af_mode, AF_CMD_CALLER);
      m_sDoAFInput.algoCommand.afLibMode = m_eLIB3A_AFMode;

      // focusDistance -> mfPos
      setFocusDistance(p_calc_info.cmd_focus_distance);
      m_sDoAFInput.algoCommand.mfPos =
          (!m_i4IsCctOper) ? m_i4MFPos : m_i4CctMfPos;

      // cropRegion
      setCropRegionInfo(p_calc_info.cmd_crop_region_x,
                        p_calc_info.cmd_crop_region_y,
                        p_calc_info.cmd_crop_region_w,
                        p_calc_info.cmd_crop_region_h, AF_CMD_CALLER);
      // afRegions
      setAFArea(p_calc_info.cmd_af_regions);

      // pauseAF->eLockAlgo
      setPauseAF(p_calc_info.cmd_pause_af);
      // ePrecapture
      checkPrecapture(p_calc_info.cmd_precapture);
      // eAutofocus
      // Modified for decoulpe the AF from touch AE
      m_i4FlashTrigAF = p_calc_info.cmd_flash_af;
      if ((m_i4SyncAFtrig) && (E_AF_CONTROL_MODE_AUTO == m_eCurAFMode)) {
        checkAutoFocus(AfCommand_Start);
        AFMGR_LOGD("SyncAF: autofocus\n");
        m_i4SyncAFtrig = 0;
      } else {
        checkAutoFocus(p_calc_info.cmd_autofocus);
      }
      if (m_bForceUnlockAE) {
        // cancel the current search
        m_sDoAFInput.algoCommand.bCancel = true;
        m_bForceUnlockAE = false;
      }
      // triggerAF
      if (p_calc_info.cmd_trigger_af) {
        // Handling DirectTrigger, for touchAE/AF only
        if ((1 == m_i4IsDirectTrig) &&
            ((E_AF_CONTROL_MODE_AUTO == m_eCurAFMode) ||
            (E_AF_CONTROL_MODE_MACRO == m_eCurAFMode))) {
          if (LEVEL_FLOW) {
             if (snprintf(dbgBuf + strlen(dbgBuf),
                sizeof(dbgBuf) - strlen(dbgBuf),
                     "directTrigged at Autofocus by AF_MGR_CALLER ; "
                     "skip AF_CMD_CALLER triggerAF here, ") < 0)
                 AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
                 __FUNCTION__);
          }
        } else {
          triggerAF(AF_CMD_CALLER);
        }
        m_i4IsDirectTrig = 0;
      }
    }

    // skipAf
    m_sDoAFInput.algoCommand.isSkipAf = isSkipHandleAF();  // skip handleAF

    // update zoom region to algo
    m_sDoAFInput.afInput.ezoom.x = p_calc_info.cmd_crop_region_x;
    m_sDoAFInput.afInput.ezoom.y = p_calc_info.cmd_crop_region_y;
    m_sDoAFInput.afInput.ezoom.width = p_calc_info.cmd_crop_region_w;
    m_sDoAFInput.afInput.ezoom.height = p_calc_info.cmd_crop_region_h;

    if (LEVEL_FLOW) {
      if (snprintf(
          dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
          "/ algoCommand: requestNum = %4d, afLibMode = %2d, mfPos = %4d, "
          "eLockAlgo = %1d, bTrigger = %1d, bCancel = %1d, "
          "bTargetAssistMove = %1d, isSkipAf = %1d, isBypassCmd = %1d",
          m_sDoAFInput.algoCommand.requestNum,
          m_sDoAFInput.algoCommand.afLibMode, m_sDoAFInput.algoCommand.mfPos,
          m_sDoAFInput.algoCommand.eLockAlgo, m_sDoAFInput.algoCommand.bTrigger,
          m_sDoAFInput.algoCommand.bCancel,
          m_sDoAFInput.algoCommand.bTargetAssistMove,
          m_sDoAFInput.algoCommand.isSkipAf, m_i4IsBgCamBypass) < 0)
          AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
          __FUNCTION__);
    }
  }

  AFMGR_LOGD_IF(LEVEL_FLOW, "%s", dbgBuf);

  return err;
}
int32_t AfMgr::process_doStt(const af_calc_info_t& p_calc_info) {
  MINT32 err = 0;

  m_u4ReqMagicNum = p_calc_info.cmd_request_num;
  // afo_statistic_num now equal to afo_config_num from P1
  m_u4StaMagicNum = p_calc_info.afo_statistic_num;
  m_u4ConfigHWNum = p_calc_info.afo_config_num;

  m_u8SofTimeStamp = p_calc_info.afo_sof_timestamp;

  m_pAfoBuf = p_calc_info.afo_addr;

  // To update af stt profile
  if (p_calc_info.afo_blk_xnum <= 0 || p_calc_info.afo_blk_ynum <= 0 ||
      p_calc_info.afo_blk_xnum > MAX_AF_HW_WIN_X ||
      p_calc_info.afo_blk_ynum > MAX_AF_HW_WIN_Y) {
    AFMGR_LOGE(
        "#(%5d,%5d) %s HW-Setting Fail: i4HWBlkNumX = %d, i4HWBlkNumY = %d",
        p_calc_info.cmd_request_num, p_calc_info.afo_statistic_num,
        __FUNCTION__, p_calc_info.afo_blk_xnum, p_calc_info.afo_blk_ynum);
  } else if (NULL == p_calc_info.afo_addr) {
    AFMGR_LOGE("#(%5d,%5d) %s AFO Buffer NULL", p_calc_info.cmd_request_num,
               p_calc_info.afo_statistic_num, __FUNCTION__);
  } else {
    m_sAFInput->stat_profile.config_num = p_calc_info.afo_config_num;
    m_sAFInput->stat_profile.num_blk_x = p_calc_info.afo_blk_xnum;
    m_sAFInput->stat_profile.num_blk_y = p_calc_info.afo_blk_ynum;
    m_sAFInput->stat_profile.num_stride = p_calc_info.afo_blk_xnum;  // == blkX
    m_sAFInput->stat_qbn_enable = p_calc_info.afo_qbin_enabled;

    m_sAFInput->stat_profile.size_blk_x = m_i4HWBlkSizeX;  // unit: pixels
    m_sAFInput->stat_profile.size_blk_y = m_i4HWBlkSizeY;  // unit: pixels
    m_sAFInput->stat_profile.afo_stat_mode = m_u4AfoStatMode;
    m_sAFInput->stat_profile.afo_blk_sz_byte = m_u4AfoBlkSzByte;
    m_sAFInput->stat_profile.af_pos = m_sAFOutput->af_pos;
    // copy to setup_afo input
    memcpy(&m_sAFSetupAfoInput->stat_profile, &m_sAFInput->stat_profile,
           sizeof(af_StatProfile));

    AFMGR_LOGD_IF(
        LEVEL_FLOW,
        "#(%5d,%5d) %s Latency(%d) r_cfgNum(%d) BlkW,H(%3d,%3d blocks) Str(%3d "
        "blocks) BlkSzW,H(%4d,%4d pixels) BlkStatSz(%d bytes)",
        p_calc_info.cmd_request_num, p_calc_info.afo_statistic_num,
        __FUNCTION__, p_calc_info.afo_config_latency,
        m_sAFInput->stat_profile.config_num,
        m_sAFInput->stat_profile.num_blk_x,         // Width (blocks)
        m_sAFInput->stat_profile.num_blk_y,         // Height (blocks)
        m_sAFInput->stat_profile.num_stride,        // Stride (blocks)
        m_sAFInput->stat_profile.size_blk_x,        // Width (pixels)
        m_sAFInput->stat_profile.size_blk_y,        // Height (pixels)
        m_sAFInput->stat_profile.afo_blk_sz_byte);  // AFO 1 blocksize (bytes)

    // dbg log only
    if (LEVEL_STT) {
      const int32_t* data_ptr =
          reinterpret_cast<const int32_t*>(p_calc_info.afo_addr);
      int32_t data_w = 8 * p_calc_info.afo_blk_xnum;
      int32_t data_w_jump =
          clipValue((p_calc_info.afo_blk_xnum / 4) * 8, 8, 256);
      AFMGR_LOGD_IF(LEVEL_STT, "AFO_DBG: ");
      for (int32_t i = 0; i + 8 < data_w; i += data_w_jump) {
        AFMGR_LOGD_IF(LEVEL_STT,
                      "[blk %3d]%08x %08x %08x %08x "
                      "%08x %08x %08x %08x",
                      i / 8, data_ptr[i], data_ptr[i + 1], data_ptr[i + 2],
                      data_ptr[i + 3], data_ptr[i + 4], data_ptr[i + 5],
                      data_ptr[i + 6], data_ptr[i + 7]);
      }
      // AFMGR_LOGD_IF(LEVEL_STT, "\n");
    }
  }

  return err;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MINT32 AfMgr::process_doData(const af_calc_info_t& p_calc_info) {
  MINT32 err = 0;

  char dbgBuf[DBG_MSG_BUF_SZ];
  if (LEVEL_FLOW) {
    if (snprintf(dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
             "#(%5d,%5d) %s Dev(%d) ", m_u4ReqMagicNum, m_u4StaMagicNum,
             __FUNCTION__, m_i4CurrSensorDev) < 0)
        AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
          __FUNCTION__);
    if (snprintf(dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
             "IN: isCaptureIntent = %d, isFlashFrm = %d, "
             "max_fps = %d, do_sub = %d, ",
             p_calc_info.sys_is_capture_intent, p_calc_info.sys_is_flash_frame,
             p_calc_info.sys_max_fps_x1000, p_calc_info.sys_do_subsample) < 0)
        AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
          __FUNCTION__);
    if (snprintf(dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
             "GMV : %d, %d, %d, %d, %d; ", p_calc_info.gmv_x, p_calc_info.gmv_y,
             p_calc_info.gmv_conf_x, p_calc_info.gmv_conf_y,
             p_calc_info.gmv_max) < 0)
        AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
          __FUNCTION__);
  }
  m_u4AfCalcNum++;

  //===== To update tuning data =====//
  // DB-flow
  updateTuningData();

  //===== Irregular commands : To update FDInfo =====//
  setFDInfo(p_calc_info);

  // m_sAFSetupAfoInput->fd_info.is_fd_valid = 0;  // reset the isFdValid
  if (m_sAFIrgCommand.FDROI.is_fd_valid) {
    // To update the latest FDInfo to algo
    memcpy(&m_sAFSetupAfoInput->fd_info, &m_sAFIrgCommand.FDROI,
           sizeof(af_FdInfo));

    // To update the latest existing FDInfo to m_sPDRois[eIDX_ROI_ARRAY_FD]
    if (m_sAFSetupAfoInput->fd_info.count > 0) {
      // This would be reset while no fdinfo for a while (100ms)
      m_sPDRois[eIDX_ROI_ARRAY_FD].valid = MTRUE;
      m_sPDRois[eIDX_ROI_ARRAY_FD].info.type =
          ROI_TYPE_AF_to_PD(eAF_ROI_TYPE_FD);
      memcpy(&m_sPDRois[eIDX_ROI_ARRAY_FD].info.pd_roi,
             &m_sAFSetupAfoInput->fd_info.rect[0], sizeof(af_Area));
    }
    m_sAFIrgCommand.FDROI.is_fd_valid = 0;
  }

  // 1. flow information
  m_sAFInput->frame_num =
      m_u4ReqMagicNum;  // m_u4StaMagicNum;    // check-m_u4StaMagicNum
  m_sAFSetupAfoInput->frame_num = m_u4StaMagicNum;
  m_sAFInput->is_enter_cam = m_i4IsEnterCam;
  m_sAFInput->is_capture_intent =
      p_calc_info.sys_is_capture_intent;  // data.camsysInfo.isCaptureIntent;
  m_sAFInput->is_flash_frm =
      p_calc_info.sys_is_flash_frame;  // data.camsysInfo.isFlashFrm;
  m_sAFInput->cur_temperature =
      p_calc_info.sys_sensor_temperature;  // getSensorTemperature();

  // flow subsampling AF process
  m_bFlowSkipAlgo = 0;
  if (m_i4IsMStreamHDRMode == 0) {  // subsample only when non-m-stream mode
    if ((1 == p_calc_info.sys_do_subsample) ||
        (AF_PROC_BASE_FPS != m_i4TarProcFps)) {
      m_i4AfoFps = p_calc_info.sys_max_fps_x1000 / 1000;
      m_i4AfoSkipN = (m_i4AfoFps + (m_i4TarProcFps >> 1)) / m_i4TarProcFps;

      // check-m_u4StaMagicNum
      if ((m_i4AfoSkipN > 1) && ((m_u4AfCalcNum % m_i4AfoSkipN) > 0)) {
        m_bFlowSkipAlgo = 1;
      }
    }
  }

  if (LEVEL_FLOW) {
     if (snprintf(dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
             "AFOFpsInfo: calc(%d) afoFps(%d) SkipN(%d) bFlowSkip(%d), ",
             m_u4AfCalcNum, m_i4AfoFps, m_i4AfoSkipN, m_bFlowSkipAlgo) < 0)
         AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
          __FUNCTION__);
  }

  // 2. Lens info update
  if (m_i4ZoomLensSupport) {
    m_u8MvLensTS = p_calc_info.ozm_move_timestamp;
    m_sCurLensInfo.current_pos = p_calc_info.ozm_focus_cur_pos;
    m_sCurLensInfo.is_motor_moving = 0;  // Reserved field for un-used
    m_sCurLensInfo.inf_pos = p_calc_info.ozm_focus_inf_pos;
    m_sCurLensInfo.macro_pos = p_calc_info.ozm_focus_mac_pos;
    m_sCurLensInfo.is_support_sr = 0;
    m_sCurLensInfo.is_motor_open = 1;

    // ozoom only
    m_sAFInput->focus_stm_status = p_calc_info.ozm_focus_status;
    m_sAFInput->zoom_position = p_calc_info.ozm_zoom_cur_pos;
    m_sAFInput->zoom_stm_status = p_calc_info.ozm_zoom_status;
    m_sAFInput->zoom_target_factor = p_calc_info.cmd_zoom_target_factor;
    m_sAFInput->zoom_stop_request = p_calc_info.cmd_zoom_stop_request;
  } else {
    m_u8MvLensTS = p_calc_info.vcm_move_timestamp;
    m_sCurLensInfo.current_pos = p_calc_info.vcm_current_pos;
    if (m_sCurLensInfo.current_pos < 0)
      m_sCurLensInfo.current_pos =
          m_sStartOutput.initAlgoOutput.postured_init_pos;
    m_sCurLensInfo.is_motor_open = 1;
    m_sCurLensInfo.is_motor_moving = 0;  // Reserved field for un-used
    m_sCurLensInfo.inf_pos = 0;
    m_sCurLensInfo.macro_pos = 1023;
    m_sCurLensInfo.is_support_sr = 0;

    m_sAFInput->focus_stm_status = 0;
    m_sAFInput->zoom_stm_status = 0;
  }
  m_sAFInput->current_pos = m_sCurLensInfo.current_pos;
  m_sAFInput->inf_pos = m_sCurLensInfo.inf_pos;
  m_sAFInput->macro_pos = m_sCurLensInfo.macro_pos;
  m_sAFInput->is_motor_open = m_sCurLensInfo.is_motor_open;

  m_i4IsLensInitDone =
      (0 == m_sAFInput->focus_stm_status && (0 == m_sAFInput->zoom_stm_status))
          ? (1)
          : (0);

  if (LEVEL_FLOW) {
     if (snprintf(dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
             "LensInfo: curPos(%d) ts(%llu), ", m_sCurLensInfo.current_pos,
             m_u8MvLensTS) < 0)
         AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
          __FUNCTION__);
  }
  // Adaptive Compensation
  setAdptCompInfo(m_u8SofTimeStamp);

  // 3. AF information
  m_sAFInput->tg_sz.width_size = m_i4TGSzW;
  m_sAFInput->tg_sz.height_size = m_i4TGSzH;
  m_sAFInput->hw_sz.width_size = m_i4BINSzW;
  m_sAFInput->hw_sz.height_size = m_i4BINSzH;

  m_sAFInput->af_area = SelROIToFocusing(*m_sAFOutput);

  // 4. AE information
  // 4.1 push ispAeInfo(reqNum) into the Queue

  auto& ispaeinfo = p_calc_info.ispAeInfo;
  setIspAEInfo(ispaeinfo);

  // 4.2 get ispAeInfo(sttNum) from the Queue
  ISPAEInfo_T* ptrSensorSetting;
  ptrSensorSetting = getMatchedISPAEInfoFromFrameId(m_u4StaMagicNum);
  if (ptrSensorSetting->FrameNum != -1) {
    // settings => N+2
    m_sAFInput->ae_iso = ptrSensorSetting->realISOValue;
    m_sAFInput->ae_shutter_value = ptrSensorSetting->exposuretime;
    m_sAFInput->ae_cur_ev_x1000 = ptrSensorSetting->aeEvCurrValue;
  }
  // statistic ==> N

  m_sAFInput->ae_scene_lv = p_calc_info.ispAeInfo.lightValue_x10;
  m_sAFInput->ae_tar_ev_diff_x1000 = p_calc_info.ispAeInfo.aeEvTargetDiff;
  m_sAFInput->ae_is_need_converge = p_calc_info.ispAeInfo.isAENeedConverge;

  m_sAFInput->ae_is_stable = p_calc_info.ispAeInfo.isAEStable;
  if (m_eCurAFMode == E_AF_CONTROL_MODE_CONTINUOUS_VIDEO ||
      m_eCurAFMode == E_AF_CONTROL_MODE_CONTINUOUS_PICTURE) {
    m_sAFInput->ae_is_lv_diff_large = p_calc_info.ispAeInfo.isLVChangeTooMuch;
  } else {
    m_sAFInput->ae_is_lv_diff_large = 0;
  }

  m_sAFInput->ae_is_idx_reset = p_calc_info.ispAeInfo.isAEScenarioChange;

  // no use this field in algo ; fill below values for compatible
  m_sAFInput->ae_finer_ev_idx_base = 10;
  m_sAFInput->ae_ev_target_diff = m_sAFInput->ae_tar_ev_diff_x1000;
  m_sAFInput->ae_idx_current_f = m_sAFInput->ae_cur_ev_x1000;
  // no use this field in algo ; fill below values for compatible

  if (LEVEL_FLOW) {
    if (snprintf(dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
         "AeState: state(%d), ", p_calc_info.ispAeInfo.i4AEState) < 0)
         AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
          __FUNCTION__);
  }
  m_i4isAEStable = ((m_sAFInput->ae_is_stable == 1) ||
                    (2 == p_calc_info.ispAeInfo.i4AEState))
                       ? (1)
                       : (0);
  if (m_i4isAEStable) {
    // update state for AE stable or converged
    UpdateState(EVENT_AE_IS_STABLE);
  }

  m_i4IsMStreamHDRMode = p_calc_info.sys_is_mstream_hdr_mode;

  // 5. update g/gyro sensor data
  if (m_bFlowSkipAlgo == 0) {
    m_u8PreAcceTS = m_u8AcceTS;
    m_u8PreGyroTS = m_u8GyroTS;
    for (uint32_t i = 0; i < 3; i++) {
      m_i4AcceInfo[i] = p_calc_info.acce_value[i] * SENSOR_ACCE_SCALE;
      m_i4GyroInfo[i] = p_calc_info.gyro_value[i] * SENSOR_GYRO_SCALE;
    }
    m_u8AcceTS = p_calc_info.acce_time_stamp;
    m_u8GyroTS = p_calc_info.gyro_time_stamp;
    m_u4AcceScale = (p_calc_info.acce_valid) && (m_u8AcceTS != m_u8PreAcceTS)
                        ? (SENSOR_ACCE_SCALE)
                        : (0);
    m_u4GyroScale = (p_calc_info.gyro_valid) && (m_u8GyroTS != m_u8PreGyroTS)
                        ? (SENSOR_GYRO_SCALE)
                        : (0);
    // set acce/gyro to algo
    for (uint32_t i = 0; i < 3; i++) {
      m_sAFInput->acce[i] = m_i4AcceInfo[i];
      m_sAFInput->gyro[i] = m_i4GyroInfo[i];
    }
    m_sAFInput->acce_scale = m_u4AcceScale;
    m_sAFInput->gyro_scales = m_u4GyroScale;
    // get GyroValue
    double SqrGyroX = pow(m_i4GyroInfo[0], 2);
    double SqrGyroY = pow(m_i4GyroInfo[1], 2);
    double SqrGyroZ = pow(m_i4GyroInfo[2], 2);
    m_i4GyroValue = (int32_t)(sqrt(SqrGyroX + SqrGyroY + SqrGyroZ));
    // update Gyro stable info for Oneshot log
    m_i4GyroStable_Pre = m_i4GyroStable_Cur;
    m_i4GyroStable_Cur = (m_i4GyroValue > GYRO_THRESHOLD) ? (0) : (1);
  }
  // 6. Global motion vector information
  m_sAFInput->gmv_x = p_calc_info.gmv_x;            // data.gmvInfo.GMV_X;
  m_sAFInput->gmv_y = p_calc_info.gmv_y;            // data.gmvInfo.GMV_Y;
  m_sAFInput->gmv_conf_x = p_calc_info.gmv_conf_x;  // data.gmvInfo.GMV_Conf_X;
  m_sAFInput->gmv_conf_y = p_calc_info.gmv_conf_y;  // data.gmvInfo.GMV_Conf_Y;
  m_sAFInput->gmv_max = p_calc_info.gmv_max;        // data.gmvInfo.GMV_Max;
  // 7. update SDAF/LDAF/PDAF data
  if (m_bFlowSkipAlgo == 0) {
    prepareLDData(p_calc_info.afassist_out_vec);
    preparePDData(p_calc_info.afassist_out_vec);
  }
  // 8. update hybrid AF mode
  m_sAFInput->hybrid_af_mode = GetHybridAFMode();
  m_sAFSetupAfoInput->hybrid_af_mode = GetHybridAFMode();
  // 9. Pre-processing input data for hybrid AF.
  HybridAFPreprocessing();

  // 10. awbinfo to af
  m_sAFInput->awb_sensor_dev =
      p_calc_info.awb_sensor_dev;  // data.awbInfo.i4SensorDev;
  m_sAFInput->awb_magic_num_sa =
      p_calc_info.awb_magicnum_sa;  // data.awbInfo.u4MagicNum_SA;
  m_sAFInput->awb_orientation =
      p_calc_info.awb_orientation;  // data.awbInfo.i4orientation;
  m_sAFInput->awb_buf_size =
      p_calc_info.awb_buf_size;  // data.awbInfo.i4BufSize;
  m_sDoAFInput.awb_buf_addr =
      reinterpret_cast<uint8_t*>(p_calc_info.awb_buf_addr);

  // 11. aiseg
  m_sDoAFInput.aiSeg.enable_status = p_calc_info.aiseg_enable_status;
  m_sDoAFInput.aiSeg.request_id = p_calc_info.aiseg_request_id;
  m_sDoAFInput.aiSeg.buffer_width = p_calc_info.aiseg_buffer_width;
  m_sDoAFInput.aiSeg.buffer_height = p_calc_info.aiseg_buffer_height;
  m_sDoAFInput.aiSeg.buffer_size = p_calc_info.aiseg_buffer_size;
  m_sDoAFInput.aiSeg.semantic_class = p_calc_info.aiseg_semantic_class;
  m_sDoAFInput.aiSeg.person_class = p_calc_info.aiseg_person_class;

  m_sDoAFInput.aiSeg.coordinate.x = p_calc_info.aiseg_coordinate_x;
  m_sDoAFInput.aiSeg.coordinate.y = p_calc_info.aiseg_coordinate_y;
  m_sDoAFInput.aiSeg.coordinate.width = p_calc_info.aiseg_coordinate_width;
  m_sDoAFInput.aiSeg.coordinate.height = p_calc_info.aiseg_coordinate_height;

  m_sDoAFInput.aiSeg.semantic_addr =
    reinterpret_cast<const uint8_t*>(p_calc_info.aiseg_semantic_addr);
  m_sDoAFInput.aiSeg.person_addr =
    reinterpret_cast<const uint8_t*>(p_calc_info.aiseg_person_addr);

  // AFMGR_LOGD_IF(LEVEL_FLOW, "%s Frame num %d Ori %d Buffer %d\n",
  // __FUNCTION__,m_sAFInput->awb_magic_num_sa,m_sAFInput->awb_orientation,m_sAFInput->awb_buf_size);

  // 11. handle Subject info
  setSubjectInfo(p_calc_info);
  // 11.1 decide ot_valid
  m_sAFInput->ot_valid = m_sAFIrgCommand.sbjInfo.is_sbj_valid;
  // 11.2 decide ot_exist and ot_type
  if (m_sAFIrgCommand.sbjInfo.is_sbj_valid &&
      m_sAFIrgCommand.sbjInfo.sbj_exist) {
    m_sAFInput->ot_detect = 1;
    switch (m_sAFIrgCommand.sbjInfo.sbj_srctype) {
      case AF_SUBJECT_SRC_FG_MDPD:
        m_sAFInput->ot_type = AF_MDPD_OT;

        // MDOT_CHECK_TODO_TMP
        // if not video mode, or video mode easytuning[44] not default
        if ((2 != m_sTuneMappingInfo.sensorMode) ||
            (0 != m_sAFTuningSet.easytuning.data[44])) {
          m_sAFInput->ot_detect = 0;
        }

        break;
      case AF_SUBJECT_SRC_OT_MTK:
      case AF_SUBJECT_SRC_OT_3RD:
      default:
        m_sAFInput->ot_type = AF_CUSTOM_OT;
        break;
    }
  } else {
    m_sAFInput->ot_detect = 0;
    // remain ot_type
  }
  // 11.3 update OT info when ot_valid
  if (m_sAFInput->ot_valid) {
    // set md subject roi when valid
    memcpy(&m_sAFSetupAfoInput->ot_rect, &m_sAFIrgCommand.sbjInfo.rect,
           sizeof(af_Area));
    AFMGR_LOGD_IF(LEVEL_FLOW, "#(%5d,%5d) %s: md subject rect (%d %d %d %d), ",
                  m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__,
                  m_sAFSetupAfoInput->ot_rect.x, m_sAFSetupAfoInput->ot_rect.y,
                  m_sAFSetupAfoInput->ot_rect.width,
                  m_sAFSetupAfoInput->ot_rect.height);

    if (AF_CUSTOM_OT == m_sAFInput->ot_type) {
      memcpy(&m_sAFInput->ot_rect, &m_sAFIrgCommand.sbjInfo.rect,
             sizeof(af_Area));
      // m_sAFInput->ot_distance     = m_sAFIrgCommand.sbjInfo.ot_distance;
      // m_sAFInput->ot_speed        = m_sAFIrgCommand.sbjInfo.ot_speed;
      m_sAFInput->ot_extend_dir = m_sAFIrgCommand.sbjInfo.ot_extend_dir;

      // use SBJ roi to query PD result
      if (m_sAFIrgCommand.sbjInfo.sbj_exist) {
        // This would be reset while no fdinfo for a while (100ms)
        m_sPDRois[eIDX_ROI_ARRAY_SBJ].valid = MTRUE;
        m_sPDRois[eIDX_ROI_ARRAY_SBJ].info.type =
            ROI_TYPE_AF_to_PD(eAF_ROI_TYPE_OT);
        memcpy(&m_sPDRois[eIDX_ROI_ARRAY_SBJ].info.pd_roi, &m_sAFInput->ot_rect,
               sizeof(af_Area));
      }
    } else if (AF_MDPD_OT == m_sAFInput->ot_type) {  // MDOT_CHECK
      // af_Area md_area;
      // md_area.x       = m_sAfAsstMdResult.sSubject.i4X0;
      // md_area.y       = m_sAfAsstMdResult.sSubject.i4Y0;
      // md_area.width   = m_sAfAsstMdResult.sSubject.i4X1
      //                  - m_sAfAsstMdResult.sSubject.i4X0 + 1;
      // md_area.height  = m_sAfAsstMdResult.sSubject.i4Y1
      //                  - m_sAfAsstMdResult.sSubject.i4Y0 + 1;
      // memcpy(&m_sArea_SBJ, &md_area, sizeof(af_Area));
      // memcpy(&m_sAFInput->ot_rect, &m_sArea_SBJ, sizeof(af_Area));

      memcpy(&m_sAFInput->ot_rect, &m_sAFIrgCommand.sbjInfo.rect,
             sizeof(af_Area));
      // m_sAFInput->ot_distance     = OB_DIST_DEFAULT;
      // m_sAFInput->ot_speed        = OB_SPEED_DEFAULT;
      m_sAFInput->ot_extend_dir = AF_OB_EXT_DEFAULT;

      // use SBJ info with target / map
      const AF_SubJectInfo_T& sbjRef = p_calc_info.sbj_info;
      // md dac / conf
      m_sAFInput->ot_target_dac = sbjRef.dp_position;
      m_sAFInput->ot_target_confidence = sbjRef.dp_confidence;
      m_sAFInput->ot_map_stable = 1000 * sbjRef.confidence;

      // md map detail
      memcpy(&m_sAFSetupAfoInput->ot_rect, &m_sAFIrgCommand.sbjInfo.rect,
             sizeof(af_Area));
      m_sAFSetupAfoInput->ot_map_active_rect.x = sbjRef.dp_map_left;
      m_sAFSetupAfoInput->ot_map_active_rect.y = sbjRef.dp_map_top;
      m_sAFSetupAfoInput->ot_map_active_rect.width =
          sbjRef.dp_map_right - sbjRef.dp_map_left + 1;
      m_sAFSetupAfoInput->ot_map_active_rect.height =
          sbjRef.dp_map_bottom - sbjRef.dp_map_top + 1;
      m_sAFSetupAfoInput->ot_map_width = sbjRef.dp_map_w;
      m_sAFSetupAfoInput->ot_map_height = sbjRef.dp_map_h;

      if (sbjRef.dp_mapsize != sizeof(m_mdot_map)) {
        AFMGR_LOGI("#(%5d,%5d) %s: SBJ map size dst(%d) src(%d)",
                   m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__,
                   sizeof(m_mdot_map), sbjRef.dp_mapsize);
      } else {
        memcpy(m_mdot_map, sbjRef.dp_mapinfo, sizeof(m_mdot_map));
      }
      m_sDoAFInput.ot_map_addr = m_mdot_map;

    } else {
      AFMGR_LOGD_IF(LEVEL_FLOW, "#(%5d,%5d) %s: SBJ type %d not support!",
                    m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__,
                    m_sAFInput->ot_type);
    }
  }
  // 11.4 reset SBJ valid flag, after assigned SBJ info to algo
  m_sAFIrgCommand.sbjInfo.is_sbj_valid = 0;

  AFMGR_LOGD_IF(
      LEVEL_FLOW,
      "[%s] SBJAF type(%d) valid(%d) detect(%d), X(%d) Y(%d) W(%d) H(%d)",
      __FUNCTION__, m_sAFInput->ot_type, m_sAFInput->ot_valid,
      m_sAFInput->ot_detect, m_sAFInput->ot_rect.x, m_sAFInput->ot_rect.y,
      m_sAFInput->ot_rect.width, m_sAFInput->ot_rect.height);

  if (LEVEL_FLOW) {
    // 1. Flow information
    if (snprintf(dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
             "OUT: hybrid mode(0x%x), temp(%d), ",
             m_sAFSetupAfoInput->hybrid_af_mode,
             m_sAFInput->cur_temperature) < 0)
         AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
          __FUNCTION__);
    // 2. Adaptive Compensation
    if (snprintf(dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
             "tsSOF = %" PRId64 ", tsMLStart = %" PRId64 ", ",
             m_sAFInput->ts_sof, m_sAFInput->ts_ml_start) < 0)
         AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
          __FUNCTION__);
    // 4. AE information
    if (snprintf(dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
             "ispAeInfo : ISO = %d, SceneLV = %d, Shutter = %d, "
             "IsAEStable = %d, IsAENeedConv = %d, "
             "AEEvTarDiff = %d, AEEvCurrVlu = %d, "
             "IsAEidxReset = %d, i4IsLVDiffLarge = %d, ",
             m_sAFInput->ae_iso, m_sAFInput->ae_scene_lv,
             m_sAFInput->ae_shutter_value, m_sAFInput->ae_is_stable,
             m_sAFInput->ae_is_need_converge, m_sAFInput->ae_tar_ev_diff_x1000,
             m_sAFInput->ae_cur_ev_x1000, m_sAFInput->ae_is_idx_reset,
             m_sAFInput->ae_is_lv_diff_large) < 0)
         AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
          __FUNCTION__);
    // 5. update g/gyro sensor data
    if (snprintf(dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
             "Acce preTS(%10llu) TS(%10llu) Info(%4d %4d %4d)/"
             "Gyro preTS(%10llu) TS(%10llu) Info(%4d %4d %4d)/"
             "Gyro VectorValue(%4d), ",
             m_u8PreAcceTS, m_u8AcceTS, m_i4AcceInfo[0], m_i4AcceInfo[1],
             m_i4AcceInfo[2], m_u8PreGyroTS, m_u8GyroTS, m_i4GyroInfo[0],
             m_i4GyroInfo[1], m_i4GyroInfo[2], m_i4GyroValue) < 0)
         AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
          __FUNCTION__);
    // 7. update PD data
    if (snprintf(dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
             "PDExpt(%d), PDVd(%d), LaunchCam(%d), FirsetCalPDFrameCount(%d)",
             m_sAFTuningSet.easytuning.data[2], m_sDoAFInput.afPdInfo.valid,
             m_i4LaunchCamTriggered, m_i4FirsetCalPDFrameCount) < 0)
         AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
          __FUNCTION__);
  }

  AFMGR_LOGD_IF(LEVEL_FLOW, "%s", dbgBuf);

  return err;
}
MINT32 AfMgr::process_doAF(const af_calc_info_t& p_calc_info) {
  MINT32 err = 0;

  MINT32 retry_pos = -1;
  if ((m_sDoAFInput.afInput.current_pos != m_sDoAFOutput.afOutput.af_pos) &&
      (m_u4ReqMagicNum < 10)) {  // retry for 10 frames
    retry_pos = m_sDoAFOutput.afOutput.af_pos;
  }

  if (s_pIAfCxU) {
    s_pIAfCxU->doAF(m_sDoAFInput, m_sDoAFOutput, m_pAfoBuf);
  }

  if (-1 != retry_pos) {
    m_sDoAFOutput.afOutput.af_pos = retry_pos;
    AFMGR_LOGD("#(%5d,%5d) %s Dev(%d) Retry init pos(%d)", m_u4ReqMagicNum,
               m_u4StaMagicNum, __FUNCTION__, m_i4CurrSensorDev, retry_pos);
  }

  // clear algoCommand after doAF
  COMMAND_CLEAR(m_sDoAFInput.algoCommand);

  return err;
}

MINT32 AfMgr::process_doOutput() {
  MINT32 err = 0;
  MINT32 AfSearchChange = 0;

  // 0. To get algo output
  if (!err) {
    if (s_pIAfCxU) {
      // no-use for cpuaf
      // s_pIAfCxU->updateOutput(m_sDoAFOutput);
    }
    // Keep skipping algo if HwConstraint ever happened
    // if (m_i4SkipAlgoDueToHwConstaint == 0)
    //{
    //    m_i4SkipAlgoDueToHwConstaint =
    //    (m_sDoAFOutput.hwConfigInfo.hwConstrainErr > 0);
    //}
  }

  // 1. To update flow control parameters according to algo output
  if (!err && s_pIAfCxU) {
    m_lensState = getLensState();
    m_i4LensPosExit = m_sAFOutput->af_pos;
    // Update parameter for flow controlling
    m_i4IsSelHWROI_PreState = m_i4IsSelHWROI_CurState;
    m_i4IsSelHWROI_CurState = m_sAFOutput->is_sel_hw_roi;
    m_i4IsAFSearch_PreState = m_i4IsAFSearch_CurState;
    m_i4IsAFSearch_CurState = m_sAFOutput->is_af_search;

    // update HwconfigOutput from algo
    updateHwCfgData(m_sDoAFOutput.afHandleCfg, m_sAFHwConfigOutput);
    m_sArea_HW.x = m_sAFHwConfigOutput.roi_x;
    m_sArea_HW.y = m_sAFHwConfigOutput.roi_y;
    m_sArea_HW.width = m_sAFHwConfigOutput.roi_w;
    m_sArea_HW.height = m_sAFHwConfigOutput.roi_h;
    m_i4HWBlkSizeX = m_sAFHwConfigOutput.blk_pixel_x;
    m_i4HWBlkSizeY = m_sAFHwConfigOutput.blk_pixel_y;

    // To update the extended FDArea to Area_OTFD
    memcpy(&m_sArea_FD, &m_sAFOutput->ext_fd_area.rect[0], sizeof(af_Area));

    // reset the isFdValid only when FD checked by algo
    if (m_bFlowSkipAlgo == 0) {
      m_sAFSetupAfoInput->fd_info.is_fd_valid = 0;
    }

    // To update LockAERequest
    if (!m_i4DbgPDVerifyEn) {
      // i4IsLockAERequest = (m_sAFOutput->is_lock_ae_req== 1) ?
      // E_AF_LOCK_AE_REQ_LOCK : E_AF_LOCK_AE_REQ_NO_LOCK;
      i4IsLockAERequest = E_AF_LOCK_AE_REQ_NO_LOCK;
    }

    // To update timestamp of moveLens
    m_u8MvLensTS = m_sDoAFOutput.mvLensTS;

    // Warning for AdpAlarm
    if (m_sAFOutput->adp_alarm) {
      // error log
      AFMGR_LOGE("#(%5d,%5d) %s Dev(%d) i4AdpAlarm(%d)", m_u4ReqMagicNum,
                 m_u4StaMagicNum, __FUNCTION__, m_i4CurrSensorDev,
                 m_sAFOutput->adp_alarm);
      // if
      // (NSCam::Utils::Properties::property_get_int32("vendor.debug.af_mgr.adpalarm",
      // 0) > 0) {
      // yellow screen (only enable after SQC1)
      // AEE_ASSERT_AF("AF AdptAlarm \nCRDISPATCH_KEY: AF_MGR_ASSERT");
      //}
    }

    // ------------------------------------Update parameter for flow
    // controlling----------------------------------
    m_i4IsFocused = m_sAFOutput->is_focused;
    UpdatePDParam(m_sAFOutput->roi_sel);

    // Event
    if (m_i4IsAFSearch_PreState != m_i4IsAFSearch_CurState) {
      AfSearchChange = 1;
      if (m_i4IsAFSearch_CurState == AF_SEARCH_DONE) {
        // Negative Edge: Searching End
        // if (m_pMcuDrv)
        {
          // m_pMcuDrv->setMCUParam(MCU_CMD_OIS_DISABLE, m_i4OISDisable);
        }
        SetMgrDbgInfo();

        // It have to send callback once got autofocus command from host
        m_bNeedSendCallback |= m_bNeedLock;

        if (m_bNeedSendCallback) {
          UpdateState(EVENT_SEARCHING_END);
          m_bNeedSendCallback = 0;
          m_i4IsCAFWithoutFace = 0;
          m_bForceDoAlgo = MFALSE;
        } else {
          UpdateState(EVENT_SEARCHING_DONE_RESET_PARA);
        }

        // The af search for LaunchCamTrigger is done
        if (m_i4LaunchCamTriggered == E_LAUNCH_AF_TRIGGERED) {
          m_i4LaunchCamTriggered = E_LAUNCH_AF_DONE;
        }
      } else if (m_i4IsAFSearch_PreState == AF_SEARCH_CONTRAST &&
                 (m_bNeedSendCallback & 2) &&
                 m_i4IsAFSearch_CurState == AF_SEARCH_READY) {
        // Modified for search method switch from contrast to hybrid
        // get out of AF_SEARCH_CONTRAST
        AFMGR_LOGD_IF(
            LEVEL_FLOW,
            "#(%5d,%5d) %s Dev(%d) SEARCHING_END because of getting out of "
            "AF_SEARCH_CONTRAST",
            m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__, m_i4CurrSensorDev);
        UpdateState(EVENT_SEARCHING_END);
        m_bNeedSendCallback = 0;
        m_i4IsCAFWithoutFace = 0;
        m_bForceDoAlgo = MFALSE;
      } else if (m_i4IsAFSearch_CurState != AF_SEARCH_DONE) {
        // Positive Edge: Searching Start
        // if (m_pMcuDrv) {
        // m_pMcuDrv->setMCUParam(MCU_CMD_OIS_DISABLE, MTRUE);
        //}
        CleanMgrDbgInfo();

        // CONTINUOUS_VIDEO or CONTINUOUS_PICTURE ==> need to check if send
        // callback
        if (m_bNeedCheckSendCallback) {
          if (m_bNeedLock) {
            /* It have to send callback once got autofocus command from host */
            m_bNeedSendCallback = 1;
          } else {
            m_sCallbackInfo.isSearching = m_i4IsAFSearch_CurState;
            m_sCallbackInfo.CompSet_PDCL.Value = m_sAFOutput->pd_trig_ui_conf;
            m_sCallbackInfo.CompSet_ISO.Value = m_sAFInput->ae_iso;
            m_sCallbackInfo.CompSet_FPS.Value =
                (m_sAFInput->ts_sof - TS_SOF_Pre > 0)
                    ? 1000000 / (m_sAFInput->ts_sof - TS_SOF_Pre)
                    : 0;
            m_bNeedSendCallback |= checkSendCallback(
                m_sCallbackInfo);  // isSearch switch between 1~3 still need
                                   // SendCallback
            AFMGR_LOGD_IF(
                LEVEL_FLOW,
                "#(%5d,%5d) %s Dev(%d) checkSendCallback: "
                "m_bNeedSendCallback(%d), AfterAutoMode(%d), Searching(%d), "
                "PDCL(%d, %d), ISO(%d, %d), FPS(%d, %d)",
                m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__,
                m_i4CurrSensorDev, m_bNeedSendCallback,
                m_sCallbackInfo.isAfterAutoMode, m_sCallbackInfo.isSearching,
                m_sCallbackInfo.CompSet_PDCL.Value,
                m_sCallbackInfo.CompSet_PDCL.Target,
                m_sCallbackInfo.CompSet_ISO.Value,
                m_sCallbackInfo.CompSet_ISO.Target,
                m_sCallbackInfo.CompSet_FPS.Value,
                m_sCallbackInfo.CompSet_FPS.Target);
          }
          if (m_bNeedSendCallback == 1 &&
              m_sAFOutput->roi_sel != AF_ROI_SEL_FD) {
            m_i4IsCAFWithoutFace = 1;  // CAFWithoutFace && NeedSendCallback
          }
        } else {
          // else ==> always send callback
          m_bNeedSendCallback = 1;
        }

        if (m_bNeedSendCallback == 1) {
          UpdateState(EVENT_SEARCHING_START);
          m_bNeedSendCallback |= 2;
        }

        // Use the current face roi to represent AF target ROI
        // instead of extended face roi
        if (m_sArea_TypeSel == AF_ROI_SEL_FD) {
          m_sArea_LastFocusing = m_sAFIrgCommand.FDROI.rect[0];
        } else {
          m_sArea_LastFocusing = m_sArea_Focusing;
        }
      }
    }

    // update AF OTP checked by algo, for setFocusDistance
    m_i4InfPos = m_sAFOutput->af_infinite_pos;
    m_i4MacroPos = m_sAFOutput->af_macro_pos;

    // update ref data for vsdof
    if (!err) {
      if (m_i4IsAFSearch_CurState != AF_SEARCH_DONE) {
        if (m_sArea_TypeSel == AF_ROI_SEL_AP) {
          m_sArea_Bokeh = m_sArea_Focusing;
        } else if (m_sArea_TypeSel == AF_ROI_SEL_FD) {
          // use the current face roi to avoid the finally inconsistency between
          // depth point and focusing roi
          m_sArea_Bokeh = m_sArea_FD;
        } else {
          if (m_i4IsAFSearch_CurState == AF_SEARCH_CONTRAST) {
            m_sArea_Bokeh = m_sArea_Focusing;
          } else {
            m_sArea_Bokeh = m_sAFOutput->pd_win;
          }
        }
      }
      if ((m_sArea_Bokeh.width == 0) || (m_sArea_Bokeh.height == 0)) {
        m_sArea_Bokeh = m_sArea_Center;
      }
      m_mgrAFOutputInfo.ref_roi_left = m_sArea_Bokeh.x;
      m_mgrAFOutputInfo.ref_roi_top = m_sArea_Bokeh.y;
      m_mgrAFOutputInfo.ref_roi_right =
          m_sArea_Bokeh.x + m_sArea_Bokeh.width - 1;
      m_mgrAFOutputInfo.ref_roi_bottom =
          m_sArea_Bokeh.y + m_sArea_Bokeh.height - 1;

      m_mgrAFOutputInfo.ref_roi_type = m_sAFOutput->roi_sel;
      m_mgrAFOutputInfo.ref_cur_dac = m_sAFOutput->af_pos;
      m_mgrAFOutputInfo.ref_posture_dac = m_sAFOutput->posture_dac;
      m_mgrAFOutputInfo.ref_is_af_stable =
          (m_i4IsAFSearch_CurState == AF_SEARCH_DONE);
    }

    // prepare FSC data
    if (!err) {
      // DACList.push_front(m_sAFOutput->posture_dac);
      // if (DACList.size() > 3) {
      //  DACList.pop();
      //}
      int32_t cur_size = DACList.size();
      if (0 == cur_size) {
        DACList.push_back(m_sAFOutput->posture_dac);
      } else if (1 == cur_size) {
        DACList.push_back(m_sAFOutput->posture_dac);
        int32_t tmp = DACList[0];
        DACList[0] = DACList[1];
        DACList[1] = tmp;
      } else if (2 == cur_size) {
        DACList[1] = DACList[0];
        DACList[0] = m_sAFOutput->posture_dac;
      }

      // To update fsc info
      updateFscFrmInfo();
    }
    //---------------------------------------------------------------------------------------------------
    // get current sensor's temperature
    // m_sAFInput->cur_temperature = getSensorTemperature();
  }

  if (!err) {
    // log
    char dbgBuf[DBG_MSG_BUF_SZ];
    if (LEVEL_FLOW || AfSearchChange) {
        if (snprintf(dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
               "#(%5d,%5d) %s Dev(%d) w_cfgNum(%d), "
               "DAC(%d) FV(%" PRId64 "), nextDAC(%d)",
               m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__,
               m_i4CurrSensorDev, m_sDoAFOutput.afHandleCfg.config_num,
               m_sAFInput->stat_profile.af_pos, m_sAFOutput->af_value,
               m_sAFOutput->af_pos) < 0)
            AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
            __FUNCTION__);

      if (AfSearchChange) {
        if (0 == m_i4IsAFSearch_PreState) {
          if (snprintf(dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
                   ", Start_AF_Search:") < 0)
              AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
              __FUNCTION__);
        } else if (0 == m_i4IsAFSearch_CurState) {
          if (snprintf(dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
                   ", End___AF_Search:") < 0)
              AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
              __FUNCTION__);
        } else {
          if (snprintf(dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
                   ", Ing___AF_Search:") < 0)
              AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
              __FUNCTION__);
        }
        if (snprintf(dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
                 "isafsearch changed ") < 0)
            AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
            __FUNCTION__);
      }
      if (snprintf(dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
               "IsAFSearch(%d->%d), IsSelHWROI(%d->%d), ROISel(%d)",
               m_i4IsAFSearch_PreState, m_i4IsAFSearch_CurState,
               m_i4IsSelHWROI_PreState, m_i4IsSelHWROI_CurState,
               m_sAFOutput->roi_sel) < 0)
          AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
          __FUNCTION__);
    }

    if ((1 == m_i4DbgOneShotLog) && AfSearchChange) {
      // for OneShot limited log (with level I)
      AFMGR_LOGI("%s", dbgBuf);
    } else {
      AFMGR_LOGD_IF((LEVEL_FLOW || AfSearchChange), "%s", dbgBuf);
    }

    // real time viewer
    if (m_i4DgbRtvEnable) {
      // prepare the af_rtv property
      char value[500] = {'\0'};
      MINT32 count = updateRTVString(value);
      if (count > 0) {
        AFMGR_LOGD("AFRTV : %s", value);
        PROPERTY_SET("vendor.debug.af_rtv.data", value);
      }
    }
  }

  return err;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// DB-flow
int32_t AfMgr::updateTuningData() {
  int32_t err = 0;

  // a) update tuning info (db key && nvram id)
  AFTuningInfo_T lastTuninInfo;
  lastTuninInfo.sensorDrvId = m_sTuneMappingInfo.sensorDrvId;
  lastTuninInfo.action = m_sTuneMappingInfo.action;
  lastTuninInfo.project = m_sTuneMappingInfo.project;
  lastTuninInfo.sensorMode = m_sTuneMappingInfo.sensorMode;
  lastTuninInfo.custom_00 = m_sTuneMappingInfo.custom_00;
  lastTuninInfo.app = m_sTuneMappingInfo.app;
  lastTuninInfo.cam_module = m_sTuneMappingInfo.cam_module;

  // b) use tuningInfo to query algo tuningSet
  if (memcmp(&m_sAFTuningInfo, &lastTuninInfo, sizeof(AFTuningInfo_T)) != 0) {
    AFMGR_LOGD_IF(LEVEL_CAT || (1),
                  "[CAT][AF]dbk_sensor_id:%d dbk_sensor_mode:%d dbk_action:%d "
                  "dbk_project:%d dbk_custom_00:%d dbk_app:%d",
                  lastTuninInfo.sensorDrvId, lastTuninInfo.sensorMode,
                  lastTuninInfo.action, lastTuninInfo.project,
                  lastTuninInfo.custom_00, lastTuninInfo.app);

    memcpy(&m_sAFTuningInfo, &lastTuninInfo, sizeof(AFTuningInfo_T));
    s_pIAfCxU->updateTuningInfo(m_sAFTuningInfo, &m_sAFTuningSet);

    // Assign tuning data to member
    // launchCamTrigger
    if (NULL != m_sAFTuningSet.easytuning.data) {
      m_i4AEStableTriggerTimeout = (m_sAFTuningSet.easytuning.data[10] > 0)
                                       ? m_sAFTuningSet.easytuning.data[10]
                                       : m_i4AEStableTriggerTimeout;
      m_i4ValidPDTriggerTimeout = (m_sAFTuningSet.easytuning.data[11] > 0)
                                      ? m_sAFTuningSet.easytuning.data[11]
                                      : m_i4ValidPDTriggerTimeout;
      // checkSendCallback info
      m_sCallbackInfo.CompSet_PDCL.Target = m_sAFTuningSet.easytuning.data[20];
      m_sCallbackInfo.CompSet_ISO.Target = m_sAFTuningSet.easytuning.data[22];
      m_sCallbackInfo.CompSet_FPS.Target = m_sAFTuningSet.easytuning.data[21];
    }
    // GetResult
    if (NULL != m_sAFTuningSet.calitable.data) {
      m_tuningset_calitable_0 = m_sAFTuningSet.calitable.data[0];
      m_tuningset_calitable_1 = m_sAFTuningSet.calitable.data[1];
      m_tuningset_calitable_2 = m_sAFTuningSet.calitable.data[2];
      for (int i = 0; i < AF_TABLE_NUM; i++) {
        m_tuningset_calitable_5[i] = m_sAFTuningSet.calitable.data[5 + i];
      }
      m_tuningset_calitable_26 = m_sAFTuningSet.calitable.data[26];
    }
    if (NULL != m_sAFTuningSet.zo_effect.data) {
      m_tuningset_zo_effect_5 = m_sAFTuningSet.zo_effect.data[5];
    }
  }

  if (m_sAFTuningSet.isValid) {
    AFMGR_LOGD_IF(LEVEL_VERBOSE,
                  "AF-%-15s: load TuningSet success ; Use Algo data\n",
                  __FUNCTION__);
  } else {
    AFMGR_LOGD("AF-%-15s: AF tuningSet NOT exist ; No DB and No Nvram.",
               __FUNCTION__);

    err = 1;
  }

  // debug only
  for (int t = 0; t < AF_TUNING_PARAM_NUM; t++) {
    af_TuningParam* tmp;
    if (t == AF_TUNING_PARAM_EASYTUNING) {
      tmp = &(m_sAFTuningSet.easytuning);
    } else if (t == AF_TUNING_PARAM_COMMON) {
      tmp = &(m_sAFTuningSet.common);
    } else if (t == AF_TUNING_PARAM_CALITABLE) {
      tmp = &(m_sAFTuningSet.calitable);
    } else if (t == AF_TUNING_PARAM_HB) {
      tmp = &(m_sAFTuningSet.hybrid_coefs1);
    } else if (t == AF_TUNING_PARAM_TEMPERR) {
      tmp = &(m_sAFTuningSet.temp_err);
    } else if (t == AF_TUNING_PARAM_ZE) {
      tmp = &(m_sAFTuningSet.zo_effect);
    } else if (t == AF_TUNING_PARAM_DUAL) {
      tmp = &(m_sAFTuningSet.dual_af_coefs1);
    } else if (t == AF_TUNING_PARAM_PD) {
      tmp = &(m_sAFTuningSet.pdaf_coefs);
    } else {
      continue;
    }

    AFMGR_LOGD_IF(LEVEL_VERBOSE, "DbTuningSet: Type-%d size %d: ", tmp->type,
                  tmp->size);
    for (int i = 0; i + 4 < tmp->size; i += 5) {
      AFMGR_LOGD_IF(LEVEL_VERBOSE, "DbTuningSet: %d]%d %d]%d %d]%d %d]%d %d]%d",
                    i, tmp->data[i], i + 1, tmp->data[i + 1], i + 2,
                    tmp->data[i + 2], i + 3, tmp->data[i + 3], i + 4,
                    tmp->data[i + 4]);
    }
  }
  // debug only

  return err;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t AfMgr::updateHwCfgData(af_ConfigV2& algo_hw_config,
                               AFHwCfgOutput_T& mgr_hw_config_out) {
  MINT32 err = 0;

  // algo_hw_config       : from AfAlgo output
  // mgr_hw_config_out    : mgr prepare for mtk_af_stat_config
  AFMGR_LOGD_IF(
      LEVEL_FLOW, "[%s] algo_hw_config: %d %d, %d %d %d %d, %d %d %d %d, %d\n",
      __FUNCTION__, algo_hw_config.is_config_changed, algo_hw_config.config_num,
      algo_hw_config.roi_x, algo_hw_config.roi_y, algo_hw_config.roi_w,
      algo_hw_config.roi_h, algo_hw_config.blk_pixel_x,
      algo_hw_config.blk_pixel_y, algo_hw_config.blk_num_x,
      algo_hw_config.blk_num_y, algo_hw_config.filter_type);

  mgr_hw_config_out.isChanged = algo_hw_config.is_config_changed;
  if (mgr_hw_config_out.isChanged) {  // keep newConfigNum when isChanged(0)
    mgr_hw_config_out.newConfigNum = algo_hw_config.config_num;
  }

  // protect abnormal case: roi
  if (algo_hw_config.roi_w > 0 && algo_hw_config.roi_h > 0) {
    mgr_hw_config_out.roi_x = algo_hw_config.roi_x;
    mgr_hw_config_out.roi_y = algo_hw_config.roi_y;
    mgr_hw_config_out.roi_w = algo_hw_config.roi_w;
    mgr_hw_config_out.roi_h = algo_hw_config.roi_h;
  } else {
    AFMGR_LOGW(
        "[%s] Invalid algo_config roi_w(%d) roi_h(%d); "
        "Keep roi(%d,%d,%d,%d)\n",
        __FUNCTION__, algo_hw_config.roi_w, algo_hw_config.roi_h,
        mgr_hw_config_out.roi_x, mgr_hw_config_out.roi_y,
        mgr_hw_config_out.roi_w, mgr_hw_config_out.roi_h);
  }
  mgr_hw_config_out.blk_num_x = algo_hw_config.blk_num_x;
  mgr_hw_config_out.blk_num_y = algo_hw_config.blk_num_y;
  mgr_hw_config_out.th_r_sat = 240;
  mgr_hw_config_out.th_g_sat = 240;
  mgr_hw_config_out.th_b_sat = 240;
  mgr_hw_config_out.th_h0_filter = algo_hw_config.th_h0_filter;
  mgr_hw_config_out.th_h1_filter = algo_hw_config.th_h1_filter;
  mgr_hw_config_out.th_h2_filter = algo_hw_config.th_h2_filter;
  mgr_hw_config_out.th_v_filter = algo_hw_config.th_v_filter;
  // ISP7 new
  // protect abnormal case: filter_type
  if (0 <= algo_hw_config.filter_type && algo_hw_config.filter_type <= 4) {
    mgr_hw_config_out.sel_fir_type = algo_hw_config.filter_type;
    mgr_hw_config_out.sel_iir_type = algo_hw_config.filter_type;
  } else {
    AFMGR_LOGW(
        "[%s] Invalid algo_config filter_type(%d); "
        "Keep filter_type(%d,%d)\n",
        __FUNCTION__, algo_hw_config.filter_type,
        mgr_hw_config_out.sel_fir_type, mgr_hw_config_out.sel_iir_type);
  }
  mgr_hw_config_out.blk_pixel_x = algo_hw_config.blk_pixel_x;
  mgr_hw_config_out.blk_pixel_y = algo_hw_config.blk_pixel_y;
  mgr_hw_config_out.sgg[0] = algo_hw_config.sgg[0];
  mgr_hw_config_out.sgg[1] = algo_hw_config.sgg[1];
  mgr_hw_config_out.sgg[2] = algo_hw_config.sgg[2];
  mgr_hw_config_out.sgg[3] = algo_hw_config.sgg[3];
  mgr_hw_config_out.sgg[4] = algo_hw_config.sgg[4];
  mgr_hw_config_out.sgg[5] = algo_hw_config.sgg[5];
  mgr_hw_config_out.sgg[6] = algo_hw_config.sgg[6];

  return err;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT AfMgr::updateNVRAM(uint32_t a_eNVRAMIndex) {
  return S_AF_OK;
#if 0
  if (m_i4DgbDisableAF || m_bIsSysDisableAF) {
    return S_AF_OK;
  }
  if (m_i4DgbNvramIdx >= 0) {
    a_eNVRAMIndex = m_i4DgbNvramIdx;
    AFMGR_LOGD("#(%5d,%5d) Dev(0x%04x), %s MANUAL set idx %d", m_u4ReqMagicNum,
               m_u4StaMagicNum, m_i4CurrSensorDev, __FUNCTION__,
               m_i4DgbNvramIdx);
  }
  /**********************************************************
   * This function should be called before af mgr is started!!
   **********************************************************/
  // [change mode] or [unvalid mode]
  if ((a_eNVRAMIndex != m_eNVRAMIndex) ||
      (m_eNVRAMIndex >= AF_CAM_SCENARIO_NUM_2)) {
    // if original CamScenarioMode is unvalid, reset it to CAM_SCENARIO_PREVIEW
    if (m_eNVRAMIndex >= AF_CAM_SCENARIO_NUM_2) {
      m_eNVRAMIndex = 0;
    }
    AFMGR_LOGD("#(%5d,%5d) Dev(0x%04x), %s %d -> %d", m_u4ReqMagicNum,
               m_u4StaMagicNum, m_i4CurrSensorDev, __FUNCTION__, m_eNVRAMIndex,
               a_eNVRAMIndex);

    if (a_eNVRAMIndex < AF_CAM_SCENARIO_NUM_2) {
      if (m_ptrLensNVRam != NULL) {
        /*************************************************************************************************
         *
         * m_ptrLensNVRam is initialized in af mgr start function.
         * m_ptrLensNVRam!=NULL means AF NVRAM data is valid, so NVRAM data
         *should be updated in algroithm.
         *
         *************************************************************************************************/
        m_ptrNVRam = &(m_ptrLensNVRam->AF[a_eNVRAMIndex]);
        AFMGR_LOGD_IF(LEVEL_FLOW,
                      "#(%5d,%5d) %s [Path]%s [nvram][Offset]%d [Normal Num]%d",
                      m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__,
                      m_ptrNVRam->rFilePath,
                      m_ptrNVRam->rAFNVRAM.af_coef.table.offset,
                      m_ptrNVRam->rAFNVRAM.af_coef.table.normal_num);

#if 0  // move after updateTuningData()
       // LaunchCamTrigger
       // checkSendCallback info : update the target form NVRAM
#endif

        if (m_i4isAFStarted) {  // start() has been called
          // To get g/gyro data to get the initPos with posture compensation
          m_sStartInput.initAlgoInput.acce_scale = m_u4AcceScale;
          memcpy(&(m_sStartInput.initAlgoInput.acce), &(m_i4AcceInfo),
                 sizeof(MINT32) * 3);
          m_sStartInput.initAlgoInput.is_enter_cam = m_i4IsEnterCam;
          m_sStartInput.initAlgoInput.iso = m_sAFInput->ae_iso;
          m_sStartInput.initAlgoInput.af_mode = m_eLIB3A_AFMode;
          // AFArea
          memcpy(&m_sStartInput.initAlgoInput.af_area,
                 &m_sAFInput->af_area, sizeof(af_Area));
          memcpy(&(m_sStartInput.initAlgoInput.ezoom), &(m_sAFInput->ezoom),
                 sizeof(af_Area));
          // LensInfo
          m_sStartInput.initAlgoInput.lens_current_pos =
            m_sCurLensInfo.current_pos;
          m_sStartInput.initAlgoInput.lens_macro_pos =
            m_sCurLensInfo.macro_pos;
          m_sStartInput.initAlgoInput.lens_inf_pos =
            m_sCurLensInfo.inf_pos;
          // config/nvram
          memcpy(&m_sStartInput.initAlgoNvram, &(m_ptrNVRam->rAFNVRAM),
                 sizeof(af_Nvram));
          // check if cancel algo is required
          if (m_bLock != MTRUE) {
            COMMAND_CLEAR(m_sStartInput.initAlgoCommand);
            m_sStartInput.initAlgoCommand.bCancel = MTRUE;
          }
          if (s_pIAfCxU)
            s_pIAfCxU->updateNVRAM(m_sStartInput, m_sStartOutput);

#if 0  // move after updateTuningData()
       // get AF table start & end from updateAFtableBoundary
#endif
        }
      } else {
        AFMGR_LOGD(
            "#(%5d,%5d) %s NVRAM is not initialized, no need update to algo",
            m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__);
      }

      //
      m_eNVRAMIndex = a_eNVRAMIndex;
    } else {
      AFMGR_LOGD(
          "#(%5d,%5d) %s Camera NVRAM index invalid (%d), no need update to "
          "algo",
          m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__, a_eNVRAMIndex);
    }
  }
  return S_AF_OK;
#endif
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t AfMgr::getAFPos() {
  int32_t MotorDisable = PROPERTY_GET("vendor.debug.af_motor.disable", 0);

  if (MotorDisable) {
    int32_t MotorPos = PROPERTY_GET("vendor.debug.af_motor.position", -1);

    if (m_i4DbgMotorDisable != MotorDisable) {
      m_i4DbgMotorPos = m_sAFOutput->af_pos;
      m_i4DbgMotorDisable = MotorDisable;
    }

    if (0 <= MotorPos && MotorPos < 1024)
      m_i4DbgMotorPos = MotorPos;

    return m_i4DbgMotorPos;
  }

  return m_sAFOutput->af_pos;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MUINT64 AfMgr::MoveLensTo(int32_t& i4TargetPos, uint32_t u4Caller) {
  MUINT64 TS_BeforeMoveMCU = 0;  // timestamp of before moveMCU
  MUINT64 TS_AfterMoveMCU = 0;   // timestamp of after moveMCU

  if (u4Caller != AF_SYNC_CALLER) {
    AFMGR_LOGE("%s SHOULD NOT BE USED besides SYNCAF", __FUNCTION__);
    return m_u8MvLensTS;
  }

  // if ( m_pMcuDrv)
  {
    if (m_i4MvLensTo != i4TargetPos) {
      if (u4Caller == AF_SYNC_CALLER) {
        AFMGR_LOGD("#(%5d,%5d) SYNC-%s Dev(%d) DAC(%d)", m_u4ReqMagicNum,
                   m_u4StaMagicNum, __FUNCTION__, m_i4CurrSensorDev,
                   i4TargetPos);
      }

      AFMGR_LOGD_IF(LEVEL_STT, "%s+", __FUNCTION__);
      TS_BeforeMoveMCU = getTimeStamp_us();
      // if (m_pMcuDrv->moveMCU( i4TargetPos))
      if (1) {
        m_i4MvLensTo = i4TargetPos;
      }
      TS_AfterMoveMCU = getTimeStamp_us();
      AFMGR_LOGD_IF(LEVEL_STT, "%s-", __FUNCTION__);
    }

    if (m_i4DbgOISDisable == 1) {
      uint32_t DbgOISPos = PROPERTY_GET("vendor.debug.af_ois.position", 0);
      // DbgOISPos(XXXXYYYY) = X * 10000 + Y; Ex: 10000200
      if (m_i4DbgOISPos != DbgOISPos) {
        AFMGR_LOGD("Set OIS Position %d", DbgOISPos);
        // m_pMcuDrv->setMCUParam(0x02, DbgOISPos);
        m_i4DbgOISPos = DbgOISPos;
      }
    }
  }
  // else
  //{
  //    AFMGR_LOGD_IF( LEVEL_FLOW, "%s Fail, Dev %d", __FUNCTION__,
  //    m_i4CurrSensorDev);
  //}

  if (TS_BeforeMoveMCU != 0) {
    // update time stamp of moveMCU
    return (MUINT64)((TS_BeforeMoveMCU + TS_AfterMoveMCU) / 2);
  } else {
    // inherit the original one
    return m_u8MvLensTS;
  }
}

MVOID AfMgr::resetAFParams() {
  // reset member.
  memset(&m_sConfigInput, 0, sizeof(ConfigAFInput_T));
  memset(&m_sConfigOutput, 0, sizeof(ConfigAFOutput_T));
  memset(&m_sStartInput, 0, sizeof(StartAFInput_T));
  memset(&m_sStartOutput, 0, sizeof(StartAFOutput_T));
  memset(&m_sDoAFInput, 0, sizeof(DoAFInput_T));
  memset(&m_sDoAFOutput, 0, sizeof(DoAFOutput_T));
  // memset(m_sAFInput, 0, sizeof(af_HandleInputV2));
  // memset(m_sAFOutput, 0, sizeof(af_HandleOutputV2));

  memset(&m_sCropRegionInfo, 0, sizeof(af_Area));
  memset(&m_sArea_Focusing, 0, sizeof(af_Area));
  memset(&m_sArea_Center, 0, sizeof(af_Area));
  memset(&m_sArea_Continue, 0, sizeof(af_Area));
  memset(&m_sArea_APCmd, 0, sizeof(af_Area));
  memset(&m_sArea_APCheck, 0, sizeof(af_Area));
  memset(&m_sArea_FD, 0, sizeof(af_Area));
  memset(&m_sArea_SBJ, 0, sizeof(af_Area));
  memset(&m_sArea_HW, 0, sizeof(af_Area));
  memset(&m_sArea_Bokeh, 0, sizeof(af_Area));

  memset(&m_sPDRois[0], 0, sizeof(PD_CALCULATION_ROI_T) * eIDX_ROI_ARRAY_NUM);
  memset(&m_sPDCalculateWin[0], 0, sizeof(af_PdBlockRoi) * AF_PSUBWIN_NUM);
  memset(&m_aPDCalculateMD[0], 0, sizeof(int32_t) * AF_PSUBWIN_NUM);
  memset(&m_aPDCalculateWinID[0], 0, sizeof(int32_t) * AF_PSUBWIN_NUM);
  memset(&m_sPDExifDebugInfo, 0, sizeof(AF_DEBUG_INFO_T));
  memset(&m_aPDResFrmNum[0], 0xFF, sizeof(uint32_t) * AF_ASSIST_TYPE_NUM);
  memset(&m_aPDDataNum[0], 0xFF, sizeof(uint32_t) * AF_ASSIST_TYPE_NUM);

  memset(&m_sIspAeInfo, 0, sizeof(ISPAEInfo_T));
  memset(&m_sAFHwConfigOutput, 0, sizeof(AFHwCfgOutput_T));
  memset(&m_i4CctAfArea, 0, sizeof(CameraFocusArea_T));

  DACList.clear();
  // m_vFrmInfo.clear();
  m_vISPAEQueue.clear();
  m_i4EnableAF = -1;
  m_i4PDCalculateWinNum = 0;
  m_u8RecvFDTS = 0;
  m_u8RecvSBJTS = 0;
  m_sFocusDis.i4LensPos = 0; /* default value, ref: af_tuning_customer.cpp*/
  m_sFocusDis.fDist = 0.33;  /* default value, ref: af_tuning_customer.cpp*/
  m_i4MvLensTo = -1;
  m_i4MvLensToPre = 0;
  m_i4HWBlkSizeX = 0;
  m_i4HWBlkSizeY = 0;
  m_i4IsFocused = 0;
  m_u4ReqMagicNum = 0;
  m_u4StaMagicNum = 0;
  m_u4ConfigHWNum = 0;
  m_u4AfCalcNum = 0;
  // m_u4ConfigLatency = 3;
  m_sArea_TypeSel = AF_ROI_SEL_NONE;

  m_i4OTFDLogLv = 0;
  m_eEvent = EVENT_CMD_START;
  m_i4IsAFSearch_PreState = AF_SEARCH_DONE;
  m_i4IsAFSearch_CurState = AF_SEARCH_DONE;
  m_bRunPDEn = MFALSE;
  m_bSDAFEn = MFALSE;
  m_i4TAFStatus = TAF_STATUS_RESET;
  m_lensState = 0;
  m_i4DbgOISPos = 0;
  i4IsLockAERequest = E_AF_LOCK_AE_REQ_NO_LOCK;
  m_i4IsCAFWithoutFace = 0;
  m_bForceDoAlgo = MFALSE;
  m_bFlowSkipAlgo = MFALSE;
  AFMGR_LOGD_IF(
      LEVEL_FLOW,
      "AF-%-15s: Dev(0x%04x), set CurAFMode to EDOF to enable LaunchCamTrigger",
      __FUNCTION__, m_i4CurrSensorDev);
  m_eCurAFMode = E_AF_CONTROL_MODE_EDOF;
  // LaunchCamTrigger : disable at the first
  m_i4LaunchCamTriggered = E_LAUNCH_AF_IDLE;
  m_i4AEStableFrameCount = -1;
  m_i4ValidPDFrameCount = -1;
  m_i4AEStableTriggerTimeout = AESTABLE_TIMEOUT;
  m_i4ValidPDTriggerTimeout = VALIDPD_TIMEOUT;
  m_i4PDSubSamplingCal = 1;

  m_i4FirsetCalPDFrameCount = -1;
  m_i4isAEStable = MFALSE;
  m_i4ContinuePDMovingCount = 0;

  m_eAFStatePre = m_eAFState;
  m_i4IsCctOper = 0;
  m_i4CctAfMode = 0;
  m_i4CctTriggerAf = 0;
  m_i4CctMfPos = 1024;
  m_fMfFocusDistance = -1;
  m_i4AfoFps = 30;
  m_i4AfoSkipN = 1;
  m_i4DbgMotorDisable = 0;
  m_i4DbgMotorPos = 0;

  m_i4SyncAFtrig = 0;
  m_i4SyncAFsetFocused = 0;

  fscInfo.SttNum = 0;
  fscInfo.SetCount = 0;
  fscInfo.DACInfo[0].DAC_From = 0;
  fscInfo.DACInfo[0].DAC_To = 0;
  fscInfo.DACInfo[0].Percent = 0;

  m_i4IsDirectTrig = 0;

  memset(&m_sCallbackInfo, 0, sizeof(af_CheckCallBackInfo));
  m_bNeedCheckSendCallback = false;
  m_bNeedSendCallback = 0;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void AfMgr::setSubjectInfo(const af_calc_info_t& p_calc_info) {
  const AF_SubJectInfo_T* ptrOtInfo = &(p_calc_info.sbj_info);

  AFMGR_LOGD_IF(LEVEL_FLOW,
                "#(%5d,%5d) cmd-%s : [valid]%d [detected]%d Input ROI "
                "[L]%d [T]%d [R]%d [B]%d, ",
                m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__,
                p_calc_info.sbj_is_valid, ptrOtInfo->detected, ptrOtInfo->left,
                ptrOtInfo->top, ptrOtInfo->right, ptrOtInfo->bottom);

  af_Area OriOTArea = {};
  memset(&OriOTArea, 0, sizeof(af_Area));
  af_Area extOTArea = {};
  memset(&extOTArea, 0, sizeof(af_Area));

  mgr_subjectInfo sOtInfo = {};
  memset(&sOtInfo, 0, sizeof(mgr_subjectInfo));

  //
  sOtInfo.is_sbj_valid = p_calc_info.sbj_is_valid;
  sOtInfo.sbj_exist = ptrOtInfo->detected;
  sOtInfo.sbj_srctype = ptrOtInfo->src_module;

  if (false == ptrOtInfo->detected) {
    AFMGR_LOGD_IF(LEVEL_FLOW, "[%s] SBJ is not detected", __FUNCTION__);
  } else {
    // update sbj info start
    m_u8RecvSBJTS = getTimeStamp_us();

    // SUBJECT_SRC_OT_3RD == ptrOtInfo->src_module
    sOtInfo.ot_extend_dir = ptrOtInfo->ob_extend;
    sOtInfo.ot_distance = ptrOtInfo->ob_distance;
    sOtInfo.ot_speed = ptrOtInfo->ob_speed;

    // === ROI check === //
    /*
    int32_t extend_shiftratio   = (m_sAFTuningSet.easytuning.data[40])?
                                  (m_sAFTuningSet.easytuning.data[40]):(0);
    int32_t extend_ratioW       = (m_sAFTuningSet.easytuning.data[41])?
                                  (m_sAFTuningSet.easytuning.data[41]):(80);
    int32_t extend_ratioH       = (m_sAFTuningSet.easytuning.data[42])?
                                  (m_sAFTuningSet.easytuning.data[42]):(120);
    int32_t Xstart, Xend, Ystart, Yend, OTdirP = 0;
    */
    int32_t ROI_min_percentage = (m_sAFTuningSet.easytuning.data[43])
                                     ? (m_sAFTuningSet.easytuning.data[43])
                                     : (10);
    int32_t min_ROI_width = ROI_min_percentage * m_i4TGSzW / 100;
    int32_t min_ROI_height = ROI_min_percentage * m_i4TGSzH / 100;

    OriOTArea.x = ptrOtInfo->left;
    OriOTArea.y = ptrOtInfo->top;
    OriOTArea.width = ptrOtInfo->right - ptrOtInfo->left;
    OriOTArea.height = ptrOtInfo->bottom - ptrOtInfo->top;
    if ((OriOTArea.x >= 0) && (OriOTArea.y >= 0) && (OriOTArea.width > 0) &&
        (OriOTArea.height > 0) &&
        (OriOTArea.width + OriOTArea.x <= m_i4TGSzW) &&
        (OriOTArea.height + OriOTArea.y <= m_i4TGSzH)) {
      //
      memcpy(&extOTArea, &OriOTArea, sizeof(af_Area));

      // extend for face (
      if (AF_OB_EXT_DEFAULT != sOtInfo.ot_extend_dir) {
        /*
        if(sOtInfo.ot_extend_dir == OB_EXT_BOTTOM)//(ex: Face @ -45 < rip < 45)
        {
            Ystart = sOtInfo.rect.y - extend_shiftratio *
        sOtInfo.rect.height/100; Yend = Ystart + extend_ratioH
        *sOtInfo.rect.height / 100 - 1; Xstart = sOtInfo.rect.x - (extend_ratioW
        - 100)*sOtInfo.rect.width /(100 * 2); Xend = Xstart +
        extend_ratioW*sOtInfo.rect.width/100 - 1; OTdirP = OT_DIR_0;
        }
        else if(sOtInfo.ot_extend_dir == OB_EXT_RIGHT)//(ex: Face @ -135 < rip <
        -45)
        {
            Xstart = sOtInfo.rect.x - extend_shiftratio*sOtInfo.rect.width/100;
            Xend = Xstart + extend_ratioH * sOtInfo.rect.width / 100 - 1;
            Ystart = sOtInfo.rect.y - (extend_ratioW - 100) *
        sOtInfo.rect.height / (100 * 2); Yend = Ystart + extend_ratioW
        *sOtInfo.rect.height / 100 - 1; OTdirP = OT_DIR_N90;
        }
        else if(sOtInfo.ot_extend_dir == OB_EXT_LEFT) //(ex: Face @ 45 < rip <
        135)
        {
            Xend = sOtInfo.rect.x + sOtInfo.rect.width - 1 + extend_shiftratio *
        sOtInfo.rect.width / 100; Xstart = Xend -
        extend_ratioH*sOtInfo.rect.width/100 + 1; Ystart = sOtInfo.rect.y -
        (extend_ratioW - 100) * sOtInfo.rect.height / (100 * 2); Yend = Ystart +
        extend_ratioW * sOtInfo.rect.height / 100 - 1; OTdirP = OT_DIR_90;
        }
        else                                        //(ex: Face @ 135 < rip ||
        rip < -135)
        {
            Yend = sOtInfo.rect.y + sOtInfo.rect.height - 1+ extend_shiftratio *
        sOtInfo.rect.height / 100; Ystart = Yend - extend_ratioH *
        sOtInfo.rect.height / 100 - 1; Xstart = sOtInfo.rect.x-
        (extend_ratioW-100) * sOtInfo.rect.width / (100 * 2); Xend = Xstart +
        extend_ratioW * sOtInfo.rect.width / 100 - 1; OTdirP = OT_DIR_N180;
        }
        Xstart = clipValue(Xstart,32,m_i4TGSzW - 32);
        Xend = clipValue(Xend,32,m_i4TGSzW - 32);
        Ystart = clipValue(Ystart,32,m_i4TGSzH - 32);
        Yend = clipValue(Yend,32,m_i4TGSzH - 32);
        extOTArea.x =  Xstart;
        extOTArea.y =  Ystart;
        extOTArea.width =  Xend - Xstart + 1;
        extOTArea.height = Yend - Ystart + 1;
        extOTArea.info= 0;
        CAM_LOGD_IF(LEVEL_FLOW, "[%s] extend dir:%d, extend_shiftratio:%d,
        Pextend_ratioW: %d,extend_ratioH: %d, OTdirP:%d,
        Ori(%d,%d,%d,%d)->Extend(%d,%d,%d,%d)",
          __FUNCTION__,
          sOtInfo.ot_extend_dir,
          extend_shiftratio,
          extend_ratioW,
          extend_ratioH,
          OTdirP,
          OriOTArea.x, OriOTArea.y, OriOTArea.width, OriOTArea.height,
          extOTArea.x, extOTArea.y, extOTArea.width, extOTArea.height);
        */
      }

      // when ROI is too small, extend it
      if ((OriOTArea.width < min_ROI_width) ||
          (OriOTArea.height < min_ROI_height)) {
        int32_t center_X = OriOTArea.x + OriOTArea.width / 2;
        int32_t center_Y = OriOTArea.y + OriOTArea.height / 2;
        int32_t TempLeft = OriOTArea.x;
        int32_t TempRight = OriOTArea.x + OriOTArea.width;
        int32_t TempTop = OriOTArea.y;
        int32_t TempBottom = OriOTArea.y + OriOTArea.height;

        if (OriOTArea.width < min_ROI_width) {
          TempLeft = center_X - min_ROI_width / 2;
          TempRight = TempLeft + min_ROI_width;
          AFMGR_LOGD_IF(LEVEL_FLOW, "TempLeft:%d, TempRight:%d\n", TempLeft,
                        TempRight);
        }
        if (OriOTArea.height < min_ROI_height) {
          TempTop = center_Y - min_ROI_height / 2;
          TempBottom = TempTop + min_ROI_height;
          AFMGR_LOGD_IF(LEVEL_FLOW, "TempTop:%d, TempBottom:%d\n", TempTop,
                        TempBottom);
        }
        if (TempLeft < 0) {  // Left Boundary Check
          TempLeft = 0;
          TempRight = min_ROI_width;
        }
        if (TempRight >= m_i4TGSzW) {  // Right Boundary Check
          TempRight = (m_i4TGSzW - 1);
          // TempLeft  = TempRight - min_ROI_width;
        }
        if (TempTop < 0) {  // Top Boundary Check
          TempTop = 0;
          TempBottom = min_ROI_height;
        }
        if (TempBottom >= m_i4TGSzH) {  // Bottom Boundary Check
          TempBottom = (m_i4TGSzH - 1);
          // TempTop    = TempBottom - min_ROI_height;
        }

        extOTArea.x = TempLeft;
        extOTArea.y = TempTop;
        extOTArea.width = TempRight - TempLeft;
        extOTArea.height = TempBottom - TempTop;
        extOTArea.info = 0;
        AFMGR_LOGD_IF(
            LEVEL_FLOW,
            "[%s] OT ROI is too small, "
            "ROI_min_percentage:%d, min_ROI_width:%d, min_ROI_height:%d, "
            "Ori(%d,%d,%d,%d)->Extend(%d,%d,%d,%d)",
            __FUNCTION__, ROI_min_percentage, min_ROI_width, min_ROI_height,
            OriOTArea.x, OriOTArea.y, OriOTArea.width, OriOTArea.height,
            extOTArea.x, extOTArea.y, extOTArea.width, extOTArea.height);
      } else {
        AFMGR_LOGD_IF(LEVEL_FLOW, "[%s] ROI no need extend", __FUNCTION__);
      }
    } else {
      // detected but rect invalid, use saved roi
      if ((m_sArea_SBJ.width == 0) || (m_sArea_SBJ.height == 0)) {
        memcpy(&extOTArea, &m_sArea_Center, sizeof(af_Area));
      } else {
        memcpy(&extOTArea, &m_sArea_SBJ, sizeof(af_Area));
      }
      AFMGR_LOGD_IF(LEVEL_FLOW, "[%s] warning: ROI is not valid, use saved ROI",
                    __FUNCTION__);
    }
  }
  memcpy(&sOtInfo.rect, &extOTArea, sizeof(af_Area));

  // update sbjInfo
  memcpy(&m_sAFIrgCommand.sbjInfo, &sOtInfo, sizeof(mgr_subjectInfo));
  // update sbjArea
  memcpy(&m_sArea_SBJ, &extOTArea, sizeof(af_Area));

  AFMGR_LOGD_IF(LEVEL_FLOW,
                "[%s] SBJ valid:%d, src:%d, "
                "ROI:[X]%d [Y]%d [W]%d [H]%d ",
                __FUNCTION__, sOtInfo.sbj_exist, sOtInfo.sbj_srctype,
                m_sArea_SBJ.x, m_sArea_SBJ.y, m_sArea_SBJ.width,
                m_sArea_SBJ.height);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void AfMgr::setFDInfo(const af_calc_info_t& p_calc_info) {
  // prepare information and set to hybrid AF
  af_Area OriFDArea = {};
  OriFDArea.x = 0;
  OriFDArea.y = 0;
  OriFDArea.width = 0;
  OriFDArea.height = 0;
  OriFDArea.info = 0;

  af_FdInfo sAreaInfo = {};
  sAreaInfo.rect[0].x = 0;
  sAreaInfo.rect[0].y = 0;
  sAreaInfo.rect[0].width = 0;
  sAreaInfo.rect[0].height = 0;
  sAreaInfo.rect[0].info = 0;
  sAreaInfo.score = 0;

  sAreaInfo.count = 0;
  sAreaInfo.is_fd_valid = p_calc_info.fd_is_valid;

  if (p_calc_info.fd_number_of_faces > 0) {
    // LaunchCamTrigger
    // there's at least one face ==> clear the TimeoutCount for LaunchCamTrigger
    m_i4AEStableTriggerTimeout = 0;
    m_i4ValidPDTriggerTimeout = 0;

    memcpy(&OriFDArea, &p_calc_info.fd_rect, sizeof(af_Area));

    if ((OriFDArea.width != 0) && (OriFDArea.height != 0)) {
      // update the timestamp of recieving FDInfo
      m_u8RecvFDTS = getTimeStamp_us();

      sAreaInfo.count = 1;
      memcpy(&sAreaInfo.rect[0], &OriFDArea, sizeof(af_Area));

      sAreaInfo.id[0] = p_calc_info.fd_id;      // ptrWins->faces[0].id;
      sAreaInfo.type[0] = p_calc_info.fd_type;  // ptrWins->faces_type[0];
      sAreaInfo.motion[0][0] =
          p_calc_info.fd_motion[0];  // ptrWins->motion[0][0];
      sAreaInfo.motion[0][1] =
          p_calc_info.fd_motion[1];  // ptrWins->motion[0][1];

      //=== Landmark ===//
      // landmark CV
      sAreaInfo.landmark_cv[0] = p_calc_info.fd_fld_cv;  // ptrWins->fa_cv[0];
      // left eye
      sAreaInfo.landmark[0][0][0] =
          p_calc_info.fd_fld_leye[0];  // ptrWins->leyex0[0];
      sAreaInfo.landmark[0][0][1] =
          p_calc_info.fd_fld_leye[1];  // ptrWins->leyey0[0];
      sAreaInfo.landmark[0][0][2] =
          p_calc_info.fd_fld_leye[2];  // ptrWins->leyex1[0];
      sAreaInfo.landmark[0][0][3] =
          p_calc_info.fd_fld_leye[3];  // ptrWins->leyey1[0];
      // right eye
      sAreaInfo.landmark[0][1][0] =
          p_calc_info.fd_fld_reye[0];  // ptrWins->reyex0[0];
      sAreaInfo.landmark[0][1][1] =
          p_calc_info.fd_fld_reye[1];  // ptrWins->reyey0[0];
      sAreaInfo.landmark[0][1][2] =
          p_calc_info.fd_fld_reye[2];  // ptrWins->reyex1[0];
      sAreaInfo.landmark[0][1][3] =
          p_calc_info.fd_fld_reye[3];  // ptrWins->reyey1[0];
      // mouth
      sAreaInfo.landmark[0][2][0] =
          p_calc_info.fd_fld_mouth[0];  // ptrWins->mouthx0[0];
      sAreaInfo.landmark[0][2][1] =
          p_calc_info.fd_fld_mouth[1];  // ptrWins->mouthy0[0];
      sAreaInfo.landmark[0][2][2] =
          p_calc_info.fd_fld_mouth[2];  // ptrWins->mouthx1[0];
      sAreaInfo.landmark[0][2][3] =
          p_calc_info.fd_fld_mouth[3];  // ptrWins->mouthy1[0];
      // rip/rop info of FLD
      sAreaInfo.landmark_rip[0] =
          p_calc_info.fd_fld_rip;  // ptrWins->fld_rip[0];
      sAreaInfo.landmark_rop[0] =
          p_calc_info.fd_fld_rop;  // ptrWins->fld_rop[0];

      AFMGR_LOGD_IF(
          LEVEL_FLOW,
          "[%s] Landmark ==> CV: %d, left eye: (%d,%d,%d,%d), right eye: "
          "(%d,%d,%d,%d), mouth: (%d,%d,%d,%d), rip/rop: (%d,%d)",
          __FUNCTION__,
          sAreaInfo.landmark_cv[0],     // CV
          sAreaInfo.landmark[0][0][0],  // left eye
          sAreaInfo.landmark[0][0][1], sAreaInfo.landmark[0][0][2],
          sAreaInfo.landmark[0][0][3],
          sAreaInfo.landmark[0][1][0],  // right eye
          sAreaInfo.landmark[0][1][1], sAreaInfo.landmark[0][1][2],
          sAreaInfo.landmark[0][1][3],
          sAreaInfo.landmark[0][2][0],  // mouth
          sAreaInfo.landmark[0][2][1], sAreaInfo.landmark[0][2][2],
          sAreaInfo.landmark[0][2][3],
          sAreaInfo.landmark_rip[0],  // rip/rop
          sAreaInfo.landmark_rop[0]);
    } else {
      AFMGR_LOGD_IF(m_i4OTFDLogLv != 1, "[%s] data is not valid", __FUNCTION__);
      m_i4OTFDLogLv = 1;
    }
  } else {
    AFMGR_LOGD_IF(m_i4OTFDLogLv != 3, "[%s] num 0", __FUNCTION__);
    m_i4OTFDLogLv = 3;
  }

  // 1. sAreaInfo is passed to AfAlgo
  memcpy(&m_sAFIrgCommand.FDROI, &sAreaInfo, sizeof(af_FdInfo));
  // 2. FaceROI is extended by algo for sArea setting
  // @ process_doOutput: m_sArea_FD <- m_sAFOutput->ext_fd_area.rect[0]

  if (sAreaInfo.count != 0) {
    AFMGR_LOGD_IF(
        LEVEL_FLOW, "[%s]cnt:%d, type %d, FD = [X]%d [Y]%d [W]%d [H]%d ",
        __FUNCTION__, sAreaInfo.count, sAreaInfo.score, sAreaInfo.rect[0].x,
        sAreaInfo.rect[0].y, sAreaInfo.rect[0].width, sAreaInfo.rect[0].height);
  }

  return;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT AfMgr::setCropRegionInfo(MUINT32 u4XOffset,
                                 MUINT32 u4YOffset,
                                 MUINT32 u4Width,
                                 MUINT32 u4Height,
                                 MUINT32 u4Caller,
                                 MUINT32 u4ForceUpdateCenterROI) {
  if (u4Width == 0 || u4Height == 0) {
    return S_AF_OK;
  }

  /* Digital Zoom : skip crop reggion info durning AF seraching */
  if (m_i4IsAFSearch_CurState != AF_SEARCH_DONE) {
    return S_AF_OK;
  }

  if ((u4XOffset < m_i4TGSzW) && (u4YOffset < m_i4TGSzH) &&
      (u4XOffset + u4Width <= m_i4TGSzW) &&
      (u4YOffset + u4Height <= m_i4TGSzH) && (u4Width > 0) && (u4Height > 0)) {
    // set crop region information and update center ROI automatically.
    if (m_sCropRegionInfo.x != (MINT32)u4XOffset ||
        m_sCropRegionInfo.y != (MINT32)u4YOffset ||
        m_sCropRegionInfo.width != (MINT32)u4Width ||
        m_sCropRegionInfo.height != (MINT32)u4Height ||
        u4ForceUpdateCenterROI == MTRUE) {
      m_sCropRegionInfo.x = (MINT32)u4XOffset;
      m_sCropRegionInfo.y = (MINT32)u4YOffset;
      m_sCropRegionInfo.width = (MINT32)u4Width;
      m_sCropRegionInfo.height = (MINT32)u4Height;

      // calculate zoom information : 1X-> 100, 2X->200, ...
      MUINT32 dzfX = 100 * m_i4TGSzW / m_sCropRegionInfo.width;
      MUINT32 dzfY = 100 * m_i4TGSzH / m_sCropRegionInfo.height;
      if (u4Caller == AF_MGR_CALLER) {
        AFMGR_LOGD("#(%5d,%5d) %s (x,y,w,h)=(%d, %d, %d, %d), dzX(%d), dzY(%d)",
                   m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__, u4XOffset,
                   u4YOffset, u4Width, u4Height, dzfX, dzfY);
      } else {
        AFMGR_LOGD(
            "#(%5d,%5d) cmd-%s (x,y,w,h)=(%d, %d, %d, %d), dzX(%d), dzY(%d)",
            m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__, u4XOffset,
            u4YOffset, u4Width, u4Height, dzfX, dzfY);
      }

      // Accroding to crop region(digital zoom), resizing ROI-C coordinate.
      UpdateCenterROI(m_sArea_Center);
      // Reset all focusing window.
      m_sArea_Continue = m_sArea_FD = m_sArea_SBJ = m_sArea_Center;
      m_sArea_HW = m_sArea_APCheck = m_sArea_APCmd = m_sArea_Center;
      m_sArea_TypeSel = eAF_ROI_TYPE_CENTER;

      // it is always valid for calculation center roi once crop region is set.
      m_sPDRois[eIDX_ROI_ARRAY_CENTER].valid = MTRUE;
      m_sPDRois[eIDX_ROI_ARRAY_CENTER].info.type =
          ROI_TYPE_AF_to_PD(eAF_ROI_TYPE_CENTER);
      m_sPDRois[eIDX_ROI_ARRAY_CENTER].info.pd_roi = m_sArea_Center;
    } else {
      AFMGR_LOGD_IF(LEVEL_VERBOSE, "%s same cmd", __FUNCTION__);
    }
  } else {
    AFMGR_LOGD_IF(LEVEL_FLOW, "%s not valid", __FUNCTION__);
  }
  return S_AF_OK;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT AfMgr::setAFArea(const MGR_FOCUS_AREA_T& inputArea) {
  /* sInAFArea is TG base coordinate */

  MRESULT ret = E_3A_ERR;

  AFMGR_LOGD_IF(LEVEL_FLOW,
                "#(%5d,%5d) cmd-%s : [Cnt]%d [L]%d [T]%d [R]%d [B]%d",
                m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__, inputArea.count,
                inputArea.areas[0].left, inputArea.areas[0].top,
                inputArea.areas[0].right, inputArea.areas[0].bottom);

  bool isZeroInArea = false;
  if ((0 == inputArea.areas[0].left) && (0 == inputArea.areas[0].right) &&
      (0 == inputArea.areas[0].top) && (0 == inputArea.areas[0].bottom)) {
    isZeroInArea = true;
  }

  MGR_FOCUS_AREA_T sInAFArea;
  memcpy(&sInAFArea, &inputArea, sizeof(MGR_FOCUS_AREA_T));

  if (m_eCurAFMode == E_AF_CONTROL_MODE_CONTINUOUS_PICTURE ||
      m_eCurAFMode == E_AF_CONTROL_MODE_CONTINUOUS_VIDEO) {
    AFMGR_LOGD_IF(LEVEL_FLOW,
                  "#(%5d,%5d) cmd-%s skip AF region in continuous mode",
                  m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__);
    return S_AF_OK;
  }
  if (m_eCurAFMode == E_AF_CONTROL_MODE_AUTO) {
    if (isZeroInArea && (m_i4TAFStatus == TAF_STATUS_RECEIVE_AUTOFOCUS)) {
      sInAFArea.count = 1;
      sInAFArea.areas[0].left = m_sArea_LastFocusing.x;
      sInAFArea.areas[0].top = m_sArea_LastFocusing.y;
      sInAFArea.areas[0].right =
          m_sArea_LastFocusing.x + m_sArea_LastFocusing.width;
      sInAFArea.areas[0].bottom =
          m_sArea_LastFocusing.y + m_sArea_LastFocusing.height;
      AFMGR_LOGD_IF(LEVEL_FLOW,
                    "#(%5d,%5d) cmd-%s use the last focusing "
                    "region [L]%d [T]%d [R]%d [B]%d",
                    m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__,
                    sInAFArea.areas[0].left, sInAFArea.areas[0].top,
                    sInAFArea.areas[0].right, sInAFArea.areas[0].bottom);
    }
  }

  if (PROPERTY_GET("vendor.debug.af_mgr.roi_of_tg", 0)) {
    MINT32 dbg_ratio = PROPERTY_GET("vendor.debug.af_mgr.roi_of_tg", 0);
    if (dbg_ratio > 95)
      dbg_ratio = 95;
    if (dbg_ratio < 10)
      dbg_ratio = 10;

    sInAFArea.areas[0].left = 0 + m_i4TGSzW * (100 - dbg_ratio) / 200;
    sInAFArea.areas[0].right = m_i4TGSzW - m_i4TGSzW * (100 - dbg_ratio) / 200;
    sInAFArea.areas[0].top = 0 + m_i4TGSzH * (100 - dbg_ratio) / 200;
    sInAFArea.areas[0].bottom = m_i4TGSzH - m_i4TGSzH * (100 - dbg_ratio) / 200;
    AFMGR_LOGD_IF(LEVEL_FLOW,
                  "#(%5d,%5d) cmd-%s-manual-roi_of_tg : [Cnt]%d [L]%d [R]%d "
                  "[U]%d [B]%d, ",
                  m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__,
                  sInAFArea.count, sInAFArea.areas[0].left,
                  sInAFArea.areas[0].right, sInAFArea.areas[0].top,
                  sInAFArea.areas[0].bottom);
  }

  // 6s_NEW
  // xxxxxx COPY to Continue
  if (1 <= sInAFArea.count) {
    if (  // boundary check.
        (sInAFArea.areas[0].left < sInAFArea.areas[0].right) &&
        (sInAFArea.areas[0].top < sInAFArea.areas[0].bottom) &&
        (0 <= sInAFArea.areas[0].left &&
         sInAFArea.areas[0].right <= (MINT32)m_i4TGSzW) &&
        (0 <= sInAFArea.areas[0].top &&
         sInAFArea.areas[0].bottom <= (MINT32)m_i4TGSzH)) {
      // To remain the center
      MUINT32 InWidth = sInAFArea.areas[0].right - sInAFArea.areas[0].left;
      MUINT32 InHeight = sInAFArea.areas[0].bottom - sInAFArea.areas[0].top;
      MUINT32 Center_X = sInAFArea.areas[0].left + InWidth / 2;
      MUINT32 Center_Y = sInAFArea.areas[0].top + InHeight / 2;

      MUINT32 Percent_TouchAFROI = 100;
      // To resize the Touch AF ROI if it is required from users.
      if (m_sAFTuningSet.easytuning.data[3] > 0 &&
          m_sAFTuningSet.easytuning.data[3] <= 200) {
        Percent_TouchAFROI = m_sAFTuningSet.easytuning.data[3];
      }
      // To override the Percent_TouchAFROI based on ISO target
      if (m_sAFTuningSet.easytuning.data[5] > 0 &&
          m_sAFTuningSet.easytuning.data[5] <= 200 &&
          m_sAFTuningSet.easytuning.data[4] > 0) {
        if (m_sAFInput->ae_iso > m_sAFTuningSet.easytuning.data[4]) {
          Percent_TouchAFROI = m_sAFTuningSet.easytuning.data[5];
        }
      }

      AFMGR_LOGD_IF(LEVEL_FLOW,
                    "#(%5d,%5d) cmd-%s EasyTuing[3~5] : (%d, %d, %d), ISO(%d), "
                    "Resize Percent(%d)",
                    m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__,
                    m_sAFTuningSet.easytuning.data[3],
                    m_sAFTuningSet.easytuning.data[4],
                    m_sAFTuningSet.easytuning.data[5], m_sAFInput->ae_iso,
                    Percent_TouchAFROI);

      // To resize the Touch AF ROI if it is required from users.
      if ((Percent_TouchAFROI != 100) && (!isZeroInArea)) {
        InWidth = InWidth * Percent_TouchAFROI / 100.0;
        InHeight = InHeight * Percent_TouchAFROI / 100.0;
        // To resize the ROI from tuning parameter
        MINT32 TempLeft = Center_X - (InWidth / 2);
        MINT32 TempRight = TempLeft + InWidth;
        MINT32 TempTop = Center_Y - (InHeight / 2);
        MINT32 TempBottom = TempTop + InHeight;
        // Left Boundary Check
        if (TempLeft < 0) {
          TempLeft = 0;
          TempRight = InWidth;
        }
        // Right Boundary Check
        if (TempRight >= m_i4TGSzW) {
          TempRight = (m_i4TGSzW - 1);
          // TempLeft = TempRight - InWidth;
        }
        // Top Boundary Check
        if (TempTop < 0) {
          TempTop = 0;
          TempBottom = InHeight;
        }
        // Bottom Boundary Check
        if (TempBottom >= m_i4TGSzH) {
          TempBottom = (m_i4TGSzH - 1);
          // TempTop = TempBottom - InHeight;
        }

        AFMGR_LOGD_IF(LEVEL_FLOW,
                      "#(%5d,%5d) cmd-%s InAFArea is resized from users' "
                      "requirement, Resize Percent(%d), ROI(L,R,U,B): "
                      "Ori(%d,%d,%d,%d)->Rescale(%d,%d,%d,%d)",
                      m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__,
                      Percent_TouchAFROI, sInAFArea.areas[0].left,
                      sInAFArea.areas[0].right, sInAFArea.areas[0].top,
                      sInAFArea.areas[0].bottom, TempLeft, TempRight, TempTop,
                      TempBottom);

        // To update the resized touch AF ROI
        sInAFArea.areas[0].left = TempLeft;
        sInAFArea.areas[0].right = TempRight;
        sInAFArea.areas[0].top = TempTop;
        sInAFArea.areas[0].bottom = TempBottom;
      }
      /*
      // If InAFArea.W < ROIWidth || InAFArea.H < ROIWidth, resize the AreaSize
      // Resize rule : the rectangular centered by the touch position
      //  - Center = InAFArea.Center
      //  - Width = ShortLine * PERCENT_AFROI / 100.0;
      */
      MINT32 Percent_AFROI = 10;  // default : 20%
      if (m_sAFTuningSet.easytuning.data[1] >= 1 &&
          m_sAFTuningSet.easytuning.data[1] <= 100) {
        Percent_AFROI = m_sAFTuningSet.easytuning.data[1];
      }
      MDOUBLE ShortLine = std::min(m_i4TGSzW, m_i4TGSzH);
      MUINT32 ROIWidth = (MINT32)(ShortLine * Percent_AFROI / 100.0);
      if (InWidth < ROIWidth || InHeight < ROIWidth) {
        // To resize the rectangular
        MINT32 TempLeft = Center_X - ROIWidth / 2;
        MINT32 TempRight = TempLeft + ROIWidth;
        MINT32 TempTop = Center_Y - ROIWidth / 2;
        MINT32 TempBottom = TempTop + ROIWidth;
        // Left Boundary Check
        if (TempLeft < 0) {
          TempLeft = 0;
          TempRight = ROIWidth;
        }
        // Right Boundary Check
        if (TempRight >= m_i4TGSzW) {
          TempRight = m_i4TGSzW - 1;
          // TempLeft = TempRight - ROIWidth;
        }
        // Top Boundary Check
        if (TempTop < 0) {
          TempTop = 0;
          TempBottom = ROIWidth;
        }
        // Bottom Boundary Check
        if (TempBottom >= m_i4TGSzH) {
          TempBottom = (m_i4TGSzH - 1);
          // TempTop = TempBottom - ROIWidth;
        }
        AFMGR_LOGD(
            "#(%5d,%5d) cmd-%s InAFArea is too small, MinROIWidth(%d), "
            "Ori(%d,%d,%d,%d)->rescale(%d,%d,%d,%d)",
            m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__, ROIWidth,
            sInAFArea.areas[0].left, sInAFArea.areas[0].right,
            sInAFArea.areas[0].top, sInAFArea.areas[0].bottom, TempLeft,
            TempRight, TempTop, TempBottom);
        // update the InAFArea
        sInAFArea.areas[0].left = TempLeft;
        sInAFArea.areas[0].right = TempRight;
        sInAFArea.areas[0].top = TempTop;
        sInAFArea.areas[0].bottom = TempBottom;
      }

      af_Area roi;

      roi.x = sInAFArea.areas[0].left;
      roi.y = sInAFArea.areas[0].top;
      roi.width = sInAFArea.areas[0].right - sInAFArea.areas[0].left;
      roi.height = sInAFArea.areas[0].bottom - sInAFArea.areas[0].top;
      roi.info = 0;  // AF_MARK_NONE;

      if (memcmp(&roi, &m_sArea_APCheck, sizeof(af_Area)) != 0) {
        // store command.
        m_sArea_APCheck = m_sArea_APCmd = roi;

        m_sPDRois[eIDX_ROI_ARRAY_AP].info.type =
            ROI_TYPE_AF_to_PD(eAF_ROI_TYPE_AP);
        m_sPDRois[eIDX_ROI_ARRAY_AP].info.pd_roi = m_sArea_APCmd;

        UpdateState(EVENT_CMD_SET_AF_REGION);

        AFMGR_LOGD(
            "#(%5d,%5d) cmd-%s Got ROI changed cmd. [Cnt]%d "
            "(L,R,U,B)=(%d,%d,%d,%d) => (X,Y,W,H)=(%d,%d,%d,%d)",
            m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__, sInAFArea.count,
            sInAFArea.areas[0].left, sInAFArea.areas[0].right,
            sInAFArea.areas[0].top, sInAFArea.areas[0].bottom, m_sArea_APCmd.x,
            m_sArea_APCmd.y, m_sArea_APCmd.width, m_sArea_APCmd.height);

        // control laser AF touch behavior.
        if (m_bLDAFEn == MTRUE) {
          MINT32 Centr_X = m_sCropRegionInfo.x + (m_sCropRegionInfo.width / 2);
          MINT32 Centr_Y = m_sCropRegionInfo.y + (m_sCropRegionInfo.height / 2);
          MINT32 Touch_X =
              (sInAFArea.areas[0].left + sInAFArea.areas[0].right) / 2;
          MINT32 Touch_Y =
              (sInAFArea.areas[0].top + sInAFArea.areas[0].bottom) / 2;

          m_sAFInput->laser_win_x = abs(Centr_X - Touch_X);
          m_sAFInput->laser_win_y = abs(Centr_Y - Touch_Y);

          if ((m_sAFInput->laser_win_x < LASER_TOUCH_REGION_W) &&
              (m_sAFInput->laser_win_y < LASER_TOUCH_REGION_H)) {
            if ((m_eLIB3A_AFMode == AF_ALGO_MODE_AFS) ||
                (m_eLIB3A_AFMode == AF_ALGO_MODE_MACRO)) {
              m_sAFInput->laser_win_cnt++;
            }
          } else {
            m_sAFInput->laser_win_cnt = 0;
          }
        }

        ret = S_AF_OK;
      } else {
        if (LEVEL_FLOW) {
          AFMGR_LOGD("#(%5d,%5d) cmd-%s ROI cmd is same", m_u4ReqMagicNum,
                     m_u4StaMagicNum, __FUNCTION__);
        }
      }
    } else {
      // command is not valid, using center window.
      if (LEVEL_FLOW) {
        AFMGR_LOGD("#(%5d,%5d) cmd-%s ROI cmd is not correct", m_u4ReqMagicNum,
                   m_u4StaMagicNum, __FUNCTION__);
      }
    }
  } else {
    // command is not valid, using center window.
    if (LEVEL_FLOW) {
      AFMGR_LOGD("#(%5d,%5d) cmd-%s ROI cnt=0!!", m_u4ReqMagicNum,
                 m_u4StaMagicNum, __FUNCTION__);
    }
  }

  return ret;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MVOID AfMgr::setIspAEInfo(const ISPAEInfo_T& ispAeInfo) {
  AFMGR_LOGD_IF(LEVEL_FLOW,
                "cmd-%s FrameNum(%5d), isAEStable(%5d), "
                "isAEScenarioChange(%d), afeGain(%d), ispGain(%d), "
                "exposuretime(%4d), realISOValue(%d), "
                "aeEvCurrValue(%d), aeCWValue(%d), lightValue_x10(%d)",
                __FUNCTION__, ispAeInfo.FrameNum, ispAeInfo.isAEStable,
                ispAeInfo.isAEScenarioChange, ispAeInfo.afeGain,
                ispAeInfo.ispGain, ispAeInfo.exposuretime,
                ispAeInfo.realISOValue, ispAeInfo.aeEvCurrValue,
                ispAeInfo.aeCWValue, ispAeInfo.lightValue_x10);

  m_vISPAEQueue.pushHeadAnyway(ispAeInfo);

  if (m_i4DbgAfegainQueue & 0x1) {
    MUINT32 front = m_vISPAEQueue.head;
    MUINT32 end = m_vISPAEQueue.tail;

    AFMGR_LOGD_IF(LEVEL_FLOW,
                  "--> Head:%d, Tail:%d, FrameId:%d, AfeGain:%d, IspGain:%d, "
                  "exposuretime:%d",
                  front, end, ispAeInfo.FrameNum, ispAeInfo.afeGain,
                  ispAeInfo.ispGain, ispAeInfo.exposuretime);

    if (end > front) {
      front += m_vISPAEQueue.queueSize;
    }

    for (MUINT32 i = front; i > end; i--) {
      MUINT32 idx = i % m_vISPAEQueue.queueSize;
      AFMGR_LOGD_IF(LEVEL_FLOW,
                    "AfeGain qIdx(%d): frameId(%d), afeGain(%d), ispGain(%d), "
                    "exposuretime:%d",
                    idx, m_vISPAEQueue.content[idx].FrameNum,
                    m_vISPAEQueue.content[idx].afeGain,
                    m_vISPAEQueue.content[idx].ispGain,
                    m_vISPAEQueue.content[idx].exposuretime);
    }
  }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MVOID AfMgr::setFocusDistance(MFLOAT lens_focusDistance) {
  if (lens_focusDistance < 0) {
    return;
  }
  MINT32 i4ResultDac = 0;
  // data from OTP
  MFLOAT fDAC_Inf = (MFLOAT)m_i4InfPos;        // unit:DAC ; from algo output
  MFLOAT fDAC_Macro = (MFLOAT)m_i4MacroPos;    // unit:DAC ; from algo output
  MFLOAT fDistance_Inf = (MFLOAT)m_i4InfDist;  // unit:mm ; from loadOTP
  MFLOAT fDistance_Macro = (MFLOAT)m_i4MacroDist;  // unit:mm ; from loadOTP
  MFLOAT fDist_Inf_rev = 0.0;
  MFLOAT fDist_Macro_rev = 0.0;
  if (m_eLIB3A_AFMode == AF_ALGO_MODE_MF) {
    m_fMfFocusDistance = lens_focusDistance;

    // set fd_inf and fd_macro to default if there's no data in OTP
    if (fDistance_Inf <= fDistance_Macro) {
      fDistance_Inf = 5000;
      fDistance_Macro = 100;
    }
    fDist_Inf_rev = 1000.0 / fDistance_Inf;
    fDist_Macro_rev = 1000.0 / fDistance_Macro;

    // focusDistance -> DAC
    i4ResultDac =
        (MINT32)(fDAC_Macro +
                 ((lens_focusDistance - fDist_Macro_rev) /
                  (fDist_Inf_rev - fDist_Macro_rev) * (fDAC_Inf - fDAC_Macro)));
  } else {
    m_fMfFocusDistance = -1;
  }

  // API2: At MTK_CONTROL_AF_MODE_OFF mode, configure algorithm as MF mode.
  //          The auto-focus routine does not control the lens. Lens is
  //          controlled by the application.
  if ((m_eLIB3A_AFMode == AF_ALGO_MODE_MF) &&
      (m_sAFOutput->af_pos != i4ResultDac) && (0 <= i4ResultDac) &&
      (i4ResultDac <= 1023)) {
    AFMGR_LOGD_IF(
        LEVEL_FLOW,
        "#(%5d,%5d) cmd-%s Dev(%d) DAC(%d->%d) Dist(%f); fDist_Macro_rev %f, "
        "fDist_Inf_rev %f, fDAC_Macro %f, fDAC_Inf %f",
        m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__, m_i4CurrSensorDev,
        m_sAFOutput->af_pos, i4ResultDac, lens_focusDistance, fDist_Macro_rev,
        fDist_Inf_rev, fDAC_Macro, fDAC_Inf);

    m_i4MFPos = i4ResultDac;
  } else {
    if ((LEVEL_FLOW) || (m_eLIB3A_AFMode == AF_ALGO_MODE_MF)) {
      AFMGR_LOGD(
          "#(%5d,%5d) cmd-%s Dev(%d) !!SKIP!! DAC(%d->%d) Dist(%f) "
          "lib_afmode(%d)",
          m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__, m_i4CurrSensorDev,
          m_sAFOutput->af_pos, i4ResultDac, lens_focusDistance,
          m_eLIB3A_AFMode);
    }
  }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT AfMgr::checkPrecapture(eAFControl ePrecap) {
  if (m_i4EnableAF <= 0) {
    return S_AF_OK;
  }

  AFMGR_LOGD_IF(LEVEL_CAT && ePrecap != AfCommand_Idle,
                "[CAT][AF]check_precapture:%d", ePrecap);

  if (ePrecap == AfCommand_Start) {
    UpdateState(EVENT_SET_WAIT_FORCE_TRIGGER);
  } else if (ePrecap == AfCommand_Cancel) {
    UpdateState(EVENT_CANCEL_WAIT_FORCE_TRIGGER);
  }
  return S_AF_OK;
}
MRESULT AfMgr::checkAutoFocus(eAFControl eAF) {
  if (m_i4EnableAF <= 0) {
    return S_AF_OK;
  }

  AFMGR_LOGD_IF(LEVEL_CAT && eAF != AfCommand_Idle,
                "[CAT][AF]check_autofocus:%d", eAF);

  if (eAF == AfCommand_Start) {
    autoFocus();
  } else if (eAF == AfCommand_Cancel) {
    cancelAutoFocus();
  }

  return S_AF_OK;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT AfMgr::triggerAF(MUINT32 u4Caller) {
  if (u4Caller == AF_MGR_CALLER) {
    AFMGR_LOGD("%s  Dev(%d) lib_afmode(%d)", __FUNCTION__, m_i4CurrSensorDev,
               m_eLIB3A_AFMode);
  } else {
    AFMGR_LOGD("cmd-%s  Dev(%d) lib_afmode(%d)", __FUNCTION__,
               m_i4CurrSensorDev, m_eLIB3A_AFMode);
  }

  AFMGR_LOGD_IF(LEVEL_CAT, "[CAT][AF]check_flashTrig:%d trigCaller:%d",
                m_i4FlashTrigAF, u4Caller);

  UpdateState(EVENT_CMD_TRIGGERAF_WITH_AE_STBL);

  return S_AF_OK;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MVOID AfMgr::autoFocus() {
  AFMGR_LOGD("cmd-%s Dev %d : lib_afmode %d", __FUNCTION__, m_i4CurrSensorDev,
             m_eLIB3A_AFMode);

  if (m_i4EnableAF <= 0) {
    AFMGR_LOGD("autofocus : dummy lens");
    return;
  }

  UpdateState(EVENT_CMD_AUTOFOCUS);

  // Handling DirectTrigger, for touchAE/AF only
  // m_sDoAFInput.algoCommand.bTargetAssistMove = MTRUE;
  if (false == m_i4FlashTrigAF && ((E_AF_CONTROL_MODE_AUTO == m_eCurAFMode)
    || (E_AF_CONTROL_MODE_MACRO == m_eCurAFMode))) {
    m_i4IsDirectTrig = 1;
    triggerAF(AF_MGR_CALLER);
  }
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MVOID AfMgr::cancelAutoFocus() {
  AFMGR_LOGD("#(%5d,%5d) cmd-%s Dev(%d) lib_afmode(%d)", m_u4ReqMagicNum,
             m_u4StaMagicNum, __FUNCTION__, m_i4CurrSensorDev, m_eLIB3A_AFMode);

  UpdateState(EVENT_CMD_AUTOFOCUS_CANCEL);

  // Handling DirectTrigger, for touchAE/AF only
  m_i4IsDirectTrig = 0;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MVOID AfMgr::setAdptCompInfo(MUINT64 TS_SOF) {
  // info from AfMgr
  m_sAFInput->ts_ml_start = m_u8MvLensTS;  // unit: us

  // info from Hal3A
  TS_SOF_Pre = m_sAFInput->ts_sof;  // previous TS_AFDone unit: us
  m_sAFInput->ts_sof = TS_SOF;      // current TS_AFDone, unit: us

  // debug
  if (LEVEL_FLOW) {
    AFMGR_LOGD(
        "#(%5d,%5d) cmd-%s Dev(%d): "
        "TS_SOF = %" PRId64 " \\ TS_MLStart= %" PRId64
        " \\ "
        "PixelClk = %d \\ PixelInLine = %d",
        m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__, m_i4CurrSensorDev,
        m_sAFInput->ts_sof, m_sAFInput->ts_ml_start, m_sAFInput->pixel_clk,
        m_sAFInput->pixel_in_line);
  }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
ISPAEInfo_T* AfMgr::getMatchedISPAEInfoFromFrameId(MINT32 frameId) {
  m_sIspAeInfo.FrameNum = -1;

  MUINT32 front = m_vISPAEQueue.head;
  MUINT32 end = m_vISPAEQueue.tail;

  if (end > front)
    front += m_vISPAEQueue.queueSize;

  // assume frameid is continuous, calculate idx by frameid difference
  MUINT32 offset =
      m_vISPAEQueue.content[(front % m_vISPAEQueue.queueSize)].FrameNum -
      frameId;
  MUINT32 idx = (front - offset) % m_vISPAEQueue.queueSize;

  int enableDebug = m_i4DbgAfegainQueue & 0x2;
  if (enableDebug) {
    AFMGR_LOGD(
        "search afegain queue... magic: %d, head frameid: %d, idx: %d, indexed "
        "frameid: %d",
        frameId,
        m_vISPAEQueue.content[(front % m_vISPAEQueue.queueSize)].FrameNum, idx,
        m_vISPAEQueue.content[idx].FrameNum);
  }

  if (idx < m_vISPAEQueue.queueSize &&
      m_vISPAEQueue.content[idx].FrameNum == frameId) {
    // found
    memcpy(&m_sIspAeInfo, &(m_vISPAEQueue.content[idx]), sizeof(ISPAEInfo_T));
  } else {
    // fail by indexing, search one by one
    if (enableDebug) {
      AFMGR_LOGD(
          "search afegain queue... Failed by indexing, search one by one, "
          "found idx = %d",
          idx);
    }
    for (MUINT32 i = front; i > end; i--) {
      idx = i % m_vISPAEQueue.queueSize;
      if (m_vISPAEQueue.content[idx].FrameNum == frameId)  // found
        memcpy(&m_sIspAeInfo, &(m_vISPAEQueue.content[idx]),
               sizeof(ISPAEInfo_T));
    }
  }
  // cannot get matched afegain from queue
  if (m_sIspAeInfo.FrameNum == -1) {
    AFMGR_LOGD_IF(LEVEL_FLOW, "Cannot get matched afegain from m_vISQueue!");

    if (enableDebug) {
      front = m_vISPAEQueue.head;
      end = m_vISPAEQueue.tail;

      if (end > front)
        front += m_vISPAEQueue.queueSize;
      for (MUINT32 i = front; i > end; i--) {
        MUINT32 idx = i % m_vISPAEQueue.queueSize;
        AFMGR_LOGD_IF(
            LEVEL_FLOW,
            "AfeGain qIdx(%d): frameId(%d), afeGain(%d), ispGain(%d), "
            "aeEvCurrValue(%d)",
            idx, m_vISPAEQueue.content[idx].FrameNum,
            m_vISPAEQueue.content[idx].afeGain,
            m_vISPAEQueue.content[idx].ispGain,
            m_vISPAEQueue.content[idx].aeEvCurrValue);
      }
    }
  }
  return &m_sIspAeInfo;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MINT32 AfMgr::getAfSupport() {
  MINT32 isAfSupport = 0;

  if (m_i4DgbDisableAF || m_bIsSysDisableAF) {
    m_i4ZoomLensSupport = 0;
    m_i4LensSupport = 0;
    AFMGR_LOGW("[%s] disabled by ADB(%d) SYS(%d)", __FUNCTION__,
               m_i4DgbDisableAF, m_bIsSysDisableAF);
  }

  isAfSupport = (m_i4LensSupport > 0 || m_i4ZoomLensSupport > 0)
                    ? (AF_WIN_NUM_SPOT)
                    : (0);

  return isAfSupport;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MINT32 AfMgr::getAfThreadEnable() {
  MINT32 isAfThreadEnable = 0;
  if (m_i4DgbDisableAF || m_bIsSysDisableAF) {
    AFMGR_LOGW("[%s] disabled by ADB(%d) SYS(%d)", __FUNCTION__,
               m_i4DgbDisableAF, m_bIsSysDisableAF);
  } else {
    // AFSupport      ==> TRUE
    // FVOutputInFF   ==> TRUE
    // else           ==> FALSE
    if (getAfSupport()) {
      isAfThreadEnable = 1;
    } else {
      if (m_i4IsEnableFVInFixedFocus == -1) {
        // check once only
        m_i4IsEnableFVInFixedFocus = MFALSE;
        MINT32 type = PROPERTY_GET("vendor.debug.af_fv.switch", 0);
        if (m_i4IsEnableFVInFixedFocus == 0 && type == 1) {
          m_i4IsEnableFVInFixedFocus = 1;
        }
        if (m_i4IsEnableFVInFixedFocus == 1 && type == 2) {
          m_i4IsEnableFVInFixedFocus = 0;
        }
      }
      isAfThreadEnable = m_i4IsEnableFVInFixedFocus;
    }
  }

  return isAfThreadEnable;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MINT32 AfMgr::getAfHwEnableByP1() {
  MINT32 isAfHwEnableByP1 = 0;

  if (m_i4DgbDisableAF || m_bIsSysDisableAF) {
    AFMGR_LOGW("[%s] disabled by ADB(%d) SYS(%d)", __FUNCTION__,
               m_i4DgbDisableAF, m_bIsSysDisableAF);
  } else {
    if (!s_pIAfCxU) {
      AFMGR_LOGD("%s IAfCxU::getInstance, dev(%d)", __FUNCTION__,
                 m_i4CurrSensorDev);
      s_pIAfCxU = IAfCxU::getInstance(m_i4CurrSensorDev, m_i4CurrSensorIdx);
    }

    //---- isAFSupport    ==> TRUE
    //---- FVoutputInFF   ==> TRUE
    //---- else           ==> FALSE
    if (s_pIAfCxU) {
      if (getAfSupport()) {
        // AF support ==> afo SHOULD be enabled
        isAfHwEnableByP1 = 1;
        m_i4IsEnableFVInFixedFocus = 0;
      } else {
        // AF not support ==> check if m_i4IsEnableFVInFixedFocus
        if (m_i4IsEnableFVInFixedFocus == -1) {
          // check once only
          m_i4IsEnableFVInFixedFocus = MFALSE;
          MINT32 type = PROPERTY_GET("vendor.debug.af_fv.switch", 0);
          if (m_i4IsEnableFVInFixedFocus == 0 && type == 1) {
            m_i4IsEnableFVInFixedFocus = 1;
          }
          if (m_i4IsEnableFVInFixedFocus == 1 && type == 2) {
            m_i4IsEnableFVInFixedFocus = 0;
          }
        }
        isAfHwEnableByP1 = m_i4IsEnableFVInFixedFocus;
      }
    }
  }
  return isAfHwEnableByP1;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MINT32 AfMgr::getMaxLensPos() {
  MINT32 maxLensPos = 0;
  /*
  if ( m_i4EnableAF && m_pMcuDrv)
  if ( m_i4EnableAF )
  {
      mcuMotorInfo MotorInfo;
      m_pMcuDrv->getMCUInfo( &MotorInfo);
      maxLensPos = (MINT32)MotorInfo.u4MacroPosition;
  }
  AFMGR_LOGD_IF( LEVEL_FLOW, "[%s] EnableAF(%d), MCU (%p), MaxLensPos(%d)",
  __FUNCTION__, m_i4EnableAF, (void*)m_pMcuDrv, maxLensPos);
  */
  return maxLensPos;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MINT32 AfMgr::getMinLensPos() {
  MINT32 minLensPos = 0;
  /*
  if ( m_i4EnableAF && m_pMcuDrv)
  if ( m_i4EnableAF )
  {
      mcuMotorInfo MotorInfo;
      m_pMcuDrv->getMCUInfo( &MotorInfo);
      minLensPos = (MINT32)MotorInfo.u4InfPosition;
  }
  AFMGR_LOGD_IF( LEVEL_FLOW, "[%s] EnableAF(%d), MCU (%p), MinLensPos(%d)",
  __FUNCTION__, m_i4EnableAF, (void*)m_pMcuDrv, minLensPos);
  */
  return minLensPos;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MUINT32 AfMgr::getSensorTemperature() {
  MUINT32 u4temperature = 0;
  // AFMGRTODO: sensor temp info
  /*
      if ( m_ptrIHalSensor)
      {
          MUINT64 timestamp0 = 0, timestamp1 = 0;
          MUINT32 timediff = 0;

          timestamp0 = getTimeStamp_us();
          m_ptrIHalSensor->sendCommand( m_i4CurrSensorDev,
     SENSOR_CMD_GET_TEMPERATURE_VALUE, (MINTPTR)& u4temperature, 0, 0);
          timestamp1 = getTimeStamp_us();

          timediff = (MUINT32)((timestamp1 - timestamp0) / 1000);

          if (timediff > 20)
          {
              AFMGR_LOGW( "[%s] Time duration of
     SENSOR_CMD_GET_TEMPERATURE_VALUE is over %d ms", __FUNCTION__, timediff);
          }
      }
      else
      {
          AFMGR_LOGE( "%s m_ptrIHalSensor is NULL", __FUNCTION__);
      }
  */
  return u4temperature;
}
MINT32 AfMgr::isFocusFinish() {
  MINT32 ret = 1;
  AFMGR_LOGD_IF(LEVEL_FLOW, "%s, m_eAFState=%d", __FUNCTION__, m_eAFState);
  if ((m_eAFState == E_AF_PASSIVE_SCAN) || (m_eAFState == E_AF_ACTIVE_SCAN)) {
    ret = 0;
  }
  return ret;
}
MINT32 AfMgr::isFocused() {
  MINT32 ret = 0;

  if ((m_eAFState == E_AF_PASSIVE_FOCUSED) ||
      (m_eAFState == E_AF_FOCUSED_LOCKED)) {
    ret = 1;
  }

  AFMGR_LOGD_IF(LEVEL_FLOW, "%s %d %d", __FUNCTION__, m_eAFState, ret);
  return ret;
}
MINT32 AfMgr::getLensState() {
  MINT32 ret = 0;

  // update Gyro info for Oneshot log
  if (1 == m_i4GyroStable_Cur && 0 == m_i4GyroStable_Pre) {
    if (1 == m_i4DbgOneShotLog) {
      AFMGR_LOGI(
          "#(%5d,%5d) Gyro is Stable for oneshot judgement, "
          "GyroValue %d",
          m_u4ReqMagicNum, m_u4StaMagicNum, m_i4GyroValue);
    }
  }

  if (m_i4GyroValue > GYRO_THRESHOLD &&
      m_sAFOutput->is_af_search == AF_SEARCH_TARGET_MOVE) {
    // FAKE STATIONARY : Phone Moving while TRACKING
    ret = 0;
    if (m_bForceCapture == 0) {
      AFMGR_LOGW("%s Phone Moving while TRACKING, ForceCapture: LensState = %d",
                 __FUNCTION__, ret);
    }
    m_bForceCapture = 1;
    m_i4ContinuePDMovingCount = 0;
  } else if (m_sAFOutput->is_af_search == AF_SEARCH_TARGET_MOVE) {
    MINT32 maxPdMovingCount = 20;
    if (m_sAFTuningSet.easytuning.data) {
      maxPdMovingCount = (m_sAFTuningSet.easytuning.data[6] > 6)
                             ? (m_sAFTuningSet.easytuning.data[6])
                             : maxPdMovingCount;
    }
    m_i4ContinuePDMovingCount +=
        (m_i4ContinuePDMovingCount < maxPdMovingCount) ? 1 : 0;
    if (m_i4ContinuePDMovingCount >= maxPdMovingCount) {
      // FAKE STATIONARY : Keep PDMoving with the stable phone for more than 6
      // frames
      ret = 0;
      if (m_bForceCapture == 0) {
        AFMGR_LOGW(
            "%s Keep PDMoving for more than %d frames, ForceCapture: LensState "
            "= %d",
            __FUNCTION__, maxPdMovingCount, ret);
      }
      m_bForceCapture = 1;
    } else {
      // MOVING : PDMoving
      ret = 1;
      m_bForceCapture = 0;
    }
  } else if (m_sAFOutput->is_af_search != AF_SEARCH_DONE) {
    // MOVING : FineSearch or ContrastAF
    ret = 1;
    m_i4ContinuePDMovingCount = 0;
    m_bForceCapture = 0;
  } else {
    // STATIONARY
    ret = 0;
    m_i4ContinuePDMovingCount = 0;
    m_bForceCapture = 0;
  }

  m_i4MvLensToPre = m_i4MvLensTo;

  // keep lens state STATIONARY when non-AF mode
  if ((m_eCurAFMode == E_AF_CONTROL_MODE_EDOF) ||
      (m_eCurAFMode == E_AF_CONTROL_MODE_OFF)) {
    ret = 0;
  }

  return ret;
}
MFLOAT AfMgr::getFocusDistance() {
  if (m_i4EnableAF <= 0) {
    AFMGR_LOGD_IF(LEVEL_FLOW, "cmd-%s no AF", __FUNCTION__);
    return 0.0;
  }

  MINT32 LensPos;
  if (m_eLIB3A_AFMode == AF_ALGO_MODE_MF) {
    /* In MF mode, algorithm will take some step to target position.
              So directly using MFpos instead of using m_sAFOutput.i4AFPos.*/
    LensPos = m_i4MFPos;

    // setFocusDistance followed by getFocusDistance in MFMode
    if (m_fMfFocusDistance != -1) {
      return m_fMfFocusDistance;
    }
  } else {
    if (NULL == m_sAFTuningSet.temp_err.data) {  // ptr null protection
      LensPos = m_sAFOutput->af_pos;
    } else if (m_sAFTuningSet.temp_err.data[0] == 1 &&
               m_sAFTuningSet.temp_err.data[1] == 2) {
      LensPos = m_sAFOutput->thermal_lens_pos;
    } else {
      LensPos = m_sAFOutput->af_pos;
    }
  }

  // Lens position is changed, calculating new focus distance :
  if (m_sFocusDis.i4LensPos != LensPos) {
    // data from OTP
    MFLOAT fDAC_Inf = (MFLOAT)m_i4InfPos;            // unit:DAC
    MFLOAT fDAC_Macro = (MFLOAT)m_i4MacroPos;        // unit:DAC
    MFLOAT fDistance_Inf = (MFLOAT)m_i4InfDist;      // unit:mm
    MFLOAT fDistance_Macro = (MFLOAT)m_i4MacroDist;  // unit:mm
    // current lensPos in DAC
    MFLOAT fCurLensPos = (MFLOAT)LensPos;

    // set fd_inf and fd_macro to default if there's no data in OTP
    if (fDistance_Inf <= fDistance_Macro) {
      fDistance_Inf = 5000;
      fDistance_Macro = 100;
    }
    // (Linear Interpolation) : distance_xxx_rev is linear to DAC
    if (fDistance_Inf == 0)
      fDistance_Inf = 5000;
    if (fDistance_Macro == 0)
      fDistance_Macro = 100;

    MFLOAT fDist_Inf_rev = 1000.0 / fDistance_Inf;
    MFLOAT fDist_Macro_rev = 1000.0 / fDistance_Macro;
    // DAC -> FocusDistance
    MFLOAT flimitLensPos = 0;
    if (fDist_Inf_rev - fDist_Macro_rev < 0)
      flimitLensPos = fDAC_Macro - fDist_Macro_rev * (fDAC_Inf - fDAC_Macro) /
                                       (fDist_Inf_rev - fDist_Macro_rev);
    if (fCurLensPos < flimitLensPos) {
      fCurLensPos = flimitLensPos;
    }

    MFLOAT fDist_rev = 0;
    if (fDAC_Inf - fDAC_Macro < 0)
      fDist_rev = fDist_Macro_rev + (fCurLensPos - fDAC_Macro) /
                                        (fDAC_Inf - fDAC_Macro) *
                                        (fDist_Inf_rev - fDist_Macro_rev);
    MFLOAT fDist_estimate = -1;
    if (fDist_rev > 0) {
      fDist_estimate = 100.0 / fDist_rev;
    } else {
      fDist_estimate = -1;
    }
    AFMGR_LOGD_IF(LEVEL_FLOW,
                  "cmd-%s Pos %d->%d, Dis %f->%f; fDist_Macro_rev %f, "
                  "fDist_Inf_rev %f, fDAC_Macro %f, fDAC_Inf %f, fDistance %f",
                  __FUNCTION__, m_sFocusDis.i4LensPos, LensPos,
                  m_sFocusDis.fDist, fDist_rev, fDist_Macro_rev, fDist_Inf_rev,
                  fDAC_Macro, fDAC_Inf, fDist_estimate);

    // record.
    m_sFocusDis.i4LensPos = LensPos;
    m_sFocusDis.fDist = fDist_rev;
  }

  return m_sFocusDis.fDist;
}
MVOID AfMgr::getFocusRange(MFLOAT* vnear, MFLOAT* vfar) {
  MINT32 i4tblLL;
  MINT32 fdacidx = 0;
  MINT32 i4ResultDist = 100;
  MINT32 i4ResultRange = 100;
  MINT32 i4ResultNear = 100;
  MINT32 i4ResultFar = 100;

  if (m_i4EnableAF <= 0) {
    AFMGR_LOGD_IF(LEVEL_FLOW, "no focus lens");
    *vnear = 1 / 0.6;
    *vfar = 1 / 3.0;
    return;
  }

  if (m_pAFParam == NULL)
    return;

  i4tblLL = m_pAFParam->i4TBLL;
  for (fdacidx = 0; fdacidx < i4tblLL; fdacidx++) {
    if (m_sAFOutput->af_pos > m_pAFParam->i4Dacv[fdacidx])
      break;
  }

  if (fdacidx == 0) {
    i4ResultDist = m_pAFParam->i4Dist[0];
  } else {
    i4ResultDist =
        (m_pAFParam->i4Dist[fdacidx] *
             (m_pAFParam->i4Dacv[fdacidx - 1] - m_sAFOutput->af_pos) +
         m_pAFParam->i4Dist[fdacidx - 1] *
             (m_sAFOutput->af_pos - m_pAFParam->i4Dacv[fdacidx])) /
        (m_pAFParam->i4Dacv[fdacidx - 1] - m_pAFParam->i4Dacv[fdacidx]);

    i4ResultRange =
        (m_pAFParam->i4FocusRange[fdacidx] *
             (m_pAFParam->i4Dacv[fdacidx - 1] - m_sAFOutput->af_pos) +
         m_pAFParam->i4FocusRange[fdacidx - 1] *
             (m_sAFOutput->af_pos - m_pAFParam->i4Dacv[fdacidx])) /
        (m_pAFParam->i4Dacv[fdacidx - 1] - m_pAFParam->i4Dacv[fdacidx]);
  }
  if (i4ResultDist <= 0)
    i4ResultDist = m_pAFParam->i4Dist[i4tblLL - 1];
  if (i4ResultRange <= 0)
    i4ResultRange = m_pAFParam->i4Dist[i4tblLL - 1];

  i4ResultNear = i4ResultDist - (i4ResultRange / 2);
  i4ResultFar = i4ResultDist + (i4ResultRange / 2);

  *vnear = 1000.0 / ((MFLOAT)i4ResultNear);
  *vfar = 1000.0 / ((MFLOAT)i4ResultFar);

  // AFMGR_LOGD("[getFocusRange] [%f, %f]", *vnear,*vfar);
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/*
bool AfMgr::sendAFNormalPipe( MINT32 cmd, MINTPTR arg1, MINTPTR arg2, MINTPTR
arg3)
{
    bool ret = MFALSE;

    INormalPipe* pPipe =
(INormalPipe*)INormalPipeUtils::get()->createDefaultNormalPipe( m_i4SensorIdx,
LOG_TAG);

    if ( pPipe == NULL)
    {
        AFMGR_LOGE( "Fail to create NormalPipe");
    }
    else
    {
        ret = pPipe->sendCommand( cmd, arg1, arg2, arg3);
        pPipe->destroyInstance( LOG_TAG);
    }

    return ret;
}
*/
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void AfMgr::loadOTP(const af_start_info_t& p_start_info) {
  AFMGR_LOGD_IF(LEVEL_FLOW, "OTP data, pos %d %d dist %d %d",
                p_start_info.otp_inf_pos, p_start_info.otp_mac_pos,
                p_start_info.otp_inf_distance, p_start_info.otp_mac_distance);

  af_OtpInfo AFOTPInfo;
  // temperature
  AFOTPInfo.af_infinite_calibration_temperature =
      p_start_info.otp_inf_temperature;
  AFOTPInfo.af_macro_calibration_temperature = p_start_info.otp_mac_temperature;
  AFOTPInfo.af_middle_calibration_temperature =
      p_start_info.otp_mid_temperature;
  // distance
  AFOTPInfo.af_infinite_pattern_distance = p_start_info.otp_inf_distance;
  AFOTPInfo.af_macro_pattern_distance = p_start_info.otp_mac_distance;
  // Middle pos
  AFOTPInfo.af_middle_calibration = p_start_info.otp_mid_pos;
  // Posture (not ready from OTP)
  AFOTPInfo.posture_af_infinite_calibration = p_start_info.otp_posture_inf_pos;
  AFOTPInfo.posture_af_infinite_calibration_temperature =
      p_start_info.otp_posture_inf_temperature;
  AFOTPInfo.posture_af_macro_calibration = p_start_info.otp_posture_mac_pos;
  AFOTPInfo.posture_af_macro_calibration_temperature =
      p_start_info.otp_posture_mac_temperature;

  // getFocalDistance need OTP calibration distance.
  // this value can be set in nvram temp_err[6~7] if OTP dont have the data.
  int32_t i4S2aAF_Dchkflag = 0;
  if (0 == p_start_info.otp_inf_distance) {
    if (m_sAFTuningSet.temp_err.data[6] < 300) {
      // [6] =OTP  infinite distance setting
      AFOTPInfo.af_infinite_pattern_distance = 5000;
      i4S2aAF_Dchkflag = 1;
    } else {
      AFOTPInfo.af_infinite_pattern_distance = m_sAFTuningSet.temp_err.data[6];
      i4S2aAF_Dchkflag |= 2;
    }
  }
  if (0 == p_start_info.otp_mac_distance) {
    if (m_sAFTuningSet.temp_err.data[7] == 0) {
      // [7] =OTP  macro distance setting
      AFOTPInfo.af_macro_pattern_distance = 80;
      i4S2aAF_Dchkflag |= 4;
    } else {
      AFOTPInfo.af_macro_pattern_distance = m_sAFTuningSet.temp_err.data[7];
      i4S2aAF_Dchkflag |= 8;
    }
  }
  m_i4InfDist = AFOTPInfo.af_infinite_pattern_distance;
  m_i4MacroDist = AFOTPInfo.af_macro_pattern_distance;
  m_i4MaxDac = (p_start_info.otp_dac_bitdepth > 0) ?
    ((1 << p_start_info.otp_dac_bitdepth)-1) : (1023);

  m_i4InfPos = p_start_info.otp_inf_pos;
  m_i4MacroPos = p_start_info.otp_mac_pos;
  m_i450cmPos = p_start_info.otp_50cm_pos;
  m_i4MiddlePos = p_start_info.otp_mid_pos;

  AFMGR_LOGD("inf/macro_AFOTP_temperature: %d %d\n",
             AFOTPInfo.af_infinite_calibration_temperature,
             AFOTPInfo.af_macro_calibration_temperature);
  AFMGR_LOGD("inf/macro_AFOTP_pattern_distance: %d %d\n",
             AFOTPInfo.af_infinite_pattern_distance,
             AFOTPInfo.af_macro_pattern_distance);
  AFMGR_LOGD("AFOTP_DataCheck: 0x%x, maxDAC %d (%d %d)\n",
    i4S2aAF_Dchkflag, m_i4MaxDac, m_i4InfPos, m_i4MacroPos);


  if (0 > m_i4InfPos || m_i4MacroPos > m_i4MaxDac ||
      m_i4MacroPos <= m_i4InfPos) {
    // data from otp is abnormal
    m_i4InfPos = 0;
    m_i4MacroPos = m_i4MaxDac;
    // warning issue
    AFMGR_LOGE(
        "Error!!! %s Dev(%d) cam_cal is abnormal, %d %d %d "
        "\nCRDISPATCH_KEY: AF_MGR_ASSERT",
        __FUNCTION__, m_i4CurrSensorDev, m_i4InfPos,
        m_i4MacroPos, m_i4MaxDac);
    // AEE_ASSERT_AF(dbgBuf);
  }
  if (0 <= m_i4InfPos && m_i4MacroPos <= m_i4MaxDac &&
      m_i4MacroPos > m_i4InfPos) {
    if (m_i4MiddlePos > m_i4InfPos && m_i4MiddlePos < m_i4MacroPos) {
      AFMGR_LOGD("Middle OTP cal:%d\n", m_i4MiddlePos);
    } else {  // Set Middle Pos by manually Setting when OTP calibration no data
              // for middle pos
      m_i4MiddlePos = m_i4InfPos + (m_i4MacroPos - m_i4InfPos) *
                                       m_sAFTuningSet.dual_af_coefs1.data[1] /
                                       100;
      AFMGR_LOGD("Middle OTP adjust:%d NVRAM:%d INF:%d Mac:%d\n", m_i4MiddlePos,
                 m_sAFTuningSet.dual_af_coefs1.data[1], m_i4InfPos,
                 m_i4MacroPos);
    }
  }
  AFMGR_LOGD_IF(
      LEVEL_CAT || (1),
      "[CAT][AF]af_dac_inf:%d af_dac_marco:%d af_dac_min:%d af_dac_max:%d "
      "af_distance_inf:%d af_distance_marco:%d",
      m_i4InfPos, m_i4MacroPos, m_i4InfPos, m_i4MacroPos, m_i4InfDist,
      m_i4MacroDist);

  //
  if (s_pIAfCxU) {
    s_pIAfCxU->updateAFOTPInfo(AFOTPInfo);
  }
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MVOID AfMgr::HybridAFPreprocessing() {
  char dbgBuf[DBG_MSG_BUF_SZ];

  if (LEVEL_FLOW) {
    if (snprintf(dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
             "#(%5d,%5d) %s Dev(%d) PDEn(%d) LaserEn(%d) FDDetect(%d): ",
             m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__, m_i4CurrSensorDev,
             m_bEnablePD, m_bLDAFEn, m_sAFOutput->fd_detect) < 0)
        AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
          __FUNCTION__);
  }

  /* do PD data preprocessing */
  if (m_bEnablePD) {
    MINT32 PDOut_numRes = m_sDoAFInput.afPdInfo.pd_block_info_num;
    MUINT16 pPDAF_DAC = 0;
    MUINT16 pPDAF_Conf = 0;

    if (LEVEL_FLOW) {
      if (snprintf(dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
               "[PD (DAC, CL)] org{ ") < 0)
          AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
          __FUNCTION__);
      for (MINT32 i = 0; i < PDOut_numRes; i++) {
        pPDAF_DAC = m_sDoAFInput.afPdInfo.target_dac[i];
        pPDAF_Conf = m_sDoAFInput.afPdInfo.confidence[i];
        if (snprintf(dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
                 "#%d(%d, %d) ", i, pPDAF_DAC, pPDAF_Conf) < 0)
            AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
            __FUNCTION__);
      }
      if (snprintf(dbgBuf + strlen(dbgBuf),
        sizeof(dbgBuf) - strlen(dbgBuf), "}, ") < 0)
          AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
          __FUNCTION__);
    }

    /*****************************  PD result preprocessing (start)
     * *****************************/
#if 0
        {
            // To Do :
            // customer can process PD result here for customization.
        }
#endif
    /*****************************  PD result preprocessing (end)
     * *****************************/

    if (LEVEL_FLOW) {
        if (snprintf(dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
               "new{ ") < 0)
          AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
          __FUNCTION__);
      for (MINT32 i = 0; i < PDOut_numRes; i++) {
        pPDAF_DAC = m_sDoAFInput.afPdInfo.target_dac[i];
        pPDAF_Conf = m_sDoAFInput.afPdInfo.confidence[i];
        if (snprintf(dbgBuf + strlen(dbgBuf),
            sizeof(dbgBuf) - strlen(dbgBuf),
                 "#%d(%d, %d) ", i, pPDAF_DAC, pPDAF_Conf) < 0)
            AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
            __FUNCTION__);
      }
      if (snprintf(dbgBuf + strlen(dbgBuf),
        sizeof(dbgBuf) - strlen(dbgBuf), "}, ") < 0)
        AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
          __FUNCTION__);
    }

    // LaunchCamTrigger
    if (m_i4LaunchCamTriggered == E_LAUNCH_AF_WAITING) {
      if (m_i4ValidPDFrameCount == -1 && PDOut_numRes > 0) {
        for (MINT32 i = 0; i < PDOut_numRes; i++) {
          pPDAF_Conf = m_sDoAFInput.afPdInfo.confidence[i];
          if (pPDAF_Conf > 0) {
            m_i4ValidPDFrameCount = m_u4ReqMagicNum;
            AFMGR_LOGD(
                "#(%5d,%5d) %s Dev(%d) LaunchCamTrigger VALID PD(%d) - BUT NOT "
                "TRIGGER YET",
                m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__,
                m_i4CurrSensorDev, m_i4ValidPDFrameCount);
            break;
          }
        }
      }

      if ((1 == m_i4IsLensInitDone) && (-1 != m_i4ValidPDFrameCount) &&
          m_u4ReqMagicNum >=
              (m_i4ValidPDFrameCount + m_i4ValidPDTriggerTimeout)) {
        // Valid PD and m_i4ValidPDTriggerTimeout(for waiting Face)
        m_i4LaunchCamTriggered = E_LAUNCH_AF_TRIGGERED;
        AFMGR_LOGD_IF(
            LEVEL_FLOW,
            "#(%5d,%5d) %s Dev(%d) LaunchCamTrigger VALID PD(%d + %d) - "
            "UnlockAlgo + TRIGGERAF lib_afmode(%d)",
            m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__, m_i4CurrSensorDev,
            m_i4ValidPDFrameCount, m_i4ValidPDTriggerTimeout, m_eLIB3A_AFMode);
        UnlockAlgo();
        triggerAF(AF_MGR_CALLER);
        m_i4IsLockForLaunchCamTrigger = 0;
      }
    }
  } else {
    // To set the target to make sure the ROI always be drawn with Contrast AF.
    m_sCallbackInfo.CompSet_PDCL.Target = 101;  // value > target ==> no draw
  }

  /* do laser data preprocessing */
  if (m_bLDAFEn == MTRUE) {
    /*****************************  Laser result preprocessing (start)
     * *****************************/
    {
      if (m_sAFInput->laser_dist < 70) {
        m_sAFInput->laser_confidence = 20;
      }
      if (1 == m_sAFOutput->fd_detect) {
        m_sAFInput->laser_confidence = 0;
        m_sAFInput->laser_dac = 0;
      }
    }
    /*****************************  Laser result preprocessing (end)
     * *****************************/
  }

  AFMGR_LOGD_IF(LEVEL_FLOW, "%s", dbgBuf);
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MUINT32 AfMgr::GetHybridAFMode() {
  MUINT32 HybridAFMode = 0;

  // Depth AF
  if ((m_sDAF_TBL.is_daf_run & E_DAF_RUN_DEPTH_ENGINE) &&
      (m_bSDAFEn == MTRUE)) {
    HybridAFMode |= 1;
  }

  // PDAF
  if (m_bEnablePD) {
    HybridAFMode |= 2;  // 2'b 0010
  }

  // Laser AF
  if (m_bLDAFEn == MTRUE) {
    HybridAFMode |= 4;
  }

  AFMGR_LOGD_IF(LEVEL_VERBOSE, "%s:(0x%x)", __FUNCTION__, HybridAFMode);

  return HybridAFMode;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MVOID AfMgr::PrintHWRegSetting(af_Config& sAFHWCfg __unused) {}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
af_Area& AfMgr::SelROIToFocusing(af_HandleOutputV2& sInAFInfo) {
  if ((m_i4IsSelHWROI_PreState != m_i4IsSelHWROI_CurState &&
       m_i4IsSelHWROI_CurState == MTRUE) ||
      (m_bLatchROI == MTRUE) || (LEVEL_FLOW)) {
    AFMGR_LOGD(
        "#(%5d,%5d) %s Dev(%d) latch(%d) type(%d) sel(%d) issel(%d) "
        "ROI(X,Y,W,H) : Center(%d, %d, %d, %d), Continue(%d, %d, %d, %d), ",
        m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__, m_i4CurrSensorDev,
        m_bLatchROI, m_sArea_TypeSel, sInAFInfo.roi_sel,
        m_i4IsSelHWROI_CurState, m_sArea_Center.x, m_sArea_Center.y,
        m_sArea_Center.width, m_sArea_Center.height, m_sArea_Continue.x,
        m_sArea_Continue.y, m_sArea_Continue.width, m_sArea_Continue.height);
    AFMGR_LOGD(
        "#(%5d,%5d) %s, "
        "AP(%d, %d, %d, %d), SBJ(%d, %d, %d, %d), FD(%d, %d, %d, %d), "
        "HW(%d, %d, %d, %d)",
        m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__, m_sArea_APCmd.x,
        m_sArea_APCmd.y, m_sArea_APCmd.width, m_sArea_APCmd.height,
        m_sArea_SBJ.x, m_sArea_SBJ.y, m_sArea_SBJ.width, m_sArea_SBJ.height,
        m_sArea_FD.x, m_sArea_FD.y, m_sArea_FD.width, m_sArea_FD.height,
        m_sArea_HW.x, m_sArea_HW.y, m_sArea_HW.width, m_sArea_HW.height);
  }

  if (m_bLatchROI == MTRUE) {
    /* Got changing ROI command from host. Should be
                               trigger searching.*/
    /**
     *   force using the new ROI which is sent from host, and do one time
     * searching :
     *   @AF_ALGO_MODE_AFS -> wiait autofocus command.
     *   @AF_ALGO_MODE_AFC_VIDEO, AF_ALGO_MODE_AFC ->  focuse to trigger
     * searching by switching af mode to auto mode in AF HAL.
     */
    m_sArea_Focusing = m_sArea_APCmd;
    m_sArea_TypeSel = AF_ROI_SEL_AP;

    AFMGR_LOGD("#(%5d,%5d) %s [CMD] %d (X,Y,W,H)=(%d, %d, %d, %d)",
               m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__, m_sArea_TypeSel,
               m_sArea_Focusing.x, m_sArea_Focusing.y, m_sArea_Focusing.width,
               m_sArea_Focusing.height);

    // used to control select AF ROI at AFS mode.
  } else if (sInAFInfo.roi_sel == AF_ROI_SEL_NONE) {
    /**
     *  Do nothing
     *  This case is just happened after af is inited.
     *  Wait algo to check using FD or center ROI to do focusing.
     *  Should get i4IsMonitorFV==TRUE. i4IsMonitorFV will be FALSE when ROI is
     * selected.
     */
  } else if (m_i4IsSelHWROI_CurState == MTRUE) {
    /* Without got changing ROI command from host, and need to
                       do searching*/
    switch (sInAFInfo.roi_sel) {
      case AF_ROI_SEL_NONE:
        // This case cannot be happened.
        break;
      case AF_ROI_SEL_AP:
        // This case cannot be happened.
        m_sArea_Focusing = m_sArea_APCmd;
        break;
      case AF_ROI_SEL_OT:
        m_sArea_Focusing = m_sArea_APCheck = m_sArea_APCmd = m_sArea_SBJ;
        break;
      case AF_ROI_SEL_FD:
        m_sArea_Focusing = m_sArea_APCheck = m_sArea_APCmd = m_sArea_FD;
        break;
      case AF_ROI_SEL_CENTER:  // // 6s_NEW, TODO: rename as Continue
      case AF_ROI_SEL_DEFAULT:
      default:
        m_sArea_Focusing = m_sArea_APCheck = m_sArea_APCmd = m_sArea_Center;
        // m_sArea_Focusing = m_sArea_APCmd = m_sArea_Continue;    // 6s_NEW,
        // TODO(reset AP ROI)
        break;
    }
    m_sArea_TypeSel = sInAFInfo.roi_sel;

    AFMGR_LOGD_IF(LEVEL_FLOW,
                  "#(%5d,%5d) %s [SEL] %d (X,Y,W,H)=(%d, %d, %d, %d)",
                  m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__,
                  m_sArea_TypeSel, m_sArea_Focusing.x, m_sArea_Focusing.y,
                  m_sArea_Focusing.width, m_sArea_Focusing.height);
  }

  return m_sArea_Focusing;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MUINT64 AfMgr::getTimeStamp_us() {
  struct timespec t;

  t.tv_sec = t.tv_nsec = 0;
  clock_gettime(CLOCK_MONOTONIC, &t);

  MINT64 timestamp = ((t.tv_sec) * 1000000000LL + t.tv_nsec) / 1000;
  return timestamp;  // from nano to us
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT AfMgr::WDBGInfo(MUINT32 i4InTag,
                        MUINT32 i4InVal,
                        MUINT32 i4InLineKeep) {
  MRESULT ret = E_3A_ERR;

  if (m_i4MgrExifSz < MGR_EXIF_SIZE) {
    m_sMgrExif[m_i4MgrExifSz].u4FieldID =
        AAATAG(AAA_DEBUG_AF_MODULE_ID, i4InTag, i4InLineKeep);
    m_sMgrExif[m_i4MgrExifSz].u4FieldValue = i4InVal;
    m_i4MgrExifSz++;
    ret = S_3A_OK;
  }
  return ret;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT AfMgr::WDBGCapInfo(MUINT32 i4InTag,
                           MUINT32 i4InVal,
                           MUINT32 i4InLineKeep) {
  MRESULT ret = E_3A_ERR;

  if (m_i4MgrCapExifSz < MGR_CAPTURE_EXIF_SIZE) {
    m_sMgrCapExif[m_i4MgrCapExifSz].u4FieldID =
        AAATAG(AAA_DEBUG_AF_MODULE_ID, i4InTag, i4InLineKeep);
    m_sMgrCapExif[m_i4MgrCapExifSz].u4FieldValue = i4InVal;
    m_i4MgrCapExifSz++;
    ret = S_3A_OK;
  }
  return ret;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT AfMgr::SetMgrDbgInfo() {
  MRESULT ret = E_3A_ERR;

  AFMGR_LOGD_IF(LEVEL_FLOW, "%s", __FUNCTION__);

  ret = CleanMgrDbgInfo();
  if (ret == S_3A_OK) {
    ret = WDBGInfo(MGR_TG_W, m_i4TGSzW, 0);
    ret = WDBGInfo(MGR_TG_H, m_i4TGSzH, 1);
    ret = WDBGInfo(MGR_BIN_W, m_i4BINSzW, 0);
    ret = WDBGInfo(MGR_BIN_H, m_i4BINSzH, 1);
    ret = WDBGInfo(MGR_CROP_WIN_X, m_sCropRegionInfo.x, 0);
    ret = WDBGInfo(MGR_CROP_WIN_Y, m_sCropRegionInfo.y, 1);
    ret = WDBGInfo(MGR_CROP_WIN_W, m_sCropRegionInfo.width, 1);
    ret = WDBGInfo(MGR_CROP_WIN_H, m_sCropRegionInfo.height, 1);
    ret = WDBGInfo(MGR_FOCUSING_WIN_X, m_sArea_Focusing.x, 0);
    ret = WDBGInfo(MGR_FOCUSING_WIN_Y, m_sArea_Focusing.y, 1);
    ret = WDBGInfo(MGR_FOCUSING_WIN_W, m_sArea_Focusing.width, 1);
    ret = WDBGInfo(MGR_FOCUSING_WIN_H, m_sArea_Focusing.height, 1);
    if (AF_ROI_SEL_OT == m_sAFOutput->roi_sel) {
      ret = WDBGInfo(MGR_OTFD_WIN_X, m_sArea_SBJ.x, 0);
      ret = WDBGInfo(MGR_OTFD_WIN_Y, m_sArea_SBJ.y, 1);
      ret = WDBGInfo(MGR_OTFD_WIN_W, m_sArea_SBJ.width, 1);
      ret = WDBGInfo(MGR_OTFD_WIN_H, m_sArea_SBJ.height, 1);
    } else {
      ret = WDBGInfo(MGR_OTFD_WIN_X, m_sArea_FD.x, 0);
      ret = WDBGInfo(MGR_OTFD_WIN_Y, m_sArea_FD.y, 1);
      ret = WDBGInfo(MGR_OTFD_WIN_W, m_sArea_FD.width, 1);
      ret = WDBGInfo(MGR_OTFD_WIN_H, m_sArea_FD.height, 1);
    }
    ret = WDBGInfo(MGR_CENTER_WIN_X, m_sArea_Center.x, 0);
    ret = WDBGInfo(MGR_CENTER_WIN_Y, m_sArea_Center.y, 1);
    ret = WDBGInfo(MGR_CENTER_WIN_W, m_sArea_Center.width, 1);
    ret = WDBGInfo(MGR_CENTER_WIN_H, m_sArea_Center.height, 1);
    ret = WDBGInfo(MGR_CMD_WIN_X, m_sArea_APCmd.x, 0);
    ret = WDBGInfo(MGR_CMD_WIN_Y, m_sArea_APCmd.y, 1);
    ret = WDBGInfo(MGR_CMD_WIN_W, m_sArea_APCmd.width, 1);
    ret = WDBGInfo(MGR_CMD_WIN_H, m_sArea_APCmd.height, 1);

    // ret = WDBGInfo( MGR_LASER_VAL, m_sAFInput->laser_info.i4CurPosDist, 0);
    // ret = WDBGInfo( MGR_FOCUSING_POS, m_sFocusDis.i4LensPos, 0);
    // ret = WDBGInfo( MGR_FOCUSING_DST, (MINT32)m_sFocusDis.fDist, 0);
  }

  return ret;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT AfMgr::SetMgrCapDbgInfo() {
  MRESULT ret = E_3A_ERR;

  AFMGR_LOGD_IF(LEVEL_VERBOSE, "%s", __FUNCTION__);

  ret = CleanMgrCapDbgInfo();

  if (ret == S_3A_OK) {
    std::lock_guard<std::mutex> lock(m_GyroLock);
    ret = WDBGCapInfo(MGR_TS, m_u4StaMagicNum,
                      0);  // current frameNumber for capturing
    ret = WDBGCapInfo(MGR_CURRENT_POS, m_sCurLensInfo.current_pos, 1);
    /*
    for (auto it = m_gyroValueQueue.begin(); it != m_gyroValueQueue.end();
         ++it) {
      if (it == m_gyroValueQueue.begin()) {
        ret = WDBGCapInfo(MGR_GYRO_SENSOR_X, *it, 0);
      } else {
        ret = WDBGCapInfo(MGR_GYRO_SENSOR_X, *it, 1);
      }
    }
    */
  }

  return ret;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT AfMgr::CleanMgrDbgInfo() {
  AFMGR_LOGD_IF(LEVEL_VERBOSE, "%s", __FUNCTION__);
  memset(&m_sMgrExif[0], 0, sizeof(AF_AAA_DEBUG_TAG_T) * MGR_EXIF_SIZE);
  m_i4MgrExifSz = 0;
  return S_3A_OK;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT AfMgr::CleanMgrCapDbgInfo() {
  AFMGR_LOGD_IF(LEVEL_VERBOSE, "%s", __FUNCTION__);
  memset(&m_sMgrCapExif[0], 0,
         sizeof(AF_AAA_DEBUG_TAG_T) * MGR_CAPTURE_EXIF_SIZE);
  m_i4MgrCapExifSz = 0;
  return S_3A_OK;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT AfMgr::GetMgrDbgInfo(AF_DEBUG_INFO_T& sOutMgrDebugInfo) {
  MRESULT ret = E_3A_ERR;

  /* Store current status to EXIF*/
  SetMgrCapDbgInfo();

  /* Output */
  MUINT32 idx = AF_DEBUG_TAG_SIZE;
  for (MUINT32 i = 0; i < AF_DEBUG_TAG_SIZE; i++) {
    if (sOutMgrDebugInfo.Tag[i].u4FieldID == 0) {
      idx = i;
      break;
    }
  }

  AFMGR_LOGD_IF(LEVEL_VERBOSE, "%s %d %d %d %d %d %d", __FUNCTION__,
                AF_DEBUG_TAG_SIZE, idx, MGR_EXIF_SIZE, m_i4MgrExifSz,
                MGR_CAPTURE_EXIF_SIZE, m_i4MgrCapExifSz);

  // MgrDbgExif
  if ((idx < AF_DEBUG_TAG_SIZE) &&
      ((AF_DEBUG_TAG_SIZE - idx) >= m_i4MgrExifSz) && (0 < m_i4MgrExifSz) &&
      (m_i4MgrExifSz <= MGR_EXIF_SIZE)) {
    memcpy(&sOutMgrDebugInfo.Tag[idx], &m_sMgrExif[0],
           sizeof(AF_AAA_DEBUG_TAG_T) * m_i4MgrExifSz);
    ret = S_3A_OK;
    idx += m_i4MgrExifSz;
  }
  // MgrCapExif : Gyro & lensPos @ Cap
  if ((idx < AF_DEBUG_TAG_SIZE) &&
      (AF_DEBUG_TAG_SIZE - idx) >= m_i4MgrCapExifSz && (0 < m_i4MgrCapExifSz) &&
      (m_i4MgrCapExifSz <= MGR_CAPTURE_EXIF_SIZE)) {
    memcpy(&sOutMgrDebugInfo.Tag[idx], &m_sMgrCapExif[0],
           sizeof(AF_AAA_DEBUG_TAG_T) * m_i4MgrCapExifSz);
    ret = S_3A_OK;
    idx += m_i4MgrCapExifSz;
  }

  return ret;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT AfMgr::GetDebugExif(AF_DEBUG_INFO_T& rAFDebugInfo) {
  // Mutex::Autolock lock(m_DataLock);

  MRESULT ret = E_3A_ERR;

  // FUNC_START_DEV(LEVEL_VERBOSE)

  // reset.
  memset(&rAFDebugInfo, 0, sizeof(AF_DEBUG_INFO_T));

  /* Do not modify following oder: */

  // 1. Hybrid AF library
  if (s_pIAfCxU)
    s_pIAfCxU->getDebugInfo(rAFDebugInfo);

  // 2. PD Exif
  if (m_bEnablePD) {
    uint32_t idx = AF_DEBUG_TAG_SIZE;
    uint32_t i;
    for (i = 0; i < AF_DEBUG_TAG_SIZE; i++) {
      if (rAFDebugInfo.Tag[i].u4FieldID == 0) {
        idx = i;
        break;
      }
    }
    for (i = 0; (i < AF_DEBUG_TAG_SIZE) && (idx < AF_DEBUG_TAG_SIZE); i++) {
      if (m_sPDExifDebugInfo.Tag[i].u4FieldID == 0) {
        break;
      } else {
        rAFDebugInfo.Tag[idx] = m_sPDExifDebugInfo.Tag[i];
        idx++;
      }
    }
  }

  // 3. af mgr
  ret = GetMgrDbgInfo(rAFDebugInfo);
  return ret;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
E_AF_STATE_T AfMgr::UpdateStateMFMode(E_AF_STATE_T& eInCurSate,
                                      AF_EVENT_T& sInEvent) {
  E_AF_STATE_T NewState = E_AF_INACTIVE;
  switch (sInEvent) {
    case EVENT_CMD_CHANGE_MODE:
      m_i4IsDirectTrig = 0;
      m_bNeedCheckSendCallback = MFALSE;
      NewState = E_AF_INACTIVE;
      m_i4TAFStatus = TAF_STATUS_RESET;
      // LaunchCamTrigger get disable in afmodes except ContinuousMode
      if (m_i4LaunchCamTriggered == E_LAUNCH_AF_WAITING) {
        UnlockAlgo();
      }
      m_i4LaunchCamTriggered = E_LAUNCH_AF_DONE;
      m_i4AEStableFrameCount = -1;
      m_i4ValidPDFrameCount = -1;
      // Reseting the para to preventing undesired isAFSearch change.
      m_i4IsAFSearch_PreState = m_i4IsAFSearch_CurState = AF_SEARCH_DONE;
      break;
    case EVENT_CMD_AUTOFOCUS:
    case EVENT_CMD_TRIGGERAF_WITH_AE_STBL:
      NewState = eInCurSate;
      m_sDoAFInput.algoCommand.bTrigger = MTRUE;
      break;
    case EVENT_SET_WAIT_FORCE_TRIGGER:
    case EVENT_CANCEL_WAIT_FORCE_TRIGGER:
      NewState = eInCurSate;
      break;
    case EVENT_CMD_AUTOFOCUS_CANCEL:
    case EVENT_CMD_SET_AF_REGION:
    case EVENT_CMD_STOP:
    case EVENT_SEARCHING_START:
    case EVENT_SEARCHING_END:
    case EVENT_AE_IS_STABLE:
    default:
      m_sCallbackInfo.isAfterAutoMode = 0;
      NewState = E_AF_INACTIVE;
      break;
  }

  if (sInEvent == EVENT_CMD_AUTOFOCUS_CANCEL) {
    // Reseting the para to preventing undesired isAFSearch change.
    m_i4IsAFSearch_PreState = m_i4IsAFSearch_CurState = AF_SEARCH_DONE;
  }
  return NewState;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
E_AF_STATE_T AfMgr::UpdateStateOFFMode(E_AF_STATE_T& eInCurSate,
                                       AF_EVENT_T& sInEvent) {
  E_AF_STATE_T NewState = E_AF_INACTIVE;
  switch (sInEvent) {
    case EVENT_CMD_CHANGE_MODE:
      NewState = E_AF_INACTIVE;
      m_i4TAFStatus = TAF_STATUS_RESET;
      m_bNeedCheckSendCallback = MFALSE;
      m_i4IsDirectTrig = 0;
      // LaunchCamTrigger get disable in afmodes except ContinuousMode
      if (m_i4LaunchCamTriggered == E_LAUNCH_AF_WAITING) {
        UnlockAlgo();
      }
      m_i4LaunchCamTriggered = E_LAUNCH_AF_DONE;
      m_i4AEStableFrameCount = -1;
      m_i4ValidPDFrameCount = -1;
      // Reseting the para to preventing undesired isAFSearch change.
      m_i4IsAFSearch_PreState = m_i4IsAFSearch_CurState = AF_SEARCH_DONE;
      break;
    case EVENT_CMD_AUTOFOCUS:
    case EVENT_CMD_TRIGGERAF_WITH_AE_STBL:
      NewState = eInCurSate;
      m_sDoAFInput.algoCommand.bTrigger = MTRUE;
      break;
    case EVENT_SET_WAIT_FORCE_TRIGGER:
    case EVENT_CANCEL_WAIT_FORCE_TRIGGER:
      NewState = eInCurSate;
      break;
    case EVENT_CMD_AUTOFOCUS_CANCEL:
    case EVENT_CMD_SET_AF_REGION:
    case EVENT_CMD_STOP:
    case EVENT_SEARCHING_START:
    case EVENT_SEARCHING_END:
    case EVENT_AE_IS_STABLE:
    default:
      m_sCallbackInfo.isAfterAutoMode = 0;
      NewState = E_AF_INACTIVE;
      break;
  }

  if (sInEvent == EVENT_CMD_AUTOFOCUS_CANCEL) {
    // Reseting the para to preventing undesired isAFSearch change.
    m_i4IsAFSearch_PreState = m_i4IsAFSearch_CurState = AF_SEARCH_DONE;
  }
  return NewState;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
E_AF_STATE_T AfMgr::UpdateStateContinuousMode(E_AF_STATE_T& eInCurSate,
                                              AF_EVENT_T& sInEvent) {
  E_AF_STATE_T NewState = E_AF_INACTIVE;
  switch (sInEvent) {
    case EVENT_CMD_CHANGE_MODE:
      /**
       *  For normal continuous AF flow, AF will do lock once got autofocus
       * command from host. Reset flags.
       */
      m_bIsAutofocusCmdHold = m_bLock = m_bNeedLock = MFALSE;

      /**
       *  For normal TAF flow, AF HAL got both auto mode and AF region
       * information. Setting m_bForceTrigger and m_bLatchROI as MFALSE here to
       * wait trigger searching(change ROI only).
       */
      m_bLatchROI = m_bForceTrigger = m_bTriggerCmdVlid = m_bWaitForceTrigger =
          MFALSE;

      m_bNeedCheckSendCallback = MTRUE;
      m_i4IsDirectTrig = 0;

      // Reseting the para to preventing undesired isAFSearch change.
      m_i4IsAFSearch_PreState = m_i4IsAFSearch_CurState = AF_SEARCH_DONE;

      if (eInCurSate == E_AF_INACTIVE ||
          m_i4LaunchCamTriggered != E_LAUNCH_AF_DONE) {
        // To prevent fail because of the wrong af state while switching mode
        // w/o trigger (original: E_AF_INACTIVE)
        NewState = (m_i4SyncAFsetFocused) ? (E_AF_PASSIVE_FOCUSED)
                                          : (E_AF_PASSIVE_UNFOCUSED);

        if (m_i4TAFStatus == TAF_STATUS_RECEIVE_CANCELAUTOFOCUS) {
          AFMGR_LOGD_IF(LEVEL_FLOW, "Don't do AF searching after TAF");
        } else {
          AFMGR_LOGD_IF(
              LEVEL_FLOW,
              "[%s] LaunchCamTrigger, LockAlgo for waiting (AEStable or "
              "PDValid) + FDinfo",
              __FUNCTION__);
          m_bForceTrigger = m_bTriggerCmdVlid = MTRUE;
          // LaunchCamTrigger get enabled while force trigger searching
          m_i4LaunchCamTriggered = E_LAUNCH_AF_WAITING;
          m_i4AEStableFrameCount = -1;
          m_i4ValidPDFrameCount = -1;
          LockAlgo();  // to stop continuous af triggered by algo while
                       // launching camera
          m_i4IsLockForLaunchCamTrigger = 1;
        }
      } else if (eInCurSate == E_AF_ACTIVE_SCAN) {
        NewState = E_AF_PASSIVE_UNFOCUSED;
      } else if (eInCurSate == E_AF_FOCUSED_LOCKED) {
        NewState = E_AF_PASSIVE_FOCUSED;
      } else if (eInCurSate == E_AF_NOT_FOCUSED_LOCKED) {
        NewState = E_AF_PASSIVE_UNFOCUSED;
      } else {
        NewState = eInCurSate;
      }

      m_i4TAFStatus = TAF_STATUS_RESET;
      break;

    case EVENT_CMD_AUTOFOCUS:
      // Have recieved Autofocus()
      m_bIsAutofocusCmdHold = MTRUE;

      if (m_bForceTrigger == MTRUE) {
        // force to trigger searching when changing ROI at continuous mode.
        NewState = E_AF_PASSIVE_SCAN;
        AFMGR_LOGD_IF(LEVEL_FLOW,
                      "Wait force trigger and lock until searching done");
        m_bNeedLock = MTRUE;
      } else {
        if (eInCurSate == E_AF_INACTIVE) {
          NewState = E_AF_NOT_FOCUSED_LOCKED;
        } else if (eInCurSate == E_AF_PASSIVE_SCAN) {
          if (m_eCurAFMode == E_AF_CONTROL_MODE_CONTINUOUS_PICTURE) {
            /**
             * During continuous-picture mode :
             * Eventual transition once the focus is good.
             * If autofocus(AF_TRIGGER) command is sent during searching, AF
             * will be locked once searching done.
             */
            NewState = eInCurSate;
          } else {
            /**
             * During continuous-video mode :
             * Immediate transition to lock state
             */
            NewState = E_AF_NOT_FOCUSED_LOCKED;
          }
        } else if (eInCurSate == E_AF_PASSIVE_FOCUSED) {
          NewState = E_AF_FOCUSED_LOCKED;
        } else if (eInCurSate == E_AF_PASSIVE_UNFOCUSED) {
          NewState = E_AF_NOT_FOCUSED_LOCKED;
        } else if (eInCurSate == E_AF_FOCUSED_LOCKED) {
          NewState = E_AF_FOCUSED_LOCKED;
        } else if (eInCurSate == E_AF_NOT_FOCUSED_LOCKED) {
          NewState = E_AF_NOT_FOCUSED_LOCKED;
        } else {
          NewState = eInCurSate; /*Should not be happened*/
        }

        if (m_eEvent & EVENT_CMD_CHANGE_MODE) {
          NewState = E_AF_PASSIVE_SCAN;
          AFMGR_LOGD_IF(
              LEVEL_FLOW,
              "Got changing mode and AF_TRIGGER at same time, force trigger "
              "searching");
          m_sDoAFInput.algoCommand.bCancel = MTRUE;
          m_sDoAFInput.algoCommand.bTrigger = MTRUE;
        }

        if (NewState != E_AF_PASSIVE_SCAN) {
          LockAlgo();

          // Clear recieved Autofocus()
          m_bIsAutofocusCmdHold = MFALSE;
        } else {
          // It will change AF state
          AFMGR_LOGD_IF(LEVEL_FLOW, "LockAF until searching done");
          m_bNeedLock = MTRUE;
        }
      }
      break;

    case EVENT_AE_IS_STABLE:
      /*
          if (NO_TRIGGER_CMD) keep previous AF state.  -> NO_TRIGGER_CMD =
         !(TRIGGER_CMD) else                trigger AF
      */
      if (!((m_bForceTrigger == MTRUE && m_bTriggerCmdVlid == MTRUE) &&
            m_bWaitForceTrigger == MFALSE)) {
        NewState = eInCurSate;
        break;
      } else {
        // LaunchCamTrigger
        if (m_i4LaunchCamTriggered == E_LAUNCH_AF_WAITING) {
          if (m_i4AEStableFrameCount == -1) {
            m_i4AEStableFrameCount = m_u4ReqMagicNum;
            AFMGR_LOGD_IF(
                LEVEL_FLOW,
                "#(%5d,%5d) %s Dev(%d) LaunchCamTrigger EVENT_AE_IS_STABLE(%d) "
                "- BUT NOT TRIGGER YET",
                m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__,
                m_i4CurrSensorDev, m_i4AEStableFrameCount);
          }

          if ((1 == m_i4IsLensInitDone) && (-1 != m_i4AEStableFrameCount) &&
              m_u4ReqMagicNum >= (MUINT32)(m_i4AEStableFrameCount +
                                           m_i4AEStableTriggerTimeout)) {
            // AE stable and AEStableTimeout(for waiting Face)
            m_i4LaunchCamTriggered = E_LAUNCH_AF_TRIGGERED;
            AFMGR_LOGD_IF(
                LEVEL_FLOW,
                "#(%5d,%5d) %s Dev(%d) LaunchCamTrigger EVENT_AE_IS_STABLE(%d "
                "+ %d) - UnlockAlgo + TRIGGERAF lib_afmode(%d)",
                m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__,
                m_i4CurrSensorDev, m_i4AEStableFrameCount,
                m_i4AEStableTriggerTimeout, m_eLIB3A_AFMode);
            UnlockAlgo();
            m_i4IsLockForLaunchCamTrigger = 0;
            // no break : Intentionally fall through to triggerAF
          } else {
            NewState = eInCurSate;
            break;  // AE stable but not timeout yet ==> skip triggerAF
          }
        } else {
          NewState = eInCurSate;
          break;  // no break : Intentionally fall through to triggerAF
        }
      }
    case EVENT_CMD_TRIGGERAF_WITH_AE_STBL:
      if (m_bForceTrigger == MTRUE && m_bTriggerCmdVlid == MTRUE) {
        // 1031_NEW
        if (m_bWaitForceTrigger) {
          // force to trigger searching when changing ROI at continuous mode.
          NewState = E_AF_PASSIVE_SCAN;
          AFMGR_LOGD_IF(LEVEL_FLOW, "trigger_with_ae_stb AF state %d -> %d",
                        eInCurSate, NewState);
          m_bNeedLock = MTRUE;
        } else {
          NewState = eInCurSate;
        }

        m_bTriggerCmdVlid = MFALSE;
        // force to trigger searching when changing ROI at continuous mode.
        AFMGR_LOGD_IF(LEVEL_FLOW,
                      "Force trigger searching [NeedLock(%d) LatchROI(%d) "
                      "isAFSearch(%d)]",
                      m_bNeedLock, m_bLatchROI, m_i4IsAFSearch_CurState);
        // Cancel + Trigger at the same frame ==> Cancel followed by Trigger for
        // re-triggering AF for precapture
        m_sDoAFInput.algoCommand.bCancel = MTRUE;
        m_sDoAFInput.algoCommand.bTrigger = MTRUE;
        /* HAL trigger AF during seraching without callback */
        m_i4IsAFSearch_PreState = m_i4IsAFSearch_CurState = AF_SEARCH_DONE;
      } else {
        NewState = eInCurSate;
      }
      break;

    case EVENT_CMD_AUTOFOCUS_CANCEL:
      // To cancel launchCamTrigger if it does not done yet
      m_bForceTrigger = m_bTriggerCmdVlid = MFALSE;
      // LaunchCamTrigger get disable in afmodes except ContinuousMode
      if (m_i4LaunchCamTriggered == E_LAUNCH_AF_WAITING) {
        UnlockAlgo();
      }
      m_i4LaunchCamTriggered = E_LAUNCH_AF_DONE;
      m_i4AEStableFrameCount = -1;
      m_i4ValidPDFrameCount = -1;
      // Reseting the para to preventing undesired isAFSearch change.
      m_i4IsAFSearch_PreState = m_i4IsAFSearch_CurState = AF_SEARCH_DONE;
      //
      if (eInCurSate == E_AF_FOCUSED_LOCKED) {
        NewState = E_AF_PASSIVE_FOCUSED;
        UnlockAlgo();
      } else if (eInCurSate == E_AF_NOT_FOCUSED_LOCKED) {
        NewState = E_AF_PASSIVE_UNFOCUSED;
        UnlockAlgo();
      } else if (eInCurSate == E_AF_PASSIVE_SCAN) {
        NewState = E_AF_INACTIVE;
        AFMGR_LOGD_IF(LEVEL_FLOW, "Abort search");
        m_sDoAFInput.algoCommand.bCancel = MTRUE;
      } else {
        NewState = eInCurSate;
      }
      m_bIsAutofocusCmdHold = m_bNeedLock = MFALSE;
      // Reseting the para to preventing undesired isAFSearch change.
      m_i4IsAFSearch_PreState = m_i4IsAFSearch_CurState = AF_SEARCH_DONE;
      break;

    case EVENT_CMD_SET_AF_REGION:
      if (eInCurSate == E_AF_PASSIVE_SCAN) {
        NewState = E_AF_PASSIVE_UNFOCUSED;
        m_sDoAFInput.algoCommand.bCancel = MTRUE;
      } else {
        NewState = eInCurSate;
      }

      if (eInCurSate != E_AF_FOCUSED_LOCKED &&
          eInCurSate != E_AF_NOT_FOCUSED_LOCKED) {
        /**
         *  For normal TAF flow, AF HAL got both auto mode and AF region
         * information. So both m_bForceTrigger and m_bLatchROI will be set
         * MTURE under normal TAF flow. If TAF is processed under continuous
         * mode, setting m_bForceTrigger and m_bLatchROI as MTRUE here to force
         * trigger searching.
         */
        m_bLatchROI = m_bForceTrigger = m_bTriggerCmdVlid = MTRUE;

        AFMGR_LOGD_IF(LEVEL_FLOW, "Force trigger with setting ROI");
      }
      break;

    case EVENT_SEARCHING_START:
      if (m_sCallbackInfo.isAfterAutoMode > 0) {
        m_sCallbackInfo.isAfterAutoMode--;
      }
      if (eInCurSate == E_AF_INACTIVE)
        NewState = E_AF_PASSIVE_SCAN;
      else if (eInCurSate == E_AF_PASSIVE_FOCUSED)
        NewState = E_AF_PASSIVE_SCAN;
      else if (eInCurSate == E_AF_PASSIVE_UNFOCUSED)
        NewState = E_AF_PASSIVE_SCAN;
      else
        NewState = eInCurSate;
      break;

    case EVENT_CANCEL_WAIT_FORCE_TRIGGER:
      m_bLatchROI = m_bForceTrigger = m_bTriggerCmdVlid = m_bWaitForceTrigger =
          MFALSE;

      // 1031_NEW
      m_i4IsAFSearch_PreState = m_i4IsAFSearch_CurState = AF_SEARCH_DONE;

      // handle Needlock
      if (eInCurSate != E_AF_FOCUSED_LOCKED &&
          eInCurSate != E_AF_NOT_FOCUSED_LOCKED) {
        UnlockAlgo();
      }
      m_bNeedLock = MFALSE;

      if (eInCurSate == E_AF_PASSIVE_SCAN) {
        NewState = E_AF_INACTIVE;
        AFMGR_LOGD_IF(LEVEL_FLOW, "Abort search");
        m_sDoAFInput.algoCommand.bCancel = MTRUE;
      } else {
        NewState = eInCurSate;
      }
      break;
      // AFMGR_LOGD( "isAFSearch[%d]", m_i4IsAFSearch_CurState);
      // if ( m_i4IsAFSearch_CurState)
      //{
      //    NewState = eInCurSate;
      //    break;
      //}
    case EVENT_CMD_STOP:  // intentionally fall through
      m_bLatchROI = m_bForceTrigger = m_bTriggerCmdVlid = m_bWaitForceTrigger =
          MFALSE;
    // intentionally fall through
    case EVENT_SEARCHING_END:
      AFMGR_LOGD_IF(LEVEL_FLOW,
                    "TriggerCmdValid(%d)/WaitForceTrigger(%d)/bNeedLock(%d)/"
                    "IsFocused(%d)/eInCurSate(%d)",
                    m_bTriggerCmdVlid, m_bWaitForceTrigger, m_bNeedLock,
                    m_i4IsFocused, eInCurSate);

      if (m_bTriggerCmdVlid == MTRUE && m_bWaitForceTrigger == MTRUE) {
        NewState = E_AF_PASSIVE_SCAN;
      } else {
        // reset parameters
        m_bLatchROI = m_bForceTrigger = m_bTriggerCmdVlid =
            m_bWaitForceTrigger = MFALSE;

        // handle Needlock
        if (m_bNeedLock == MTRUE) {
          LockAlgo();
          m_bNeedLock = MFALSE;
        }

        if (m_bIsAutofocusCmdHold) {
          if (m_i4IsFocused == 1)
            NewState = E_AF_FOCUSED_LOCKED;
          else
            NewState = E_AF_NOT_FOCUSED_LOCKED;

          // Clear recieved Autofocus()
          m_bIsAutofocusCmdHold = MFALSE;
        } else if (E_AF_PASSIVE_SCAN == eInCurSate) {
          if (m_i4IsFocused == 1)
            NewState = E_AF_PASSIVE_FOCUSED;
          else
            NewState = E_AF_PASSIVE_UNFOCUSED;
        } else {
          NewState = eInCurSate;

          if (sInEvent == EVENT_CMD_STOP && eInCurSate == E_AF_INACTIVE) {
            // force doing one time searching when next time start preview.
            m_bLatchROI = m_bForceTrigger = m_bTriggerCmdVlid = MTRUE;
            AFMGR_LOGD_IF(
                LEVEL_FLOW,
                "Do one time searching when next time start preview.");
          }
        }
      }
      break;

    case EVENT_SEARCHING_DONE_RESET_PARA:
      NewState = eInCurSate;
      if (eInCurSate == E_AF_INACTIVE || eInCurSate == E_AF_PASSIVE_UNFOCUSED) {
        if (m_i4IsFocused == 1)
          NewState = E_AF_PASSIVE_FOCUSED;
      }
      if (m_bTriggerCmdVlid == MTRUE && m_bWaitForceTrigger == MTRUE) {
        /* For capture with flash */
        AFMGR_LOGD_IF(LEVEL_FLOW, "hybrid AF searching durig capture state");
        /*    _________            _____________
                       |__________|                     First time searching
           with PD doesn't change state
              ___________________            ________
                                 |__________|           capture flow during
           first time searching with PD
         */
      } else {
        // reset parameters
        m_bLatchROI = m_bForceTrigger = m_bTriggerCmdVlid = MFALSE;
      }
      break;

    case EVENT_SET_WAIT_FORCE_TRIGGER:
      if (eInCurSate != E_AF_FOCUSED_LOCKED &&
          eInCurSate != E_AF_NOT_FOCUSED_LOCKED) {
        if (m_eCurAFMode == E_AF_CONTROL_MODE_CONTINUOUS_PICTURE) {
          m_bTriggerCmdVlid = m_bForceTrigger = m_bWaitForceTrigger = MTRUE;
          AFMGR_LOGD_IF(LEVEL_FLOW, "Set wait force trigger for preCap");
        }
        if (m_i4IsAFSearch_CurState == AF_SEARCH_DONE) {
          LockAlgo();
        }
        // send callback for the next two times
        if (m_sCallbackInfo.isAfterAutoMode == 1) {
          m_sCallbackInfo.isAfterAutoMode = 2;
        }
      }

      NewState = eInCurSate;
      break;

    default: /*Should not be happened*/
      NewState = eInCurSate;
      break;
  }

  return NewState;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
E_AF_STATE_T AfMgr::UpdateStateAutoMode(E_AF_STATE_T& eInCurSate,
                                        AF_EVENT_T& sInEvent) {
  E_AF_STATE_T NewState = E_AF_INACTIVE;
  switch (sInEvent) {
    case EVENT_CMD_CHANGE_MODE:
      NewState = E_AF_INACTIVE;
      /**
       *  For normal TAF flow, AF HAL got both auto mode and AF region
       * information. Setting m_bForceTrigger and m_bLatchROI as MTRUE here to
       * wait trigger searching..
       */
      m_bNeedCheckSendCallback = MFALSE;
      m_i4TAFStatus = TAF_STATUS_RESET;
      // LaunchCamTrigger get disable in afmodes except ContinuousMode
      if (m_i4LaunchCamTriggered == E_LAUNCH_AF_WAITING) {
        UnlockAlgo();
      }
      m_i4LaunchCamTriggered = E_LAUNCH_AF_DONE;
      m_i4AEStableFrameCount = -1;
      m_i4ValidPDFrameCount = -1;
      m_i4IsDirectTrig = 0;
      // Reseting the para to preventing undesired isAFSearch change.
      m_i4IsAFSearch_PreState = m_i4IsAFSearch_CurState = AF_SEARCH_DONE;
      break;

    case EVENT_CMD_AUTOFOCUS:
      if (eInCurSate == E_AF_INACTIVE)
        NewState = E_AF_ACTIVE_SCAN;
      else if (eInCurSate == E_AF_FOCUSED_LOCKED)
        NewState = E_AF_ACTIVE_SCAN;
      else if (eInCurSate == E_AF_NOT_FOCUSED_LOCKED)
        NewState = E_AF_ACTIVE_SCAN;
      else
        NewState = eInCurSate; /*Should be at E_AF_ACTIVE_SCAN*/

      // get Autofocus when [(CenterROI exist) or (AE locked)] ==> ForceDoAlgo
      // to speed up SEARCH_END
      if (m_i4IsCAFWithoutFace == 1 || i4IsLockAERequest == 1) {
        m_bForceDoAlgo = MTRUE;
      }
      m_sCallbackInfo.isAfterAutoMode = 1;
      m_i4TAFStatus = TAF_STATUS_RECEIVE_AUTOFOCUS;
      break;

    case EVENT_CMD_TRIGGERAF_WITH_AE_STBL:
      NewState = E_AF_ACTIVE_SCAN;
      m_sDoAFInput.algoCommand.bTrigger = MTRUE;
      break;

    case EVENT_CMD_AUTOFOCUS_CANCEL:
      if (eInCurSate == E_AF_ACTIVE_SCAN)
        NewState = E_AF_INACTIVE;
      else if (eInCurSate == E_AF_FOCUSED_LOCKED)
        NewState = E_AF_INACTIVE;
      else if (eInCurSate == E_AF_NOT_FOCUSED_LOCKED)
        NewState = E_AF_INACTIVE;
      else
        NewState = eInCurSate; /*Should be at E_AF_INACTIVE*/

      if (m_i4TAFStatus == TAF_STATUS_RECEIVE_AUTOFOCUS) {
        m_i4TAFStatus = TAF_STATUS_RECEIVE_CANCELAUTOFOCUS;
        AFMGR_LOGD_IF(LEVEL_FLOW,
                      "receive cancelautofocus after seraching end");
      }

      m_sDoAFInput.algoCommand.bCancel = MTRUE;
      // Reseting the para to preventing undesired isAFSearch change.
      m_i4IsAFSearch_PreState = m_i4IsAFSearch_CurState = AF_SEARCH_DONE;
      break;

    case EVENT_CMD_SET_AF_REGION:
      /**
       *  For normal TAF flow, AF HAL got both auto mode and AF region
       * information. Setting m_bForceTrigger and m_bLatchROI as MTRUE here to
       * wait trigger searching..
       */
      m_bLatchROI = MTRUE;
      NewState = eInCurSate;
      break;

    case EVENT_SEARCHING_START:
      NewState = E_AF_ACTIVE_SCAN;
      if (m_eEvent & EVENT_CMD_AUTOFOCUS_CANCEL) {
        AFMGR_LOGD_IF(
            LEVEL_FLOW,
            "It has happened cancelautofocus & searching start at the same "
            "time");
        NewState = E_AF_INACTIVE;
      }
      break;

    case EVENT_CANCEL_WAIT_FORCE_TRIGGER:
    case EVENT_CMD_STOP:
    case EVENT_SEARCHING_END:
      m_bLatchROI = MFALSE;
      if (eInCurSate == E_AF_ACTIVE_SCAN) {
        if (m_i4IsFocused == 1)
          NewState = E_AF_FOCUSED_LOCKED;
        else
          NewState = E_AF_NOT_FOCUSED_LOCKED;
      } else {
        NewState = eInCurSate;
      }
      break;

    case EVENT_SET_WAIT_FORCE_TRIGGER:
      NewState = eInCurSate;
      break;

    case EVENT_AE_IS_STABLE:
    default: /*Should not be happened*/
      NewState = eInCurSate;
      break;
  }

  return NewState;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
E_AF_STATE_T AfMgr::UpdateState(AF_EVENT_T sInEvent) {
  std::lock_guard<std::mutex> lock(m_AFStateLock);

  E_AF_STATE_T NewState;

  switch (sInEvent) {
    case EVENT_CMD_CHANGE_MODE:
      AFMGR_LOGD_IF(LEVEL_FLOW, "#(%5d,%5d) %s Dev(%d) EVENT_CMD_CHANGE_MODE",
                    m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__,
                    m_i4CurrSensorDev);
      m_eEvent |= EVENT_CMD_CHANGE_MODE;
      break;
    case EVENT_CMD_AUTOFOCUS:
      AFMGR_LOGD_IF(LEVEL_FLOW, "#(%5d,%5d) %s Dev(%d) EVENT_CMD_AUTOFOCUS",
                    m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__,
                    m_i4CurrSensorDev);
      m_eEvent |= EVENT_CMD_AUTOFOCUS;
      break;
    case EVENT_CMD_TRIGGERAF_WITH_AE_STBL:
      AFMGR_LOGD_IF(
          LEVEL_FLOW, "#(%5d,%5d) %s Dev(%d) EVENT_CMD_TRIGGERAF_WITH_AE_STBL",
          m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__, m_i4CurrSensorDev);
      m_eEvent |= EVENT_CMD_TRIGGERAF_WITH_AE_STBL;
      break;
    case EVENT_CMD_AUTOFOCUS_CANCEL:
      AFMGR_LOGD_IF(
          LEVEL_FLOW, "#(%5d,%5d) %s Dev(%d) EVENT_CMD_AUTOFOCUS_CANCEL",
          m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__, m_i4CurrSensorDev);
      m_eEvent |= EVENT_CMD_AUTOFOCUS_CANCEL;
      break;
    case EVENT_CMD_SET_AF_REGION:
      AFMGR_LOGD_IF(LEVEL_FLOW, "#(%5d,%5d) %s Dev(%d) EVENT_CMD_SET_AF_REGION",
                    m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__,
                    m_i4CurrSensorDev);
      m_eEvent |= EVENT_CMD_SET_AF_REGION;
      break;
    case EVENT_CMD_STOP:
      AFMGR_LOGD_IF(LEVEL_FLOW, "#(%5d,%5d) %s Dev(%d) EVENT_CMD_STOP",
                    m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__,
                    m_i4CurrSensorDev);
      m_eEvent |= EVENT_CMD_STOP;
      break;
    case EVENT_SEARCHING_START:
      AFMGR_LOGD_IF(LEVEL_FLOW, "#(%5d,%5d) %s Dev(%d) EVENT_SEARCHING_START",
                    m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__,
                    m_i4CurrSensorDev);
      m_eEvent |= EVENT_SEARCHING_START;
      break;
    case EVENT_SEARCHING_END:
      AFMGR_LOGD_IF(LEVEL_FLOW, "#(%5d,%5d) %s Dev(%d) EVENT_SEARCHING_END",
                    m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__,
                    m_i4CurrSensorDev);
      m_eEvent |= EVENT_SEARCHING_END;
      break;
    case EVENT_SEARCHING_DONE_RESET_PARA:
      m_eEvent |= EVENT_SEARCHING_DONE_RESET_PARA;
      break;
    case EVENT_AE_IS_STABLE:
      // AFMGR_LOGD( "#(%5d,%5d) %s Dev(%d) EVENT_AE_IS_STABLE",
      // m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__, m_i4CurrSensorDev);
      m_eEvent |= EVENT_AE_IS_STABLE;
      break;
    case EVENT_SET_WAIT_FORCE_TRIGGER:
      AFMGR_LOGD_IF(
          LEVEL_FLOW, "#(%5d,%5d) %s Dev(%d) EVENT_SET_WAIT_FORCE_TRIGGER",
          m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__, m_i4CurrSensorDev);
      m_eEvent |= EVENT_SET_WAIT_FORCE_TRIGGER;
      break;
    case EVENT_CANCEL_WAIT_FORCE_TRIGGER:
      AFMGR_LOGD_IF(
          LEVEL_FLOW, "#(%5d,%5d) %s Dev(%d) EVENT_CANCEL_WAIT_FORCE_TRIGGER",
          m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__, m_i4CurrSensorDev);
      m_eEvent |= EVENT_CANCEL_WAIT_FORCE_TRIGGER;
      break;
    default:
      AFMGR_LOGD_IF(LEVEL_FLOW, "#(%5d,%5d) %s Dev(%d) EVENT_WRONG",
                    m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__,
                    m_i4CurrSensorDev);
      break;
  }

  switch (m_eCurAFMode) {
    case E_AF_CONTROL_MODE_OFF:
      NewState = UpdateStateMFMode(m_eAFState, sInEvent);
      break;
    case E_AF_CONTROL_MODE_AUTO:
    case E_AF_CONTROL_MODE_MACRO:
      NewState = UpdateStateAutoMode(m_eAFState, sInEvent);
      break;
    case E_AF_CONTROL_MODE_CONTINUOUS_VIDEO:
    case E_AF_CONTROL_MODE_CONTINUOUS_PICTURE:
      NewState = UpdateStateContinuousMode(m_eAFState, sInEvent);
      break;
    case E_AF_CONTROL_MODE_EDOF:
    default:
      NewState = UpdateStateOFFMode(m_eAFState, sInEvent);
      break;
  }

  if (m_eAFState != NewState) {
    AFMGR_LOGD("#(%5d,%5d) %s  Dev(%d) : %d->%d", m_u4ReqMagicNum,
               m_u4StaMagicNum, __FUNCTION__, m_i4CurrSensorDev, m_eAFState,
               NewState);

    AFMGR_LOGD_IF(LEVEL_CAT || (1), "[CAT][AF]pre_state:%d cur_state:%d",
                  m_eAFState, NewState);
  }

  m_eAFState = NewState;

  return NewState;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MVOID AfMgr::UpdateCenterROI(af_Area& sOutAreaCenter) { /*ApplyZoomEffect*/
  MUINT32 scalex = 100;
  MUINT32 scaley = 100;

  if (m_sAFTuningSet.pdaf_coefs.data[1]) {
    scalex = m_sAFTuningSet.hybrid_coefs1.data[1];
    scaley = m_sAFTuningSet.hybrid_coefs1.data[2];
  } else {
    scalex = m_sAFTuningSet.common.data[12];
    scaley = m_sAFTuningSet.common.data[13];
  }

  if ((PROPERTY_GET("vendor.debug.af.localfullscan", 0) == 3) &&
      (PROPERTY_GET("vendor.debug.af.localfullscan.width", 3) == 4) &&
      (PROPERTY_GET("vendor.debug.af.localfullscan.height", 3) == 4)) {
    scalex = PROPERTY_GET("vendor.debug.af.localfullscan.scalex", 50);
    scaley = PROPERTY_GET("vendor.debug.af.localfullscan.scaley", 50);
  }

  if (100 < scalex)
    scalex = 100;
  else if (scalex <= 0)
    scalex = 15;

  if (100 < scaley)
    scaley = 100;
  else if (scaley <= 0)
    scaley = 15;

  AFMGR_LOGD_IF(
      LEVEL_FLOW, "%s hybrid(%d), %d %d %d %d - scale %d %d", __FUNCTION__,
      m_sAFTuningSet.pdaf_coefs.data[1], m_sAFTuningSet.hybrid_coefs1.data[1],
      m_sAFTuningSet.hybrid_coefs1.data[2], m_sAFTuningSet.common.data[12],
      m_sAFTuningSet.common.data[13], scalex, scaley);

  MUINT32 cropRegionCenter_X =
      m_sCropRegionInfo.x + (m_sCropRegionInfo.width / 2);
  MUINT32 cropRegionCenter_Y =
      m_sCropRegionInfo.y + (m_sCropRegionInfo.height / 2);
  MUINT32 croiw = m_i4TGSzW * scalex / 100;
  MUINT32 croih = m_i4TGSzH * scaley / 100;
  MUINT32 croix =
      (cropRegionCenter_X > (croiw / 2)) ? cropRegionCenter_X - (croiw / 2) : 0;
  MUINT32 croiy =
      (cropRegionCenter_Y > (croih / 2)) ? cropRegionCenter_Y - (croih / 2) : 0;

  // updateing.
  sOutAreaCenter.x = croix;
  sOutAreaCenter.y = croiy;
  sOutAreaCenter.width = croiw;
  sOutAreaCenter.height = croih;
  sOutAreaCenter.info = 0;  // AF_MARK_NONE;

  AFMGR_LOGD_IF(LEVEL_FLOW, "%s ROI-C [X]%d [Y]%d [W]%d [H]%d", __FUNCTION__,
                sOutAreaCenter.x, sOutAreaCenter.y, sOutAreaCenter.width,
                sOutAreaCenter.height);
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
bool AfMgr::LockAlgo(MUINT32 u4Caller) {
  if (u4Caller == AF_MGR_CALLER) {
    m_bLock = MTRUE;
    AFMGR_LOGD_IF(LEVEL_FLOW, "#(%5d,%5d) %s Dev(%d): Lock(%d), Pause(%d)",
                  m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__,
                  m_i4CurrSensorDev, m_bLock, m_bPauseAF);
  } else {
    m_bPauseAF = MTRUE;
    AFMGR_LOGD_IF(LEVEL_FLOW, "#(%5d,%5d) cmd-%s Dev(%d): Lock(%d), Pause(%d)",
                  m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__,
                  m_i4CurrSensorDev, m_bLock, m_bPauseAF);
  }

  if (m_bLock || m_bPauseAF) {
    m_sDoAFInput.algoCommand.eLockAlgo = AfCommand_Start;
  }

  return m_bLock || m_bPauseAF;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
bool AfMgr::UnlockAlgo(MUINT32 u4Caller) {
  if (u4Caller == AF_MGR_CALLER) {
    m_bLock = MFALSE;
    AFMGR_LOGD_IF(LEVEL_FLOW, "#(%5d,%5d) %s Dev(%d): Lock(%d), Pause(%d)",
                  m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__,
                  m_i4CurrSensorDev, m_bLock, m_bPauseAF);
  } else {
    m_bPauseAF = MFALSE;
    AFMGR_LOGD_IF(LEVEL_FLOW, "#(%5d,%5d) cmd-%s Dev(%d): Lock(%d), Pause(%d)",
                  m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__,
                  m_i4CurrSensorDev, m_bLock, m_bPauseAF);
  }

  if (m_bLock == MFALSE && m_bPauseAF == MFALSE) {
    m_sDoAFInput.algoCommand.eLockAlgo = AfCommand_Cancel;
  }

  return m_bLock || m_bPauseAF;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MINT32 AfMgr::isSkipHandleAF() {
  MINT32 isSkip = -1;
  bool isHWRdy = true;

  if (m_i4DbgAutoBitTrue) {
    isSkip = 1;
    AFMGR_LOGD_IF(LEVEL_FLOW, "%s skip af for auto bit true", __FUNCTION__);
  } else if (1 == m_bFlowSkipAlgo) {
    isSkip = 1;
    AFMGR_LOGD_IF(LEVEL_FLOW, "%s skip af for high fps flow", __FUNCTION__);
  } else if (m_eCurAFMode == E_AF_CONTROL_MODE_EDOF) {
    isSkip = 1;
    AFMGR_LOGD_IF(LEVEL_FLOW, "%s skip af for EDOF mode", __FUNCTION__);
  } else if (m_eCurAFMode == E_AF_CONTROL_MODE_OFF) {
    isSkip = 0;  // AF off mode don't need to check statistic data, but need run
                 // handleAF.
  } else if (m_bForceDoAlgo == MTRUE) {
    isSkip = 0;
  } else if (m_sAFOutput->zec_chg == 1 ||
             m_sAFOutput->is_target_assit_move == 1) {
    isSkip = 0;
  } else if (m_sAFOutput->roi_sel == AF_ROI_SEL_NONE) {
    isSkip = 0;  // The condition AF_ROI_SEL_NONE is for the first time lunch
                 // camera only. [Ref] SelROIToFocusing
  } else {
    // check HW is ready by config number
    isHWRdy = (m_sAFInput->stat_profile.config_num >=
               m_sAFHwConfigOutput.newConfigNum)
                  ? (true)
                  : (false);
    AFMGR_LOGD_IF(
        LEVEL_FLOW,
        "%s Dev(%d) : isHWRdy(%d), InstatConfig(%d), preOutconfig(%d).\n",
        __FUNCTION__, m_i4CurrSensorDev, isHWRdy,
        m_sAFInput->stat_profile.config_num, m_sAFHwConfigOutput.newConfigNum);

    isSkip = (false == isHWRdy) ? (1) : (0);
  }

  if (LEVEL_FLOW || isSkip == 1) {
    AFMGR_LOGD(
        "#(%5d,%5d) %s Dev(%d) r_cfgNum(%d) bSkip(%d) PauseAF(%d) Afmode(%d) "
        "FlowSkipAlgo(%d) ForceDoAlgo(%d) IsTargetAssitMove(%d) isHWRdy(%d) "
        "ROISel(%d) ZECChg(%d)",
        m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__, m_i4CurrSensorDev,
        m_u4ConfigHWNum, isSkip, m_bPauseAF, m_eCurAFMode, m_bFlowSkipAlgo,
        m_bForceDoAlgo, m_sAFOutput->is_target_assit_move, isHWRdy,
        m_sAFOutput->roi_sel, m_sAFOutput->zec_chg);
  }
  return isSkip;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MVOID AfMgr::preparePDData(const void* afassit_out_vec) {
  if (afassit_out_vec) {
    const af_assist_output_data * afassistInfo =
        reinterpret_cast<const af_assist_output_data *>(afassit_out_vec);

    if (afassistInfo->is_pd_support) {
      m_bEnablePD = true;
      m_sDoAFInput.afPdInfo.valid = 0;
      m_sDoAFInput.afAiInfo.valid = 0;

      for (uint32_t j = 0; j < AF_ASSIST_TYPE_NUM; j++) {
        const struct pd_result_package* ptr =
            &afassistInfo->pd_res_pkg[j];
        uint32_t* p_pd_frm_num = &m_aPDResFrmNum[j];
        uint32_t* p_pd_data_num = &m_aPDDataNum[j];
        af_AssistInfoV2* p_as_to_af = nullptr;
        af_AssistMultiDepthInfoV2* p_md_to_af = nullptr;
        switch (ptr->algo_type & 0xFF00) {
          case 0x0100:
            p_as_to_af = &(m_sDoAFInput.afPdInfo);
            p_md_to_af = &(m_sDoAFInput.afMdInfo);
            break;
          case 0x0200:
            p_as_to_af = &(m_sDoAFInput.afAiInfo);
            p_md_to_af = nullptr;
            break;
          default:
            p_as_to_af = nullptr;
            p_md_to_af = nullptr;
            break;
        }

        if (p_as_to_af) {
          memset(p_as_to_af, 0, sizeof(af_AssistInfoV2));
          if (p_md_to_af) {
            memset(p_md_to_af, 0, sizeof(af_AssistMultiDepthInfoV2));
          }

          p_as_to_af->valid =
              ((afassistInfo->is_pd_calc > 0) &&
               ((*p_pd_frm_num < ptr->magic_number) ||
               (*p_pd_data_num < ptr->data_number)));
          p_as_to_af->frm_num = ptr->magic_number;
          p_as_to_af->pd_source_id = ptr->algo_type;
          *p_pd_frm_num = ptr->magic_number;
          *p_pd_data_num = ptr->data_number;

          uint32_t pidx = 0;  // pd data idx to algo
          uint32_t midx = 0;  // md data idx to algo
          for (uint32_t i = 0; i < ptr->roi_number; i++) {
            const struct pd_flexible_roi_result& data = ptr->roi_result[i];

            p_as_to_af->type[pidx] = (af_PdRoiTypeEnum)data.roi_info.type;
            p_as_to_af->roi[pidx].x = data.roi_info.roi.x;
            p_as_to_af->roi[pidx].y = data.roi_info.roi.y;
            p_as_to_af->roi[pidx].width = data.roi_info.roi.width;
            p_as_to_af->roi[pidx].height = data.roi_info.roi.height;
            p_as_to_af->roi[pidx].info = data.roi_info.roi.info;
            p_as_to_af->target_dac[pidx] = data.targ_focus_pos;
            p_as_to_af->converage[pidx] = data.phase_difference;
            p_as_to_af->confidence[pidx] = (uint16_t)data.confidence_level;
            p_as_to_af->sat_percent[pidx] = data.saturation_percent;
            p_as_to_af->confidence_ext[pidx] = data.confidence_ext;
            p_as_to_af->roi_id[pidx] = data.roi_info.roi_id;
            p_as_to_af->confidence_index[pidx] = data.conf_idx[0];
            p_as_to_af->confidence_index2[pidx] = data.conf_idx[1];

            AFMGR_LOGD_IF(LEVEL_VERBOSE,
                          "MDAF-DBG: DAC (%d)%d to (%d)%d ; "
                          "roi_id(%d), md_enable(%d), midx(%d)\n",
                          i, data.targ_focus_pos, pidx,
                          m_sDoAFInput.afPdInfo.target_dac[pidx],
                          data.roi_info.roi_id, data.roi_info.md_enable, midx);

            // for MDAF
            if ((nullptr != p_md_to_af) && (data.roi_info.md_enable) &&
                (midx < PD_MD_MAX_ROI)) {
              //
              p_md_to_af->roi_id[midx] = data.roi_info.roi_id;
              p_md_to_af->md_detect[midx] = data.md_detected;
              //
              p_md_to_af->target_bg[midx].target_pos = data.bg_targ.targ_pos;
              p_md_to_af->target_bg[midx].confidence_level =
                  data.bg_targ.conf_lvl;
              p_md_to_af->target_bg[midx].sat_rate = data.bg_targ.sat_rat;
              p_md_to_af->target_bg[midx].confidence_ext =
                  data.bg_targ.conf_ext;
              p_md_to_af->target_fg[midx].target_pos = data.fg_targ.targ_pos;
              p_md_to_af->target_fg[midx].confidence_level =
                  data.fg_targ.conf_lvl;
              p_md_to_af->target_fg[midx].sat_rate = data.fg_targ.sat_rat;
              p_md_to_af->target_fg[midx].confidence_ext =
                  data.fg_targ.conf_ext;
              //
              memcpy(p_md_to_af->pd_md_map[midx].map, data.md_map.map,
                     sizeof(uint32_t) * ((PD_MD_MAX_SZ + 31) >> 5));
              p_md_to_af->pd_md_map[midx].map_x_num = data.md_map.map_x_num;
              p_md_to_af->pd_md_map[midx].map_y_num = data.md_map.map_y_num;
              p_md_to_af->pd_md_map[midx].sbj_area_conf =
                  data.md_map.sbj_area_conf;
              AFMGR_LOGD_IF(LEVEL_VERBOSE,
                            "MDAF-DBG: pidx/midx/roiId/detect/"
                            "fg/cv/mapx/mapy(%d/%d/%d/%d/%d/%d/%d/%d)\n",
                            pidx, midx, data.roi_info.roi_id, data.md_detected,
                            data.fg_targ.targ_pos, data.fg_targ.conf_lvl,
                            data.md_map.map_x_num, data.md_map.map_y_num);
              AFMGR_LOGD_IF(LEVEL_VERBOSE,
                            "MDAF-DBG: map"
                            "(%d/%d/%d/%d/%d/%d/%d/%d)\n",
                            data.md_map.map[0], data.md_map.map[1],
                            data.md_map.map[2], data.md_map.map[3],
                            data.md_map.map[4], data.md_map.map[5],
                            data.md_map.map[6], data.md_map.map[7]);
              //
              midx++;
              p_md_to_af->roi_num = midx;  // == number of md_enabled
            }
            //
            pidx++;
            p_as_to_af->pd_block_info_num = pidx;  // == total roi_number
          }
        }
      }

      // EXIF debug info
      memcpy(&m_sPDExifDebugInfo, &afassistInfo->exif_debug_info,
             sizeof(AF_DEBUG_INFO_T));
    } else {
        m_bEnablePD = false;
        m_bRunPDEn = false;
        m_sDoAFInput.afPdInfo.valid = 0;
        m_sDoAFInput.afAiInfo.valid = 0;
    }
  }

  //
  if (LEVEL_FLOW) {
    AFMGR_LOGD(
        "[%s] RunPDEn:%d [%d](vd:%d frmNum:%d resNum:%d) [%d](vd:%d frmNum:%d "
        "resNum:%d) ",
        __FUNCTION__, m_bRunPDEn, m_sDoAFInput.afPdInfo.pd_source_id,
        m_sDoAFInput.afPdInfo.valid, m_sDoAFInput.afPdInfo.frm_num,
        m_sDoAFInput.afPdInfo.pd_block_info_num,
        m_sDoAFInput.afAiInfo.pd_source_id, m_sDoAFInput.afAiInfo.valid,
        m_sDoAFInput.afAiInfo.frm_num, m_sDoAFInput.afAiInfo.pd_block_info_num);
  }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MVOID AfMgr::UpdatePDParam(MINT32& i4InROISel) {
  if (m_bEnablePD) {
    char dbgBuf[DBG_MSG_BUF_SZ];

    if (LEVEL_FLOW) {
        if (snprintf(dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
               "#(%5d,%5d) %s total roi Fmt(%d) Info(vd,Fmt,X,Y,W,H,Info): ",
               m_u4ReqMagicNum, m_u4StaMagicNum, __FUNCTION__,
               eIDX_ROI_ARRAY_NUM) < 0)
            AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
            __FUNCTION__);
    }

    MUINT32 PDRoisNum = 0;
    af_PdBlockRoi PDRois[eIDX_ROI_ARRAY_NUM];

    memset(&PDRois[0], 0, sizeof(af_PdBlockRoi) * eIDX_ROI_ARRAY_NUM);

    for (MUINT16 i = 0; i < eIDX_ROI_ARRAY_NUM; i++) {
      bool select = MFALSE;

      if (LEVEL_FLOW) {
        if (snprintf(dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
             "#%d(%d,%d,%d,%d,%d,%d,%d) ", i, m_sPDRois[i].valid,
             m_sPDRois[i].info.type, m_sPDRois[i].info.pd_roi.x,
             m_sPDRois[i].info.pd_roi.y, m_sPDRois[i].info.pd_roi.width,
             m_sPDRois[i].info.pd_roi.height,
             m_sPDRois[i].info.pd_roi.info) < 0)
            AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
            __FUNCTION__);
      }

      switch (i) {
        case eIDX_ROI_ARRAY_AP:
          select = m_sPDRois[i].info.type == AF_PD_OUTPUT_ROI_TYPE_AP ? MTRUE
                                                                      : MFALSE;
          m_sPDRois[i].valid =
              ((i4InROISel == AF_ROI_SEL_AP) ||
               (m_eCurAFMode == E_AF_CONTROL_MODE_AUTO))
                  ? MTRUE
                  : MFALSE;  // ap roi is calculated during af mode is
                             // configured as auto mode ; or algo keep ap roi
          break;

        case eIDX_ROI_ARRAY_FD:
          select = m_sPDRois[i].info.type == AF_PD_OUTPUT_ROI_TYPE_FD ? MTRUE
                                                                      : MFALSE;
          m_sPDRois[i].valid =
              (i4InROISel == AF_ROI_SEL_FD)
                  ? MTRUE
                  : m_sPDRois[i].valid;  // force calculating FD window when
                                         // hybrid AF is at FDAF stage.
          break;

        case eIDX_ROI_ARRAY_SBJ:
          select = m_sPDRois[i].info.type == AF_PD_OUTPUT_ROI_TYPE_OT ? MTRUE
                                                                      : MFALSE;
          m_sPDRois[i].valid =
              (i4InROISel == AF_ROI_SEL_OT)
                  ? MTRUE
                  : m_sPDRois[i].valid;  // force calculating FD window when
                                         // hybrid AF is at FDAF stage.
          break;

        case eIDX_ROI_ARRAY_CENTER:
          select = m_sPDRois[i].info.type == AF_PD_OUTPUT_ROI_TYPE_CENTER
                       ? MTRUE
                       : MFALSE;
          break;

        default:
          select = MFALSE;
          break;
      }

      // Only center ROI is calculated for verification flow.
      if (m_i4DbgPDVerifyEn) {
        m_sPDRois[i].valid = (i == eIDX_ROI_ARRAY_CENTER) ? MTRUE : MFALSE;
      }

      if (select && m_sPDRois[i].valid) {
        //
        PDRois[PDRoisNum] = m_sPDRois[i].info;

        // debug log
        if (LEVEL_FLOW) {
        if (snprintf(dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
               "->(%d,%d,%d,%d,%d,%d,%d) ", m_sPDRois[i].valid,
               PDRois[PDRoisNum].type, PDRois[PDRoisNum].pd_roi.x,
               PDRois[PDRoisNum].pd_roi.y, PDRois[PDRoisNum].pd_roi.width,
               PDRois[PDRoisNum].pd_roi.height,
               PDRois[PDRoisNum].pd_roi.info) < 0)
            AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
            __FUNCTION__);
        }

        //
        PDRoisNum++;
      }
    }

    af_GetPdBlockInputV2 pdBlockInput;
    memcpy(pdBlockInput.roi, PDRois, sizeof(af_PdBlockRoi) * 3);
    memcpy(&(pdBlockInput.fd_info), &(m_sAFSetupAfoInput->fd_info),
           sizeof(af_FdInfo));
    pdBlockInput.roi_num = PDRoisNum;
    pdBlockInput.win_buf_size = AF_PSUBWIN_NUM;

    af_GetPdBlockOutputV2 pdBlockOutput;
    memcpy(pdBlockOutput.wins, m_sPDCalculateWin,
           sizeof(af_PdBlockRoi) * AF_PSUBWIN_NUM);
    memcpy(pdBlockOutput.md_enable, m_aPDCalculateMD,
           sizeof(int32_t) * AF_PSUBWIN_NUM);
    memcpy(pdBlockOutput.win_id, m_aPDCalculateWinID,
           sizeof(int32_t) * AF_PSUBWIN_NUM);
    pdBlockOutput.win_num = m_i4PDCalculateWinNum;

    MRESULT res = E_3A_ERR;
    if (s_pIAfCxU) {
      MINT32 err = s_pIAfCxU->getPdBlocks(pdBlockInput, pdBlockOutput);
      if (!err) {
        res = S_AF_OK;
      }
    }
    m_i4PDCalculateWinNum = pdBlockOutput.win_num;
    memcpy(m_sPDCalculateWin, pdBlockOutput.wins,
           sizeof(af_PdBlockRoi) * AF_PSUBWIN_NUM);
    memcpy(m_aPDCalculateMD, pdBlockOutput.md_enable,
           sizeof(int32_t) * AF_PSUBWIN_NUM);
    memcpy(m_aPDCalculateWinID, pdBlockOutput.win_id,
           sizeof(int32_t) * AF_PSUBWIN_NUM);

    // error check
    if (LEVEL_FLOW) {
      if (snprintf(dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
           "PDCalculateWin(total%d) Info(Fmt,X,Y,W,H,Info,MdEn,Id): ",
           m_i4PDCalculateWinNum) < 0)
           AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
           __FUNCTION__);
    }

    for (MINT32 i = 0; i < m_i4PDCalculateWinNum; i++) {
      if (LEVEL_FLOW) {
        if (snprintf(dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
             "#%d(%d,%d,%d,%d,%d,%d,%d,%d) ", i, m_sPDCalculateWin[i].type,
             m_sPDCalculateWin[i].pd_roi.x, m_sPDCalculateWin[i].pd_roi.y,
             m_sPDCalculateWin[i].pd_roi.width,
             m_sPDCalculateWin[i].pd_roi.height,
             m_sPDCalculateWin[i].pd_roi.info, m_aPDCalculateMD[i],
             m_aPDCalculateWinID[i]) < 0)
             AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
             __FUNCTION__);
      }

      if (/* Boundary checking */
          (m_sPDCalculateWin[i].pd_roi.width <= 0) ||
          (m_sPDCalculateWin[i].pd_roi.height <= 0) ||
          (m_sPDCalculateWin[i].pd_roi.x < 0) ||
          (m_sPDCalculateWin[i].pd_roi.y < 0)) {
        AFMGR_LOGE(
            "PD Calculation window is wrong, please check "
            "function(getPdBlocks) behavior!!");
        res = E_3A_ERR;
        break;
      }
    }

    if (res != S_3A_OK) {
      m_i4PDCalculateWinNum = 1;
      m_sPDCalculateWin[0] = m_sPDRois[eIDX_ROI_ARRAY_CENTER].info;
    } else if (m_i4DbgPDVerifyEn && (m_i4PDCalculateWinNum < AF_PSUBWIN_NUM)) {
      m_i4PDCalculateWinNum++;
      m_sPDCalculateWin[m_i4PDCalculateWinNum - 1] =
          m_sPDRois[eIDX_ROI_ARRAY_CENTER].info;
    }

    m_bRunPDEn = MTRUE;

    AFMGR_LOGD_IF(LEVEL_FLOW, "%s", dbgBuf);

/* exectuing from first request */
#define PERFRAME_CALCULATE_PD 1
    bool isPerFrameCalPD =
        (m_sAFTuningSet.easytuning.data[2] == PERFRAME_CALCULATE_PD) ? MTRUE
                                                                     : MFALSE;
    bool isForceCalPD =
        static_cast<bool>((m_i4LaunchCamTriggered != E_LAUNCH_AF_DONE) ||
                          (m_sPDRois[eIDX_ROI_ARRAY_FD].valid) ||
                          (m_sPDRois[eIDX_ROI_ARRAY_SBJ].valid));

    if (isPerFrameCalPD || isForceCalPD) {
      m_i4PDSubSamplingCal = m_i4AfoSkipN;
    } else {
      m_i4PDSubSamplingCal = m_i4AfoSkipN * 2;
    }
    /*
    IAFAssistMgr::getInstance().UpdateParamFromHybridAF( m_i4CurrSensorDev,
                                                         m_u4StaMagicNum,
                                                         m_i4PDCalculateWinNum,
                                                         m_sPDCalculateWin,
                                                         m_sAFInput,
                                                         m_sAFOutput,
                                                         SubSamplingCal);
    */

    /*****************************************************************************************************************
     * FD roi is calculated once a FD region is set
     * So reset status once region is read out
     *****************************************************************************************************************/
    if (m_sPDRois[eIDX_ROI_ARRAY_FD].valid) {
      uint64_t u8CalFDTS = getTimeStamp_us();
      if (u8CalFDTS > m_u8RecvFDTS) {
        if (u8CalFDTS - m_u8RecvFDTS > 100000) { /* unit : us*/
          m_sPDRois[eIDX_ROI_ARRAY_FD].valid = MFALSE;
        }
      }
    }
    if (m_sPDRois[eIDX_ROI_ARRAY_SBJ].valid) {
      uint64_t u8CalSBJTS = getTimeStamp_us();
      if (u8CalSBJTS > m_u8RecvSBJTS) {
        if (u8CalSBJTS - m_u8RecvSBJTS > 100000) { /* unit : us*/
          m_sPDRois[eIDX_ROI_ARRAY_SBJ].valid = MFALSE;
        }
      }
    }

    //
    if ((m_i4FirsetCalPDFrameCount == -1) && (m_u4ReqMagicNum > 0)) {
      m_i4FirsetCalPDFrameCount = m_u4ReqMagicNum;
    }

  } else {
    m_bRunPDEn = MFALSE;
  }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MVOID AfMgr::initLD() {}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MVOID AfMgr::startLD() {}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MVOID AfMgr::camPwrOffLD() {}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MVOID AfMgr::prepareLDData(const void* afassit_out_vec) {
  if (afassit_out_vec) {
    const af_assist_output_data * afassistInfo =
        reinterpret_cast<const af_assist_output_data *>(afassit_out_vec);

    if (afassistInfo->is_ld_support) {
      m_bLDAFEn = true;
      m_sAFInput->laser_dac =
          afassistInfo->ld_result.focus_pos[0];
      m_sAFInput->laser_dist =
          afassistInfo->ld_result.distance[0];
      m_sAFInput->laser_confidence =
          afassistInfo->ld_result.confidence[0];
    }
  }
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MVOID AfMgr::initSD() {
  /*
    AFMGR_LOGD_IF(LEVEL_FLOW, "[%s]", __FUNCTION__);
    m_sDAF_TBL.is_daf_run = E_DAF_OFF;
  */
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MVOID AfMgr::startSD() {
  /*
    AFMGR_LOGD_IF(LEVEL_FLOW, "[%s]", __FUNCTION__);

    if (m_i4CurrLensId != 0xffff) {
      MINT32 AFtbl_Num;
      MINT32 AFtbl_Marco;
      MINT32 AFtbl_Inf;

      if (NULL == m_sAFTuningSet.calitable.data) {
        AFMGR_LOGD("[%s], calitable.data==NULL, check start flow",
    __FUNCTION__); return;
      }

      MINT32 tmp_offset     = m_sAFTuningSet.calitable.data[0];
      MINT32 tmp_normal_num = m_sAFTuningSet.calitable.data[1];
      MINT32 *tmp_p_pos     = &(m_sAFTuningSet.calitable.data[5]);

      m_bSDAFEn = MFALSE;
      AFtbl_Num       = tmp_normal_num;
      if ((AFtbl_Num > 1) && (AFtbl_Num <= AF_TABLE_NUM)) {
        AFtbl_Inf     = tmp_offset + tmp_p_pos[0];
        AFtbl_Marco   = tmp_offset + tmp_p_pos[AFtbl_Num - 1];
      } else {
        // AF table method2
        AFtbl_Inf     = tmp_p_pos[25] - tmp_p_pos[21];
        if (AFtbl_Inf < 0)
          AFtbl_Inf   = 0;
        AFtbl_Marco   = AFtbl_Inf + tmp_p_pos[24] + tmp_p_pos[21];
        if (AFtbl_Marco > 1023)
          AFtbl_Marco = 1023;

        if (AFtbl_Marco < AFtbl_Inf)
          AFtbl_Marco = AFtbl_Inf + 1;
      }

      m_sDAF_TBL.af_dac_min = AFtbl_Inf;
      m_sDAF_TBL.af_dac_max = AFtbl_Marco;
      m_sDAF_TBL.af_dac_inf = AFtbl_Inf;
      m_sDAF_TBL.af_dac_marco = AFtbl_Marco;
      m_sDAF_TBL.af_distance_inf = 0;
      m_sDAF_TBL.af_distance_marco = 0;

      AFMGR_LOGD(
          "AF-%-15s: default data [af_dac_inf]%d [af_dac_marco]%d [af_dac_min]%d
    "
          "[af_dac_max]%d [af_distance_inf]%d [af_distance_marco]%d\n",
          __FUNCTION__, (MINT32)m_sDAF_TBL.af_dac_inf,
          (MINT32)m_sDAF_TBL.af_dac_marco, (MINT32)m_sDAF_TBL.af_dac_min,
          (MINT32)m_sDAF_TBL.af_dac_max, (MINT32)m_sDAF_TBL.af_distance_inf,
          (MINT32)m_sDAF_TBL.af_distance_marco);
    }
  */
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MVOID AfMgr::updateSDParam() {
  /*
    //==========
    // Prepare AF info to Vsdof
    //==========
    if (m_sDAF_TBL.is_daf_run & E_DAF_RUN_STEREO) {
      MUINT32 MagicNum, CurDafTblIdx;

      MagicNum = m_u4StaMagicNum + 1;  // m_sAFOutput can match next image
    status

      CurDafTblIdx = MagicNum % DAF_TBL_QLEN;
      m_sDAF_TBL.daf_vec[CurDafTblIdx].frm_mun = MagicNum;
      m_sDAF_TBL.daf_vec[CurDafTblIdx].af_mode = m_eCurAFMode;
      m_sDAF_TBL.daf_vec[CurDafTblIdx].af_roi_sel = m_sAFOutput->roi_sel;
      // Contrast AF output info
      m_sDAF_TBL.daf_vec[CurDafTblIdx].af_dac_pos = m_sAFOutput->af_pos;
      m_sDAF_TBL.daf_vec[CurDafTblIdx].thermal_lens_pos =
          m_sAFOutput->thermal_lens_pos;
      m_sDAF_TBL.daf_vec[CurDafTblIdx].posture_dac = m_sAFOutput->posture_dac;
      m_sDAF_TBL.daf_vec[CurDafTblIdx].is_af_stable =
          ((m_i4IsAFSearch_CurState == AF_SEARCH_DONE) &&
           m_sCurLensInfo.is_motor_open)
              ? 1
              : 0;
      m_sDAF_TBL.daf_vec[CurDafTblIdx].is_scene_stable =
          !m_sAFOutput->is_scene_change;

      if (m_i4IsAFSearch_CurState != AF_SEARCH_DONE) {
        if (m_sArea_TypeSel == AF_ROI_SEL_AP) {
          m_sArea_Bokeh = m_sArea_Focusing;
        } else if (m_sArea_TypeSel == AF_ROI_SEL_FD) {
          // use the current face roi to avoid the finally inconsistency between
          // depth point and focusing roi
          m_sArea_Bokeh = m_sArea_FD;
        } else {
          if (m_i4IsAFSearch_CurState == AF_SEARCH_CONTRAST) {
            m_sArea_Bokeh = m_sArea_Focusing;
          } else {
            m_sArea_Bokeh = m_sAFOutput->pd_win;
          }
        }
      }

      if ((m_sArea_Bokeh.width == 0) || (m_sArea_Bokeh.height == 0)) {
        m_sArea_Bokeh = m_sArea_Center;
      }

      m_sDAF_TBL.daf_vec[CurDafTblIdx].af_win_start_x =
    (MUINT16)m_sArea_Bokeh.x; m_sDAF_TBL.daf_vec[CurDafTblIdx].af_win_start_y =
    (MUINT16)m_sArea_Bokeh.y; m_sDAF_TBL.daf_vec[CurDafTblIdx].af_win_end_x =
          (MUINT16)m_sArea_Bokeh.x + m_sArea_Bokeh.width;
      m_sDAF_TBL.daf_vec[CurDafTblIdx].af_win_end_y =
          (MUINT16)m_sArea_Bokeh.y + m_sArea_Bokeh.height;

      AFMGR_LOGD_IF(
          LEVEL_FLOW,
          "[%s] #%d X1(%d) X2(%d) Y1(%d) Y2(%d), isAFStable(%d), DAC(%d)",
          __FUNCTION__, CurDafTblIdx,
          m_sDAF_TBL.daf_vec[CurDafTblIdx].af_win_start_x,
          m_sDAF_TBL.daf_vec[CurDafTblIdx].af_win_end_x,
          m_sDAF_TBL.daf_vec[CurDafTblIdx].af_win_start_y,
          m_sDAF_TBL.daf_vec[CurDafTblIdx].af_win_end_y,
          m_sDAF_TBL.daf_vec[CurDafTblIdx].is_af_stable,
          m_sDAF_TBL.daf_vec[CurDafTblIdx].af_dac_pos);
    }
  */
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void AfMgr::syncAFgetInfo(af_SyncInfo& sync_info) {
  //-- Master --//
  // for sync automode trigger
  sync_info.is_s_caf_trig = m_eCurAFMode;
  // for sync automode SAT af state trigger
  sync_info.is_s_maf_trig = m_mgrAFOutputInfo.af_state;
  AFMGR_LOGD("[%s] get mgr CurAFMode %d\n", __FUNCTION__,
             sync_info.is_s_caf_trig);
}

void AfMgr::syncAFsetInfo(af_SyncInfo& sync_info) {
  //-- Slave --//

  // for sync automode trigger
  if (sync_info.sync_mode == 3) {
    int32_t mode_from_master = sync_info.is_s_caf_trig;
    switch (mode_from_master) {
      case E_AF_CONTROL_MODE_AUTO:
        m_i4SyncAFtrig = 1;
        // afState from master
        m_mgrAFOutputInfo.af_state = sync_info.is_s_maf_trig;
        AFMGR_LOGD("[%s] set mgr syncTrig mode(%d) sync(%d) sta(%d)\n",
                   __FUNCTION__, mode_from_master, sync_info.sync_mode,
                   m_mgrAFOutputInfo.af_state);
        break;
      case E_AF_CONTROL_MODE_CONTINUOUS_PICTURE:
      case E_AF_CONTROL_MODE_CONTINUOUS_VIDEO:
        m_i4SyncAFsetFocused = 1;
        AFMGR_LOGD("[%s] set mgr syncSetFocused %d %d\n", __FUNCTION__,
                   mode_from_master, sync_info.sync_mode);
        break;
      case E_AF_CONTROL_MODE_MACRO:
      case E_AF_CONTROL_MODE_EDOF:
      case E_AF_CONTROL_MODE_OFF:
      default:
        break;
    }
  }
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

void* AfMgr::getAFTable(int32_t *step_count) {
  void* ptr = NULL;
  if (m_sAFTuningSet.calitable.data) {
    for (int32_t i = 0; i < AF_TABLE_NUM; i++)
      m_i4AFTable[i] = 0;

    if (m_tuningset_calitable_1 > 0) {
      // table.macro_num
      *step_count = m_tuningset_calitable_2;

      // table.pos[]
      int32_t offset = m_tuningset_calitable_0;
      for (int32_t i = 0; i < AF_TABLE_NUM; i++) {
        m_i4AFTable[i] = offset + m_tuningset_calitable_5[i];
      }
    } else {
      // AF table method 2
      int32_t i4TBLNum  = m_tuningset_calitable_2, i = 0;
      int32_t i4MINStep = 0;

      if (i4TBLNum < 8 || i4TBLNum > AF_TABLE_NUM-1) {
        i4TBLNum = 16;
      }
      if ((m_i4AFTabStr < 0 || m_i4AFTabStr > m_i4MaxDac*9/10) ||
        (m_i4AFTabEnd < m_i4AFTabStr || m_i4AFTabEnd > m_i4MaxDac)) {
        AFMGR_LOGD("getAFTable input CHK ERROR. str, end (%d, %d)",
          m_i4AFTabStr, m_i4AFTabEnd);
        *step_count = 0;
      } else {
        *step_count = i4TBLNum;
        int32_t i4TBLStep = (m_i4AFTabEnd - m_i4AFTabStr) / (i4TBLNum - 1);
        i4MINStep = (m_i4AFTabEnd - m_i4AFTabStr) / (30 - 1);
        int32_t i4MAXStep = (m_i4AFTabEnd - m_i4AFTabStr) / (8 - 1);
        i4TBLStep = clipValue(i4TBLStep, i4MINStep, i4MAXStep);

        for (i = 0; i < AF_TABLE_NUM; i++) {
          m_i4AFTable[i] = m_i4AFTabStr + i4TBLStep * i;
          if (m_i4AFTable[i] > m_i4AFTabEnd)
            m_i4AFTable[i] = m_i4AFTabEnd;
        }
      }
    }

    if (*step_count > AF_TABLE_NUM) {
      AFMGR_LOGD("getAFTable invalid step_count %d -> %d",
      *step_count, AF_TABLE_NUM);

      *step_count = AF_TABLE_NUM;
    }

    ptr = reinterpret_cast<void*>(m_i4AFTable);
  }
  return ptr;
}

MVOID AfMgr::updateFscFrmInfo() {
  fscInfo.SttNum = m_u4StaMagicNum;
  fscInfo.SetCount = 0;
  MINT32 needUpdateFSCInfo = 0;
  needUpdateFSCInfo |= ((DACList.size() > 1) && (DACList[0] != DACList[1]));
  needUpdateFSCInfo |= ((DACList.size() > 2) && (DACList[1] != DACList[2]));
  if (needUpdateFSCInfo) {
    MINT64 TimeROIBottomReadOut = ((MINT64)m_i4ReadOutTimePerLine *
                                   (MINT64)(m_sArea_HW.y + m_sArea_HW.height)) /
                                  1000;  // us
    MINT64 TS_AFROIBottom = m_sAFInput->ts_sof + TimeROIBottomReadOut;
    MINT32 A = m_sAFInput->ae_shutter_value;  // unit : us
    MINT32 B = (m_sArea_HW.y + m_sArea_HW.height) * m_i4ReadOutTimePerLine /
               1000;                   // unit : us
    MINT32 C = m_i4P1TimeReadOut - B;  // unit : us
    MINT32 D = TS_AFROIBottom - m_sAFInput->ts_ml_start;
    fscInfo.SetCount =
        ((D > 0) && (D <= A + B) && (DACList.size() > 2)) ? 2 : 1;

    // To prevent from updating only 1 set with the same DAC.
    if ((fscInfo.SetCount == 1) && (DACList[0] == DACList[1])) {
      fscInfo.SetCount = 0;
    }

    for (int i = 0; i < fscInfo.SetCount; i++) {
      fscInfo.DACInfo[i].DAC_To = DACList[i + 0];
      fscInfo.DACInfo[i].DAC_From = DACList[i + 1];
      fscInfo.DACInfo[i].Percent = ((A + B - (D * i)) * 100) / (A + B + C);
    }
    if (LEVEL_FLOW) {
      AFMGR_LOGD("[%s] EAFMgrCtrl_GetFSCInfo FSC (A,B,C,D) = (%d, %d, %d, %d)",
                 __FUNCTION__, A, B, C, D);
      AFMGR_LOGD("[%s] EAFMgrCtrl_GetFSCInfo SttNum(%d) setCount(%d)",
                 __FUNCTION__, fscInfo.SttNum, fscInfo.SetCount);
      for (int i = 0; i < fscInfo.SetCount; i++) {
        AFMGR_LOGD(
            "[%s] EAFMgrCtrl_GetFSCInfo Set %d : DAC (%d)->(%d), Percent (%d)",
            __FUNCTION__, i, fscInfo.DACInfo[i].DAC_From,
            fscInfo.DACInfo[i].DAC_To, fscInfo.DACInfo[i].Percent);
      }
    }
  } else if (DACList.size() == 1) {
    fscInfo.SetCount = 1;
    fscInfo.DACInfo[0].DAC_To = DACList[0];
    fscInfo.DACInfo[0].DAC_From = 0;
    fscInfo.DACInfo[0].Percent = 0;
  }
}

MINT32 AfMgr::updateRTVString(char* stringBuffer) {
  MINT32 count = 0;
  MINT32 totalCount = 0;
  if (!stringBuffer) {
    return totalCount;
  } else {
    MINT32 elementTable[E_AF_INDEX_MAX] = {0};  // 0~8, 9items
    for (int i = 0; i < RTVMAXCOUNT; i++) {
      if (elementTable[m_rtvId[i]] == 0) {
        elementTable[m_rtvId[i]] = 1;
        count++;  // number of different rtv info to be show.
      }
    }
    if (count > 0) {
      char tmpString[40] = {"\0"};
      MINT32 length = snprintf(
          tmpString + strlen(tmpString), sizeof(tmpString) - strlen(tmpString),
          "AF[%d]ReqNum[%d]:", m_i4CurrSensorDev, m_u4ReqMagicNum);
      // strncpy(stringBuffer, tmpString, length);
      for (int i = 1; i < E_AF_INDEX_MAX; i++) {
        if (elementTable[i] != 0) {
          MINT32 tmpEnum = i;
          MINT32 tmpValue;

          memset(tmpString, 0, sizeof(char) * 40);
          switch (i) {
            case E_RTV_AF_CTRL_MODE:
              tmpValue = m_eCurAFMode;
              break;
            case E_RTV_AF_CTRL_STATE:
              tmpValue = m_eAFState;
              break;
            case E_RTV_AF_ROI_TYPE:
              tmpValue = m_sAFOutput->roi_sel;
              break;
            case E_RTV_AF_SEARCH_STATE:
              tmpValue = m_sAFOutput->is_af_search;
              break;
            case E_RTV_AF_SEARCH_TYPE:
              tmpValue = 0;
              break;
            case E_RTV_AF_ALGO_MODE:
              tmpValue = m_eLIB3A_AFMode;
              break;
            case E_RTV_AF_ALGO_STATE:
              tmpValue = 0;
              break;
            case E_RTV_AF_LENS_POS:
              tmpValue = m_sAFOutput->af_pos;
              break;
            case E_RTV_AF_RSV_1:
            case E_RTV_AF_RSV_2:
            case E_RTV_AF_RSV_3:
            case E_RTV_AF_RSV_4:
            case E_RTV_AF_RSV_5:
            case E_RTV_AF_RSV_6:
            case E_RTV_AF_RSV_7:
            case E_RTV_AF_RSV_8:
              tmpValue =
                  m_sAFOutput->dbg_rtf_data[E_RTV_AF_RSV_8 - E_RTV_AF_RSV_1];
              break;
            default:
              tmpEnum = 0;
              tmpValue = 0;
              break;
          }
          if (tmpEnum != 0) {
            MINT32 n = snprintf(tmpString + strlen(tmpString),
                                sizeof(tmpString) - strlen(tmpString), "%d,%d;",
                                tmpEnum, tmpValue);
            // strncat(stringBuffer, tmpString, n);
            if (count-- == 0) {
              break;
            }
          }
        }
      }
      strncpy(stringBuffer, tmpString, strlen(tmpString) + 1);
      strncat(stringBuffer, "\0", 1);
      totalCount = strlen(tmpString) + 1;  // strlen(stringBuffer);
      AFMGR_LOGD_IF(LEVEL_FLOW, "%s total(%d): %s", __FUNCTION__, totalCount,
                    stringBuffer);
    } else {
      AFMGR_LOGD_IF(LEVEL_FLOW, "%s : No RTV info need to show", __FUNCTION__);
    }
  }
  return totalCount;
}

int32_t AfMgr::clipValue(int32_t input, int32_t min, int32_t max) {
  if (input < min) {
    return min;
  } else if (input > max) {
    return max;
  } else {
    return input;
  }
}

af_PdRoiTypeEnum AfMgr::ROI_TYPE_AF_to_PD(eAF_ROI_TYPE_T inData) {
  af_PdRoiTypeEnum rv = AF_PD_OUTPUT_ROI_TYPE_DEFAULT;
  switch (inData) {
    case eAF_ROI_TYPE_NONE:
      rv = AF_PD_OUTPUT_ROI_TYPE_NONE;
      break;
    case eAF_ROI_TYPE_AP:
      rv = AF_PD_OUTPUT_ROI_TYPE_AP;
      break;
    case eAF_ROI_TYPE_OT:
      rv = AF_PD_OUTPUT_ROI_TYPE_OT;
      break;
    case eAF_ROI_TYPE_FD:
      rv = AF_PD_OUTPUT_ROI_TYPE_FD;
      break;
    case eAF_ROI_TYPE_CENTER:
      rv = AF_PD_OUTPUT_ROI_TYPE_CENTER;
      break;
    case eAF_ROI_TYPE_CUS1:
      rv = AF_PD_OUTPUT_ROI_TYPE_CUS1;
      break;
    case eAF_ROI_TYPE_CUS2:
      rv = AF_PD_OUTPUT_ROI_TYPE_CUS2;
      break;
    case eAF_ROI_TYPE_CUS3:
      rv = AF_PD_OUTPUT_ROI_TYPE_CUS3;
      break;
    case eAF_ROI_TYPE_CUS4:
      rv = AF_PD_OUTPUT_ROI_TYPE_CUS4;
      break;
    case eAF_ROI_TYPE_CUS5:
      rv = AF_PD_OUTPUT_ROI_TYPE_CUS5;
      break;
    case eAF_ROI_TYPE_CUS6:
      rv = AF_PD_OUTPUT_ROI_TYPE_CUS6;
      break;
    case eAF_ROI_TYPE_CUS7:
      rv = AF_PD_OUTPUT_ROI_TYPE_CUS7;
      break;
    case eAF_ROI_TYPE_CUS8:
      rv = AF_PD_OUTPUT_ROI_TYPE_CUS8;
      break;
    case eAF_ROI_TYPE_DEFAULT:
    default:
      rv = AF_PD_OUTPUT_ROI_TYPE_DEFAULT;
      break;
  }
  return rv;
}
eAF_ROI_TYPE_T AfMgr::ROI_TYPE_PD_to_AF(af_PdRoiTypeEnum inData) {
  eAF_ROI_TYPE_T rv = eAF_ROI_TYPE_DEFAULT;
  switch (inData) {
    case AF_PD_OUTPUT_ROI_TYPE_NONE:
      rv = eAF_ROI_TYPE_NONE;
      break;
    case AF_PD_OUTPUT_ROI_TYPE_AP:
      rv = eAF_ROI_TYPE_AP;
      break;
    case AF_PD_OUTPUT_ROI_TYPE_OT:
      rv = eAF_ROI_TYPE_OT;
      break;
    case AF_PD_OUTPUT_ROI_TYPE_FD:
      rv = eAF_ROI_TYPE_FD;
      break;
    case AF_PD_OUTPUT_ROI_TYPE_CENTER:
      rv = eAF_ROI_TYPE_CENTER;
      break;
    case AF_PD_OUTPUT_ROI_TYPE_CUS1:
      rv = eAF_ROI_TYPE_CUS1;
      break;
    case AF_PD_OUTPUT_ROI_TYPE_CUS2:
      rv = eAF_ROI_TYPE_CUS2;
      break;
    case AF_PD_OUTPUT_ROI_TYPE_CUS3:
      rv = eAF_ROI_TYPE_CUS3;
      break;
    case AF_PD_OUTPUT_ROI_TYPE_CUS4:
      rv = eAF_ROI_TYPE_CUS4;
      break;
    case AF_PD_OUTPUT_ROI_TYPE_CUS5:
      rv = eAF_ROI_TYPE_CUS5;
      break;
    case AF_PD_OUTPUT_ROI_TYPE_CUS6:
      rv = eAF_ROI_TYPE_CUS6;
      break;
    case AF_PD_OUTPUT_ROI_TYPE_CUS7:
      rv = eAF_ROI_TYPE_CUS7;
      break;
    case AF_PD_OUTPUT_ROI_TYPE_CUS8:
      rv = eAF_ROI_TYPE_CUS8;
      break;
    case AF_PD_OUTPUT_ROI_TYPE_DEFAULT:
    default:
      rv = eAF_ROI_TYPE_DEFAULT;
      break;
  }
  return rv;
}
MBOOL AfMgr::checkSendCallback(af_CheckCallBackInfo CBInfo) {
  MBOOL isNeedSendCallback = MTRUE;
  // Contrast
  if (CBInfo.isSearching == AF_SEARCH_CONTRAST) {
    // Callback rules: #1
    isNeedSendCallback = MTRUE;

    // Callback rules: #2
    if ((CBInfo.CompSet_PDCL.Target > 0 &&
         CBInfo.CompSet_PDCL.Value >= CBInfo.CompSet_PDCL.Target) ||
        (CBInfo.CompSet_ISO.Target > 0 &&
         CBInfo.CompSet_ISO.Value <= CBInfo.CompSet_ISO.Target)) {
      isNeedSendCallback = MFALSE;
    }

    // Callback rules: #3
    if (CBInfo.isAfterAutoMode) {
      isNeedSendCallback = MTRUE;
    }
  } else if (CBInfo.isSearching == AF_SEARCH_TARGET_MOVE ||
             CBInfo.isSearching == AF_SEARCH_TARGET_FS) {
    // Move + Fine Search
    // Callback rules: #4
    isNeedSendCallback = MFALSE;

    // Callback rules: #5
    if (CBInfo.CompSet_FPS.Target > 0 &&
        CBInfo.CompSet_FPS.Value <= CBInfo.CompSet_FPS.Target) {
      isNeedSendCallback = MTRUE;
    }

    // Callback rules: #6
    if (CBInfo.isAfterAutoMode) {
      isNeedSendCallback = MTRUE;
    }
  } else if (CBInfo.isSearching == AF_SEARCH_READY) {
    // Callback rules: #7
    isNeedSendCallback = MFALSE;
  }

  return isNeedSendCallback;
}
