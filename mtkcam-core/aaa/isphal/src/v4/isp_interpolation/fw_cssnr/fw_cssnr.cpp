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
/* MediaTek Inc. (C) 2023. All rights reserved.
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

#define LOG_TAG "fw_cssnr"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

#include <aaa_log.h>
#include <aaa_types.h>
#include <aaahal/source/Hal3A/utils/property_utils.h>
#include <camera_custom_nvram.h>
#include <fw_cssnr/fw_cssnr.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP
// #include <isp_feature.h>
#include <isp_tuning_cam_info.h>
#include <ispif_fw_db.h>
#include <math.h>
#include <mtkcam/utils/std/Trace.h>
#include <stdlib.h>
#include <utilSystrace.h>

#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <type_traits>

#if defined(__ANDROID__) || defined(ANDROID)
#if __LP64__
#define ENABLE_CSSNR_NEON 1
#define DEBUG_CSSNR_NEON 0
#endif

#if ENABLE_CSSNR_NEON || DEBUG_CSSNR_NEON
#include <arm_neon.h>
#endif
#endif

#define CLIP(a, b, c) ((a < b) ? b : ((a > c) ? c : a))
#define MAX(a, b) (((a) > (b)) ? (a) : (b))
#define MIN(a, b) (((a) < (b)) ? (a) : (b))

#define INTER_LOGD(fmt, arg...) \
  CAM_ULOGD(NSCam::Utils::ULog::MOD_HALISP_QUALITY, fmt, ##arg)

#define CSSNR_LOG_IF(cond, ...) \
  do {                          \
    if ((cond)) {               \
      INTER_LOGD(__VA_ARGS__);  \
    }                           \
  } while (0)

MBOOL CSSNRdebug = MFALSE;  // Enable dump debug: include basic infomation
MBOOL isCSSNRUT = MFALSE;   // Enable UT

void FW_CSSNR_CALCULATE(const CSSNR_IN_STRUCT& cssnr_in_struct,  // read only
                        CSSNR_OUT_STRUCT& cssnr_out_struct       // write
) {
  /*
   * SET ADB CMD
   */
  // necessary log for intermediate steps
  CSSNRdebug = mtk::isphal::GET_PROP("vendor.debug.fwcssnr.dump", 0);
  isCSSNRUT = mtk::isphal::GET_PROP("vendor.debug.fwcssnr.ut", 0);

  MBOOL CSSNRUTdebug = false;

  if (isCSSNRUT) {
    CSSNRUTdebug = true;
  }

  CSSNR_LOG_IF(CSSNRdebug, "[%s()] Enter FW_CSSNR_CALCULATE\n", __FUNCTION__);

  // Check cssnr_hw_param & cssnr_strength_map & csee_strength_map_tmp
  // & exif_info pointer
  if (cssnr_out_struct.cssnr_hw_param == NULL ||
      cssnr_out_struct.cssnr_strength_map == NULL ||
      cssnr_out_struct.cssnr_strength_map_tmp == NULL ||
      cssnr_out_struct.exif_info == NULL) {
    CSSNR_LOG_IF(CSSNRdebug,
                 "[%s()] Pointer cssnr_hw_param or "
                 "cssnr_strength_map or cssnr_strength_map_tmp or "
                 "exif_info is NULL\n",
                 __FUNCTION__);
    return;
  }

  // Class label to gain
  int wd = cssnr_in_struct.aiseg_info.AISEG_SIZE_W;
  int ht = cssnr_in_struct.aiseg_info.AISEG_SIZE_H;
  const uint8_t* segmMap = cssnr_in_struct.aiseg_info.AISEG_MAP;
  const uint8_t* confMap = cssnr_in_struct.aiseg_info.AICFD_MAP;
  uint8_t* strength_map = cssnr_out_struct.cssnr_strength_map;
  uint8_t* strength_map_tmp = cssnr_out_struct.cssnr_strength_map_tmp;
  isp_fwcssnr_Param db_cssnr = cssnr_in_struct.db_cssnr;
  CSSNR_EXIF_INFO* exif_info = cssnr_out_struct.exif_info;
  mtk_img_uapi_regmap_raw_snr& cssnr_hw_param =
      *(cssnr_out_struct.cssnr_hw_param);

  uint16_t UNIT_GAIN = 16;

  /*
   * Log to check infomation
   */
  CSSNR_LOG_IF(CSSNRdebug,
               "[%s()] fw_cssnr_flag = %d, "
               "is_capture = %d, "
               "is_simple_capture = %d, "
               "aiseg_info.AISEG_FRAME_ID = %d, "
               "aiseg_info.AISEG_SIZE_W = %d, "
               "aiseg_info.AISEG_SIZE_H = %d, "
               "aiseg_info.AISEG_FLAG = %d, ",
               __FUNCTION__, cssnr_in_struct.fw_cssnr_flag,
               cssnr_in_struct.is_capture, cssnr_in_struct.is_simple_capture,
               cssnr_in_struct.aiseg_info.AISEG_FRAME_ID,
               cssnr_in_struct.aiseg_info.AISEG_SIZE_W,
               cssnr_in_struct.aiseg_info.AISEG_SIZE_H,
               cssnr_in_struct.aiseg_info.AISEG_FLAG);

  if (isCSSNRUT) {
    db_cssnr.FW_CSSNR_EN = 1;
    // db_cssnr.FW_CSSNR_GLOBAL_GAIN = 128;
    db_cssnr.FW_CSSNR_SEGM_CLASS1 = 1;
    db_cssnr.FW_CSSNR_SEGM_CLASS2 = 2;
    db_cssnr.FW_CSSNR_SEGM_CLASS3 = 13;
    db_cssnr.FW_CSSNR_SEGM_CLASS4 = 15;
    db_cssnr.FW_CSSNR_SEGM_CLASS5 = 16;
    db_cssnr.FW_CSSNR_SEGM_CV_THL1 = 0;
    db_cssnr.FW_CSSNR_SEGM_CV_THH1 = 150;
    db_cssnr.FW_CSSNR_SEGM_CV_THL2 = 0;
    db_cssnr.FW_CSSNR_SEGM_CV_THH2 = 150;
    db_cssnr.FW_CSSNR_SEGM_CV_THL3 = 0;
    db_cssnr.FW_CSSNR_SEGM_CV_THH3 = 150;
    db_cssnr.FW_CSSNR_SEGM_CV_THL4 = 0;
    db_cssnr.FW_CSSNR_SEGM_CV_THH4 = 150;
    db_cssnr.FW_CSSNR_SEGM_CV_THL5 = 0;
    db_cssnr.FW_CSSNR_SEGM_CV_THH5 = 150;
    db_cssnr.FW_CSSNR_SEGM_GAIN1 = 32;
    db_cssnr.FW_CSSNR_SEGM_GAIN2 = 8;
    db_cssnr.FW_CSSNR_SEGM_GAIN3 = 48;
    db_cssnr.FW_CSSNR_SEGM_GAIN4 = 48;
    db_cssnr.FW_CSSNR_SEGM_GAIN5 = 48;
    CSSNR_LOG_IF(CSSNRUTdebug, "[%s()] FW_CSSNR_EN=%d\n", __FUNCTION__,
                 db_cssnr.FW_CSSNR_EN);
    CSSNR_LOG_IF(CSSNRUTdebug, "[%s()] FW_CSSNR_GLOBAL_GAIN=%d\n", __FUNCTION__,
                 db_cssnr.FW_CSSNR_GLOBAL_GAIN);
    CSSNR_LOG_IF(CSSNRUTdebug, "[%s()] FW_CSSNR_SEGM_CLASS1=%d\n", __FUNCTION__,
                 db_cssnr.FW_CSSNR_SEGM_CLASS1);
    CSSNR_LOG_IF(CSSNRUTdebug, "[%s()] FW_CSSNR_SEGM_CLASS2=%d\n", __FUNCTION__,
                 db_cssnr.FW_CSSNR_SEGM_CLASS2);
    CSSNR_LOG_IF(CSSNRUTdebug, "[%s()] FW_CSSNR_SEGM_CLASS3=%d\n", __FUNCTION__,
                 db_cssnr.FW_CSSNR_SEGM_CLASS3);
    CSSNR_LOG_IF(CSSNRUTdebug, "[%s()] FW_CSSNR_SEGM_CLASS4=%d\n", __FUNCTION__,
                 db_cssnr.FW_CSSNR_SEGM_CLASS4);
    CSSNR_LOG_IF(CSSNRUTdebug, "[%s()] FW_CSSNR_SEGM_CLASS5=%d\n", __FUNCTION__,
                 db_cssnr.FW_CSSNR_SEGM_CLASS5);
    CSSNR_LOG_IF(CSSNRUTdebug, "[%s()] FW_CSSNR_SEGM_CV_THL1=%d\n",
                 __FUNCTION__, db_cssnr.FW_CSSNR_SEGM_CV_THL1);
    CSSNR_LOG_IF(CSSNRUTdebug, "[%s()] FW_CSSNR_SEGM_CV_THH1=%d\n",
                 __FUNCTION__, db_cssnr.FW_CSSNR_SEGM_CV_THH1);
    CSSNR_LOG_IF(CSSNRUTdebug, "[%s()] FW_CSSNR_SEGM_CV_THL2=%d\n",
                 __FUNCTION__, db_cssnr.FW_CSSNR_SEGM_CV_THL2);
    CSSNR_LOG_IF(CSSNRUTdebug, "[%s()] FW_CSSNR_SEGM_CV_THH2=%d\n",
                 __FUNCTION__, db_cssnr.FW_CSSNR_SEGM_CV_THH2);
    CSSNR_LOG_IF(CSSNRUTdebug, "[%s()] FW_CSSNR_SEGM_CV_THL3=%d\n",
                 __FUNCTION__, db_cssnr.FW_CSSNR_SEGM_CV_THL3);
    CSSNR_LOG_IF(CSSNRUTdebug, "[%s()] FW_CSSNR_SEGM_CV_THH3=%d\n",
                 __FUNCTION__, db_cssnr.FW_CSSNR_SEGM_CV_THH3);
    CSSNR_LOG_IF(CSSNRUTdebug, "[%s()] FW_CSSNR_SEGM_GAIN1=%d\n", __FUNCTION__,
                 db_cssnr.FW_CSSNR_SEGM_GAIN1);
    CSSNR_LOG_IF(CSSNRUTdebug, "[%s()] FW_CSSNR_SEGM_GAIN2=%d\n", __FUNCTION__,
                 db_cssnr.FW_CSSNR_SEGM_GAIN2);
    CSSNR_LOG_IF(CSSNRUTdebug, "[%s()] FW_CSSNR_SEGM_GAIN3=%d\n", __FUNCTION__,
                 db_cssnr.FW_CSSNR_SEGM_GAIN3);
    CSSNR_LOG_IF(CSSNRUTdebug, "[%s()] FW_CSSNR_SEGM_GAIN4=%d\n", __FUNCTION__,
                 db_cssnr.FW_CSSNR_SEGM_GAIN4);
    CSSNR_LOG_IF(CSSNRUTdebug, "[%s()] FW_CSSNR_SEGM_GAIN5=%d\n", __FUNCTION__,
                 db_cssnr.FW_CSSNR_SEGM_GAIN5);
  }

  // Check if AI Seg is valid
  if ((!cssnr_in_struct.fw_cssnr_flag) ||
      (!cssnr_in_struct.aiseg_info.AISEG_FLAG) || (!db_cssnr.FW_CSSNR_EN)) {
    CSSNR_LOG_IF(CSSNRdebug,
                 "[%s()] Don't do FW_CSSNR!\n"
                 "fw_cssnr_flag = %d\n"
                 "aiseg_info.AISEG_FLAG = %d\n"
                 "db_cssnr.FW_CSSNR_EN = %d\n",
                 __FUNCTION__, cssnr_in_struct.fw_cssnr_flag,
                 cssnr_in_struct.aiseg_info.AISEG_FLAG, db_cssnr.FW_CSSNR_EN);

    return;
  }

  // Do FW_CSSNR, set SNR_SEGM_LINK = 1
  cssnr_hw_param.SNR_SEGM_CON.bits.SNR_SEGM_LINK = 1;
  CSSNR_LOG_IF(CSSNRdebug, "[%s()] SNR_SEGM_LINK=%d\n", __FUNCTION__,
               cssnr_hw_param.SNR_SEGM_CON.bits.SNR_SEGM_LINK);

  // 3x3 low-pass filtering
  const uint16_t lpf3x3[3][3] = {{1, 2, 1}, {2, 4, 2}, {1, 2, 1}};
#if DEBUG_CSSNR_NEON
  uint8_t* strength_map_neon_output =
      reinterpret_cast<uint8_t*>(malloc(ht * wd * sizeof(uint8_t)));
  if (strength_map_neon_output == NULL) {
    CSSNR_LOG_IF(CSSNRdebug, "[%s()] strength_map_neon_output is NULL\n",
                 __FUNCTION__);
    return;
  }
#endif

  // C solution
#if !ENABLE_CSSNR_NEON || DEBUG_CSSNR_NEON
  for (int i = 0; i < ht; ++i) {
    for (int j = 0; j < wd; ++j) {
      int idx = i * wd + j;
      uint16_t gain = UNIT_GAIN;
      uint16_t cv_thl = 0, cv_thh = 255;
      MBOOL isSelClass = false;

      if (segmMap[idx] == 0) {  // background
        gain = UNIT_GAIN;
        cv_thl = 0;
        cv_thh = 255;
        strength_map_tmp[idx] = gain;
        isSelClass = false;
      } else if (segmMap[idx] == db_cssnr.FW_CSSNR_SEGM_CLASS1) {
        gain = db_cssnr.FW_CSSNR_SEGM_GAIN1;
        cv_thl = db_cssnr.FW_CSSNR_SEGM_CV_THL1;
        cv_thh = db_cssnr.FW_CSSNR_SEGM_CV_THH1;
        isSelClass = true;
      } else if (segmMap[idx] == db_cssnr.FW_CSSNR_SEGM_CLASS2) {
        gain = db_cssnr.FW_CSSNR_SEGM_GAIN2;
        cv_thl = db_cssnr.FW_CSSNR_SEGM_CV_THL2;
        cv_thh = db_cssnr.FW_CSSNR_SEGM_CV_THH2;
        isSelClass = true;
      } else if (segmMap[idx] == db_cssnr.FW_CSSNR_SEGM_CLASS3) {
        gain = db_cssnr.FW_CSSNR_SEGM_GAIN3;
        cv_thl = db_cssnr.FW_CSSNR_SEGM_CV_THL3;
        cv_thh = db_cssnr.FW_CSSNR_SEGM_CV_THH3;
        isSelClass = true;
      } else if (segmMap[idx] == db_cssnr.FW_CSSNR_SEGM_CLASS4) {
        gain = db_cssnr.FW_CSSNR_SEGM_GAIN4;
        cv_thl = db_cssnr.FW_CSSNR_SEGM_CV_THL4;
        cv_thh = db_cssnr.FW_CSSNR_SEGM_CV_THH4;
        isSelClass = true;
      } else if (segmMap[idx] == db_cssnr.FW_CSSNR_SEGM_CLASS5) {
        gain = db_cssnr.FW_CSSNR_SEGM_GAIN5;
        cv_thl = db_cssnr.FW_CSSNR_SEGM_CV_THL5;
        cv_thh = db_cssnr.FW_CSSNR_SEGM_CV_THH5;
        isSelClass = true;
      } else if (segmMap[idx] == db_cssnr.FW_CSSNR_SEGM_CLASS6) {
        gain = db_cssnr.FW_CSSNR_SEGM_GAIN6;
        cv_thl = db_cssnr.FW_CSSNR_SEGM_CV_THL6;
        cv_thh = db_cssnr.FW_CSSNR_SEGM_CV_THH6;
        isSelClass = true;
      } else if (segmMap[idx] == db_cssnr.FW_CSSNR_SEGM_CLASS7) {
        gain = db_cssnr.FW_CSSNR_SEGM_GAIN7;
        cv_thl = db_cssnr.FW_CSSNR_SEGM_CV_THL7;
        cv_thh = db_cssnr.FW_CSSNR_SEGM_CV_THH7;
        isSelClass = true;
      } else if (segmMap[idx] == db_cssnr.FW_CSSNR_SEGM_CLASS8) {
        gain = db_cssnr.FW_CSSNR_SEGM_GAIN8;
        cv_thl = db_cssnr.FW_CSSNR_SEGM_CV_THL8;
        cv_thh = db_cssnr.FW_CSSNR_SEGM_CV_THH8;
        isSelClass = true;
      } else if (segmMap[idx] == db_cssnr.FW_CSSNR_SEGM_CLASS9) {
        gain = db_cssnr.FW_CSSNR_SEGM_GAIN9;
        cv_thl = db_cssnr.FW_CSSNR_SEGM_CV_THL9;
        cv_thh = db_cssnr.FW_CSSNR_SEGM_CV_THH9;
        isSelClass = true;
      } else if (segmMap[idx] == db_cssnr.FW_CSSNR_SEGM_CLASS10) {
        gain = db_cssnr.FW_CSSNR_SEGM_GAIN10;
        cv_thl = db_cssnr.FW_CSSNR_SEGM_CV_THL10;
        cv_thh = db_cssnr.FW_CSSNR_SEGM_CV_THH10;
        isSelClass = true;
      } else if (segmMap[idx] == db_cssnr.FW_CSSNR_SEGM_CLASS11) {
        gain = db_cssnr.FW_CSSNR_SEGM_GAIN11;
        cv_thl = db_cssnr.FW_CSSNR_SEGM_CV_THL11;
        cv_thh = db_cssnr.FW_CSSNR_SEGM_CV_THH11;
        isSelClass = true;
      } else if (segmMap[idx] == db_cssnr.FW_CSSNR_SEGM_CLASS12) {
        gain = db_cssnr.FW_CSSNR_SEGM_GAIN12;
        cv_thl = db_cssnr.FW_CSSNR_SEGM_CV_THL12;
        cv_thh = db_cssnr.FW_CSSNR_SEGM_CV_THH12;
        isSelClass = true;
      } else if (segmMap[idx] == db_cssnr.FW_CSSNR_SEGM_CLASS13) {
        gain = db_cssnr.FW_CSSNR_SEGM_GAIN13;
        cv_thl = db_cssnr.FW_CSSNR_SEGM_CV_THL13;
        cv_thh = db_cssnr.FW_CSSNR_SEGM_CV_THH13;
        isSelClass = true;
      } else if (segmMap[idx] == db_cssnr.FW_CSSNR_SEGM_CLASS14) {
        gain = db_cssnr.FW_CSSNR_SEGM_GAIN14;
        cv_thl = db_cssnr.FW_CSSNR_SEGM_CV_THL14;
        cv_thh = db_cssnr.FW_CSSNR_SEGM_CV_THH14;
        isSelClass = true;
      } else if (segmMap[idx] == db_cssnr.FW_CSSNR_SEGM_CLASS15) {
        gain = db_cssnr.FW_CSSNR_SEGM_GAIN15;
        cv_thl = db_cssnr.FW_CSSNR_SEGM_CV_THL15;
        cv_thh = db_cssnr.FW_CSSNR_SEGM_CV_THH15;
        isSelClass = true;
      } else if (segmMap[idx] == db_cssnr.FW_CSSNR_SEGM_CLASS16) {
        gain = db_cssnr.FW_CSSNR_SEGM_GAIN16;
        cv_thl = db_cssnr.FW_CSSNR_SEGM_CV_THL16;
        cv_thh = db_cssnr.FW_CSSNR_SEGM_CV_THH16;
        isSelClass = true;
      } else {
        gain = UNIT_GAIN;
        cv_thl = 0;
        cv_thh = 255;
        strength_map_tmp[idx] = gain;
        isSelClass = false;
      }

      if (isSelClass) {
        if (confMap[idx] <= cv_thl) {
          strength_map_tmp[idx] = UNIT_GAIN;
        } else if (confMap[idx] >= cv_thh) {
          strength_map_tmp[idx] = gain;
        } else {
          float gainOffset = ((static_cast<float>(gain - UNIT_GAIN) *
                               (confMap[idx] - cv_thl)) /
                              (cv_thh - cv_thl));
          strength_map_tmp[idx] =
              (gainOffset > 0) ? (uint8_t)(gainOffset + 0.5f) + UNIT_GAIN
                               : (uint8_t)(gainOffset - 0.5f) + UNIT_GAIN;
        }
      }
    }
  }

  for (int i = 0; i < ht; ++i) {
    for (int j = 0; j < wd; ++j) {
      int idx = i * wd + j;
      uint16_t tmpGain = 0;
      for (int k = -1; k <= 1; ++k) {
        int ci = CLIP(i + k, 0, ht - 1);
        for (int l = -1; l <= 1; ++l) {
          int cj = CLIP(j + l, 0, wd - 1);
          int cidx = ci * wd + cj;
          tmpGain += (uint16_t)strength_map_tmp[cidx] * lpf3x3[k + 1][l + 1];
        }
      }
      strength_map[idx] = (uint8_t)((tmpGain + 8) >> 4);
    }
  }
#endif

  // NEON solution
#if ENABLE_CSSNR_NEON || DEBUG_CSSNR_NEON
  unsigned char gain_tbl[32];
  unsigned char thl_tbl[32];
  unsigned char thh_tbl[32];

  memset(gain_tbl, UNIT_GAIN, sizeof(gain_tbl));
  memset(thl_tbl, 0, sizeof(thl_tbl));
  memset(thh_tbl, 255, sizeof(thh_tbl));
#define SETUP_TBL(N)                            \
  if (db_cssnr.FW_CSSNR_SEGM_CLASS##N > 0 &&    \
      db_cssnr.FW_CSSNR_SEGM_CLASS##N < 32) {   \
    gain_tbl[db_cssnr.FW_CSSNR_SEGM_CLASS##N] = \
        db_cssnr.FW_CSSNR_SEGM_GAIN##N;         \
    thl_tbl[db_cssnr.FW_CSSNR_SEGM_CLASS##N] =  \
        db_cssnr.FW_CSSNR_SEGM_CV_THL##N;       \
    thh_tbl[db_cssnr.FW_CSSNR_SEGM_CLASS##N] =  \
        db_cssnr.FW_CSSNR_SEGM_CV_THH##N;       \
  }

  SETUP_TBL(1)
  SETUP_TBL(2)
  SETUP_TBL(3)
  SETUP_TBL(4)
  SETUP_TBL(5)
  SETUP_TBL(6)
  SETUP_TBL(7)
  SETUP_TBL(8)
  SETUP_TBL(9)
  SETUP_TBL(10)
  SETUP_TBL(11)
  SETUP_TBL(12)
  SETUP_TBL(13)
  SETUP_TBL(14)
  SETUP_TBL(15)
  SETUP_TBL(16)

  const uint8x16x2_t v_gain_tbl = vld1q_u8_x2(&gain_tbl[0]);
  const uint8x16x2_t v_thl_tbl = vld1q_u8_x2(&thl_tbl[0]);
  const uint8x16x2_t v_thh_tbl = vld1q_u8_x2(&thh_tbl[0]);

  const int8x16_t v_gain_constant_8x16 = vdupq_n_s8(UNIT_GAIN);
  const int16x8_t v_gain_constant_16x8 = vdupq_n_s16(UNIT_GAIN);

  int wdMultipleOf16 = (wd >> 4) << 4;
  int wdRemainder = wd & 0xF;

  for (int i = 0; i < ht; ++i) {
    int idx = i * wd;
    for (int j = 0; j < wdMultipleOf16; j += 16) {
      uint8x16_t v_segm = vld1q_u8(&segmMap[idx]);
      uint8x16_t v_conf = vld1q_u8(&confMap[idx]);

      uint8x16_t v_gain = vqtbl2q_u8(v_gain_tbl, v_segm);
      uint8x16_t v_thl = vqtbl2q_u8(v_thl_tbl, v_segm);
      uint8x16_t v_thh = vqtbl2q_u8(v_thh_tbl, v_segm);

      v_conf = vmaxq_u8(v_conf, v_thl);
      v_conf = vminq_u8(v_conf, v_thh);

      uint16x8_t v_gain_16x8_lo = vmovl_u8(vget_low_u8(v_gain));
      uint16x8_t v_gain_16x8_hi = vmovl_high_u8(v_gain);

      int16x8_t v_gain_sub_lo = vsubq_s16(vreinterpretq_s16_u16(v_gain_16x8_lo),
                                          v_gain_constant_16x8);
      int16x8_t v_gain_sub_hi = vsubq_s16(vreinterpretq_s16_u16(v_gain_16x8_hi),
                                          v_gain_constant_16x8);

      int16x8_t v_conf_sub_lo = vreinterpretq_s16_u16(
          vsubl_u8(vget_low_u8(v_conf), vget_low_u8(v_thl)));
      int16x8_t v_conf_sub_hi =
          vreinterpretq_s16_u16(vsubl_high_u8(v_conf, v_thl));

      int16x8_t v_thh_sub_lo = vreinterpretq_s16_u16(
          vsubl_u8(vget_low_u8(v_thh), vget_low_u8(v_thl)));
      int16x8_t v_thh_sub_hi =
          vreinterpretq_s16_u16(vsubl_high_u8(v_thh, v_thl));

      int32x4_t v_gain_mul[4];
      int32x4_t v_thh_sub[4];
      float32x4_t v_gain_mul_f[4];
      float32x4_t v_thh_sub_f[4];

      v_gain_mul[0] =
          vmull_s16(vget_low_s16(v_gain_sub_lo), vget_low_s16(v_conf_sub_lo));
      v_gain_mul[1] = vmull_high_s16(v_gain_sub_lo, v_conf_sub_lo);
      v_gain_mul[2] =
          vmull_s16(vget_low_s16(v_gain_sub_hi), vget_low_s16(v_conf_sub_hi));
      v_gain_mul[3] = vmull_high_s16(v_gain_sub_hi, v_conf_sub_hi);

      v_thh_sub[0] = vmovl_s16(vget_low_s16(v_thh_sub_lo));
      v_thh_sub[1] = vmovl_high_s16(v_thh_sub_lo);
      v_thh_sub[2] = vmovl_s16(vget_low_s16(v_thh_sub_hi));
      v_thh_sub[3] = vmovl_high_s16(v_thh_sub_hi);

      v_gain_mul_f[0] = vcvtq_f32_s32(v_gain_mul[0]);
      v_gain_mul_f[1] = vcvtq_f32_s32(v_gain_mul[1]);
      v_gain_mul_f[2] = vcvtq_f32_s32(v_gain_mul[2]);
      v_gain_mul_f[3] = vcvtq_f32_s32(v_gain_mul[3]);

      v_thh_sub_f[0] = vcvtq_f32_s32(v_thh_sub[0]);
      v_thh_sub_f[1] = vcvtq_f32_s32(v_thh_sub[1]);
      v_thh_sub_f[2] = vcvtq_f32_s32(v_thh_sub[2]);
      v_thh_sub_f[3] = vcvtq_f32_s32(v_thh_sub[3]);

      v_gain_mul_f[0] = vdivq_f32(v_gain_mul_f[0], v_thh_sub_f[0]);
      v_gain_mul_f[1] = vdivq_f32(v_gain_mul_f[1], v_thh_sub_f[1]);
      v_gain_mul_f[2] = vdivq_f32(v_gain_mul_f[2], v_thh_sub_f[2]);
      v_gain_mul_f[3] = vdivq_f32(v_gain_mul_f[3], v_thh_sub_f[3]);

      v_gain_mul[0] = vcvtaq_s32_f32(v_gain_mul_f[0]);
      v_gain_mul[1] = vcvtaq_s32_f32(v_gain_mul_f[1]);
      v_gain_mul[2] = vcvtaq_s32_f32(v_gain_mul_f[2]);
      v_gain_mul[3] = vcvtaq_s32_f32(v_gain_mul_f[3]);

      int16x8_t v_gain_mul_16x8[2];
      int16x4_t v_gain_mul_temp0 = vmovn_s32(v_gain_mul[0]);
      v_gain_mul_16x8[0] = vmovn_high_s32(v_gain_mul_temp0, v_gain_mul[1]);
      int16x4_t v_gain_mul_temp1 = vmovn_s32(v_gain_mul[2]);
      v_gain_mul_16x8[1] = vmovn_high_s32(v_gain_mul_temp1, v_gain_mul[3]);

      v_gain_mul_16x8[0] = vaddq_s16(v_gain_mul_16x8[0], v_gain_constant_16x8);
      v_gain_mul_16x8[1] = vaddq_s16(v_gain_mul_16x8[1], v_gain_constant_16x8);

      uint8x16_t v_result;
      uint8x8_t v_gain_temp0 =
          vmovn_u16(vreinterpretq_u16_s16(v_gain_mul_16x8[0]));
      v_result = vmovn_high_u16(v_gain_temp0,
                                vreinterpretq_u16_s16(v_gain_mul_16x8[1]));

      vst1q_u8(&strength_map_tmp[idx], v_result);
      idx += 16;
    }

    if (wdRemainder > 0) {
      for (int j = wdMultipleOf16; j < wd; ++j) {
        int idx = i * wd + j;
        uint16_t gain = UNIT_GAIN;
        uint16_t cv_thl = 0, cv_thh = 255;
        MBOOL isSelClass = false;

        if (segmMap[idx] == 0) {  // background
          gain = UNIT_GAIN;
          cv_thl = 0;
          cv_thh = 255;
          strength_map_tmp[idx] = gain;
          isSelClass = false;
        } else if (segmMap[idx] == db_cssnr.FW_CSSNR_SEGM_CLASS1) {
          gain = db_cssnr.FW_CSSNR_SEGM_GAIN1;
          cv_thl = db_cssnr.FW_CSSNR_SEGM_CV_THL1;
          cv_thh = db_cssnr.FW_CSSNR_SEGM_CV_THH1;
          isSelClass = true;
        } else if (segmMap[idx] == db_cssnr.FW_CSSNR_SEGM_CLASS2) {
          gain = db_cssnr.FW_CSSNR_SEGM_GAIN2;
          cv_thl = db_cssnr.FW_CSSNR_SEGM_CV_THL2;
          cv_thh = db_cssnr.FW_CSSNR_SEGM_CV_THH2;
          isSelClass = true;
        } else if (segmMap[idx] == db_cssnr.FW_CSSNR_SEGM_CLASS3) {
          gain = db_cssnr.FW_CSSNR_SEGM_GAIN3;
          cv_thl = db_cssnr.FW_CSSNR_SEGM_CV_THL3;
          cv_thh = db_cssnr.FW_CSSNR_SEGM_CV_THH3;
          isSelClass = true;
        } else if (segmMap[idx] == db_cssnr.FW_CSSNR_SEGM_CLASS4) {
          gain = db_cssnr.FW_CSSNR_SEGM_GAIN4;
          cv_thl = db_cssnr.FW_CSSNR_SEGM_CV_THL4;
          cv_thh = db_cssnr.FW_CSSNR_SEGM_CV_THH4;
          isSelClass = true;
        } else if (segmMap[idx] == db_cssnr.FW_CSSNR_SEGM_CLASS5) {
          gain = db_cssnr.FW_CSSNR_SEGM_GAIN5;
          cv_thl = db_cssnr.FW_CSSNR_SEGM_CV_THL5;
          cv_thh = db_cssnr.FW_CSSNR_SEGM_CV_THH5;
          isSelClass = true;
        } else if (segmMap[idx] == db_cssnr.FW_CSSNR_SEGM_CLASS6) {
          gain = db_cssnr.FW_CSSNR_SEGM_GAIN6;
          cv_thl = db_cssnr.FW_CSSNR_SEGM_CV_THL6;
          cv_thh = db_cssnr.FW_CSSNR_SEGM_CV_THH6;
          isSelClass = true;
        } else if (segmMap[idx] == db_cssnr.FW_CSSNR_SEGM_CLASS7) {
          gain = db_cssnr.FW_CSSNR_SEGM_GAIN7;
          cv_thl = db_cssnr.FW_CSSNR_SEGM_CV_THL7;
          cv_thh = db_cssnr.FW_CSSNR_SEGM_CV_THH7;
          isSelClass = true;
        } else if (segmMap[idx] == db_cssnr.FW_CSSNR_SEGM_CLASS8) {
          gain = db_cssnr.FW_CSSNR_SEGM_GAIN8;
          cv_thl = db_cssnr.FW_CSSNR_SEGM_CV_THL8;
          cv_thh = db_cssnr.FW_CSSNR_SEGM_CV_THH8;
          isSelClass = true;
        } else if (segmMap[idx] == db_cssnr.FW_CSSNR_SEGM_CLASS9) {
          gain = db_cssnr.FW_CSSNR_SEGM_GAIN9;
          cv_thl = db_cssnr.FW_CSSNR_SEGM_CV_THL9;
          cv_thh = db_cssnr.FW_CSSNR_SEGM_CV_THH9;
          isSelClass = true;
        } else if (segmMap[idx] == db_cssnr.FW_CSSNR_SEGM_CLASS10) {
          gain = db_cssnr.FW_CSSNR_SEGM_GAIN10;
          cv_thl = db_cssnr.FW_CSSNR_SEGM_CV_THL10;
          cv_thh = db_cssnr.FW_CSSNR_SEGM_CV_THH10;
          isSelClass = true;
        } else if (segmMap[idx] == db_cssnr.FW_CSSNR_SEGM_CLASS11) {
          gain = db_cssnr.FW_CSSNR_SEGM_GAIN11;
          cv_thl = db_cssnr.FW_CSSNR_SEGM_CV_THL11;
          cv_thh = db_cssnr.FW_CSSNR_SEGM_CV_THH11;
          isSelClass = true;
        } else if (segmMap[idx] == db_cssnr.FW_CSSNR_SEGM_CLASS12) {
          gain = db_cssnr.FW_CSSNR_SEGM_GAIN12;
          cv_thl = db_cssnr.FW_CSSNR_SEGM_CV_THL12;
          cv_thh = db_cssnr.FW_CSSNR_SEGM_CV_THH12;
          isSelClass = true;
        } else if (segmMap[idx] == db_cssnr.FW_CSSNR_SEGM_CLASS13) {
          gain = db_cssnr.FW_CSSNR_SEGM_GAIN13;
          cv_thl = db_cssnr.FW_CSSNR_SEGM_CV_THL13;
          cv_thh = db_cssnr.FW_CSSNR_SEGM_CV_THH13;
          isSelClass = true;
        } else if (segmMap[idx] == db_cssnr.FW_CSSNR_SEGM_CLASS14) {
          gain = db_cssnr.FW_CSSNR_SEGM_GAIN14;
          cv_thl = db_cssnr.FW_CSSNR_SEGM_CV_THL14;
          cv_thh = db_cssnr.FW_CSSNR_SEGM_CV_THH14;
          isSelClass = true;
        } else if (segmMap[idx] == db_cssnr.FW_CSSNR_SEGM_CLASS15) {
          gain = db_cssnr.FW_CSSNR_SEGM_GAIN15;
          cv_thl = db_cssnr.FW_CSSNR_SEGM_CV_THL15;
          cv_thh = db_cssnr.FW_CSSNR_SEGM_CV_THH15;
          isSelClass = true;
        } else if (segmMap[idx] == db_cssnr.FW_CSSNR_SEGM_CLASS16) {
          gain = db_cssnr.FW_CSSNR_SEGM_GAIN16;
          cv_thl = db_cssnr.FW_CSSNR_SEGM_CV_THL16;
          cv_thh = db_cssnr.FW_CSSNR_SEGM_CV_THH16;
          isSelClass = true;
        } else {
          gain = UNIT_GAIN;
          cv_thl = 0;
          cv_thh = 255;
          strength_map_tmp[idx] = gain;
          isSelClass = false;
        }

        if (isSelClass) {
          if (confMap[idx] <= cv_thl) {
            strength_map_tmp[idx] = UNIT_GAIN;
          } else if (confMap[idx] >= cv_thh) {
            strength_map_tmp[idx] = gain;
          } else {
            float gainOffset = ((static_cast<float>(gain - UNIT_GAIN) *
                                 (confMap[idx] - cv_thl)) /
                                (cv_thh - cv_thl));
            strength_map_tmp[idx] =
                (gainOffset > 0) ? (uint8_t)(gainOffset + 0.5f) + UNIT_GAIN
                                 : (uint8_t)(gainOffset - 0.5f) + UNIT_GAIN;
          }
        }
      }
    }
  }

  const uint8x16_t v_lpf3x3_1 = vdupq_n_u8(1);
  const uint8x16_t v_lpf3x3_2 = vdupq_n_u8(2);
  const uint8x16_t v_lpf3x3_4 = vdupq_n_u8(4);
  // 1 2 1
  // 2 4 2
  // 1 2 1

  for (int i = 0; i < ht; ++i) {
    int top = MAX(i - 1, 0);
    int bot = MIN(i + 1, ht - 1);
    int top_row = top * wd;
    int cur_row = i * wd;
    int bot_row = bot * wd;

    for (int j = 0; j < wdMultipleOf16; j += 16) {
      // 0 1 2
      // 3 4 5
      // 6 7 8
      uint8x16_t v_input[9];
      uint16x8_t v_tmpGain_lo;
      uint16x8_t v_tmpGain_hi;

      int lft = MAX(j - 1, 0);
      int rgt = MIN(j + 16, wd - 1);

      int top_lft_idx = top_row + lft;
      int top_idx = top_row + j;
      int top_rgt_idx = top_row + rgt;
      int cur_lft_idx = cur_row + lft;
      int cur_idx = cur_row + j;
      int cur_rgt_idx = cur_row + rgt;
      int bot_lft_idx = bot_row + lft;
      int bot_idx = bot_row + j;
      int bot_rgt_idx = bot_row + rgt;

      v_input[4] = vld1q_u8(&strength_map_tmp[cur_idx]);
      v_input[1] = vld1q_u8(&strength_map_tmp[top_idx]);
      v_input[7] = vld1q_u8(&strength_map_tmp[bot_idx]);
      v_input[0] =
          vld1q_lane_u8(&strength_map_tmp[top_lft_idx], v_input[0], 15);
      v_input[2] = vld1q_lane_u8(&strength_map_tmp[top_rgt_idx], v_input[2], 0);
      v_input[3] =
          vld1q_lane_u8(&strength_map_tmp[cur_lft_idx], v_input[3], 15);
      v_input[5] = vld1q_lane_u8(&strength_map_tmp[cur_rgt_idx], v_input[5], 0);
      v_input[6] =
          vld1q_lane_u8(&strength_map_tmp[bot_lft_idx], v_input[6], 15);
      v_input[8] = vld1q_lane_u8(&strength_map_tmp[bot_rgt_idx], v_input[8], 0);

      v_input[0] = vextq_u8(v_input[0], v_input[1], 15);
      v_input[2] = vextq_u8(v_input[1], v_input[2], 1);
      v_input[3] = vextq_u8(v_input[3], v_input[4], 15);
      v_input[5] = vextq_u8(v_input[4], v_input[5], 1);
      v_input[6] = vextq_u8(v_input[6], v_input[7], 15);
      v_input[8] = vextq_u8(v_input[7], v_input[8], 1);

      v_tmpGain_lo = vmull_u8(vget_low_u8(v_input[0]), vget_low_u8(v_lpf3x3_1));
      v_tmpGain_hi = vmull_high_u8(v_input[0], v_lpf3x3_1);
      v_tmpGain_lo = vmlal_u8(v_tmpGain_lo, vget_low_u8(v_input[1]),
                              vget_low_u8(v_lpf3x3_2));
      v_tmpGain_hi = vmlal_high_u8(v_tmpGain_hi, v_input[1], v_lpf3x3_2);
      v_tmpGain_lo = vmlal_u8(v_tmpGain_lo, vget_low_u8(v_input[2]),
                              vget_low_u8(v_lpf3x3_1));
      v_tmpGain_hi = vmlal_high_u8(v_tmpGain_hi, v_input[2], v_lpf3x3_1);

      v_tmpGain_lo = vmlal_u8(v_tmpGain_lo, vget_low_u8(v_input[3]),
                              vget_low_u8(v_lpf3x3_2));
      v_tmpGain_hi = vmlal_high_u8(v_tmpGain_hi, v_input[3], v_lpf3x3_2);
      v_tmpGain_lo = vmlal_u8(v_tmpGain_lo, vget_low_u8(v_input[4]),
                              vget_low_u8(v_lpf3x3_4));
      v_tmpGain_hi = vmlal_high_u8(v_tmpGain_hi, v_input[4], v_lpf3x3_4);
      v_tmpGain_lo = vmlal_u8(v_tmpGain_lo, vget_low_u8(v_input[5]),
                              vget_low_u8(v_lpf3x3_2));
      v_tmpGain_hi = vmlal_high_u8(v_tmpGain_hi, v_input[5], v_lpf3x3_2);

      v_tmpGain_lo = vmlal_u8(v_tmpGain_lo, vget_low_u8(v_input[6]),
                              vget_low_u8(v_lpf3x3_1));
      v_tmpGain_hi = vmlal_high_u8(v_tmpGain_hi, v_input[6], v_lpf3x3_1);
      v_tmpGain_lo = vmlal_u8(v_tmpGain_lo, vget_low_u8(v_input[7]),
                              vget_low_u8(v_lpf3x3_2));
      v_tmpGain_hi = vmlal_high_u8(v_tmpGain_hi, v_input[7], v_lpf3x3_2);
      v_tmpGain_lo = vmlal_u8(v_tmpGain_lo, vget_low_u8(v_input[8]),
                              vget_low_u8(v_lpf3x3_1));
      v_tmpGain_hi = vmlal_high_u8(v_tmpGain_hi, v_input[8], v_lpf3x3_1);

      uint8x8_t v_tmpGain_8x8_lo = vrshrn_n_u16(v_tmpGain_lo, 4);
      uint8x16_t result = vrshrn_high_n_u16(v_tmpGain_8x8_lo, v_tmpGain_hi, 4);
#if DEBUG_CSSNR_NEON
      vst1q_u8(&strength_map_neon_output[cur_idx], result);
#else
      vst1q_u8(&strength_map[cur_idx], result);
#endif
    }

    if (wdRemainder > 0) {
      for (int j = wdMultipleOf16; j < wd; ++j) {
        int idx = i * wd + j;
        uint16_t tmpGain = 0;
        for (int k = -1; k <= 1; ++k) {
          int ci = CLIP(i + k, 0, ht - 1);
          for (int l = -1; l <= 1; ++l) {
            int cj = CLIP(j + l, 0, wd - 1);
            int cidx = ci * wd + cj;
            tmpGain += (uint16_t)strength_map_tmp[cidx] * lpf3x3[k + 1][l + 1];
          }
        }
#if DEBUG_CSSNR_NEON
        strength_map_neon_output[idx] = (uint8_t)((tmpGain + 8) >> 4);
#else
        strength_map[idx] = (uint8_t)((tmpGain + 8) >> 4);
#endif
      }
    }
  }
#endif

#if DEBUG_CSSNR_NEON
  if (strength_map_neon_output) {
    int bit_true = 1;
    for (int i = 0; i < ht; i++) {
      for (int j = 0; j < wd; j++) {
        int idx = i * wd + j;
        if (strength_map_neon_output[idx] != strength_map[idx])
          bit_true = 0;
      }
    }

    if (bit_true == 1)
      CSSNR_LOG_IF(CSSNRdebug, "[%s()] NEON solution bit-true\n", __FUNCTION__);
    else
      CSSNR_LOG_IF(CSSNRdebug, "[%s()] NEON solution not bit-true\n",
                   __FUNCTION__);

    free(strength_map_neon_output);
  }
#endif

  /*
   * Update required HW registers
   */
  cssnr_hw_param.SNR_SEGM_CON.bits.SNR_SEGM1_EN = 1;
  cssnr_hw_param.SNR_SEGM1_G.bits.SNR_SEGM1_GAIN_THH = 255;
  cssnr_hw_param.SNR_SEGM1_G.bits.SNR_SEGM1_GAIN_THL = 0;
  cssnr_hw_param.SNR_SEGM1_G.bits.SNR_SEGM1_GAIN_THSL = 40;
  cssnr_hw_param.SNR_SEGM1_U.bits.SNR_SEGM1_U_THH = 255;
  cssnr_hw_param.SNR_SEGM1_U.bits.SNR_SEGM1_U_THL = 0;
  cssnr_hw_param.SNR_SEGM1_U.bits.SNR_SEGM1_U_THSL = 40;
  cssnr_hw_param.SNR_SEGM1_V.bits.SNR_SEGM1_V_THH = 255;
  cssnr_hw_param.SNR_SEGM1_V.bits.SNR_SEGM1_V_THL = 0;
  cssnr_hw_param.SNR_SEGM1_V.bits.SNR_SEGM1_V_THSL = 40;
  cssnr_hw_param.SNR_SEGM1_Y.bits.SNR_SEGM1_Y_THH = 255;
  cssnr_hw_param.SNR_SEGM1_Y.bits.SNR_SEGM1_Y_THL = 0;
  cssnr_hw_param.SNR_SEGM1_Y.bits.SNR_SEGM1_Y_THSL = 40;

  CSSNR_LOG_IF(CSSNRUTdebug, "[%s()] SNR_SEGM1_EN=%d\n", __FUNCTION__,
               cssnr_hw_param.SNR_SEGM_CON.bits.SNR_SEGM1_EN);

  /*
   * Set sw_tag value
   */
  if (exif_info) {
    CSSNR_LOG_IF(CSSNRdebug, "[%s()] Exif_info = True\n", __FUNCTION__);
    exif_info->SW_CSSNR_EN = db_cssnr.FW_CSSNR_EN;
    exif_info->SW_CSSNR_VER = db_cssnr.FW_CSSNR_VER;
    exif_info->SW_CSSNR_GLOBAL_GAIN = db_cssnr.FW_CSSNR_GLOBAL_GAIN;
    exif_info->SW_CSSNR_SEGM_CLASS1 = db_cssnr.FW_CSSNR_SEGM_CLASS1;
    exif_info->SW_CSSNR_SEGM_GAIN1 = db_cssnr.FW_CSSNR_SEGM_GAIN1;
    exif_info->SW_CSSNR_SEGM_CV_THH1 = db_cssnr.FW_CSSNR_SEGM_CV_THH1;
    exif_info->SW_CSSNR_SEGM_CV_THL1 = db_cssnr.FW_CSSNR_SEGM_CV_THL1;
    exif_info->SW_CSSNR_SEGM_CLASS2 = db_cssnr.FW_CSSNR_SEGM_CLASS2;
    exif_info->SW_CSSNR_SEGM_GAIN2 = db_cssnr.FW_CSSNR_SEGM_GAIN2;
    exif_info->SW_CSSNR_SEGM_CV_THH2 = db_cssnr.FW_CSSNR_SEGM_CV_THH2;
    exif_info->SW_CSSNR_SEGM_CV_THL2 = db_cssnr.FW_CSSNR_SEGM_CV_THL2;
    exif_info->SW_CSSNR_SEGM_CLASS3 = db_cssnr.FW_CSSNR_SEGM_CLASS3;
    exif_info->SW_CSSNR_SEGM_GAIN3 = db_cssnr.FW_CSSNR_SEGM_GAIN3;
    exif_info->SW_CSSNR_SEGM_CV_THH3 = db_cssnr.FW_CSSNR_SEGM_CV_THH3;
    exif_info->SW_CSSNR_SEGM_CV_THL3 = db_cssnr.FW_CSSNR_SEGM_CV_THL3;
    exif_info->SW_CSSNR_SEGM_CLASS4 = db_cssnr.FW_CSSNR_SEGM_CLASS4;
    exif_info->SW_CSSNR_SEGM_GAIN4 = db_cssnr.FW_CSSNR_SEGM_GAIN4;
    exif_info->SW_CSSNR_SEGM_CV_THH4 = db_cssnr.FW_CSSNR_SEGM_CV_THH4;
    exif_info->SW_CSSNR_SEGM_CV_THL4 = db_cssnr.FW_CSSNR_SEGM_CV_THL4;
    exif_info->SW_CSSNR_SEGM_CLASS5 = db_cssnr.FW_CSSNR_SEGM_CLASS5;
    exif_info->SW_CSSNR_SEGM_GAIN5 = db_cssnr.FW_CSSNR_SEGM_GAIN5;
    exif_info->SW_CSSNR_SEGM_CV_THH5 = db_cssnr.FW_CSSNR_SEGM_CV_THH5;
    exif_info->SW_CSSNR_SEGM_CV_THL5 = db_cssnr.FW_CSSNR_SEGM_CV_THL5;
    exif_info->SW_CSSNR_SEGM_CLASS6 = db_cssnr.FW_CSSNR_SEGM_CLASS6;
    exif_info->SW_CSSNR_SEGM_GAIN6 = db_cssnr.FW_CSSNR_SEGM_GAIN6;
    exif_info->SW_CSSNR_SEGM_CV_THH6 = db_cssnr.FW_CSSNR_SEGM_CV_THH6;
    exif_info->SW_CSSNR_SEGM_CV_THL6 = db_cssnr.FW_CSSNR_SEGM_CV_THL6;
    exif_info->SW_CSSNR_SEGM_CLASS7 = db_cssnr.FW_CSSNR_SEGM_CLASS7;
    exif_info->SW_CSSNR_SEGM_GAIN7 = db_cssnr.FW_CSSNR_SEGM_GAIN7;
    exif_info->SW_CSSNR_SEGM_CV_THH7 = db_cssnr.FW_CSSNR_SEGM_CV_THH7;
    exif_info->SW_CSSNR_SEGM_CV_THL7 = db_cssnr.FW_CSSNR_SEGM_CV_THL7;
    exif_info->SW_CSSNR_SEGM_CLASS8 = db_cssnr.FW_CSSNR_SEGM_CLASS8;
    exif_info->SW_CSSNR_SEGM_GAIN8 = db_cssnr.FW_CSSNR_SEGM_GAIN8;
    exif_info->SW_CSSNR_SEGM_CV_THH8 = db_cssnr.FW_CSSNR_SEGM_CV_THH8;
    exif_info->SW_CSSNR_SEGM_CV_THL8 = db_cssnr.FW_CSSNR_SEGM_CV_THL8;
    exif_info->SW_CSSNR_SEGM_CLASS9 = db_cssnr.FW_CSSNR_SEGM_CLASS9;
    exif_info->SW_CSSNR_SEGM_GAIN9 = db_cssnr.FW_CSSNR_SEGM_GAIN9;
    exif_info->SW_CSSNR_SEGM_CV_THH9 = db_cssnr.FW_CSSNR_SEGM_CV_THH9;
    exif_info->SW_CSSNR_SEGM_CV_THL9 = db_cssnr.FW_CSSNR_SEGM_CV_THL9;
    exif_info->SW_CSSNR_SEGM_CLASS10 = db_cssnr.FW_CSSNR_SEGM_CLASS10;
    exif_info->SW_CSSNR_SEGM_GAIN10 = db_cssnr.FW_CSSNR_SEGM_GAIN10;
    exif_info->SW_CSSNR_SEGM_CV_THH10 = db_cssnr.FW_CSSNR_SEGM_CV_THH10;
    exif_info->SW_CSSNR_SEGM_CV_THL10 = db_cssnr.FW_CSSNR_SEGM_CV_THL10;
    exif_info->SW_CSSNR_SEGM_CLASS11 = db_cssnr.FW_CSSNR_SEGM_CLASS11;
    exif_info->SW_CSSNR_SEGM_GAIN11 = db_cssnr.FW_CSSNR_SEGM_GAIN11;
    exif_info->SW_CSSNR_SEGM_CV_THH11 = db_cssnr.FW_CSSNR_SEGM_CV_THH11;
    exif_info->SW_CSSNR_SEGM_CV_THL11 = db_cssnr.FW_CSSNR_SEGM_CV_THL11;
    exif_info->SW_CSSNR_SEGM_CLASS12 = db_cssnr.FW_CSSNR_SEGM_CLASS12;
    exif_info->SW_CSSNR_SEGM_GAIN12 = db_cssnr.FW_CSSNR_SEGM_GAIN12;
    exif_info->SW_CSSNR_SEGM_CV_THH12 = db_cssnr.FW_CSSNR_SEGM_CV_THH12;
    exif_info->SW_CSSNR_SEGM_CV_THL12 = db_cssnr.FW_CSSNR_SEGM_CV_THL12;
    exif_info->SW_CSSNR_SEGM_CLASS13 = db_cssnr.FW_CSSNR_SEGM_CLASS13;
    exif_info->SW_CSSNR_SEGM_GAIN13 = db_cssnr.FW_CSSNR_SEGM_GAIN13;
    exif_info->SW_CSSNR_SEGM_CV_THH13 = db_cssnr.FW_CSSNR_SEGM_CV_THH13;
    exif_info->SW_CSSNR_SEGM_CV_THL13 = db_cssnr.FW_CSSNR_SEGM_CV_THL13;
    exif_info->SW_CSSNR_SEGM_CLASS14 = db_cssnr.FW_CSSNR_SEGM_CLASS14;
    exif_info->SW_CSSNR_SEGM_GAIN14 = db_cssnr.FW_CSSNR_SEGM_GAIN14;
    exif_info->SW_CSSNR_SEGM_CV_THH14 = db_cssnr.FW_CSSNR_SEGM_CV_THH14;
    exif_info->SW_CSSNR_SEGM_CV_THL14 = db_cssnr.FW_CSSNR_SEGM_CV_THL14;
    exif_info->SW_CSSNR_SEGM_CLASS15 = db_cssnr.FW_CSSNR_SEGM_CLASS15;
    exif_info->SW_CSSNR_SEGM_GAIN15 = db_cssnr.FW_CSSNR_SEGM_GAIN15;
    exif_info->SW_CSSNR_SEGM_CV_THH15 = db_cssnr.FW_CSSNR_SEGM_CV_THH15;
    exif_info->SW_CSSNR_SEGM_CV_THL15 = db_cssnr.FW_CSSNR_SEGM_CV_THL15;
    exif_info->SW_CSSNR_SEGM_CLASS16 = db_cssnr.FW_CSSNR_SEGM_CLASS16;
    exif_info->SW_CSSNR_SEGM_GAIN16 = db_cssnr.FW_CSSNR_SEGM_GAIN16;
    exif_info->SW_CSSNR_SEGM_CV_THH16 = db_cssnr.FW_CSSNR_SEGM_CV_THH16;
    exif_info->SW_CSSNR_SEGM_CV_THL16 = db_cssnr.FW_CSSNR_SEGM_CV_THL16;
    exif_info->SW_CSSNR_SEGM1_RSV1 = db_cssnr.FW_CSSNR_SEGM1_RSV1;
    exif_info->SW_CSSNR_SEGM1_RSV2 = db_cssnr.FW_CSSNR_SEGM1_RSV2;
    exif_info->SW_CSSNR_SEGM1_RSV3 = db_cssnr.FW_CSSNR_SEGM1_RSV3;
    exif_info->SW_CSSNR_SEGM1_RSV4 = db_cssnr.FW_CSSNR_SEGM1_RSV4;
    exif_info->SW_CSSNR_SEGM1_RSV5 = db_cssnr.FW_CSSNR_SEGM1_RSV5;
    exif_info->SW_CSSNR_SEGM1_RSV6 = db_cssnr.FW_CSSNR_SEGM1_RSV6;
    exif_info->SW_CSSNR_SEGM1_RSV7 = db_cssnr.FW_CSSNR_SEGM1_RSV7;
    exif_info->SW_CSSNR_SEGM1_RSV8 = db_cssnr.FW_CSSNR_SEGM1_RSV8;
    exif_info->SW_CSSNR_SEGM1_RSV9 = db_cssnr.FW_CSSNR_SEGM1_RSV9;
    exif_info->SW_CSSNR_SEGM1_RSV10 = db_cssnr.FW_CSSNR_SEGM1_RSV10;
    exif_info->SW_CSSNR_SEGM1_RSV11 = db_cssnr.FW_CSSNR_SEGM1_RSV11;
    exif_info->SW_CSSNR_SEGM1_RSV12 = db_cssnr.FW_CSSNR_SEGM1_RSV12;
    exif_info->SW_CSSNR_SEGM1_RSV13 = db_cssnr.FW_CSSNR_SEGM1_RSV13;
    exif_info->SW_CSSNR_SEGM1_RSV14 = db_cssnr.FW_CSSNR_SEGM1_RSV14;
    exif_info->SW_CSSNR_SEGM1_RSV15 = db_cssnr.FW_CSSNR_SEGM1_RSV15;
    exif_info->SW_CSSNR_SEGM1_RSV16 = db_cssnr.FW_CSSNR_SEGM1_RSV16;
    exif_info->SW_CSSNR_SEGM2_RSV1 = db_cssnr.FW_CSSNR_SEGM2_RSV1;
    exif_info->SW_CSSNR_SEGM2_RSV2 = db_cssnr.FW_CSSNR_SEGM2_RSV2;
    exif_info->SW_CSSNR_SEGM2_RSV3 = db_cssnr.FW_CSSNR_SEGM2_RSV3;
    exif_info->SW_CSSNR_SEGM2_RSV4 = db_cssnr.FW_CSSNR_SEGM2_RSV4;
    exif_info->SW_CSSNR_SEGM2_RSV5 = db_cssnr.FW_CSSNR_SEGM2_RSV5;
    exif_info->SW_CSSNR_SEGM2_RSV6 = db_cssnr.FW_CSSNR_SEGM2_RSV6;
    exif_info->SW_CSSNR_SEGM2_RSV7 = db_cssnr.FW_CSSNR_SEGM2_RSV7;
    exif_info->SW_CSSNR_SEGM2_RSV8 = db_cssnr.FW_CSSNR_SEGM2_RSV8;
    exif_info->SW_CSSNR_SEGM2_RSV9 = db_cssnr.FW_CSSNR_SEGM2_RSV9;
    exif_info->SW_CSSNR_SEGM2_RSV10 = db_cssnr.FW_CSSNR_SEGM2_RSV10;
    exif_info->SW_CSSNR_SEGM2_RSV11 = db_cssnr.FW_CSSNR_SEGM2_RSV11;
    exif_info->SW_CSSNR_SEGM2_RSV12 = db_cssnr.FW_CSSNR_SEGM2_RSV12;
    exif_info->SW_CSSNR_SEGM2_RSV13 = db_cssnr.FW_CSSNR_SEGM2_RSV13;
    exif_info->SW_CSSNR_SEGM2_RSV14 = db_cssnr.FW_CSSNR_SEGM2_RSV14;
    exif_info->SW_CSSNR_SEGM2_RSV15 = db_cssnr.FW_CSSNR_SEGM2_RSV15;
    exif_info->SW_CSSNR_SEGM2_RSV16 = db_cssnr.FW_CSSNR_SEGM2_RSV16;
    exif_info->SW_CSSNR_SEGM3_RSV1 = db_cssnr.FW_CSSNR_SEGM3_RSV1;
    exif_info->SW_CSSNR_SEGM3_RSV2 = db_cssnr.FW_CSSNR_SEGM3_RSV2;
    exif_info->SW_CSSNR_SEGM3_RSV3 = db_cssnr.FW_CSSNR_SEGM3_RSV3;
    exif_info->SW_CSSNR_SEGM3_RSV4 = db_cssnr.FW_CSSNR_SEGM3_RSV4;
    exif_info->SW_CSSNR_SEGM3_RSV5 = db_cssnr.FW_CSSNR_SEGM3_RSV5;
    exif_info->SW_CSSNR_SEGM3_RSV6 = db_cssnr.FW_CSSNR_SEGM3_RSV6;
    exif_info->SW_CSSNR_SEGM3_RSV7 = db_cssnr.FW_CSSNR_SEGM3_RSV7;
    exif_info->SW_CSSNR_SEGM3_RSV8 = db_cssnr.FW_CSSNR_SEGM3_RSV8;
    exif_info->SW_CSSNR_SEGM3_RSV9 = db_cssnr.FW_CSSNR_SEGM3_RSV9;
    exif_info->SW_CSSNR_SEGM3_RSV10 = db_cssnr.FW_CSSNR_SEGM3_RSV10;
    exif_info->SW_CSSNR_SEGM3_RSV11 = db_cssnr.FW_CSSNR_SEGM3_RSV11;
    exif_info->SW_CSSNR_SEGM3_RSV12 = db_cssnr.FW_CSSNR_SEGM3_RSV12;
    exif_info->SW_CSSNR_SEGM3_RSV13 = db_cssnr.FW_CSSNR_SEGM3_RSV13;
    exif_info->SW_CSSNR_SEGM3_RSV14 = db_cssnr.FW_CSSNR_SEGM3_RSV14;
    exif_info->SW_CSSNR_SEGM3_RSV15 = db_cssnr.FW_CSSNR_SEGM3_RSV15;
    exif_info->SW_CSSNR_SEGM3_RSV16 = db_cssnr.FW_CSSNR_SEGM3_RSV16;
  }

  CSSNR_LOG_IF(CSSNRdebug, "[%s()] End FW_CSSNR_CALCULATE\n", __FUNCTION__);
}
