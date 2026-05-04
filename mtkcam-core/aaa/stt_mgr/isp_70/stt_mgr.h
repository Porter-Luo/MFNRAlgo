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

#ifndef AAA_STT_MGR_ISP_70_STT_MGR_H_
#define AAA_STT_MGR_ISP_70_STT_MGR_H_

/* sys & property & std */
#include <math.h>
#include <sys/stat.h>

// V4L2
#include <stt_custom.h>
#include <stat_if.h>
#include <stt_mgr_if.h>

#include <mutex>
#include <memory>
#include <vector>

#define HIST_WIN_CFG_V7_0 (6)

typedef int32_t MRESULT;

typedef struct {
  MINT32 i4R;  // R gain
  MINT32 i4G;  // G gain
  MINT32 i4B;  // B gain
} STT_GAIN_T;

class SttMgr {
  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Ctor/Dtor.
  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  SttMgr(SttMgr const&);
  SttMgr& operator=(SttMgr const&);

 public:
  explicit SttMgr(MINT32 const i4SensorIndex);
  ~SttMgr();

  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Operations.
  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  static SttMgr* GetInstance(MINT32 i4SensorIdx);
  MBOOL Init(const stt_init_info& stt_init_info);
  MBOOL Uninit(const stt_uninit_info& stt_uninit_info);
  MBOOL Start(const stt_start_info& stt_start_info);
  MBOOL Stop(const stt_stop_info& stt_stop_info);
  MBOOL Config(const stt_config_info& stt_config_info);
  MBOOL SetParam(const stt_input_info& stt_input_info);
  MBOOL DoCalculation(const stt_calc_info& stt_calc_info);
  MBOOL GetResult(std::unique_ptr<std::vector<uint8_t>>& output);
  MBOOL SetStatPtr(void* pStatBuf);
  MBOOL OfflineCalculate(offline_stat_info& stt_offline_info);
  MBOOL LightWeightReConfig(const stt_config_info& stt_config_info);
  // Custom STT
  MBOOL SetCustomExtendParam(void* param);
  MBOOL SetCustomExtendStats(void* param);
  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Private function
  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  MBOOL STTInit();
  MBOOL STTReset();
  MBOOL STTAlgoInit();
  MBOOL get_aastat(std::vector<uint8_t>* const output);
  MBOOL get_aaosize(MUINT32 sensor_width, MUINT32 sensor_height);
  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data member
  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  MINT32 m_i4DgbLog;
  MINT32 m_i4DgbStatLog;
  MINT32 m_i4AdbSubsample;
  MBOOL m_bAAODumpEnable;
  MBOOL m_bHLSDumpEnable;
  MBOOL m_bLTMPrechkEnable;
  MBOOL m_bSubsampleEnable;
  MINT32 m_i4SensorDev;        // ESensorDev_T m_eSensorDev;
  MINT32 m_i4SensorMode;       // ESensorMode_T m_eSensorMode
  MINT32 m_i4SensorIdx;
  // HBIN size
  MUINT32 m_u4Hbinwidth;
  MUINT32 m_u4Hbinheight;

  // stt info
  MBOOL m_bIsReliable;
  MUINT32 m_u4SttCount;
  MUINT32 m_u4FlashState;
  MUINT32 m_u4RequestNum;
  MUINT64 m_u8DriverFrameId;

  /* window relative */
  MUINT32 m_u4Aao_width;    // ex.2000
  MUINT32 m_u4Aao_height;   // ex.3000
  MUINT32 m_u4Aao_numx;     // ex.120
  MUINT32 m_u4Aao_numy;     // ex.90
  MUINT32 m_u4Aao_sizex;    // ex.16
  MUINT32 m_u4Aao_sizey;    // ex.32
  MUINT32 m_u4Aao_max_num;  // ex.128*128
  MUINT32 m_u4Ltm_blk_numx;
  MUINT32 m_u4Ltm_blk_numy;

  // AAO buf info
  MBOOL m_bAAOEnable;
  MUINT32 m_u4HdrMode;
  MUINT32 m_u4HdrRatio;
  MUINT32 m_u4HdrWB_method;
  STT_GAIN_T m_strAWBGainInfo;
  const MVOID* m_pAAOStatBuf;
  // AAHO buf info
  MBOOL m_bAAHOEnable;
  MUINT32 m_u4AAHOStatSize;
  const MVOID* m_pAAHOStatBuf1;
  const MVOID* m_pAAHOStatBuf2;
  const MVOID* m_pAAHOStatBuf3;
  // TSFO buf info
  MBOOL m_bTSFEnable;
  const MVOID* m_pTSFOStatBuf;
  // LTMSO buf info
  MBOOL m_bLTMEnable;
  MUINT32 m_u4LTMSOStatSize;
  const MVOID* m_pLTMSOStatBuf;
  MUINT32 m_u4HwMagicNum;
  MUINT64 m_u8HwTimeStamp;
  // HLS buf info
  MVOID* m_pHLSBuf;
  MUINT32 m_u4HLSBufSize;

  // AE NVRAM Data
  aaa_stat_hist_cfg_v7_0 m_hist_cfg;
  aaa_stat_init_v7_0 m_StatInitData;
  aaa_stat_main_v7_0 m_statMaininfo;
  // AE buf info
  const MVOID* m_pAaiMap;
  const mtk_buf_ae_info* m_pAeInfo;

  // for Stat control
  MBOOL m_bIsStatInit;      // is Stat init
  MINT32 m_i4FrameNeedCal;  // for HAL3A modules subsampling
  MUINT32 m_u4OutSize;
  MUINT32 m_u4StatSize;
  std::mutex m_StatOut_Mtx;
  std::unique_ptr<std::vector<uint8_t>> m_UnitpStatOut;  // stat output

  // offline stat
  aa_config_v7_1 aa_csr;
};
#endif  // AAA_STT_MGR_ISP_70_STT_MGR_H_
