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
*     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND
AGREES
*     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
RECEIVED
*     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
"AS-IS" BASIS
*     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
IMPLIED,
*     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
FITNESS FOR
*     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY
WARRANTY
*     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
USED BY,
*     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
TO LOOK
*     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK
SHALL ALSO
*     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
SPECIFICATION
*     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
*
*     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
LIABILITY WITH
*     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT MEDIATEK'S
OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY
SOFTWARE LICENSE
*     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
SOFTWARE AT ISSUE.
*
*     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
WITH THE LAWS
*     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
PRINCIPLES.
************************************************************************************************/
#define LOG_TAG "stt_mgr_v4l2"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

#include <stdlib.h>
// AAA_TRACE_D
#include <aaa_trace.h>
#include <stt_mgr.h>
// getPropInt
#include <mtkcam-core/aaa/aaahal/source/Hal3A/utils/property_utils.h>
// ULog
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <array>
#include <utility>

#define FILE_NAME_SIZE     128
#define SENSOR_IDX_MAX     20
#define HWAAO_SIZE_ISP_7_0 524288  // 128 * 128 * 32
#define MTK_CAM_UAPI_ROI_MAP_BLK_NUM (128*128)

template <typename T>
struct INST_T {
  std::once_flag onceFlag;
  std::unique_ptr<T> instance;
};

CAM_ULOG_DECLARE_MODULE_ID(MOD_STT_BASIC);
#define STT_LOGD(fmt, arg...) CAM_ULOGMD(fmt, ##arg)
#define STT_LOGE(fmt, arg...) CAM_ULOGME(fmt, ##arg)

#define STT_LOG(fmt, arg...)                                        \
  do {                                                              \
      STT_LOGD(fmt, ##arg);                                         \
  } while (0)

#define STT_LOG_IF(cond, ...)                                       \
  do {                                                              \
    if (cond) {                                                     \
      STT_LOGD(__VA_ARGS__);                                        \
    }                                                               \
  } while (0)

static int stt_algo(const char* format, ...);

static MBOOL dumpBuf(char* fileName,
                     char* folderName,
                     const void* pBuf,
                     MUINT32 u4Size) {
  FILE* fp = fopen(fileName, "w");
  MINT32 ret1 = 1, ret2 = 1;
  if (NULL == fp) {
    STT_LOGE("fail to open file to save img: %s", fileName);
    MINT32 err = mkdir(folderName, S_IRWXU | S_IRWXG | S_IRWXO);
    STT_LOGE("err = %d", err);
    return MFALSE;
  } else if (NULL == pBuf) {
    STT_LOGE("function fwrite dereferences pBuf");
    if (0 != fclose(fp)) {
      STT_LOGE("Error closing file: %s", fileName);
    }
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

static MBOOL dumpHwBufAAO(char* fileName, char* folderName, void* rLastBuf) {
  FILE* fp = fopen(fileName, "w");
  MINT32 ret = 0;
  auto pBuf = reinterpret_cast<aaa_stat_raw_data*>(rLastBuf);
  if (NULL == fp) {
    STT_LOGE("fail to open file to save img: %s", fileName);
    MINT32 err = mkdir(folderName, S_IRWXU | S_IRWXG | S_IRWXO);
    STT_LOGE("err = %d", err);
    return MFALSE;
  } else {
    ret = (fwrite(reinterpret_cast<void*>(&pBuf->aao), 1,
          sizeof(aao_raw_data), fp) == sizeof(aao_raw_data)) ? MTRUE : MFALSE;
    if (ret == MFALSE)
      STT_LOGE("dumpHwBufAAO fwrite err = %d", ret);
    ret = fclose(fp);
    if (ret == 0) {
      return MTRUE;
    } else {
      STT_LOGE("dumpHwBufAAO fclose err = %d", ret);
      return MFALSE;
    }
  }
}

static MBOOL dumpHwBufAAHO(char* fileName, char* folderName, void* rLastBuf) {
  FILE* fp = fopen(fileName, "w");
  MINT32 ret = 0;
  auto pBuf = reinterpret_cast<aaa_stat_raw_data*>(rLastBuf);
  if (NULL == fp) {
    STT_LOGE("fail to open file to save img: %s", fileName);
    MINT32 err = mkdir(folderName, S_IRWXU | S_IRWXG | S_IRWXO);
    STT_LOGE("err = %d", err);
    return MFALSE;
  } else {
    ret = (fwrite(reinterpret_cast<void*>(&pBuf->aaho), 1,
          sizeof(aaho_raw_data), fp) == sizeof(aaho_raw_data)) ? MTRUE : MFALSE;
    if (ret == MFALSE)
      STT_LOGE("dumpHwBufAAHO fwrite err = %d", ret);
    ret = fclose(fp);
    if (ret == 0) {
      return MTRUE;
    } else {
      STT_LOGE("dumpHwBufAAHO fclose err = %d", ret);
      return MFALSE;
    }
  }
}
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#define MY_INST_STT_MGR INST_T<SttMgr>
static std::array<MY_INST_STT_MGR, SENSOR_IDX_MAX> gMultitonSttMgr;

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
SttMgr* SttMgr::GetInstance(MINT32 const i4SensorIndex) {
  if (i4SensorIndex >= SENSOR_IDX_MAX || i4SensorIndex < 0) {
    STT_LOG("[%s] Unsupport sensor Index: %d\n", __FUNCTION__, i4SensorIndex);
    return NULL;
  }

  MY_INST_STT_MGR& rSingleton = gMultitonSttMgr[i4SensorIndex];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<SttMgr>(i4SensorIndex);
  });

  return rSingleton.instance.get();
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
SttMgr::SttMgr(MINT32 const i4SensorIndex)
    : m_i4DgbLog(0),
      m_i4DgbStatLog(0),
      m_i4AdbSubsample(0),
      m_bAAODumpEnable(0),
      m_bHLSDumpEnable(0),
      m_bLTMPrechkEnable(0),
      m_bSubsampleEnable(0),
      m_i4SensorDev(0),
      m_i4SensorMode(0),
      m_i4SensorIdx(i4SensorIndex),
      m_u4Hbinwidth(0),
      m_u4Hbinheight(0),
      m_bIsReliable(MTRUE),
      m_u4SttCount(0),
      m_u4FlashState(0),
      m_u4RequestNum(0),
      m_u8DriverFrameId(0),
      m_u4Aao_width(0),
      m_u4Aao_height(0),
      m_u4Aao_numx(0),
      m_u4Aao_numy(0),
      m_u4Aao_sizex(0),
      m_u4Aao_sizey(0),
      m_u4Aao_max_num(0),
      m_u4Ltm_blk_numx(0),
      m_u4Ltm_blk_numy(0),
      m_bAAOEnable(MTRUE),
      m_u4HdrMode(0),
      m_u4HdrRatio(100),
      m_u4HdrWB_method(0),
      m_pAAOStatBuf(NULL),
      m_bAAHOEnable(MTRUE),
      m_u4AAHOStatSize(0),
      m_pAAHOStatBuf1(NULL),
      m_pAAHOStatBuf2(NULL),
      m_pAAHOStatBuf3(NULL),
      m_bTSFEnable(MTRUE),
      m_pTSFOStatBuf(NULL),
      m_u4LTMSOStatSize(0),
      m_bLTMEnable(MTRUE),
      m_pLTMSOStatBuf(NULL),
      m_u4HLSBufSize(0),
      m_pHLSBuf(NULL),
      m_pAaiMap(NULL),
      m_pAeInfo(NULL),
      m_u4HwMagicNum(0),
      m_u8HwTimeStamp(0),
      m_bIsStatInit(MFALSE),
      m_i4FrameNeedCal(1) {
  // remove the use of HalSensor
  // m_i4SensorDev = (ESensorDev_T)NS3Av3::mapSensorIdxToDev(i4SensorIndex);
  // Initailize
  m_i4SensorIdx = i4SensorIndex;
  memset(&aa_csr, 0, sizeof(aa_config_v7_1));
  memset(&m_hist_cfg, 0, sizeof(aaa_stat_hist_cfg_v7_0));
  memset(&m_StatInitData, 0, sizeof(aaa_stat_init_v7_0));
  memset(&m_statMaininfo, 0, sizeof(aaa_stat_main_v7_0));

  m_strAWBGainInfo.i4R = 512;
  m_strAWBGainInfo.i4G = 512;
  m_strAWBGainInfo.i4B = 512;
  m_u4OutSize = sizeof(stt_output_info);
  m_u4StatSize = sizeof(aaa_stat_raw_data);
  m_u4Aao_max_num = AAO_MAX_HEIGHT*AAO_MAX_WIDTH;

  STT_LOG("[SttMgr] sensorIdx(%d)\n", m_i4SensorIdx);
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
SttMgr::~SttMgr() {
  STT_LOG("[~SttMgr]\n");
}

MBOOL SttMgr::Init(const stt_init_info& stt_init_info) {
  m_i4SensorDev = stt_init_info.sensor_dev;

  STT_LOG("[%s] i4SensorIdx(%d) m_i4SensorDev(%d) m_i4SensorMode(%d)\n",
          __FUNCTION__, m_i4SensorIdx, m_i4SensorDev, m_i4SensorMode);
  getPropInt("vendor.debug.stt_log.enable", &m_i4DgbLog, 0);
  getPropInt("vendor.debug.stat_log.enable", &m_i4DgbStatLog, 0);
  getPropInt("vendor.debug.stt.aao_dump.enable", &m_bAAODumpEnable, 0);
  getPropInt("vendor.debug.stt.hls_dump.enable", &m_bHLSDumpEnable, 0);
  getPropInt("vendor.debug.ltm.autoprecheck", &m_bLTMPrechkEnable, 0);
  getPropInt("vendor.debug.stt.subsample", &m_i4AdbSubsample, 0);

  STTReset();

  return MTRUE;
}

MBOOL SttMgr::Uninit(const stt_uninit_info& stt_uninit_info) {
  STT_LOG("[%s] i4SensorIdx(%d) m_i4SensorMode(%d)\n", __FUNCTION__,
          m_i4SensorIdx, m_i4SensorMode);

  STTReset();

  return MTRUE;
}

MBOOL SttMgr::Start(const stt_start_info& stt_start_info) {
  STTInit();
  STTAlgoInit();
  return MTRUE;
}

MBOOL SttMgr::Stop(const stt_stop_info& stt_stop_info) {
  STT_LOG("[%s] i4SensorIdx(%d) m_i4SensorMode(%d)\n", __FUNCTION__,
          m_i4SensorIdx, m_i4SensorMode);

  STTReset();
  if (m_bIsStatInit) {
    aaa_stat_reset(m_i4SensorIdx);
  }
  m_bIsStatInit = MFALSE;
  m_u4HwMagicNum = 0;
  m_u8HwTimeStamp = 0;
  m_bIsReliable = MTRUE;
  m_u4SttCount = 0;
  m_u4FlashState = 0;
  m_u4RequestNum = 0;
  m_u8DriverFrameId = 0;
  m_bAAOEnable = MTRUE;
  m_bAAHOEnable = MTRUE;
  m_bTSFEnable = MTRUE;
  m_bLTMEnable = MTRUE;
  m_pAAOStatBuf = NULL;
  m_pAAHOStatBuf1 = NULL;
  m_pAAHOStatBuf2 = NULL;
  m_pAAHOStatBuf3 = NULL;
  m_pHLSBuf = NULL;

  return MTRUE;
}

MBOOL SttMgr::Config(const stt_config_info& stt_config_info) {
  m_i4SensorMode = stt_config_info.sensor_mode;
  m_u4Hbinwidth = stt_config_info.bin_width;
  m_u4Hbinheight = stt_config_info.bin_height;
  m_bSubsampleEnable = stt_config_info.is_subsample_mode;
  m_u4Aao_numx = stt_config_info.aao_numx;
  m_u4Aao_numy = stt_config_info.aao_numy;

  std::lock_guard<std::mutex> autoLock(m_StatOut_Mtx);
  // Create default output
  m_UnitpStatOut = std::make_unique<std::vector<uint8_t>>();
  std::vector<uint8_t>* const output = m_UnitpStatOut.get();
  // reset output buffer
  AAA_TRACE_D("Config - resize data");
  output->resize(m_u4OutSize);
  AAA_TRACE_END_D;
  auto p = reinterpret_cast<stt_output_info*>(output->data());
  p->stt_count = m_u4SttCount;
  p->magic_num = m_u4HwMagicNum;
  p->time_stamp = m_u8HwTimeStamp;
  p->is_reliable = m_bIsReliable;
  p->flash_state = m_u4FlashState;
  p->driver_frame_id = m_u8DriverFrameId;
  p->stt_isp_info.aao_size_w = m_u4Aao_numx;
  p->stt_isp_info.aao_size_h = m_u4Aao_numy;

  STT_LOG("[%s][%d]m_i4SensorMode(%d) bin(%d, %d) subsample_en(%d) magic(%d)"
    " aao(%d, %d)\n",
    __FUNCTION__, m_i4SensorIdx, m_i4SensorMode, m_u4Hbinwidth,
    m_u4Hbinheight, m_bSubsampleEnable, m_u4HwMagicNum,
    m_u4Aao_numx, m_u4Aao_numy);

  return MTRUE;
}

MBOOL SttMgr::SetParam(const stt_input_info& stt_input_info) {
  m_u4HdrWB_method = stt_input_info.hdr_wb_method;
  m_i4FrameNeedCal = m_bSubsampleEnable ? stt_input_info.subsample_sync : 1;
  m_strAWBGainInfo.i4R = stt_input_info.awb_gain_r;
  m_strAWBGainInfo.i4G = stt_input_info.awb_gain_g;
  m_strAWBGainInfo.i4B = stt_input_info.awb_gain_b;
  STT_LOG_IF(m_i4DgbLog,
          "[%s()] i4SensorDev:%d m_u4RequestNum:%d->%d awb_gain: %d/%d/%d "
          "subsample_en:%d, m_i4FrameNeedCal:%d, subsample_sync:%d\n",
          __FUNCTION__, m_i4SensorDev, m_u4RequestNum, stt_input_info.magic_num,
          m_strAWBGainInfo.i4R, m_strAWBGainInfo.i4G, m_strAWBGainInfo.i4B,
          m_bSubsampleEnable, m_i4FrameNeedCal, stt_input_info.subsample_sync);
  m_u4RequestNum = stt_input_info.magic_num;

  if (m_i4AdbSubsample > 0) {
    m_i4FrameNeedCal = (0 == (m_u4RequestNum%m_i4AdbSubsample)) ? 1 : 0;
  }

  return MTRUE;
}

MRESULT SttMgr::GetResult(std::unique_ptr<std::vector<uint8_t>>& output) {
  std::lock_guard<std::mutex> autoLock(m_StatOut_Mtx);
  if (NULL != m_UnitpStatOut) {
    output = std::move(m_UnitpStatOut);
  } else {
    STT_LOG("[%s][%d] output data is NULL! req/magic: %d/%d\n", __FUNCTION__,
        m_i4SensorIdx, m_u4RequestNum, m_u4HwMagicNum);
    return MFALSE;
  }
  return MTRUE;
}

MBOOL SttMgr::SetStatPtr(void* pStatBuf) {
  // clear stat output at first getting timing
  // m_pAEStatOut = NULL;
  m_pAAOStatBuf = NULL;
  m_pAAHOStatBuf1 = NULL;
  m_pAAHOStatBuf2 = NULL;
  m_pAAHOStatBuf3 = NULL;
  m_pTSFOStatBuf = NULL;
  m_pLTMSOStatBuf = NULL;

  STT_STAT_PTR_INPUT* stat_ptr_input =
      reinterpret_cast<STT_STAT_PTR_INPUT*>(pStatBuf);

  m_pHLSBuf = reinterpret_cast<void*>(stat_ptr_input->pHLSAddr);
  m_pAAOStatBuf = reinterpret_cast<const void*>(stat_ptr_input->pAAOAddr);
  m_pAAHOStatBuf1 = reinterpret_cast<const void*>(stat_ptr_input->pAAHOAddr1);
  m_pAAHOStatBuf2 = reinterpret_cast<const void*>(stat_ptr_input->pAAHOAddr2);
  m_pAAHOStatBuf3 = reinterpret_cast<const void*>(stat_ptr_input->pAAHOAddr3);
  m_pTSFOStatBuf  = reinterpret_cast<const void*>(stat_ptr_input->pTSFOAddr);
  m_pLTMSOStatBuf = reinterpret_cast<const void*>(stat_ptr_input->pLTMSOAddr);

  m_u4AAHOStatSize = stat_ptr_input->u4AAHOBufSize;
  m_u4LTMSOStatSize = stat_ptr_input->u4LTMSOBufSize;
  m_u4HLSBufSize = stat_ptr_input->u4HLSBufSize;
  m_u4HwMagicNum = stat_ptr_input->u4HwMagicNum;
  m_u8HwTimeStamp = stat_ptr_input->u8HwTimeStamp;
  m_bIsReliable = stat_ptr_input->bIsReliable;
  m_u4SttCount = stat_ptr_input->u4SttCount;
  m_u4FlashState = stat_ptr_input->u4FlashState;
  m_u8DriverFrameId = stat_ptr_input->u8DriverFrameId;

  if (0 == m_i4FrameNeedCal) {
    STT_LOG("[%s()] SensorDev:%d Skip req/magic:%d/%d m_i4AdbSubsample:%d\n",
      __FUNCTION__, m_i4SensorDev, m_u4RequestNum, m_u4HwMagicNum,
      m_i4AdbSubsample);

    return MFALSE;
  }

  STT_LOG(
      "[%s()] SensorDev:%d Mag:%d AAOAddr:%p AAHOAddr(1/2/3):%p/%p/%p "
      "TSFOAddr:%p LTMSOAddr:%p HLSAddr:%p size:%d/%d/%d/%d/%d\n",
      __FUNCTION__, m_i4SensorDev, m_u4HwMagicNum, m_pAAOStatBuf,
      m_pAAHOStatBuf1, m_pAAHOStatBuf2, m_pAAHOStatBuf3,
      m_pTSFOStatBuf, m_pLTMSOStatBuf, m_pHLSBuf,
      stat_ptr_input->u4AAOBufSize, m_u4AAHOStatSize,
      stat_ptr_input->u4TSFOBufSize, m_u4LTMSOStatSize, m_u4HLSBufSize);

  if (HWAAO_SIZE_ISP_7_0 != stat_ptr_input->u4AAOBufSize) {
    m_i4FrameNeedCal = 0;

    STT_LOGE("[ERROR] SensorDev:%d AAO Size not valid exp/now: %d/%d,"
      " Skip Calculate\n", m_i4SensorDev, HWAAO_SIZE_ISP_7_0,
      stat_ptr_input->u4AAOBufSize);

    return MFALSE;
  }

  // dump aao data for debug
  if (m_bAAODumpEnable) {
    int32_t ret = 0;
    char fileName[FILE_NAME_SIZE];
    char folderName[FILE_NAME_SIZE];

    strncpy(folderName, "/data/vendor/camera_dump/aao", FILE_NAME_SIZE);
    ret = snprintf(fileName, sizeof(fileName),
                 "/data/vendor/camera_dump/aao/aao_stt%d_mag%d.aao",
                 m_u4HwMagicNum, m_u4RequestNum);
    if (ret >= 0) {
      if (dumpBuf(fileName, folderName, m_pAAOStatBuf,
                  stat_ptr_input->u4AAOBufSize)) {
        STT_LOG("%s\n", fileName);
      }
    } else {
      STT_LOG("[%s()] snprintf error\n", __FUNCTION__);
    }
    ret = snprintf(fileName, sizeof(fileName),
                 "/data/vendor/camera_dump/aao/aaho_stt%d_mag%d.aaho",
                 m_u4HwMagicNum, m_u4RequestNum);
    if (ret >= 0) {
      if (dumpBuf(fileName, folderName, m_pAAHOStatBuf1,
                  stat_ptr_input->u4AAHOBufSize)) {
        STT_LOG("%s\n", fileName);
      }
    } else {
      STT_LOG("[%s()] snprintf error\n", __FUNCTION__);
    }
  }

  return MTRUE;
}

MBOOL SttMgr::LightWeightReConfig(const stt_config_info& stt_config_info) {
  m_bSubsampleEnable = stt_config_info.is_subsample_mode;

  STT_LOG("[%s][%d]m_i4SensorMode(%d) subsample_en(%d)\n",
    __FUNCTION__, m_i4SensorIdx, m_i4SensorMode, m_bSubsampleEnable);

  return MTRUE;
}
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

MBOOL SttMgr::DoCalculation(const stt_calc_info& stt_calc_info) {
  if ((m_u4Aao_width != stt_calc_info.aao_width) ||
      (m_u4Aao_height != stt_calc_info.aao_height)) {
    m_u4Aao_width = stt_calc_info.aao_width;
    m_u4Aao_height = stt_calc_info.aao_height;
    get_aaosize(m_u4Aao_width, m_u4Aao_height);
  }

  m_pAaiMap = stt_calc_info.paai_map;
  m_pAeInfo = stt_calc_info.pae_info;
  m_u4HdrMode = stt_calc_info.hdr_mode;
  m_u4HdrRatio = stt_calc_info.hdr_ratio;
  m_bAAOEnable = (stt_calc_info.aao_enable != 0) ? MTRUE : MFALSE;
  m_bLTMEnable = stt_calc_info.ltm_enable;
  m_bTSFEnable = stt_calc_info.tsf_enable;
  m_bAAHOEnable = stt_calc_info.aaho_enable;
  m_u4Ltm_blk_numx = stt_calc_info.ltm_blk_numx;
  m_u4Ltm_blk_numy = stt_calc_info.ltm_blk_numy;

  if (stt_calc_info.hist_count > HIST_WIN_CFG_V7_0) {
    STT_LOG("[%s][%d] hist_count(%d) over HW spec(%d)\n", __FUNCTION__,
      m_i4SensorIdx, stt_calc_info.hist_count, HIST_WIN_CFG_V7_0);
  } else {
    m_hist_cfg.bin_mode_le          = stt_calc_info.bin_mode_le;
    m_hist_cfg.bin_mode_se          = stt_calc_info.bin_mode_se;
    m_hist_cfg.hist_start_ratio_x_0 = stt_calc_info.hist_start_ratio_x[0];
    m_hist_cfg.hist_end_ratio_x_0   = stt_calc_info.hist_end_ratio_x[0];
    m_hist_cfg.hist_start_ratio_y_0 = stt_calc_info.hist_start_ratio_y[0];
    m_hist_cfg.hist_end_ratio_y_0   = stt_calc_info.hist_end_ratio_y[0];
    m_hist_cfg.hist_out_mode_0      = stt_calc_info.hist_out_mode[0];
    m_hist_cfg.hist_start_ratio_x_1 = stt_calc_info.hist_start_ratio_x[1];
    m_hist_cfg.hist_end_ratio_x_1   = stt_calc_info.hist_end_ratio_x[1];
    m_hist_cfg.hist_start_ratio_y_1 = stt_calc_info.hist_start_ratio_y[1];
    m_hist_cfg.hist_end_ratio_y_1   = stt_calc_info.hist_end_ratio_y[1];
    m_hist_cfg.hist_out_mode_1      = stt_calc_info.hist_out_mode[1];
    m_hist_cfg.hist_start_ratio_x_2 = stt_calc_info.hist_start_ratio_x[2];
    m_hist_cfg.hist_end_ratio_x_2   = stt_calc_info.hist_end_ratio_x[2];
    m_hist_cfg.hist_start_ratio_y_2 = stt_calc_info.hist_start_ratio_y[2];
    m_hist_cfg.hist_end_ratio_y_2   = stt_calc_info.hist_end_ratio_y[2];
    m_hist_cfg.hist_out_mode_2      = stt_calc_info.hist_out_mode[2];
    m_hist_cfg.hist_start_ratio_x_3 = stt_calc_info.hist_start_ratio_x[3];
    m_hist_cfg.hist_end_ratio_x_3   = stt_calc_info.hist_end_ratio_x[3];
    m_hist_cfg.hist_start_ratio_y_3 = stt_calc_info.hist_start_ratio_y[3];
    m_hist_cfg.hist_end_ratio_y_3   = stt_calc_info.hist_end_ratio_y[3];
    m_hist_cfg.hist_out_mode_3      = stt_calc_info.hist_out_mode[3];
    m_hist_cfg.hist_start_ratio_x_4 = stt_calc_info.hist_start_ratio_x[4];
    m_hist_cfg.hist_end_ratio_x_4   = stt_calc_info.hist_end_ratio_x[4];
    m_hist_cfg.hist_start_ratio_y_4 = stt_calc_info.hist_start_ratio_y[4];
    m_hist_cfg.hist_end_ratio_y_4   = stt_calc_info.hist_end_ratio_y[4];
    m_hist_cfg.hist_out_mode_4      = stt_calc_info.hist_out_mode[4];
    m_hist_cfg.hist_start_ratio_x_5 = stt_calc_info.hist_start_ratio_x[5];
    m_hist_cfg.hist_end_ratio_x_5   = stt_calc_info.hist_end_ratio_x[5];
    m_hist_cfg.hist_start_ratio_y_5 = stt_calc_info.hist_start_ratio_y[5];
    m_hist_cfg.hist_end_ratio_y_5   = stt_calc_info.hist_end_ratio_y[5];
    m_hist_cfg.hist_out_mode_5      = stt_calc_info.hist_out_mode[5];
    m_hist_cfg.hist_le_se_output_bin = stt_calc_info.hist_le_se_output_bin;
  }

  std::lock_guard<std::mutex> autoLock(m_StatOut_Mtx);
  if (0 == m_i4FrameNeedCal) {
    m_UnitpStatOut = NULL;
    STT_LOG("[%s()] SensorDev:%d Skip req/magic:%d/%d m_i4AdbSubsample:%d\n",
      __FUNCTION__, m_i4SensorDev, m_u4RequestNum, m_u4HwMagicNum,
      m_i4AdbSubsample);

    return MFALSE;
  }

  m_UnitpStatOut = std::make_unique<std::vector<uint8_t>>();
  get_aastat(m_UnitpStatOut.get());

  return MTRUE;
}

MBOOL SttMgr::OfflineCalculate(offline_stat_info& stt_offline_info) {
  MBOOL bLocalInit = m_bIsStatInit ? MFALSE : MTRUE;  // Need Local Init

  if (m_i4SensorIdx != stt_offline_info.sensor_idx) {
    STT_LOG("[%s] i4SensorIdx(%d) not Match, OfflineSensorIdx(%d)!\n",
      __FUNCTION__, m_i4SensorIdx, stt_offline_info.sensor_idx);
  }

  return MTRUE;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MBOOL SttMgr::STTInit() {
  m_hist_cfg = {
      4,                      // le
      1,                      // se
      0,                      // uint8_t aepixel_hist0StartBlockXRatio;
      100,                    // uint8_t aepixel_hist0EndBlockXRatio;
      0,                      // uint8_t aepixel_hist0StartBlockYRatio;
      100,                    // uint8_t aepixel_hist0EndBlockYRatio;
      3,  // 0 for isp6.0 RGB    Histogram 0 output source mode
      0,                      // uint8_t aepixel_hist1StartBlockXRatio;
      100,                    // uint8_t aepixel_hist1EndBlockXRatio;
      0,                      // uint8_t aepixel_hist1StartBlockYRatio;
      100,                    // uint8_t aepixel_hist1EndBlockYRatio;
      0,  // 1 for isp6.0 R      Histogram 1 output source mode
      0,                      // uint8_t aepixel_hist2StartBlockXRatio;
      100,                    // uint8_t aepixel_hist2EndBlockXRatio;
      0,                      // uint8_t aepixel_hist2StartBlockYRatio;
      100,                    // uint8_t aepixel_hist2EndBlockYRatio;
      1,  // 2 for isp6.0 G      Histogram 2 output source mode
      0,                      // uint8_t aepixel_hist3StartBlockXRatio;
      100,                    // uint8_t aepixel_hist3EndBlockXRatio;
      0,                      // uint8_t aepixel_hist3StartBlockYRatio;
      100,                    // uint8_t aepixel_hist3EndBlockYRatio;
      2,  // 3 for isp6.0 B      Histogram 3 output source mode
      0,                      // uint8_t aepixel_hist4StartBlockXRatio;
      100,                    // uint8_t aepixel_hist4EndBlockXRatio;
      0,                      // uint8_t aepixel_hist4StartBlockYRatio;
      100,                    // uint8_t aepixel_hist4EndBlockYRatio;
      4,  // 4 for isp6.0 Y      Histogram 4 output source mode
      25,                     // uint8_t aepixel_hist5StartBlockXRatio;
      75,                     // uint8_t aepixel_hist5EndBlockXRatio;
      25,                     // uint8_t aepixel_hist5StartBlockYRatio;
      75,                     // uint8_t aepixel_hist5EndBlockYRatio;
      4,  // 4 for isp6.0 CY     Histogram 5 output source mode
  };

  STTReset();

  return MTRUE;
}

MBOOL SttMgr::STTReset() {
  // ezoom info default
  // m_eZoomWinInfo.u4XOffset = 0;
  // m_eZoomWinInfo.u4YOffset = 0;
  // m_eZoomWinInfo.u4XWidth = 2000;
  // m_eZoomWinInfo.u4YHeight = 1000;

    return MTRUE;
}
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MBOOL SttMgr::STTAlgoInit() {
  /* fill in Stat Init param */
  memset(&m_StatInitData, 0, sizeof(aaa_stat_init_v7_0));
  m_StatInitData.ae_full_init = MFALSE; /* From AE flow, but always MFALSE ? */
  m_StatInitData.aao_max_block_width = m_u4Aao_numx;
  m_StatInitData.aao_max_block_height = m_u4Aao_numy;

  if (!m_bIsStatInit) {
    aaa_stat_common_info common_in = { 0 };
    aaa_stat_common_info common_out = { 0 };
    /* set ext function */
    aaa_stat_ext_func_set ctrl_info = { 0 };
    ctrl_info.print = &stt_algo;
    common_in.size = sizeof(aaa_stat_ext_func_set);
    common_in.ptr = &ctrl_info;
    aaa_stat_ctrl(AAA_STAT_CTRL_SET_EXT_FUNC, m_i4SensorIdx,
                 &common_in, sizeof(aaa_stat_common_info), NULL, 0);

    /* set platform */
    AAA_STAT_PLATFORM_ENUM platform = AAA_STAT_PLATFORM_7_0;
    common_in.size = sizeof(AAA_STAT_PLATFORM_ENUM);
    common_in.ptr = &platform;
    aaa_stat_ctrl(AAA_STAT_CTRL_SET_PLATFORM, m_i4SensorIdx,
                 &common_in, sizeof(aaa_stat_common_info), NULL, 0);

    /* initial */
    common_in.size = sizeof(m_StatInitData);
    common_in.ptr = &m_StatInitData;
    aaa_stat_init(m_i4SensorIdx, &common_in, sizeof(aaa_stat_common_info));
    m_bIsStatInit = MTRUE;
    STT_LOG("[%s()] SensorDev:%d PLATFORM_7_0 stat_init success\n",
            __FUNCTION__, m_i4SensorDev);
  } else {
    STT_LOG("[%s()] SensorDev:%d PLATFORM_7_0 stat_init already done\n",
           __FUNCTION__, m_i4SensorDev);
  }

  return MTRUE;
}

/* get aa statistic data*/
MBOOL SttMgr::get_aastat(std::vector<uint8_t>* const output) {
  STT_LOG_IF(m_i4DgbLog, "[%s()] SensorDev:%d m_bIsStatInit:%d\n",
            __FUNCTION__, m_i4SensorDev, m_bIsStatInit);

  if (m_bIsStatInit) {
    // prepare common struct
    aaa_stat_common_info common_in = {0};
    aaa_stat_common_info common_out = {0};

    // send vsync ctrl to Stat algo
    aaa_stat_vsync_v7_0 stat_vsync_info = {0};
    stat_vsync_info.req_num = m_u4RequestNum;
    stat_vsync_info.key_num = m_u4HwMagicNum;
    stat_vsync_info.stat_log_enable = m_i4DgbStatLog;
    stat_vsync_info.ae_rgb_gain.r = m_strAWBGainInfo.i4R;
    stat_vsync_info.ae_rgb_gain.g = m_strAWBGainInfo.i4G;
    stat_vsync_info.ae_rgb_gain.b = m_strAWBGainInfo.i4B;
    stat_vsync_info.ae_rgb_unit = 512;
    memcpy(&(stat_vsync_info.ae_hist_cfg),
           &m_hist_cfg, sizeof(aaa_stat_hist_cfg_v7_0)); /* From AE nvram */

    common_in.size = sizeof(aaa_stat_vsync_v7_0);
    common_in.ptr = &stat_vsync_info;
    aaa_stat_ctrl(AAA_STAT_CTRL_SET_VSYNC_INFO, m_i4SensorIdx,
                 &(common_in), sizeof(aaa_stat_common_info), NULL, 0);

    // Auto precheck log
    STT_LOG_IF(m_bLTMPrechkEnable, "[auto_precheck] req %d ltmso addr %p\n",
              m_u4RequestNum, m_pLTMSOStatBuf);

    // reset input info
    memset(&m_statMaininfo, 0, sizeof(aaa_stat_main_v7_0));
    aaa_stat_main_aao_v7_0 *aao_info = &m_statMaininfo.aao_info;
    aaa_stat_main_aai_v7_0 *aai_info = &m_statMaininfo.aai_info;
    aaa_stat_main_aaho_v7_0 *aaho_info = &m_statMaininfo.aaho_info;
    aaa_stat_main_tsfo_v7_0 *tsf_info = &m_statMaininfo.tsfo_info;
    aaa_stat_main_ltmso_v7_0 *ltmso_info = &m_statMaininfo.ltmso_info;

    if (m_pAAOStatBuf != NULL && m_bAAOEnable) {
      aao_info->cur_cam_id = m_i4SensorIdx;
      aao_info->master_cam_id = m_i4SensorIdx;
      aao_info->stat_width = m_u4Aao_numx;
      aao_info->stat_height = m_u4Aao_numy;
      aao_info->win_size_x = m_u4Aao_sizex;
      aao_info->win_size_y = m_u4Aao_sizey;
      aao_info->hdr_mode = m_u4HdrMode;
      aao_info->hdr_ratio = m_u4HdrRatio;
      aao_info->hdr_wb_method = m_u4HdrWB_method;
      aao_info->aao_buffer = reinterpret_cast<const uint8_t*>(m_pAAOStatBuf);
    } else {
      STT_LOG("[%s()] SensorDev:%d getAAOStat fail, AAO addr is NULL "
           "or AAO enable:%d\n", __FUNCTION__, m_i4SensorDev, m_bAAOEnable);
    }

    if (m_pAaiMap != NULL) {
      aai_info->cur_cam_id = m_i4SensorIdx;
      aai_info->master_cam_id = m_i4SensorIdx;
      aai_info->aai_mode = (m_pAeInfo != NULL) ? m_pAeInfo->aai_enable : 0;
      aai_info->aai_width = m_u4Aao_numx;
      aai_info->aai_height = m_u4Aao_numy;
    } else {
      STT_LOG("[%s()] SensorDev:%d getAaiMap fail, AAI addr is NULL\n",
             __FUNCTION__, m_i4SensorDev);
    }

    if ((m_pAAHOStatBuf1 != NULL || m_pAAHOStatBuf2 != NULL ||
        m_pAAHOStatBuf3 != NULL) && m_bAAHOEnable) {
      aaho_info->cur_cam_id = m_i4SensorIdx;
      aaho_info->master_cam_id = m_i4SensorIdx;
      aaho_info->aaho_cnt = 6;
      if (m_pAAHOStatBuf1 != NULL) {
        aaho_info->raw_cnt |= STAT_AAHO_RAWA;
        aaho_info->aaho_buffer =
                   reinterpret_cast<const uint8_t*>(m_pAAHOStatBuf1);
        aaho_info->aaho_buffer_size = m_u4AAHOStatSize;
      }
      if (m_pAAHOStatBuf2 != NULL) {
          aaho_info->raw_cnt |= STAT_AAHO_RAWB;
      }
      if (m_pAAHOStatBuf3 != NULL) {
          aaho_info->raw_cnt |= STAT_AAHO_RAWC;
      }
    } else {
      STT_LOG("[%s()] SensorDev:%d getAAHOStat fail, AAHO addrs are NULL "
           "or AAHO enable:%d\n", __FUNCTION__, m_i4SensorDev, m_bAAHOEnable);
    }

    if (m_pTSFOStatBuf != NULL && m_bTSFEnable) {
      tsf_info->cur_cam_id = m_i4SensorIdx;
      tsf_info->master_cam_id = m_i4SensorIdx;
      tsf_info->blk_y_num = 30;
      tsf_info->blk_x_num = 40;
      tsf_info->tsfo_buffer =
                reinterpret_cast<const uint32_t*>(m_pTSFOStatBuf);
    } else {
      STT_LOG("[%s()] SensorDev:%d getTSFOStat fail, TSFO addr is NULL "
            "or TSF enable:%d\n", __FUNCTION__, m_i4SensorDev, m_bTSFEnable);
    }

    if (m_pLTMSOStatBuf != NULL && m_bLTMEnable) {
      ltmso_info->cur_cam_id = m_i4SensorIdx;
      ltmso_info->master_cam_id = m_i4SensorIdx;
      ltmso_info->blk_y_num = m_u4Ltm_blk_numy;
      ltmso_info->blk_x_num = m_u4Ltm_blk_numx;
      ltmso_info->buffer_size = m_u4LTMSOStatSize;
      ltmso_info->ltmso_buffer =
                  reinterpret_cast<const uint32_t*>(m_pLTMSOStatBuf);
    } else {
      STT_LOG("[%s()] SensorDev:%d getLTMSOStat fail, LTMSO addr is NULL "
             "or LTM enable:%d\n", __FUNCTION__, m_i4SensorDev, m_bLTMEnable);
    }
    common_in.size = sizeof(aaa_stat_main_v7_0);
    common_in.ptr = &m_statMaininfo;

    // reset output buffer
    AAA_TRACE_D("resize data");
    output->resize(m_u4OutSize);
    AAA_TRACE_END_D;
    auto p = reinterpret_cast<stt_output_info*>(output->data());
    p->raw_stat = reinterpret_cast<aaa_stat_raw_data*>(m_pHLSBuf);
    common_out.size = m_u4StatSize;
    common_out.ptr = m_pHLSBuf;

    // main process
    AAA_TRACE_D("aaa_stat_main");
    p->raw_stat = reinterpret_cast<aaa_stat_raw_data*>(m_pHLSBuf);
    if ((aai_info->aai_mode) && (m_pAaiMap!= NULL) &&
        (m_u4Aao_max_num >= MTK_CAM_UAPI_ROI_MAP_BLK_NUM)) {
      memcpy(p->raw_stat->aaho_map.aai_map, m_pAaiMap,
             sizeof(uint8_t) * MTK_CAM_UAPI_ROI_MAP_BLK_NUM);
    } else {
      STT_LOG_IF(m_i4DgbLog,
          "[%s()] SensorDev:%d Copy aai map fail, aai_mode:%d, m_pAaiMap:%p,"
          " buffer size:%d, input size:%d\n", __FUNCTION__, m_i4SensorDev,
          aai_info->aai_mode, m_pAaiMap, m_u4Aao_max_num,
          MTK_CAM_UAPI_ROI_MAP_BLK_NUM);
    }

    aaa_stat_main(m_i4SensorIdx, &common_in, sizeof(aaa_stat_common_info),
                                 &common_out, sizeof(aaa_stat_common_info));
    AAA_TRACE_END_D;

    // subsample hist_y_le for aiseg
    for (int32_t idx = 0; idx < 256; idx++) {
      p->stt_isp_info.hist_y[idx] = p->raw_stat->aaho.hist_y_le[idx * 4];
      STT_LOG_IF(m_i4DgbLog,
        "[%s()] hist_y[%d] = %d \n",
        __FUNCTION__, idx, p->stt_isp_info.hist_y[idx]);
    }
    p->stt_isp_info.aao_width = m_u4Aao_width;
    p->stt_isp_info.aao_height = m_u4Aao_height;
    p->stt_isp_info.aao_size_w = p->raw_stat->aao.stat_width;
    p->stt_isp_info.aao_size_h = p->raw_stat->aao.stat_height;
    p->stt_isp_info.r_avg_sum = p->raw_stat->hw.r_avg_sum;
    p->stt_isp_info.gr_avg_sum = p->raw_stat->hw.gr_avg_sum;
    p->stt_isp_info.gb_avg_sum = p->raw_stat->hw.gb_avg_sum;
    p->stt_isp_info.b_avg_sum = p->raw_stat->hw.b_avg_sum;

    if (m_bHLSDumpEnable) {
      int32_t ret = 0;
      char aaoName[FILE_NAME_SIZE];
      char aahoName[FILE_NAME_SIZE];
      char folderName[FILE_NAME_SIZE];
      strncpy(folderName, "/data/vendor/camera_dump", FILE_NAME_SIZE);

      ret = snprintf(aaoName, FILE_NAME_SIZE,
               "/data/vendor/camera_dump/aao_stt%d_mag%d.hls",
               m_u4HwMagicNum, m_u4RequestNum);
      if (ret >= 0) {
        if (dumpHwBufAAO(aaoName, folderName, reinterpret_cast<void*>
                                              (p->raw_stat))) {
          STT_LOG("%s\n", aaoName);
        }
      }

      ret = snprintf(aahoName, FILE_NAME_SIZE,
               "/data/vendor/camera_dump/aaho_stt%d_mag%d.hls",
               m_u4HwMagicNum, m_u4RequestNum);
      if (ret >= 0) {
        if (dumpHwBufAAHO(aahoName, folderName, reinterpret_cast<void*>
                                                (p->raw_stat))) {
          STT_LOG("%s\n", aahoName);
        }
      }
    }
    STT_LOG_IF(m_i4DgbLog,
        "[%s()] SensorDev:%d req/magic:%d/%d aao_addr:%p aaho_addr:%p/%p/%p "
        "tsfo_addr:%p ltmso_addr:%p\n",
        __FUNCTION__, m_i4SensorDev, p->raw_stat->req_num, p->raw_stat->key_num,
        m_pAAOStatBuf, m_pAAHOStatBuf1, m_pAAHOStatBuf2, m_pAAHOStatBuf3,
        m_pTSFOStatBuf, m_pLTMSOStatBuf);

    STT_LOG(
        "[%s()] SensorDev:%d req/magic/stat_width/stat_height:%d/%d/%d/%d "
        "aaho_bin_mode(le/se):%d/%d aaho_raw_cnt:%d aai_mode:%d, "
        "tsf blk_y/blk_x:%d/%d ltms blk_y/blk_x:%d/%d\n",
        __FUNCTION__, m_i4SensorDev, p->raw_stat->req_num, p->raw_stat->key_num,
        p->raw_stat->aao.stat_width, p->raw_stat->aao.stat_height,
        m_hist_cfg.bin_mode_le, m_hist_cfg.bin_mode_se, aaho_info->raw_cnt,
        aai_info->aai_mode, tsf_info->blk_y_num, tsf_info->blk_x_num,
        ltmso_info->blk_y_num, ltmso_info->blk_x_num);

    STT_LOG_IF(m_i4DgbLog,
              "[%s()] stat_width:%d stat_height:%d "
              "stat_sample(1/3/5/7/9):%d/%d/%d/%d/%d\n",
              __FUNCTION__, p->raw_stat->aao.stat_width,
              p->raw_stat->aao.stat_height,
              p->raw_stat->aao.aao_y_le[1],
              p->raw_stat->aao.aao_y_le[3],
              p->raw_stat->aao.aao_y_le[5],
              p->raw_stat->aao.aao_y_le[7],
              p->raw_stat->aao.aao_y_le[9]);

    p->stt_count = m_u4SttCount;
    p->magic_num = m_u4HwMagicNum;
    p->time_stamp = m_u8HwTimeStamp;
    p->is_reliable = m_bIsReliable;
    p->flash_state = m_u4FlashState;
    p->driver_frame_id = m_u8DriverFrameId;
    p->raw_stat_size = m_u4HLSBufSize;
    if (m_pAeInfo != NULL) {
      memcpy(&p->ae_stat_info, m_pAeInfo, sizeof(mtk_buf_ae_info));
    }
    return MTRUE;
  }

  return MFALSE;
}

/* get aao window config*/
MBOOL SttMgr::get_aaosize(MUINT32 sensor_width, MUINT32 sensor_height) {
  // Window pitch
  MINT32 pitchx =  sensor_width / m_u4Aao_numx;
  MINT32 pitchy = sensor_height / m_u4Aao_numy;

  // Window size: minimum horizontal size = 4, minimum vertical size = 2
  m_u4Aao_sizex = (pitchx / 2) * 2;  // even number
  m_u4Aao_sizey = (pitchy / 2) * 2;  // even number

  if (m_u4Aao_sizex < 4) {
    STT_LOG("[%d][get_aaozise] i4SizeX < 4: %d\n",
      m_i4SensorDev, m_u4Aao_sizex);
    m_u4Aao_sizex = 4;
  }
  if (m_u4Aao_sizey < 2) {
    STT_LOG("[%d][get_aaozise] i4SizeY < 2: %d\n",
      m_i4SensorDev, m_u4Aao_sizey);
    m_u4Aao_sizey = 2;
  }
  STT_LOG(
      "[%s][%d] sensor_width: %d sensor_height: %d, i4NumX: "
      "%d i4NumY: %d, i4SizeX: %d i4SizeY: %d, i4PitchX: %d i4PitchY: %d\n",
      __FUNCTION__, m_i4SensorDev, sensor_width, sensor_height,
      m_u4Aao_numx, m_u4Aao_numy, m_u4Aao_sizex, m_u4Aao_sizey, pitchx, pitchy);

  return MTRUE;
}

MBOOL SttMgr::SetCustomExtendParam(void* param) {
  // STT_LOG("[%s] i4SensorIdx(%d) m_i4SensorDev(%d)\n",
  //   __FUNCTION__, m_i4SensorIdx, m_i4SensorDev);

  return MTRUE;
}

MBOOL SttMgr::SetCustomExtendStats(void* param) {
  // STT_LOG("[%s] i4SensorIdx(%d) m_i4SensorDev(%d)\n",
  //   __FUNCTION__, m_i4SensorIdx, m_i4SensorDev);

  return MTRUE;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// Local API
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#if 1  // temp log func, will be replaced by ULOG wrapper
#include <stdarg.h>
static int stt_algo(const char* format, ...) {
  int err = 0;
  int ret = 0;
  char buffer[2048];

  va_list args;
  va_start(args, format);
  ret = vsnprintf(buffer, sizeof(buffer), format, args);
  if (ret >= 0) {
    STT_LOGD("[%s]%.*s", __FUNCTION__, (MUINT32)ret, buffer);
  }
  va_end(args);

  return err;
}
#endif

