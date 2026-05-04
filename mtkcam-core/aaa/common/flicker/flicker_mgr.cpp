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
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
 *AND AGREES THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK
 *SOFTWARE") RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO
 *BUYER ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 *WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 *WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 *NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 *RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED
 *IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK ONLY TO
 *SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
 *SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
 *LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
 *MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
 *REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK
 *FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
 *WITH THE LAWS OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
 *PRINCIPLES.
 ************************************************************************************************/

#define LOG_TAG "FlickerMgr"
#define MTK_LOG_ENABLE 1
/***********************************************************
 * Headers
 **********************************************************/
/* flicker headers */
#include <flicker_mgr.h>
#include <flicker_utils.h>
#include <flicker_utils_def.h>
#if MTKCAM_ISP7
#include <platform/isp_70/flicker_platform_adapter.h>
#endif
#include <mtkcam-interfaces/perfCtrl/ICam3PerfCtrl.h>

/* aaa common headers */
// #include <mtkcam-core/aaa/include/aaa_trace.h>

/* standard headers */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/prctl.h>
#include <sys/stat.h>
#include <array>
#include <memory>

/***********************************************************
 * Define macros
 **********************************************************/
#define FLICKER_MAX_LENG (6000)

#define PROP_FLK_DEF_HZ "vendor.debug.flk_def_hz" /* (50|60) */
#define PROP_FLK_READ_FILE "vendor.debug.flk_read_file"
#define PROP_FLK_RATIO "vendor.debug.flk_ratio"
#define PROP_FLK_CLK "vendor.debug.flk_clk"
#define PROP_FLK_PIXEL "vendor.debug.flk_pixel"
#define RPOP_FLK_H "vendor.debug.flk_h"
#define RPOP_FLK_W "vendor.debug.flk_w"
#define PROP_FLK_DUMP "vendor.debug.flk_dump"
#define PROP_FLK_DUMP_PURE "vendor.debug.flk_dump_pure"
#define PROP_FLK_SWITCH_EN "vendor.debug.flk_switch_en"
#define PROP_FLK_NOT_ATTACH "vendor.debug.flk_not_attach"
#define PROP_FLK_DISABLE "vendor.debug.aaa_flk.disable"
#define PROP_FLK_PROP_DEBUG "vendor.debug.flk_prop_debug"
// the following property PROP_FLK_LOG is for algo log
// (0: default), (1:algo log on, line data off), (2: algo log on, line data on)
#define PROP_FLK_LOG "vendor.debug.flicker_algo.log.level"
#define PROP_FLK_AUTOTEST "vendor.autotesttool.enable"
#define PROP_FLK_SYSTRACE "vendor.debug.flicker.systrace"

#define FLK_PARA_PREVIEW_FILE "/data/vendor/flicker/para/flk_para_preview.txt"
#define FLK_PARA_VIDEO_FILE "/data/vendor/flicker/para/flk_para_video.txt"
#define FLK_PARA_CAPTURE_FILE "/data/vendor/flicker/para/flk_para_capture.txt"
#define FLK_PARA_SLIM_VIDEO1_FILE \
  "/data/vendor/flicker/para/flk_para_slim_video1.txt"
#define FLK_PARA_SLIM_VIDEO2_FILE \
  "/data/vendor/flicker/para/flk_para_slim_video2.txt"
#define FLK_PARA_CUSTOM1_FILE "/data/vendor/flicker/para/flk_para_custom1.txt"
#define FLK_PARA_CUSTOM2_FILE "/data/vendor/flicker/para/flk_para_custom2.txt"
#define FLK_PARA_CUSTOM3_FILE "/data/vendor/flicker/para/flk_para_custom3.txt"
#define FLK_PARA_CUSTOM4_FILE "/data/vendor/flicker/para/flk_para_custom4.txt"
#define FLK_PARA_CUSTOM5_FILE "/data/vendor/flicker/para/flk_para_custom5.txt"
#define FLK_DUMP_COUNT_FILE "/data/vendor/flicker/flko/flicker_file_cnt.txt"

/***********************************************************
 * Flicker HAL
 **********************************************************/

int32_t FlickerMgr::flicker_state_ = HAL_FLICKER_AUTO_OFF;
int32_t FlickerMgr::attach_count_ = 0;
std::mutex FlickerMgr::attach_lock_;
static FLKFuncPtr m_util_list;
static int isDebug = 0;

FlickerMgr::FlickerMgr(int32_t sensorIdx)
    : users_(0),
      sensor_dev_(0),
      sensor_id_(0),
      sensor_idx_(sensorIdx),
      is_attach_(0),
      tg_w_real_(0),
      tg_ht_real_(0),
      sensor_mode_(0),
      tg_w_(0),
      tg_ht_(0),
      img_w_(0),
      img_ht_(0),
      window_w_(0),
      window_ht_(0),
      sensor_pixelclk_freq_(0),
      pixels_in_line_(0),
      flicker_mode_(FLK_ANTIBANDING_MODE_AUTO),
      max_detect_exp_us_(70000),
      current_frame_(0),
      current_cycle_(0),
      already_get_flicker_para_(0),
      frame_data_num_(0),
      sensor_type_(FLK_SENSOR_TYPE_NORMAL),
      frame_rate_active_(0),
      detection_process_start_(0),
      score_50_(0),
      score_60_(0),
      score_active_(0),
      ae_detect_cycle_(0),
      decrease_frame_rate_type_(FLK_DECREASE_FRAMERATE_TYPE_ALWAYS),
      drop_compute_(0),
      flk_autotest_(0),
      exposure_time_(0),
      inform_sensor_mode_change_(0),
      sensor_mode_change_done_(0),
      is_master_(0),
      algo_not_init_(1),
      ae_target_mode_(0),
      hdr_flk_src_(0),
      ae_mode_(0),
      flicker_detect_(0),
      new_sensor_pixelclk_freq_(0),
      new_pixels_in_line_(0),
      is_60_fps_(0),
      m_thrd_en(MFALSE),
      m_thrd(),
      als_enable_(false),
      flicker_sensor_enable_(false),
      rgbwMode_(-1) {
  memset(&flicker_sensor_result_, 0, sizeof(sensor_flk_result));
  memset(&flk_stat_config_, 0, sizeof(flk_stat_config));
  void* para_ptr =
      calloc(FLK_SENSOR_SCENARIO_ID_MAX * 2, sizeof(FLICKER_CUST_PARA*));
  if (para_ptr != nullptr) {
    flicker_para_array_ = reinterpret_cast<FLICKER_CUST_PARA**>(para_ptr);

    for (int32_t i = 0; i < FLK_SENSOR_SCENARIO_ID_MAX * 2; i++) {
      para_ptr = calloc(FLK_MAX_BIN_NUM, sizeof(FLICKER_CUST_PARA));
      if (para_ptr != nullptr) {
        flicker_para_array_[i] = reinterpret_cast<FLICKER_CUST_PARA*>(para_ptr);
      } else {
        // logE("Can not locate memory for parameters.");
        flicker_para_array_[i] = nullptr;
      }
    }
  } else {
    // logE("Can not locate memory for parameters.");
    flicker_para_array_ = nullptr;
  }
  memset(sof_timestamp_, 0, sizeof(int64_t) * 2);
  // logD(2, "[%s] sensorIdx(%d).", __FUNCTION__, sensorIdx);

  max_attach_num_ = cust_getMaxAttachNum();
  detect_cycle_ = cust_getFlickerDetectFrequency();
  sem_init(&m_thrd_sem, 0, 0);
  if (detect_cycle_ < 2)
    detect_cycle_ = 2;
  memset(&m_util_list, 0, sizeof(struct FLKFuncPtr));
}

FlickerMgr::~FlickerMgr() {
  if (flicker_para_array_) {
    for (int32_t i = 0; i < FLK_SENSOR_SCENARIO_ID_MAX * 2; i++) {
      if (flicker_para_array_[i]) {
        free(flicker_para_array_[i]);
        flicker_para_array_[i] = nullptr;
      }
    }

    free(flicker_para_array_);
    flicker_para_array_ = nullptr;
  }
  sem_destroy(&m_thrd_sem);
}
/*
template <typename T>
struct INST_T {
  std::once_flag onceFlag;
  std::unique_ptr<T> instance;
};
*/

#define MY_INST INST_T<FlickerMgr>
static std::array<MY_INST, FLK_SENSOR_IDX_MAX> gMultiton;

FlickerMgr* FlickerMgr::GetInstance(int32_t sensorIdx) {
  if (sensorIdx >= FLK_SENSOR_IDX_MAX || sensorIdx < 0) {
    sensorIdx = FLK_SENSOR_IDX_MAX - 1;
    return NULL;
  }

  MY_INST& rSingleton = gMultiton[sensorIdx];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<FlickerMgr>(sensorIdx);
  });

  return rSingleton.instance.get();
}

/***********************************************************
 * Flicker life cycle
 **********************************************************/
int32_t FlickerMgr::Init(int32_t const i4SensorDev, int32_t const i4SensorId,
  const FLKFuncPtr& func_ptr) {
  std::lock_guard<std::mutex> lock(lock_);
  m_util_list = func_ptr;
  logD(0, "[%s] +++ SensorDev/SensorId(%d, %d)", __FUNCTION__, i4SensorDev,
       i4SensorId);
  setDebug();
  flk_autotest_ = PROPERTY_GET(PROP_FLK_AUTOTEST, 0);
  // logD(0, "init flicker custom adaptor.");
  sensor_dev_ = i4SensorDev;
  sensor_id_ = i4SensorId;
  FlickerPlatformAdapter* flicker_ptr =
      FlickerPlatformAdapter::getInstance(sensor_idx_);
  if (flicker_ptr != NULL) {
    flicker_ptr->init(sensor_dev_, sensor_id_, func_ptr);
    flicker_ptr->setFlickerAutoTest(flk_autotest_);
  } else {
    logE("[%s] PlatformAdapter getInstance fail", __FUNCTION__);
  }

  if (already_get_flicker_para_ == 0) {
    logD(0, "[%s] getFlickerParametersAll", __FUNCTION__);
    getFlickerParametersAll(FLK_SENSOR_SCENARIO_ID_MAX * 2, FLK_MAX_BIN_NUM);
    already_get_flicker_para_ = 1;
  }
  logD(0, "[%s] ---", __FUNCTION__);
  return S_3A_OK;
}

int32_t FlickerMgr::Uninit() {
  std::lock_guard<std::mutex> lock(lock_);
  logD(0, "[%s] +++", __FUNCTION__);
  FlickerPlatformAdapter* flicker_ptr =
      FlickerPlatformAdapter::getInstance(sensor_idx_);
  if (flicker_ptr != NULL) {
    flicker_ptr->uninit();
  } else {
    logE("[%s] PlatformAdapter getInstance fail", __FUNCTION__);
  }
  logD(0, "[%s] ---", __FUNCTION__);
  return S_3A_OK;
}

int32_t FlickerMgr::Config(const flicker_config_info& info) {
  std::lock_guard<std::mutex> lock(lock_);
  logD(0, "[%s] +++", __FUNCTION__);
  sensor_mode_ = info.sensorMode;
  tg_w_ = info.width;
  tg_ht_ = info.height;
  tg_w_real_ = info.TGwidth;
  tg_ht_real_ = info.TGHeight;
  sensor_pixelclk_freq_ = info.SensorPixelClkFreq;
  pixels_in_line_ = info.PixelsInLine;
  rgbwMode_ = info.rgbwMode;
  if (info.minfps == 60000 && info.maxfps == 60000) {
    is_60_fps_ = 1;
    detect_cycle_ = cust_getFlickerDetectFrequency() * 2;
  } else {
    is_60_fps_ = 0;
    detect_cycle_ = cust_getFlickerDetectFrequency();
  }
  FlickerPlatformAdapter::getInstance(sensor_idx_)
      ->getFLKStatConfig(&flk_stat_config_);
  ThreadControl(FLKMGR_THREAD_CREATE);
  logD(0, "[%s] ---", __FUNCTION__);
  return MTRUE;
}

int32_t FlickerMgr::LightWeightReConfig(const flicker_config_info& info) {
  std::lock_guard<std::mutex> lock(lock_);
  logD(0, "[%s] +++", __FUNCTION__);
  if (sensor_mode_ != info.sensorMode) {
    inform_sensor_mode_change_ = 1;
    sensor_mode_ = info.sensorMode;
    tg_w_real_ = info.TGwidth;
    tg_ht_real_ = info.TGHeight;
    sensor_pixelclk_freq_ = info.SensorPixelClkFreq;
    pixels_in_line_ = info.PixelsInLine;
  } else {
    inform_sensor_mode_change_ = 0;
  }

  logD(0, "[%s] ---", __FUNCTION__);
  return MTRUE;
}


// MBOOL FlickerMgr::reconfig(MVOID *pDBinInfo __unused, MVOID *pOutRegCfg
// __unused)
//{
///*
//    if(pDBinInfo == NULL || pOutRegCfg == NULL) {
//            CAM_LOGE("[%s] : pDBinInfo is NULL or pOutRegCfg is NULL",
//            __FUNCTION__); return MFALSE;
//    }
//
//    std::lock_guard<std::mutex> lock(lock_);
//    setWindowInfoReconfig(&img_w_, &img_ht_, &window_w_, &window_ht_,
//    pDBinInfo, pOutRegCfg);
//*/
//    return MTRUE;
//}

int32_t FlickerMgr::Stop() {
  std::lock_guard<std::mutex> lock(lock_);

  logD(0, "[%s] +++ SensorIdx(%d)", __FUNCTION__, sensor_idx_);
  ThreadControl(FLKMGR_THREAD_CLOSE);
  if (detach()) {
    return MFALSE;
  }
  if (algo_not_init_ == 0) {
    uninit_algo();
    algo_not_init_ = 1;
  }

  logD(0, "[%s] --- SensorIdx(%d)", __FUNCTION__, sensor_idx_);

  return MTRUE;
}

int32_t FlickerMgr::Pause() {
  std::lock_guard<std::mutex> lock(lock_);

  logD(0, "[%s] +++ SensorIdx(%d)", __FUNCTION__, sensor_idx_);
  if (detach()) {
    return MFALSE;
  }
  if (algo_not_init_ == 0) {
    uninit_algo();
    algo_not_init_ = 1;
  }
  logD(0, "[%s] --- SensorIdx(%d)", __FUNCTION__, sensor_idx_);

  return MTRUE;
}


/***********************************************************
 * Flicker life cycle - init
 **********************************************************/

/***********************************************************
 * Flicker life cycle - config
 **********************************************************/

/***********************************************************
 * Flicker life cycle - start
 **********************************************************/
int32_t FlickerMgr::isAttach() {
  std::lock_guard<std::mutex> lock(attach_lock_);

  int32_t notAttach = 0;
  notAttach = PROPERTY_GET(PROP_FLK_NOT_ATTACH, 0);
  if (notAttach)
    return 0;

  return is_attach_;
}

int32_t FlickerMgr::attach(FLK_ATTACH_PRIO_T prio) {
  std::lock_guard<std::mutex> lock(attach_lock_);

  /*  if (!getInfo()) {
        logD(0, "attach(): no flicker. sensor_idx_(%d)", sensor_idx_);
        return -1;
    }*/

  if (prio == FLK_ATTACH_PRIO_LOW) {
    logD(0, "[%s] No attach due to low priority sensor. SensorIdx(%d)",
         __FUNCTION__, sensor_idx_);
    return -1;
  } else { /* FLK_ATTACH_PRIO_MEDIUM or FLK_ATTACH_PRIO_HIGH */
    if (attach_count_ >= max_attach_num_) {
      logD(0, "[%s] achieve max attach number(%d). SensorIdx(%d)", __FUNCTION__,
           max_attach_num_, sensor_idx_);
      return -1;
    }

    attach_count_++;
    is_attach_ = 1;
  }

  logD(0, "[%s] isAttach(%d), count(%d/%d). SensorIdx(%d)", __FUNCTION__,
       is_attach_, attach_count_, max_attach_num_, sensor_idx_);

  return 0;
}

int32_t FlickerMgr::detach() {
  std::lock_guard<std::mutex> lock(attach_lock_);

  if (!is_attach_) {
    logD(0, "[%s] not attach before. SensorIdx(%d)", __FUNCTION__, sensor_idx_);
    return -1;
  }

  attach_count_--;
  is_attach_ = 0;
  logD(0, "[%s] count(%d/%d). SensorIdx(%d)", __FUNCTION__, attach_count_,
       max_attach_num_, sensor_idx_);

  return 0;
}

static inline int32_t fileGetFlickerPara(FILE* fp) {
  if (!fp) {
    logE("[%s] invalid fp.", __FUNCTION__);
    return -1;
  }

  int32_t para;
  if (fscanf(fp, "%d", &para) > 0) {
    logD(0, "[%s] %d.", __FUNCTION__, para);
    return para;
  } else {
    logE("[%s] failed to get para.", __FUNCTION__);
    return -1;
  }
}
static int32_t getFlickerParametersFile(int32_t sensorMode,
                                        FlickerExtPara* flickerExtPara)
    __attribute__((unused));
static int32_t getFlickerParametersFile(int32_t sensorMode,
                                        FlickerExtPara* flickerExtPara) {
  logD(0, "[%s] sensorMode(%d).", __FUNCTION__, sensorMode);

  const char* paraFile;
  if (sensorMode == FLK_SENSOR_SCENARIO_ID_NORMAL_PREVIEW) {
    paraFile = FLK_PARA_PREVIEW_FILE;
  } else if (sensorMode == FLK_SENSOR_SCENARIO_ID_NORMAL_VIDEO) {
    paraFile = FLK_PARA_VIDEO_FILE;
  } else if (sensorMode == FLK_SENSOR_SCENARIO_ID_NORMAL_CAPTURE) {
    paraFile = FLK_PARA_CAPTURE_FILE;
  } else if (sensorMode == FLK_SENSOR_SCENARIO_ID_HIGHSPEED_VIDEO) {
    paraFile = FLK_PARA_SLIM_VIDEO1_FILE;
  } else if (sensorMode == FLK_SENSOR_SCENARIO_ID_SLIM_VIDEO) {
    paraFile = FLK_PARA_SLIM_VIDEO2_FILE;
  } else if (sensorMode == FLK_SENSOR_SCENARIO_ID_CUSTOM1) {
    paraFile = FLK_PARA_CUSTOM1_FILE;
  } else if (sensorMode == FLK_SENSOR_SCENARIO_ID_CUSTOM2) {
    paraFile = FLK_PARA_CUSTOM2_FILE;
  } else if (sensorMode == FLK_SENSOR_SCENARIO_ID_CUSTOM3) {
    paraFile = FLK_PARA_CUSTOM3_FILE;
  } else if (sensorMode == FLK_SENSOR_SCENARIO_ID_CUSTOM4) {
    paraFile = FLK_PARA_CUSTOM4_FILE;
  } else if (sensorMode == FLK_SENSOR_SCENARIO_ID_CUSTOM5) {
    paraFile = FLK_PARA_CUSTOM5_FILE;
  } else {
    logE("[%s] invalid sensor mode.", __FUNCTION__);
    return -1;
  }

  FILE* fp = fopen(paraFile, "r");
  if (!fp) {
    logE("[%s] failed to open para file.", __FUNCTION__);
    return -1;
  }

  flickerExtPara->flicker_freq[0] = fileGetFlickerPara(fp);
  flickerExtPara->flicker_freq[1] = fileGetFlickerPara(fp);
  flickerExtPara->flicker_freq[2] = fileGetFlickerPara(fp);
  flickerExtPara->flicker_freq[3] = fileGetFlickerPara(fp);
  flickerExtPara->flicker_freq[4] = fileGetFlickerPara(fp);
  flickerExtPara->flicker_freq[5] = fileGetFlickerPara(fp);
  flickerExtPara->flicker_freq[6] = fileGetFlickerPara(fp);
  flickerExtPara->flicker_freq[7] = fileGetFlickerPara(fp);
  flickerExtPara->flicker_freq[8] = fileGetFlickerPara(fp);
  flickerExtPara->flicker_grad_threshold = fileGetFlickerPara(fp);
  flickerExtPara->flicker_search_range = fileGetFlickerPara(fp);
  flickerExtPara->min_past_frames = fileGetFlickerPara(fp);
  flickerExtPara->max_past_frames = fileGetFlickerPara(fp);
  flickerExtPara->ev50_l50.m = fileGetFlickerPara(fp);
  flickerExtPara->ev50_l50.b_l = fileGetFlickerPara(fp);
  flickerExtPara->ev50_l50.b_r = fileGetFlickerPara(fp);
  flickerExtPara->ev50_l50.offset = fileGetFlickerPara(fp);
  flickerExtPara->ev50_l60.m = fileGetFlickerPara(fp);
  flickerExtPara->ev50_l60.b_l = fileGetFlickerPara(fp);
  flickerExtPara->ev50_l60.b_r = fileGetFlickerPara(fp);
  flickerExtPara->ev50_l60.offset = fileGetFlickerPara(fp);
  flickerExtPara->ev60_l50.m = fileGetFlickerPara(fp);
  flickerExtPara->ev60_l50.b_l = fileGetFlickerPara(fp);
  flickerExtPara->ev60_l50.b_r = fileGetFlickerPara(fp);
  flickerExtPara->ev60_l50.offset = fileGetFlickerPara(fp);
  flickerExtPara->ev60_l60.m = fileGetFlickerPara(fp);
  flickerExtPara->ev60_l60.b_l = fileGetFlickerPara(fp);
  flickerExtPara->ev60_l60.b_r = fileGetFlickerPara(fp);
  flickerExtPara->ev60_l60.offset = fileGetFlickerPara(fp);
  flickerExtPara->ev50_thresholds[0] = fileGetFlickerPara(fp);
  flickerExtPara->ev50_thresholds[1] = fileGetFlickerPara(fp);
  flickerExtPara->ev60_thresholds[0] = fileGetFlickerPara(fp);
  flickerExtPara->ev60_thresholds[1] = fileGetFlickerPara(fp);
  flickerExtPara->freq_feature_index[0] = fileGetFlickerPara(fp);
  flickerExtPara->freq_feature_index[1] = fileGetFlickerPara(fp);
  int32_t ret = fclose(fp);
  if (ret == EOF) {
    logE("[%s] fclose fail.", __FUNCTION__);
  }

  return 0;
}

int32_t FlickerMgr::getFlickerParametersAll(int32_t sensorModeTotal,
                                            int32_t binRatioTotal) {
  /* get sensor id */
  logD(0,
       "[%s] SensorId(%d), SensorDev(%d), SensorMode total(%d),"
       " binRatio total(%d).",
       __FUNCTION__, sensor_id_, sensor_dev_, sensorModeTotal, binRatioTotal);

  int32_t err = 0;
  int8_t bufcheck = 1;
  if (flicker_para_array_ == nullptr) {
    bufcheck = 0;
  } else {
    for (int i = 0; i < FLK_SENSOR_SCENARIO_ID_MAX * 2; i++) {
      if (flicker_para_array_[i] == nullptr) {
        bufcheck = 0;
        break;
      }
    }
  }
  if (bufcheck) {
    // err = nvGetFlickerParaAll(sensor_id_, sensor_dev_, sensorModeTotal,
    //                          binRatioTotal, &flicker_para_array_);
    err = m_util_list.GetPara(sensor_id_, sensor_dev_, sensorModeTotal,
                              binRatioTotal, &flicker_para_array_);
    // Debug use
    int32_t i = 0, j = 0;
    float flicker_cycle_50hz = 0;
    float flicker_cycle_60hz = 0;
    for (i = 0; i < FLK_SENSOR_SCENARIO_ID_MAX * 2; i++) {
      for (j = 0; j < FLK_MAX_BIN_NUM; j++) {
        if (flicker_para_array_[i][j].sensor_setting.pclk != 0) {
          flicker_cycle_50hz =
              static_cast<float>(
                  flicker_para_array_[i][j].sensor_setting.column_length *
                  flicker_para_array_[i][j].sensor_setting.line_length) /
              static_cast<float>(
                  flicker_para_array_[i][j].sensor_setting.pclk) *
              100.0f;
          flicker_cycle_60hz =
              static_cast<float>(
                  flicker_para_array_[i][j].sensor_setting.column_length *
                  flicker_para_array_[i][j].sensor_setting.line_length) /
              static_cast<float>(
                  flicker_para_array_[i][j].sensor_setting.pclk) *
              120.0f;
          if (flicker_cycle_50hz < 1.5 || flicker_cycle_60hz < 1.5) {
            logE(
                "flicker cycle is too small, sensor scenario:%d bin_ratio:%d "
                "50Hz:%f 60Hz:%f",
                i, j, flicker_cycle_50hz, flicker_cycle_60hz);
          }
          /*if (flk_autotest_ == 1) {
            if (flicker_cycle_50hz < 1.5 || flicker_cycle_60hz < 1.5) {
              logD(0, "[CAT][flicker] FlickerCycleCheck:Fail");
            } else {
              logD(0, "[CAT][flicker] FlickerCycleCheck:Pass");
            }
          }*/
        }
        logD(2, "flicker_para_array_[%d][%d].flickerGradThreshold = %d", i, j,
             flicker_para_array_[i][j].flickerGradThreshold);
        logD(2, "flicker_para_array_[%d][%d].flickerSearchRange = %d", i, j,
             flicker_para_array_[i][j].flickerSearchRange);
      }
    }
  }

  if (err) {
    logE("[%s] nvGetFlickerParaAll fail.", __FUNCTION__);
    return MFALSE;
  }

  /* note that, sdcard could be removed */
  return MTRUE;
}

MVOID FlickerMgr::getTargetParameter(int32_t sensorMode,
                                     int32_t ratio,
                                     void* para) {
  logD(2, "[%s] SensorMode(%d), ratio(%d)", __FUNCTION__, sensorMode, ratio);

  int32_t ratioIndex = fmax(0, ratio - 1);
  if (ratio <= 0) {
    logE("[%s] bin ratio(%d) is wrong.", __FUNCTION__, ratio);
  }
  (reinterpret_cast<FlickerExtPara*>(para))->flicker_freq[0] =
      flicker_para_array_[sensorMode][ratioIndex].flickerFreq[0];
  (reinterpret_cast<FlickerExtPara*>(para))->flicker_freq[1] =
      flicker_para_array_[sensorMode][ratioIndex].flickerFreq[1];
  (reinterpret_cast<FlickerExtPara*>(para))->flicker_freq[2] =
      flicker_para_array_[sensorMode][ratioIndex].flickerFreq[2];
  (reinterpret_cast<FlickerExtPara*>(para))->flicker_freq[3] =
      flicker_para_array_[sensorMode][ratioIndex].flickerFreq[3];
  (reinterpret_cast<FlickerExtPara*>(para))->flicker_freq[4] =
      flicker_para_array_[sensorMode][ratioIndex].flickerFreq[4];
  (reinterpret_cast<FlickerExtPara*>(para))->flicker_freq[5] =
      flicker_para_array_[sensorMode][ratioIndex].flickerFreq[5];
  (reinterpret_cast<FlickerExtPara*>(para))->flicker_freq[6] =
      flicker_para_array_[sensorMode][ratioIndex].flickerFreq[6];
  (reinterpret_cast<FlickerExtPara*>(para))->flicker_freq[7] =
      flicker_para_array_[sensorMode][ratioIndex].flickerFreq[7];
  (reinterpret_cast<FlickerExtPara*>(para))->flicker_freq[8] =
      flicker_para_array_[sensorMode][ratioIndex].flickerFreq[8];
  (reinterpret_cast<FlickerExtPara*>(para))->flicker_grad_threshold =
      flicker_para_array_[sensorMode][ratioIndex].flickerGradThreshold;
  (reinterpret_cast<FlickerExtPara*>(para))->flicker_search_range =
      flicker_para_array_[sensorMode][ratioIndex].flickerSearchRange;
  (reinterpret_cast<FlickerExtPara*>(para))->min_past_frames =
      flicker_para_array_[sensorMode][ratioIndex].minPastFrames;
  (reinterpret_cast<FlickerExtPara*>(para))->max_past_frames =
      flicker_para_array_[sensorMode][ratioIndex].maxPastFrames;
  (reinterpret_cast<FlickerExtPara*>(para))->ev50_l50.m =
      flicker_para_array_[sensorMode][ratioIndex].EV50_L50.m;
  (reinterpret_cast<FlickerExtPara*>(para))->ev50_l50.b_l =
      flicker_para_array_[sensorMode][ratioIndex].EV50_L50.b_l;
  (reinterpret_cast<FlickerExtPara*>(para))->ev50_l50.b_r =
      flicker_para_array_[sensorMode][ratioIndex].EV50_L50.b_r;
  (reinterpret_cast<FlickerExtPara*>(para))->ev50_l50.offset =
      flicker_para_array_[sensorMode][ratioIndex].EV50_L50.offset;
  (reinterpret_cast<FlickerExtPara*>(para))->ev50_l60.m =
      flicker_para_array_[sensorMode][ratioIndex].EV50_L60.m;
  (reinterpret_cast<FlickerExtPara*>(para))->ev50_l60.b_l =
      flicker_para_array_[sensorMode][ratioIndex].EV50_L60.b_l;
  (reinterpret_cast<FlickerExtPara*>(para))->ev50_l60.b_r =
      flicker_para_array_[sensorMode][ratioIndex].EV50_L60.b_r;
  (reinterpret_cast<FlickerExtPara*>(para))->ev50_l60.offset =
      flicker_para_array_[sensorMode][ratioIndex].EV50_L60.offset;
  (reinterpret_cast<FlickerExtPara*>(para))->ev60_l50.m =
      flicker_para_array_[sensorMode][ratioIndex].EV60_L50.m;
  (reinterpret_cast<FlickerExtPara*>(para))->ev60_l50.b_l =
      flicker_para_array_[sensorMode][ratioIndex].EV60_L50.b_l;
  (reinterpret_cast<FlickerExtPara*>(para))->ev60_l50.b_r =
      flicker_para_array_[sensorMode][ratioIndex].EV60_L50.b_r;
  (reinterpret_cast<FlickerExtPara*>(para))->ev60_l50.offset =
      flicker_para_array_[sensorMode][ratioIndex].EV60_L50.offset;
  (reinterpret_cast<FlickerExtPara*>(para))->ev60_l60.m =
      flicker_para_array_[sensorMode][ratioIndex].EV60_L60.m;
  (reinterpret_cast<FlickerExtPara*>(para))->ev60_l60.b_l =
      flicker_para_array_[sensorMode][ratioIndex].EV60_L60.b_l;
  (reinterpret_cast<FlickerExtPara*>(para))->ev60_l60.b_r =
      flicker_para_array_[sensorMode][ratioIndex].EV60_L60.b_r;
  (reinterpret_cast<FlickerExtPara*>(para))->ev60_l60.offset =
      flicker_para_array_[sensorMode][ratioIndex].EV60_L60.offset;
  (reinterpret_cast<FlickerExtPara*>(para))->ev50_thresholds[0] =
      flicker_para_array_[sensorMode][ratioIndex].EV50_thresholds[0];
  (reinterpret_cast<FlickerExtPara*>(para))->ev50_thresholds[1] =
      flicker_para_array_[sensorMode][ratioIndex].EV50_thresholds[1];
  (reinterpret_cast<FlickerExtPara*>(para))->ev60_thresholds[0] =
      flicker_para_array_[sensorMode][ratioIndex].EV60_thresholds[0];
  (reinterpret_cast<FlickerExtPara*>(para))->ev60_thresholds[1] =
      flicker_para_array_[sensorMode][ratioIndex].EV60_thresholds[1];
  (reinterpret_cast<FlickerExtPara*>(para))->freq_feature_index[0] =
      flicker_para_array_[sensorMode][ratioIndex].freq_feature_index[0];
  (reinterpret_cast<FlickerExtPara*>(para))->freq_feature_index[1] =
      flicker_para_array_[sensorMode][ratioIndex].freq_feature_index[1];
  (reinterpret_cast<FlickerExtPara*>(para))->sensor_setting.pclk =
      flicker_para_array_[sensorMode][ratioIndex].sensor_setting.pclk;
  (reinterpret_cast<FlickerExtPara*>(para))->sensor_setting.line_length =
      flicker_para_array_[sensorMode][ratioIndex].sensor_setting.line_length;
  (reinterpret_cast<FlickerExtPara*>(para))->sensor_setting.column_length =
      flicker_para_array_[sensorMode][ratioIndex].sensor_setting.column_length;
  (reinterpret_cast<FlickerExtPara*>(para))->is_auto_gen =
      flicker_para_array_[sensorMode][ratioIndex].is_auto_gen;

  logD(2, "getTargetParameter(): para->flickerFreq[0] = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->flicker_freq[0]);
  logD(2, "getTargetParameter(): para->flickerFreq[1] = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->flicker_freq[1]);
  logD(2, "getTargetParameter(): para->flickerFreq[2] = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->flicker_freq[2]);
  logD(2, "getTargetParameter(): para->flickerFreq[3] = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->flicker_freq[3]);
  logD(2, "getTargetParameter(): para->flickerFreq[4] = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->flicker_freq[4]);
  logD(2, "getTargetParameter(): para->flickerFreq[5] = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->flicker_freq[5]);
  logD(2, "getTargetParameter(): para->flickerFreq[6] = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->flicker_freq[6]);
  logD(2, "getTargetParameter(): para->flickerFreq[7] = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->flicker_freq[7]);
  logD(2, "getTargetParameter(): para->flickerFreq[8] = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->flicker_freq[8]);
  logD(2, "getTargetParameter(): para->flickerGradThreshold = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->flicker_grad_threshold);
  logD(2, "getTargetParameter(): para->flickerSearchRange = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->flicker_search_range);
  logD(2, "getTargetParameter(): para->minPastFrames = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->min_past_frames);
  logD(2, "getTargetParameter(): para->maxPastFrames = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->max_past_frames);
  logD(2, "getTargetParameter(): para->EV50_L50.m = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->ev50_l50.m);
  logD(2, "getTargetParameter(): para->EV50_L50.b_l = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->ev50_l50.b_l);
  logD(2, "getTargetParameter(): para->EV50_L50.b_r = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->ev50_l50.b_r);
  logD(2, "getTargetParameter(): para->EV50_L50.offset = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->ev50_l50.offset);
  logD(2, "getTargetParameter(): para->EV50_L60.m = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->ev50_l60.m);
  logD(2, "getTargetParameter(): para->EV50_L60.b_l = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->ev50_l60.b_l);
  logD(2, "getTargetParameter(): para->EV50_L60.b_r = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->ev50_l60.b_r);
  logD(2, "getTargetParameter(): para->EV50_L60.offset = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->ev50_l60.offset);
  logD(2, "getTargetParameter(): para->EV60_L50.m = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->ev60_l50.m);
  logD(2, "getTargetParameter(): para->EV60_L50.b_l = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->ev60_l50.b_l);
  logD(2, "getTargetParameter(): para->EV60_L50.b_r = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->ev60_l50.b_r);
  logD(2, "getTargetParameter(): para->EV60_L50.offset = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->ev60_l50.offset);
  logD(2, "getTargetParameter(): para->EV60_L60.m = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->ev60_l60.m);
  logD(2, "getTargetParameter(): para->EV60_L60.b_l = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->ev60_l60.b_l);
  logD(2, "getTargetParameter(): para->EV60_L60.b_r = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->ev60_l60.b_r);
  logD(2, "getTargetParameter(): para->EV60_L60.offset = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->ev60_l60.offset);
  logD(2, "getTargetParameter(): para->EV50_thresholds[0] = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->ev50_thresholds[0]);
  logD(2, "getTargetParameter(): para->EV50_thresholds[1] = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->ev50_thresholds[1]);
  logD(2, "getTargetParameter(): para->EV60_thresholds[0] = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->ev60_thresholds[0]);
  logD(2, "getTargetParameter(): para->EV60_thresholds[1] = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->ev60_thresholds[1]);
  logD(2, "getTargetParameter(): para->freq_feature_index[0] = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->freq_feature_index[0]);
  logD(2, "getTargetParameter(): para->freq_feature_index[1] = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->freq_feature_index[1]);
  logD(2, "getTargetParameter(): para->sensor_setting.pclk = %lld",
       (reinterpret_cast<FlickerExtPara*>(para))->sensor_setting.pclk);
  logD(2, "getTargetParameter(): para->sensor_setting.line_length = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->sensor_setting.line_length);
  logD(2, "getTargetParameter(): para->sensor_setting.column_length = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->sensor_setting.column_length);
  logD(2, "getTargetParameter(): para->is_auto_gen = %d",
       (reinterpret_cast<FlickerExtPara*>(para))->is_auto_gen);
}

int32_t FlickerMgr::init_algo() {
  logD(2, "[%s] +++ users_(%d), SensorIdx(%d)", __FUNCTION__,
       std::atomic_load(&users_), sensor_idx_);

  /* get flicker init hz from custom */
  int32_t initFreq = 0;
  cust_getFlickerHalPara(&initFreq, &max_detect_exp_us_);

  /* get flicker init hz from the last result */
  if (flicker_state_)
    initFreq = flicker_state_;

  /* get flicker init hz from property */
  int32_t propDefFlicker = 0;
  propDefFlicker = PROPERTY_GET(PROP_FLK_DEF_HZ, 0);
  if (propDefFlicker)
    initFreq = propDefFlicker;

  /* set flicker init hz  */
  logD(2, "[%s] init flicker Hz(%d).", __FUNCTION__, initFreq);
  setFlickerState(initFreq);

  if (std::atomic_load(&users_) > 0) {
    logE("[%s] users_(%d) had created. SensorIdx(%d)", __FUNCTION__,
         std::atomic_load(&users_), sensor_idx_);
  } else {
    std::atomic_fetch_add((&users_), 1);
  }

  /* get pixel clock */
  int32_t err = 0;
  pixels_in_line_ &= 0x0000FFFF;
  uint32_t pixel_line_check = pixels_in_line_;

  logD(2, "[%s] pixel clock(%lld), line length(%d), grab height(%d).",
       __FUNCTION__, sensor_pixelclk_freq_,
       static_cast<int32_t>(pixels_in_line_), static_cast<int32_t>(img_ht_));

  /* check binning */
  int32_t ratio = tg_ht_real_ / tg_ht_;
  float rz_ratio = 1.0f;
  ratio = PROPERTY_GET(PROP_FLK_RATIO, ratio);
  if (ratio > 1) {
    pixels_in_line_ *= ratio;
    logD(2, "[%s] update bin ratio(%d), line length(%u).", __FUNCTION__, ratio,
         pixels_in_line_);
  } else {
    rz_ratio = static_cast<float>(tg_ht_real_) / tg_ht_;
    pixels_in_line_ = static_cast<unsigned int>(pixels_in_line_ * rz_ratio);
    logD(2, "[%s] update rz ratio(%f), line length(%u).", __FUNCTION__,
         rz_ratio, pixels_in_line_);
  }
  //    android_atomic_inc(&users_);

  /* get sensor mode */
  FlickerPlatformAdapter* flicker_ptr =
      FlickerPlatformAdapter::getInstance(sensor_idx_);
  int32_t sensorMode = 0;
  if (flicker_ptr != NULL) {
    flicker_ptr->getSensorMode(sensor_mode_, sensor_type_, &sensorMode);
  } else {
    logE("PlatformAdapter getInstance fail");
  }
  int32_t sensorBinningRatio =
      cust_getSensorBinningRatio(sensor_id_, sensor_mode_);
  pixels_in_line_ *= sensorBinningRatio;
  pixel_line_check *= sensorBinningRatio;
  if (sensorBinningRatio != 1) {
    logD(0, "[%s] Update pixel line with sensor binning ratio (%d).",
         __FUNCTION__, sensorBinningRatio);
  }
  /* get parameters and set to algo */
  FlickerExtPara para = {};
  if (sensor_type_ == FLK_SENSOR_TYPE_NORMAL) {
    getTargetParameter(sensor_mode_, ratio, reinterpret_cast<void*>(&para));
  } else {
    getTargetParameter(sensor_mode_ + FLK_SENSOR_SCENARIO_ID_MAX, ratio,
                       reinterpret_cast<void*>(&para));
  }
  int32_t propFlkReadFile = 0;
  propFlkReadFile = PROPERTY_GET(PROP_FLK_READ_FILE, 0);
  if (propFlkReadFile)
    getFlickerParametersFile(sensor_mode_, &para);

  FlickerPlatformAdapter::getInstance(sensor_idx_)->setExtPara(para, rz_ratio);
  /* get pixel line, height, width and pixel clock from property */
  sensor_pixelclk_freq_ = PROPERTY_GET(PROP_FLK_CLK, sensor_pixelclk_freq_);
  pixels_in_line_ =
      static_cast<uint32_t>(PROPERTY_GET(PROP_FLK_PIXEL, pixels_in_line_));
  window_w_ = PROPERTY_GET(RPOP_FLK_W, window_w_);
  window_ht_ = PROPERTY_GET(RPOP_FLK_H, window_ht_);
  int8_t sensor_setting_check = 0;
  if (sensor_pixelclk_freq_ != para.sensor_setting.pclk) {
    logE("sensor pixel clock mismatch (parameter:%ld/received:%lu)",
         para.sensor_setting.pclk, sensor_pixelclk_freq_);
    sensor_setting_check = 1;
  }
  if (pixel_line_check != para.sensor_setting.line_length) {
    logE("sensor line length mismatch (parameter:%d/received:%u)",
         para.sensor_setting.line_length, pixel_line_check);
    sensor_setting_check = 1;
  }
  int32_t tg_ht_real_check = tg_ht_real_ - 25;
  if (tg_ht_real_check != para.sensor_setting.column_length) {
    logE("sensor column length mismatch (parameter:%d/received:%d)",
         para.sensor_setting.column_length, tg_ht_real_check);
    sensor_setting_check = 1;
  }
  if (flk_autotest_ == 1) {
    if (sensor_setting_check) {
      logD(0, "[CAT][flicker] FlickerSensorSettingCheck:Fail");
    } else {
      logD(0, "[CAT][flicker] FlickerSensorSettingCheck:Pass");
    }
  }
  /* init flicker algo */
  logD(2, "[%s] flicker_init(%u,%u,%u,%lld).", __FUNCTION__, pixels_in_line_,
       window_ht_ * 3, window_w_, sensor_pixelclk_freq_);
  int64_t t = getMs();

  if (flicker_ptr != NULL) {
    flicker_ptr->init_algo(pixels_in_line_, window_ht_, window_w_,
                           sensor_pixelclk_freq_, sensor_type_);
  } else {
    logE("PlatformAdapter getInstance fail");
  }

  logD(
      0,
      "[%s] SensorIdx(%d) SensorId(%d) SensorMode(%d) SensorType(%d) "
      "initFreq(%d) ratio(%d) clkFreq(%llu) pixelsInLine(%d) imgH(%d) winH(%d) "
      "winW(%d) users_(%d) period(%lld ms)",
      __FUNCTION__, sensor_idx_, sensor_id_, sensor_mode_, sensor_type_,
      initFreq, ratio, sensor_pixelclk_freq_, pixels_in_line_, img_ht_,
      window_ht_, window_w_, std::atomic_load(&users_), getMs() - t);
  return err;
}

int32_t FlickerMgr::uninit_algo() {
  logD(0, "[%s] users_(%d). SensorIdx(%d)", __FUNCTION__,
       std::atomic_load(&users_), sensor_idx_);

  if (users_ <= 0)
    return 0;

  std::atomic_fetch_sub((&users_), 1);
  if (!std::atomic_load(&users_)) {
    FlickerPlatformAdapter::getInstance(sensor_idx_)->uninit_algo();
  }

  return 0;
}

int32_t FlickerMgr::parseFLKBuffer(int32_t sensorType,
                                   int32_t exp,
                                   const void* buf) {
  int32_t dataLen = 0;
  int32_t imgW = 0;
  int32_t imgH = 0;
  int32_t m_frameCycle = 2 - frame_data_num_;
  int32_t ret = -1;
  // AAA_TRACE_D("parseFLK");
  if (is_60_fps_ == 1) {
    m_frameCycle = 3 - frame_data_num_;
    if (m_frameCycle == 1) {
      return 0;
    } else if (m_frameCycle == 2) {
      m_frameCycle = 1;
    }
  }
  FlickerPlatformAdapter* flicker_ptr =
      FlickerPlatformAdapter::getInstance(sensor_idx_);
  if (flicker_ptr != NULL) {
    if (detect_cycle_ > 1) {
      ret = flicker_ptr->setBuf(sensorType, buf, m_frameCycle, &dataLen, &imgW,
                                &imgH);
    } else {  // detect_cycle_ == 1
      ret = flicker_ptr->setBuf(sensorType, buf, current_cycle_, &dataLen,
                                &imgW, &imgH);
    }
  } else {
    logE("PlatformAdapter getInstance fail");
  }
  // AAA_TRACE_END_D;
  if (flk_autotest_ == 1) {
    if (ret != 0) {
      logD(0, "[CAT][flicker] FLKOCheck:Fail");
    } else {
      logD(0, "[CAT][flicker] FLKOCheck:Pass");
    }
  }
  if (ret == -1)
    return ret;
  /* only copy buffer at cycle 1 */
  if (frame_data_num_ == 2 || (frame_data_num_ == 3 && is_60_fps_ == 1))
    return 0;
  int64_t time_diff = abs(sof_timestamp_[1] - sof_timestamp_[0]);
  if (flicker_ptr != NULL) {
    flicker_ptr->setDetectInfo(sensorType, flicker_state_, exp, time_diff);
  } else {
    logE("PlatformAdapter getInstance fail");
    ret - 1;
  }
  exposure_time_ = exp;
  int32_t val_semFLKBuf;
  ::sem_getvalue(&m_thrd_sem, &val_semFLKBuf);
  if (val_semFLKBuf == 0)
    ::sem_post(&m_thrd_sem);

  return 0;
}
int32_t FlickerMgr::analyzeFlickerFrequency() {
  int64_t t = getMs();
  int32_t algoStatus = 2;  // FK100
  int32_t ret = -1;
  FlickerPlatformAdapter* flicker_ptr =
      FlickerPlatformAdapter::getInstance(sensor_idx_);
  if (flicker_ptr != NULL) {
    algoStatus = flicker_ptr->detectFlicker();
  } else {
    logE("PlatformAdapter getInstance fail");
    if (flicker_state_ == HAL_FLICKER_AUTO_60HZ)
      algoStatus = FK120;
    else if (flicker_state_ == HAL_FLICKER_AUTO_50HZ)
      algoStatus = FK100;
  }
  if (ae_detect_cycle_ != 0) {
    score_active_ = 1;
  } else {
    score_active_ = 0;
  }
  if (flicker_ptr != NULL) {
    ret = flicker_ptr->getFlickerScore(&score_50_, &score_60_);
    /*if ((ae_target_mode_ == AE_TARGET_STAGGER_2EXP ||
         ae_target_mode_ == AE_TARGET_STAGGER_3EXP) &&
        hdr_flk_src_ == 0) {
      if (flicker_state_ == HAL_FLICKER_AUTO_60HZ && score_50_ < 0) {
        if (ae_target_mode_ == AE_TARGET_STAGGER_2EXP) {
          hdr_flk_src_ = 1;
        } else {
          hdr_flk_src_ = 2;
        }
        flicker_ptr->setFlickerState(HAL_FLICKER_AUTO_50HZ);
      } else if (flicker_state_ == HAL_FLICKER_AUTO_50HZ && score_60_ < 0) {
        if (ae_target_mode_ == AE_TARGET_STAGGER_2EXP) {
          hdr_flk_src_ = 1;
        } else {
          hdr_flk_src_ = 2;
        }
        flicker_ptr->setFlickerState(HAL_FLICKER_AUTO_60HZ);
      }
    } else if (ae_target_mode_ == AE_TARGET_STAGGER_2EXP && hdr_flk_src_ == 1 ||
               ae_target_mode_ == AE_TARGET_STAGGER_3EXP && hdr_flk_src_ == 2) {
      if (flicker_state_ == HAL_FLICKER_AUTO_60HZ && score_60_ < 0) {
        hdr_flk_src_ = 0;
        flicker_ptr->setFlickerState(HAL_FLICKER_AUTO_60HZ);
      } else if (flicker_state_ == HAL_FLICKER_AUTO_50HZ && score_50_ < 0) {
        hdr_flk_src_ = 0;
        flicker_ptr->setFlickerState(HAL_FLICKER_AUTO_50HZ);
      }
    }*/
  } else {
    logE("PlatformAdapter getInstance fail");
  }
  logD(2, "[%s] detect period(%lld ms) -.", __FUNCTION__, getMs() - t);
  if (flicker_mode_ == FLK_ANTIBANDING_MODE_AUTO) {
    int propFlickerSwitch = -1;
    propFlickerSwitch = PROPERTY_GET(PROP_FLK_SWITCH_EN, -1);
    if (!propFlickerSwitch) {
      logD(0, "flicker state not changed due to property fixed");
    } else {
      if (algoStatus == FK100 && flicker_state_ == HAL_FLICKER_AUTO_60HZ) {
        setFlickerState(HAL_FLICKER_AUTO_50HZ);
        flicker_detect_ = 1;
      } else if (algoStatus == FK120 &&
                 flicker_state_ == HAL_FLICKER_AUTO_50HZ) {
        setFlickerState(HAL_FLICKER_AUTO_60HZ);
        flicker_detect_ = 1;
      } else {
        flicker_detect_ = 0;
      }
    }
  }
  if ((exposure_time_ > 8200 && flicker_state_ == HAL_FLICKER_AUTO_60HZ) ||
      (exposure_time_ > 9800 && flicker_state_ == HAL_FLICKER_AUTO_50HZ)) {
    logD(1,
         "[%s] Input: SensorIdx(%d), ExposureTime(%d), AEDetectCycle(%d)"
         " Output: State(%d) Score50/60(%d/%d) ScoreActive(%d)",
         __FUNCTION__, sensor_idx_, exposure_time_, ae_detect_cycle_,
         flicker_state_, score_50_, score_60_, score_active_);
  } else {
    logD(1,
         "[%s] Input: SensorIdx(%d), ExposureTime(%d) too short, "
         "AEDetectCycle(%d)"
         " Output: State(%d) Score50/60(%d/%d) ScoreActive(%d)",
         __FUNCTION__, sensor_idx_, exposure_time_, ae_detect_cycle_,
         flicker_state_, score_50_, score_60_, score_active_);
  }
  return 0;
}

int32_t FlickerMgr::setFlickerState(int32_t state) {
  logD(2, "[%s] %d.", __FUNCTION__, state);

  if (flicker_state_ == state)
    return 0;

  logD(0, "[%s] state change(%d->%d).", __FUNCTION__, flicker_state_, state);

  flicker_state_ = state;

  /* must be called every time we change the flicker table */
  FlickerPlatformAdapter::getInstance(sensor_idx_)
      ->setFlickerState(flicker_state_);
  FlickerPlatformAdapter::getInstance(sensor_idx_)->resetQueue(flicker_state_);

  return 0;
}

int32_t FlickerMgr::Start(const flicker_start_info& info) {
  std::lock_guard<std::mutex> lock(lock_);

  logD(0, "[%s] +++ SensorIdx(%d)", __FUNCTION__, sensor_idx_);
  /*if (attach(info.prio)) {
    return MFALSE;
  }*/
  /* set debug */
  setDebug();
  flk_autotest_ = PROPERTY_GET(PROP_FLK_AUTOTEST, 0);
  logD(2,
       "[%s] SensorMode(%d) HBIN_INFO(W:%d/H:%d) "
       "TG_SIZE(W:%d/H:%d) PixelClk(%lld) PixelsInLine(%u) rgbwMode(%d)",
       __FUNCTION__, sensor_mode_, tg_w_, tg_ht_, tg_w_real_, tg_ht_real_,
       sensor_pixelclk_freq_, pixels_in_line_, rgbwMode_);
  FlickerPlatformAdapter* flicker_ptr =
      FlickerPlatformAdapter::getInstance(sensor_idx_);
  if (flicker_ptr != NULL)
    flicker_ptr->setWindowInfo(&img_w_, &img_ht_, &window_w_, &window_ht_,
                               tg_w_, tg_ht_);
  else
    logE("PlatformAdapter getInstance fail");

  int32_t logFlk = 0;
  int32_t outlinedataFlk = 0;
  int32_t systraceFlk = 0;
  int32_t algoProperty = 0;
  algoProperty = PROPERTY_GET(PROP_FLK_LOG, 0);
  systraceFlk = PROPERTY_GET(PROP_FLK_SYSTRACE, 0);
  if (algoProperty == 0) {
    logFlk = 0;
    outlinedataFlk = 0;
  } else if (algoProperty == 1) {
    logFlk = 1;
    outlinedataFlk = 0;
  } else if (algoProperty == 2) {
    logFlk = 1;
    outlinedataFlk = 1;
  }
  int32_t loglevel = (systraceFlk << 2) + (outlinedataFlk << 1) + logFlk;
  logD(2, "prop_log:%d, prop_data:%d, loglevel:%d", logFlk, outlinedataFlk,
       loglevel);
  if (flicker_ptr != NULL)
    flicker_ptr->setLogLevel(loglevel);
  else
    logE("PlatformAdapter getInstance fail");

  /*if (init_algo()) {
    logE("[%s] failed to init. SensorIdx(%d)", __FUNCTION__, sensor_idx_);
    return MFALSE;
  }*/

  if (flicker_ptr != NULL) {
    flicker_ptr->getFrameRateType(&decrease_frame_rate_type_);
    logD(0, "[%s] decrease_frame_rate_type_(%d)", __FUNCTION__,
         decrease_frame_rate_type_);
  } else {
    logE("PlatformAdapter getInstance fail");
  }
  if (flicker_mode_ == FLK_ANTIBANDING_MODE_AUTO) {
    if (decrease_frame_rate_type_ == FLK_DECREASE_FRAMERATE_TYPE_ALWAYS ||
        sensor_type_ != FLK_SENSOR_TYPE_NORMAL) {
      frame_rate_active_ = 1;
    } else {
      // When FLK_DECREASE_FRAMERATE_TYPE_DYNAMIC FrameRateActive default
      // value shoule be 0
      frame_rate_active_ = 0;
    }
  }
  current_frame_ = 0;
  current_cycle_ = 0;
  logD(2, "[%s] --- SensorIdx(%d)", __FUNCTION__, sensor_idx_);

  return 0;
}

int32_t FlickerMgr::SetParam(const flicker_input_info& info) {
  std::lock_guard<std::mutex> lock(lock_);

  logD(2, "[%s] flickerMode(%d) sensorType(%d) isMaster(%d) aeTargetMode(%d)"
       " aeMode(%d) sensorMode(%d)", __FUNCTION__, info.flickerMode,
       info.sensorType, info.isMaster, info.aeTargetMode, info.aeMode,
       info.sensorMode);

  ae_mode_ = info.aeMode;
  if (flicker_mode_ != info.flickerMode) {
    logD(0, "[%s] mode change(%d->%d).", __FUNCTION__, flicker_mode_,
         info.flickerMode);
    if (info.flickerMode == FLK_ANTIBANDING_MODE_AUTO) {
      FlickerPlatformAdapter* flicker_ptr =
          FlickerPlatformAdapter::getInstance(sensor_idx_);
      if (flicker_ptr != NULL) {
        if (decrease_frame_rate_type_ == FLK_DECREASE_FRAMERATE_TYPE_ALWAYS) {
          frame_rate_active_ = 1;
        } else {
          // When FLK_DECREASE_FRAMERATE_TYPE_DYNAMIC FrameRateActive
          // default value shoule be 0
          frame_rate_active_ = 0;
        }
      } else {
        logE("PlatformAdapter getInstance fail");
      }
    } else if (flicker_mode_ == FLK_ANTIBANDING_MODE_AUTO) {
      FlickerPlatformAdapter* flicker_ptr =
          FlickerPlatformAdapter::getInstance(sensor_idx_);
      if (flicker_ptr != NULL) {
        frame_rate_active_ = 0;
      } else {
        logE("PlatformAdapter getInstance fail");
      }
    }
    flicker_mode_ = info.flickerMode;
  }

  sensor_type_ = info.sensorType;
  if (sensor_mode_ != info.sensorMode) {
    logD(0, "[%s] sensor mode change(%d->%d).", __FUNCTION__,
         sensor_mode_, info.sensorMode);
    inform_sensor_mode_change_ = 1;
    sensor_mode_ = info.sensorMode;
    tg_w_real_ = info.TGWidth;
    tg_ht_real_ = info.TGHeight;
    new_sensor_pixelclk_freq_ = info.SensorPixelClkFreq;
    new_pixels_in_line_ = info.PixelsInLine;
  } else {
    inform_sensor_mode_change_ = 0;
  }

  is_master_ = info.isMaster;
  if (is_attach_ == 0) {
    if (is_master_ == 1 || is_master_ == -1) {
      int32_t ret = attach(FLK_ATTACH_PRIO_HIGH);
      /*if (ret == 0) {
        algo_not_init_ = 1;
      }*/
    }
  } else {
    if (is_master_ == 0) {
      detach();
      if (algo_not_init_ == 0) {
        uninit_algo();
        algo_not_init_ = 1;
      }
    }
  }
  ae_target_mode_ = info.aeTargetMode;
  /* set flicker state */
  if (flicker_mode_ == FLK_ANTIBANDING_MODE_60HZ)
    setFlickerState(HAL_FLICKER_AUTO_60HZ);
  else if (flicker_mode_ == FLK_ANTIBANDING_MODE_50HZ)
    setFlickerState(HAL_FLICKER_AUTO_50HZ);

  return 0;
}

int32_t FlickerMgr::DoCalculation(const flicker_calc_info& info) {
  std::lock_guard<std::mutex> lock(lock_);
  if (!is_attach_) {
    logD(2, "[%s] SensorIdx(%d) skip, not attached.", __FUNCTION__,
         sensor_idx_);
    return -1;
  }
  if (info.sensorModeChange == 1) {
    sensor_mode_change_done_ = 1;
  }
  if (current_frame_++ < 2) {
    logD(0, "[%s] skip, not enough frame(%d).", __FUNCTION__, current_frame_);
    return -1;
  }
  if (ae_mode_ == 0 ||
      (sensor_type_ == FLK_SENSOR_TYPE_NORMAL && info.isReliableData == 0)) {
    if (decrease_frame_rate_type_ == FLK_DECREASE_FRAMERATE_TYPE_DYNAMIC) {
      current_cycle_ = 0;
      detection_process_start_ = 0;
      frame_data_num_ = 0;
      drop_compute_ = 1;
      frame_rate_active_ = 0;
    } else {
      current_cycle_ = 0;
    }
    return -1;
  }
  if (drop_compute_ == 1) {
    if (info.doFlkDetection == 0 || detect_cycle_ == 1) {
      drop_compute_ = 0;
    } else {
      return -1;
    }
  }

  // Fill out sensor flicker sensor information
  if (info.flicker_sensor_result != NULL) {
    flicker_sensor_result_.flicker_status =
      info.flicker_sensor_result->flicker_status;
    flicker_sensor_result_.flicker_confidence =
      info.flicker_sensor_result->flicker_confidence;
    flicker_sensor_result_.flicker_frequency =
      info.flicker_sensor_result->flicker_frequency;
    flicker_sensor_result_.flicker_ac_dc_ratio_x100 =
      info.flicker_sensor_result->flicker_ac_dc_ratio_x100;
    flicker_sensor_result_.flicker_secondary_result_enable =
      info.flicker_sensor_result->flicker_secondary_result_enable;
    flicker_sensor_result_.flicker_status_secondary =
      info.flicker_sensor_result->flicker_status_secondary;
    flicker_sensor_result_.flicker_confidence_secondary =
      info.flicker_sensor_result->flicker_confidence_secondary;
    flicker_sensor_result_.flicker_frequency_secondary =
      info.flicker_sensor_result->flicker_frequency_secondary;
    als_enable_ = info.als_enable;
    flicker_sensor_enable_ = info.flicker_sensor_enable;
  }

  FlickerPlatformAdapter* flicker_ptr =
      FlickerPlatformAdapter::getInstance(sensor_idx_);
  if (flicker_ptr != NULL) {
    flicker_ptr->setMagicNum(info.magicNum);
  } else {
    logE("PlatformAdapter getInstance fail");
  }
  if (info.doAEFlkDetection > 0 && ae_detect_cycle_ == 0) {
    ae_detect_cycle_ = info.doAEFlkDetection;
    detect_cycle_ = info.doAEFlkDetection;
    current_cycle_ = 0;
    if (flicker_ptr != NULL) {
      flicker_ptr->setFlickerState(HAL_FLICKER_AUTO_BOTH);
      if (flicker_state_ == HAL_FLICKER_AUTO_60HZ)
        flicker_ptr->resetQueue(HAL_FLICKER_AUTO_50HZ);
      else if (flicker_state_ == HAL_FLICKER_AUTO_50HZ)
        flicker_ptr->resetQueue(HAL_FLICKER_AUTO_60HZ);
    } else {
      logE("PlatformAdapter getInstance fail");
    }
  } else if (info.doAEFlkDetection > 0 &&
             info.doAEFlkDetection != ae_detect_cycle_) {
    ae_detect_cycle_ = info.doAEFlkDetection;
    detect_cycle_ = info.doAEFlkDetection;
    current_cycle_ = 0;
  } else if (info.doAEFlkDetection == 0 && ae_detect_cycle_ > 0) {
    ae_detect_cycle_ = 0;
    detect_cycle_ = cust_getFlickerDetectFrequency();
    current_cycle_ = 0;
    if (flicker_ptr != NULL) {
      flicker_ptr->setFlickerState(flicker_state_);
    } else {
      logE("PlatformAdapter getInstance fail");
    }
  } else if (info.doAEFlkDetection < 0) {
    logE("[%s] wrong ae detection cycle(%d).", __FUNCTION__,
         info.doAEFlkDetection);
  }
  /* analyze flicker */
  if ((flicker_mode_ == FLK_ANTIBANDING_MODE_AUTO && !flicker_sensor_enable_) ||
      ae_detect_cycle_ > 0) {
    /*
     * cycle = 0, copy data.
     * cycle = 1, copy data and do flicker detection.
     * other, do nothing.
     */
    int ret = 0;
    if (ae_detect_cycle_ > 0)
      score_active_ = 0;
    if (detect_cycle_ > 1) {
      if (sensor_type_ == FLK_SENSOR_TYPE_NORMAL) {
        if (current_cycle_ == 0 || current_cycle_ == 1 ||
            (current_cycle_ == 2 && is_60_fps_ == 1)) {
          logD(1, "current_cycle_(%d), setFlickerFrameRateActive 1 ",
               current_cycle_);
          if (flicker_ptr != NULL) {
            if (decrease_frame_rate_type_ ==
                FLK_DECREASE_FRAMERATE_TYPE_DYNAMIC) {
              frame_rate_active_ = 1;
            } else {
              frame_data_num_ = 2;
            }
          } else {
            logE("PlatformAdapter getInstance fail");
          }
        } else if (current_cycle_ == 2 ||
                   (current_cycle_ == 3 && is_60_fps_ == 1)) {
          logD(2, "current_cycle_(%d), setFlickerFrameRateActive 0 ",
               current_cycle_);
          if (flicker_ptr != NULL) {
            if (decrease_frame_rate_type_ ==
                FLK_DECREASE_FRAMERATE_TYPE_DYNAMIC) {
              frame_rate_active_ = 0;
            }
          } else {
            logE("PlatformAdapter getInstance fail");
          }
        }
        logD(2,
             "[%s] current_cycle_(%d) decrease_frame_rate_type_(%d) "
             "in->doFlkDetection(%d) detection_process_start_(%d)",
             __FUNCTION__, current_cycle_, decrease_frame_rate_type_,
             info.doFlkDetection, detection_process_start_);
        if (decrease_frame_rate_type_ == FLK_DECREASE_FRAMERATE_TYPE_DYNAMIC &&
            info.doFlkDetection && detection_process_start_ == 0) {
          frame_data_num_ = 2;
          detection_process_start_ = 1;
          if (is_60_fps_ == 1) {
            frame_data_num_ = 3;
          }
        }
      } else {
        if (current_cycle_ == 0)
          frame_data_num_ = 2;
      }
      if (frame_data_num_ > 0) {
        logD(
            2,
            "update(): analyze with sensorIdx(%d), exposure time(%d), mVa(%p), "
            "cycle(%d), frame_data_num_(%d), ae_detect_cycle_(%d) width(%d), "
            "height(%d) pixel_mode(%d), sof_timestamp(%lld).",
            sensor_idx_, info.aeExpTime, info.input, current_cycle_,
            frame_data_num_, ae_detect_cycle_, info.width, info.height,
            info.pxlMode, info.sof_timestamp);
        int8_t info_change = 0;
        if (tg_w_ != info.width >> info.pxlMode || tg_ht_ != info.height) {
          info_change = 1;
          logD(2, "tg_w(%d) tg_ht(%d)", tg_w_, tg_ht_);
        }
        tg_w_ = info.width >> info.pxlMode;
        tg_ht_ = info.height;
        if (flicker_ptr != NULL) {
          ret = flicker_ptr->setTwinInfo(info.rawType, info.windowNumX,
                                         info.windowNumY);
          ret = flicker_ptr->setWindowInfo(&img_w_, &img_ht_, &window_w_,
                                           &window_ht_, tg_w_, tg_ht_);
          if (info_change == 1 || sensor_mode_change_done_ == 1 ||
              algo_not_init_ == 1) {
            if (algo_not_init_ == 0) {
              uninit_algo();
            }
            if (sensor_mode_change_done_ == 1 && info.SensorPixelClkFreq != 0
                && info.PixelsInLine != 0) {
              logD(2, "[%s] pixel clock(%llu/%llu), line length(%d/%d).",
                   __FUNCTION__, sensor_pixelclk_freq_, info.SensorPixelClkFreq,
                   static_cast<int32_t>(pixels_in_line_),
                   static_cast<int32_t>(info.PixelsInLine));
              sensor_pixelclk_freq_ = info.SensorPixelClkFreq;
              pixels_in_line_ = info.PixelsInLine;
            }
            init_algo();
            sensor_mode_change_done_ = 0;
            algo_not_init_ = 0;
          }
        }
        int8_t sof_index = 0;
        if (frame_data_num_ == 2) {
          sof_index = 0;
        } else {
          sof_index = 1;
        }
        sof_timestamp_[sof_index] =
            static_cast<int64_t>(info.sof_timestamp - info.aeExpTime);
        ret = parseFLKBuffer(sensor_type_, info.aeExpTime, info.input);
        frame_data_num_--;
        if (frame_data_num_ == 0) {
          detection_process_start_ = 0;
        }
      }
      current_cycle_ = (current_cycle_ + 1) % detect_cycle_;
    } else if (detect_cycle_ == 1) {
      frame_rate_active_ = 1;
      if (((decrease_frame_rate_type_ == FLK_DECREASE_FRAMERATE_TYPE_DYNAMIC &&
            info.doFlkDetection) ||
           decrease_frame_rate_type_ == FLK_DECREASE_FRAMERATE_TYPE_ALWAYS) &&
          detection_process_start_ == 0) {
        frame_data_num_ = 2;
        detection_process_start_ = 1;
      }
      if (frame_data_num_ > 0) {
        logD(
            2,
            "update(): analyze with sensorIdx(%d), exposure time(%d), mVa(%p), "
            "cycle(%d), frame_data_num_(%d), ae_detect_cycle_(%d) width(%d), "
            "height(%d) pixel_mode(%d), sof_timestamp(%lld).",
            sensor_idx_, info.aeExpTime, info.input, current_cycle_,
            frame_data_num_, ae_detect_cycle_, info.width, info.height,
            info.pxlMode, info.sof_timestamp);
        int8_t info_change = 0;
        if (tg_w_ != info.width >> info.pxlMode || tg_ht_ != info.height) {
          info_change = 1;
          logD(2, "tg_w(%d) tg_ht(%d)", tg_w_, tg_ht_);
        }
        tg_w_ = info.width >> info.pxlMode;
        tg_ht_ = info.height;
        if (flicker_ptr != NULL) {
          ret = flicker_ptr->setTwinInfo(info.rawType, info.windowNumX,
                                         info.windowNumY);
          ret = flicker_ptr->setWindowInfo(&img_w_, &img_ht_, &window_w_,
                                           &window_ht_, tg_w_, tg_ht_);
          if (info_change == 1 || sensor_mode_change_done_ == 1 ||
              algo_not_init_ == 1) {
            if (algo_not_init_ == 0) {
              uninit_algo();
            }
            if (sensor_mode_change_done_ == 1 && info.SensorPixelClkFreq != 0
                && info.PixelsInLine != 0) {
              logD(2, "[%s] pixel clock(%llu/%llu), line length(%d/%d).",
                   __FUNCTION__, sensor_pixelclk_freq_, info.SensorPixelClkFreq,
                   static_cast<int32_t>(pixels_in_line_),
                   static_cast<int32_t>(info.PixelsInLine));
              sensor_pixelclk_freq_ = info.SensorPixelClkFreq;
              pixels_in_line_ = info.PixelsInLine;
            }
            init_algo();
            sensor_mode_change_done_ = 0;
            algo_not_init_ = 0;
          }
        }
        static int8_t last_sof_index = 0;
        if (frame_data_num_ == 2) {
          last_sof_index = 0;
        } else {
          if (last_sof_index == 0) {
            last_sof_index = 1;
          } else {
            last_sof_index = 0;
          }
        }
        sof_timestamp_[last_sof_index] = info.sof_timestamp - info.aeExpTime;
        ret = parseFLKBuffer(sensor_type_, info.aeExpTime, info.input);
        frame_data_num_--;
        if (frame_data_num_ == 0)
          frame_data_num_ = 1;
      }
      current_cycle_ = (current_cycle_ + 1) % (detect_cycle_ + 1);
    } else {
      logE("[%s] invalid detection cycle(%d).", __FUNCTION__, detect_cycle_);
    }
    if (ret) {
      logE("[%s] failed to analyze(%x).", __FUNCTION__, ret);
      return ret;
    }
  } else {
    frame_rate_active_ = 0;
  }

  return 0;
}

int32_t FlickerMgr::GetResult(std::vector<uint8_t>* const output) {
  logD(2, "[%s] +++", __FUNCTION__);
  output->resize(sizeof(flk_output_info));
  auto p = reinterpret_cast<flk_output_info*>(output->data());
  if (p == NULL) {
    logE("output should not be NULL");
  } else {
    if (rgbwMode_ == 2) {   // 2: MTK_SENSOR_RGBW_DUAL
      p->flickerEnable = 0;
      p->flickerEnable_w = 1;
    } else {
      p->flickerEnable = 1;
      p->flickerEnable_w = 0;
    }
    p->flickerFrameRateActive = frame_rate_active_;
    if (flicker_sensor_enable_ &&
       (flicker_mode_ == FLK_ANTIBANDING_MODE_AUTO ||
        flicker_mode_ == FLK_ANTIBANDING_MODE_OFF)) {
      p->flickerState = FLK_DETECTION_NONE;
    } else {
      if (flicker_state_ == HAL_FLICKER_AUTO_60HZ) {
        p->flickerState = FLK_DETECTION_60HZ;
      } else {
        p->flickerState = FLK_DETECTION_50HZ;
      }
    }
    p->flickerScore50 = score_50_;
    p->flickerScore60 = score_60_;
    p->flickerScoreActive = score_active_;
    p->flk_stat_config.input_bit_sel = flk_stat_config_.input_bit_sel;
    p->flk_stat_config.offset_y = flk_stat_config_.offset_y;
    p->flk_stat_config.crop_y = flk_stat_config_.crop_y;
    p->flk_stat_config.sgg_val[0] = flk_stat_config_.sgg_val[0];
    p->flk_stat_config.sgg_val[1] = flk_stat_config_.sgg_val[1];
    p->flk_stat_config.sgg_val[2] = flk_stat_config_.sgg_val[2];
    p->flk_stat_config.sgg_val[3] = flk_stat_config_.sgg_val[3];
    p->flk_stat_config.sgg_val[4] = flk_stat_config_.sgg_val[4];
    p->flk_stat_config.sgg_val[5] = flk_stat_config_.sgg_val[5];
    p->flk_stat_config.sgg_val[6] = flk_stat_config_.sgg_val[6];
    p->flk_stat_config.sgg_val[7] = flk_stat_config_.sgg_val[7];
    p->flk_stat_config.noise_thr = flk_stat_config_.noise_thr;
    p->flk_stat_config.saturate_thr = flk_stat_config_.saturate_thr;
    p->sensorModeChange = inform_sensor_mode_change_;
    p->flk_stat_config.hdr_flk_src = hdr_flk_src_;
    p->flicker_sensor_result.flicker_status =
      flicker_sensor_result_.flicker_status;
    p->flicker_sensor_result.flicker_confidence =
      flicker_sensor_result_.flicker_confidence;
    p->flicker_sensor_result.flicker_frequency =
      flicker_sensor_result_.flicker_frequency;
    p->flicker_sensor_result.flicker_ac_dc_ratio_x100 =
      flicker_sensor_result_.flicker_ac_dc_ratio_x100;
    p->flicker_sensor_result.flicker_secondary_result_enable =
      flicker_sensor_result_.flicker_secondary_result_enable;
    p->flicker_sensor_result.flicker_status_secondary =
      flicker_sensor_result_.flicker_status_secondary;
    p->flicker_sensor_result.flicker_confidence_secondary =
      flicker_sensor_result_.flicker_confidence_secondary;
    p->flicker_sensor_result.flicker_frequency_secondary =
      flicker_sensor_result_.flicker_frequency_secondary;
    p->als_enable = als_enable_;
    p->flicker_sensor_enable = flicker_sensor_enable_;
    p->SensorPixelClkFreq = new_sensor_pixelclk_freq_;
    p->PixelsInLine = new_pixels_in_line_;
    logD(2,
         "[%s] flickerState(%d) flickerFrameRateActive(%d) "
         "flickerScore50/60(%d/%d) flickerScoreActive(%d) hdrFlkSrc(%d)"
         "flicker_status(%d) flicker_confidence(%d) flicker_frequency(%d)"
         "flicker_ac_dc_ratio_x100(%d) flicker_secondary_result_enable(%d)"
         "flicker_status_secondary(%d) flicker_confidence_secondary(%d)"
         "flicker_frequency_secondary(%d) als_enable(%d)"
         "flicker_sensor_enable(%d) flickerEnable(%d) flickerEnable_w(%d)",
         __FUNCTION__, p->flickerState, p->flickerFrameRateActive,
         p->flickerScore50, p->flickerScore60, p->flickerScoreActive,
         p->flk_stat_config.hdr_flk_src,
         p->flicker_sensor_result.flicker_status,
         p->flicker_sensor_result.flicker_confidence,
         p->flicker_sensor_result.flicker_frequency,
         p->flicker_sensor_result.flicker_ac_dc_ratio_x100,
         p->flicker_sensor_result.flicker_secondary_result_enable,
         p->flicker_sensor_result.flicker_status_secondary,
         p->flicker_sensor_result.flicker_confidence_secondary,
         p->flicker_sensor_result.flicker_frequency_secondary,
         p->als_enable, p->flicker_sensor_enable,
         p->flickerEnable, p->flickerEnable_w);
  }
  logD(2, "[%s] ---", __FUNCTION__);
  return 0;
}

int32_t FlickerMgr::GetFlickerDetect() {
  std::lock_guard<std::mutex> lock(lock_);
  logD(2, "GetFlickerDetect(): is detected(%d).", flicker_detect_);
  int isFlickerDetect = flicker_detect_;
  flicker_detect_ = 0;
  return isFlickerDetect;
}


void FlickerMgr::ThreadControl(int32_t status) {
  if (status == FLKMGR_THREAD_CREATE) {
    if (m_thrd_en == MFALSE) {
      logD(2, "[%s] SensorIdx(%d), create flickerMgr thread", __FUNCTION__,
           sensor_idx_);
      m_thrd_en = MTRUE;
      sem_destroy(&m_thrd_sem);
      sem_init(&m_thrd_sem, 0, 0);
      pthread_create(&m_thrd, NULL, ThreadLoop, this);
    } else {
      logE("[%s] SenbsorIdx(%d), flickerMgr thread is not closed last time!!",
           __FUNCTION__, sensor_idx_);
    }
  } else if (status == FLKMGR_THREAD_CLOSE) {
    if (m_thrd_en == MTRUE) {
      logD(2, "[%s] SensorIdx(%d), close flickerMgr thread", __FUNCTION__,
           sensor_idx_);
      // close thread
      m_thrd_en = MFALSE;
      ::sem_post(&m_thrd_sem);
      pthread_join(m_thrd, NULL);
    }
  }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void* FlickerMgr::ThreadLoop(void* arg) {
  int32_t ret = MFALSE;

  FlickerMgr* _this = reinterpret_cast<FlickerMgr*>(arg);

  logD(2, "[%s] SensorIdx(%d), thread start", __FUNCTION__, _this->sensor_idx_);

  // (1) set thread name
  ::prctl(PR_SET_NAME, "FlickerMgrThd", 0, 0, 0);
  mtkcam_perfctrl_set_affinity();

  // (2) set policy/priority
  {
    int const expect_policy = m_util_list.policy;
    int const expect_priority = m_util_list.priority;
    int policy = 0, priority = 0;
    if (m_util_list.setThreadPriority != nullptr) {
      m_util_list.setThreadPriority(expect_policy, expect_priority);
    }
    if (m_util_list.getThreadPriority != nullptr) {
      m_util_list.getThreadPriority(policy, priority);
    }
    //

    logD(
        2,
        "[%s] policy:(expect, result)=(%d, %d), priority:(expect, result)=(%d, "
        "%d)",
        __FUNCTION__, expect_policy, policy, expect_priority, priority);
  }

  // (3) thread-in-loop
  while (1) {
    ::sem_wait(&_this->m_thrd_sem);
    if (!_this->m_thrd_en) {
      break;
    }
    _this->analyzeFlickerFrequency();
  }

  logD(2, "[%s] SensorIdx(%d), thread end", __FUNCTION__, _this->sensor_idx_);

  return NULL;
}

int32_t FlickerMgr::SendFlickerCtrl(eFlickerCtrl ctrl_enum,
                                    void* ctrl_in, int size_in,
                                    void* ctrl_out, int size_out) {
  int32_t ret = 0;
  flicker_Group* group_in = reinterpret_cast<flicker_Group*>(ctrl_in);
  flicker_Group* group_out = reinterpret_cast<flicker_Group*>(ctrl_out);
  switch (ctrl_enum) {
    case FlickerCtrl_Init:
      Init(*reinterpret_cast<int32_t*>(group_in->units[0].data),
           *reinterpret_cast<int32_t*>(group_in->units[1].data),
           *reinterpret_cast<FLKFuncPtr*>(group_in->units[2].data));
      break;
    case FlickerCtrl_Uninit:
      Uninit();
      break;
    case FlickerCtrl_Config:
      Config(*reinterpret_cast<flicker_config_info*>(group_in->units->data));
      break;
    case FlickerCtrl_LightWeightReConfig:
      LightWeightReConfig(
          *reinterpret_cast<flicker_config_info*>(group_in->units->data));
      break;
    case FlickerCtrl_Start:
      Start(*reinterpret_cast<flicker_start_info*>(group_in->units->data));
      break;
    case FlickerCtrl_Stop:
      Stop();
      break;
    case FlickerCtrl_Pause:
      Pause();
      break;
    case FlickerCtrl_SetParam:
      SetParam(*reinterpret_cast<flicker_input_info*>(group_in->units->data));
      break;
    case FlickerCtrl_DoCalculation:
      DoCalculation(
          *reinterpret_cast<flicker_calc_info*>(group_in->units->data));
      break;
    case FlickerCtrl_GetResult:
      GetResult(reinterpret_cast<std::vector<uint8_t>*>(group_in->units->data));
      break;
    case FlickerCtrl_GetFlickerDetect:
      ret = GetFlickerDetect();
      break;
    default:
      break;
  }
  return ret;
}

void FlickerMgr::setDebug() {
    isDebug = PROPERTY_GET(PROP_FLK_VERBOSE_EN, 0);
}

