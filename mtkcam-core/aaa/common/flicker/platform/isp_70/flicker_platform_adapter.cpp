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

#define LOG_TAG "FlickerPlatformAdapter"
#define MTK_LOG_ENABLE 1
/***********************************************************
 * Headers
 **********************************************************/
/* flicker headers */
#include <flicker_utils.h>
#include <flicker_utils_def.h>
#include <flicker/platform/isp_70/flicker_platform_adapter.h>
#include <flicker_mgr_type.h>

/* camera headers */
// #include <mtkcam-interfaces/utils/std/Trace.h>

/* standard headers */
#include <errno.h>   // errno, EEXIST
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <array>
#include <memory>

/***********************************************************
 * Define macros
 **********************************************************/
#define FLICKER_MAX_LENG (6000)
#define NUM_X (6)
#define MHAL_FLICKER_WORKING_BUF_SIZE \
  (FLICKER_MAX_LENG * sizeof(int64_t) * NUM_X)
#define DATA_LENGTH_3EXPO_PREVIEW (67 * 3)
#define DATA_LENGTH_3EXPO_VIDEO (50 * 3)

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

#define FLK_DUMP_COUNT_FILE "/data/vendor/flicker/flko/flicker_file_cnt.txt"
static int32_t myPrint(const char* format, ...);
static FLKFuncPtr m_util_list;
static int isDebug = 0;

/***********************************************************
 * Flicker HAL
 **********************************************************/

FlickerPlatformAdapter::FlickerPlatformAdapter(int32_t sensorIdx)
    : sensor_dev_(0),
      sensor_id_(0),
      sensor_mode_(FLK_SENSOR_SCENARIO_ID_NORMAL_PREVIEW),
      sensor_idx_(sensorIdx),
      column_vector_data_1_(NULL),
      column_vector_data_2_(NULL),
      img_w_(0),
      img_ht_(0),
      window_w_(0),
      window_ht_(0),
      data_len_(0),
      sensor_pixelclk_freq_(0),
      pixels_in_line_(0),
      current_cycle_(0),
      raw_type_(1),
      window_num_x_(0),
      window_num_y_(0),
      score_50_(0),
      score_60_(0),
      exp_(0),
      time_diff_(0),
      auto_test_(0),
      sensor_type_(FLK_SENSOR_TYPE_NORMAL),
      flicker_state_(HAL_FLICKER_AUTO_OFF),
      magic_num_(0) {
  memset(&flk_stat_config_, 0, sizeof(flk_stat_config));
  memset(&m_util_list, 0, sizeof(struct FLKFuncPtr));
}

FlickerPlatformAdapter::~FlickerPlatformAdapter() {}
/*
template <typename T>
struct INST_T {
  std::once_flag onceFlag;
  std::unique_ptr<T> instance;
};
*/

#define MY_INST INST_T<FlickerPlatformAdapter>
static std::array<MY_INST, FLK_SENSOR_IDX_MAX> gMultiton;

FlickerPlatformAdapter* FlickerPlatformAdapter::getInstance(int32_t sensorIdx) {
  if (sensorIdx >= FLK_SENSOR_IDX_MAX || sensorIdx < 0) {
    sensorIdx = FLK_SENSOR_IDX_MAX - 1;
    return NULL;
  }

  MY_INST& rSingleton = gMultiton[sensorIdx];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<FlickerPlatformAdapter>(sensorIdx);
  });

  return rSingleton.instance.get();
}

int32_t FlickerPlatformAdapter::init(int32_t const i4SensorDev,
                                     int32_t const i4SensorId,
                                     const FLKFuncPtr& func_ptr) {
  setDebug();

  sensor_dev_ = i4SensorDev;
  sensor_id_ = i4SensorId;
  m_util_list = func_ptr;
  logD(2, "SensorIdx(%d), SensorId(%d)", sensor_idx_, sensor_id_);
  createBuf();

  return 0;
}

int32_t FlickerPlatformAdapter::uninit() {
  releaseBuf();

  return 0;
}

int32_t FlickerPlatformAdapter::createBuf() {
  logD(2, "[%s] +++", __FUNCTION__);

  if (column_vector_data_1_ || column_vector_data_2_)
    logE("[%s] buffer is not empty.", __FUNCTION__);

  column_vector_data_1_ =
      reinterpret_cast<int64_t*>(malloc(MHAL_FLICKER_WORKING_BUF_SIZE));

  if (!column_vector_data_1_) {
    logE("[%s] falied to allocate buffer 1.", __FUNCTION__);
    return -1;
  }

  column_vector_data_2_ =
      reinterpret_cast<int64_t*>(malloc(MHAL_FLICKER_WORKING_BUF_SIZE));

  if (!column_vector_data_2_) {
    logE("[%s] falied to allocate buffer 2.", __FUNCTION__);
    free(column_vector_data_1_);
    return -1;
  }

  logD(2, "[%s] ---", __FUNCTION__);

  return 0;
}

MVOID FlickerPlatformAdapter::releaseBuf() {
  logD(2, "[%s] +++", __FUNCTION__);

  if (column_vector_data_1_) {
    free(column_vector_data_1_);
    column_vector_data_1_ = NULL;
  }
  if (column_vector_data_2_) {
    free(column_vector_data_2_);
    column_vector_data_2_ = NULL;
  }

  logD(2, "[%s] ---", __FUNCTION__);
}

int32_t FlickerPlatformAdapter::setWindowInfo(int32_t* img_w,
                                              int32_t* img_ht,
                                              int32_t* window_w,
                                              int32_t* window_ht,
                                              int32_t tg_w,
                                              int32_t tg_ht) {
  logD(2, "[%s] tgImg(%d,%d)", __FUNCTION__, tg_w, tg_ht);
  ///* update size */
  *img_w = tg_w;
  *img_ht = tg_ht - 25 - 20;  // crop_y:25, offset_y:20
  if (*img_ht > FLICKER_MAX_LENG - 6)
    *img_ht = FLICKER_MAX_LENG - 6;
  *window_w = (*img_w / (NUM_X * 2)) * 2;
  *window_ht = (*img_ht / 6) * 2;
  img_w_ = *img_w;
  img_ht_ = *img_ht;
  window_w_ = *window_w;
  window_ht_ = *window_ht;

  return 0;
}

int32_t FlickerPlatformAdapter::getSensorMode(int32_t sensor_scenario,
                                              int32_t sensor_type,
                                              int32_t* sensor_mode) {
  (void)sensor_type;
  (void)sensor_mode;

  sensor_mode_ = sensor_scenario;

  return 0;
}

int32_t FlickerPlatformAdapter::getFLKStatConfig(
    flk_stat_config* mtk_flk_stat_config) {
  mtk_flk_stat_config->input_bit_sel = 4;
  mtk_flk_stat_config->offset_x = 0;
  mtk_flk_stat_config->offset_y = 20;
  mtk_flk_stat_config->crop_x = 3;
  mtk_flk_stat_config->crop_y = 25;
  mtk_flk_stat_config->num_x = 6;
  mtk_flk_stat_config->num_y = 3;
  mtk_flk_stat_config->sgg_val[0] = 16;
  mtk_flk_stat_config->sgg_val[1] = 5140;
  mtk_flk_stat_config->sgg_val[2] = 7453;
  mtk_flk_stat_config->sgg_val[3] = 10794;
  mtk_flk_stat_config->sgg_val[4] = 15934;
  mtk_flk_stat_config->sgg_val[5] = 22616;
  mtk_flk_stat_config->sgg_val[6] = 32382;
  mtk_flk_stat_config->sgg_val[7] = 46260;
  mtk_flk_stat_config->noise_thr = 2630;
  mtk_flk_stat_config->saturate_thr = 65535;

  return 0;
}

int32_t FlickerPlatformAdapter::init_algo(uint32_t pixels_line,
                                          uint32_t window_ht,
                                          uint32_t window_w,
                                          int64_t pixel_clk_freq,
                                          int32_t sensor_type) {
  sensor_pixelclk_freq_ = pixel_clk_freq;
  pixels_in_line_ = pixels_line;
  flk_InitPara init_para;
  if (sensor_type == FLK_SENSOR_TYPE_3EXPO) {
    if (sensor_id_ == 0x0576) {
      init_para.type = IMX576;
      init_para.line_length = pixels_line * 22;
      init_para.column_length = 96;
      init_para.window_width = 2;
      init_para.pclk = pixel_clk_freq;
      init_para.block_height = 0;
      init_para.green_only = 0;
      init_para.shift_sum = 0;
      logD(2, "[%s] flicker_init_SONY", __FUNCTION__);
    } else if (sensor_id_ == 0x2185) {
      init_para.type = S5K2X5;
      init_para.line_length = pixels_line * 8;
      init_para.column_length =
          (sensor_mode_ == FLK_SENSOR_SCENARIO_ID_NORMAL_PREVIEW) ? 67 : 50;
      init_para.window_width = 720;
      init_para.pclk = pixel_clk_freq;
      init_para.block_height = 8;
      init_para.green_only = 0;
      init_para.shift_sum = 0;
    }
  } else {
    init_para.type = NORMAL;
    init_para.line_length = pixels_line;
    init_para.column_length = window_ht * 3;
    init_para.window_width = window_w;
    init_para.pclk = pixel_clk_freq;
    init_para.block_height = 0;
    init_para.green_only = 0;
    init_para.shift_sum = 0;
    logD(2, "[%s] flicker_init", __FUNCTION__);
  }

  flk_SendCmd(CMD_INIT, reinterpret_cast<void*>(&init_para), NULL);  // algo

  return 0;
}

int32_t FlickerPlatformAdapter::uninit_algo() {
  flk_SendCmd(CMD_UNINIT, NULL, NULL);  // algo
  return 0;
}

int32_t FlickerPlatformAdapter::setExtPara(FlickerExtPara para, float rzRatio) {
  flk_ExtPara ext_para;
  ext_para.flicker_freq[0] = para.flicker_freq[0];
  ext_para.flicker_freq[1] = para.flicker_freq[1];
  ext_para.flicker_freq[2] = para.flicker_freq[2];
  ext_para.flicker_freq[3] = para.flicker_freq[3];
  ext_para.flicker_freq[4] = para.flicker_freq[4];
  ext_para.flicker_freq[5] = para.flicker_freq[5];
  ext_para.flicker_freq[6] = para.flicker_freq[6];
  ext_para.flicker_freq[7] = para.flicker_freq[7];
  ext_para.flicker_freq[8] = para.flicker_freq[8];
  ext_para.flicker_grad_threshold = para.flicker_grad_threshold;
  ext_para.flicker_search_range = para.flicker_search_range;
  ext_para.min_past_frames = para.min_past_frames;
  ext_para.max_past_frames = para.max_past_frames;
  ext_para.ev50_l50.m = para.ev50_l50.m;
  ext_para.ev50_l50.b_l = para.ev50_l50.b_l;
  ext_para.ev50_l50.b_r = para.ev50_l50.b_r;
  ext_para.ev50_l50.offset = para.ev50_l50.offset;
  ext_para.ev50_l60.m = para.ev50_l60.m;
  ext_para.ev50_l60.b_l = para.ev50_l60.b_l;
  ext_para.ev50_l60.b_r = para.ev50_l60.b_r;
  ext_para.ev50_l60.offset = para.ev50_l60.offset;
  ext_para.ev60_l50.m = para.ev60_l50.m;
  ext_para.ev60_l50.b_l = para.ev60_l50.b_l;
  ext_para.ev60_l50.b_r = para.ev60_l50.b_r;
  ext_para.ev60_l50.offset = para.ev60_l50.offset;
  ext_para.ev60_l60.m = para.ev60_l60.m;
  ext_para.ev60_l60.b_l = para.ev60_l60.b_l;
  ext_para.ev60_l60.b_r = para.ev60_l60.b_r;
  ext_para.ev60_l60.offset = para.ev60_l60.offset;
  ext_para.ev50_thresholds[0] = para.ev50_thresholds[0];
  ext_para.ev50_thresholds[1] = para.ev50_thresholds[1];
  ext_para.ev60_thresholds[0] = para.ev60_thresholds[0];
  ext_para.ev60_thresholds[1] = para.ev60_thresholds[1];
  ext_para.freq_feature_index[0] = para.freq_feature_index[0];
  ext_para.freq_feature_index[1] = para.freq_feature_index[1];
  ext_para.is_zhdr = 0;
  ext_para.zhdr_se_small = 0;
  ext_para.zhdr_gle_first = 0;

  if (rzRatio != 1.0f) {
    ext_para.flicker_search_range =
        static_cast<int>(ext_para.flicker_search_range * rzRatio);
    logD(2, "[%s] ratio(%f), range(%d)", __FUNCTION__, rzRatio,
         ext_para.flicker_search_range);
  }

  flk_SendCmd(CMD_SET_EXT_PARA, reinterpret_cast<void*>(&ext_para),
              NULL);  // algo

  return 0;
}

int32_t FlickerPlatformAdapter::setBuf(int32_t sensor_type,
                                       const void* buf,
                                       int32_t current_cycle,
                                       int32_t* data_len,
                                       int32_t* img_w,
                                       int32_t* img_ht) {
  int64_t* flicker_buf_1;
  int64_t* flicker_buf_2;
  int32_t window_ht = 0;
  int32_t notallzero = 1;
  if (!column_vector_data_1_ || !column_vector_data_2_) {
    logE("column_vector_data_1_ or column_vector_data_2_ is NULL.");
    return -1;
  }

  if (!current_cycle) {
    flicker_buf_1 = column_vector_data_1_;
    flicker_buf_2 = column_vector_data_2_;
  } else {
    flicker_buf_1 = column_vector_data_2_;
    flicker_buf_2 = column_vector_data_1_;
  }
  current_cycle_ = current_cycle;

  *data_len = 0;
  *img_w = img_w_;
  data_len_ = NUM_X * window_ht_ * 3;
  *img_ht = img_ht_;

  if (sensor_type == FLK_SENSOR_TYPE_NORMAL) {
    if (auto_test_ == 1) {
      data_len_ = fmax(18, data_len_);
      notallzero =
          memcmp(memset(flicker_buf_1, 0, data_len_ * 8), buf, data_len_ * 8);
    }
    const int64_t* flicker_dma_adr = reinterpret_cast<const int64_t*>(buf);
    memcpy(flicker_buf_1, flicker_dma_adr, data_len_ * 8);
  } else {  // sensor_type == FLK_SENSOR_TYPE_3EXPO
    if (sensor_id_ == 0x0576) {
      data_len_ = 4 * 96 / 2;
      if (auto_test_ == 1) {
        notallzero =
            memcmp(memset(flicker_buf_1, 0, data_len_ * 2), buf, data_len_ * 2);
      }
      const int32_t* flicker_dma_adr = reinterpret_cast<const int32_t*>(buf);
      for (int32_t i = 0; i < data_len_; i++) {
        flicker_buf_1[2 * i] = flicker_dma_adr[2 * i];
        flicker_buf_1[2 * i + 1] = flicker_dma_adr[2 * i + 1];
      }
    } else if (sensor_id_ == 0x2185) {
      if (sensor_mode_ == FLK_SENSOR_SCENARIO_ID_NORMAL_PREVIEW) {
        data_len_ = DATA_LENGTH_3EXPO_VIDEO;
      } else {
        data_len_ = DATA_LENGTH_3EXPO_PREVIEW;
      }
      if (auto_test_ == 1) {
        notallzero =
            memcmp(memset(flicker_buf_1, 0, data_len_ * 4), buf, data_len_ * 4);
      }
      memcpy(flicker_buf_1, buf, data_len_ * 4);
    }
  }

  for (int32_t i = 0; i < *img_ht; i += 100) {
    logD(2, "[%s] sta row =%d, %lld %lld %lld", __FUNCTION__, i,
         flicker_buf_1[NUM_X * i], flicker_buf_1[NUM_X * i + 1],
         flicker_buf_1[NUM_X * i + 2]);
  }

  return (notallzero == 0) ? -1 : 0;
}

static int dumpFLKO(const MVOID* buf1,
                    const MVOID* buf2,
                    const int len,
                    const int window_w,
                    const int window_ht,
                    const int flicker_state,
                    const flk_SensorInfo* sensor_info,
                    const flk_AEInfo* ae_info,
                    const int* af_stt,
                    const int32_t sensor_mode,
                    const int32_t magic_num) {
  /* update file count */
  int cnt = 0;
  getFileCount(FLK_DUMP_COUNT_FILE, &cnt, 0);
  setFileCount(FLK_DUMP_COUNT_FILE, cnt + 1);

  /* create folder */
  char s[64];
  int ret = 0;
  ret = createDir("/data/vendor/flicker/flko/");
  if (ret != 0 && errno != EEXIST) {
    logE("[%s] failed to createDir(/data/vendor/flicker/flko/): %s.",
         __FUNCTION__, strerror(errno));
    return -1;
  }
  int64_t t1 = getMs();
  logD(2, "[%s] time stamp(%ld).", __FUNCTION__, t1);
  ret = snprintf(s, sizeof(s),
                 "/data/vendor/flicker/flko/%012ld_%d_%03d",
                 t1, sensor_mode, magic_num);
  if (ret < 0) {
    logE("[%s] snprintf fail.", __FUNCTION__);
    return -1;
  }
  ret = createDir(s);
  if (ret != 0 && errno != EEXIST) {
    logE("[%s] failed to createDir(%s): %s.", __FUNCTION__, s, strerror(errno));
    return -1;
  }
  FILE* fp;
  ret = snprintf(s, sizeof(s),
                 "/data/vendor/flicker/flko/%012ld_%d_%03d/flk.raw",
                 t1, sensor_mode, magic_num);
  if (ret < 0) {
    logE("[%s] snprintf fail.", __FUNCTION__);
    return -1;
  }
  fp = fopen(s, "wb");
  if (!fp) {
    logE("[%s] failed to open file(%s).", __FUNCTION__, s);
    return -1;
  }

  size_t ret_size;
  ret_size = fwrite(&len, 1, 4, fp);
  if (ret_size < 4) {
    logE("fwrite error(%zu).", ret_size);
  }
  ret_size = fwrite(buf1, 8, len, fp);
  if (ret_size < len) {
    logE("fwrite error(%zu).", ret_size);
  }
  ret_size = fwrite(buf2, 8, len, fp);
  if (ret_size < len) {
    logE("fwrite error(%zu).", ret_size);
  }
  ret_size = fwrite(&window_w, 1, 4, fp);
  if (ret_size < 4) {
    logE("fwrite error(%zu).", ret_size);
  }
  ret_size = fwrite(&window_ht, 1, 4, fp);
  if (ret_size < 4) {
    logE("fwrite error(%zu).", ret_size);
  }
  ret_size = fwrite(&flicker_state, 1, 4, fp);
  if (ret_size < 4) {
    logE("fwrite error(%zu).", ret_size);
  }
  ret_size = fwrite(sensor_info, 1, sizeof(flk_SensorInfo), fp);
  if (ret_size < sizeof(flk_SensorInfo)) {
    logE("fwrite error(%zu).", ret_size);
  }
  ret_size = fwrite(ae_info, 1, sizeof(flk_AEInfo), fp);
  if (ret_size < sizeof(flk_AEInfo)) {
    logE("fwrite error(%zu).", ret_size);
  }
  ret_size = fwrite(af_stt, 4, 9, fp);
  if (ret_size < 9) {
    logE("fwrite error(%zu).", ret_size);
  }
  ret = fclose(fp);
  if (ret == EOF) {
    logE("[%s] fclose fail.", __FUNCTION__);
  }

  /* dump pure FLKO */
  int32_t dumpPure = 0;
  dumpPure = PROPERTY_GET(PROP_FLK_DUMP_PURE, 0);
  if (dumpPure) {
    ret = snprintf(s, sizeof(s),
                   "/data/vendor/flicker/flko/%012ld_%d_%03d/flk_pure.raw",
                   t1, sensor_mode, magic_num);
    if (ret < 0) {
      logE("[%s] snprintf fail.", __FUNCTION__);
      return -1;
    }
    fp = fopen(s, "wb");
    if (!fp) {
      logE("[%s] failed to open file(%s).", __FUNCTION__, s);
      return -1;
    }

    ret_size = fwrite(buf1, 8, len, fp);
    if (ret_size < len) {
      logE("fwrite error(%zu).", ret_size);
    }
    ret_size = fwrite(buf2, 8, len, fp);
    if (ret_size < len) {
      logE("fwrite error(%zu).", ret_size);
    }
    ret = fclose(fp);
    if (ret == EOF) {
      logE("[%s] fclose fail.", __FUNCTION__);
    }
  }

  return 0;
}

void FlickerPlatformAdapter::setDetectInfo(int32_t sensor_type,
                                           int32_t flicker_state,
                                           int32_t exp,
                                           int64_t time_diff) {
  sensor_type_ = sensor_type;
  flicker_state_ = flicker_state;
  exp_ = exp;
  time_diff_ = time_diff;
  return;
}
int32_t FlickerPlatformAdapter::detectFlicker() {
  flk_Result algo_result;
  algo_result.status = FK100;
  algo_result.score_50 = 0;
  algo_result.score_60 = 0;
  flk_DetectPara detect_para;
  flk_EISVector eis_vector;
  flk_SensorInfo sensor_info;
  flk_AEInfo ae_info;
  int32_t af_stat[9] = {0};

  memset(&eis_vector, 0, sizeof(flk_EISVector));

  sensor_info.pixel_clock = sensor_pixelclk_freq_;
  sensor_info.full_line_width = pixels_in_line_;

  ae_info.preview_shutter_value = exp_;

  detect_para.c_list0 = reinterpret_cast<void*>(column_vector_data_2_);
  detect_para.c_list1 = reinterpret_cast<void*>(column_vector_data_1_);
  detect_para.cur_freq = flicker_state_;
  detect_para.sensor_info = sensor_info;
  detect_para.eis_vec = eis_vector;
  detect_para.ae_info = ae_info;
  detect_para.af_stat = af_stat;
  // Use Normal sensor as default settings
  detect_para.type = NORMAL;
  detect_para.n_win_h = 3;
  detect_para.n_win_w = NUM_X;
  detect_para.win_wd = window_w_;
  detect_para.win_ht = window_ht_;
  detect_para.time_diff = time_diff_;
  if (sensor_type_ == FLK_SENSOR_TYPE_3EXPO) {
    if (sensor_id_ == 0x0576) {
      detect_para.type = IMX576;
      detect_para.n_win_h = 3;
      detect_para.n_win_w = 4;
      detect_para.win_wd = 2;
      detect_para.win_ht = 32;
    } else if (sensor_id_ == 0x2185) {
      int columnLength =
          (sensor_mode_ == FLK_SENSOR_SCENARIO_ID_NORMAL_PREVIEW) ? 67 : 50;
      detect_para.type = S5K2X5;
      detect_para.n_win_h = 3;
      detect_para.n_win_w = 1;
      detect_para.win_wd = 720;
      detect_para.win_ht = columnLength;
    } else {
      logE("This sensor(%d) is not supported.", sensor_id_);
      return 0;
    }
  }

  int32_t dump = 0;
  dump = PROPERTY_GET(PROP_FLK_DUMP, 0);
  if (dump) {
    dumpFLKO(detect_para.c_list0, detect_para.c_list1, data_len_,
             detect_para.win_wd, detect_para.win_ht, detect_para.cur_freq,
             &(detect_para.sensor_info), &(detect_para.ae_info),
             detect_para.af_stat, sensor_mode_, magic_num_);
  }
  // CAM_TRACE_BEGIN("FLK algo");
  flk_SendCmd(CMD_DETECT, reinterpret_cast<void*>(&detect_para),
              reinterpret_cast<void*>(&algo_result));
  // CAM_TRACE_END();
  score_50_ = algo_result.score_50;
  score_60_ = algo_result.score_60;
  logD(2, "[%s] detect flicker win(%d,%d), exp(%d), freq(%d)+.", __FUNCTION__,
       detect_para.win_wd, detect_para.win_ht, exp_, detect_para.cur_freq);
  return algo_result.status;
}

int32_t FlickerPlatformAdapter::setFlickerState(int32_t state) {
  logD(2, "[%s] %d.", __FUNCTION__, state);
  flk_StatePara state_para;
  if (state == HAL_FLICKER_AUTO_50HZ) {
    state_para.ev = HZ50;
  } else if (state == HAL_FLICKER_AUTO_60HZ) {
    state_para.ev = HZ60;
  } else {
    state_para.ev = HZ00;
  }

  flk_SendCmd(CMD_SET_STATE, reinterpret_cast<void*>(&state_para), NULL);

  return 0;
}

int32_t FlickerPlatformAdapter::resetQueue(int32_t state) {
  logD(2, "[%s] %d.", __FUNCTION__, state);
  flk_StatePara state_para;
  if (state == HAL_FLICKER_AUTO_50HZ) {
    state_para.ev = HZ50;
  } else if (state == HAL_FLICKER_AUTO_60HZ) {
    state_para.ev = HZ60;
  } else {
    state_para.ev = HZ00;
  }
  flk_SendCmd(CMD_RESET_QUEUE, reinterpret_cast<void*>(&state_para), NULL);
  return 0;
}

int32_t FlickerPlatformAdapter::setLogLevel(int32_t log_level) {
  logD(2, "[%s] %d.", __FUNCTION__, log_level);
  flk_LogPara log_para;
  log_para.log_level = log_level;
  log_para.log_func = myPrint;
  flk_SendCmd(CMD_SET_LOG_LEVEL, reinterpret_cast<void*>(&log_para), NULL);

  return 0;
}

int32_t FlickerPlatformAdapter::setTwinInfo(int32_t raw_type,
                                            int32_t window_num_x,
                                            int32_t window_num_y) {
  raw_type_ = raw_type;
  window_num_x_ = window_num_x;
  window_num_y_ = window_num_y;

  logD(2, "[%s] type:%d win_x:%d win_Y:%d", __FUNCTION__, raw_type_,
       window_num_x_, window_num_y_);

  return 0;
}

static int32_t myPrint(const char* format, ...) {
  char buffer[1024];
  int32_t ret = 0;

  va_list args;
  va_start(args, format);
  ret = vsnprintf(buffer, sizeof(buffer), format, args);
  if (ret < 0) {
    logE("[%s] vsnprintf fail.", __FUNCTION__);
  }
  algo_logD("[FlickerAlgo]%s", buffer);
  va_end(args);

  return 0;
}

int32_t FlickerPlatformAdapter::getFrameRateType(
    EFLKDecreaseFrameRateType* frame_rate_type) {
  *frame_rate_type = FLK_DECREASE_FRAMERATE_TYPE_DYNAMIC;
  return 0;
}

int32_t FlickerPlatformAdapter::getFlickerScore(int32_t* score_50,
                                                int32_t* score_60) {
  *score_50 = score_50_;
  *score_60 = score_60_;
  return 0;
}

int32_t FlickerPlatformAdapter::setFlickerAutoTest(int32_t auto_test) {
  auto_test_ = auto_test;
  return 0;
}

int32_t FlickerPlatformAdapter::setMagicNum(int32_t magic_num) {
  magic_num_ = magic_num;
  return 0;
}

void FlickerPlatformAdapter::setDebug() {
    isDebug = PROPERTY_GET(PROP_FLK_VERBOSE_EN, 0);
}

