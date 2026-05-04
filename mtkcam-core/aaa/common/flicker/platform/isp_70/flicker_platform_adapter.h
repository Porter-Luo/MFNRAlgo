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

#ifndef AAA_COMMON_FLICKER_PLATFORM_ISP_70_FLICKER_PLATFORM_ADAPTER_H_
#define AAA_COMMON_FLICKER_PLATFORM_ISP_70_FLICKER_PLATFORM_ADAPTER_H_

/* algo headers*/
#include <flicker_algo_if.h>
#include <flicker_type.h>
#include <camera_custom_flicker_para.h>
#include <flicker_mgr_type.h>

#define FLK_MAX_BIN_NUM 2
typedef int64_t MMINT64;

typedef struct {
  int32_t m;
  int32_t b_l;
  int32_t b_r;
  int32_t offset;
} FlickerStats;

typedef struct {
  int64_t pclk;
  int32_t line_length;
  int32_t column_length;
} FlickerSensorSetting;

typedef struct {
  int32_t flicker_freq[9];
  int32_t flicker_grad_threshold;
  int32_t flicker_search_range;
  int32_t min_past_frames;
  int32_t max_past_frames;
  FlickerStats ev50_l50;
  FlickerStats ev50_l60;
  FlickerStats ev60_l50;
  FlickerStats ev60_l60;
  int32_t ev50_thresholds[2];
  int32_t ev60_thresholds[2];
  int32_t freq_feature_index[2];
  // for zHDR raw image input
  int8_t is_zhdr;
  int8_t zhdr_se_small;
  int8_t zhdr_gle_first;
  FlickerSensorSetting sensor_setting;
  int8_t is_auto_gen;
} FlickerExtPara;

class FlickerPlatformAdapter {
 public:
  explicit FlickerPlatformAdapter(int32_t sensorIdx);
  ~FlickerPlatformAdapter();

 public:
  static FlickerPlatformAdapter* getInstance(int32_t sensorIdx);

  int32_t init(int32_t const i4sensorDev, int32_t const i4SensorId,
    const FLKFuncPtr& func_ptr);

  int32_t uninit();

  int32_t setWindowInfo(int32_t* img_w,
                        int32_t* img_ht,
                        int32_t* window_w,
                        int32_t* window_ht,
                        int32_t tg_w,
                        int32_t tg_ht);

  int32_t getSensorMode(int32_t sensor_scenario,
                        int32_t sensor_type,
                        int32_t* sensor_mode);

  int32_t getFLKStatConfig(flk_stat_config* mtk_flk_stat_config);

  int32_t init_algo(uint32_t pixelsLine,
                    uint32_t window_ht,
                    uint32_t window_w,
                    int64_t pixelClkFreq,
                    int32_t sensor_type);

  int32_t uninit_algo();

  int32_t setExtPara(FlickerExtPara para, float rzRatio);

  int32_t setBuf(int32_t sensor_type,
                 const void* buf,
                 int32_t currentCycle,
                 int32_t* dataLen,
                 int32_t* img_w,
                 int32_t* img_ht);

  void setDetectInfo(int32_t sensor_type,
                     int32_t flicker_state,
                     int32_t exp,
                     int64_t time_diff);
  int32_t detectFlicker();

  int32_t setFlickerState(int32_t state);

  int32_t resetQueue(int32_t state);

  int32_t setLogLevel(int32_t log_level);

  int32_t setTwinInfo(int32_t raw_type,
                      int32_t window_num_x,
                      int32_t window_num_y);

  int32_t getFrameRateType(EFLKDecreaseFrameRateType* frame_rate_type);

  int32_t getFlickerScore(int32_t* score_50, int32_t* score_60);

  int32_t setFlickerAutoTest(int32_t auto_test);

  int32_t setMagicNum(int32_t magic_num);

 private:
  int32_t createBuf();
  MVOID releaseBuf();

  MVOID prepareFlickerCfg(int32_t width, int32_t height);
  void setDebug();

 private:
  int32_t sensor_dev_;
  int32_t sensor_id_;
  int32_t sensor_mode_;
  int32_t sensor_idx_;

  int64_t* column_vector_data_1_;
  int64_t* column_vector_data_2_;

  flk_stat_config flk_stat_config_;

  int32_t img_w_;
  int32_t img_ht_;
  int32_t window_w_;
  int32_t window_ht_;
  int32_t data_len_;

  uint32_t sensor_pixelclk_freq_;
  uint32_t pixels_in_line_;

  int32_t current_cycle_;
  int32_t raw_type_;
  int32_t window_num_x_;
  int32_t window_num_y_;

  int32_t score_50_;
  int32_t score_60_;

  int32_t exp_;
  int32_t sensor_type_;
  int32_t flicker_state_;
  int64_t time_diff_;
  int32_t auto_test_;
  int32_t magic_num_;
};

#endif  // AAA_COMMON_FLICKER_PLATFORM_ISP_70_FLICKER_PLATFORM_ADAPTER_H_

