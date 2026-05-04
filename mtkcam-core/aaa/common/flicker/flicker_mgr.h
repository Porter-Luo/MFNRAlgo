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

#ifndef AAA_COMMON_FLICKER_FLICKER_MGR_H_
#define AAA_COMMON_FLICKER_FLICKER_MGR_H_

#include <flicker_mgr_if.h>
#include <camera_custom_flicker.h>
#include <camera_custom_flicker_para.h>
#include <pthread.h>
#include <semaphore.h>
#include <atomic>
#include <mutex>
#include <vector>
#define FLK_MAX_BIN_NUM 2

typedef int64_t MMINT64;

class FlickerMgr : public IFlickerMgr {
 public:
  explicit FlickerMgr(int32_t sensorIdx);
  ~FlickerMgr();

 public:
  static FlickerMgr* GetInstance(int32_t sensorIdx);

  int32_t Init(int32_t const i4sensorDev, int32_t const i4SensorId,
    const FLKFuncPtr& func_ptr);
  int32_t Uninit();
  int32_t Config(const flicker_config_info& info);
  int32_t LightWeightReConfig(const flicker_config_info& info);
  int32_t Stop();
  int32_t Pause();

  int32_t isAttach();
  int32_t attach(FLK_ATTACH_PRIO_T prio);
  int32_t detach();

  int32_t Start(const flicker_start_info& info);
  int32_t SetParam(const flicker_input_info& info);
  int32_t DoCalculation(const flicker_calc_info& info);
  int32_t GetResult(std::vector<uint8_t>* const output);
  int32_t GetFlickerDetect();
  int32_t SendFlickerCtrl(eFlickerCtrl ctrl_enum,
                          void* ctrl_in, int size_in,
                          void* ctrl_out, int size_out);

 private:
  int32_t init_algo();
  int32_t uninit_algo();

  int32_t parseFLKBuffer(int32_t sensorType, int32_t exp, const void* buf);
  int32_t analyzeFlickerFrequency();

  int32_t setFlickerState(int32_t state);

  MVOID getTargetParameter(int32_t sensorMode, int32_t ratio, void* para);
  int32_t getFlickerParametersAll(int32_t sensorModeTotal,
                                  int32_t binRatioTotal);
  void ThreadControl(int32_t status);
  static void* ThreadLoop(void*);
  void setDebug();

 private:
  static std::mutex attach_lock_;
  static int32_t attach_count_;
  static int32_t flicker_state_;

  mutable std::mutex lock_;
  volatile std::atomic<int32_t> users_;

  int32_t sensor_dev_;
  int32_t sensor_id_;
  int32_t sensor_idx_;

  int32_t is_attach_;
  int32_t max_attach_num_;

  int32_t tg_w_real_;
  int32_t tg_ht_real_;

  int32_t sensor_mode_;
  int32_t tg_w_;
  int32_t tg_ht_;

  int32_t img_w_;
  int32_t img_ht_;
  int32_t window_w_;
  int32_t window_ht_;

  uint64_t sensor_pixelclk_freq_;
  uint32_t pixels_in_line_;

  int32_t flicker_mode_;

  int32_t max_detect_exp_us_;
  int32_t current_frame_;
  int32_t detect_cycle_;
  int32_t current_cycle_;
  int32_t already_get_flicker_para_;
  int32_t frame_data_num_;
  int32_t sensor_type_;
  int32_t frame_rate_active_;
  int32_t detection_process_start_;
  int32_t score_50_;
  int32_t score_60_;
  int32_t score_active_;
  int32_t ae_detect_cycle_;
  EFLKDecreaseFrameRateType decrease_frame_rate_type_;
  int32_t drop_compute_;
  int32_t flk_autotest_;
  int32_t exposure_time_;
  int32_t inform_sensor_mode_change_;
  int32_t sensor_mode_change_done_;
  int32_t is_master_;
  int32_t algo_not_init_;
  int64_t sof_timestamp_[2];
  int32_t ae_target_mode_;
  int32_t hdr_flk_src_;
  int32_t ae_mode_;
  int32_t flicker_detect_;
  uint64_t new_sensor_pixelclk_freq_;
  uint32_t new_pixels_in_line_;
  int8_t is_60_fps_;
  flk_stat_config flk_stat_config_;
  FLICKER_CUST_PARA** flicker_para_array_;
  sensor_flk_result flicker_sensor_result_;
  bool als_enable_;
  bool flicker_sensor_enable_;
  int32_t rgbwMode_;

  int32_t m_thrd_en;
  sem_t m_thrd_sem;
  pthread_t m_thrd;
};
#endif  // AAA_COMMON_FLICKER_FLICKER_MGR_H_
