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
/**
 * @file af_mgr.h
 * @brief AF manager, do focusing for raw sensor.
 */
#ifndef AAA_COMMON_AF_ASSIST_MGR_ISP71_AF_ASSIST_MGR_H_
#define AAA_COMMON_AF_ASSIST_MGR_ISP71_AF_ASSIST_MGR_H_

#include <af_assist_mgr_if.h>
#include <algo_flow/af_assist_flow_if.h>
#include <stdint.h>  // int8_t, int32_t, ...

// thread control
#include <pthread.h>
#include <semaphore.h>
#include <mutex>
#include <vector>

typedef enum {
  eAFASSIST_STATE_IDLE = 0,
  eAFASSIST_STATE_SET_CALIBRATION_DATA_DONE,
  eAFASSIST_STATE_SET_BLOCK_INFO_DONE,
  eAFASSIST_STATE_INIT_ALGO_DONE,
  eAFASSIST_STATE_CALCULATING,
  eAFASSIST_STATE_PREPARE_CALCULATING,
  eAFASSIST_STATE_NOT_SUPPORT
} E_AFASSIST_STATE_T;

typedef enum {
  eAFASSIST_THREAD_CREATE = 0,
  eAFASSIST_THREAD_CLOSE,
} E_AFASSIST_THREAD_T;

#define PD_SENSOR_NO 0
#define PD_SENSOR_TYPE1 1
#define PD_SENSOR_TYPE2 2
#define PD_SENSOR_TYPE3 3

#define PD_ALGO_NO 0
#define PD_ALGO_CV 1
#define PD_ALGO_DENS 2
#define PD_ALGO_3RD_PARTY 3
#define PD_ALGO_CUS 4

#define PD_SENSOR_SUPPORT_NA 0
#define PD_SENSOR_SUPPORT_RAW 1
#define PD_SENSOR_SUPPORT_CAMSV 2
#define PD_SENSOR_SUPPORT_CAMSV_DUALPD 5
#define PD_SENSOR_SUPPORT_CAMSV_QPD 7
#define PD_SENSOR_SUPPORT_CAMSV_RGBW 8

struct dbg_pd_verify {
  uint32_t magic_number;
  int32_t afe_gain;
  int32_t iso;
  int64_t exposure_time;
  uint64_t af_fv;
  uint32_t roi_number;
  uint64_t focus_value[MAX_SIZE_OF_AFASSIST_ROI];
  struct pd_flexible_roi_result roi_result[MAX_SIZE_OF_AFASSIST_ROI];
};

struct dbg_linear_regression {
  //
  int32_t roi_id;
  int32_t zero_phase; /* Unit : DAC */
  int32_t fv_peak;    /* Unit : DAC */
  int64_t fv;
  double s_x;
  double s_y;
  double s_xx;
  double s_xy;
  //
  double slope;
  double intercept;
  //
  double s_yres;
  double s_res;
  double Rsqr;

  dbg_linear_regression()
      : roi_id(0),
        zero_phase(0),
        fv_peak(0),
        fv(0),
        s_x(0),
        s_y(0),
        s_xx(0),
        s_xy(0),
        slope(0),
        intercept(0),
        s_yres(0),
        s_res(0),
        Rsqr(0) {}
};

enum kAfAsstAutoTest {
  kAfAsst_AutoTest_Pass = 0x00,
  kAfAsst_AutoTest_InitFail,
  kAfAsst_AutoTest_CropSzFail,
  kAfAsst_AutoTest_NoPDData,
};

struct afassist_auto_test {
  uint32_t sensor_mode_support;
  uint32_t flow_support;
  uint32_t error_status;
  uint32_t result_cnt;
  uint32_t calc_cnt;
  uint32_t freq_ratio;

  uint32_t stt_num;
  uint32_t data_num;
};

enum PD_TYPE { PD_TYPE_L, PD_TYPE_R, PD_TYPE_NUM };

struct point {
  uint32_t x;
  uint32_t y;
  PD_TYPE type;

  point() : x(0), y(0), type(PD_TYPE_NUM) {}

  point(uint32_t _x, uint32_t _y, PD_TYPE _type) : x(_x), y(_y), type(_type) {}

  point& operator=(point& _in) {
    x = _in.x;
    y = _in.y;
    type = _in.type;
    return (*this);
  }
  bool operator<=(point& _in) {
    return ((y < _in.y) || (y == _in.y && x < _in.x));
  }
};

class AfAssistMgr : public IAfAssistMgr {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //                                 Ctor/Dtor.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  /*  Copy constructor is disallowed. */
  AfAssistMgr(AfAssistMgr const&);

  /*  Copy-assignment operator is disallowed. */
  AfAssistMgr& operator=(AfAssistMgr const&);

 public:
  explicit AfAssistMgr(int32_t eSensorDev);
  virtual ~AfAssistMgr();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //                                  Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  static AfAssistMgr& GetInstance(int32_t sensor_index);

  // =====Init===== //
  int32_t Init(const UtilFuncPtr& func_ptr);
  int32_t Config(const struct af_assist_config_info& config_data);
  int32_t Start();
  // =====Per-frame===== //
  int32_t SetParam();
  int32_t Calculate(const struct af_assist_calc_info& input_data);
  int32_t GetResult(int32_t req_id, std::vector<uint8_t>* const output);
  int32_t GetResult(int32_t req_id,
                    struct af_assist_output_result** result_data);
  int32_t GetParam(struct af_assist_status_param& status_param);
  // =====Event====== //
  virtual int32_t GetSensrRegSetting(uint32_t* size, uint16_t** p_register);
  virtual int32_t SetSensrRegSetting(uint32_t* size, uint16_t** p_register);
  // =====Uninit===== //
  int32_t Stop();
  int32_t Uninit();
  // =====General Interface===== //
  int32_t Process(eAFAssistCtrl process_id, void* data, int32_t data_sz);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //                           Private functions
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  int32_t ConfigSetParm(const struct af_assist_config_info& config_data);

  int32_t GetLensAdpCompPos(uint32_t pixel_clk,
                            uint32_t line_length,
                            int64_t exp_time,
                            int64_t sof_timestamp,
                            const struct camera_lens_info& lens_info,
                            const struct pd_flexible_roi& roi);

  int32_t ConfigFlow();

  int32_t VerifyPdInit();
  int32_t VerifyPdFlow(struct analysis_data* pAnalysisDa,
                       struct pd_result_package* pResBuf);
  int32_t VerifyPdUninit();

  int32_t Boundary(int32_t min, int32_t value, int32_t max);

  int32_t GetLdResult(struct af_assist_output_result* pResBuf);
  int32_t TransformDistanceToDAC(int32_t distance);

  void PdMergeSort(point* src, uint8_t begin, uint8_t end, point* dst);
  int32_t TransformPdPixelsCoordinate(const int32_t& sensor_mode,
                                      const int32_t& raw_width,
                                      const int32_t& raw_height,
                                      const struct pd_block_info& pd_blk_info,
                                      point* pd_pixels_coordinate);
  int32_t GenPdiTbl(const int32_t& raw_width,
                    const int32_t& raw_height,
                    const int16_t& numblkX,
                    const int16_t& numblkY,
                    const int16_t& pitchX,
                    const int16_t& pitchY,
                    const int16_t& numPixs,
                    point* sortedPixs,
                    const int32_t& pdi_tbl_max_sz,
                    int8_t* pdi_tbl,
                    int32_t* pdi_tbl_sz,
                    int32_t* pdo_x_size,
                    int32_t* pdo_y_size);
  int32_t GetPdiTbl(const int32_t& sensor_mode,
                    const int32_t& raw_width,
                    const int32_t& raw_height,
                    const struct pd_block_info& pd_blk_info,
                    const int32_t& pdi_tbl_max_sz,
                    int8_t* pdi_tbl,
                    int32_t* pdi_tbl_sz,
                    int32_t* pdo_x_size,
                    int32_t* pdo_y_size);

  int32_t GetPdpTuning(struct pd_block_info* pd_blk_info,
                       int32_t vc_feature,
                       int32_t dir_tb,
                       pd_pdp_param* mraw_meta,
                       uint32_t* pdp_param);

  static void* ConfigThread(void*);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //                                 member
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  int32_t m_sensor_index;

  int32_t m_pd_algo_type;
  IAfAssitFlow* m_pIAfAssitFlow;
  struct af_assist_flow_config m_flow_config;
  struct pd_hw_info m_pd_hw_info;

  int32_t m_sensor_id;
  int32_t m_sensor_mode_support_pd;

  struct camera_calib_data m_calib_data;

  struct analysis_data m_pd_analysis_data;
  struct pd_block_info m_pd_block_info;
  struct sensor_crop_windows_info m_sensor_crop_info;
  uint32_t m_sensor_pixel_clock;
  uint32_t m_sensor_line_length;

  struct afassist_tuning_info m_tuning_info;
  char m_tuning_db_path[65];

  // pd_CheckAIMDLAInfo   m_ai_enable_info;

  int32_t m_vcm_bit_depth; /* VCM bit depth */
  int32_t m_af_max_pos;    /* AF maximal position */
  int32_t m_af_inf_pos;    /* AF infinite position */
  int32_t m_af_inf_dist;   /* AF infinite distance */
  int32_t m_af_marco_pos;  /* AF marco position */
  int32_t m_af_marco_dist; /* AF marco distance */

  // TOF for LDAF
  struct mtk_camera_tof_info m_tof_info;

  // output
  std::mutex m_result_lock;
  struct af_assist_output_result m_result_data;
  std::vector<struct pd_stat_buf> m_pd_stat_buf;

  // debug
  int32_t m_debug_pd_dump;
  int32_t m_debug_enable;
  int32_t m_dbg_verif_en; /* debug PD verification enable */
  int32_t m_dbg_verif_run;
  int32_t m_dbg_verif_finish;
  int32_t m_dbg_verif_step_size;
  int32_t m_dbg_verif_calc_num;
  int32_t m_dbg_verif_calc_cnt;
  int32_t m_dbg_verif_range_l;
  int32_t m_dbg_verif_range_h;
  int32_t m_dbg_verif_peak_pos;
  int32_t m_dbg_verif_dump_raw_num;
  int32_t m_dbg_verif_for_ai;
  int32_t m_dbg_verif_pd_res_num;
  std::vector<struct dbg_pd_verify> m_dbg_verif_data;
  struct dbg_linear_regression* m_dbg_verif_res;
  char m_dbg_verif_dump_ts[64];
  int32_t m_dbg_search_dump_en;
  int32_t m_dbg_res_log_print;
  int32_t m_dbg_reconfig_log_print;

  // Config thread
  int32_t m_cfg_buff_rdy;
  int32_t m_cfg_req_id;
  int32_t m_cfg_done;
  int32_t m_cfg_thrd_en;
  sem_t m_cfg_thrd_sem;
  pthread_t m_cfg_thrd;
  int32_t m_stop;
  std::mutex m_stop_lock;
  int32_t m_is_pd_calc;

  // PDE
  int8_t* m_pdi_tbl;
  int32_t m_pdi_tbl_sz;
  int32_t m_pdi_tbl_max_sz;
  int32_t m_pdo_x_sz;
  int32_t m_pdo_y_sz;

  // auto test tool
  int32_t m_cat_enable;
  struct afassist_auto_test m_cat_info;

  UtilFuncPtr m_util_list;
  char m_log_str[2048];
};

#endif  // AAA_COMMON_AF_ASSIST_MGR_ISP71_AF_ASSIST_MGR_H_
