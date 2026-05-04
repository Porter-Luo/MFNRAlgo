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
#ifndef AAA_COMMON_AF_ASSIST_MGR_ISP71_ALGO_FLOW_AF_ASSIST_FLOW_IF_H_
#define AAA_COMMON_AF_ASSIST_MGR_ISP71_ALGO_FLOW_AF_ASSIST_FLOW_IF_H_

// camera_calib_data
#include <af_assist_if_param.h>

#define ANALYSIS_DATA_BUF_SZ 2
#define PD_ALGO_TYPE_NUM 2
struct analysis_data {
  uint32_t magic_number;
  int64_t sof_timestamp;
  struct camera_lens_info lens_info;
  int32_t vcm_bit_depth;

  int32_t is_subsample_mode;
  int32_t is_subsample_calc;
  int32_t is_master_dev;
  int32_t is_ae_stable;
  int32_t afe_gain;
  int32_t iso;
  int64_t exposure_time; /* ns */
  int32_t frame_rate;    /* x10 */
  int32_t lv;
  int32_t gyro_data[3];
  int32_t gyro_scale;
  int64_t gyro_time_stamp;
  int32_t acce_data[3];
  int32_t acce_scale;
  int64_t acce_time_stamp;

  //
  struct afasst_af_info af_info;
  int32_t adpt_comp_pos[MAX_SIZE_OF_AFASSIST_ROI];
  int32_t fixed_comp_pos[512]; /* fixed roi */

  // AI Seg
  struct afasst_aiseg_info aiseg_info;

  void* pBufForExtractPD;

  // Auto Test Flow
  int32_t auto_test_error;
  int32_t dbg_verif_dump_raw;
  char dbg_verif_dump_ts[64];
};

struct pd_profile_data {
  int32_t buffer_type;
  int32_t sensor_id;
  int32_t image_x_size;
  int32_t image_y_size;
  int32_t full_raw_x_size;
  int32_t full_raw_y_size;
  int32_t sensor_mode;
  int32_t sensor_mode_support_pd;
};

struct af_assist_flow_config {
  int32_t debug_enable;
  int32_t debug_pd_dump;
  int32_t auto_test_enable;
  struct pd_profile_data pd_profile;
  struct camera_calib_data calib_data;
};

/* PD hardware information */
struct pd_hw_info {
  struct pd_block_info pd_block_info;
  struct sensor_crop_windows_info sensor_crop_info;
  struct pd_vc_info pd_vc_info[PD_VC_INFO_MAX_NUM];
  struct afassist_vc_buf_info vc_buf_info[PD_VC_INFO_MAX_NUM];
  uint32_t pd_vc_info_num;
  uint32_t pd_support_type;
  uint32_t sensor_mode;
  uint32_t image_x_size;
  uint32_t image_y_size;
  uint32_t pd_raw_x_size;
  uint32_t pd_raw_y_size;
  // SPDOHWINFO_T PDOHWInfo; /* TBD */
};

////////////////////////////////////////////////////////////////////////////////

class IAfAssitFlow {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //                                 Ctor/Dtor.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  /*  Copy constructor is disallowed. */
  IAfAssitFlow(IAfAssitFlow const&);
  /*  Copy-assignment operator is disallowed. */
  IAfAssitFlow& operator=(IAfAssitFlow const&);

 public:
  IAfAssitFlow() {}
  virtual ~IAfAssitFlow() {}

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //                                  Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  /**
   * @Brief :
   *          Get AF manager instance.
   * @Param :
   *          [ in] i4SensorDev - sensor devices.
   * @Return:
   *          [out] return instance.
   */
  static IAfAssitFlow* GetInstance(int32_t sensorDev, int32_t algo_type);

  virtual int32_t Config(const struct af_assist_flow_config& config_data,
                         const struct pd_hw_info& pd_distribution_info,
                         const UtilFuncPtr& func_ptr);

  virtual int32_t Start();

  virtual int32_t UpdateTuningInfo(
      const struct afassist_tuning_info& tuning_info,
      char* tuning_db_path);

  virtual int32_t Calculate(const struct mtk_statistic_pd& pd_data,
                            struct analysis_data* pAnalysisData);

  virtual int32_t GetResult(struct af_assist_output_result* result_data);

  virtual int32_t Stop();

  virtual int32_t GetSensrRegSetting(uint32_t* size, uint16_t** p_register);

  virtual int32_t SetSensrRegSetting(uint32_t* size, uint16_t** p_register);
};

#endif  // AAA_COMMON_AF_ASSIST_MGR_ISP71_ALGO_FLOW_AF_ASSIST_FLOW_IF_H_
