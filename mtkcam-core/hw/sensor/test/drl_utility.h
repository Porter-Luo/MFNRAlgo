// Copyright (c) 2020 MediaTek Inc.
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
 * MediaTek Inc. (C) 2010. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER
 * ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 * WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 * NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 * RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY,
 * INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES
 * TO LOOK ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
 * RECEIVER EXPRESSLY ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO
 * OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK
 * SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE
 * RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE
 * RELEASED HEREUNDER WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE
 * MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE
 * CHARGE PAID BY RECEIVER TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */


#ifndef HW_SENSOR_TEST_DRL_UTILITY_H_
#define HW_SENSOR_TEST_DRL_UTILITY_H_

#include <kernel-headers/mtk_cam_seninf_control.h>

#include <test/drl_sensor_test_case.h>
#include <vector>

#define MAX_SE_TEST_STEP 30
#define MAX_SE_MAX_GAIN_RATIO 2
#define DRL_DEBUG_EN 1

struct roi_cal_cfg {
    void *buffer_addr;
    MBOOL is_4cell;
    MUINT64 img_w;
    MUINT64 img_h;
    MUINT32 pos_x;
    MUINT32 pos_y;
    MUINT32 roi_x;
    MUINT32 roi_y;
    MUINT32 bayer_order;
};

class timestamp {
    MUINT64 begin_us;

 public:
    void start(void);
    MDOUBLE get_druation(void);
};

static bool saveToFile(char const* const fname,
                       uint8_t* const buf,
                       uint32_t const size);

MBOOL onDumpBuffer(void* vaddr,
                   char* filename,
                   const MUINT32 buf_size);

static MBOOL manual_cfg_mapping(const std::vector<manual_cfg>& config_list);

static MBOOL parse_config_file(const char* filename,
                               std::vector<manual_cfg>& config_list,
                               char (&dumpath)[256]);

MBOOL dump_captured_info(char* dumppath,
                         char* img_dumppath);

MBOOL bayer_order_mapping(const MUINT32 bayerOrder,
                          const MUINT32 bitDepth,
                          MUINT32& pixelformate);

MBOOL sensor_id_mapping(const MUINT32 input_sensor_id,
                        MUINT32& sal_sensor_id);

MBOOL manual_setting_dump(char* config_file_name,
                          MUINT32 sensorDev,
                          MUINT32 scenario);


MBOOL mean_stable_eval(mean_list_struct* mean_list,
                       MUINT32 exp_tpye,
                       MUINT32 const drl_test_case);

MBOOL cal_binning_ratio_base(mean_list_struct* mean_list);

MBOOL check_bining_ratio(MUINT32 exp_tpye, mean_list_struct* mean_list);

MBOOL check_IQ_linearity(MUINT32 exp_tpye, mean_list_struct* mean_list);


MBOOL query_sensor_info(MUINT32 sensor_dev,
                        MUINT32 scenario);

FILE *file_create(const char* path,
                  const char* file_name,
                  const char* mode);

void file_close(const char* file_name,
                FILE *file);

MBOOL target_min_bining_tpye_scenario(MUINT32 sensor_dev,
                                      MUINT32& based_scen);

MBOOL max_shutter_writer(MUINT32 scenario);

MBOOL max_shutter_parser(MUINT32 scenario,
                         sensor_cfg& config);

MVOID check_shutter_setting(MUINT32 exp_input,
                            MUINT32 exp_type,
                            MUINT32 exp_min_line,
                            MUINT32 exp_step_size,
                            MUINT32 line_time,
                            MUINT32& exp_line_output,
                            MUINT32& exp_us_output);
static MBOOL dump_sensor_info(FILE *cam_info);

static MUINT32 is_close(MINT32 mean_value,
                        MINT32 level_value,
                        MDOUBLE _rtol);

MBOOL check_piexl_increase(mean_list_struct const *mean_list,
                            MUINT32 const exp_tpye);

MBOOL check_drl_linearity(mean_list_struct *mean_list,
                          MUINT32 const exp_tpye,
                          MUINT32 const drl_test_case);

static MBOOL cal_correlation(const char* channel_name,
                             std::vector<MDOUBLE>& index_data,
                             std::vector<MDOUBLE>& mean_data,
                             const MDOUBLE coef_1,
                             const MDOUBLE coef_2,
                             MDOUBLE& r2);

static MBOOL check_regression_coef(std::vector<MDOUBLE>& x_data,
                                   std::vector<MDOUBLE>& y_data,
                                   const MDOUBLE coef_2);

static void convert_to_unpacked(MUINT16 *pOutBuf,
                                 MUINT8 *pInBuf,
                                 const MUINT32 bit_depth,
                                 const MUINT32 width,
                                 const MUINT32 height,
                                 const MUINT32 buf_width);

static void linear_regression(std::vector<MDOUBLE>& x_data,
                              std::vector<MDOUBLE>& y_data,
                              MDOUBLE *a,
                              MDOUBLE *b);

MBOOL dump_CSV(FILE *file,
               MUINT32 scenario,
               MUINT32 drl_Test_Item,
               mean_list_struct& mean_list,
               MUINT32 exp_type,
               const char* portName,
               MUINT32 test_type = IQ);

MBOOL find_from_gain_table(MDOUBLE& gain);

MBOOL sal_sensor_dev_mapping(const MUINT32 senDev,
                             sal_config& salCfg);

void initial_dump_folder(void);

MBOOL dump_camera_scen_info(void);

// IQ linearity separator
MBOOL find_min_valid_linearity_point(
                    std::vector<mean_list_struct> const& raw_mean_table);

MBOOL gain_linear_separator(std::vector<mean_list_struct> const& raw_mean_table,
                            std::vector<drl_test_cfg> &test_stamp,
                            MUINT32 test_type);

MBOOL gain_table_linear_separator(
                    std::vector<mean_list_struct> const& raw_mean_table,
                    std::vector<drl_test_cfg> &test_stamp);

MBOOL se_linear_separator(std::vector<mean_list_struct> const& raw_mean_table,
                          drl_test_cfg& test_stamp,
                          MUINT32& acc_point);

MBOOL ne_linear_separator(std::vector<mean_list_struct> const& raw_mean_table,
                          std::vector<drl_test_cfg> &test_stamp,
                          MUINT32 test_type,
                          MUINT32 Exp_num = 1);

MBOOL exp_setting_checker(MDOUBLE& input_exp_us,
                                MUINT64& input_exp_line);

static MBOOL get_vcinfo_by_scenario(MUINT32 scenario);

static MBOOL get_sensor_seninf_fd(MUINT32 sensor_idx);

static MBOOL get_exposure_info(void);

static MBOOL get_shutter_info_by_scenario(MUINT32 scenario);

static MBOOL get_gain_info_by_scenario(MUINT32 scenario);

static MBOOL get_tline_info_by_scenario(MUINT32 scenario);

static MBOOL get_img_resolution_by_scenario(MUINT32 scenario);

MBOOL check_input_scenario_is_vaild(MUINT32 sensor_dev,
                                        MUINT32 scenario);

static MBOOL get_static_info_by_scenario(
                    MUINT32 scenario,
                    NSCam::IHalSensorList* const pHalSensorList);

int get_seninf_debug_info(int seninf_fd,
                          mtk_seninf_debug_result& seninf_debug_result);

MBOOL is_valid_data_type(MUINT16 const vc_feature);

MBOOL vc_to_pad_name(MUINT16 const vc_feature,
                     MUINT32 const total_exp,
                     char* pad_name);

MBOOL vc_to_exp_type(MUINT16 const vc_feature,
                     MUINT32 const total_exp,
                     MUINT32& exp_type);

MBOOL dump_pure_raw(const sal_config& config,
                    drl_case_deq_ops deq_ops,
                    drl_case_enq_ops enq_ops,
                    std::vector<mean_list_struct>& raw_mean_table);

MBOOL _mkdir_p(const char *dumppath);

MBOOL set_sensor_profile_en(MINT32 sensorfd,
                            MBOOL en);

MBOOL set_single_raw_streaming_en(MINT32 seninf_fd,
                                    MBOOL en);

MBOOL set_isp_clk_ctrl_flow_en(MINT32 seninf_fd,
                              MBOOL en);

MBOOL set_lbmf_ae_delay_en(MINT32 sensorfd,
                           MBOOL en);

MBOOL get_tsrec_timestamp(MINT32 seninf_fd,
                         MINT32 sensor_idx,
                         MINT64 *ts[MAX_TS_SIZE]);

MBOOL get_sensor_default_maxframerate(MINT32 sensorfd,
                                      MINT32 scenario,
                                      MINT32 *fps);

MBOOL get_sensor_profile(MINT32 sensorfd,
                         mtk_sensor_profile &sensor_profile);

MDOUBLE get_i2c_expected_time(MUINT32 trans_num);

MBOOL free_sensor_cfg_resoure(drl_sensorCfg *sensorCfg);

MBOOL s_streamon(int sensor_idx, int& seninf_fd, MUINT32 test_id);

MBOOL dcg_min_gain_checker(MUINT32 gain);

MBOOL get_check_dcg_min_gain(MUINT32& min_gain);

MBOOL set_advance_control_by_scenario(void);

MBOOL calcluate_raw_mean(MVOID *buffer_addr, mean_list_struct *mean_list);

MBOOL bayerOrder_to_string(MUINT32 const bayerOrder, char* bayername);

MBOOL check_bayer_order_correction(mean_list_struct const *mean_list);

static MBOOL get_roi_mean(roi_cal_cfg cfg, mean_list_struct *mean_list);

void dump_mean_list_result(mean_list_struct& mean_list);

MBOOL get_gain_table_offset(const MUINT32 gain_value, MUINT32& target_idx);

MBOOL perframe_cfg_composer(MDOUBLE input_exp_us, MUINT32 input_gain_val,
                            sensor_cfg& config);

MBOOL get_max_valid_frame(void);

MBOOL check_if_support_long_exp_reg(void);

int test_s_ctrl(int fd, v4l2_ext_control *ext_ctrl);

MBOOL set_max_fps(sensor_stream_test_cfg& test_cfg);

MBOOL set_default_ae_ctrl(sensor_stream_test_cfg& test_cfg);

MBOOL dump_gain_table(const char* sensor_name);

MUINT32 get_max_exp_line(void);

#endif  // HW_SENSOR_TEST_DRL_UTILITY_H_
