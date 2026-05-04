// Copyright (c) 2020 MediaTek Inc.
#ifndef HW_SENSOR_INCLUDE_SENSOR_CTRL_H_
#define HW_SENSOR_INCLUDE_SENSOR_CTRL_H_

int sensor_ctrl_g_stagger_max_exp_time(int fd,
                                       struct mtk_stagger_max_exp_time* info);
int sensor_ctrl_g_max_exp_line(int fd, struct mtk_max_exp_line* info);

int sensor_ctrl_g_ana_gain_table(int fd, struct mtk_ana_gain_table* info);
int sensor_ctrl_g_temperature(int fd, int* val);
int sensor_ctrl_g_exposure_margin(int fd, struct mtk_exp_margin* info);
int sensor_ctrl_g_do_not_power_on(int fd, int* val);

int sensor_ctrl_s_cid_val(int fd, int req_fd, __u32 cid, __u32 val);
int sensor_ctrl_s_anti_flicker(int fd, int req_fd, int en);
int sensor_ctrl_s_shutter_gain_sync(int fd,
                                    int req_fd,
                                    __u32 shutter,
                                    __u32 gain);
int sensor_ctrl_s_dual_gain(int fd, int req_fd, __u32 gain1, __u32 gain2);
int sensor_ctrl_s_shutter_frame_length(int fd,
                                       int req_fd,
                                       __u32 shutter,
                                       __u32 frame_length,
                                       __u32 auto_extend_en);
int sensor_ctrl_s_hdr_tri_shutter(int fd,
                                  int req_fd,
                                  __u32 le_shutter,
                                  __u32 me_shutter,
                                  __u32 se_shutter);
int sensor_ctrl_s_hdr_tri_gain(int fd,
                               int req_fd,
                               __u32 le_gain,
                               __u32 me_gain,
                               __u32 se_gain);
int sensor_ctrl_s_hdr_shutter(int fd,
                              int req_fd,
                              __u32 le_shutter,
                              __u32 se_shutter);
int sensor_ctrl_s_awb_gain(int fd,
                           int req_fd,
                           __u32 gain_gr,
                           __u32 gain_r,
                           __u32 gain_b,
                           __u32 gain_gb);

int sensor_ctrl_s_ae_ctrl(int fd,
                          unsigned int le_exposure,
                          unsigned int me_exposure,
                          unsigned int se_exposure,
                          unsigned int le_gain,
                          unsigned int me_gain,
                          unsigned int se_gain);

int sensor_ctrl_s_ihdr_shutter_gain(int fd,
                                    int req_fd,
                                    __u32 le_shutter,
                                    __u32 se_shutter,
                                    __u32 gain);
int sensor_ctrl_s_pdfocus_area(int fd, int req_fd, __u32 pos, __u32 size);
int sensor_ctrl_s_hdr_atr(int fd,
                          int req_fd,
                          __u32 limit_gain,
                          __u32 ltc_rate,
                          __u32 post_gain);
int sensor_ctrl_s_test_pattern(int fd, int req_fd, __u32 sel);

int sensor_ctrl_s_sensor_power(int fd, int en);

int sensor_ctrl_s_sensor_init(int fd);

int sensor_ctrl_g_debug_log_more();

int sensor_ctrl_s_aov_sensor_mclk_ulposc(int fd, int en);

#endif  // HW_SENSOR_INCLUDE_SENSOR_CTRL_H_
