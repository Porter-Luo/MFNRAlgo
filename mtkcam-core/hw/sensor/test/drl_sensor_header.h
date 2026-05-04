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

#ifndef HW_SENSOR_TEST_DRL_SENSOR_HEADER_H_
#define HW_SENSOR_TEST_DRL_SENSOR_HEADER_H_

#define LOG_TAG "MtkCam/drl_sensor_test"

#include <linux/v4l2-mediabus.h>
#include <linux/v4l2-subdev.h>
#include <linux/videodev2.h>

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <sys/stat.h>

#include <mtkcam-interfaces/def/common.h>
#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

#include <string>
#include <vector>

#include "kernel-headers/kd_imgsensor_define_v4l2_vnd.h"


#define CAM_ULOG_MODULE_ID "MOD_IMGSENSOR_BASIC"
CAM_ULOG_DECLARE_MODULE_ID(MOD_IMGSENSOR_BASIC);


#define LOG_MSG(fmt, arg...)                                                 \
    do {                                                                     \
        printf("[%s]" fmt, __FUNCTION__, ##arg);                             \
                                                                             \
        if (log_file != NULL) {                                              \
            if (fprintf(log_file, "[%s]" fmt, __FUNCTION__, ##arg) < 0) {    \
                printf("fprintf log_file write file fail at %d\n", __LINE__);\
            }                                                                \
        }                                                                    \
    } while (0)                                                              \

#define LOG_WRN(fmt, arg...) \
  printf("Warning[%s](%5d):" fmt, __FUNCTION__, __LINE__, ##arg)

#define LOG_ERR(fmt, arg...)                                                 \
    do {                                                                     \
        printf("[Error:][%s](%5d):"                                          \
            fmt, __FUNCTION__, __LINE__, ##arg);                             \
        if (log_file != NULL) {                                              \
            if (fprintf(log_file, "[Error:][%s](%5d):" fmt,                  \
                __FUNCTION__, __LINE__, ##arg) < 0) {                        \
                printf("fprintf log_file write file fail at %d\n", __LINE__);\
            }                                                                \
        }                                                                    \
    } while (0)                                                              \

#define file_w(fmt, arg...)                     \
    do {                                        \
        if (fprintf(cam_info, fmt, ##arg) < 0) {\
            LOG_ERR("fprintf failed\n");        \
            ret |= MTRUE;                       \
        }                                       \
    } while (0)                                 \

#define ITX_BOX

#define SENSOR_CALLER_NAME  "R1";
#define dirName "/data/cameradump_camio"
#define CSV_PATH "/data/camera_csv"
#define DUMP_PREFIX "/data/cameradump_"
#define MAX_SHUUTER_RECODER_FILE "max_shutter_recorder.txt"
#define MUNUAL_CFG_PATH "/data"
#define MIN_COMPARE_FRAME_SIZE 2
#define WHITE_LEVEL 1023
#define BLACK_LEVEL 63
#define INCREASING_THR 0.999
#define CORRELATION_PASS 0.99
#define INTERCEPT_PASS 0.2

#define DEFAULT_OB_PEDESTAL 64
#define MIN_LINEARITY_REGION 150
#define MAX_LINEARITY_REGION 650
#define MIN1_LINEARITY_REGION 300
#define EXP_DEFAULT_TEST_RANGE 80000.0
#define EXP_DEFAULT_TEST_POINT 100
#define DRL_LINEAR_TEST_POINT 100
#define STD_PASS_STANDARD 1
#define BASE_GAIN 1024
#define default_pixel_mode 8
#define byte_length 8
#define FINE_INTEG_BASE 1000
#define STAGGER_MAX_EXP_RANGE 50000
#define START_DUMP_FRAME 1
#define PORT_NAME_SIZE 8
#define DEFAULT_DCG_RATIO 1000
#define CHAR_MAXLEN 512
#define LONG_EXP_LINE 65535
#define LONG_EXP_US 200000
#define LONG_EXP_DEFAULT_STEP_SIZE 100000
#define LONG_EXP_DEFAULT_MAX 2000000
#define SAL_MAX_SUPPORT_FPS 600
#define DEFAULT_BIT_DEPTH 10

#define SE_AE_DELAY_EN 0

#ifdef ITX_BOX
#define LINEAR_TOL 0.1
#define BINNING_PASS_RATIO 0.1
#else
#define LINEAR_TOL 0.007
#define BINNING_PASS_RATIO 0.08
#endif


enum DRL_TEST_CASE{
    DRL_TEST_ITEM_NORMAL,
    DRL_TEST_ITEM_FRAME_RATE,
    DRL_TEST_ITEM_FLICKER_FRAME_RATE,
    DRL_TEST_ITEM_CRC,
    DRL_TEST_ITEM_PERFRAME_CONTROL,
    DRL_TEST_ITEM_EXP_LINEARITY,
    DRL_TEST_ITEM_EXP_LINEARITY_BY_LINE,
    DRL_TEST_ITEM_GAIN_TABLE_LINEARITY,
    DRL_TEST_ITEM_GAIN_LINEARITY,
    DRL_TEST_ITEM_LONG_EXP,
    DRL_TEST_ITEM_LONG_EXP_BRIGHTNESS_ALIGN,
    IQ_MANUAL_TEST,
    STEAMLESS_BRIGHTNESS_ALIGN,
    DRL_TEST_ITEM_MAX
};

typedef enum IMGSENSOR_REG_TABLE_INDEX{
    PREVIEW,
    CAPTURE,
    VIDEO,
    HIGH_SPEED_VIDEO,
    SLIM_VIDEO,
    INIT,
    IMGSENSOR_REG_TABLE_MAX,
};

typedef enum EXP_UNIT {
    TIME = 0,
    LINE,
};

typedef enum DMA_PORT {
    __DMA_PORT_MIN = 1,
    __IMGO_ENABLE = __DMA_PORT_MIN,
    __SV_DCIF_IMGO_ENABLE,
    __SV2_DCIF_IMGO_ENABLE,
    __DMA_PORT_MAX,
};

typedef enum ROI_TEST_CASE {
    linearity,
    OB
};

typedef enum test_type {
    ITS,
    IQ,
};

typedef enum PACK_SEL {
    UNPACK,
    PACK
};

typedef enum EXP_MODE {
    NORMAL_EXP = 1,
    STAG_2_EXP,
    STAG_3_EXP,
    STAG_TYPE_MAX,
};

typedef enum EXP_NUM_ORDER {
    NE,
    SE,
    ME,
    EXP_NUM_ORDER_MAX,
};

typedef enum DRL_TEST {
    SENTEST1_0,
    TEST_001,
    TEST_002,
    TEST_003,
    TEST_004,
    TEST_005,
    TEST_006,
    TEST_007,
    TEST_008,
    TEST_009,
    TEST_010,
    TEST_011,
    TEST_STABILITY,
    TEST_STABILITY_MONKEY,
    MANUAL_GAIN_LINEARITY = 50,
    MANUAL_EXP_LINEARITY,
    GET_CAMERA_MODE_INFO = 60,
    MANUAL_SETTING,
    IQ_SE_LINEARITY_REGION_TEST = 100,
    IQ_GAIN_TABLE_BY_SCENARIO,
    IQ_BINNING_RATIO,
    BRIGHTNESS_ALIGN = 150,
    MAX_DRL_TEST_ID,
};

struct test_list {
    DRL_TEST id;
    const char test_name[128];
};

const struct test_list support_test_case[] = {
    {SENTEST1_0, "Test_stream on"},
    {TEST_001, "Test_mipi_rate"},
    {TEST_002, "Test_raw_dump"},
    {TEST_003, "Test_fps"},
    {TEST_005, "Test_gain_linearity"},
    {TEST_006, "Test_normal_shutter_linearity"},
    {TEST_007, "Test_flicker"},
    {TEST_009, "Test_perframe_control"},
    {TEST_010, "Test_long_exposure_linearity"},
    {TEST_011, "Test_i2c_performance"},
    {TEST_STABILITY, "Test_mode_stablilty"},
    {TEST_STABILITY_MONKEY, "Test_sensor_drv_monkey"},
    {MANUAL_GAIN_LINEARITY, "Test_manual_gain_range_linearity"},
    {MANUAL_EXP_LINEARITY, "Test_manual_shutter_range_linearity"},
    {GET_CAMERA_MODE_INFO, "SensorInfo Dump"},
    {MANUAL_SETTING, "Manual raw dump"},
    {IQ_SE_LINEARITY_REGION_TEST, "Test_min_shutter_linearity"},
    {IQ_GAIN_TABLE_BY_SCENARIO, "Test_Gain_table_linearity"},
    {IQ_BINNING_RATIO, "Test_binning_ratio"},
};

struct boundary_recorder {
    MUINT64 ne_exp_line;
    MUINT64 me_exp_line;
    MUINT64 se_exp_line;
    boundary_recorder():
        ne_exp_line(0),
        me_exp_line(0),
        se_exp_line(0) {}
};

struct pixel {
    MDOUBLE R;
    MDOUBLE GR;
    MDOUBLE GB;
    MDOUBLE B;

    pixel():
        R(0),
        GR(0),
        GB(0),
        B(0) {}

    explicit pixel(MUINT32 i):
        R(i),
        GR(i),
        GB(i),
        B(i) {}
};

struct sensor_cfg {
    MUINT32 skip_frame;
    MUINT64 exp_line_NE;
    MUINT64 exp_line_ME;
    MUINT64 exp_line_SE;
    MDOUBLE exp_NE;
    MDOUBLE exp_ME;
    MDOUBLE exp_SE;
    MDOUBLE a_gain_NE;
    MDOUBLE a_gain_ME;
    MDOUBLE a_gain_SE;
    MDOUBLE d_gain;

    sensor_cfg()
    : skip_frame(0)
    , exp_line_NE(0)
    , exp_line_ME(0)
    , exp_line_SE(0)
    , exp_NE(0.0)
    , exp_ME(0.0)
    , exp_SE(0.0)
    , a_gain_NE(0.0)
    , a_gain_ME(0.0)
    , a_gain_SE(0.0)
    , d_gain(1.0){}
};

struct frame_data {
    pixel predict;
    pixel error_deviation;
    pixel linearity_diff;
    pixel pixel;
    MDOUBLE mean_diff;
    MBOOL error_check;
    frame_data()
    : error_check(MFALSE)
    , mean_diff(0.0) {}
};

class mean_list_struct {
 public:
    struct result {
        MBOOL R;
        MBOOL GR;
        MBOOL GB;
        MBOOL B;
        result():
            R(MFALSE),
            GR(MFALSE),
            GB(MFALSE),
            B(MFALSE) {}
    } linear_result;

    std::vector<frame_data> mean_table;
    pixel mean_avg;
    pixel coef_1;
    pixel coef_2;
    pixel r2;

    MDOUBLE std;
    MDOUBLE mean_diff;
    MUINT32 max_frame;
    MUINT32 vc_feature;

    mean_list_struct() :
        mean_table(0),
        std(0.0),
        max_frame(0),
        mean_diff(0),
        vc_feature(0) {}

    ~mean_list_struct();
    mean_list_struct(const mean_list_struct& other);
    mean_list_struct& operator=(const mean_list_struct& other);
    void allocate_mean_table(MUINT32 const table_size);
    void deallocate_mean_table(void);
};

class bining_based_mean {
 private:
    bining_based_mean():
        prev_avg_brightness(0),
        bining_sum_type(0.0),
        exp_us_NE(0.0),
        exp_line_NE(0.0),
        a_gain_NE(0.0),
        line_timeNs(0.0),
        fine_integ_line(0) {}

 public:
    bining_based_mean(const bining_based_mean&) = delete;
    static bining_based_mean* getInstance() {
            static bining_based_mean _this;
            return &_this;
        }
    pixel prev_avg_brightness;
    MDOUBLE bining_sum_type;
    MDOUBLE exp_us_NE;
    MDOUBLE exp_line_NE;
    MDOUBLE a_gain_NE;
    MDOUBLE line_timeNs;
    MINT32 fine_integ_line;
};

class drl_sensorCfg {
 private:
        drl_sensorCfg():
        setting_list(0),
        vc_info(0),
        max_exp_line_NE(0),
        max_exp_line_ME(0),
        max_exp_line_SE(0),
        min_exp_line(0),
        min_exp_step(0),
        fine_integ_line(0),
        max_gain(0),
        min_gain(0),
        dcg_max_gain(0),
        dcg_min_gain(0),
        dcg_merge_mode(0),
        dcg_gain_mode(0),
        min_gain_step(0),
        line_timeNs(0),
        stagger_type(0),
        sensorIndex(0),
        scenario(0),
        bit_depth(0),
        img_w(0),
        img_h(0),
        fps(0),
        bin_sum_ratio(0.0),
        bayer_order(0),
        max_continous_frame(0),
        pHalSensor(NULL),
        is_4cell(0),
        is_dcg(0),
        is_lbmf(0),
        hdr_type(0),
        hdr_support(0),
        sensor_fd(0),
        seninf_fd(0),
        dcg_gain_ratio(1000),  // 1000 base
        sensor_mode_num(0),
        exposure_num(1),
        ae_exp_cnt(1),
        max_exp_NE_in_us(0),
        max_exp_ME_in_us(0),
        max_exp_SE_in_us(0),
        max_valid_ne_frame(0),
        max_valid_me_frame(0),
        max_valid_se_frame(0) {
            sensor_name[0] = '\0';
        }

 public:
        drl_sensorCfg(const drl_sensorCfg&) = delete;

        static drl_sensorCfg* getInstance() {
            static drl_sensorCfg _this;
            return &_this;
        }
        std::vector<sensor_cfg> setting_list;
        std::vector<SINGLE_VC_INFO2> vc_info;
        MUINT32 max_exp_line_NE;
        MUINT32 max_exp_line_ME;
        MUINT32 max_exp_line_SE;
        MDOUBLE max_exp_NE_in_us;
        MDOUBLE max_exp_ME_in_us;
        MDOUBLE max_exp_SE_in_us;
        MUINT32 min_exp_line;
        MUINT32 min_exp_step;
        MINT32 fine_integ_line;
        MUINT32 max_gain;
        MUINT32 min_gain;
        MUINT32 dcg_max_gain;
        MUINT32 dcg_min_gain;
        MUINT32 dcg_merge_mode;
        MUINT32 dcg_gain_mode;
        MUINT32 min_gain_step;
        MUINT32 line_timeNs;
        MUINT32 stagger_type;
        MUINT32 sensorIndex;
        MUINT32 scenario;
        MUINT32 img_w;
        MUINT32 img_h;
        MUINT32 fps;
        MUINT32 bit_depth;
        MUINT32 bayer_order;
        MDOUBLE bin_sum_ratio;
        MUINT32 exposure_num;
        MUINT32 max_continous_frame;
        MUINT32 dcg_gain_ratio;
        char sensor_name[256];
        NSCam::IHalSensor* pHalSensor;
        MBOOL is_4cell;
        MBOOL is_dcg;
        MBOOL is_lbmf;
        MBOOL hdr_support;
        MUINT32 hdr_type;
        MUINT32 sensor_mode_num;
        MUINT32 ae_exp_cnt;
        int sensor_fd;
        int seninf_fd;

        struct  valid_region {
            MDOUBLE exp_lower;
            MDOUBLE exp_middle;
            MDOUBLE exp_upper;
            MUINT64 exp_lower_line;
            MUINT64 exp_middle_line;
            MUINT64 exp_upper_line;
            MDOUBLE gain;
            valid_region():
                exp_lower(0.0),
                exp_middle(0.0),
                exp_upper(0.0),
                exp_lower_line(0),
                exp_middle_line(0),
                exp_upper_line(0),
                gain(0.0) {}
        } valid_region;

        struct boundary_recorder boundary_recorder;
        MUINT32 max_valid_ne_frame;
        MUINT32 max_valid_me_frame;
        MUINT32 max_valid_se_frame;
};

class manual_cfg {
 public:
    MUINT32 request_id;
    MUINT32 senario_mode;
    MUINT32 exposure_id;
    MUINT32 exp_us;
    MDOUBLE a_gain;
    MDOUBLE d_gain;
    MUINT32 skip_frame;

    manual_cfg():
        request_id(0),
        senario_mode(0),
        exposure_id(0),
        exp_us(0),
        a_gain(0),
        d_gain(0),
        skip_frame(0) {}
};

struct stagger_info {
    MUINT32 exp_Num;
    MUINT32 parent_Scenario;
    MUINT32 stagger_Scenario;

    stagger_info():
        exp_Num(0),
        stagger_Scenario(0),
        parent_Scenario(0) {}
};

struct sal_config {
    MUINT32 test_id;
    MUINT32 sensor_idx;
    MUINT32 width;
    MUINT32 height;
    MUINT32 stride;
    MUINT32 dump_num;
    MUINT32 scenario;
    MUINT32 pixelformate;
    MUINT32 pipeId;
    MUINT32 pipe_sensorid;
    MUINT32 channel_id;
    char *dumpPath;
    char *sensorInfo_name;

    sal_config():
        test_id(0),
        sensor_idx(0),
        width(0),
        height(0),
        stride(0),
        dump_num(0),
        scenario(0),
        pixelformate(0),
        dumpPath(NULL),
        pipeId(0),
        channel_id(0),
        pipe_sensorid(0),
        sensorInfo_name(NULL) {}
};

struct drl_test_cfg{
    MUINT32 start_val;
    MUINT32 end_val;
    MUINT32 step_size;
    MUINT32 drl_fix_value;
    MUINT32 drl_test_case;
    MUINT32 totoal_test_point;
    MBOOL trial_run;
    MBOOL on_the_fly_dump_en;
};

struct sensor_stream_test_cfg {
    MUINT32 sensor_fix_id;
    MUINT32 sensor_hal_id;
    MUINT32 scenario;
    MUINT32 arg_1;
    MUINT32 arg_2;
    MINT32 seninf_fd;
    MINT32 sensor_fd;
    std::vector<int> opened_seninf_fd;
    std::vector<SINGLE_VC_INFO2> cur_vc_info;
    NSCam::IHalSensor* pHalSensor;
    NSCam::SensorStaticInfo sensorStaticInfo;
    MUINT32 min_exp_ne;
    MUINT32 min_exp_me;
    MUINT32 min_exp_se;
    MUINT32 min_gain_ne;
    MUINT32 min_gain_me;
    MUINT32 min_gain_se;
    MUINT32 exp_cnt;
};

struct deq_ops_param {
    MUINT32 frame_idx;
    MUINT32 vc_feature;
    MVOID *addr;
    sal_config config;
};

typedef MBOOL (*fcell_remoasic_adaptor)(void);
typedef MBOOL (*drl_case_enq_ops)(MUINT32);
typedef MBOOL (*drl_case_init)(drl_test_cfg);
typedef MVOID (*drl_case_deq_ops)(deq_ops_param, mean_list_struct *, MUINT32*);
typedef MBOOL (*drl_case_evaluator)(mean_list_struct*, MUINT32, MUINT32);
typedef MBOOL (*steam_on_test_ops) (sensor_stream_test_cfg& test_cfg);

struct sensor_test_struct {
    MUINT32 sensor_dev;
    MUINT32 test_id;
    steam_on_test_ops test_ops;
    sensor_stream_test_cfg cfg;
};

struct drl_test {
    drl_case_init init;
    drl_case_deq_ops deq_ops;
    drl_case_enq_ops enq_ops;
    drl_case_evaluator eval;
    drl_test_cfg test_cfg;
};

extern FILE *report;
extern FILE *log_file;

#endif  // HW_SENSOR_TEST_DRL_SENSOR_HEADER_H_
