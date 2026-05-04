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

#ifndef HW_SENSOR_TEST_SENTEST_LEGACY_DRL_SENSOR_TEST_H_
#define HW_SENSOR_TEST_SENTEST_LEGACY_DRL_SENSOR_TEST_H_

#include <linux/v4l2-mediabus.h>
#include <linux/v4l2-subdev.h>
#include <linux/videodev2.h>

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <dirent.h>
#include <sys/stat.h>

#include <mtkcam-interfaces/def/common.h>
#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <string>
#include <vector>

#include "kernel-headers/kd_imgsensor_define_v4l2_vnd.h"
#include "include/sensor-entity_test.h"

#define MAIN_LOG_EN 0
// #define ALL_LOG_EN

#define CAM_ULOG_MODULE_ID "MOD_IMGSENSOR_BASIC"
CAM_ULOG_DECLARE_MODULE_ID(MOD_IMGSENSOR_BASIC);

#ifdef ALL_LOG_EN

#define LOG_MSG(fmt, arg...)                                                 \
    do {                                                                     \
        printf("[%s]" fmt, __FUNCTION__, ##arg);                             \
        if (MAIN_LOG_EN) {                                                   \
            CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg);                    \
        }                                                                    \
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
        printf("[Error:][%s](%5d):" fmt, __FUNCTION__, __LINE__, ##arg);     \
        if (MAIN_LOG_EN) {                                                   \
            CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg);                    \
        }                                                                    \
        if (log_file != NULL) {                                              \
            if (fprintf(log_file, "[Error:][%s](%5d):" fmt, __FUNCTION__,    \
                __LINE__, ##arg) < 0) {                                      \
                printf("fprintf log_file write file fail at %d\n", __LINE__);\
            }                                                                \
        }                                                                    \
        if (report != NULL) {                                                \
            if (fprintf(report, fmt, ##arg) < 0) {                           \
                printf("fprintf log_file write file fail at %d\n", __LINE__);\
            }                                                                \
        }                                                                    \
    } while (0)                                                              \

#else

#define LOG_MSG(fmt, arg...) {}
#define LOG_WRN(fmt, arg...) {}
#define LOG_ERR(fmt, arg...) {}

#endif  // ALL_LOG_EN


#define file_w(fmt, arg...)                     \
    do {                                        \
        if (fprintf(cam_info, fmt, ##arg) < 0) {\
            LOG_ERR("fprintf failed\n");        \
            ret |= MTRUE;                       \
        }                                       \
    } while (0)                                 \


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
#define MAX_LINEARITY_REGION 800
#define MIN1_LINEARITY_REGION 300
#define EXP_DEFAULT_TEST_RANGE 80000.0
#define EXP_DEFAULT_TEST_POINT 100
#define LONG_EXP_DEFAULT_STEP_SIZE 100000
#define LINEAR_TOL 0.007
#define DRL_LINEAR_TEST_POINT 100
#define STD_PASS_STANDARD 1
#define BASE_GAIN 1024
#define default_pixel_mode 8
#define byte_length 8
#define fne_integ_base 1000
#define STAGGER_MAX_EXP_RANGE 50000

#define DRL_DEBUG_EN 1

typedef enum sentest_arg {
    SENTEST_ARG_MIN,
    DEVICES_ID,
    SCENARIO,
    FPS,
    DRL_TEST_ID,
    DRL_FIX_VAL,
    CONFIG_FILE_NAME = DRL_FIX_VAL,
    DRL_STAG_EN,
    DRL_DUMP_NUM = DRL_STAG_EN,
    START_VAL,
    STEP_SIZE,
    END_VAL,
    SENTEST_ARG_MAX,
};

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
    MANUAL_GAIN_LINEARITY = 50,
    MANUAL_EXP_LINEARITY,
    GET_CAMERA_MODE_INFO = 60,
    MANUAL_SETTING,
    IQ_SE_LINEARITY_REGION_TEST = 100,
    IQ_GAIN_TABLE_BY_SCENARIO,
    IQ_STEAMLESS_TEST,
    IQ_BINNING_RATIO,
    BRIGHTNESS_ALIGN = 150,
#if DRL_DEBUG_EN
    COLOR_BAR_GEN,
    RAW_DUMP,
    STAGGER_766_2EXP,
    STAGGER_766_3EXP,
    CAL_MEAN_TEST,
    QUERY_SCENARIO_INFO_TEST,
#endif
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

    mean_list_struct() :
        mean_table(0),
        std(0.0),
        max_frame(0),
        mean_diff(0) {}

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
        exp_us(0.0) {}
 public:
    bining_based_mean(const bining_based_mean&) = delete;
    static bining_based_mean* getInstance() {
            static bining_based_mean _this;
            return &_this;
        }
    pixel prev_avg_brightness;
    MDOUBLE bining_sum_type;
    MDOUBLE exp_us;
};

class drl_sensorCfg {
 private:
        drl_sensorCfg():
        setting_list(0),
        max_exp_line_NE(0),
        max_exp_line_ME(0),
        max_exp_line_SE(0),
        min_exp_line(0),
        min_exp_step(0),
        fine_integ_line(0),
        max_gain(0),
        min_gain(0),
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
        pHalSensor(NULL),
        is_4cell(0),
        hdr_support(0),
        exposure_num(1) {
            sensor_name[0] = '\0';
        }

 public:
        drl_sensorCfg(const drl_sensorCfg&) = delete;

        static drl_sensorCfg* getInstance() {
            static drl_sensorCfg _this;
            return &_this;
        }
        std::vector<sensor_cfg> setting_list;
        MUINT32 max_exp_line_NE;
        MUINT32 max_exp_line_ME;
        MUINT32 max_exp_line_SE;
        MUINT32 min_exp_line;
        MUINT32 min_exp_step;
        MUINT32 fine_integ_line;
        MUINT32 max_gain;
        MUINT32 min_gain;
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
        char sensor_name[256];
        NSCam::IHalSensor* pHalSensor;
        MBOOL is_4cell;
        MBOOL hdr_support;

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
    MUINT32 sensor_idx;
    MUINT32 width;
    MUINT32 height;
    MUINT32 stride;
    MUINT32 dump_num;
    MUINT32 scenario;
    MUINT32 pixelformate;
    MUINT32 pipeId;
    MUINT32 pipe_sensorid;
    MBOOL first_round;
    char *dumpPath;
    char *sensorInfo_name;

    sal_config():
        sensor_idx(0),
        width(0),
        height(0),
        stride(0),
        dump_num(0),
        scenario(0),
        pixelformate(0),
        dumpPath(NULL),
        pipeId(0),
        first_round(MTRUE),
        pipe_sensorid(IMGSENSOR_SENSOR_IDX::IMGSENSOR_SENSOR_IDX_MAIN),
        sensorInfo_name(NULL) {}
};

struct drl_test_cfg{
    MUINT32 start_val;
    MUINT32 end_val;
    MUINT32 step_size;
    MUINT32 drl_fix_value;
    MUINT32 drl_exp_num;
    MUINT32 drl_test_case;
    MUINT32 totoal_test_point;
    MBOOL first_round;
    MBOOL trial_run;
};
typedef MBOOL (*fcell_remoasic_adaptor)(void);
typedef MBOOL (*drl_case_enq_ops)(MUINT32);
typedef MBOOL (*drl_case_init)(MUINT32, MUINT32, drl_test_cfg);
typedef MBOOL (*drl_case_deq_ops)(MUINT32, MVOID*,
                    const sal_config&, EXP_MODE);
typedef MBOOL (*drl_case_evaluator)(mean_list_struct*, MUINT32, MUINT32);


struct drl_test {
    drl_case_init init;
    drl_case_deq_ops deq_ops;
    drl_case_enq_ops enq_ops;
    drl_case_evaluator eval;
    drl_test_cfg test_cfg;
};

MBOOL run_drl(MUINT32 sensor_dev,
              MUINT32 scenario,
              struct drl_test& test_instance,
              mean_list_struct& user_mean_list);

MBOOL dump_pure_raw(const sal_config& config,
                     drl_case_deq_ops deq_ops,
                     drl_case_enq_ops enq_ops);

MBOOL dump_pure_raw_2exp(const sal_config& config,
                     drl_case_deq_ops deq_ops,
                     drl_case_enq_ops enq_ops);

MBOOL dump_pure_raw_3exp(const sal_config& config,
                     drl_case_deq_ops deq_ops,
                     drl_case_enq_ops enq_ops);

static bool saveToFile(char const* const fname,
                   uint8_t* const buf,
                   uint32_t const size);

static MBOOL onDumpBuffer(void* vaddr,
                          char* filename,
                          const MUINT32 buf_size);

static MBOOL manual_cfg_mapping(const std::vector<manual_cfg>& config_list);

static MBOOL parse_config_file(const char* filename,
                        std::vector<manual_cfg>& config_list,
                        char (&dumpath)[256]);

static MBOOL dump_captured_info(char* dumppath,
                                char* img_dumppath);

MBOOL bayer_order_mapping(const MUINT32 bayerOrder,
                          const MUINT32 bitDepth,
                          MUINT32& pixelformate);

MBOOL sensor_id_mapping(const MUINT32 input_sensor_id,
                        MUINT32& sal_sensor_id);

MBOOL manual_setting_dump(char* config_file_name,
                          MUINT32 sensorDev,
                          MUINT32 scenario);
// DRL test function
MBOOL gain_linearity_init(MUINT32 sensor_dev,
                          MUINT32 scenario,
                          const drl_test_cfg test_cfg);

MBOOL gain_table_linearity_init(MUINT32 sensor_dev,
                                MUINT32 scenario,
                                const drl_test_cfg test_cfg);

MBOOL exp_linearity_init(MUINT32 sensor_dev,
                         MUINT32 scenario,
                         const drl_test_cfg test_cfg);

MBOOL pure_raw_dump_init(MUINT32 sensor_dev,
                         MUINT32 scenario,
                         const drl_test_cfg test_cfg);

MBOOL long_exp_linearity_init(MUINT32 sensor_dev,
                              MUINT32 scenario,
                              const drl_test_cfg test_cfg);

MBOOL brightness_align_init(MUINT32 sensor_dev,
                            MUINT32 scenario,
                            const drl_test_cfg test_cfg);

MBOOL bining_ratio_init(MUINT32 sensor_dev,
                         MUINT32 scenario,
                         const drl_test_cfg test_cfg);

MBOOL flicker_init(MUINT32 sensor_dev,
                   MUINT32 scenario,
                   const drl_test_cfg test_cfg);

MBOOL perframe_ctl_init(MUINT32 sensor_dev,
                         MUINT32 scenario,
                         const drl_test_cfg test_cfg);

MBOOL flicker_enq(MUINT32 frame_id);

MBOOL linearity_deq(MUINT32 frame_idx,
                    MVOID *const addr,
                    const sal_config& config,
                    EXP_MODE exp_num);

MBOOL manual_setting_dump_deq_ops(MUINT32 frame_idx,
                                  MVOID *addr,
                                  const sal_config& config,
                                  EXP_MODE exp_num);

MBOOL gain_linearity_eval(mean_list_struct* mean_list,
                          MUINT32 const exp_tpye,
                          MUINT32 const drl_test_case);

MBOOL exp_linearity_eval(mean_list_struct* mean_list,
                         MUINT32 const exp_tpye,
                         MUINT32 const drl_test_case);

MBOOL IQ_linearity_eval(mean_list_struct* mean_list,
                        MUINT32 const exp_tpye,
                        MUINT32 const drl_test_case);

MBOOL IQ_bining_type_eval(mean_list_struct* mean_list,
                          MUINT32 const exp_tpye,
                          MUINT32 const drl_test_case);

MBOOL IQ_bining_type_based_eval(mean_list_struct* mean_list,
                                MUINT32 const exp_tpye,
                                MUINT32 const drl_test_case);

MBOOL mean_stable_eval(mean_list_struct* mean_list,
                        MUINT32 const exp_tpye,
                        MUINT32 const drl_test_case);

static MBOOL cal_binning_ratio_base(mean_list_struct* mean_list);

static MBOOL check_bining_ratio(mean_list_struct* mean_list);

static MBOOL check_IQ_linearity(mean_list_struct* mean_list);


MBOOL query_sensor_info(MUINT32 sensor_dev,
                        MUINT32 scenario);

FILE *file_create(const char* path,
                  const char* file_name,
                  const char* mode);

MUINT file_close(const char* file_name,
                FILE *file);

MBOOL target_min_bining_tpye_scenario(MUINT32 sensor_dev,
                                      MUINT32& based_scen);

MBOOL max_shutter_writer(MUINT32 scenario);

MBOOL max_shutter_parser(MUINT32 scenario,
                         sensor_cfg& config);

static MVOID check_shutter_setting(MUINT32 exp_input,
                                   MUINT32 exp_type,
                                   MUINT32 exp_min_line,
                                   MUINT32 exp_step_size,
                                   MUINT32 line_time,
                                   MUINT32& exp_line_output,
                                   MUINT32& exp_us_output);
static int seninf_init(void);

MBOOL dump_sensor_info(FILE *cam_info);

MBOOL get_Stagger_Capacity(MUINT32 sendev,
                           MUINT32 scenario,
                           std::vector<stagger_info> &capacity);

// img coputing function
MBOOL cal_raw_means(const MUINT32 test_case,
                    mean_list_struct& mean_list,
                    MUINT32 pack_en,
                    const char* type);

static MBOOL get_roi_means(MUINT16 *buffer,
                           MUINT16 RAW_size_w,
                           MUINT16 RAW_size_h,
                           MUINT16 roi_x_pos,
                           MUINT16 roi_y_pos,
                           MUINT16 roi_w,
                           MUINT16 roi_h,
                           MUINT16 const BayerOrder,
                           mean_list_struct& mean_list);

static MUINT32 is_close(MINT32 mean_value,
                        MINT32 level_value,
                        MDOUBLE _rtol);

static MBOOL check_piexl_increase(mean_list_struct const *mean_list);

static MBOOL check_drl_linearity(mean_list_struct *mean_list,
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

static MBOOL dump_CSV(FILE *file,
                      MUINT32 scenario,
                      MUINT32 drl_Test_Item,
                      mean_list_struct& mean_list,
                      MUINT32 max_exp_mum,
                      const char* portName,
                      MUINT32 test_type = IQ);

static MBOOL find_from_gain_table(MDOUBLE& gain);

MBOOL sal_sensor_dev_mapping(const MUINT32 senDev, sal_config& salCfg);

void initial_dump_folder(void);

MBOOL dump_camera_scen_info(void);

// IQ linearity separator
MBOOL se_linear_separator(mean_list_struct const & mean_list,
                          drl_test_cfg& test_stamp,
                          MUINT32 test_type,
                          MUINT32& acc_point,
                          MUINT32 exp_num = 1,
                          MBOOL const region_num = 0);

MBOOL ne_linear_separator(mean_list_struct const & mean_list,
                         std::vector<drl_test_cfg> &test_stamp,
                         MUINT32 test_type,
                         MUINT32 Exp_num = 1);

MBOOL find_min_valid_linearity_point(mean_list_struct const & mean_list);

MBOOL gain_linear_separator(mean_list_struct const & mean_list,
                           std::vector<drl_test_cfg> &test_stamp,
                           MUINT32 test_type);

MBOOL gain_table_linear_separator(mean_list_struct const & mean_list,
                                 std::vector<drl_test_cfg> &test_stamp);

MBOOL exp_setting_checker(MDOUBLE& input_exp_us, MUINT64& input_exp_line);

MBOOL sentest_v2(int argc, char** argv);
MBOOL sentest_v2_extention(int argc, char** argv);
MBOOL sentest_v2_debug(int argc, char** argv);

static MBOOL _mkdir_p(const char *dumppath);

extern void test_CID(int sensor_fd,
                     bool use_get_ext_ctrl);

extern int streamon(int sensor_idx, int en);
extern FILE *report;
extern FILE *log_file;
extern FILE *csv_file;
#endif  // HW_SENSOR_TEST_SENTEST_LEGACY_DRL_SENSOR_TEST_H_
