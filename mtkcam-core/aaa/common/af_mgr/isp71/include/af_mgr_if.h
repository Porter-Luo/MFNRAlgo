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
/* MediaTek Inc. (C) 2020. All rights reserved.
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
#ifndef AAA_COMMON_AF_MGR_ISP71_INCLUDE_AF_MGR_IF_H_
#define AAA_COMMON_AF_MGR_ISP71_INCLUDE_AF_MGR_IF_H_

#include <stdint.h>

#include <af_param.h>

#include <vector>

// #include "mtkcam-core/aaa/common/include/aaa_mgr_public_if.h"
// #include "camsys/mtk_cam_metabuf.h"
#include "mtkcam-core/aaa/common/include/aaa_mgr_common_if.h"

// in af_define.h
#define DBG_MSG_BUF_SZ 1024  // byte

#define DEBUG_LEVEL_DEFAULT 0     // defautl log
#define DEBUG_LEVEL_FLOW 1        // + per frame log (essential flow)
#define DEBUG_LEVEL_VERBOSE 2     // + verbose log (all flow)
#define DEBUG_LEVEL_STT 3         // + statistic data
#define DEBUG_LEVEL_USERLOAD 999  // + user load only ; very limited usage !!!

#define LEVEL_FLOW \
  ((m_i4DgbLogLv >= DEBUG_LEVEL_FLOW) || (m_i4DgbOneLineLv >= 2))
#define LEVEL_VERBOSE (m_i4DgbLogLv >= DEBUG_LEVEL_VERBOSE)
#define LEVEL_STT (m_i4DgbLogLv >= DEBUG_LEVEL_STT)
#define LEVEL_USERLOAD (m_i4DgbLogLv >= DEBUG_LEVEL_USERLOAD)
#define LEVEL_CAT (m_i4CatLogEnable >= 1)

// #define FUNC_START_DEV(X)  CAM_LOGD_IF(X, "%s Dev(%d) +", __FUNCTION__,
// m_i4CurrSensorDev); #define FUNC_END_DEV(X)    CAM_LOGD_IF(X, "%s, Dev(%d)
// -",
// __FUNCTION__, m_i4CurrSensorDev);

// #define FUNC_START(X)   CAM_LOGD_IF(X, "%s +", __FUNCTION__);
// #define FUNC_END(X)     CAM_LOGD_IF(X, "%s -", __FUNCTION__);

typedef enum {
  AFCtrl_Init,
  AFCtrl_Config,
  AFCtrl_Start,
  AFCtrl_SetParam,
  AFCtrl_DoCalculation,
  AFCtrl_GetResult,
  AFCtrl_AfSync,
  AFCtrl_Stop,
  AFCtrl_Uninit,
} eAFCtrl;

typedef enum {
  AfCommand_Idle = 0,
  AfCommand_Start,
  AfCommand_Cancel,
} eAFControl;
// in af_define.h
struct AFUtilFuncPtr {
  int32_t (*PropertyGet)(const char* key, int32_t value);
  int32_t (*PropertySet)(const char* key, const char* value);
  void (*LogOut)(int32_t level, const char* tag, const char* str);
};

#define MAX_AF_FOCUS_AREAS 9
struct mgr_area_t {
  uint32_t left;
  uint32_t right;
  uint32_t top;
  uint32_t bottom;
};
typedef struct mgr_focus_area_t {
  mgr_area_t areas[MAX_AF_FOCUS_AREAS];
  uint32_t count;
} MGR_FOCUS_AREA_T;

typedef enum {
  AF_SUBJECT_SRC_DEFAULT = 0,
  AF_SUBJECT_SRC_OT_MTK,    // Object detect from MTK OT
  AF_SUBJECT_SRC_OT_3RD,    // Object detect from 3rd OT (customer used)
  AF_SUBJECT_SRC_FG_MDPD,   // DepthMap foreground from Multi-depth PD
  AF_SUBJECT_SRC_FG_BOKEH,  // DepthMap foreground from Bokeh
} AF_SUBJECT_SRC_ENUM;

//--- Subject info ---//
typedef enum {
  AF_OB_TYPE_DEFAULT = 0,
  AF_OB_TYPE_PORTRAIT,
  AF_OB_TYPE_PET,
  // TBD
} AF_OBJECT_TYPE_ENUM;

typedef enum {
  AF_OB_EXT_DEFAULT = 0,  // default no extend(ex: all type except Face)
  AF_OB_EXT_LEFT,         // extend left      (ex: Face @ 45 < rip < 135)
  AF_OB_EXT_TOP,     // extend top       (ex: Face @ 135 < rip || rip < -135)
  AF_OB_EXT_RIGHT,   // extend right     (ex: Face @ -135 < rip < -45)
  AF_OB_EXT_BOTTOM,  // extend bottom    (ex: Face @ -45 < rip < 45)
} AF_OBJECT_EXTEND_ENUM;

typedef enum {
  AF_OB_SPEED_DEFAULT = 0,  // default as neutral
  AF_OB_SPEED_1,            // slow             (ex: Baby/Flower)
  AF_OB_SPEED_2,            // neutral          (ex: Face/Portrait/Other)
  AF_OB_SPEED_3,            // fast             (ex: Pet)
} AF_OBJECT_SPEED_ENUM;

typedef enum {
  AF_OB_DIST_DEFAULT = 0,  // default as neutral
  AF_OB_DIST_1,            // near             (ex: Baby/Flower)
  AF_OB_DIST_2,            // neutral          (ex: Face/Pet/Other)
  AF_OB_DIST_3,            // far              (ex: Portrait/Landscape)
} AF_OBJECT_DISTANCE_ENUM;

struct AF_SubJectInfo_T {
  bool detected;     // subject detected
  int32_t left;      // subject coordinate in tg
  int32_t top;       // subject coordinate in tg
  int32_t right;     // subject coordinate in tg
  int32_t bottom;    // subject coordinate in tg
  float confidence;  // subject roi conf. (range: 0 ~ 1)

  AF_SUBJECT_SRC_ENUM src_module;

  // property from Object-based OT source
  AF_OBJECT_TYPE_ENUM ob_type;
  AF_OBJECT_EXTEND_ENUM ob_extend;
  AF_OBJECT_SPEED_ENUM ob_speed;
  AF_OBJECT_DISTANCE_ENUM ob_distance;

  // property from Depth-based FG source
  int32_t dp_position;     // (range: AF dac)
  int32_t dp_confidence;   // (range: 0 ~ 100)
  uint32_t dp_mapinfo[8];  // map ptr
  uint32_t dp_mapsize;     // map size
  uint32_t dp_map_w;       // map width
  uint32_t dp_map_h;       // map height
  int32_t dp_map_left;     // map coordinate in tg
  int32_t dp_map_right;    // map coordinate in tg
  int32_t dp_map_top;      // map coordinate in tg
  int32_t dp_map_bottom;   // map coordinate in tg

  AF_SubJectInfo_T()
      : detected(false),
        left(0),
        top(0),
        right(0),
        bottom(0),
        confidence(0.0),
        src_module(AF_SUBJECT_SRC_DEFAULT),
        ob_type(AF_OB_TYPE_DEFAULT),
        ob_extend(AF_OB_EXT_DEFAULT),
        ob_speed(AF_OB_SPEED_DEFAULT),
        ob_distance(AF_OB_DIST_DEFAULT),
        dp_position(0),
        dp_confidence(0),
        dp_mapsize(0),
        dp_map_w(0),
        dp_map_h(0),
        dp_map_left(0),
        dp_map_right(0),
        dp_map_top(0),
        dp_map_bottom(0) {}
};
typedef struct ISPAEInfo_t {
  int32_t FrameNum;
  bool isAEStable;
  bool isAEScenarioChange;
  bool isAiShutConstrained;
  uint32_t afeGain;
  uint32_t ispGain;
  uint32_t exposuretime;
  uint32_t realISOValue;
  uint32_t aeCWValue;
  int32_t lightValue_x10;  // sceneLV
  uint32_t aeBlockV[25];
  int32_t isLVChangeTooMuch;
  uint32_t aeEvCurrValue;
  int32_t aeEvTargetDiff;    // check AE target diff ; from deltaIndex
  int32_t isAENeedConverge;  // check if AE will converge
  int32_t i4AEState;
  ISPAEInfo_t()
      : FrameNum(-1),
        isAEStable(0),
        isAEScenarioChange(0),
        isAiShutConstrained(0),
        afeGain(0),
        ispGain(0),
        exposuretime(0),
        realISOValue(0),
        aeCWValue(0),
        lightValue_x10(0),
        aeBlockV(),
        isLVChangeTooMuch(0),
        aeEvCurrValue(0),
        aeEvTargetDiff(0),
        isAENeedConverge(0),
        i4AEState(0) {}
} ISPAEInfo_T;
typedef struct {
  uint32_t u4FieldID;
  uint32_t u4FieldValue;
} AF_AAA_DEBUG_TAG_T;

#define AAA_DEBUG_AF_MODULE_ID 0x6002
#define AAATAG(module_id, tag, line_keep)                                 \
  ((MINT32)((MUINT32)(0x00000000) | (MUINT32)((module_id & 0xff) << 24) | \
            (MUINT32)((line_keep & 0x01) << 23) | (MUINT32)(tag & 0xffff)))

//=================================================================================================
//
typedef struct af_init_info {  // hw_init_data;
  int32_t sensor_dev;
  const char* db_path;
} af_init_info_t;
//
typedef struct af_config_info {  // sw_confg_data;
  int32_t vcm_is_support_af;
  int32_t ozoom_is_support_af;

  // sensor
  uint32_t pixel_clk;  // m_ptrIHalSensor->sendCommand( m_i4CurrSensorDev,
                      // SENSOR_CMD_GET_PIXEL_CLOCK_FREQ, (MINTPTR)&PixelClk, 0,
                      // 0); // (Hz)
  uint32_t pixel_in_line;  // m_ptrIHalSensor->sendCommand( m_i4CurrSensorDev,
                          // SENSOR_CMD_GET_FRAME_SYNC_PIXEL_LINE_NUM,
                          // (MINTPTR)&FrameSyncPixelLineNum, 0, 0); // (Pixel)
  uint32_t sensor_rolling_shutter;
  // isp info
  int32_t tg_size_w;  // ENPipeCmd_GET_TG_OUT_SIZE
  int32_t tg_size_h;
  int32_t bin_size_w;  // ENPipeCmd_GET_BIN_INFO
  int32_t bin_size_h;

  // tuning param by nvram idx
  int32_t nvram_idx;
  // tuning param by db key
  int32_t db_key_sensor_id;  // rSensorStaticInfo.sensorDevID
  int32_t db_key_action;
  int32_t db_key_project;
  int32_t db_key_sensor_mode;
  int32_t db_key_custom_00;
  int32_t db_key_app;

  // aov mode
  int32_t is_aov_mode;  // aov mode for disable AF

  int32_t db_key_cam_module;
} af_config_info_t;
//
typedef struct af_start_info {  // sw_start_data
  // otp
  int32_t otp_inf_pos;   // GetCamCalData.Single2A.S2aAf[0]
  int32_t otp_mac_pos;   // GetCamCalData.Single2A.S2aAf[1]
  int32_t otp_50cm_pos;  // GetCamCalData.Single2A.S2aAf[3]
  int32_t otp_mid_pos;   // GetCamCalData.Single2A.S2aAF_t.XXX
  int32_t otp_inf_distance;
  int32_t otp_mac_distance;
  int32_t otp_inf_temperature;
  int32_t otp_mac_temperature;
  int32_t otp_mid_temperature;
  int32_t otp_posture_inf_pos;
  int32_t otp_posture_mac_pos;
  int32_t otp_posture_inf_temperature;  // removed at OTP
  int32_t otp_posture_mac_temperature;  // removed at OTP
  int32_t otp_dac_bitdepth;
  uint8_t otp_ozoom_cali_num;
  uint8_t otp_ozoom_cali_data[ZOOM_OTP_BUFF_LEN];
} af_start_info_t;
//
typedef struct af_input_info {
  // notify
  int32_t is_notify_timeout;
  int32_t is_notify_abort;

  // tuning param by nvram idx
  int32_t nvram_idx;
  // tuning param by db key
  int32_t db_key_sensor_id;  // rSensorStaticInfo.sensorDevID
  int32_t db_key_action;
  int32_t db_key_project;
  int32_t db_key_sensor_mode;
  int32_t db_key_custom_00;
  int32_t db_key_app;

  int32_t syncaf_is_low_fps;

  // fast switch info
  int32_t is_seamless_flag;
  int32_t sensor_mode;
  int32_t tg_width;
  int32_t tg_height;

  int32_t db_key_cam_module;
} af_input_info_t;
//
typedef struct af_calc_info {
  // AFCommand_T calc_command
  uint32_t cmd_request_num;
  uint32_t cmd_af_mode;
  eAFControl cmd_autofocus;
  eAFControl cmd_precapture;
  uint32_t cmd_trigger_af;
  uint32_t cmd_pause_af;
  uint32_t cmd_flash_af;
  uint32_t cmd_manual_af_pos;
  float cmd_focus_distance;
  int32_t cmd_zoom_target_factor;
  int32_t cmd_zoom_stop_request;
  //
  MGR_FOCUS_AREA_T cmd_af_regions;
  int32_t cmd_crop_region_x;
  int32_t cmd_crop_region_y;
  int32_t cmd_crop_region_w;
  int32_t cmd_crop_region_h;

  // AFInputData_T data
  uint32_t afo_statistic_num;
  uint32_t afo_config_num;
  uint32_t afo_config_latency;
  uint64_t afo_sof_timestamp;
  uint32_t afo_blk_xnum;
  uint32_t afo_blk_ynum;
  uint32_t afo_qbin_enabled;
  const void* afo_addr;

  // CAMSYSInfo_T camsysInfo
  int32_t sys_is_flash_frame;       // 0 or 1
  int32_t sys_is_capture_intent;    // 0 or 1
  int32_t sys_max_fps_x1000;        // fps from statistics ; AP request
  int32_t sys_do_subsample;         // is mgr do subsample
  int32_t sys_is_mstream_hdr_mode;  // hdr mode is mstream
  int32_t sys_is_hdr_se_frame;      // 0 or 1
  int32_t sys_is_stagger_hdr_mode;  // hdr mode is stagger
  int32_t sys_ae_valid_exp;         // for stagger ae exp num
  int32_t sys_sensor_temperature;   // SENSOR_CMD_GET_TEMPERATURE_VALUE
  // GMVInfo_T     gmvInfo;
  int32_t gmv_x;
  int32_t gmv_y;
  int32_t gmv_conf_x;
  int32_t gmv_conf_y;
  int32_t gmv_max;

  // ai3a_output_info
  int32_t awb_sensor_dev;
  uint32_t awb_magicnum_sa;
  uint32_t awb_orientation;
  int32_t awb_buf_size;
  void* awb_buf_addr;

  int32_t aiseg_enable_status;
  int32_t aiseg_request_id;
  int32_t aiseg_buffer_width;
  int32_t aiseg_buffer_height;
  int32_t aiseg_buffer_size;
  int32_t aiseg_semantic_class;
  int32_t aiseg_person_class;
  int32_t aiseg_coordinate_x;
  int32_t aiseg_coordinate_y;
  int32_t aiseg_coordinate_width;
  int32_t aiseg_coordinate_height;
  const void* aiseg_semantic_addr;
  const void* aiseg_person_addr;

  // ae_output_info
  // const void* ae_out_vec;
  ISPAEInfo_T ispAeInfo;

  // afassist_output_info
  const void* afassist_out_vec;

  // lens info                    // m_pMcuDrv->getMCUInfo(&rMotorInfo);
  int32_t vcm_current_pos;     //   = (MINT32)rMotorInfo.u4CurrentPosition;
  int64_t vcm_move_timestamp;  // m_pMcuDrv->getMCUInfo(&rMotorInfo);
  int32_t ozm_focus_status;
  int32_t ozm_focus_cur_pos;
  int32_t ozm_focus_inf_pos;
  int32_t ozm_focus_mac_pos;
  int32_t ozm_zoom_cur_pos;
  int32_t ozm_zoom_status;
  int64_t ozm_move_timestamp;

  // subject info (from OT, MD, Bokeh...)
  AF_SubJectInfo_T sbj_info;
  int32_t sbj_is_valid;

  // fd info                      // from AfMgr::setOTFDInfo()
  int32_t fd_is_valid;        /*!< Face detection result valid*/
  int32_t fd_number_of_faces; /*!< Face  detection count. */
  af_Area fd_rect;            /*!< For face area info (X,Y,W,H). */
  int32_t fd_id;              /*!< Reserved */
  int32_t fd_type;            /*!< 0:GFD, 1:LFD, 2:OT. */
  int32_t fd_motion[2];       /*!< Reserved */
  int32_t fd_fld_leye[4];     /*!< Landmark info */
  int32_t fd_fld_reye[4];     /*!< Landmark info */
  int32_t fd_fld_mouth[4];    /*!< Landmark info */
  int32_t fd_fld_nose[2];     /*!< Landmark info */
  int32_t fd_fld_cv;          /*!< Face confidence info. */
  int32_t fd_fld_rop;         /*!< Face ROP info. */
  int32_t fd_fld_rip;         /*!< Face RIP info. */
  int32_t fd_visible_percent; /* face percentage in preview FOV: 0~100 */

  // g/gyro info              // from mpSensorProvider->enableSensor,
  // mpSensorProvider->getLatestSensorData
  int32_t gyro_valid;
  uint64_t gyro_time_stamp;
  float gyro_value[3];
  int32_t acce_valid;
  uint64_t acce_time_stamp;
  float acce_value[3];
} af_calc_info_t;
//
typedef struct af_stop_info {  // sw_stop_data
} af_stop_info_t;
//
typedef struct af_uninit_info {  // hw_uninit_data
} af_uninit_info_t;

/**
 * @brief AF manager interface
 */
class IAfMgr {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //    Ctor/Dtor.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  IAfMgr(IAfMgr const&);             // Copy constructor is disallowed.
  IAfMgr& operator=(IAfMgr const&);  // Copy-assignment operator is disallowed.

 public:
  IAfMgr() {}
  virtual ~IAfMgr() {}

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //    Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

 public:
  static IAfMgr& GetInstance(int32_t sensor_idx);
  // =====Init=====//
  virtual int32_t Init(const af_init_info_t& p_init_info,
                       const AFUtilFuncPtr& func_ptr);  // HW-related begin
  virtual int32_t Config(
      const af_config_info_t& p_config_info);  // SW-related begin
  virtual int32_t Start(const af_start_info_t& p_start_info);  // Thread begin
  // =====Per-frame=====//
  virtual int32_t SetParam(const af_input_info_t& p_input_info);     //
  virtual int32_t DoCalculation(const af_calc_info_t& p_calc_info);  //
  virtual int32_t GetResult(std::vector<uint8_t>* const output);     //
  virtual int32_t AfSync(int32_t flag,
                         int32_t pos,
                         af_SyncInfo& p_sync_info);  //
  // =====Uninit=====//
  virtual int32_t Stop(
      const af_stop_info_t& p_stop_info);  // Thread, SW-related end
  virtual int32_t Uninit(
      const af_uninit_info_t& p_uninit_info);  // HW-related end
  virtual int32_t SendAFCtrl(eAFCtrl ctrl_enum,
                             void* ctrl_in,
                             int size_in,
                             void* ctrl_out,
                             int size_out);
};

typedef struct af_Unit {
  int type;
  void* data;
  int size;
} af_Unit;

typedef struct af_Group {
  int number;
  af_Unit* units;
} af_Group;

//};    //    namespace NS3Av3
#endif  // AAA_COMMON_AF_MGR_ISP71_INCLUDE_AF_MGR_IF_H_
