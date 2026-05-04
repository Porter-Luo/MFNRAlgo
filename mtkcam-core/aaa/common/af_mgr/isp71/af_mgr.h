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
/**
 * @file af_mgr.h
 * @brief AF manager, do focusing for raw sensor.
 */
#ifndef AAA_COMMON_AF_MGR_ISP71_AF_MGR_H_
#define AAA_COMMON_AF_MGR_ISP71_AF_MGR_H_

#include <af_cxu/af_cxu_if.h>
#include <af_mgr_if.h>
#include <af_param.h>

#include <deque>
#include <mutex>
#include <queue>
#include <vector>

// #include "mtkcam-interfaces/utils/debug/Properties.h"
// #include "mtkcam-interfaces/utils/std/ULog.h"

//=== LOG SYSTEM ===
// CAM_ULOG_DECLARE_MODULE_ID(MOD_3A_FRAMEWORK);

// #define AFMGR_LOGI(fmt, arg...) \
//  CAM_ULOGMI("[%d][MGR] " fmt, m_i4CurrSensorIdx, ##arg)
#define AFMGR_LOGI(fmt, arg...)                                  \
  {                                                              \
    int len = 0;                                                 \
    len = snprintf(mgr_log_str, sizeof(mgr_log_str), fmt, ##arg);\
    if (mgr_m_util_list.LogOut != nullptr && len >= 0) {         \
      mgr_m_util_list.LogOut(1, LOG_TAG, mgr_log_str);           \
  }}

// #define AFMGR_LOGD(fmt, arg...) \
//  CAM_ULOGMD("[%d][MGR] " fmt, m_i4CurrSensorIdx, ##arg)
#define AFMGR_LOGD(fmt, arg...)                                  \
  {                                                              \
    int len = 0;                                                 \
    len = snprintf(mgr_log_str, sizeof(mgr_log_str), fmt, ##arg);\
    if (mgr_m_util_list.LogOut != nullptr && len >= 0) {         \
      mgr_m_util_list.LogOut(0, LOG_TAG, mgr_log_str);           \
  }}

// #define AFMGR_LOGW(fmt, arg...) \
//  CAM_ULOGMW("[%d][MGR] " fmt, m_i4CurrSensorIdx, ##arg)
#define AFMGR_LOGW(fmt, arg...)                                  \
  {                                                              \
    int len = 0;                                                 \
    len = snprintf(mgr_log_str, sizeof(mgr_log_str), fmt, ##arg);\
    if (mgr_m_util_list.LogOut != nullptr && len >= 0) {         \
      mgr_m_util_list.LogOut(2, LOG_TAG, mgr_log_str);           \
  }}

// #define AFMGR_LOGE(fmt, arg...) \
//  CAM_ULOGME("[%d][MGR] " fmt, m_i4CurrSensorIdx, ##arg)
#define AFMGR_LOGE(fmt, arg...)                                  \
  {                                                              \
    int len = 0;                                                 \
    len = snprintf(mgr_log_str, sizeof(mgr_log_str), fmt, ##arg);\
    if (mgr_m_util_list.LogOut != nullptr && len >= 0) {         \
      mgr_m_util_list.LogOut(3, LOG_TAG, mgr_log_str);           \
  }}

#define AFMGR_LOGD_IF(cond, ...) \
  do {                           \
    if ((cond)) {                \
      AFMGR_LOGD(__VA_ARGS__);   \
    }                            \
  } while (0)
// #define AFALG_LOGD(fmt, arg...) \
//   CAM_ULOGMD("[%d][ALG] " fmt, m_i4CurrSensorIdx, ##arg)

// #define AFALG_LOGD(fmt, arg...) CAM_ULOGMD(fmt, ##arg)
// #define AFALG_LOGI(fmt, arg...) CAM_ULOGMI(fmt, ##arg)

#define PROPERTY_GET(STR, VAL)                 \
  ((mgr_m_util_list.PropertyGet != nullptr)    \
       ? mgr_m_util_list.PropertyGet(STR, VAL) \
       : 0)
#define PROPERTY_SET(STR, VAL)                 \
  ((mgr_m_util_list.PropertySet != nullptr)    \
       ? mgr_m_util_list.PropertySet(STR, VAL) \
       : 0)

//=== LOG SYSTEM ===

typedef int32_t MRESULT;
typedef void MVOID;
#define S_AF_OK (0)
#define S_3A_OK (0)
#define E_3A_ERR (-1)

#define AF_START_MAGIC_NUMBER 4

// if AP WOULD NOT show FDROI automatically while detecting faces, set this
// macro to 1
#define AP_NOT_SHOW_FDROI_AUTO 0

//--- define AF EXIF size for af_mgr only ---
#define MGR_EXIF_SIZE (3 + 31)
#define MGR_CAPTURE_EXIF_SIZE 40

//
// LaunchCamTrigger
#define AESTABLE_TIMEOUT 0
#define VALIDPD_TIMEOUT 0

// define command interface is called by host or af_mgr internally.
#define AF_MGR_CALLER 0
#define AF_CMD_CALLER 1
#define AF_SYNC_CALLER 2

#define SENSOR_ACCE_POLLING_MS 20
#define SENSOR_GYRO_POLLING_MS 20
#define SENSOR_ACCE_SCALE 100
#define SENSOR_GYRO_SCALE 100

#define AF_PROC_BASE_FPS (30)

// From:nvbuf_util.h
#define AF_CAM_SCENARIO_NUM_2 (10)

// temp struct
// AFMGRCHECK: to remove
// TEMP copy from af_assist_param.h
typedef enum {
  eAF_ROI_TYPE_NONE = 0, /*!< None ROI */
  eAF_ROI_TYPE_AP,       /*!< AP ROI */
  eAF_ROI_TYPE_OT,       /*!< Object tracking ROI */
  eAF_ROI_TYPE_FD,       /*!< Face detection ROI */
  eAF_ROI_TYPE_CENTER,   /*!< Center ROI */
  eAF_ROI_TYPE_CUS1,     /*!< Customization ROI 1 */
  eAF_ROI_TYPE_CUS2,     /*!< Customization ROI 2 */
  eAF_ROI_TYPE_CUS3,     /*!< Customization ROI 3 */
  eAF_ROI_TYPE_CUS4,     /*!< Customization ROI 4 */
  eAF_ROI_TYPE_CUS5,     /*!< Customization ROI 5 */
  eAF_ROI_TYPE_CUS6,     /*!< Customization ROI 6 */
  eAF_ROI_TYPE_CUS7,     /*!< Customization ROI 7 */
  eAF_ROI_TYPE_CUS8,     /*!< Customization ROI 8 */
  eAF_ROI_TYPE_DEFAULT,  /*!< default ROI (no used) */
} eAF_ROI_TYPE_T;

enum E_DAF_MODE {
  E_DAF_OFF = 0,
  E_DAF_RUN_STEREO = 1,      /* run stereo hal */
  E_DAF_RUN_DEPTH_ENGINE = 2 /* run depth engine */
};

// max frames to queue DAF information
#define DAF_TBL_QLEN 32
#define DIST_TBL_QLEN 16
typedef struct DAF_VEC_STRUCT_t {
  MUINT32 frm_mun;
  MINT32 af_mode;
  MINT32 af_roi_sel;
  // MUINT8 is_learning;
  // MUINT8 is_querying;
  // MUINT8 af_valid;
  MUINT8 is_af_stable;
  MUINT16 af_dac_pos;
  // MUINT16 af_dac_index;
  // MUINT16 af_confidence;
  MUINT16 af_win_start_x;
  MUINT16 af_win_start_y;
  MUINT16 af_win_end_x;
  MUINT16 af_win_end_y;
  // MUINT16 daf_dac_index;
  // MUINT16 daf_confidence;
  // MUINT16 daf_distance;
  MUINT16 thermal_lens_pos;
  MUINT16 posture_dac;
  MINT32 is_scene_stable;
} DAF_VEC_STRUCT;

typedef struct {
  MUINT8 is_daf_run;
  // MUINT32 is_query_happen;
  // MUINT32 curr_p1_frm_num;
  // MUINT32 curr_p2_frm_num;
  MUINT16 af_dac_min;
  MUINT16 af_dac_max;
  MUINT16 af_dac_inf;
  MUINT16 af_dac_marco;
  MUINT16 af_distance_inf;
  MUINT16 af_distance_marco;
  // MUINT16 af_dac_start;
  // MUINT32 dac[DIST_TBL_QLEN];
  // MUINT32 dist[DIST_TBL_QLEN];

  DAF_VEC_STRUCT daf_vec[DAF_TBL_QLEN];
} DAF_TBL_STRUCT;

typedef struct FSC_DAC_INIT_INFO_t {
  MINT32 macro_To_Inf_Ratio;
  MINT32 dac_Inf;
  MINT32 dac_Macro;
  MINT32 damping_Time;
  MINT32 readout_Time_us;
  MINT32 init_DAC;
  MINT32 af_Table_Start;
  MINT32 af_Table_End;
  FSC_DAC_INIT_INFO_t() {
    macro_To_Inf_Ratio = 0;
    dac_Inf = 0;
    dac_Macro = 0;
    damping_Time = 0;
    readout_Time_us = 0;
    init_DAC = 0;
    af_Table_Start = 0;
    af_Table_End = 0;
  }
} FSC_DAC_INIT_INFO_T;

typedef struct FSC_DAC_INFO_t {
  MINT32 DAC_From;
  MINT32 DAC_To;
  MINT32 Percent;
  FSC_DAC_INFO_t() {
    DAC_From = 0;
    DAC_To = 0;
    Percent = 0;
  }
} FSC_DAC_INFO_T;

typedef struct FSC_FRM_INFO_t {
  MINT32 SttNum;
  MINT32 SetCount;  // 0~2
  FSC_DAC_INFO_T DACInfo[2];
  FSC_FRM_INFO_t() {
    SttNum = 0;
    SetCount = 0;
  }
  FSC_FRM_INFO_t& operator=(const FSC_FRM_INFO_t& in) {
    SttNum = in.SttNum;
    SetCount = in.SetCount;
    memcpy(DACInfo, in.DACInfo, sizeof(FSC_DAC_INFO_t) * 2);
    return (*this);
  }
} FSC_FRM_INFO_T;
/*
typedef struct fsc
{
} FSC_FRM_INFO_T;
typedef struct fsc_dac
{
} FSC_DAC_INIT_INFO_T;
typedef struct daf
{
} DAF_TBL_STRUCT;
*/
typedef struct camfocusarea {
} CameraFocusArea_T;

typedef struct camera_area {
} CameraArea_T;
// temp struct // AFMGRCHECK: to remove

typedef enum name {
  E_AFNOTIFY_SW,
  E_AFNOTIFY_ABORT,
  E_AFNOTIFY_UNLOCKAE,

  E_AFNOTIFY_COUNT,
} E_AF_NOTIFY;

typedef enum {
  E_AF_INACTIVE,
  E_AF_PASSIVE_SCAN,
  E_AF_PASSIVE_FOCUSED,
  E_AF_ACTIVE_SCAN,
  E_AF_FOCUSED_LOCKED,
  E_AF_NOT_FOCUSED_LOCKED,
  E_AF_PASSIVE_UNFOCUSED,
} E_AF_STATE_T;

typedef enum {
  E_AF_LOCK_AE_REQ_NO_LOCK,
  E_AF_LOCK_AE_REQ_LOCK,        // algo lock ; no used
  E_AF_LOCK_AE_REQ_FORCE_LOCK,  // adb cmd lock (by afassistmgr usage)
} E_AF_LOCK_AE_REQ_T;

// ANDROID_AF_MODE
typedef enum {
  E_AF_CONTROL_MODE_OFF,
  E_AF_CONTROL_MODE_AUTO,
  E_AF_CONTROL_MODE_MACRO,
  E_AF_CONTROL_MODE_CONTINUOUS_VIDEO,
  E_AF_CONTROL_MODE_CONTINUOUS_PICTURE,
  E_AF_CONTROL_MODE_EDOF,
} E_AF_CONTROL_MODE_T;

// 6s_NEW, collect camera system flow info
typedef struct CAMSYSInfo_t {
  MBOOL isFlashFrm;         // 0 or 1
  MBOOL isCaptureIntent;    // 0 or 1
  MBOOL isHdrSeFrm;         // 0 or 1
  MINT32 frameLength;       // unit: ns
  MINT32 subsampleCnt;      // AFO HW subsample cnt
  MINT32 isMStreamHDRMode;  // Mstream
  CAMSYSInfo_t()
      : isFlashFrm(0),
        isCaptureIntent(0),
        isHdrSeFrm(0),
        frameLength(33000000),
        subsampleCnt(1),
        isMStreamHDRMode(0) {}
} CAMSYSInfo_T;

// 6s_NEW, awbinfo to af
typedef struct AWBInfo_t {
  MINT32 i4SensorDev;
  MUINT32 u4MagicNum_SA;
  MUINT32 i4orientation;
  MINT32 i4BufSize;
  void* pBufAddr;
  AWBInfo_t()
      : i4SensorDev(0),
        u4MagicNum_SA(0),
        i4orientation(0),
        i4BufSize(0),
        pBufAddr(NULL) {}
} AWBInfo_T;

typedef struct GMVInfo_t {
  MINT32 GMV_X;
  MINT32 GMV_Y;
  MINT32 GMV_Conf_X;
  MINT32 GMV_Conf_Y;
  MINT32 GMV_Max;
  GMVInfo_t() : GMV_X(0), GMV_Y(0), GMV_Conf_X(0), GMV_Conf_Y(0), GMV_Max(0) {}
} GMVInfo_T;

/* Focus distance information. */
typedef struct AF_FOCUS_DIS_t {
  int32_t i4LensPos;
  float fDist;

  AF_FOCUS_DIS_t() {
    i4LensPos = 0;
    fDist = 0.33;
  }
} AF_FOCUS_DIS_T;

/* Focus distance information. */
typedef enum {
  /**********************************************************
   * Please keep eIDX_ROI_ARRAY_CENTER as the first element *
   **********************************************************/
  // It is always valid for calculation center roi once crop region is set.
  eIDX_ROI_ARRAY_CENTER = 0,
  // ap roi is calculated during af mode is configured as auto mode.
  eIDX_ROI_ARRAY_AP,
  // fd roi is calculated once a FD region is set.
  eIDX_ROI_ARRAY_FD,
  eIDX_ROI_ARRAY_SBJ,  // subject roi os calculated when SubjectInfo is set.
  eIDX_ROI_ARRAY_NUM,
} eIDX_ROI_ARRAY;
const uint32_t kMaxPdRoiArrayNum = eIDX_ROI_ARRAY_NUM;

/* ROIs for PD calculation. */
typedef struct PD_CALCULATION_ROI_t {
  bool valid;
  af_PdBlockRoi info;

  PD_CALCULATION_ROI_t() : valid(MFALSE) {
    memset(&info, 0, sizeof(af_PdBlockRoi));
  }
} PD_CALCULATION_ROI_T;

typedef struct ISPAEINFO_QUEUE_t {
  static const uint32_t queueSize = 64;
  ISPAEInfo_T content[64];  // queueSize
  uint32_t head = 0;
  uint32_t tail = 0;

  void clear() { head = tail = 0; }

  bool empty() { return (head == tail) ? true : false; }

  bool full() { return ((head + 1) % queueSize == tail) ? true : false; }

  bool pushHead(ISPAEInfo_T input) {
    if (full())
      return false;

    head = (head + 1) % queueSize;
    content[head] = input;

    return MTRUE;
  }

  bool popTail(ISPAEInfo_T& output) {
    if (empty())
      return false;

    output = content[tail];
    tail = (tail + 1) % queueSize;

    return true;
  }

  void popTail() {
    uint32_t newTail = (tail + 1) % queueSize;
    tail = newTail;
  }

  void pushHeadAnyway(ISPAEInfo_T input) {
    if (full())
      popTail();

    head = (head + 1) % queueSize;
    content[head] = input;
  }
} ISPAEINFO_QUEUE_T;

template <typename T, typename Container = std::deque<T> >
class iterable_queue : public std::queue<T, Container> {
 public:
  typedef typename Container::iterator iterator;
  typedef typename Container::const_iterator const_iterator;

  iterator begin() { return this->c.begin(); }
  iterator end() { return this->c.end(); }
  const_iterator begin() const { return this->c.begin(); }
  const_iterator end() const { return this->c.end(); }
};

typedef enum {
  EVENT_NONE = 0x0,
  EVENT_CMD_CHANGE_MODE = 0x1,
  EVENT_CMD_AUTOFOCUS = 0x1 << 1,
  EVENT_CMD_TRIGGERAF_WITH_AE_STBL = 0x1 << 2,
  EVENT_CMD_AUTOFOCUS_CANCEL = 0x1 << 3,
  EVENT_CMD_SET_AF_REGION = 0x1 << 4,
  EVENT_CMD_STOP = 0x1 << 5,
  EVENT_SEARCHING_START = 0x1 << 6,
  EVENT_SEARCHING_END = 0x1 << 7,
  EVENT_AE_IS_STABLE = 0x1 << 8,
  EVENT_SET_WAIT_FORCE_TRIGGER = 0x1 << 9,
  EVENT_CANCEL_WAIT_FORCE_TRIGGER = 0x1 << 10,
  EVENT_CMD_START = 0x1 << 11,
  EVENT_SEARCHING_DONE_RESET_PARA = 0x1 << 12
} AF_EVENT_T;

typedef enum {
  EM_AF_FLAG_NONE = 0x0,
  EM_AF_FLAG_FULLSCAN_NORMAL = 0x1,
  EM_AF_FLAG_FULLSCAN_ADVANCE = 0x1 << 1,
  EM_AF_FLAG_TEMP_CALI = 0x1 << 2
} AF_EM_FLAG_T;

// TAF flow receive autofocus and cancelAutoFocus.
// Don't do AF seraching when changing mode from auto mode to continuous mode.
typedef enum {
  TAF_STATUS_RESET = 0x0,
  TAF_STATUS_RECEIVE_AUTOFOCUS = 0x1,
  TAF_STATUS_RECEIVE_CANCELAUTOFOCUS = 0x1 << 1,
} AF_TAF_STATUS_T;

typedef enum {
  E_LAUNCH_AF_IDLE = -1,      // Default State
  E_LAUNCH_AF_WAITING = 0,    // AE/PD + Face(Timeout)
  E_LAUNCH_AF_TRIGGERED = 1,  // LaunchCamTriggered
  E_LAUNCH_AF_DONE = 2,       // AFSearch for LaunchCamTrigger Done
} E_LAUNCH_AF_STATE_T;

typedef enum {
  E_CXUAF_STATE_IDLE = 0,
  E_CXUAF_STATE_INIT = 1,
  E_CXUAF_STATE_CONFIG = 2,
  E_CXUAF_STATE_START = 3,
} E_CXUAF_STATE_T;

typedef enum {
  E_RTV_AF_INVALID = 0,
  E_RTV_AF_CTRL_MODE,
  E_RTV_AF_CTRL_STATE,
  E_RTV_AF_ROI_TYPE,
  E_RTV_AF_SEARCH_STATE,
  E_RTV_AF_SEARCH_TYPE,
  E_RTV_AF_ALGO_MODE,
  E_RTV_AF_ALGO_STATE,
  E_RTV_AF_LENS_POS,
  E_AF_INDEX_RSV,
  E_RTV_AF_RSV_1 = E_AF_INDEX_RSV,
  E_RTV_AF_RSV_2,
  E_RTV_AF_RSV_3,
  E_RTV_AF_RSV_4,
  E_RTV_AF_RSV_5,
  E_RTV_AF_RSV_6,
  E_RTV_AF_RSV_7,
  E_RTV_AF_RSV_8,

  E_AF_INDEX_MAX,  // the total number of possible rtv info.
} RTV_AF_INDEX;

// DB-flow
typedef struct AFTuneMappingInfo_t {
  uint32_t sensorDrvId;
  int32_t action;
  int32_t project;
  int32_t sensorMode;
  int32_t custom_00;
  int32_t app;
  int32_t cam_module;

  AFTuneMappingInfo_t()
      : sensorDrvId(0),
        action(0),
        project(0),
        sensorMode(0),
        custom_00(0),
        app(0),
        cam_module(0) {}
} AFTuneMappingInfo_T;

//
typedef struct mgr_subjectInfo {
  int32_t is_sbj_valid;             // setSubjectInfo is called
  int32_t sbj_exist;                // is SBJ is enable
  AF_SUBJECT_SRC_ENUM sbj_srctype;  // from OT/MD/...
  af_Area rect;

  int32_t ot_extend_dir;
  int32_t ot_speed;
  int32_t ot_distance;
  int32_t info;

  // todo: maintain md related data here
} mgr_subjectInfo;

typedef struct AFIrregularCommand_t {
  af_FdInfo FDROI;
  mgr_subjectInfo sbjInfo;
  AFIrregularCommand_t() {
    memset(&FDROI, 0, sizeof(af_FdInfo));
    memset(&sbjInfo, 0, sizeof(mgr_subjectInfo));
  }
} AFIrregularCommand_T;

/**
 * @brief AF manager class
 */
class AfMgr : public IAfMgr {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //                                 Ctor/Dtor.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  AfMgr(AfMgr const&);             // Copy constructor is disallowed.
  AfMgr& operator=(AfMgr const&);  // Copy-assignment operator is disallowed.

 public:
  explicit AfMgr(int32_t sensor_idx);
  virtual ~AfMgr();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //                                  Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

 public:
  static AfMgr& GetInstance(int32_t sensor_idx);
  // =====Init=====//
  int32_t Init(const af_init_info_t& p_init_info,
               const AFUtilFuncPtr& func_ptr);            // HW-related begin
  int32_t Config(const af_config_info_t& p_config_info);  // SW-related begin
  int32_t Start(const af_start_info_t& p_start_info);     // Thread begin
  // =====Per-frame=====//
  int32_t SetParam(const af_input_info_t& p_input_info);                //
  int32_t DoCalculation(const af_calc_info_t& p_calc_info);             //
  int32_t GetResult(std::vector<uint8_t>* const output);                //
  int32_t AfSync(int32_t flag, int32_t pos, af_SyncInfo& p_sync_info);  //
  // =====Uninit=====//
  int32_t Stop(const af_stop_info_t& p_stop_info);  // Thread, SW-related end
  int32_t Uninit(const af_uninit_info_t& p_uninit_info);  // HW-related end
  int32_t SendAFCtrl(eAFCtrl ctrl_enum,
                     void* ctrl_in,
                     int size_in,
                     void* ctrl_out,
                     int size_out);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //                           Private functions
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:  // af_mgr_private.cpp
  MRESULT setAFMode(int32_t a_eAFMode, uint32_t u4Caller);
  MRESULT setPauseAF(bool bIsPause);

  void checkStaticProperty();
  void checkDynamicProperty();
  void resetAFParams();
  MRESULT setCropRegionInfo(uint32_t u4XOffset,
                            uint32_t u4YOffset,
                            uint32_t u4Width,
                            uint32_t u4Height,
                            uint32_t u4Caller,
                            uint32_t u4ForceUpdateCenterROI = 0);
  // MRESULT setAFArea( CameraFocusArea_T &sInAFArea);
  MRESULT setAFArea(const MGR_FOCUS_AREA_T& sInAFArea);
  void setIspAEInfo(const ISPAEInfo_T& ispAeInfo);
  int32_t setMultiZoneEnable(uint8_t bEn __unused) { return 0; }
  int32_t process_doStt(
      const af_calc_info_t&
          p_calc_info /*, uint32_t reqNumber, void* prtAfStt*/);
  int32_t process_doCommand(
      const af_calc_info_t& p_calc_info /*, AFCommand_T& command*/);
  int32_t process_doData(
      const af_calc_info_t& p_calc_info /*, AFInputData_T& data*/);
  int32_t process_doAF(const af_calc_info_t& p_calc_info);
  int32_t process_doOutput();
  MRESULT updateNVRAM(uint32_t a_eNVRAMIndex);
  int32_t updateTuningData();  // DB-flow
  int32_t updateHwCfgData(af_ConfigV2& algo_hw_config,
                          AFHwCfgOutput_T& mgr_hw_config_out);
  uint64_t MoveLensTo(int32_t& i4TargetPos, uint32_t u4Caller);
  void setFocusDistance(float lens_focusDistance);
  MRESULT checkPrecapture(eAFControl ePrecap);
  MRESULT triggerAF(uint32_t u4Caller);
  MRESULT checkAutoFocus(eAFControl eAF);
  void autoFocus();
  void cancelAutoFocus();
  void setFDInfo(const af_calc_info_t& p_calc_info);
  void setSubjectInfo(const af_calc_info_t& p_calc_info);
  void setAdptCompInfo(uint64_t TS_SOF);
  ISPAEInfo_T* getMatchedISPAEInfoFromFrameId(int32_t frameId);
  uint32_t getSensorTemperature();
  // bool sendAFNormalPipe( int32_t cmd, MINTPTR arg1, MINTPTR arg2, MINTPTR
  // arg3); MRESULT readOTP(CAMERA_CAM_CAL_TYPE_ENUM enCamCalEnum);
  void loadOTP(const af_start_info_t& p_start_info);
  void ConvertDMABufToStat(int32_t& i4CurPos,
                           void* ptrInStatBuf,
                           af_StatProfile& sOutSata);
  void HybridAFPreprocessing();
  uint32_t GetHybridAFMode();
  void PrintHWRegSetting(af_Config& sAFHWCfg);
  af_Area& SelROIToFocusing(af_HandleOutputV2& sInAFInfo);
  uint64_t getTimeStamp_us();
  MRESULT WDBGInfo(uint32_t i4InTag, uint32_t i4InVal, uint32_t i4InLineKeep);
  MRESULT WDBGCapInfo(uint32_t i4InTag,
                      uint32_t i4InVal,
                      uint32_t i4InLineKeep);
  MRESULT WDBGTSInfo(uint32_t i4InTag, uint32_t i4InVal, uint32_t i4InLineKeep);
  MRESULT SetMgrDbgInfo();
  MRESULT SetMgrCapDbgInfo();
  MRESULT CleanMgrDbgInfo();
  MRESULT CleanMgrCapDbgInfo();
  MRESULT GetMgrDbgInfo(AF_DEBUG_INFO_T& sOutMgrDebugInfo);
  MRESULT GetDebugExif(AF_DEBUG_INFO_T& rAFDebugInfo);
  E_AF_STATE_T UpdateStateMFMode(E_AF_STATE_T& eInCurSate,
                                 AF_EVENT_T& sInEvent);
  E_AF_STATE_T UpdateStateOFFMode(E_AF_STATE_T& eInCurSate,
                                  AF_EVENT_T& sInEvent);
  E_AF_STATE_T UpdateStateContinuousMode(E_AF_STATE_T& eInCurSate,
                                         AF_EVENT_T& sInEvent);
  E_AF_STATE_T UpdateStateAutoMode(E_AF_STATE_T& eInCurSate,
                                   AF_EVENT_T& sInEvent);
  E_AF_STATE_T UpdateState(AF_EVENT_T sInEvent);
  void UpdateCenterROI(
      af_Area& sOutAreaCenter);  // To apply the zoom effect to AFROI.
  bool LockAlgo(uint32_t u4Caller = 0);
  bool UnlockAlgo(uint32_t u4Caller = 0);
  int32_t isSkipHandleAF();
  void* getAFTable(int32_t* step_count);
  af_PdRoiTypeEnum ROI_TYPE_AF_to_PD(eAF_ROI_TYPE_T inData);
  eAF_ROI_TYPE_T ROI_TYPE_PD_to_AF(af_PdRoiTypeEnum inData);
  MBOOL checkSendCallback(af_CheckCallBackInfo CBInfo);

  int32_t isFocusFinish();
  int32_t isFocused();
  int32_t isLockAE() { return i4IsLockAERequest; }
#if 0
    E_AF_STATE_T getAFState();
    void getAFRefWin(CameraArea_T &rWinSize);
    void getAF2AEInfo(AF2AEInfo_T &rAFInfo);
#endif
  int32_t getLensState();
  float getFocusDistance();
  void getFocusRange(float* vnear, float* vfar);
  int32_t getAFPos();

  ////// AFStaticInfo_T
  int32_t getAfSupport();
  int32_t getAfThreadEnable();
  int32_t getAfHwEnableByP1();
  int32_t getAFBestPos() {
    // lastFocusPos
    return m_sAFOutput->af_best_pos;
  }
  int32_t getMaxLensPos();  // maxAfTablePos
  int32_t getMinLensPos();  // minAfTablePos

  MINT64 TransStatProfileToAlgo(af_StatProfile& sInSataProfile);

  void updateFscFrmInfo();
  int32_t updateRTVString(char* stringBuffer);

  int32_t clipValue(int32_t input, int32_t min, int32_t max);

  /* Phase difference AF */
  virtual void preparePDData(const void* afassit_out_vec);
  virtual void UpdatePDParam(int32_t& i4InROISel);

  /* Laser distance AF */
  virtual void initLD();
  virtual void startLD();
  virtual void camPwrOffLD();
  virtual void prepareLDData(const void* afassit_out_vec);

  /* Stereo depth AF */
  virtual void initSD();
  virtual void startSD();
  virtual void updateSDParam();

  // SyncAF mgr part
  virtual void syncAFgetInfo(af_SyncInfo& sync_info);
  virtual void syncAFsetInfo(af_SyncInfo& sync_info);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //                                 member
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  /**
   *  Instance.
   */
  // static AfMgr  *s_pAfMgr;

 private:
  // for config
  ConfigAFInput_T m_sConfigInput;
  ConfigAFOutput_T m_sConfigOutput;
  // for start
  StartAFInput_T m_sStartInput;
  StartAFOutput_T m_sStartOutput;
  // for process
  DoAFInput_T m_sDoAFInput;
  DoAFOutput_T m_sDoAFOutput;
  af_SetupAfoInputV2* m_sAFSetupAfoInput;    // input to algo
  af_HandleInputV2* m_sAFInput;              // input to algo
  af_HandleOutputV2* m_sAFOutput;            // output from algo
  af_HandleDebugOutputV2* m_sAFDebugOutput;  // output from algo

  //
  IAfCxU* s_pIAfCxU;
  //
  uint32_t m_curNvramIndex;                // nvramIdx input (To be removed)
  AFIrregularCommand_T m_sAFIrgCommand;    // FD input
  AFTuneMappingInfo_T m_sTuneMappingInfo;  // DBkey input
  // DB-flow
  AFTuningInfo_T m_sAFTuningInfo;
  AFTuningSet_T m_sAFTuningSet;
  //
  const void* m_pAfoBuf;
  AFHwCfgOutput_T m_sAFHwConfigOutput;  // collect config output from algo

  // for per-frame output
  af_output_info m_mgrAFOutputInfo;

  //===================================================================================================
  //===================================================================================================
  //===================================================================================================
  //===================================================================================================
  //===================================================================================================

  /**
   *  Flow control
   */
  // mutable Mutex m_mainLock;
  // mutable Mutex m_AFStateLock;
  // mutable Mutex m_GyroLock;
  // mutable Mutex m_DataLock;
  std::mutex m_mainLock;
  std::mutex m_AFStateLock;
  std::mutex m_GyroLock;
  std::mutex m_DataLock;
  std::mutex m_SyncAfLock;

  volatile int32_t m_i4Users;
  // volatile int32_t  m_CCTUsers;
  int32_t m_i4IsCctOper;
  int32_t m_i4CctAfMode;
  int32_t m_i4CctTriggerAf;
  int32_t m_i4CctMfPos;
  CameraFocusArea_T m_i4CctAfArea;
  // int32_t m_i4ForceCPU;

  int32_t m_i4EnableAF;
  int32_t m_i4isAFStarted;
  bool m_bLDAFEn; /* Laser AF */
  bool m_bSDAFEn; /* Stereo Depth AF */

  af_AlgoModeEnum m_eLIB3A_AFMode;
  E_AF_STATE_T m_eAFState;
  E_AF_STATE_T m_eAFStatePre;
  int32_t m_lensState;
  bool m_bForceTrigger; /* Control timing of triggering searching from host. */
  bool m_bTriggerCmdVlid;  // Trigger command from host is valid or not
  bool m_bLatchROI;        /* Control timing of latching ROI from host. */
  bool m_bLock;
  bool m_bNeedLock;
  int32_t m_i4IsEnterCam;
  // int32_t  m_i4IsZSD;
  // bool   m_bIsFullScan;
  uint8_t m_aCurEMAFFlag;  // bit0: FullScan, bit1: AdvFullScan, bit2:
                           // temperature calibration
  uint8_t m_aPreEMAFFlag;  // bit0: FullScan, bit1: AdvFullScan, bit2:
                           // temperature calibration
  uint8_t m_aAdvFSRepeatTime;
  bool m_bWaitForceTrigger; /* Wait 3A HAL force to trigger CAF*/
  bool m_bPauseAF;          /* The is for HAL only*/
  int32_t m_i4UnPauseReqNum;
  uint32_t m_eEvent;        /* Record event history at one request*/
  uint32_t m_u4ReqMagicNum; /* Magic number of requerst*/
  uint32_t
      m_u4StaMagicNum; /* Magic number which is dequeue from statistic buffer*/
  uint32_t m_u4ConfigHWNum; /* Take-effect config number*/
  uint32_t m_u4AfCalcNum;   /* counter of AF doData, reset when config */
  uint32_t m_u4LatestResNum;
  // uint32_t m_u4ConfigLatency;
  uint64_t m_u8SofTimeStamp;
  int32_t m_i4IsAFSearch_CurState;  // 0: Done, 1: Hybrid(PD+FS), 2: Contrast
  int32_t m_i4IsAFSearch_PreState;
  int32_t m_i4IsSelHWROI_CurState;  // Keep current "i4IsSelHWROI" from algo
  int32_t m_i4IsSelHWROI_PreState;  // Keep previous "i4IsSelHWROI" from algo

  // TAF flow receive autofocus and cancelAutoFocus.
  // Don't do AF seraching when changing mode from auto to continuous
  int32_t m_i4TAFStatus;

  int32_t m_i4IsFocused;
  int32_t m_i4MaxDac;
  int32_t m_i4MFPos;
  int32_t m_i4InitPos;
  int32_t m_i4InfPos;
  int32_t m_i4MacroPos;
  int32_t m_i450cmPos;
  int32_t m_i4MiddlePos;
  int32_t m_i4InfDist;
  int32_t m_i4MacroDist;
  int32_t m_i4AFTabStr;
  int32_t m_i4AFTabEnd;
  // int32_t  m_i4SensorIdx;
  int32_t m_eCurAFMode;
  int32_t m_i4FullScanStep;
  uint64_t m_u8MvLensTS; /* ms, time stamp as moving lens*/
  ISPAEINFO_QUEUE_T m_vISPAEQueue;
  uint32_t m_eNVRAMIndex;
  int32_t m_i4OISDisable;
  E_AF_LOCK_AE_REQ_T i4IsLockAERequest;
  bool m_bForceUnlockAE;
  int32_t m_i4LensPosExit;
  int32_t m_i4LensSupport;  // m_i4AFMaxAreaNum;
  int32_t m_i4ZoomLensSupport;
  int32_t m_i4isAEStable;
  int32_t m_i4GyroValue;
  int32_t m_i4GyroStable_Pre;
  int32_t m_i4GyroStable_Cur;
  iterable_queue<int32_t> m_gyroValueQueue;
  bool m_bForceCapture;
  int32_t m_i4ContinuePDMovingCount;
  int32_t m_i4TarProcFps;  // target process fps
  int32_t m_i4AfoFps;      // for VR 60fps subsample algo
  int32_t m_i4AfoSkipN;    // for VR 60fps subsample algo
  int32_t m_i4IsMStreamHDRMode;
  int32_t m_i4IsEnableFVInFixedFocus;
  int32_t m_i4IsBgCamBypass;  // for multicam background low fps mode
  // int32_t m_i4SkipAlgoDueToHwConstaint;

  // LaunchCamTrigger
  int32_t m_i4LaunchCamTriggered;  // the first trigger at launching camera
  int32_t m_i4AEStableFrameCount;
  int32_t m_i4AEStableTriggerTimeout;
  int32_t m_i4ValidPDFrameCount;
  int32_t m_i4ValidPDTriggerTimeout;
  int32_t m_i4IsLockForLaunchCamTrigger;
  int32_t m_i4IsLensInitDone;

  // FSC
  int32_t m_i4ReadOutTimePerLine;
  int32_t m_i4P1TimeReadOut;
  std::vector<int32_t> DACList;
  FSC_FRM_INFO_T fscInfo;

  /**
   * Debug
   */
  AF_AAA_DEBUG_TAG_T m_sMgrExif[MGR_EXIF_SIZE];
  AF_AAA_DEBUG_TAG_T m_sMgrCapExif[MGR_CAPTURE_EXIF_SIZE];
  int32_t m_i4DgbDisableAF;
  int32_t m_i4DbgAutoBitTrue;
  int32_t m_i4DgbOneLineLv;
  int32_t m_i4DgbLogLv;
  int32_t m_i4DbgOneShotLog;
  int32_t m_i4DbgAfegainQueue;
  int32_t m_i4DbgOISDisable;
  uint32_t m_i4DbgOISPos;
  int32_t m_i4DbgMotorDisable;
  int32_t m_i4DbgMotorPos;
  uint32_t m_i4DbgPDVerifyEn;
  int32_t m_i4DbgAdpAlarm;
  int32_t m_i4DgbRtvEnable;
  int32_t m_i4DgbNvramIdx;
  int32_t m_i4CatLogEnable;

  int32_t m_i4OTFDLogLv;
  uint32_t m_i4MgrExifSz;
  uint32_t m_i4MgrCapExifSz;

  /**
   * HybridAF IO
   */
  AF_PARAM_T* m_pAFParam;
  // bool m_bGryoVd;
  // bool m_bAcceVd;
  int32_t m_i4AcceInfo[3]; /* g/gyro sensor listener handler and data*/
  int32_t m_i4GyroInfo[3];
  uint32_t m_u4AcceScale;
  uint32_t m_u4GyroScale;
  uint64_t m_u8AcceTS;
  uint64_t m_u8PreAcceTS;
  uint64_t m_u8GyroTS;
  uint64_t m_u8PreGyroTS;
  //    android::sp<NSCam::Utils::SensorProvider> mpSensorProvider;

  /**
   * PDAF
   */
  bool m_bEnablePD;        /* PD manager is vaild. */
  bool m_bRunPDEn;         // PD result can be got from pd manager
  uint64_t m_u8RecvFDTS;   /* record timestamp which receive face ROI */
  uint64_t m_u8RecvSBJTS;  // record timestamp when receive subject info
  PD_CALCULATION_ROI_T m_sPDRois[kMaxPdRoiArrayNum];
  uint32_t m_aPDResFrmNum[AF_ASSIST_TYPE_NUM];
  uint32_t m_aPDDataNum[AF_ASSIST_TYPE_NUM];
  uint32_t m_i4PDCalculateWinNum;
  af_PdBlockRoi m_sPDCalculateWin[AF_PSUBWIN_NUM];
  int32_t m_aPDCalculateMD[AF_PSUBWIN_NUM];
  int32_t m_aPDCalculateWinID[AF_PSUBWIN_NUM];
  int32_t m_i4PDSubSamplingCal;
  AF_DEBUG_INFO_T m_sPDExifDebugInfo;

  /**
   * Stereo Depth AF
   */
  DAF_TBL_STRUCT m_sDAF_TBL;
  af_Area m_sArea_Bokeh;

  /**
   * Digital zoom controlling..
   */
  af_Area m_sCropRegionInfo;

#define RTVMAXCOUNT 8
  int32_t m_rtvId[RTVMAXCOUNT];

  /**
   * Configure HW flow controlling.
   */
  // from init algo output
  uint32_t m_u4AfoStatMode;
  uint32_t m_u4AfoBlkSzByte;
  // from per-frame algo output
  int32_t m_i4HWBlkSizeX;
  int32_t m_i4HWBlkSizeY;

  /**
   * Sensor information
   */
  int32_t m_i4CurrSensorDev;
  int32_t m_i4CurrSensorIdx;
  af_SensorDevEnum c_sensorAlgoID;
  uint32_t m_i4BINSzW;
  uint32_t m_i4BINSzH;
  uint32_t m_i4TGSzW;
  uint32_t m_i4TGSzH;
  int32_t m_sensor_mode;

  /**
   * ROI Control :
   * All stored ROIs' coordinate is depended on TG size and applied Zoom effect.
   */
  // CameraFocusArea_T m_CameraFocusArea; /*Receive ROIs from Host command*/
  af_Area m_sArea_Focusing;     /* Focusing area*/
  af_Area m_sArea_Center;       /* Center area.*/
  af_Area m_sArea_Continue;     /* Continuous AF area.*/
  af_Area m_sArea_APCmd;        /* AP command.*/
  af_Area m_sArea_APCheck;      /* AP command check.*/
  af_Area m_sArea_FD;           /* FD command.*/
  af_Area m_sArea_SBJ;          /* Subject command.*/
  af_Area m_sArea_HW;           /* Record the ROI applied HW min constraint.*/
  af_Area m_sArea_LastFocusing; /* The Last Focusing area*/
  uint32_t m_sArea_TypeSel;

  /**
   * Driver
   */
  int32_t m_i4CurrLensId;
  int32_t m_i4MvLensTo;
  int32_t m_i4MvLensToPre;
  af_LensInfo m_sCurLensInfo;
  //    MCUDrv      *m_pMcuDrv; /* VCM  driver*/
  //    INormalPipe *m_pPipe; /* Iopipe 2.0*/

  /**
   * AF_mgr information for host.
   */
  AF_FOCUS_DIS_T m_sFocusDis;
  float m_fMfFocusDistance;
  int32_t
      m_i4AFTable[AF_TABLE_NUM]; /* Reply AF table to host if host request. */

  af_CheckCallBackInfo m_sCallbackInfo;
  bool m_bNeedCheckSendCallback;
  uint32_t m_bNeedSendCallback;
  uint64_t TS_SOF_Pre;

  int32_t m_i4IsCAFWithoutFace;

  bool m_bForceDoAlgo;
  bool m_bFlowSkipAlgo;               // 60 or 240 subsample ; vHDR skip SE
  int32_t m_i4FirsetCalPDFrameCount;  // the FrameCount of PD is calculated
  bool m_bIsSysDisableAF;  // disable AF by flow/mode for power saving

  ISPAEInfo_T m_sIspAeInfo;
  int32_t m_i4FlashTrigAF;     // Check is flashTrig AF
  int32_t m_i4IsDirectTrig;    // Handling DirectTrigger, for touchAE/AF only
  bool m_bIsAutofocusCmdHold;  // Have recieved Autofocus() cmd when continuous
                               // mode, for AF state transition usage
  int32_t m_i4SyncAFtrig;
  int32_t m_i4SyncAFsetFocused;

  uint32_t m_mdot_map[8];

  // Keep DB params for GetResult usage,
  // to prevent access algo data timing issue
  int32_t m_tuningset_calitable_0;
  int32_t m_tuningset_calitable_1;
  int32_t m_tuningset_calitable_2;
  int32_t m_tuningset_calitable_5[AF_TABLE_NUM];
  int32_t m_tuningset_calitable_26;
  int32_t m_tuningset_zo_effect_5;

  AFUtilFuncPtr mgr_m_util_list;
  char mgr_log_str[2048];
};

//};  //  namespace NS3Av3
#endif  // AAA_COMMON_AF_MGR_ISP71_AF_MGR_H_
