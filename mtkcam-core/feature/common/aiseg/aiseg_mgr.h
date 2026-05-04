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

#ifndef FEATURE_COMMON_AISEG_AISEG_MGR_H_
#define FEATURE_COMMON_AISEG_AISEG_MGR_H_

#include <pthread.h>
#include <stdlib.h>
#include <string.h>

// #include <aifs_if.h>

// feature db
#include <feature_ctrl_if.h>

#include <aiseg_common.h>

#include <ThreadAiseg.h>

// for NVRAM
#include <nvbuf_util.h>

// Face seg
// #include <faces.h>

#include <semaphore.h>

// for systrace
#include <mtkcam-interfaces/utils/std/Trace.h>

// for sensor
#include <math.h>
#include <mtkcam-interfaces/utils/sys/SensorProvider.h>

// ndd
#include <mtkcam-interfaces/utils/ndd/INdd.h>

#include <sys/mman.h>
#include <sys/stat.h>

#include <sys/system_properties.h>

// P1ggm
#include <p1ggm_if.h>

#include <memory>
#include <vector>

// ME info
#include "mtkcam-core/feature/sys/MECli.h"

#define AIOUTPUT_BUF_NUM 3
#define AIINPUT_BUF_NUM 2

#define VPU_OUTPUT_SIZE (256 * 256 * 4)

#define DUMPINFO_AISA 2  // orientation, magic num
#define DUMPINFO_SIZE 14  // compatible for 6s

#define DUMPINFO_AIFA 7  // fixed size
#define DUMPINFO_FD_INFO 6  // for AIFA


#define P1GGM_HIST_BIN 256

#define ME_ENABLE 0


#define AISEG_TRACE_D(fmt, arg...)     \
  do {                                 \
    CAM_TRACE_FMT_BEGIN(fmt, ##arg);   \
  } while (0)

#define AISEG_TRACE_END_D  \
  do {                     \
    CAM_TRACE_FMT_END();   \
  } while (0)

struct Ori_T {
  int32_t i4SensorOrientation;  // MTK_SENSOR_INFO_ORIENTATION
  uint8_t i4Facing;             // MTK_SENSOR_INFO_FACING
};

struct AIAWB_DUMP_T {
  // GA
  void* p_ga_buf;
  int32_t i4ga_bufsize;
  // SA
  void* p_sa_buf;
  int32_t i4sa_bufsize;
  MUINT32 u4MagicNum_SA;
  MUINT32 i4orientation;
  // rrzcfg_t rRRZCfg;
  // crzcfg_t rCRZCfg;
};

struct AI3A_RUNTIME_INFO_T {
  int32_t i4LV;
  int32_t i4ISO;
};

struct AITHREAD_CTRL_T {
  int32_t enable;
  MBOOL adb_disable;
  AI3A_STATE state;
  int32_t skipframe_ref;
  int32_t skipframe;
  int32_t dropframe;
  int32_t runtime_enable;
  int32_t runtime_count;
  int32_t runtime_skip;
  int32_t runtime_iso_thr;
  int32_t runtime_cnt_thr;
  int32_t cap_fps;
  int32_t pv_fps;
  int32_t slave_fps;
  int32_t queue_len;
  sem_t sem_stop;
  std::mutex state_mtx;
  int32_t cache_status;
  int32_t cache_enable;
  int32_t cache_hit;
  int32_t run_status;  //  0: no update, 1: running, 2: skip
  int32_t modelname;
};

struct ai3ao_crop_t {
  int32_t crop_rect_x;
  int32_t crop_rect_y;
  int32_t crop_rect_width;
  int32_t crop_rect_height;
};

struct aiseg_mgr_init_t {
  int32_t sensor_idx;
  const char *db_path;
};

struct aiseg_mgr_uninit_t {};

struct aiseg_mgr_start_t {
  aiseg_db_key_t db_key;
  IAisegListener* aiseg_listener;
  int32_t sensor_facing;
  int32_t sensor_orientation;
  int32_t aov_enable;
  int32_t p1_map_num;
  int32_t p2_map_num;
  int32_t tg_size_w;
  int32_t tg_size_h;
  int32_t slave_fps;
};

struct aiseg_mgr_stop_t {};

struct aiseg_mgr_config_t {
  int32_t aov_enable;
  int32_t tg_size_w;
  int32_t tg_size_h;
};

struct aiseg_mgr_calc_t {
  void* aiseg_param;
  ai3ao_buf_info_t ai3ao_info;
  crop_t ai3ao_size;  // ai3ao dma output setting
  crop_t ai3ao_crop;  // ai3ao crop setting in tg domain
  int32_t sensor_idx;
  int32_t master_idx;
  uint32_t iso;
  uint64_t exposure_time;
  int32_t max_fps;
  int32_t sensor_ori;
  uint8_t sensor_facing;
  int32_t aao_windownum_x;
  int32_t aao_windownum_y;
  uint64_t r_avg_sum;
  uint64_t gr_avg_sum;
  uint64_t gb_avg_sum;
  uint64_t b_avg_sum;
  int32_t segcache_hit;
  int32_t motionpixel;
  int32_t me_valid;
  std::shared_ptr<aiseg_map_t> map_sp;
  // for capture
  unsigned char* yuv;          // yuv from TR_AISEG
  int32_t yuv_fd;              // yuv fd
  unsigned char* semantic_map;
  unsigned char* person_map;
  unsigned char* semantic_map_ndd;
  unsigned char* person_map_ndd;
  int32_t semantic_class_ver;
  int32_t person_class_ver;
  int32_t cap_ndd_size;
  // p1 FOV crop setting
  crop_t p1_crop;
  // p2 map info
  aiseg_map_buf_t map_buf[AISEG_MAP_INDEX_NUM];
  aiseg_db_key_t db_key;
  // map buf size
  int32_t buf_size;
  // person detection for cap
  aiseg_detinfo_t det_info;
  NSCam::MRect yuv_crop;
};

struct p1ggm_input_t {
  uint32_t histogram[P1GGM_HIST_BIN];
  int32_t lv;
  int32_t ae_stable;
};

struct aiseg_me_buf_info_t {
  void* p_buf;            // me buffer address
  int32_t fd;             // me buffer fd
  uint32_t buf_size;      // me buffer size
  uint32_t buf_strides;   // me buffer strides
  uint32_t data_width;    // me data width
  uint32_t data_height;   // me data height
};

struct aiseg_me_result_t {
  bool is_valid;                 // is me result valid or not
  uint32_t mag_num;              // magic number
  uint64_t time_stamp;           // timestamp
  aiseg_me_buf_info_t Reserved_1;
  aiseg_me_buf_info_t Reserved_2;
  aiseg_me_buf_info_t Reserved_3;
  aiseg_me_buf_info_t Reserved_4;
  aiseg_me_buf_info_t Reserved_5;
};

class AisegMgr {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Ctor/Dtor.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  AisegMgr(AisegMgr const&);
  AisegMgr& operator=(AisegMgr const&);

 public:
  explicit AisegMgr(int32_t const i4SensorIndex);
  ~AisegMgr();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  static std::shared_ptr<AisegMgr> getInstance(int32_t sensor_idx);
  int32_t Init(const aiseg_mgr_init_t& init_info);
  int32_t Uninit(const aiseg_mgr_uninit_t& uninit_info);
  int32_t Start(aiseg_mgr_start_t& start_info);
  int32_t Stop(const aiseg_mgr_stop_t& stop_info);

  int32_t Config(const aiseg_mgr_config_t& ai3a_config_info);
  int32_t LightWeightReConfig(const aiseg_mgr_config_t& ai3a_config_info);
  int32_t notifyAi3ao(int64_t request_id);
  int32_t isEnabled();
  int32_t queryCap(int32_t iso);
  int32_t getAisegOutput(aiseg_info_t& rAIAWBInfo);
  int32_t suspend();
  int32_t DoCalculation(const aiseg_mgr_calc_t& aiseg_mgr_calc);
  int32_t readDBparam(const aiseg_db_key_t& db);
  int32_t isFrameSkip(const aiseg_mgr_calc_t& aiseg_mgr_calc);
  int32_t ManualSetOrientation(const int32_t enable,
                                    const int32_t orientation);
  int32_t ManualSetAIAWB(const int32_t manual, const int32_t enable);
  static MBOOL dumpBuf(char* fileName,
                       char* folderName,
                       void* pBuf,
                       MUINT32 u4Size);
  MBOOL dumpAISA(char* fileName, char* folderName, void* pBuf, MUINT32 u4Size);
  MBOOL setP1GGMInfo(const p1ggm_input_t& rP1GGM_AEinfo);
  MBOOL setYUVInfo(unsigned char* yuvBuf, AIInfo_T& rAIInfo);
  MBOOL setAAOInfo(unsigned char* aaoBuf, AIInfo_T& rAIInfo);
  MBOOL setFSInfo(unsigned char* yuvBuf, AIInfo_T& rAIInfo);
  MBOOL setAIAWBInfo(AI3A_Thread rAI3A_thread,
                     aiseg_info_t rAIAWBInfo,
                     AIInfo_T& rAIInfo,
                     void* p_ai);
  MBOOL doErrorHandling(AI3A_Thread rAI3A_thread,
                        aiseg_info_t rAIAWBInfo,
                        AIInfo_T& rAIInfo,
                        void* p_ai);
  MBOOL getP1GGMSetting(p1ggm_setting_t& GGMsetting);
  MBOOL calculateRotateDegree(std::shared_ptr<NSCam::Utils::SensorProvider> sp,
          int32_t& Rot);
  MBOOL setOriInfo(Ori_T& rOri);
  MBOOL initBuf(AI3A_Thread rAI3A_thread, AIInfo_T& rAIInfo);
  MBOOL uninitBuf(AI3A_Thread rAI3A_thread);
  MBOOL getAIAWBDumpInfo(int32_t magicNum, AIAWB_DUMP_T& rAIAWBDumpInfo);
  MBOOL setMaxFPS(int32_t i4MaxFPS);
  MBOOL setExposureTime(MUINT32 u4ExposureTime);
  MBOOL getAi3aRuntimeEnable(AITHREAD_CTRL_T& rAIthrd_ctrl, AIInfo_T rAIInfo);
  MBOOL AI3AO_release(AI3A_Thread rAI3A_thread, int64_t ai3ao_id);
  MBOOL AI3AO_used(AI3A_Thread rAI3A_thread, int64_t ai3ao_id);
  MBOOL setFDInfo(void* a_sFaces, int32_t i4tgwidth, int32_t i4tgheight);
  int32_t calSkipFrame(int32_t real_fps, int32_t target_fps);
  int32_t doAISegCap(aiseg_mgr_calc_t& cap_info);
  void* doAISegCap_init(aiseg_mgr_calc_t& cap_info);
  int32_t doAISegCap_run(aiseg_mgr_calc_t& cap_info);
  int32_t doAISegCap_deinit(aiseg_mgr_calc_t& cap_info);

  ThreadAISEG* m_pThreadAI3A_Seg;
  ThreadAISEG* m_pThreadAI3A_E2E;
  ThreadAISEG* m_pThreadAI3A_FS;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Private function
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  int32_t readAIFeatureDB(const aiseg_db_key_t& db);
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data member
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  AITHREAD_CTRL_T aisa_thrd;
  AITHREAD_CTRL_T aiga_thrd;
  AITHREAD_CTRL_T aifs_thrd;
  AITHREAD_CTRL_T aisa_cap;
  int32_t m_sensor_idx;
  int32_t m_i4MasterIdx;
  int32_t m_i4SensorDev;
  int32_t m_i4DgbLog;
  int32_t m_i4LogLevel;
  int32_t m_i4LogType;
  int32_t m_i4ptr_log;
  int32_t m_i4DbgCatEnable;
  int32_t m_i4DumpCrzoEnable;
  int32_t m_i4DumpdbgEnable;
  int32_t m_i4DumpMapEnable;
  int32_t m_i4DumpAISAbinEnable;
  int32_t m_i4DumpGaOutEnable;
  int32_t m_i4DumpFaOutEnable;
  int32_t m_i4NDDDumpAISAEnable;
  int32_t m_i4NDDDumpAIGAEnable;
  int32_t m_i4DumpCapEnable;
  int32_t m_i4AAAtraceEnable;
  int32_t m_i4P1GGM_Enable;
  AIInfo_T m_rAIInfo;
  p1ggm_input_t m_rP1GGM_AEInfo;
  p1ggm_setting_t m_rP1GGMsetting;
  P1GGM_NVRAM_T m_p1ggm_input;
  aiseg_info_t m_rAIAWBInfo;
  unsigned char* m_yuvBuf;
  void* m_pAimember;
  void* m_pParam;
  void* m_pAifsmember;
  std::shared_ptr<NSCam::Utils::SensorProvider> mpSensorProvider;
  int32_t m_i4SensorRot;
  int32_t m_i4SensorFacing;
  unsigned char* m_AISA_OutBuf[AIOUTPUT_BUF_NUM];  //  for AISA Ndd
  unsigned char* m_AISA_OutBuf_2[AIOUTPUT_BUF_NUM];
  aiseg_buf_t m_semantic_ndd;
  aiseg_buf_t m_person_ndd;
  int32_t m_i4SA_bufSize;
  int32_t m_i4SA_dumpSize;
  MUINT32 m_i4SA_bufIndex;
  unsigned char* m_AIFS_OutBuf[AIOUTPUT_BUF_NUM];
  int *m_AIFS_RBuf[AIOUTPUT_BUF_NUM][AIFA_MAX_FD_SUPPORT];
  int *m_AIFS_GBuf[AIOUTPUT_BUF_NUM][AIFA_MAX_FD_SUPPORT];
  int *m_AIFS_BBuf[AIOUTPUT_BUF_NUM][AIFA_MAX_FD_SUPPORT];
  int *m_AIFS_YBuf[AIOUTPUT_BUF_NUM][AIFA_MAX_FD_SUPPORT];
  int32_t m_i4FS_bufSize;
  int32_t m_i4FS_dumpSize;
  int32_t m_i4FS_LabelbufSize;
  MUINT32 m_i4FS_bufIndex;
  unsigned char* m_AIGA_OutBuf[AIOUTPUT_BUF_NUM];
  int32_t m_i4GA_bufSize;
  MUINT32 m_i4GA_bufIndex;
  void* m_pP1ggmParam;
  vpu_buff_info_t vpubuff_info;  // AISA vpu buf
  int32_t m_IONsize;
  int32_t m_i4AWBNvramIdx;
  int32_t m_i4MaxFPS;
  int32_t m_i4RealFPS;
  MUINT32 m_u4ExposureTime;
  int32_t m_i4Ori;
  std::mutex m_AI3A_Mtx;
  std::mutex m_AI3AO_Mtx;
  std::mutex m_aiseg_output_mtx;
  std::vector<int64_t> ai3ao_release_id;
  std::vector<int64_t> aisa_ai3ao_id;
  std::vector<int64_t> aifa_ai3ao_id;
  int32_t m_i4ai3ao_size_w;
  int32_t m_i4ai3ao_size_h;
  int32_t m_bAdbAIAWBenable;
  // FeatureDB Util member
  feature_all_Param m_Featurebuff;
  FeatureUtil_Helper m_FeatureHelper;
  FeatureUtil_FuncSet m_FeatureFuncSet;
  MBOOL m_FeatureDBINITFlag;
  int32_t m_i4ReadFeatureDbRes;
  int32_t m_i4ManualOrientation;
  int32_t m_i4ManualOrientationEnable;
  int32_t m_i4orientation;
  int32_t m_i4ManualAIAWB;
  int32_t m_sensorcal[28];
  int32_t m_i4AovEnable;
  // FD info
  MBOOL m_fd_enable;
  void* m_faces;
  int32_t m_fd_area_cnt;
  // aifs_fd_meter_area_t fd_area[AIFS_MAX_FD_METER_AREAS];
  aiseg_fd_area_t fd_area[AISEG_MAX_FD_METER_AREAS];
  int32_t m_genderNum;
  int32_t m_poseNum;
  int32_t m_landmarkNum;
  // TG size
  int32_t m_i4tg_size_w;
  int32_t m_i4tg_size_h;
  ai3ao_crop_t m_ai3ao_crop;
  // AIFA db param
  int32_t m_i4support_fd_num;
  int32_t m_i4support_fd_range;
  int32_t m_i4fd_precheck_num;
  int32_t m_i4fdwinMinSize[3];
  int32_t m_i4fdwinLeftPadding[6];
  int32_t m_i4fdwinRightPadding[6];
  int32_t m_i4fdwinTopPadding[6];
  int32_t m_i4fdwinBottomPadding[6];
  // APU query
  int32_t m_i4queueLen;
  // AISA/AIGA run status
  int32_t m_i4aisa_run;

  IAisegListener* m_aiseg_listener;
  p1ggm_output_t m_p1ggm_out;
  std::shared_ptr<std::vector<unsigned char>> m_aiseg_outbuf;
  unsigned char* m_aiseg_testbuf;
  BOOL m_ndd_enable;
  uint32_t m_dump_count;
  int32_t m_i4suspend;
  sem_t m_sem_suspend;
  void* m_p_cap_param;
  std::mutex m_cap_mtx;

  // ME info
#if ME_ENABLE
  std::shared_ptr<MECli> m_sp_me_cli;
#endif
  aiseg_me_result_t m_me_result;
  bool is_wait_finish_notified;
  int32_t m_cache_hit;
  int32_t m_cache_fps;
  int32_t m_p1_map_num;
  int32_t m_p2_map_num;
  int32_t m_is_skip;

  aiseg_buf_t m_map_ndd[AISEG_MAP_INDEX_NUM];
  unsigned char* m_ndd_OutBuf[AISEG_MAP_INDEX_NUM][AIOUTPUT_BUF_NUM];

  int32_t m_lib_status;
  // test mode
  int32_t m_test_mode;
  int32_t m_test_dropframe;
  int32_t m_test_initfail;
};

#endif  // FEATURE_COMMON_AISEG_AISEG_MGR_H_
