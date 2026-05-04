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

#ifndef AAA_COMMON_AI3A_MGR_AI3A_MGR_H_
#define AAA_COMMON_AI3A_MGR_AI3A_MGR_H_

#include <ai3a_mgr/IThreadAI3A.h>
#include <ai3a_mgr/ai3a_mgr_if.h>
#include <pthread.h>
#include <stdlib.h>
#include <string.h>
#include <tuning/awb_flow_custom.h>
#include <aifs_if.h>
#include <segcache_if.h>

// for NVRAM
#include <nvbuf_util.h>

// Face seg
#include <faces.h>

#include <semaphore.h>

// for systrace
#include <aaa_trace.h>
#include <mtkcam-interfaces/utils/std/Trace.h>

// for sensor
#include <math.h>
#include <mtkcam-interfaces/utils/sys/SensorProvider.h>

#include <sys/mman.h>
#include <sys/stat.h>

#include <sys/system_properties.h>

// for AEtarget mode
#include <mtkcam-interfaces/aaa/ae/ae_param.h>

#include <awb_param.h>
#include <memory>
#include <vector>

// using namespace NSCam::Utils;

#define AIOUTPUT_BUF_NUM 3
#define AIINPUT_BUF_NUM 2

// #define SRC_SIZE_IMAGE (640*480*2)
#define VPU_OUTPUT_SIZE (256 * 256 * 4)

#define DUMPINFO_AISA 2  // orientation, magic num
#define DUMPINFO_SIZE 14  // compatible for 6s

#define DUMPINFO_AIFA 7  // fixed size
#define DUMPINFO_FD_INFO 6  // for AIFA


// namespace NS3Av3 {

struct Ori_T {
  MINT32 i4SensorOrientation;  // MTK_SENSOR_INFO_ORIENTATION
  MUINT8 i4Facing;             // MTK_SENSOR_INFO_FACING
};

struct P1GGM_SETTING_T {
  MINT32 i4GGMtable[P1GGM_TBL_SIZE];
};
/*
struct AIAWB_INFO_T {
  MINT32 i4SensorDev;
  // GA
  MINT32 i4GAenable;
  MUINT32 u4MagicNum_GA;
  MVOID* p_ga_buf;
  MINT32 i4ga_bufsize;
  // SA
  MINT32 i4SAenable;
  MUINT32 u4MagicNum_SA;
  MUINT32 i4orientation;
  MVOID* p_sa_buf;
  MINT32 i4sa_bufsize;
  MINT32 i4sa_dumpsize;
  MINT32 i4OutputValid;
  // FS
  MVOID* p_fs_buf;
  MINT32 i4fs_bufsize;
};
*/
struct AIAWB_DUMP_T {
  // GA
  MVOID* p_ga_buf;
  MINT32 i4ga_bufsize;
  // SA
  MVOID* p_sa_buf;
  MINT32 i4sa_bufsize;
  MUINT32 u4MagicNum_SA;
  MUINT32 i4orientation;
  // rrzcfg_t rRRZCfg;
  // crzcfg_t rCRZCfg;
};

struct AI3A_RUNTIME_INFO_T {
  MINT32 i4LV;
  MINT32 i4ISO;
};

struct AITHREAD_CTRL_T {
  MINT32 enable;
  MBOOL adb_disable;
  AI3A_STATE state;
  MINT32 skipframe_ref;
  MINT32 skipframe;
  MINT32 dropframe;
  MINT32 runtime_enable;
  MINT32 runtime_count;
  MINT32 runtime_skip;
  MINT32 runtime_iso_thr;
  MINT32 runtime_cnt_thr;
  MINT32 cap_fps;
  MINT32 pv_fps;
  MINT32 queue_len;
  sem_t sem_stop;
  std::mutex state_mtx;
  MINT32 cache_status;
  MINT32 cache_enable;
  MINT32 cache_hit;
  MINT32 run_status;  //  0: no update, 1: running, 2: skip
  MINT32 update_result;
};

class Ai3aMgr {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Ctor/Dtor.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  Ai3aMgr(Ai3aMgr const&);
  Ai3aMgr& operator=(Ai3aMgr const&);

 public:
  explicit Ai3aMgr(MINT32 const i4SensorIndex);
  ~Ai3aMgr();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  static Ai3aMgr* getInstance(MINT32 i4SensorIdx);
  //   MBOOL init(MINT32 i4SensorDev, MINT32 i4SensorIdx);
  //   MBOOL uninit();
  //   MBOOL start();
  //   MBOOL stop();
  int32_t Init(const ai3a_init_info_t& ai3a_init_info);
  int32_t Uninit(const ai3a_uninit_info_t& ai3a_uninit_info);
  int32_t Start(const ai3a_start_info_t& ai3a_start_info);
  int32_t Stop(const ai3a_stop_info_t& ai3a_stop_info);

  int32_t Config(const ai3a_config_info_t& ai3a_config_info);
  int32_t LightWeightReConfig(const ai3a_config_info_t& ai3a_config_info);
  int32_t SetParam(const ai3a_input_info_t& ai3a_input_info);
  int32_t DoCalculation(const ai3a_calc_info_t& ai3a_calc_info);
  int32_t GetResult(std::vector<uint8_t>* const output);
  int32_t AI3ACtrl(EAI3Actrl_enum cmd, void* p_in, void* p_out);
  int32_t GetStaticInfo(ai3a_static_info* static_info);
  int32_t ManualSetOrientation(const int32_t enable,
                                    const int32_t orientation);
  int32_t ManualSetAIAWB(const int32_t manual, const int32_t enable);
  int32_t MEdbInit(const ai3a_init_info_t& ai3a_init_info);
  int32_t MEStart(const ai3a_start_info_t& ai3a_start_info);
  int32_t MEInit(const ai3a_calc_info_t& ai3a_calc_info);
  int32_t MEStop(const ai3a_stop_info_t& ai3a_stop_info);
  int32_t MERun(const ai3a_calc_info_t& ai3a_calc_info);
  int32_t getAi3aIspInfo(ai3a_isp_info_t &ai3a_isp_info);
  static MBOOL dumpBuf(char* fileName,
                       char* folderName,
                       void* pBuf,
                       MUINT32 u4Size);
  MBOOL dumpAISA(char* fileName, char* folderName, void* pBuf, MUINT32 u4Size);
  MBOOL setP1GGMInfo(const p1ggm_ae_info_t& rP1GGM_AEinfo);
  MBOOL setYUVInfo(unsigned char* yuvBuf, AIInfo_T& rAIInfo);
  MBOOL setAAOInfo(unsigned char* aaoBuf, AIInfo_T& rAIInfo);
  MBOOL setFSInfo(unsigned char* yuvBuf, AIInfo_T& rAIInfo);
  MBOOL setAIAWBInfo(AI3A_Thread rAI3A_thread,
                     AIAWB_INFO_T rAIAWBInfo,
                     AIInfo_T& rAIInfo,
                     void* p_ai);
  MBOOL doErrorHandling(AI3A_Thread rAI3A_thread,
                        AIAWB_INFO_T rAIAWBInfo,
                        AIInfo_T& rAIInfo,
                        void* p_ai);
  MBOOL getP1GGMSetting(P1GGM_SETTING_T& GGMsetting);
  MBOOL calculateRotateDegree(MINT32& Rot);
  MBOOL setOriInfo(Ori_T& rOri);
  MBOOL initBuf(AI3A_Thread rAI3A_thread, AIInfo_T& rAIInfo);
  MBOOL uninitBuf(AI3A_Thread rAI3A_thread);
  MBOOL getAIAWBDumpInfo(MINT32 magicNum, AIAWB_DUMP_T& rAIAWBDumpInfo);
  MBOOL setMaxFPS(MINT32 i4MaxFPS);
  MBOOL setExposureTime(MUINT32 u4ExposureTime);
  MBOOL getAi3aRuntimeEnable(AITHREAD_CTRL_T& rAIthrd_ctrl, AIInfo_T rAIInfo);
  MBOOL setAETargetMode(eAETargetMODE mode);
  // MINT32 getQueueLen();
  MBOOL preprocess(const aao_raw_data* aaoBuf);
  MBOOL AI3AO_release(AI3A_Thread rAI3A_thread, uint64_t ai3ao_id);
  MBOOL AI3AO_used(AI3A_Thread rAI3A_thread, uint64_t ai3ao_id);
  MBOOL setFDInfo(MVOID* a_sFaces, MINT32 i4tgwidth, MINT32 i4tgheight);
  MINT32 calSkipFrame(MINT32 real_fps, MINT32 target_fps);
  MINT32 savePreOutput();
  MINT32 getPreOutput();
  MINT32 clearPreOutput();

  ThreadAI3A* m_pThreadAI3A_Seg;
  ThreadAI3A* m_pThreadAI3A_E2E;
  ThreadAI3A* m_pThreadAI3A_FS;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Private function
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  int32_t readAIFeatureDB(const ai3a_start_info_t& ai3a_start_info);
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data member
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  AITHREAD_CTRL_T aisa_thrd;
  AITHREAD_CTRL_T aiga_thrd;
  AITHREAD_CTRL_T aifs_thrd;
  MINT32 m_i4sensor_idx;
  MINT32 m_i4MasterIdx;
  MINT32 m_i4SensorDev;
  MINT32 m_i4DgbLog;
  MINT32 m_i4LogLevel;
  MINT32 m_i4DbgCatEnable;
  MINT32 m_i4DumpCrzoEnable;
  MINT32 m_i4DumpdbgEnable;
  MINT32 m_i4DumpMapEnable;
  MINT32 m_i4DumpAISAbinEnable;
  MINT32 m_i4DumpGaOutEnable;
  MINT32 m_i4DumpFaOutEnable;
  MINT32 m_i4NDDDumpAISAEnable;
  MINT32 m_i4NDDDumpAIGAEnable;
  MINT32 m_i4AAAtraceEnable;
  MINT32 m_i4P1GGM_Enable;
  AIInfo_T m_rAIInfo;
  AIInfo_T m_rAIInfo_Runtime;
  AWB_STAT_INFO_T m_rAWBStatInfo;
  p1ggm_ae_info_t m_rP1GGM_AEInfo;
  P1GGM_SETTING_T m_rP1GGMsetting;
  AIAWB_INFO_T m_rAIAWBInfo;
  unsigned char* m_yuvBuf;
  void* m_pAimember;
  void* m_pParam;
  void* m_pAifsmember;
  std::shared_ptr<NSCam::Utils::SensorProvider> mpSensorProvider;
  MINT32 m_i4SensorRot;
  MINT32 m_i4SensorFacing;
  unsigned char* m_AISA_OutBuf[AIOUTPUT_BUF_NUM];
  MINT32 m_i4SA_bufSize;
  MINT32 m_i4SA_dumpSize;
  MUINT32 m_i4SA_bufIndex;
  unsigned char* m_AIFS_OutBuf[AIOUTPUT_BUF_NUM];
  int *m_AIFS_RBuf[AIOUTPUT_BUF_NUM][AIFA_MAX_FD_SUPPORT];
  int *m_AIFS_GBuf[AIOUTPUT_BUF_NUM][AIFA_MAX_FD_SUPPORT];
  int *m_AIFS_BBuf[AIOUTPUT_BUF_NUM][AIFA_MAX_FD_SUPPORT];
  int *m_AIFS_YBuf[AIOUTPUT_BUF_NUM][AIFA_MAX_FD_SUPPORT];
  MINT32 m_i4FS_bufSize;
  MINT32 m_i4FS_dumpSize;
  MINT32 m_i4FS_LabelbufSize;
  MUINT32 m_i4FS_bufIndex;
  unsigned char* m_AIGA_OutBuf[AIOUTPUT_BUF_NUM];
  MINT32 m_i4GA_bufSize;
  MUINT32 m_i4GA_bufIndex;
  void* m_pP1ggmParam;
  vpu_buff_info_t vpubuff_info;  // AISA vpu buf
  MINT32 m_IONsize;
  MINT32 m_i4AWBNvramIdx;
  MINT32 m_i4MaxFPS;
  MINT32 m_i4RealFPS;
  MUINT32 m_u4ExposureTime;
  MINT32 m_i4Ori;
  MINT32 m_i4SA_model;
  MINT32 m_i4GA_model;
  MINT32 m_i4FS_model;
  eAETargetMODE m_eAETargetMode;
  std::mutex m_AI3A_Mtx;
  std::mutex m_AI3AO_Mtx;
  std::vector<uint64_t> ai3ao_release_id;
  std::vector<uint64_t> aisa_ai3ao_id;
  std::vector<uint64_t> aifa_ai3ao_id;
  MINT32 m_i4ai3ao_size_w;
  MINT32 m_i4ai3ao_size_h;
  MINT32 m_bAdbAIAWBenable;
  ai3a_static_info m_ai3a_static_info;
  // FeatureDB Util member
  FeatureUtil_Handle m_FeatureHandle;
  feature_all_Param m_Featurebuff;
  FeatureUtil_Helper m_FeatureHelper;
  FeatureUtil_FuncSet m_FeatureFuncSet;
  MBOOL m_FeatureDBINITFlag;
  MINT32 m_i4ReadFeatureDbRes;
  MINT32 m_i4ManualOrientation;
  MINT32 m_i4ManualOrientationEnable;
  MINT32 m_i4ManualAIAWB;
  MINT32 m_sensorcal[28];
  MINT32 m_i4AovEnable;
  // FD info
  MBOOL m_fd_enable;
  void* m_faces;
  MINT32 m_fd_area_cnt;
  // aifs_fd_meter_area_t fd_area[AIFS_MAX_FD_METER_AREAS];
  ai3a_fd_area_t fd_area[AI3A_MAX_FD_METER_AREAS];
  MINT32 m_genderNum;
  MINT32 m_poseNum;
  MINT32 m_landmarkNum;
  // TG size
  MINT32 m_i4tg_size_w;
  MINT32 m_i4tg_size_h;
  ai3ao_t m_ai3ao_crop;
  // AIFA db param
  MINT32 m_i4support_fd_num;
  MINT32 m_i4support_fd_range;
  MINT32 m_i4fd_precheck_num;
  MINT32 m_i4fdwinMinSize[3];
  MINT32 m_i4fdwinLeftPadding[6];
  MINT32 m_i4fdwinRightPadding[6];
  MINT32 m_i4fdwinTopPadding[6];
  MINT32 m_i4fdwinBottomPadding[6];
  // APU query
  MINT32 m_i4queueLen;
  // AISA/AIGA run status
  MINT32 m_i4aisa_run;
  // default AI output
  fs_output_t m_pre_fs_output;
  unsigned char* m_pre_AIFS_OutBuf;
  int *m_pre_AIFS_RBuf[AIFA_MAX_FD_SUPPORT];
  int *m_pre_AIFS_GBuf[AIFA_MAX_FD_SUPPORT];
  int *m_pre_AIFS_BBuf[AIFA_MAX_FD_SUPPORT];
  int *m_pre_AIFS_YBuf[AIFA_MAX_FD_SUPPORT];

  ai3a_me_result_t m_me_result;
  void* m_segcache_param;
  segcache_input_t m_segcache_in;
  segcache_output_t m_segcache_out;
  segcache_runtime_info_t m_segcache_runtime_info;
  eSEGCACHE_RETURN_CODE m_segcache_ret;
};

// };      //  namespace NS3Av3
#endif  // AAA_COMMON_AI3A_MGR_AI3A_MGR_H_
