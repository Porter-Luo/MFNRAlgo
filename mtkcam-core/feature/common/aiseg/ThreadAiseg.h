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

/**
 * @file IThreadAI3A.h
 * @brief Declarations of Abstraction of thread of AISEG
 */
#ifndef FEATURE_COMMON_AISEG_THREADAISEG_H_
#define FEATURE_COMMON_AISEG_THREADAISEG_H_

#include <aiseg_common.h>

#include <mtkcam-interfaces/def/UITypes.h>
#include <mtkcam-interfaces/utils/std/Log.h>

#include <aisa_if.h>

// feature db
#include <feature_ctrl_if.h>

#include <memory>
#include <vector>

typedef enum {
  AI3A_THREAD_SEG,
  AI3A_THREAD_E2E,
  AI3A_THREAD_FS,
  AI3A_THREAD_MAX,
} AI3A_Thread;

typedef enum {
  AI3A_STATE_READYTOINIT,
  AI3A_STATE_INIT,
  AI3A_STATE_PROCESS,
  AI3A_STATE_READY,
  AI3A_STATE_RUN,
  AI3A_STATE_UNINIT,
  AI3A_STATE_WAIT_UNINIT,
  AI3A_STATE_INIT_FAIL,
  AI3A_STATE_MAX,
} AI3A_STATE;

struct vpu_buff_info_t {
  int ion_drv_handle;
  int crzo_fd;
  void* crzobuff;
  int pp_fd;
  void* ppbuff;
};

struct AIInfo_T {
  int32_t i4SensorDev;
  int32_t i4SensorIdx;
  uint64_t u4MagicNum;  // MW frame number
  int32_t i4MasterIdx;
  AI3A_STATE eSaState;
  AI3A_STATE eGaState;
  AI3A_STATE eFsState;
  void* p_aimember;         // AIGA lib param
  void* p_param;            // AISA lib param
  void* p_aifs_member;      // AIFS lib param
  aiseg_buf_t semantic_ndd;
  aiseg_buf_t person_ndd;
  unsigned char* p_sa_buf;  // AISA output buf
  unsigned char* p_sa_buf2;  // AISA output buf2 for person map
  unsigned char* p_sa_ndd_buf;  // for capture ndd
  unsigned char* p_sa_ndd_buf2;  // for capture ndd
  unsigned char* p_ga_buf;   // AIGA output buf
  unsigned char* p_fs_buf;   // AIFS output buf
  int *p_fs_r_buf[AIFA_MAX_FD_SUPPORT];  // AIFS label R buf
  int *p_fs_g_buf[AIFA_MAX_FD_SUPPORT];  // AIFS label G buf
  int *p_fs_b_buf[AIFA_MAX_FD_SUPPORT];  // AIFS label B buf
  int *p_fs_y_buf[AIFA_MAX_FD_SUPPORT];  // AIFS label Y buf

  int32_t i4_sa_bufSize;
  int32_t i4_sa_maxbufSize;
  int32_t i4_ga_bufSize;
  int32_t i4_fs_bufSize;
  int32_t i4_fs_maxbufSize;
  int32_t i4_fs_labelSize;
  vpu_buff_info_t vpubuff_info;  // AISA vpu buf
  crop_t rCRZCfg;     // ai3ao dma setting
  crop_t ai3ao_crop;  // ai3ao crop setting
  int32_t i4Orientation;
  int32_t i4DumpdbgEnable;
  unsigned char* p_dbg_out;
  int32_t i4_dbg_size;
  uint32_t u4ISO;
  int64_t ai3ao_id;  // same to ai3ao request id
  // AA config
  int32_t i4windownum_x;
  int32_t i4windownum_y;
  int32_t i4aaoStride;
  int32_t i4linearmode;
  int32_t sensorcal[28];
  int32_t i4SA_model;
  int32_t i4GA_model;
  int32_t i4FS_model;
  int32_t i4SA_cap_model;
  // FD info
  bool fd_enable;
  void* faces;
  // AIFA
  int32_t support_fd_num;
  int32_t support_fd_range;
  // stat
  void* hls_aao;
  std::shared_ptr<const std::vector<uint8_t>> ga_sp;
  std::shared_ptr<const std::vector<uint8_t>> fa_sp;
  int32_t stat_size;
  int32_t tg_size_w;
  int32_t tg_size_h;
  uint32_t aao_magic_num;
  aiseg_fd_area_t fd_area[AISEG_MAX_FD_METER_AREAS];
  int32_t fd_area_cnt;
  int32_t genderNum;
  int32_t poseNum;
  int32_t landmarkNum;
  // aifa db param
  int32_t fd_precheck_num;
  int32_t fdwinMinSize[3];
  int32_t fdwinLeftPadding[6];
  int32_t fdwinRightPadding[6];
  int32_t fdwinTopPadding[6];
  int32_t fdwinBottomPadding[6];
  feature_all_Param db_param;

  uint64_t r_avg_sum;
  uint64_t gr_avg_sum;
  uint64_t gb_avg_sum;
  uint64_t b_avg_sum;
  void* me_result;
  std::shared_ptr<aiseg_map_t> map_sp;
  int32_t fps;  // aisa current fps
  int32_t segcache_hit;
  int32_t motionpixel;
  int32_t me_valid;

  // p1/p2 FOV crop setting
  crop_t p1_crop;
  aiseg_map_buf_t map_buf[AISEG_MAP_INDEX_NUM];
  aiseg_buf_t map_ndd[AISEG_MAP_INDEX_NUM];

  int32_t p1_map_num;
  int32_t p2_map_num;
  // lib status
  int32_t* lib_status;
  // for capture
  int32_t semantic_class_ver;
  int32_t person_class_ver;
  // person detection
  aiseg_detinfo_t det_info;
  NSCam::MRect yuv_crop;
};

struct AIOut_T {
  aiseg_buf_t semantic_ndd;
  aiseg_buf_t person_ndd;
};

class ThreadAISEG {
 public:
  static ThreadAISEG* createInstance(unsigned char* buf,
                                    AI3A_Thread i4AI3A_Thread,
                                    AIInfo_T rAIInfo);
  static ThreadAISEG* getInstance(ThreadAISEG* threadAISEG);
  virtual bool destroyInstance() = 0;
  virtual int32_t getQueueLen(AI3A_Thread i4AI3A_Thread, void* param);
  virtual bool postCmd(unsigned char* buf,
                        AI3A_Thread i4AI3A_Thread,
                        AIInfo_T rAIInfo) = 0;
  static bool doAISeg(AIInfo_T& rAIInfo);
  static void* doAISeg_init(AIInfo_T& rAIInfo, AIOut_T& rAIOut);
  static bool doAISeg_run(AIInfo_T& rAIInfo);
  static bool doAISeg_deinit(AIInfo_T& rAIInfo);
  static bool suspend(void* param);
  static bool calcCropRation(crop_t& in, aisa_map_t& out);
  static bool prepareInit(AIInfo_T& rAIInfo, aisa_input_t& rinput_info,
    aisa_output_t& aisa_output);
  static bool prepareRun(AIInfo_T& rAIInfo,
    aisa_runtime_info_t& aisa_runtime_info, aisa_output_t& aisa_output);
  static bool setFDinfo(aiseg_fd_area_t& fd_aiseg,
    aips_fd_meter_area_t& fd_lib);
  virtual ~ThreadAISEG() {}
};

static ThreadAISEG* pSAObj;
static ThreadAISEG* pGAObj;
static ThreadAISEG* pFSObj;


#endif  // FEATURE_COMMON_AISEG_THREADAISEG_H_
