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
 * @brief Declarations of Abstraction of thread of AI3A
 */
#ifndef AAA_COMMON_AI3A_MGR_ITHREADAI3A_H_
#define AAA_COMMON_AI3A_MGR_ITHREADAI3A_H_

#include <tuning/awb_flow_custom.h>

#include <mtkcam-interfaces/def/UITypes.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <memory>
#include <vector>

#include "mtkcam-core/aaa/common/include/aaa_mgr_public_if.h"

// remove copy crzo buffer
// #include <mtkcam/aaa/aaa_hal_common.h>

// namespace NS3Av3 {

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

/*
struct RRZCfg_T {
  NSCam::MSize mDstSize;   // w/h of out image which's on dram
  NSCam::MRect mCropRect;  // crop image in TG coordinate axis(before scaler)
};

struct CRZCfg_T {
  NSCam::MSize mDstSize;   // w/h of out image which's on dram
  NSCam::MRect mCropRect;  // crop image in TG coordinate axis(before scaler)
  NSCam::MSize mImgSize;   // max img size
};
*/
struct vpu_buff_info_t {
  int ion_drv_handle;
  int crzo_fd;
  void* crzobuff;
  int pp_fd;
  void* ppbuff;
};

struct AIInfo_T {
  MINT32 i4SensorDev;
  MINT32 i4SensorIdx;
  MUINT32 u4MagicNum;
  MINT32 i4MasterIdx;
  AI3A_STATE eSaState;
  AI3A_STATE eGaState;
  AI3A_STATE eFsState;
  void* p_aimember;         // AIGA lib param
  void* p_param;            // AISA lib param
  void* p_aifs_member;      // AIFS lib param
  unsigned char* p_sa_buf;  // AISA output buf
  unsigned char* p_ga_buf;  // AIGA output buf
  unsigned char* p_fs_buf;  // AIFS output buf
  int *p_fs_r_buf[AIFA_MAX_FD_SUPPORT];  // AIFS label R buf
  int *p_fs_g_buf[AIFA_MAX_FD_SUPPORT];  // AIFS label G buf
  int *p_fs_b_buf[AIFA_MAX_FD_SUPPORT];  // AIFS label B buf
  int *p_fs_y_buf[AIFA_MAX_FD_SUPPORT];  // AIFS label Y buf

  MINT32 i4_sa_bufSize;
  MINT32 i4_ga_bufSize;
  MINT32 i4_fs_bufSize;
  MINT32 i4_fs_labelSize;
  vpu_buff_info_t vpubuff_info;  // AISA vpu buf
  // rrzcfg_t rRRZCfg;
  ai3ao_t rCRZCfg;
  MINT32 i4Orientation;
  MINT32 i4DumpdbgEnable;
  unsigned char* p_dbg_out;
  MINT32 i4_dbg_size;
  MUINT32 u4ISO;
  uint64_t ai3ao_id;
  // AA config
  MINT32 i4windownum_x;
  MINT32 i4windownum_y;
  MINT32 i4aaoStride;
  MINT32 i4linearmode;
  MINT32 sensorcal[28];
  MINT32 i4SA_model;
  MINT32 i4GA_model;
  MINT32 i4FS_model;
  // FD info
  MBOOL fd_enable;
  void* faces;
  // AIFA
  MINT32 support_fd_num;
  MINT32 support_fd_range;
  // stat
  void* hls_aao;
  std::shared_ptr<const std::vector<uint8_t>> ga_sp;
  std::shared_ptr<const std::vector<uint8_t>> fa_sp;
  MINT32 stat_size;
  MINT32 tg_size_w;
  MINT32 tg_size_h;
  uint32_t aao_magic_num;
  void* fd_area;
  MINT32 fd_area_cnt;
  MINT32 genderNum;
  MINT32 poseNum;
  MINT32 landmarkNum;
  // aifa db param
  MINT32 fd_precheck_num;
  MINT32 fdwinMinSize[3];
  MINT32 fdwinLeftPadding[6];
  MINT32 fdwinRightPadding[6];
  MINT32 fdwinTopPadding[6];
  MINT32 fdwinBottomPadding[6];
};

class ThreadAI3A {
 public:
  static ThreadAI3A* createInstance(unsigned char* buf,
                                    AI3A_Thread i4AI3A_Thread,
                                    AIInfo_T rAIInfo,
                                    AWB_STAT_INFO_T rAWBStatInfo);
  static ThreadAI3A* getInstance(ThreadAI3A* threadAI3A);
  virtual MBOOL destroyInstance() = 0;
  virtual MBOOL getQueueLen(AI3A_Thread i4AI3A_Thread, void* param);
  virtual MBOOL postCmd(unsigned char* buf,
                        AI3A_Thread i4AI3A_Thread,
                        AIInfo_T rAIInfo,
                        AWB_STAT_INFO_T rAWBStatInfo) = 0;
  virtual MBOOL waitFinished(AI3A_Thread i4AI3A_Thread);
  virtual ~ThreadAI3A() {}
};

static ThreadAI3A* pSAObj;
static ThreadAI3A* pGAObj;
static ThreadAI3A* pFSObj;

// };  // namespace NS3Av3

#endif  // AAA_COMMON_AI3A_MGR_ITHREADAI3A_H_
