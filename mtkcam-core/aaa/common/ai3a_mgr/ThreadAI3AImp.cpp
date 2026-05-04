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
#define LOG_TAG "ThreadAI3A"

#include "IThreadAI3A.h"

#include <pthread.h>

#include <aiga_if.h>
#include <aisa_if.h>
#include <aifs_if.h>
#include <mtkcam-core/aaa/aaahal/source/Hal3A/utils/property_utils.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
// Properties
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/perfCtrl/ICam3PerfCtrl.h>

#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

// #include <ion/ion.h>                // Android standard ION api
// #include <linux/ion_drv.h>
// #include <ion.h> // interface for mtk ion
// #include <utilImageBuffer.h>

#include <semaphore.h>

// thread
#include <sys/prctl.h>

#include <ai3a_mgr.h>

// FD info
#include <faces.h>

#include <algorithm>

#define CLAMP(x, min, max) \
  (((x) > (max)) ? (max) : (((x) < (min)) ? (min) : (x)))

#define AI3AIMP_LOG(fmt, arg...)                                   \
  do {                                                             \
    if (1) {                                                       \
      CAM_ULOGD(NSCam::Utils::ULog::MOD_AISEG_BASIC, fmt, ##arg); \
    } else {                                                       \
      CAM_ULOGD(NSCam::Utils::ULog::MOD_AISEG_BASIC, fmt, ##arg); \
    }                                                              \
  } while (0)

// namespace NS3Av3 {

// aifs_fd_meter_area_t fd_area[AIFS_MAX_FD_METER_AREAS];

class ThreadAI3AImp : public ThreadAI3A {
 public:
  virtual MBOOL destroyInstance();
  virtual MBOOL getQueueLen(AI3A_Thread i4AI3A_Thread, void* param);
  virtual MBOOL postCmd(unsigned char* buf,
                        AI3A_Thread i4AI3A_Thread,
                        AIInfo_T rAIInfo,
                        AWB_STAT_INFO_T rAWBStatInfo);
  virtual MBOOL waitFinished(AI3A_Thread i4AI3A_Thread);
  ThreadAI3AImp(unsigned char* buf,
                AI3A_Thread i4AI3A_Thread,
                AIInfo_T rAIInfo,
                AWB_STAT_INFO_T rAWBStatInfo);
  virtual ~ThreadAI3AImp();

 private:
  pthread_t m_rAISAThread;
  pthread_t m_rAIGAThread;
  pthread_t m_rAIFSThread;
  sem_t sem_AISA;
  sem_t sem_AIGA;
  sem_t sem_AIFS;
  static MVOID* sendRequest_Seg(MVOID*);
  static MVOID* sendRequest_E2E(MVOID*);
  static MVOID* sendRequest_FS(MVOID*);

  AIInfo_T m_rAIInfo;
  AWB_STAT_INFO_T m_rAWBStatInfo;
  // char                        *m_p_aao_stat;
  char* m_p_yuv_stat;
  MINT32 m_i4HDRsupport;
  void* p_aiga_member;
  void* p_param;
  void* p_aifs_member;
};

ThreadAI3A* ThreadAI3A::createInstance(unsigned char* buf,
                                       AI3A_Thread i4AI3A_Thread,
                                       AIInfo_T rAIInfo,
                                       AWB_STAT_INFO_T rAWBStatInfo) {
  // CAM_LOGD("[%s] i4AI3A_Thread(%d) ", __FUNCTION__,i4AI3A_Thread);
  switch (i4AI3A_Thread) {
    case AI3A_THREAD_SEG:
      pSAObj = new ThreadAI3AImp(buf, i4AI3A_Thread, rAIInfo, rAWBStatInfo);
      AI3AIMP_LOG("[%s] i4AI3A_Thread(%d) %p ", __FUNCTION__, i4AI3A_Thread,
                  pSAObj);
      return pSAObj;
      break;

    case AI3A_THREAD_E2E:
      pGAObj = new ThreadAI3AImp(buf, i4AI3A_Thread, rAIInfo, rAWBStatInfo);
      AI3AIMP_LOG("[%s] i4AI3A_Thread(%d) %p ", __FUNCTION__, i4AI3A_Thread,
                  pGAObj);
      return pGAObj;
      break;

    case AI3A_THREAD_FS:
      pFSObj = new ThreadAI3AImp(buf, i4AI3A_Thread, rAIInfo, rAWBStatInfo);
      AI3AIMP_LOG("[%s] i4AI3A_Thread(%d) %p ", __FUNCTION__, i4AI3A_Thread,
                  pFSObj);
      return pFSObj;
      break;

    default:
      return NULL;
      break;
  }
}

ThreadAI3A* ThreadAI3A::getInstance(ThreadAI3A* threadAI3A) {
  return threadAI3A;
}

MBOOL
ThreadAI3AImp::destroyInstance() {
  delete this;
  return MTRUE;
}

MINT32
ThreadAI3AImp::getQueueLen(AI3A_Thread i4AI3A_Thread, void* param) {
  MINT32 len = 0;

  if (param != NULL) {
    switch (i4AI3A_Thread) {
      case AI3A_THREAD_SEG:
        len = aisa_getQueueLen(param);
        break;

      case AI3A_THREAD_E2E:
        len = aiga_getQueueLen(param);
        break;

      case AI3A_THREAD_FS:
        len = aifs_query_apu(param);
        break;

      default:
        break;
    }
    return len;
  } else {
    AI3AIMP_LOG("[%s] param is NULL", __FUNCTION__);
    return 0;
  }
}

MBOOL
ThreadAI3AImp::postCmd(unsigned char* buf,
                       AI3A_Thread i4AI3A_Thread,
                       AIInfo_T rAIInfo,
                       AWB_STAT_INFO_T rAWBStatInfo) {
  m_rAWBStatInfo = rAWBStatInfo;
  // m_rAIInfo = rAIInfo;
  m_rAIInfo.i4SensorDev = rAIInfo.i4SensorDev;
  m_rAIInfo.i4SensorIdx = rAIInfo.i4SensorIdx;
  m_rAIInfo.u4MagicNum = rAIInfo.u4MagicNum;
  m_rAIInfo.i4MasterIdx = rAIInfo.i4MasterIdx;
  m_rAIInfo.u4ISO = rAIInfo.u4ISO;

  switch (i4AI3A_Thread) {
    case AI3A_THREAD_SEG:
      m_rAIInfo.i4windownum_x = rAIInfo.i4windownum_x;
      m_rAIInfo.i4windownum_y = rAIInfo.i4windownum_y;
      m_rAIInfo.i4SA_model = rAIInfo.i4SA_model;
      m_rAIInfo.eSaState = rAIInfo.eSaState;
      m_rAIInfo.p_param = rAIInfo.p_param;    // AISA lib param
      m_rAIInfo.p_sa_buf = rAIInfo.p_sa_buf;  // AISA output buf
      m_rAIInfo.i4_sa_bufSize = rAIInfo.i4_sa_bufSize;
      m_rAIInfo.vpubuff_info = rAIInfo.vpubuff_info;  // AISA vpu buf
      m_rAIInfo.rCRZCfg = rAIInfo.rCRZCfg;
      m_rAIInfo.i4Orientation = rAIInfo.i4Orientation;
      m_rAIInfo.i4DumpdbgEnable = rAIInfo.i4DumpdbgEnable;
      m_rAIInfo.p_dbg_out = rAIInfo.p_dbg_out;
      m_rAIInfo.i4_dbg_size = rAIInfo.i4_dbg_size;
      m_p_yuv_stat = reinterpret_cast<char*>(buf);
      m_rAIInfo.aao_magic_num = rAIInfo.aao_magic_num;

      sem_post(&sem_AISA);
      // CAM_LOGD("[%s] after post : semAISA = %d, semAIGA = %d",
      // __FUNCTION__,sem_AISA,sem_AIGA);
      break;
    case AI3A_THREAD_E2E:
      m_rAIInfo.i4aaoStride = rAIInfo.i4aaoStride;
      m_rAIInfo.i4windownum_x = rAIInfo.i4windownum_x;
      m_rAIInfo.i4windownum_y = rAIInfo.i4windownum_y;
      m_rAIInfo.i4GA_model = rAIInfo.i4GA_model;
      m_rAIInfo.i4linearmode = rAIInfo.i4linearmode;
      for (int32_t idx = 0; idx < 28; idx++) {
        m_rAIInfo.sensorcal[idx] = rAIInfo.sensorcal[idx];
      }
      m_rAIInfo.eGaState = rAIInfo.eGaState;
      m_rAIInfo.p_aimember = rAIInfo.p_aimember;  // AIGA lib param
      m_rAIInfo.p_ga_buf = rAIInfo.p_ga_buf;      // AIGA output buf
      m_rAIInfo.i4_ga_bufSize = rAIInfo.i4_ga_bufSize;
      m_rAIInfo.hls_aao = rAIInfo.hls_aao;
      m_rAIInfo.ga_sp = rAIInfo.ga_sp;

      sem_post(&sem_AIGA);
      // CAM_LOGD("[%s] after post : semAISA = %d, semAIGA = %d",
      // __FUNCTION__,sem_AISA,sem_AIGA);
      break;
    case AI3A_THREAD_FS:
        m_rAIInfo.i4windownum_x = rAIInfo.i4windownum_x;
        m_rAIInfo.i4windownum_y = rAIInfo.i4windownum_y;
        m_rAIInfo.i4FS_model = rAIInfo.i4FS_model;
        m_rAIInfo.support_fd_range = rAIInfo.support_fd_range;
        m_rAIInfo.support_fd_num = rAIInfo.support_fd_num;
        m_rAIInfo.fd_precheck_num = rAIInfo.fd_precheck_num;

        for (int i = 0; i < MAX_FS_SUPPORT; i++) {
          m_rAIInfo.fdwinMinSize[i] = rAIInfo.fdwinMinSize[i];
          m_rAIInfo.fdwinLeftPadding[i] = rAIInfo.fdwinLeftPadding[i];
          m_rAIInfo.fdwinRightPadding[i] = rAIInfo.fdwinRightPadding[i];
          m_rAIInfo.fdwinTopPadding[i] = rAIInfo.fdwinTopPadding[i];
          m_rAIInfo.fdwinBottomPadding[i] = rAIInfo.fdwinBottomPadding[i];
        }

        m_rAIInfo.eFsState = rAIInfo.eFsState;
        m_rAIInfo.p_aifs_member = rAIInfo.p_aifs_member;
        m_rAIInfo.rCRZCfg = rAIInfo.rCRZCfg;
        m_rAIInfo.i4Orientation = rAIInfo.i4Orientation;
        m_rAIInfo.i4DumpdbgEnable = rAIInfo.i4DumpdbgEnable;
        m_rAIInfo.p_dbg_out = rAIInfo.p_dbg_out;
        m_rAIInfo.i4_dbg_size = rAIInfo.i4_dbg_size;
        m_p_yuv_stat = reinterpret_cast<char*>(buf);
        m_rAIInfo.vpubuff_info = rAIInfo.vpubuff_info;
        m_rAIInfo.hls_aao = rAIInfo.hls_aao;
        m_rAIInfo.fa_sp = rAIInfo.fa_sp;
        m_rAIInfo.stat_size = rAIInfo.stat_size;
        m_rAIInfo.aao_magic_num = rAIInfo.aao_magic_num;

        m_rAIInfo.fd_enable = rAIInfo.fd_enable;
        m_rAIInfo.faces = rAIInfo.faces;
        m_rAIInfo.fd_area = rAIInfo.fd_area;
        m_rAIInfo.fd_area_cnt = rAIInfo.fd_area_cnt;
        m_rAIInfo.genderNum = rAIInfo.genderNum;
        m_rAIInfo.poseNum = rAIInfo.poseNum;
        m_rAIInfo.landmarkNum = rAIInfo.landmarkNum;
        m_rAIInfo.p_fs_buf = rAIInfo.p_fs_buf;
        m_rAIInfo.support_fd_num = rAIInfo.support_fd_num;
        m_rAIInfo.support_fd_range = rAIInfo.support_fd_range;
        for (MINT32 fd_cnt = 0; fd_cnt < AIFA_MAX_FD_SUPPORT; fd_cnt++) {
          m_rAIInfo.p_fs_r_buf[fd_cnt] = rAIInfo.p_fs_r_buf[fd_cnt];
          m_rAIInfo.p_fs_g_buf[fd_cnt] = rAIInfo.p_fs_g_buf[fd_cnt];
          m_rAIInfo.p_fs_b_buf[fd_cnt] = rAIInfo.p_fs_b_buf[fd_cnt];
          m_rAIInfo.p_fs_y_buf[fd_cnt] = rAIInfo.p_fs_y_buf[fd_cnt];
        }

        sem_post(&sem_AIFS);
        // CAM_LOGD("[%s] after post : semAISA = %d, semAIGA = %d",
        // __FUNCTION__,sem_AISA,sem_AIGA);
        break;

    default:
      AI3AIMP_LOG("[%s] No matching AI3A thread", __FUNCTION__);
      break;
  }
  return MTRUE;
}

ThreadAI3AImp::ThreadAI3AImp(unsigned char* buf,
                             AI3A_Thread i4AI3A_Thread,
                             AIInfo_T rAIInfo,
                             AWB_STAT_INFO_T rAWBStatInfo)
    : m_rAISAThread(),
      m_rAIGAThread(),
      m_rAIFSThread(),
      sem_AISA(),
      sem_AIGA(),
      sem_AIFS() {
  m_rAWBStatInfo = rAWBStatInfo;

  switch (i4AI3A_Thread) {
    case AI3A_THREAD_SEG:
      sem_init(&(sem_AISA), 0, 0);
      m_p_yuv_stat = reinterpret_cast<char*>(buf);
      ::pthread_create(&m_rAISAThread, NULL, sendRequest_Seg, this);
      // CAM_LOGD("[%s][%d] semAISA = %d, semAIGA = %d",
      // __FUNCTION__,i4AI3A_Thread,sem_AISA,sem_AIGA);
      break;

    case AI3A_THREAD_E2E:
      sem_init(&(sem_AIGA), 0, 0);
      // m_p_aao_stat = reinterpret_cast<char *>(buf);
      ::pthread_create(&m_rAIGAThread, NULL, sendRequest_E2E, this);
      // CAM_LOGD("[%s][%d] semAISA = %d, semAIGA = %d",
      // __FUNCTION__,i4AI3A_Thread,sem_AISA,sem_AIGA);
      break;

    case AI3A_THREAD_FS:
      sem_init(&(sem_AIFS), 0, 0);
      m_p_yuv_stat = reinterpret_cast<char*>(buf);
      ::pthread_create(&m_rAIFSThread, NULL, sendRequest_FS, this);
      // CAM_LOGD("[%s][%d] semAISA = %d, semAIGA = %d",
      // __FUNCTION__,i4AI3A_Thread,sem_AISA,sem_AIGA);
      break;
    default:
      AI3AIMP_LOG("[%s] No matching AI3A thread", __FUNCTION__);
      break;
  }

  // m_p_aao_stat = 0;
  m_p_yuv_stat = NULL;
  m_i4HDRsupport = 0;
  p_aiga_member = NULL;
  p_param = NULL;
  p_aifs_member = NULL;
}

ThreadAI3AImp::~ThreadAI3AImp() {}

MVOID* ThreadAI3AImp::sendRequest_Seg(MVOID* pArg) {
  // set thread name
  ::prctl(PR_SET_NAME, "AISAThread", 0, 0, 0);
  mtkcam_perfctrl_set_affinity();

  ThreadAI3AImp* _this = reinterpret_cast<ThreadAI3AImp*>(pArg);

  MINT32 m_i4AAAtraceEnable = 0;
  getPropInt("vendor.ai3a.aaatrace.enable", &m_i4AAAtraceEnable, 1);

  MINT32 catDbgEnable = 0;
  getPropInt("vendor.autotesttool.enable", &catDbgEnable, 0);

  MINT32 bAIFSDisable = 0;
  getPropInt("vendor.debug.aifs.disable", &bAIFSDisable, 1);

  if (m_i4AAAtraceEnable)
    AAA_TRACE_D("aisa_thread");

  AIAWB_INFO_T rAIAWBinfo;
  eAISA_RETURN_CODE err_ret;
  eAIFS_RETURN_CODE fs_err_ret;
  size_t size, imgSize;

  aisa_output_t* paisa_out;
  paisa_out = reinterpret_cast<aisa_output_t*>(malloc(sizeof(aisa_output_t)));
  if (paisa_out == NULL)
    return NULL;

  if (m_i4AAAtraceEnable)
    AAA_TRACE_END_D;

  while (1) {
    sem_wait(&_this->sem_AISA);

    memset(&rAIAWBinfo, 0, sizeof(AIAWB_INFO_T));

    size = _this->m_rAIInfo.rCRZCfg.crop_rect_width *
           _this->m_rAIInfo.rCRZCfg.crop_rect_height * 2;
    imgSize = _this->m_rAIInfo.rCRZCfg.crop_rect_width *
              _this->m_rAIInfo.rCRZCfg.crop_rect_height * 2;

    if (_this->m_rAIInfo.eSaState == AI3A_STATE_PROCESS) {
      aisa_input_t rinput_info;

      rinput_info.force_cpu_pp = 0;  // 1:cpu
      rinput_info.aao_w_size = _this->m_rAIInfo.i4windownum_x;
      rinput_info.aao_h_size = _this->m_rAIInfo.i4windownum_y;
      rinput_info.model_version = _this->m_rAIInfo.i4SA_model;
      rinput_info.crop_input.crop_int_x = 0;
      rinput_info.crop_input.crop_sub_x = 0;
      rinput_info.crop_input.crop_int_y = 0;
      rinput_info.crop_input.crop_sub_y = 0;
      rinput_info.crop_input.crop_width = 256;
      rinput_info.crop_input.crop_height = 256;

      AI3AIMP_LOG(
        "[%s][aisa_init] rinput_info - force_cpu(%d) aao x/y(%d/%d)"
        "model_ver(%d) crop x/y(%d/%d) crop w/h(%d/%d)",
        __FUNCTION__, rinput_info.force_cpu_pp,
        rinput_info.aao_w_size, rinput_info.aao_h_size,
        rinput_info.model_version,
        rinput_info.crop_input.crop_int_x, rinput_info.crop_input.crop_int_y,
        rinput_info.crop_input.crop_width, rinput_info.crop_input.crop_height);

      // AISA init
      if (m_i4AAAtraceEnable)
        AAA_TRACE_D("aisa_init");
      _this->p_param = aisa_init(rinput_info, paisa_out);
      if (m_i4AAAtraceEnable)
        AAA_TRACE_END_D;

      _this->m_rAIInfo.p_param = _this->p_param;
      _this->m_rAIInfo.i4_sa_bufSize = paisa_out->size;

      AI3AIMP_LOG("[%s][req %d] aisa_init done - p_param = %p, bufSize = %d ",
        __FUNCTION__, _this->m_rAIInfo.u4MagicNum, _this->m_rAIInfo.p_param,
        _this->m_rAIInfo.i4_sa_bufSize);

      rAIAWBinfo.i4SensorDev = _this->m_rAIInfo.i4SensorDev;
      rAIAWBinfo.p_sa_buf = NULL;
      rAIAWBinfo.u4MagicNum_SA = 0;

      /* update result to mgr */
      if (_this->p_param != NULL) {
        // init aisa output buffer in ai3a mgr after lib init successfully
        Ai3aMgr::getInstance(_this->m_rAIInfo.i4SensorIdx)
          ->initBuf(AI3A_THREAD_SEG, _this->m_rAIInfo);
        Ai3aMgr::getInstance(_this->m_rAIInfo.i4SensorIdx)
            ->setAIAWBInfo(AI3A_THREAD_SEG, rAIAWBinfo, _this->m_rAIInfo,
                           _this->p_param);
      } else {
        // AISA init fail
        AI3AIMP_LOG(
            "[%s] error (cannot be NULL) - p_param = %p, p_map = %p",
            __FUNCTION__, _this->p_param, _this->m_rAIInfo.p_sa_buf);
        Ai3aMgr::getInstance(_this->m_rAIInfo.i4SensorIdx)
            ->doErrorHandling(AI3A_THREAD_SEG, rAIAWBinfo, _this->m_rAIInfo,
                              _this->p_param);
        break;
      }

    } else if (_this->m_rAIInfo.eSaState == AI3A_STATE_UNINIT) {
      // AISA deinit
      AI3AIMP_LOG("[%s][req %d] aisa deinit - p_param = %p ", __FUNCTION__,
        _this->m_rAIInfo.u4MagicNum, _this->m_rAIInfo.p_param);
      if (m_i4AAAtraceEnable)
        AAA_TRACE_D("aisa_deinit");

      if (_this->m_rAIInfo.p_param != NULL)
        aisa_deinit(_this->m_rAIInfo.p_param);

      if (m_i4AAAtraceEnable)
        AAA_TRACE_END_D;

      Ai3aMgr::getInstance(_this->m_rAIInfo.i4SensorIdx)
          ->uninitBuf(AI3A_THREAD_SEG);
      break;
    } else if (_this->m_rAIInfo.eSaState == AI3A_STATE_RUN) {
      if ((_this->p_param != NULL) && (_this->m_rAIInfo.p_sa_buf != NULL)) {
        // AISA runtime
        aisa_runtime_info_t runtime_info = {};
        runtime_info.orientation = _this->m_rAIInfo.i4Orientation;
        // runtime_info.buf_idx = _this->m_rAIInfo.i4VpuIdx;
        runtime_info.crop_int_x = 0;
            // CLAMP((0 >> 1) << 1, 0, _this->m_rAIInfo.rCRZCfg.dst_size.w);
        runtime_info.crop_int_y = 0;
            // CLAMP((0 >> 1) << 1, 0, _this->m_rAIInfo.rCRZCfg.dst_size.h);
        runtime_info.crop_width = 256;
        runtime_info.crop_height = 256;

        if (m_i4AAAtraceEnable)
          AAA_TRACE_D("cache_flush");

        runtime_info.crzo_fd = _this->m_rAIInfo.vpubuff_info.crzo_fd;
        runtime_info.crzobuff =
            (unsigned char*)_this->m_rAIInfo.vpubuff_info.crzobuff;

        if (m_i4AAAtraceEnable)
          AAA_TRACE_END_D;

        paisa_out->aisa_map = (unsigned char*)_this->m_rAIInfo.p_sa_buf;

        AI3AIMP_LOG(
            "[%s][req %d] aisa_run - p_param = %p , orientation = %d"
            " crop info: x/y(%d/%d) w/h(%d/%d), runtime_info.crzo_fd = %d, "
            "runtime_info.crzobuff = %p , aisa_map = %p",
            __FUNCTION__, _this->m_rAIInfo.u4MagicNum, _this->p_param,
            runtime_info.orientation, runtime_info.crop_int_x,
            runtime_info.crop_int_y, runtime_info.crop_width,
            runtime_info.crop_height, runtime_info.crzo_fd,
            runtime_info.crzobuff, paisa_out->aisa_map);

        if (m_i4AAAtraceEnable)
          AAA_TRACE_D("aisa_run");
        err_ret = aisa_run(runtime_info, _this->p_param, paisa_out);
        if (m_i4AAAtraceEnable)
          AAA_TRACE_END_D;

        rAIAWBinfo.i4SensorDev = _this->m_rAIInfo.i4SensorDev;
        rAIAWBinfo.u4MagicNum_SA = _this->m_rAIInfo.u4MagicNum;

        if (err_ret == eAISA_RETURN_SUCCESS) {
          // prepare debug output
          if (_this->m_rAIInfo.i4DumpdbgEnable) {
            _this->m_rAIInfo.p_dbg_out =
                (unsigned char*)_this->m_rAIInfo.vpubuff_info.ppbuff;
            _this->m_rAIInfo.i4_dbg_size = VPU_OUTPUT_SIZE;

            AI3AIMP_LOG(
                "[%s] aisa dump dbg output - ion_drv_handle = %d, sharefd = "
                "%d, p_dbg_out = %p, i4_dbg_size = %d",
                __FUNCTION__, _this->m_rAIInfo.vpubuff_info.ion_drv_handle,
                _this->m_rAIInfo.vpubuff_info.crzo_fd,
                _this->m_rAIInfo.p_dbg_out, _this->m_rAIInfo.i4_dbg_size);
          }

          rAIAWBinfo.i4OutputValid = 1;
          rAIAWBinfo.p_sa_buf = reinterpret_cast<MVOID*>(paisa_out->aisa_map);
          rAIAWBinfo.i4orientation = paisa_out->orientation;
          rAIAWBinfo.aao_magic_num = _this->m_rAIInfo.aao_magic_num;

          if (catDbgEnable) {
            AI3AIMP_LOG("[CAT][AWB] sensor_index:%d SAMagicNum:%d YUVSizeW:%d "
            "YUVSizeH:%d Rotate:%d ErrCode:%d AISARun:Stamp\n",
            _this->m_rAIInfo.i4SensorIdx, _this->m_rAIInfo.u4MagicNum,
            _this->m_rAIInfo.rCRZCfg.crop_rect_width,
            _this->m_rAIInfo.rCRZCfg.crop_rect_height,
            _this->m_rAIInfo.i4Orientation, err_ret);
          }
        } else {
          rAIAWBinfo.i4OutputValid = 0;
          AI3AIMP_LOG("[%s] aisa run Error (0x%x) - magicnum(%d)", __FUNCTION__,
                      err_ret, rAIAWBinfo.u4MagicNum_SA);
          if (catDbgEnable) {
            AI3AIMP_LOG("[CAT][AWB] sensor_index:%d SAMagicNum:%d YUVSizeW:%d "
            "YUVSizeH:%d ErrCode:%d SARunChk:Fail\n",
            _this->m_rAIInfo.i4SensorIdx, _this->m_rAIInfo.u4MagicNum,
            _this->m_rAIInfo.rCRZCfg.crop_rect_width ,
            _this->m_rAIInfo.rCRZCfg.crop_rect_height, err_ret);
          }
        }

        Ai3aMgr::getInstance(_this->m_rAIInfo.i4SensorIdx)
            ->setAIAWBInfo(AI3A_THREAD_SEG, rAIAWBinfo, _this->m_rAIInfo,
                           _this->p_param);
      }
    } else {
      _this->p_param = _this->m_rAIInfo.p_param;
    }
  }

  free(paisa_out);
  pthread_detach(pthread_self());
  AI3AIMP_LOG("[%s] thread Done", __FUNCTION__);

  return NULL;
}

MVOID* ThreadAI3AImp::sendRequest_E2E(MVOID* pArg) {
  // set thread name
  ::prctl(PR_SET_NAME, "AIGAThread", 0, 0, 0);
  mtkcam_perfctrl_set_affinity();

  ThreadAI3AImp* _this = reinterpret_cast<ThreadAI3AImp*>(pArg);

  MINT32 m_i4AAAtraceEnable = 0;
  getPropInt("vendor.ai3a.aaatrace.enable", &m_i4AAAtraceEnable, 1);

  MINT32 catDbgEnable = 0;
  getPropInt("vendor.autotesttool.enable", &catDbgEnable, 0);

  eAIGA_RETURN_CODE eErr;
  AIAWB_INFO_T rAIAWBinfo;

  aiga_input_t rinput_info;

  aiga_output_t* output_info;
  output_info = reinterpret_cast<aiga_output_t*>(malloc(sizeof(aiga_output_t)));
  if (output_info == NULL)
    return NULL;

  int32_t aao_stride = 3840;

  while (1) {
    sem_wait(&_this->sem_AIGA);
/*
    AI3AIMP_LOG(
      "[%s] magicNum(%d) p_aimember(0x%x) GaState(%d)", __FUNCTION__,
      _this->m_rAIInfo.u4MagicNum, _this->m_rAIInfo.p_aimember,
      _this->m_rAIInfo.eGaState);
*/
    memset(&rAIAWBinfo, 0, sizeof(AIAWB_INFO_T));

    if (_this->m_rAIInfo.eGaState == AI3A_STATE_PROCESS) {
      aiga_init_t rinit_info = {};
      // rinit_info.hdr_enable = 0;
      rinit_info.aao_stat_line_size = _this->m_rAIInfo.i4aaoStride;
      rinit_info.aao_w_size = _this->m_rAIInfo.i4windownum_x;
      rinit_info.aao_h_size = _this->m_rAIInfo.i4windownum_y;
      rinit_info.model_version = _this->m_rAIInfo.i4GA_model;
      rinit_info.enable_linear_mode = _this->m_rAIInfo.i4linearmode;

      rinit_info.sensor_config.enable = _this->m_rAIInfo.sensorcal[0];
      /* int32_t param[27] = {1024, 0, 0, 0, 1024, 0, 0, 0, 1024,
                           1024, 0, 0, 0, 1024, 0, 0, 0, 1024,
                           1024, 0, 0, 0, 1024, 0, 0, 0, 1024}; */
      for (int32_t idx = 0; idx < 27; idx++) {
        rinit_info.sensor_config.param[idx] =
         _this->m_rAIInfo.sensorcal[idx + 1];
      }

      AI3AIMP_LOG(
        "[%s] init info - aao_stride(%d) aao x/y(%d/%d) model_ver(%d)"
        "linear_mode(%d) sensor config - enable(%d) param[0/4/8](%d/%d/%d)",
        __FUNCTION__, rinit_info.aao_stat_line_size,
        rinit_info.aao_w_size, rinit_info.aao_h_size,
        rinit_info.model_version, rinit_info.enable_linear_mode,
        rinit_info.sensor_config.enable, rinit_info.sensor_config.param[0],
        rinit_info.sensor_config.param[4], rinit_info.sensor_config.param[8]);

      if (m_i4AAAtraceEnable)
        AAA_TRACE_D("aiga_init");
      eErr = aiga_init(rinit_info, &(_this->p_aiga_member), &output_info);
      if (m_i4AAAtraceEnable)
        AAA_TRACE_END_D;

      if (eErr == eAIGA_RETURN_SUCCESS) {
        _this->m_rAIInfo.p_aimember = _this->p_aiga_member;
        _this->m_rAIInfo.i4_ga_bufSize = output_info->buf_size;

        AI3AIMP_LOG("[%s][req %d] aiga_init done - p_aiga_member = %p"
          " bufSize = %zu",
          __FUNCTION__, _this->m_rAIInfo.u4MagicNum, _this->p_aiga_member,
          output_info->buf_size);

        Ai3aMgr::getInstance(_this->m_rAIInfo.i4SensorIdx)
            ->initBuf(AI3A_THREAD_E2E, _this->m_rAIInfo);
        Ai3aMgr::getInstance(_this->m_rAIInfo.i4SensorIdx)
            ->setAIAWBInfo(AI3A_THREAD_E2E, rAIAWBinfo, _this->m_rAIInfo,
                           _this->p_aiga_member);
      } else {
        _this->m_rAIInfo.p_aimember = NULL;
        AI3AIMP_LOG("[%s] aiga_init fail - eErr = %d ", __FUNCTION__, eErr);

        Ai3aMgr::getInstance(_this->m_rAIInfo.i4SensorIdx)
          ->doErrorHandling(AI3A_THREAD_E2E, rAIAWBinfo, _this->m_rAIInfo,
                              _this->p_aiga_member);
        break;
      }
    } else if (_this->m_rAIInfo.eGaState == AI3A_STATE_UNINIT) {
      // AIGA deinit
      AI3AIMP_LOG("[%s][req %d] aiga deinit - p_aiga_member = %p ",
        __FUNCTION__,
        _this->m_rAIInfo.u4MagicNum, _this->m_rAIInfo.p_aimember);
      if (m_i4AAAtraceEnable)
        AAA_TRACE_D("aiga_deinit");

      if (_this->m_rAIInfo.p_aimember != NULL)
        aiga_deinit(_this->m_rAIInfo.p_aimember);

      if (m_i4AAAtraceEnable)
        AAA_TRACE_END_D;

      Ai3aMgr::getInstance(_this->m_rAIInfo.i4SensorIdx)
          ->uninitBuf(AI3A_THREAD_E2E);

      break;
    } else if (_this->m_rAIInfo.eGaState == AI3A_STATE_RUN) {
      if ((_this->p_aiga_member != NULL) &&
          (_this->m_rAIInfo.p_ga_buf != NULL)) {
        // AIGA runtime
        rinput_info.p_aao = NULL;
        rinput_info.p_map = _this->m_rAIInfo.p_ga_buf;

        // get AAO hls address
        auto stt_info = (_this->m_rAIInfo.ga_sp != NULL) ?
            (reinterpret_cast<const stt_output_info*>
            (_this->m_rAIInfo.ga_sp->data())) : NULL;
        if (stt_info != NULL) {
          // AI3AIMP_LOG("[%s]hls (%p) , (%p) ",
          // __FUNCTION__,
          // const_cast<aao_raw_data*>(&stt_info->raw_stat.aao),
          // _this->m_rAIInfo.hls_aao);

          // preprocess
          if (m_i4AAAtraceEnable)
            AAA_TRACE_D("aiga_preprocess");

          eErr = aiga_hls_preprocess(const_cast<aao_raw_data*>
              (&stt_info->raw_stat->aao), _this->p_aiga_member);
          if (m_i4AAAtraceEnable)
            AAA_TRACE_END_D;
          _this->m_rAIInfo.ga_sp = NULL;

          AI3AIMP_LOG("[%s][req %d] aiga_run - p_aiga_member = %p,"
            " p_map = %p, aiga_hls_preprocess ret %d",
            __FUNCTION__, _this->m_rAIInfo.u4MagicNum, _this->p_aiga_member,
            rinput_info.p_map, eErr);

          if (m_i4AAAtraceEnable)
            AAA_TRACE_D("aiga_run");
          aiga_run(_this->p_aiga_member, rinput_info);
          if (m_i4AAAtraceEnable)
            AAA_TRACE_END_D;

          rAIAWBinfo.i4SensorDev = _this->m_rAIInfo.i4SensorDev;
          rAIAWBinfo.p_ga_buf = reinterpret_cast<MVOID*>(rinput_info.p_map);
          rAIAWBinfo.u4MagicNum_GA = _this->m_rAIInfo.u4MagicNum;
        } else {
          AI3AIMP_LOG("[%s][req %d] stt_info is NULL ",
            __FUNCTION__, _this->m_rAIInfo.u4MagicNum);
        }

        if (catDbgEnable) {
          AI3AIMP_LOG("[CAT][AWB] sensor_index:%d MagicNum:%d AIMARun:Stamp\n",
          _this->m_rAIInfo.i4SensorIdx, _this->m_rAIInfo.u4MagicNum);
        }

        Ai3aMgr::getInstance(_this->m_rAIInfo.i4SensorIdx)
            ->setAIAWBInfo(AI3A_THREAD_E2E, rAIAWBinfo, _this->m_rAIInfo,
                           _this->p_aiga_member);
      }
    } else {
      _this->p_aiga_member = _this->m_rAIInfo.p_aimember;
    }
  }

  free(output_info);
  pthread_detach(pthread_self());
  AI3AIMP_LOG("[%s] thread Done", __FUNCTION__);

  return NULL;
}

MVOID* ThreadAI3AImp::sendRequest_FS(MVOID* pArg) {
  // set thread name
  ::prctl(PR_SET_NAME, "AIFSThread", 0, 0, 0);
  mtkcam_perfctrl_set_affinity();

  ThreadAI3AImp* _this = reinterpret_cast<ThreadAI3AImp*>(pArg);

  MINT32 m_i4AAAtraceEnable = 0;
  getPropInt("vendor.ai3a.aaatrace.enable", &m_i4AAAtraceEnable, 1);

  MINT32 catDbgEnable = 0;
  getPropInt("vendor.autotesttool.enable", &catDbgEnable, 0);

  if (m_i4AAAtraceEnable)
    AAA_TRACE_D("aifs_thread");

  AIAWB_INFO_T rAIAWBinfo;
  eAIFS_RETURN_CODE fs_err_ret = eAIFS_RETURN_NONE;
  size_t size, imgSize;
  int32_t fd_count = 0;
  int32_t face_max = std::min(AIFA_MAX_FD_SUPPORT, MAX_FS_SUPPORT);

  aifs_output_t* paifs_out;
  paifs_out = reinterpret_cast<aifs_output_t*>(malloc(sizeof(aifs_output_t)));

  if (paifs_out == NULL)
    return NULL;
  else
    memset(paifs_out, 0, sizeof(aifs_output_t));

  if (m_i4AAAtraceEnable)
    AAA_TRACE_END_D;

  while (1) {
    sem_wait(&_this->sem_AIFS);

    memset(&rAIAWBinfo, 0, sizeof(AIAWB_INFO_T));

    size = _this->m_rAIInfo.rCRZCfg.crop_rect_width *
           _this->m_rAIInfo.rCRZCfg.crop_rect_height * 2;
    imgSize = _this->m_rAIInfo.rCRZCfg.crop_rect_width *
              _this->m_rAIInfo.rCRZCfg.crop_rect_height * 2;

    if (_this->m_rAIInfo.eFsState == AI3A_STATE_PROCESS) {
      /* Face seg init */
      aifs_input_t fs_rinput_info = {0};

      fs_rinput_info.force_cpu_pp = 1;  // 1:cpu
      fs_rinput_info.aao_w_size = _this->m_rAIInfo.i4windownum_x;
      fs_rinput_info.aao_h_size = _this->m_rAIInfo.i4windownum_y;
      fs_rinput_info.model_version = _this->m_rAIInfo.i4FS_model;
      fs_rinput_info.ai3ao_info.crop_int_x = 0;
      fs_rinput_info.ai3ao_info.crop_sub_x = 0;
      fs_rinput_info.ai3ao_info.crop_int_y = 0;
      fs_rinput_info.ai3ao_info.crop_sub_y = 0;
      fs_rinput_info.ai3ao_info.crop_end_x = 255;
      fs_rinput_info.ai3ao_info.crop_end_y = 255;
      fs_rinput_info.ai3ao_info.crop_width = 256;
      fs_rinput_info.ai3ao_info.crop_height = 256;
      fs_rinput_info.tuning_info.fd_loop_range =
        _this->m_rAIInfo.support_fd_range;
      fs_rinput_info.tuning_info.support_fs_num =
        _this->m_rAIInfo.support_fd_num;
      fs_rinput_info.tuning_info.fd_precheck_num =
        _this->m_rAIInfo.fd_precheck_num;

     for (int i = 0; i < MAX_FS_SUPPORT; i++) {
      fs_rinput_info.tuning_info.fdwin[i].min_size =
        _this->m_rAIInfo.fdwinMinSize[i];
      // left
      fs_rinput_info.tuning_info.fdwin[i].left_padding[0] =
        _this->m_rAIInfo.fdwinLeftPadding[2*i];
      fs_rinput_info.tuning_info.fdwin[i].left_padding[1] =
        _this->m_rAIInfo.fdwinLeftPadding[2*i + 1];
      // right
      fs_rinput_info.tuning_info.fdwin[i].right_padding[0] =
        _this->m_rAIInfo.fdwinRightPadding[2*i];
      fs_rinput_info.tuning_info.fdwin[i].right_padding[1] =
        _this->m_rAIInfo.fdwinRightPadding[2*i + 1];
      // top
      fs_rinput_info.tuning_info.fdwin[i].top_padding[0] =
        _this->m_rAIInfo.fdwinTopPadding[2*i];
      fs_rinput_info.tuning_info.fdwin[i].top_padding[1] =
        _this->m_rAIInfo.fdwinTopPadding[2*i + 1];
      // bottom
      fs_rinput_info.tuning_info.fdwin[i].bottom_padding[0] =
        _this->m_rAIInfo.fdwinBottomPadding[2*i];
      fs_rinput_info.tuning_info.fdwin[i].bottom_padding[1] =
        _this->m_rAIInfo.fdwinBottomPadding[2*i + 1];
      }

      AI3AIMP_LOG(
        "[%s][AIFS][aifs_init] rinput_info - force_cpu(%d) aao x/y(%d/%d)"
        "model_ver(%d) crop_int_x/y(%d/%d) crop_end_x/y(%d/%d) crop w/h(%d/%d)"
        " fd_num(%d) fd_range(%d)",
        __FUNCTION__, fs_rinput_info.force_cpu_pp,
        fs_rinput_info.aao_w_size, fs_rinput_info.aao_h_size,
        fs_rinput_info.model_version,
        fs_rinput_info.ai3ao_info.crop_int_x,
        fs_rinput_info.ai3ao_info.crop_int_y,
        fs_rinput_info.ai3ao_info.crop_end_x,
        fs_rinput_info.ai3ao_info.crop_end_y,
        fs_rinput_info.ai3ao_info.crop_width,
        fs_rinput_info.ai3ao_info.crop_height,
        fs_rinput_info.tuning_info.support_fs_num,
        fs_rinput_info.tuning_info.fd_loop_range);

      // AIFS init
      if (m_i4AAAtraceEnable)
        AAA_TRACE_D("aifs_init");
      _this->p_aifs_member = aifs_init(fs_rinput_info, paifs_out);
      if (m_i4AAAtraceEnable)
        AAA_TRACE_END_D;

      _this->m_rAIInfo.p_aifs_member = _this->p_aifs_member;
      _this->m_rAIInfo.i4_fs_bufSize = paifs_out->map_size;
      _this->m_rAIInfo.i4_fs_labelSize = paifs_out->label_size;

      AI3AIMP_LOG("[%s][AIFS] aifs_init done - p_aifs_member = %p,"
        " bufSize = %d, labelSize = %d ",
        __FUNCTION__, _this->m_rAIInfo.p_aifs_member,
        _this->m_rAIInfo.i4_fs_bufSize, _this->m_rAIInfo.i4_fs_labelSize);

      rAIAWBinfo.i4SensorDev = _this->m_rAIInfo.i4SensorDev;
      rAIAWBinfo.fs_output.fs_req_id = 0;
      rAIAWBinfo.fs_output.fs_buf = NULL;
      for (MINT32 fd_cnt = 0; fd_cnt < AIFA_MAX_FD_SUPPORT; fd_cnt++) {
        rAIAWBinfo.fs_output.fs_r_buf[fd_cnt] = NULL;
        rAIAWBinfo.fs_output.fs_g_buf[fd_cnt] = NULL;
        rAIAWBinfo.fs_output.fs_b_buf[fd_cnt] = NULL;
        rAIAWBinfo.fs_output.fs_y_buf[fd_cnt] = NULL;
      }

      /* update result to mgr */
      if (_this->p_aifs_member!= NULL) {
        // init aifs output buffer in ai3a mgr after lib init successfully
        Ai3aMgr::getInstance(_this->m_rAIInfo.i4SensorIdx)
          ->initBuf(AI3A_THREAD_FS, _this->m_rAIInfo);
        Ai3aMgr::getInstance(_this->m_rAIInfo.i4SensorIdx)
          ->setAIAWBInfo(AI3A_THREAD_FS, rAIAWBinfo, _this->m_rAIInfo,
                           _this->p_aifs_member);
      } else {
        // AIFS init fail
        AI3AIMP_LOG(
            "[%s] error (cannot be NULL)-p_aifs_member = %p, p_map = %p",
            __FUNCTION__, _this->p_aifs_member, _this->m_rAIInfo.p_fs_buf);
        Ai3aMgr::getInstance(_this->m_rAIInfo.i4SensorIdx)
            ->doErrorHandling(AI3A_THREAD_FS, rAIAWBinfo, _this->m_rAIInfo,
                              _this->p_aifs_member);
        break;
      }

    } else if (_this->m_rAIInfo.eFsState == AI3A_STATE_UNINIT) {
      /* Face seg */
      // AIFS deinit
      AI3AIMP_LOG("[%s][AIFS] aifs deinit - p_aifs_member = %p ",
        __FUNCTION__, _this->m_rAIInfo.p_aifs_member);
      if (m_i4AAAtraceEnable)
        AAA_TRACE_D("aifs_deinit");

      if (_this->m_rAIInfo.p_aifs_member != NULL)
        aifs_deinit(_this->m_rAIInfo.p_aifs_member);

      if (m_i4AAAtraceEnable)
        AAA_TRACE_END_D;

      Ai3aMgr::getInstance(_this->m_rAIInfo.i4SensorIdx)
          ->uninitBuf(AI3A_THREAD_FS);
      break;
    } else if (_this->m_rAIInfo.eFsState == AI3A_STATE_RUN) {
      if ((_this->p_aifs_member!= NULL) &&
          (_this->m_rAIInfo.p_fs_buf != NULL)) {
        /* Face seg */
        if ((_this->p_aifs_member!= NULL) &&
            (_this->m_rAIInfo.p_fs_buf != NULL) &&
            (_this->m_rAIInfo.p_fs_r_buf[0] != NULL) &&
            (_this->m_rAIInfo.p_fs_g_buf[0] != NULL) &&
            (_this->m_rAIInfo.p_fs_b_buf[0] != NULL) &&
            (_this->m_rAIInfo.p_fs_y_buf[0] != NULL)) {
            // get AAO hls address
            auto stt_info = (_this->m_rAIInfo.fa_sp != NULL) ?
                (reinterpret_cast<const stt_output_info*>
                (_this->m_rAIInfo.fa_sp->data())) : NULL;
            if (stt_info != NULL) {
              // AI3AIMP_LOG("[%s]hls (%p) , (%p) ",
              // __FUNCTION__,
              // const_cast<aao_raw_data*>(&stt_info->raw_stat.aao),
              // _this->m_rAIInfo.hls_aao);

            // AIFS runtime
            aifs_runtime_info_t fs_runtime_info = {0};
            fs_runtime_info.orientation = _this->m_rAIInfo.i4Orientation;
            fs_runtime_info.crop_int_x = 0;
            fs_runtime_info.crop_int_y = 0;
            fs_runtime_info.crop_width = 256;
            fs_runtime_info.crop_height = 256;
            fs_runtime_info.paao_hls = const_cast<aao_raw_data*>
                                       (&stt_info->raw_stat->aao);

            // FD info
            if (_this->m_rAIInfo.fd_area_cnt > AIFS_MAX_FD_METER_AREAS) {
              fd_count = AIFS_MAX_FD_METER_AREAS;
            } else {
              fd_count = _this->m_rAIInfo.fd_area_cnt;
            }

            ai3a_fd_area_t* pFaces =
              reinterpret_cast<ai3a_fd_area_t*>(_this->m_rAIInfo.fd_area);
            for (int32_t fd_idx = 0; fd_idx < fd_count; fd_idx++) {
              fs_runtime_info.fd_area[fd_idx].left = pFaces[fd_idx].left;
              fs_runtime_info.fd_area[fd_idx].top = pFaces[fd_idx].top;
              fs_runtime_info.fd_area[fd_idx].right = pFaces[fd_idx].right;
              fs_runtime_info.fd_area[fd_idx].bottom = pFaces[fd_idx].bottom;
              fs_runtime_info.fd_area[fd_idx].weight = pFaces[fd_idx].weight;
              fs_runtime_info.fd_area[fd_idx].score = pFaces[fd_idx].score;
              fs_runtime_info.fd_area[fd_idx].id = pFaces[fd_idx].id;
              fs_runtime_info.fd_area[fd_idx].type = pFaces[fd_idx].type;
              fs_runtime_info.fd_area[fd_idx].motion[0] =
                pFaces[fd_idx].motion[0];
              fs_runtime_info.fd_area[fd_idx].motion[1] =
                pFaces[fd_idx].motion[1];
              for (int32_t i = 0; i< AIFS_LANDMARK_INDEX_NUM; i++) {
                for (int32_t j = 0; j < AIFS_LANDMARK_POINT_NUM; j++) {
                  fs_runtime_info.fd_area[fd_idx].landmark[i][j] =
                  pFaces[fd_idx].landmark[i][j];
                }
              }
              fs_runtime_info.fd_area[fd_idx].landmark_cv =
                pFaces[fd_idx].landmark_cv;
              fs_runtime_info.fd_area[fd_idx].landmark_rip =
                pFaces[fd_idx].landmark_rip;
              fs_runtime_info.fd_area[fd_idx].landmark_rop =
                pFaces[fd_idx].landmark_rop;
              fs_runtime_info.fd_area[fd_idx].gender_info =
                pFaces[fd_idx].gender_info;
            }

            if (m_i4AAAtraceEnable)
              AAA_TRACE_D("cache_flush");

             fs_runtime_info.ai3ao_fd = _this->m_rAIInfo.vpubuff_info.crzo_fd;
             fs_runtime_info.pai3ao_buff =
               (unsigned char*)_this->m_rAIInfo.vpubuff_info.crzobuff;

            if (m_i4AAAtraceEnable)
              AAA_TRACE_END_D;

            paifs_out->paifs_map = (unsigned char*)_this->m_rAIInfo.p_fs_buf;
            for (MINT32 fd_idx = 0; fd_idx < face_max; fd_idx++) {
              paifs_out->fs_info[fd_idx].plabel_r = reinterpret_cast<int *>
                (_this->m_rAIInfo.p_fs_r_buf[fd_idx]);
              paifs_out->fs_info[fd_idx].plabel_g = reinterpret_cast<int *>
                (_this->m_rAIInfo.p_fs_g_buf[fd_idx]);
              paifs_out->fs_info[fd_idx].plabel_b = reinterpret_cast<int *>
                (_this->m_rAIInfo.p_fs_b_buf[fd_idx]);
              paifs_out->fs_info[fd_idx].plabel_y = reinterpret_cast<int *>
                (_this->m_rAIInfo.p_fs_y_buf[fd_idx]);
            }

            AI3AIMP_LOG(
            "[%s][AIFS] aifs_run - fd_enable(%d) p_param(%p) orientation(%d)"
            " crop info:x/y(%d/%d) w/h(%d/%d) "
            "[runtime_info]ai3ao_fd(%d) pai3ao_buff(%p) paifs_map(%p) "
            "buf[0]r/g/b/y(%p/%p/%p/%p) "
            "buf[1]r/g/b/y(%p/%p/%p/%p) "
            "buf[2]r/g/b/y(%p/%p/%p/%p) "
            "fd_area_cnt(%d)",
              __FUNCTION__, _this->m_rAIInfo.fd_enable, _this->p_aifs_member,
              fs_runtime_info.orientation, fs_runtime_info.crop_int_x,
              fs_runtime_info.crop_int_y, fs_runtime_info.crop_width,
              fs_runtime_info.crop_height, fs_runtime_info.ai3ao_fd,
              fs_runtime_info.pai3ao_buff, paifs_out->paifs_map,
              paifs_out->fs_info[0].plabel_r, paifs_out->fs_info[0].plabel_g,
              paifs_out->fs_info[0].plabel_b, paifs_out->fs_info[0].plabel_y,
              paifs_out->fs_info[1].plabel_r, paifs_out->fs_info[1].plabel_g,
              paifs_out->fs_info[1].plabel_b, paifs_out->fs_info[1].plabel_y,
              paifs_out->fs_info[2].plabel_r, paifs_out->fs_info[2].plabel_g,
              paifs_out->fs_info[2].plabel_b, paifs_out->fs_info[2].plabel_y,
              _this->m_rAIInfo.fd_area_cnt);

            if (m_i4AAAtraceEnable)
              AAA_TRACE_D("aifs_run");
            fs_err_ret = aifs_run(fs_runtime_info, _this->p_aifs_member,
              paifs_out);
            if (m_i4AAAtraceEnable)
              AAA_TRACE_END_D;
            _this->m_rAIInfo.fa_sp = NULL;
          } else {
            fs_err_ret = eAIFS_RETURN_NONE;
            _this->m_rAIInfo.fa_sp = NULL;
          }
        }

        if (fs_err_ret == eAIFS_RETURN_SUCCESS) {
          // assign fs output
          rAIAWBinfo.fs_output.fs_count = paifs_out->fs_count;
          if (paifs_out->fs_count > 0) {
            rAIAWBinfo.fs_output.fs_output_valid = 1;
          } else {
            rAIAWBinfo.fs_output.fs_output_valid = 0;
          }
          rAIAWBinfo.fs_output.fs_enable = 1;
          rAIAWBinfo.fs_output.fs_req_id = _this->m_rAIInfo.u4MagicNum;
          rAIAWBinfo.fs_output.orientation = paifs_out->orientation;
          rAIAWBinfo.fs_output.fs_buf = reinterpret_cast<MVOID*>
            (paifs_out->paifs_map);
          rAIAWBinfo.fs_output.fs_bufsize = paifs_out->map_size;
          rAIAWBinfo.fs_output.fs_labelsize = paifs_out->label_size;

          for (MINT32 fd_cnt = 0; fd_cnt < face_max; fd_cnt++) {
            rAIAWBinfo.fs_output.fs_fd_enable[fd_cnt] =
              paifs_out->fs_info[fd_cnt].fs_enable;
            rAIAWBinfo.fs_output.fd_idx[fd_cnt] =
              paifs_out->fs_info[fd_cnt].fd_idx;
            rAIAWBinfo.fs_output.fs_crop_x[fd_cnt] =
              paifs_out->fs_info[fd_cnt].fs_area.crop_int_x;
            rAIAWBinfo.fs_output.fs_crop_y[fd_cnt] =
              paifs_out->fs_info[fd_cnt].fs_area.crop_int_y;
            rAIAWBinfo.fs_output.fs_crop_x_end[fd_cnt] =
              paifs_out->fs_info[fd_cnt].fs_area.crop_end_x;
            rAIAWBinfo.fs_output.fs_crop_y_end[fd_cnt] =
              paifs_out->fs_info[fd_cnt].fs_area.crop_end_y;

            rAIAWBinfo.fs_output.fs_r_buf[fd_cnt] = reinterpret_cast<MINT32*>
              (paifs_out->fs_info[fd_cnt].plabel_r);
            rAIAWBinfo.fs_output.fs_g_buf[fd_cnt] = reinterpret_cast<MINT32*>
              (paifs_out->fs_info[fd_cnt].plabel_g);
            rAIAWBinfo.fs_output.fs_b_buf[fd_cnt] = reinterpret_cast<MINT32*>
              (paifs_out->fs_info[fd_cnt].plabel_b);
            rAIAWBinfo.fs_output.fs_y_buf[fd_cnt] = reinterpret_cast<MINT32*>
              (paifs_out->fs_info[fd_cnt].plabel_y);
          }

          rAIAWBinfo.fs_output.fd_area_count = _this->m_rAIInfo.fd_area_cnt;
          rAIAWBinfo.fs_output.genderNum = _this->m_rAIInfo.genderNum;
          rAIAWBinfo.fs_output.poseNum = _this->m_rAIInfo.poseNum;
          rAIAWBinfo.fs_output.landmarkNum = _this->m_rAIInfo.landmarkNum;

          ai3a_fd_area_t* pFaces =
            reinterpret_cast<ai3a_fd_area_t*>(_this->m_rAIInfo.fd_area);
          for (int32_t i = 0; i < fd_count; i++) {
            rAIAWBinfo.fs_output.fd_area[i].left = pFaces[i].left;
            rAIAWBinfo.fs_output.fd_area[i].top = pFaces[i].top;
            rAIAWBinfo.fs_output.fd_area[i].right = pFaces[i].right;
            rAIAWBinfo.fs_output.fd_area[i].bottom = pFaces[i].bottom;
            rAIAWBinfo.fs_output.fd_area[i].weight = pFaces[i].weight;
            rAIAWBinfo.fs_output.fd_area[i].score = pFaces[i].score;
            rAIAWBinfo.fs_output.fd_area[i].id = pFaces[i].id;
            rAIAWBinfo.fs_output.fd_area[i].type = pFaces[i].type;
            rAIAWBinfo.fs_output.fd_area[i].motion[0] =
              pFaces[i].motion[0];
            rAIAWBinfo.fs_output.fd_area[i].motion[1] =
              pFaces[i].motion[1];
            for (int32_t i = 0; i< AIFS_LANDMARK_INDEX_NUM; i++) {
              for (int32_t j = 0; j < AIFS_LANDMARK_POINT_NUM; j++) {
                rAIAWBinfo.fs_output.fd_area[i].landmark[i][j] =
                  pFaces[i].landmark[i][j];
              }
            }
            rAIAWBinfo.fs_output.fd_area[i].landmark_cv =
              pFaces[i].landmark_cv;
            rAIAWBinfo.fs_output.fd_area[i].landmark_rip =
              pFaces[i].landmark_rip;
            rAIAWBinfo.fs_output.fd_area[i].landmark_rop =
              pFaces[i].landmark_rop;
            rAIAWBinfo.fs_output.fd_area[i].gender_info =
              pFaces[i].gender_info;
            }

            rAIAWBinfo.fs_output.stat_buf = _this->m_rAIInfo.hls_aao;
            rAIAWBinfo.fs_output.stat_size = _this->m_rAIInfo.stat_size;
            rAIAWBinfo.fs_output.aao_magic_num =
              _this->m_rAIInfo.aao_magic_num;

            AI3AIMP_LOG("[%s] output_valid(%d) fs_count(%d) fd_idx(%d) "
            "fs_buf(%p) crop(%d/%d/%d/%d) "
            "fd(%d/%d/%d/%d) orientation(%d) "
            "genderNum(%d) poseNum(%d) landmarkNum(%d) "
            "buf[0]r/g/b/y(%p/%p/%p/%p) "
            "buf[1]r/g/b/y(%p/%p/%p/%p) "
            "buf[2]r/g/b/y(%p/%p/%p/%p) "
            "[hls] aao(%p) stat_size(%d) aao_magic_num(%d) ",
            __FUNCTION__,
            rAIAWBinfo.fs_output.fs_output_valid,
            rAIAWBinfo.fs_output.fs_count,
            rAIAWBinfo.fs_output.fd_idx[0],
            rAIAWBinfo.fs_output.fs_buf,
            rAIAWBinfo.fs_output.fs_crop_x[0],
            rAIAWBinfo.fs_output.fs_crop_x_end[0],
            rAIAWBinfo.fs_output.fs_crop_y[0],
            rAIAWBinfo.fs_output.fs_crop_y_end[0],
            rAIAWBinfo.fs_output.fd_area[0].left,
            rAIAWBinfo.fs_output.fd_area[0].top,
            rAIAWBinfo.fs_output.fd_area[0].right,
            rAIAWBinfo.fs_output.fd_area[0].bottom,
            rAIAWBinfo.fs_output.orientation,
            rAIAWBinfo.fs_output.genderNum,
            rAIAWBinfo.fs_output.poseNum,
            rAIAWBinfo.fs_output.landmarkNum,
            rAIAWBinfo.fs_output.fs_r_buf[0], rAIAWBinfo.fs_output.fs_g_buf[0],
            rAIAWBinfo.fs_output.fs_b_buf[0], rAIAWBinfo.fs_output.fs_y_buf[0],
            rAIAWBinfo.fs_output.fs_r_buf[1], rAIAWBinfo.fs_output.fs_g_buf[1],
            rAIAWBinfo.fs_output.fs_b_buf[1], rAIAWBinfo.fs_output.fs_y_buf[1],
            rAIAWBinfo.fs_output.fs_r_buf[2], rAIAWBinfo.fs_output.fs_g_buf[2],
            rAIAWBinfo.fs_output.fs_b_buf[2], rAIAWBinfo.fs_output.fs_y_buf[2],
            rAIAWBinfo.fs_output.stat_buf, rAIAWBinfo.fs_output.stat_size,
            rAIAWBinfo.fs_output.aao_magic_num);

          if (catDbgEnable) {
            AI3AIMP_LOG("[CAT][AWB] sensor_index:%d FSMagicNum:%d YUVSizeW:%d "
            "YUVSizeH:%d Rotate:%d ErrCode:%d AIFSRun:Stamp\n",
            _this->m_rAIInfo.i4SensorIdx, _this->m_rAIInfo.u4MagicNum,
            _this->m_rAIInfo.rCRZCfg.crop_rect_width,
            _this->m_rAIInfo.rCRZCfg.crop_rect_height,
            _this->m_rAIInfo.i4Orientation, fs_err_ret);
          }
        } else {
          rAIAWBinfo.fs_output.fs_output_valid = 0;
          AI3AIMP_LOG("[%s] aifs run Error (0x%x) - magicnum(%d)", __FUNCTION__,
                      fs_err_ret, rAIAWBinfo.fs_output.fs_req_id);
          if (catDbgEnable) {
            AI3AIMP_LOG("[CAT][AWB] sensor_index:%d FSMagicNum:%d YUVSizeW:%d "
            "YUVSizeH:%d ErrCode:%d FSRunChk:Fail\n",
            _this->m_rAIInfo.i4SensorIdx, _this->m_rAIInfo.u4MagicNum,
            _this->m_rAIInfo.rCRZCfg.crop_rect_width ,
            _this->m_rAIInfo.rCRZCfg.crop_rect_height, fs_err_ret);
          }
        }

        Ai3aMgr::getInstance(_this->m_rAIInfo.i4SensorIdx)
            ->setAIAWBInfo(AI3A_THREAD_FS, rAIAWBinfo, _this->m_rAIInfo,
                           _this->p_aifs_member);
      }
    } else {
      _this->p_aifs_member = _this->m_rAIInfo.p_aifs_member;
    }
  }

  free(paifs_out);
  pthread_detach(pthread_self());
  AI3AIMP_LOG("[%s] thread Done", __FUNCTION__);

  return NULL;
}

MBOOL
ThreadAI3AImp::waitFinished(AI3A_Thread i4AI3A_Thread) {
  return MTRUE;
}

// };  // namespace NS3Av3
