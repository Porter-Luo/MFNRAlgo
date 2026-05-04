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
#define LOG_TAG "ThreadAiseg"

#include <ThreadAiseg.h>
#include <pthread.h>
#include <segcache_if.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
// Properties
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/perfCtrl/ICam3PerfCtrl.h>

#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

#include <semaphore.h>

// thread
#include <sys/prctl.h>

#include <aiseg_mgr.h>

// FD info
// #include <faces.h>

// systrace
#include <mtkcam-interfaces/utils/std/Trace.h>

#include <algorithm>
#include <utility>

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

#define AI3AIMP_LOG_IF(cond, ...)                                  \
  do {                                                             \
    if (cond) {                                                    \
      AI3AIMP_LOG(__VA_ARGS__);                                    \
    }                                                              \
  } while (0)

// aifs_fd_meter_area_t fd_area[AIFS_MAX_FD_METER_AREAS];

int32_t m_i4DbgCatEnable = 0;

class ThreadAISEGImp : public ThreadAISEG {
 public:
  virtual bool destroyInstance();
  virtual int32_t getQueueLen(AI3A_Thread i4AI3A_Thread, void* param);
  virtual bool postCmd(unsigned char* buf,
                        AI3A_Thread i4AI3A_Thread,
                        AIInfo_T rAIInfo);
  ThreadAISEGImp(unsigned char* buf,
                AI3A_Thread i4AI3A_Thread,
                AIInfo_T rAIInfo);
  virtual ~ThreadAISEGImp();

 private:
  pthread_t m_rAISAThread;
  pthread_t m_rAIGAThread;
  pthread_t m_rAIFSThread;
  sem_t sem_AISA;
  sem_t sem_AIGA;
  sem_t sem_AIFS;
  static void* sendRequest_Seg(void*);
  static void* sendRequest_E2E(void*);
  static void* sendRequest_FS(void*);

  AIInfo_T m_rAIInfo;
  // char                        *m_p_aao_stat;
  char* m_p_yuv_stat;
  int32_t m_i4HDRsupport;
  void* p_aiga_member;
  void* p_param;
  void* p_aifs_member;
};

ThreadAISEG* ThreadAISEG::createInstance(unsigned char* buf,
                                       AI3A_Thread i4AI3A_Thread,
                                       AIInfo_T rAIInfo) {
  // CAM_LOGD("[%s] i4AI3A_Thread(%d) ", __FUNCTION__,i4AI3A_Thread);
  switch (i4AI3A_Thread) {
    case AI3A_THREAD_SEG:
      pSAObj = new ThreadAISEGImp(buf, i4AI3A_Thread, rAIInfo);
      AI3AIMP_LOG("[%s][%d] i4AI3A_Thread(%d) %p ", __FUNCTION__,
        rAIInfo.i4SensorIdx, i4AI3A_Thread, pSAObj);
      return pSAObj;
      break;
#if 0
    case AI3A_THREAD_E2E:
      pGAObj = new ThreadAI3AImp(buf, i4AI3A_Thread, rAIInfo);
      AI3AIMP_LOG("[%s] i4AI3A_Thread(%d) %p ", __FUNCTION__, i4AI3A_Thread,
                  pGAObj);
      return pGAObj;
      break;

    case AI3A_THREAD_FS:
      pFSObj = new ThreadAI3AImp(buf, i4AI3A_Thread, rAIInfo);
      AI3AIMP_LOG("[%s] i4AI3A_Thread(%d) %p ", __FUNCTION__, i4AI3A_Thread,
                  pFSObj);
      return pFSObj;
      break;
#endif
    default:
      return NULL;
      break;
  }
}

ThreadAISEG* ThreadAISEG::getInstance(ThreadAISEG* threadAISEG) {
  return threadAISEG;
}

bool
ThreadAISEGImp::destroyInstance() {
  delete this;
  return true;
}

int32_t
ThreadAISEGImp::getQueueLen(AI3A_Thread i4AI3A_Thread, void* param) {
  int32_t len = 0;

  if (param != NULL) {
    switch (i4AI3A_Thread) {
      case AI3A_THREAD_SEG:
        len = AISEG::aisa_getQueueLen(param);
        break;
#if 0
      case AI3A_THREAD_E2E:
        len = aiga_getQueueLen(param);
        break;

      case AI3A_THREAD_FS:
        len = aifs_query_apu(param);
        break;
#endif
      default:
        break;
    }
    return len;
  } else {
    AI3AIMP_LOG("[%s] param is NULL", __FUNCTION__);
    return 0;
  }
}

bool
ThreadAISEGImp::postCmd(unsigned char* buf,
                       AI3A_Thread i4AI3A_Thread,
                       AIInfo_T rAIInfo) {
  // m_rAIInfo = rAIInfo;
  int32_t ret = 0;
  m_rAIInfo.i4SensorDev = rAIInfo.i4SensorDev;
  m_rAIInfo.i4SensorIdx = rAIInfo.i4SensorIdx;
  m_rAIInfo.u4MagicNum = rAIInfo.u4MagicNum;
  m_rAIInfo.i4MasterIdx = rAIInfo.i4MasterIdx;
  m_rAIInfo.u4ISO = rAIInfo.u4ISO;
  m_rAIInfo.map_sp = NULL;
  m_rAIInfo.map_sp = std::move(rAIInfo.map_sp);
  m_rAIInfo.db_param = rAIInfo.db_param;
  m_rAIInfo.fps = rAIInfo.fps;
  m_rAIInfo.tg_size_w = rAIInfo.tg_size_w;
  m_rAIInfo.tg_size_h = rAIInfo.tg_size_h;
  m_rAIInfo.p1_map_num = rAIInfo.p1_map_num;
  m_rAIInfo.p2_map_num = rAIInfo.p2_map_num;
  m_rAIInfo.lib_status = rAIInfo.lib_status;

  switch (i4AI3A_Thread) {
    case AI3A_THREAD_SEG:
      m_rAIInfo.i4windownum_x = rAIInfo.i4windownum_x;
      m_rAIInfo.i4windownum_y = rAIInfo.i4windownum_y;
      m_rAIInfo.i4SA_model = rAIInfo.i4SA_model;
      m_rAIInfo.eSaState = rAIInfo.eSaState;
      m_rAIInfo.p_param = rAIInfo.p_param;    // AISA lib param
      m_rAIInfo.p_sa_buf = rAIInfo.p_sa_buf;  // AISA output buf
      m_rAIInfo.p_sa_buf2 = rAIInfo.p_sa_buf2;  // AISA output buf
      // AISA ndd buf
      m_rAIInfo.semantic_ndd = rAIInfo.semantic_ndd;
      m_rAIInfo.person_ndd = rAIInfo.person_ndd;
      m_rAIInfo.i4_sa_bufSize = rAIInfo.i4_sa_bufSize;
      m_rAIInfo.vpubuff_info = rAIInfo.vpubuff_info;  // AISA vpu buf
      m_rAIInfo.rCRZCfg = rAIInfo.rCRZCfg;
      m_rAIInfo.ai3ao_crop = rAIInfo.ai3ao_crop;
      m_rAIInfo.p1_crop = rAIInfo.p1_crop;
      for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
        m_rAIInfo.map_buf[i].semantic_buf = NULL;
        m_rAIInfo.map_buf[i] = rAIInfo.map_buf[i];
        m_rAIInfo.map_ndd[i] = rAIInfo.map_ndd[i];
        rAIInfo.map_buf[i].semantic_buf = NULL;
      }
      m_rAIInfo.i4Orientation = rAIInfo.i4Orientation;
      m_rAIInfo.i4DumpdbgEnable = rAIInfo.i4DumpdbgEnable;
      m_rAIInfo.p_dbg_out = rAIInfo.p_dbg_out;
      m_rAIInfo.i4_dbg_size = rAIInfo.i4_dbg_size;
      m_p_yuv_stat = reinterpret_cast<char*>(buf);
      m_rAIInfo.aao_magic_num = rAIInfo.aao_magic_num;
      m_rAIInfo.r_avg_sum = rAIInfo.r_avg_sum;
      m_rAIInfo.gr_avg_sum = rAIInfo.gr_avg_sum;
      m_rAIInfo.gb_avg_sum = rAIInfo.gb_avg_sum;
      m_rAIInfo.b_avg_sum = rAIInfo.b_avg_sum;
      m_rAIInfo.segcache_hit = rAIInfo.segcache_hit;
      m_rAIInfo.motionpixel = rAIInfo.motionpixel;
      m_rAIInfo.me_valid = rAIInfo.me_valid;

      m_rAIInfo.fd_enable = rAIInfo.fd_enable;
      m_rAIInfo.fd_area_cnt = rAIInfo.fd_area_cnt;
      m_rAIInfo.genderNum = rAIInfo.genderNum;
      m_rAIInfo.poseNum = rAIInfo.poseNum;
      m_rAIInfo.landmarkNum = rAIInfo.landmarkNum;
      memcpy(&m_rAIInfo.fd_area, &rAIInfo.fd_area,
        sizeof(aiseg_fd_area_t)*m_rAIInfo.fd_area_cnt);

      ret = sem_post(&sem_AISA);
      if (ret != 0) {
        AI3AIMP_LOG("[%s][%d] error: ret(%d)",
          __FUNCTION__, m_rAIInfo.i4SensorIdx, ret);
      }
      // CAM_LOGD("[%s] after post : semAISA = %d, semAIGA = %d",
      // __FUNCTION__,sem_AISA,sem_AIGA);
      break;
#if 0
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
#endif
    default:
      AI3AIMP_LOG("[%s] No matching AI3A thread", __FUNCTION__);
      break;
  }
  return true;
}

ThreadAISEGImp::ThreadAISEGImp(unsigned char* buf,
                             AI3A_Thread i4AI3A_Thread,
                             AIInfo_T rAIInfo)
    : m_rAISAThread(),
      m_rAIGAThread(),
      m_rAIFSThread(),
      sem_AISA(),
      sem_AIGA(),
      sem_AIFS() {
  int32_t ret = 0;
  switch (i4AI3A_Thread) {
    case AI3A_THREAD_SEG:
      ret = sem_init(&(sem_AISA), 0, 0);
      if (ret != 0) {
        AI3AIMP_LOG("[%s] error: ret(%d)", __FUNCTION__, ret);
      }
      m_p_yuv_stat = reinterpret_cast<char*>(buf);
      ::pthread_create(&m_rAISAThread, NULL, sendRequest_Seg, this);
      // CAM_LOGD("[%s][%d] semAISA = %d, semAIGA = %d",
      // __FUNCTION__,i4AI3A_Thread,sem_AISA,sem_AIGA);
      break;
#if 0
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
#endif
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

ThreadAISEGImp::~ThreadAISEGImp() {}

void* ThreadAISEGImp::sendRequest_Seg(void* pArg) {
  // set thread name
  int32_t ret = ::prctl(PR_SET_NAME, "AISEG_Thread", 0, 0, 0);
  if (ret != 0) {
    AI3AIMP_LOG("[%s] error: ret(%d)", __FUNCTION__, ret);
  }
  mtkcam_perfctrl_set_affinity();
  std::mutex m_aisa_mtx;

  ThreadAISEGImp* _this = reinterpret_cast<ThreadAISEGImp*>(pArg);

  int32_t m_i4AAAtraceEnable = 1;
  m_i4AAAtraceEnable = NSCam::Utils::Properties::property_get_int32(
    "vendor.ai3a.aaatrace.enable", 1);
  m_i4DbgCatEnable = NSCam::Utils::Properties::property_get_int32(
    "vendor.autotesttool.enable", 0);
  int32_t bAIFSDisable = 0;
  bAIFSDisable = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aifs.disable", 1);
  int32_t m_i4DgbLog = 0;
  m_i4DgbLog = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg_log.enable", 0);

  // aiseg output
  aiseg_info_t rAIAWBinfo;
  // aiseg lib
  size_t size, imgSize;
  aisa_runtime_info_t aisa_runtime_info = {};
  aisa_output_t paisa_out = {};

#if ME_ENABLE
  // segcache lib
  void* segcache_param = NULL;
  segcache_output_t segcache_out = {};
  segcache_runtime_info_t segcache_runtime_info = {};
#endif

  // fd info
  int32_t fd_count = 0;
  int32_t len = 1;

  while (1) {
    ret = sem_wait(&_this->sem_AISA);
    if (ret != 0) {
      AI3AIMP_LOG("[%s][%d] error: ret(%d)",
        __FUNCTION__, _this->m_rAIInfo.i4SensorIdx, ret);
    }

    std::lock_guard<std::mutex> autolock(m_aisa_mtx);
    eAISA_RETURN_CODE aisa_ret = eAISA_RETURN_NONE;
    eSEGCACHE_RETURN_CODE segcache_ret = eSEGCACHE_RETURN_NONE;

    rAIAWBinfo.map_sp = NULL;
    for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
      rAIAWBinfo.map_buf[i].semantic_buf = NULL;
    }

    memset(&rAIAWBinfo, 0, sizeof(aiseg_info_t));
    size = _this->m_rAIInfo.rCRZCfg.width *
           _this->m_rAIInfo.rCRZCfg.height * 2;
    imgSize = _this->m_rAIInfo.rCRZCfg.width *
              _this->m_rAIInfo.rCRZCfg.height * 2;
    fd_count =
      std::min(AISEG_MAX_FD_METER_AREAS, _this->m_rAIInfo.fd_area_cnt);

    if (_this->m_rAIInfo.eSaState == AI3A_STATE_INIT) {
#if ME_ENABLE
      //*** segcache init
      AISEG_TRACE_D("segcache_init");
      segcache_param = AISEG::segcache_init(&segcache_out);
      AISEG_TRACE_END_D;
#endif

      //*** aisa init
      aisa_input_t rinput_info = {};
      prepareInit(_this->m_rAIInfo, rinput_info, paisa_out);

      AISEG_TRACE_D("aisa_init");
      _this->p_param = AISEG::aisa_init(rinput_info, &paisa_out);
      AISEG_TRACE_END_D;

      AISEG_TRACE_D("aisa_getQueueLen");
      if (_this->p_param != NULL) {
        len = AISEG::aisa_getQueueLen(_this->p_param);
      }
      AISEG_TRACE_END_D;
      rAIAWBinfo.len = len;

      _this->m_rAIInfo.p_param = _this->p_param;

      // get ndd dump size
      _this->m_rAIInfo.semantic_ndd.buf_size =
        paisa_out.semantic_map.ndd.valid_size;
      _this->m_rAIInfo.semantic_ndd.max_size =
        paisa_out.semantic_map.ndd.max_size;
      _this->m_rAIInfo.person_ndd.buf_size =
        paisa_out.person_map.ndd.valid_size;
      _this->m_rAIInfo.person_ndd.max_size =
        paisa_out.person_map.ndd.max_size;

      // get p2 ndd dump size
      for (int32_t i = 0; i < paisa_out.vec_p2_map.size(); i++) {
        _this->m_rAIInfo.map_ndd[i + AISEG_MAP_P2_R1].buf_size =
          paisa_out.vec_p2_map[i].ndd.valid_size;
        _this->m_rAIInfo.map_ndd[i + AISEG_MAP_P2_R1].max_size =
          paisa_out.vec_p2_map[i].ndd.max_size;
      }

      // get aiseg output size
      _this->m_rAIInfo.i4_sa_bufSize = paisa_out.size;

      AI3AIMP_LOG("[%s][%d][req %" PRIu64 "] aisa_init done - p_param(%p)"
        " buf_size(%d) [ndd][semantic] valid_size(%d) maxsize(%d)"
        " [person] valid_size(%d) maxsize(%d)"
        " [p2_ndd] vec_p2_map(%lu) valid_size(%d) maxsize(%d)",
        __FUNCTION__, _this->m_rAIInfo.i4SensorIdx,
        _this->m_rAIInfo.u4MagicNum, _this->m_rAIInfo.p_param,
        _this->m_rAIInfo.i4_sa_bufSize, _this->m_rAIInfo.semantic_ndd.buf_size,
        _this->m_rAIInfo.semantic_ndd.max_size,
        _this->m_rAIInfo.person_ndd.buf_size,
        _this->m_rAIInfo.person_ndd.max_size,
        paisa_out.vec_p2_map.size(),
        _this->m_rAIInfo.map_ndd[AISEG_MAP_P2_R1].buf_size,
        _this->m_rAIInfo.map_ndd[AISEG_MAP_P2_R1].max_size);

      rAIAWBinfo.i4SensorDev = _this->m_rAIInfo.i4SensorDev;
      rAIAWBinfo.p_sa_buf = rAIAWBinfo.p_sa_buf2 = NULL;
      rAIAWBinfo.u4MagicNum_SA = 0;
      rAIAWBinfo.semantic_class_ver = paisa_out.semantic_map.class_ver;
      rAIAWBinfo.person_class_ver = paisa_out.person_map.class_ver;
      rAIAWBinfo.semantic_ndd.buf_size =
        _this->m_rAIInfo.semantic_ndd.buf_size;
      rAIAWBinfo.semantic_ndd.max_size =
        _this->m_rAIInfo.semantic_ndd.max_size;
      rAIAWBinfo.person_ndd.buf_size =
        _this->m_rAIInfo.person_ndd.buf_size;
      rAIAWBinfo.person_ndd.max_size =
        _this->m_rAIInfo.person_ndd.max_size;
      rAIAWBinfo.i4sa_bufsize = _this->m_rAIInfo.i4_sa_bufSize;

      //*** update result to mgr
      if (_this->p_param != NULL) {
        // init aisa output buffer in ai3a mgr after lib init successfully
        if (AisegMgr::getInstance(_this->m_rAIInfo.i4SensorIdx) != NULL) {
          AisegMgr::getInstance(_this->m_rAIInfo.i4SensorIdx)
            ->initBuf(AI3A_THREAD_SEG, _this->m_rAIInfo);
          AisegMgr::getInstance(_this->m_rAIInfo.i4SensorIdx)
            ->setAIAWBInfo(AI3A_THREAD_SEG, rAIAWBinfo, _this->m_rAIInfo,
                           _this->p_param);
        }
      } else {
        // aisa init fail
        AI3AIMP_LOG("[%s][%d] error (cannot be NULL) - p_param(%p) p_map(%p)",
          __FUNCTION__, _this->m_rAIInfo.i4SensorIdx,
          _this->p_param, _this->m_rAIInfo.p_sa_buf);

        if (AisegMgr::getInstance(_this->m_rAIInfo.i4SensorIdx) != NULL) {
          AisegMgr::getInstance(_this->m_rAIInfo.i4SensorIdx)
            ->doErrorHandling(AI3A_THREAD_SEG, rAIAWBinfo, _this->m_rAIInfo,
                              _this->p_param);
        }
        break;
      }
    } else if (_this->m_rAIInfo.eSaState == AI3A_STATE_UNINIT) {
      AI3AIMP_LOG("[%s][%d][req %" PRIu64 "] aisa deinit - param(%p) ",
        __FUNCTION__, _this->m_rAIInfo.i4SensorIdx,
        _this->m_rAIInfo.u4MagicNum, _this->m_rAIInfo.p_param);

#if ME_ENABLE
      //*** segcache deinit
      AISEG_TRACE_D("segcache_deinit");
      if (segcache_param)
        segcache_ret = AISEG::segcache_deinit(segcache_param);
      AISEG_TRACE_END_D;
#endif

      //*** aisa deinit
      AISEG_TRACE_D("aisa_deinit");
      if (_this->m_rAIInfo.p_param != NULL)
        aisa_ret = AISEG::aisa_deinit(_this->m_rAIInfo.p_param);
      AISEG_TRACE_END_D;

      AI3AIMP_LOG("[%s][%d][req %" PRIu64 "] segcache_ret(%d) aisa_ret(%d)",
        __FUNCTION__, _this->m_rAIInfo.i4SensorIdx,
        _this->m_rAIInfo.u4MagicNum, segcache_ret, aisa_ret);

      if (AisegMgr::getInstance(_this->m_rAIInfo.i4SensorIdx) != NULL) {
        AisegMgr::getInstance(_this->m_rAIInfo.i4SensorIdx)
          ->uninitBuf(AI3A_THREAD_SEG);
      }
      break;
    } else if (_this->m_rAIInfo.eSaState == AI3A_STATE_RUN) {
#if ME_ENABLE
      //*** segcache run
      memset(&segcache_runtime_info, 0, sizeof(segcache_runtime_info_t));
      // fd info for segcache
      for (int32_t fd_idx = 0; fd_idx < fd_count; fd_idx++) {
        segcache_runtime_info.fd_area[fd_idx].left =
          _this->m_rAIInfo.fd_area[fd_idx].left;
        segcache_runtime_info.fd_area[fd_idx].top =
          _this->m_rAIInfo.fd_area[fd_idx].top;
        segcache_runtime_info.fd_area[fd_idx].right =
          _this->m_rAIInfo.fd_area[fd_idx].right;
        segcache_runtime_info.fd_area[fd_idx].bottom =
          _this->m_rAIInfo.fd_area[fd_idx].bottom;
        segcache_runtime_info.fd_area[fd_idx].weight =
          _this->m_rAIInfo.fd_area[fd_idx].weight;
        segcache_runtime_info.fd_area[fd_idx].score =
          _this->m_rAIInfo.fd_area[fd_idx].score;
        segcache_runtime_info.fd_area[fd_idx].id =
          _this->m_rAIInfo.fd_area[fd_idx].id;
        segcache_runtime_info.fd_area[fd_idx].type =
          _this->m_rAIInfo.fd_area[fd_idx].type;
        segcache_runtime_info.fd_area[fd_idx].motion[0] =
          _this->m_rAIInfo.fd_area[fd_idx].motion[0];
        segcache_runtime_info.fd_area[fd_idx].motion[1] =
          _this->m_rAIInfo.fd_area[fd_idx].motion[1];
        for (int32_t i = 0; i< AIPS_LANDMARK_INDEX_NUM; i++) {
          for (int32_t j = 0; j < AIPS_LANDMARK_POINT_NUM; j++) {
            segcache_runtime_info.fd_area[fd_idx].landmark[i][j] =
            _this->m_rAIInfo.fd_area[fd_idx].landmark[i][j];
          }
        }
        segcache_runtime_info.fd_area[fd_idx].landmark_cv =
          _this->m_rAIInfo.fd_area[fd_idx].landmark_cv;
        segcache_runtime_info.fd_area[fd_idx].landmark_rip =
          _this->m_rAIInfo.fd_area[fd_idx].landmark_rip;
        segcache_runtime_info.fd_area[fd_idx].landmark_rop =
          _this->m_rAIInfo.fd_area[fd_idx].landmark_rop;
        segcache_runtime_info.fd_area[fd_idx].gender_info =
          _this->m_rAIInfo.fd_area[fd_idx].gender_info;
        }

      // me info
      aiseg_me_result_t* p_me_info =
        reinterpret_cast<aiseg_me_result_t*>(_this->m_rAIInfo.me_result);
      segcache_runtime_info.segcache_me_result.is_valid = p_me_info->is_valid;
      segcache_runtime_info.segcache_me_result.mag_num = p_me_info->mag_num;
      segcache_runtime_info.segcache_me_result.time_stamp =
        p_me_info->time_stamp;

      // rgb sum
      segcache_runtime_info.r_avg_sum = _this->m_rAIInfo.r_avg_sum;
      segcache_runtime_info.gr_avg_sum = _this->m_rAIInfo.gr_avg_sum;
      segcache_runtime_info.gb_avg_sum = _this->m_rAIInfo.gb_avg_sum;
      segcache_runtime_info.b_avg_sum = _this->m_rAIInfo.b_avg_sum;
      // segcache lib run
      AI3AIMP_LOG_IF(m_i4DgbLog,
        "[%s][%d][req %" PRIu64 "] segcache_run - "
        "[ME]valid(%d) [RGBsum] %" PRIu64 "/%" PRIu64 "/"
        "%" PRIu64 "/%" PRIu64 "",
        __FUNCTION__, _this->m_rAIInfo.i4SensorIdx,
        _this->m_rAIInfo.u4MagicNum,
        segcache_runtime_info.segcache_me_result.is_valid,
        segcache_runtime_info.r_avg_sum, segcache_runtime_info.gr_avg_sum,
        segcache_runtime_info.gb_avg_sum, segcache_runtime_info.b_avg_sum);
      segcache_ret = AISEG::segcache_run
        (segcache_runtime_info, segcache_param, &segcache_out);
#endif

      AI3AIMP_LOG_IF(m_i4DgbLog,
        "[%s][%d] segcache_ret(%d)",
        __FUNCTION__, _this->m_rAIInfo.i4SensorIdx, segcache_ret);

      //*** aisa run
      if ((_this->p_param != NULL) && (_this->m_rAIInfo.p_sa_buf != NULL) &&
          (_this->m_rAIInfo.p_sa_buf2 != NULL)) {
        AISEG_TRACE_D("aisa_getQueueLen");
        len = AISEG::aisa_getQueueLen(_this->p_param);
        AISEG_TRACE_END_D;
        rAIAWBinfo.len = len;

        prepareRun(_this->m_rAIInfo, aisa_runtime_info, paisa_out);

        // aisa lib run
        AISEG_TRACE_D("aisa_run");
        aisa_ret = AISEG::aisa_run(aisa_runtime_info, _this->p_param,
                   &paisa_out);
        AISEG_TRACE_END_D;

        rAIAWBinfo.i4SensorDev = _this->m_rAIInfo.i4SensorDev;
        rAIAWBinfo.u4MagicNum_SA = _this->m_rAIInfo.u4MagicNum;

        if (aisa_ret == eAISA_RETURN_SUCCESS) {
          // prepare debug output
          if (_this->m_rAIInfo.i4DumpdbgEnable) {
            _this->m_rAIInfo.p_dbg_out =
                (unsigned char*)_this->m_rAIInfo.vpubuff_info.ppbuff;
            _this->m_rAIInfo.i4_dbg_size = VPU_OUTPUT_SIZE;
            AI3AIMP_LOG(
                "[%s][%d] aisa dump dbg output - ion_drv_handle(%d) sharefd"
                "(%d) p_dbg_out(%p) i4_dbg_size(%d)",
                __FUNCTION__, _this->m_rAIInfo.i4SensorIdx,
                _this->m_rAIInfo.vpubuff_info.ion_drv_handle,
                _this->m_rAIInfo.vpubuff_info.crzo_fd,
                _this->m_rAIInfo.p_dbg_out, _this->m_rAIInfo.i4_dbg_size);
          }
          rAIAWBinfo.i4OutputValid = 1;
          // semantic output buf
          rAIAWBinfo.p_sa_buf =
            reinterpret_cast<MVOID*>(paisa_out.semantic_map.map_ptr);
          rAIAWBinfo.semantic_class_ver = paisa_out.semantic_map.class_ver;
          // person output buf
          rAIAWBinfo.p_sa_buf2 =
            reinterpret_cast<MVOID*>(paisa_out.person_map.map_ptr);
          rAIAWBinfo.person_class_ver = paisa_out.person_map.class_ver;

          // p2 map output
          for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
            rAIAWBinfo.map_buf[i].semantic_buf = NULL;
            rAIAWBinfo.map_buf[i] = _this->m_rAIInfo.map_buf[i];
            _this->m_rAIInfo.map_buf[i].semantic_buf = NULL;
          }

          rAIAWBinfo.map_sp = NULL;
          rAIAWBinfo.map_sp = std::move(_this->m_rAIInfo.map_sp);

          // semantic ndd buf
          rAIAWBinfo.semantic_ndd.buf = paisa_out.semantic_map.ndd.ndd_ptr;
          rAIAWBinfo.semantic_ndd.buf_size =
            paisa_out.semantic_map.ndd.valid_size;
          rAIAWBinfo.semantic_ndd.max_size =
            paisa_out.semantic_map.ndd.max_size;
          // person ndd buf
          rAIAWBinfo.person_ndd.buf = paisa_out.person_map.ndd.ndd_ptr;
          rAIAWBinfo.person_ndd.buf_size =
            paisa_out.person_map.ndd.valid_size;
          rAIAWBinfo.person_ndd.max_size = paisa_out.person_map.ndd.max_size;
          // p2 ndd buf
          for (int32_t i = 0; i < (AISEG_MAP_INDEX_NUM - AISEG_MAP_IMAGEBUF);
            i++) {
            if (i < paisa_out.vec_p2_map.size()) {
              rAIAWBinfo.map_ndd[i].buf = paisa_out.vec_p2_map[i].ndd.ndd_ptr;
              rAIAWBinfo.map_ndd[i].buf_size =
                paisa_out.vec_p2_map[i].ndd.valid_size;
              rAIAWBinfo.map_ndd[i].max_size =
                paisa_out.vec_p2_map[i].ndd.max_size;
              rAIAWBinfo.map_buf[i + AISEG_MAP_IMAGEBUF].semantic_class_ver =
                paisa_out.vec_p2_map[i].class_ver;
            }
          }

          rAIAWBinfo.i4orientation = paisa_out.orientation;
          rAIAWBinfo.aao_magic_num = _this->m_rAIInfo.aao_magic_num;

          // fd info for output
          rAIAWBinfo.fd_num = _this->m_rAIInfo.fd_area_cnt;
          rAIAWBinfo.genderNum = _this->m_rAIInfo.genderNum;
          rAIAWBinfo.poseNum = _this->m_rAIInfo.poseNum;
          rAIAWBinfo.landmarkNum = _this->m_rAIInfo.landmarkNum;
          memcpy(&rAIAWBinfo.fd_area, &_this->m_rAIInfo.fd_area,
            sizeof(aiseg_fd_area_t) * rAIAWBinfo.fd_num);

          // fs info
          rAIAWBinfo.fs_count = paisa_out.ps_count;

          for (int32_t fd_idx = 0; fd_idx < fd_count; fd_idx++) {
            rAIAWBinfo.fs_info[fd_idx].fs_enable =
              paisa_out.ps_info[fd_idx].ps_enable;
            rAIAWBinfo.fs_info[fd_idx].fd_idx =
              paisa_out.ps_info[fd_idx].fd_dx;
            rAIAWBinfo.fs_info[fd_idx].fs_area.crop_int_x =
              paisa_out.ps_info[fd_idx].ps_area.crop_int_x;
            rAIAWBinfo.fs_info[fd_idx].fs_area.crop_int_y =
              paisa_out.ps_info[fd_idx].ps_area.crop_int_y;
            rAIAWBinfo.fs_info[fd_idx].fs_area.crop_end_x =
              paisa_out.ps_info[fd_idx].ps_area.crop_end_x;
            rAIAWBinfo.fs_info[fd_idx].fs_area.crop_end_y =
              paisa_out.ps_info[fd_idx].ps_area.crop_end_y;
            rAIAWBinfo.fs_info[fd_idx].fs_area.crop_width =
              paisa_out.ps_info[fd_idx].ps_area.crop_width;
            rAIAWBinfo.fs_info[fd_idx].fs_area.crop_height =
              paisa_out.ps_info[fd_idx].ps_area.crop_height;
          }

          // person detetcion
          rAIAWBinfo.det_info.detect_count = paisa_out.det_info.detect_count;
          rAIAWBinfo.det_info.class_ver = paisa_out.det_info.class_ver;
          int32_t detect_count =
            std::min(paisa_out.det_info.detect_count, AISA_MAX_DETECT_AREAS);

          for (int32_t i = 0; i < detect_count; i++) {
            rAIAWBinfo.det_info.det_area[i].left =
              (paisa_out.det_info.det_area[i].left + 1000) *
              _this->m_rAIInfo.tg_size_w / 2000;
            rAIAWBinfo.det_info.det_area[i].top =
              (paisa_out.det_info.det_area[i].top + 1000) *
              _this->m_rAIInfo.tg_size_h / 2000;
            rAIAWBinfo.det_info.det_area[i].right =
              (paisa_out.det_info.det_area[i].right + 1000) *
              _this->m_rAIInfo.tg_size_w / 2000;
            rAIAWBinfo.det_info.det_area[i].bottom =
              (paisa_out.det_info.det_area[i].bottom + 1000) *
              _this->m_rAIInfo.tg_size_h / 2000;
            rAIAWBinfo.det_info.det_area[i].score =
              paisa_out.det_info.det_area[i].score;
            rAIAWBinfo.det_info.det_area[i].type =
              paisa_out.det_info.det_area[i].type;
          }

          if (m_i4DbgCatEnable) {
            AI3AIMP_LOG("[CAT][AWB] sensor_index:%d SAMagicNum:%" PRIu64 " "
            "YUVSizeW:%d "
            "YUVSizeH:%d Rotate:%d ErrCode:%d AISARun:Stamp\n",
            _this->m_rAIInfo.i4SensorIdx, _this->m_rAIInfo.u4MagicNum,
            _this->m_rAIInfo.rCRZCfg.width,
            _this->m_rAIInfo.rCRZCfg.height,
            _this->m_rAIInfo.i4Orientation, aisa_ret);
          }
        } else {
          rAIAWBinfo.i4OutputValid = 0;
          AI3AIMP_LOG("[%s] aisa run Error (0x%x) - magicnum(%" PRIu64 ")",
            __FUNCTION__, aisa_ret, rAIAWBinfo.u4MagicNum_SA);
          if (m_i4DbgCatEnable) {
            AI3AIMP_LOG("[CAT][AWB] sensor_index:%d SAMagicNum:%" PRIu64 " "
            "YUVSizeW:%d "
            "YUVSizeH:%d ErrCode:%d SARunChk:Fail\n",
            _this->m_rAIInfo.i4SensorIdx, _this->m_rAIInfo.u4MagicNum,
            _this->m_rAIInfo.rCRZCfg.width ,
            _this->m_rAIInfo.rCRZCfg.height, aisa_ret);
          }
        }

        if (AisegMgr::getInstance(_this->m_rAIInfo.i4SensorIdx) != NULL) {
          AisegMgr::getInstance(_this->m_rAIInfo.i4SensorIdx)
            ->setAIAWBInfo(AI3A_THREAD_SEG, rAIAWBinfo, _this->m_rAIInfo,
                           _this->p_param);
        }
        rAIAWBinfo.map_sp = NULL;
        for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
          rAIAWBinfo.map_buf[i].semantic_buf = NULL;
        }
      } else {
        rAIAWBinfo.i4OutputValid = 0;
        AI3AIMP_LOG("[%s] cannot run aisa - magicnum(%" PRIu64 ")",
          __FUNCTION__, rAIAWBinfo.u4MagicNum_SA);

        if (AisegMgr::getInstance(_this->m_rAIInfo.i4SensorIdx) != NULL) {
          AisegMgr::getInstance(_this->m_rAIInfo.i4SensorIdx)
            ->setAIAWBInfo(AI3A_THREAD_SEG, rAIAWBinfo, _this->m_rAIInfo,
                           _this->p_param);
        }
        rAIAWBinfo.map_sp = NULL;
        for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
          rAIAWBinfo.map_buf[i].semantic_buf = NULL;
        }
      }
    } else {
      _this->p_param = _this->m_rAIInfo.p_param;
    }
  }

  ret = pthread_detach(pthread_self());
  if (ret != 0) {
    AI3AIMP_LOG("[%s] error: ret(%d)", __FUNCTION__, ret);
  }
  AI3AIMP_LOG("[%s] thread Done", __FUNCTION__);

  return NULL;
}

void* ThreadAISEGImp::sendRequest_E2E(MVOID* pArg) {
#if 0
  // set thread name
  ::prctl(PR_SET_NAME, "AIGAThread", 0, 0, 0);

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

    if (_this->m_rAIInfo.eGaState == AI3A_STATE_INIT) {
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

        AisegMgr::getInstance(_this->m_rAIInfo.i4SensorIdx)
            ->initBuf(AI3A_THREAD_E2E, _this->m_rAIInfo);
        AisegMgr::getInstance(_this->m_rAIInfo.i4SensorIdx)
            ->setAIAWBInfo(AI3A_THREAD_E2E, rAIAWBinfo, _this->m_rAIInfo,
                           _this->p_aiga_member);
      } else {
        _this->m_rAIInfo.p_aimember = NULL;
        AI3AIMP_LOG("[%s] aiga_init fail - eErr = %d ", __FUNCTION__, eErr);

        AisegMgr::getInstance(_this->m_rAIInfo.i4SensorIdx)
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

      AisegMgr::getInstance(_this->m_rAIInfo.i4SensorIdx)
          ->uninitBuf(AI3A_THREAD_E2E);

      break;
    } else if (_this->m_rAIInfo.eGaState == AI3A_STATE_RUN) {
      if ((_this->p_aiga_member != NULL) &&
          (_this->m_rAIInfo.p_ga_buf != NULL)) {
        // AIGA runtime
        rinput_info.p_aao = NULL;
        rinput_info.p_map = _this->m_rAIInfo.p_ga_buf;

        // get AAO hls address
        auto stt_info = reinterpret_cast<const stt_output_info*>
          (_this->m_rAIInfo.ga_sp->data());
        if (stt_info != NULL) {
          // AI3AIMP_LOG("[%s]hls (%p) , (%p) ",
          // __FUNCTION__,
          // const_cast<aao_raw_data*>(&stt_info->raw_stat.aao),
          // _this->m_rAIInfo.hls_aao);

          // preprocess
          if (m_i4AAAtraceEnable)
            AAA_TRACE_D("aiga_preprocess");

          eErr = aiga_hls_preprocess(const_cast<aao_raw_data*>
              (&stt_info->raw_stat.aao), _this->p_aiga_member);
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

        AisegMgr::getInstance(_this->m_rAIInfo.i4SensorIdx)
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
#endif
  return NULL;
}

void* ThreadAISEGImp::sendRequest_FS(MVOID* pArg) {
#if 0
  // set thread name
  ::prctl(PR_SET_NAME, "AIFSThread", 0, 0, 0);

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

    if (_this->m_rAIInfo.eFsState == AI3A_STATE_INIT) {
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
        AisegMgr::getInstance(_this->m_rAIInfo.i4SensorIdx)
          ->initBuf(AI3A_THREAD_FS, _this->m_rAIInfo);
        AisegMgr::getInstance(_this->m_rAIInfo.i4SensorIdx)
          ->setAIAWBInfo(AI3A_THREAD_FS, rAIAWBinfo, _this->m_rAIInfo,
                           _this->p_aifs_member);
      } else {
        // AIFS init fail
        AI3AIMP_LOG(
            "[%s] error (cannot be NULL)-p_aifs_member = %p, p_map = %p",
            __FUNCTION__, _this->p_aifs_member, _this->m_rAIInfo.p_fs_buf);
        AisegMgr::getInstance(_this->m_rAIInfo.i4SensorIdx)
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

      AisegMgr::getInstance(_this->m_rAIInfo.i4SensorIdx)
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
            auto stt_info = reinterpret_cast<const stt_output_info*>
                (_this->m_rAIInfo.fa_sp->data());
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
                                       (&stt_info->raw_stat.aao);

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

        AisegMgr::getInstance(_this->m_rAIInfo.i4SensorIdx)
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
#endif
  return NULL;
}

bool ThreadAISEG::doAISeg(AIInfo_T& rAIInfo) {
    aisa_output_t paisa_out = {};
    void* p_param = 0;
    eAISA_RETURN_CODE err_ret = eAISA_RETURN_NONE;

    /*** aisa init ***/
    aisa_input_t rinput_info;

    rinput_info.force_cpu_pp = 0;  // 1:cpu
    rinput_info.aao_w_size = rAIInfo.i4windownum_x;
    rinput_info.aao_h_size = rAIInfo.i4windownum_y;
    rinput_info.crop_input.crop_int_x = rAIInfo.rCRZCfg.x;
    rinput_info.crop_input.crop_sub_x = 0;
    rinput_info.crop_input.crop_int_y = rAIInfo.rCRZCfg.y;
    rinput_info.crop_input.crop_sub_y = 0;
    rinput_info.crop_input.crop_width = rAIInfo.rCRZCfg.width;
    rinput_info.crop_input.crop_height = rAIInfo.rCRZCfg.height;
    rinput_info.is_cap = 1;

    rinput_info.model_version =
      rAIInfo.db_param.aisegenable_group.cap_modelname;
    // tuning info
    rinput_info.tuning_info.calc_psfd_enable =
      rAIInfo.db_param.aisegenable_group.calc_psfd_en;
    rinput_info.tuning_info.fd_loop_range =
      rAIInfo.db_param.aisegenable_group.fd_loop_range;
    rinput_info.tuning_info.min_fd_size_thr =
      rAIInfo.db_param.aisegenable_group.fd_size_thr;
    rinput_info.tuning_info.smooth_en =
      rAIInfo.db_param.aisegenable_group.smooth_en;
    rinput_info.tuning_info.smooth_num =
      rAIInfo.db_param.aisegenable_group.smooth_num;
    rinput_info.tuning_info.merge_en =
      rAIInfo.db_param.aisegenable_group.merge_en;
    rinput_info.tuning_info.merge_conf_thr =
      rAIInfo.db_param.aisegenable_group.merge_conf_thr;
    rinput_info.tuning_info.cap_merge_en =
      rAIInfo.db_param.aisegenable_group.cap_merge_en;
    rinput_info.tuning_info.cap_merge_conf_thr =
      rAIInfo.db_param.aisegenable_group.cap_merge_conf_thr;
    // fdwin
    rinput_info.tuning_info.fdwin.left_padding =
      rAIInfo.db_param.aisegenable_group.fdwin[0];
    rinput_info.tuning_info.fdwin.right_padding =
      rAIInfo.db_param.aisegenable_group.fdwin[1];
    rinput_info.tuning_info.fdwin.top_padding =
      rAIInfo.db_param.aisegenable_group.fdwin[2];
    rinput_info.tuning_info.fdwin.bottom_padding =
      rAIInfo.db_param.aisegenable_group.fdwin[3];

    AI3AIMP_LOG(
      "[%s()][%d][aisa_init] rinput_info - force_cpu(%d) aao x/y(%d/%d)"
      "model_ver(%d) crop x/y(%d/%d) crop w/h(%d/%d) is_cap(%d) "
      "[tuning info] calc_psfd_en(%d) fd_loop_range(%d) min_fd_size_thr(%d) "
      "smooth en/num(%d/%d) [merge] en/conf_thr(%d/%d) cap(%d/%d)"
      "[fdwin] (%d/%d/%d/%d)",
       __FUNCTION__,
      rAIInfo.i4SensorIdx, rinput_info.force_cpu_pp,
      rinput_info.aao_w_size, rinput_info.aao_h_size,
      rinput_info.model_version,
      rinput_info.crop_input.crop_int_x, rinput_info.crop_input.crop_int_y,
      rinput_info.crop_input.crop_width, rinput_info.crop_input.crop_height,
      rinput_info.is_cap,
      rinput_info.tuning_info.calc_psfd_enable,
      rinput_info.tuning_info.fd_loop_range,
      rinput_info.tuning_info.min_fd_size_thr,
      rinput_info.tuning_info.smooth_en, rinput_info.tuning_info.smooth_num,
      rinput_info.tuning_info.merge_en,
      rinput_info.tuning_info.merge_conf_thr,
      rinput_info.tuning_info.cap_merge_en,
      rinput_info.tuning_info.cap_merge_conf_thr,
      rinput_info.tuning_info.fdwin.left_padding,
      rinput_info.tuning_info.fdwin.right_padding,
      rinput_info.tuning_info.fdwin.top_padding,
      rinput_info.tuning_info.fdwin.bottom_padding);

      AISEG_TRACE_D("aisa_init_cap");
        p_param = AISEG::aisa_init(rinput_info, &paisa_out);
      AISEG_TRACE_END_D;

      /*** aisa run ***/
      if ((p_param == NULL) || (rAIInfo.p_sa_buf == NULL) ||
          (rAIInfo.p_sa_buf2 == NULL)) {
        AI3AIMP_LOG(
          "[%s()][%d][aisa_init] error (cannot be NULL) - p_param(%p) "
          "sa_buf(%p) sa_buf2(%p)",
          __FUNCTION__, rAIInfo.i4SensorIdx, p_param, rAIInfo.p_sa_buf,
          rAIInfo.p_sa_buf2);
        return MTRUE;
      }

      aisa_runtime_info_t runtime_info = {};
      runtime_info.orientation = rAIInfo.i4Orientation;
      runtime_info.crop_int_x = rAIInfo.rCRZCfg.x;
      runtime_info.crop_int_y = rAIInfo.rCRZCfg.y;
      runtime_info.crop_width = rAIInfo.rCRZCfg.width;
      runtime_info.crop_height = rAIInfo.rCRZCfg.height;
      runtime_info.crzobuff = (unsigned char*)
        rAIInfo.vpubuff_info.crzobuff;  // input yuv
      runtime_info.crzo_fd = rAIInfo.vpubuff_info.crzo_fd;

      paisa_out.semantic_map.map_ptr = (unsigned char*)rAIInfo.p_sa_buf;
      paisa_out.semantic_map.ndd.ndd_ptr =
        (unsigned char*)rAIInfo.p_sa_ndd_buf;
      paisa_out.person_map.map_ptr = (unsigned char*)rAIInfo.p_sa_buf2;
      paisa_out.person_map.ndd.ndd_ptr =
        (unsigned char*)rAIInfo.p_sa_ndd_buf2;

      AI3AIMP_LOG(
        "[%s][%d][aisa_run] orientation(%d) crop info: x/y(%d/%d) w/h(%d/%d) "
        "runtime_info.crzobuff(%p) aisa_map(%p) aisa_map2(%p)",
        __FUNCTION__, rAIInfo.i4SensorIdx,
        runtime_info.orientation, runtime_info.crop_int_x,
        runtime_info.crop_int_y, runtime_info.crop_width,
        runtime_info.crop_height,
        runtime_info.crzobuff,
        paisa_out.semantic_map.map_ptr, paisa_out.person_map.map_ptr);

      AISEG_TRACE_D("aisa_run_cap");
        err_ret = AISEG::aisa_run(runtime_info, p_param, &paisa_out);
      AISEG_TRACE_END_D;

      if (err_ret != eAISA_RETURN_SUCCESS) {
        AI3AIMP_LOG(
          "[%s()][%d][aisa_run] fail - param(%p) err(%d) ",
          __FUNCTION__, rAIInfo.i4SensorIdx, p_param, err_ret);
      }

      /*** aisa deinit ***/
      AISEG_TRACE_D("aisa_deinit_cap");
        AISEG::aisa_deinit(p_param);
      AISEG_TRACE_END_D;

  return MTRUE;
}

void* ThreadAISEG::doAISeg_init(AIInfo_T& rAIInfo, AIOut_T& rAIOut) {
  void* p_cap_param = NULL;
  aisa_output_t cap_aisa_out = {};

  /*** aisa init ***/
  aisa_input_t rinput_info;

  rinput_info.force_cpu_pp = 0;  // 1:cpu
  rinput_info.aao_w_size = rAIInfo.i4windownum_x;
  rinput_info.aao_h_size = rAIInfo.i4windownum_y;
  rinput_info.crop_input.crop_int_x = rAIInfo.rCRZCfg.x;
  rinput_info.crop_input.crop_sub_x = 0;
  rinput_info.crop_input.crop_int_y = rAIInfo.rCRZCfg.y;
  rinput_info.crop_input.crop_sub_y = 0;
  rinput_info.crop_input.crop_width = rAIInfo.rCRZCfg.width;
  rinput_info.crop_input.crop_height = rAIInfo.rCRZCfg.height;
  rinput_info.is_cap = 1;

  rinput_info.model_version =
    rAIInfo.db_param.aisegenable_group.cap_modelname;
  // tuning info
  rinput_info.tuning_info.calc_psfd_enable =
    rAIInfo.db_param.aisegenable_group.calc_psfd_en;
  rinput_info.tuning_info.fd_loop_range =
    rAIInfo.db_param.aisegenable_group.fd_loop_range;
  rinput_info.tuning_info.min_fd_size_thr =
    rAIInfo.db_param.aisegenable_group.fd_size_thr;
  rinput_info.tuning_info.smooth_en =
    rAIInfo.db_param.aisegenable_group.smooth_en;
  rinput_info.tuning_info.smooth_num =
    rAIInfo.db_param.aisegenable_group.smooth_num;
  rinput_info.tuning_info.merge_en =
    rAIInfo.db_param.aisegenable_group.merge_en;
  rinput_info.tuning_info.merge_conf_thr =
    rAIInfo.db_param.aisegenable_group.merge_conf_thr;
  rinput_info.tuning_info.cap_merge_en =
    rAIInfo.db_param.aisegenable_group.cap_merge_en;
  rinput_info.tuning_info.cap_merge_conf_thr =
    rAIInfo.db_param.aisegenable_group.cap_merge_conf_thr;
  // fdwin
  rinput_info.tuning_info.fdwin.left_padding =
    rAIInfo.db_param.aisegenable_group.fdwin[0];
  rinput_info.tuning_info.fdwin.right_padding =
    rAIInfo.db_param.aisegenable_group.fdwin[1];
  rinput_info.tuning_info.fdwin.top_padding =
    rAIInfo.db_param.aisegenable_group.fdwin[2];
  rinput_info.tuning_info.fdwin.bottom_padding =
    rAIInfo.db_param.aisegenable_group.fdwin[3];

  // allocated buf size from aiseg hal for capture
  cap_aisa_out.semantic_map.map_bufsize = rAIInfo.i4_sa_bufSize;
  cap_aisa_out.person_map.map_bufsize = rAIInfo.i4_sa_bufSize;

  AI3AIMP_LOG(
    "[%s()][%d][aisa_init] rinput_info - force_cpu(%d) aao x/y(%d/%d) "
    "model_ver(%d) crop x/y(%d/%d) crop w/h(%d/%d) is_cap(%d) buf_size(%d)"
    "[tuning info] calc_psfd_en(%d) fd_loop_range(%d) min_fd_size_thr(%d) "
    "smooth en/num(%d/%d) [merge] en/conf_thr(%d/%d) cap(%d/%d)"
    "[fdwin] (%d/%d/%d/%d)",
    __FUNCTION__,
    rAIInfo.i4SensorIdx, rinput_info.force_cpu_pp,
    rinput_info.aao_w_size, rinput_info.aao_h_size,
    rinput_info.model_version,
    rinput_info.crop_input.crop_int_x, rinput_info.crop_input.crop_int_y,
    rinput_info.crop_input.crop_width, rinput_info.crop_input.crop_height,
    rinput_info.is_cap,
    cap_aisa_out.semantic_map.map_bufsize,
    rinput_info.tuning_info.calc_psfd_enable,
    rinput_info.tuning_info.fd_loop_range,
    rinput_info.tuning_info.min_fd_size_thr,
    rinput_info.tuning_info.smooth_en, rinput_info.tuning_info.smooth_num,
    rinput_info.tuning_info.merge_en,
    rinput_info.tuning_info.merge_conf_thr,
    rinput_info.tuning_info.cap_merge_en,
    rinput_info.tuning_info.cap_merge_conf_thr,
    rinput_info.tuning_info.fdwin.left_padding,
    rinput_info.tuning_info.fdwin.right_padding,
    rinput_info.tuning_info.fdwin.top_padding,
    rinput_info.tuning_info.fdwin.bottom_padding);
  AISEG_TRACE_D("aisa_init_cap");
    p_cap_param = AISEG::aisa_init(rinput_info, &cap_aisa_out);
  AISEG_TRACE_END_D;

  rAIOut.semantic_ndd.buf_size = cap_aisa_out.semantic_map.ndd.valid_size;
  rAIOut.semantic_ndd.max_size = cap_aisa_out.semantic_map.ndd.max_size;
  rAIOut.person_ndd.buf_size = cap_aisa_out.person_map.ndd.valid_size;
  rAIOut.person_ndd.max_size = cap_aisa_out.person_map.ndd.max_size;

  AI3AIMP_LOG("[%s][%d]aisa_init done - p_param(%p) bufsize(%d)"
    " [ndd][semantic] valid_size(%d) maxsize(%d)"
    " [person] valid_size(%d) maxsize(%d)",
    __FUNCTION__, rAIInfo.i4SensorIdx, p_cap_param, cap_aisa_out.size,
    rAIOut.semantic_ndd.buf_size, rAIOut.semantic_ndd.max_size,
    rAIOut.person_ndd.buf_size, rAIOut.person_ndd.max_size);

  return p_cap_param;
}

bool ThreadAISEG::doAISeg_run(AIInfo_T& rAIInfo) {
  aisa_output_t cap_aisa_out = {};
  eAISA_RETURN_CODE err_ret = eAISA_RETURN_NONE;

  /*** aisa run ***/
  if ((rAIInfo.p_param == NULL) || (rAIInfo.p_sa_buf == NULL) ||
      (rAIInfo.p_sa_buf2 == NULL)) {
    AI3AIMP_LOG(
      "[%s()][%d][aisa_init] error (cannot be NULL) - p_cap_param(%p) "
      "sa_buf(%p) sa_buf2(%p)",
      __FUNCTION__, rAIInfo.i4SensorIdx, rAIInfo.p_param, rAIInfo.p_sa_buf,
      rAIInfo.p_sa_buf2);
    return MTRUE;
  }

  aisa_runtime_info_t runtime_info = {};
  runtime_info.orientation = rAIInfo.i4Orientation;
  runtime_info.crop_int_x = rAIInfo.rCRZCfg.x;
  runtime_info.crop_int_y = rAIInfo.rCRZCfg.y;
  runtime_info.crop_width = rAIInfo.rCRZCfg.width;
  runtime_info.crop_height = rAIInfo.rCRZCfg.height;
  runtime_info.crzobuff = (unsigned char*)
    rAIInfo.vpubuff_info.crzobuff;  // input yuv
  runtime_info.crzo_fd = rAIInfo.vpubuff_info.crzo_fd;

  cap_aisa_out.semantic_map.map_ptr =
    (unsigned char*)rAIInfo.p_sa_buf;
  cap_aisa_out.semantic_map.ndd.ndd_ptr =
    (unsigned char*)rAIInfo.p_sa_ndd_buf;
  cap_aisa_out.person_map.map_ptr =
    (unsigned char*)rAIInfo.p_sa_buf2;
  cap_aisa_out.person_map.ndd.ndd_ptr =
    (unsigned char*)rAIInfo.p_sa_ndd_buf2;

  cap_aisa_out.semantic_map.map_width = CAP_MAP_SIZE_WIDTH;
  cap_aisa_out.semantic_map.map_height = CAP_MAP_SIZE_HEIGHT;
  cap_aisa_out.semantic_map.map_bufsize = rAIInfo.i4_sa_bufSize;
  cap_aisa_out.person_map.map_width = CAP_MAP_SIZE_WIDTH;
  cap_aisa_out.person_map.map_height = CAP_MAP_SIZE_HEIGHT;
  cap_aisa_out.person_map.map_bufsize = rAIInfo.i4_sa_bufSize;

  AI3AIMP_LOG(
    "[%s][%d][aisa_run] p_cap_param(%p) orientation(%d) "
     "crop info: x/y(%d/%d) w/h(%d/%d) buf_size(%d) "
    "runtime_info.crzobuff(%p) aisa_map(%p) aisa_ndd(%p) map_size(%d/%d) "
    "aisa_map2(%p) aisa_ndd2(%p) map_size(%d/%d)"
    "yuv_crop(%d/%d/%d/%d)",
    __FUNCTION__, rAIInfo.i4SensorIdx, rAIInfo.p_param,
    runtime_info.orientation,
    runtime_info.crop_int_x, runtime_info.crop_int_y,
    runtime_info.crop_width, runtime_info.crop_height,
    cap_aisa_out.semantic_map.map_bufsize,
    runtime_info.crzobuff,
    cap_aisa_out.semantic_map.map_ptr, cap_aisa_out.semantic_map.ndd.ndd_ptr,
    cap_aisa_out.semantic_map.map_width, cap_aisa_out.semantic_map.map_height,
    cap_aisa_out.person_map.map_ptr, cap_aisa_out.person_map.ndd.ndd_ptr,
    cap_aisa_out.person_map.map_width, cap_aisa_out.person_map.map_height,
    rAIInfo.yuv_crop.p.x, rAIInfo.yuv_crop.p.y,
    rAIInfo.yuv_crop.s.w, rAIInfo.yuv_crop.s.h);

  AISEG_TRACE_D("aisa_run_cap");
    err_ret = AISEG::aisa_run(runtime_info, rAIInfo.p_param,
      &cap_aisa_out);
  AISEG_TRACE_END_D;

  rAIInfo.semantic_class_ver = cap_aisa_out.semantic_map.class_ver;
  rAIInfo.person_class_ver = cap_aisa_out.person_map.class_ver;

  // person detetcion
  rAIInfo.det_info.detect_count = cap_aisa_out.det_info.detect_count;
  rAIInfo.det_info.class_ver = cap_aisa_out.det_info.class_ver;
  int32_t detect_count =
    std::min(rAIInfo.det_info.detect_count, AISA_MAX_DETECT_AREAS);

  for (int32_t i = 0; i < detect_count; i++) {
    rAIInfo.det_info.det_area[i].left = rAIInfo.yuv_crop.p.x +
      ((cap_aisa_out.det_info.det_area[i].left + 1000) *
      rAIInfo.yuv_crop.s.w/ 2000);
    rAIInfo.det_info.det_area[i].top = rAIInfo.yuv_crop.p.y +
      ((cap_aisa_out.det_info.det_area[i].top + 1000) *
      rAIInfo.yuv_crop.s.h / 2000);
    rAIInfo.det_info.det_area[i].right = rAIInfo.yuv_crop.p.x +
      ((cap_aisa_out.det_info.det_area[i].right + 1000) *
      rAIInfo.yuv_crop.s.w / 2000);
    rAIInfo.det_info.det_area[i].bottom = rAIInfo.yuv_crop.p.y +
      ((cap_aisa_out.det_info.det_area[i].bottom + 1000) *
      rAIInfo.yuv_crop.s.h / 2000);

    rAIInfo.det_info.det_area[i].score =
      cap_aisa_out.det_info.det_area[i].score;
    rAIInfo.det_info.det_area[i].type =
      cap_aisa_out.det_info.det_area[i].type;
  }

  if (err_ret != eAISA_RETURN_SUCCESS) {
    AI3AIMP_LOG(
      "[%s()][%d][aisa_run] fail - p_cap_param(%p) err(%d) ",
      __FUNCTION__, rAIInfo.i4SensorIdx, rAIInfo.p_param, err_ret);
  }

  // release dma
  err_ret = AISEG::aisa_suspend(rAIInfo.p_param);
  if (err_ret != eAISA_RETURN_SUCCESS) {
    AI3AIMP_LOG(
      "[%s()][%d][aisa_suspend] fail - p_cap_param(%p) err(%d) ",
      __FUNCTION__, rAIInfo.i4SensorIdx, rAIInfo.p_param, err_ret);
  }

  return MTRUE;
}

bool ThreadAISEG::doAISeg_deinit(AIInfo_T& rAIInfo) {
  /*** aisa deinit ***/
  AISEG_TRACE_D("aisa_deinit_cap");
  if (rAIInfo.p_param)
    AISEG::aisa_deinit(rAIInfo.p_param);
  AISEG_TRACE_END_D;

  return MTRUE;
}

bool ThreadAISEG::suspend(void *param) {
  eAISA_RETURN_CODE err_ret = eAISA_RETURN_NONE;
  AI3AIMP_LOG(
    "[%s()][aisa_suspend] param(%p)", __FUNCTION__, param);

  AISEG_TRACE_D("aisa_suspend");
    err_ret = AISEG::aisa_suspend(param);
  AISEG_TRACE_END_D;

  if (err_ret != eAISA_RETURN_SUCCESS) {
    AI3AIMP_LOG(
      "[%s()][aisa_suspend] fail - param(%p) err(%d) ",
      __FUNCTION__, param, err_ret);
  }
  return MTRUE;
}

bool ThreadAISEG::calcCropRation(crop_t& in, aisa_map_t& out) {
  if ((in.width > 0) && (in.height > 0)) {
    float full_w = (in.x * 2) + in.width;
    float full_h = (in.y * 2) + in.height;

    out.crop_area[0] = in.x / full_w;
    out.crop_area[1] = in.y / full_h;
    out.crop_area[2] = static_cast<float>(in.x + in.width) / full_w;
    out.crop_area[3] = static_cast<float>(in.y + in.height) / full_h;
  } else {
    out.crop_area[0] = 0;
    out.crop_area[1] = 0;
    out.crop_area[2] = 1;
    out.crop_area[3] = 1;
  }

  return MTRUE;
}

bool ThreadAISEG::prepareInit(AIInfo_T& rAIInfo, aisa_input_t& rinput_info,
  aisa_output_t& aisa_output) {
  rinput_info.force_cpu_pp = 0;  // 1:cpu
  rinput_info.tg_width = rAIInfo.tg_size_w;
  rinput_info.tg_height = rAIInfo.tg_size_h;
  rinput_info.aao_w_size = rAIInfo.i4windownum_x;
  rinput_info.aao_h_size = rAIInfo.i4windownum_y;
  rinput_info.crop_input.crop_int_x = rAIInfo.rCRZCfg.x;
  rinput_info.crop_input.crop_sub_x = 0;
  rinput_info.crop_input.crop_int_y = rAIInfo.rCRZCfg.y;
  rinput_info.crop_input.crop_sub_y = 0;
  rinput_info.crop_input.crop_width = rAIInfo.rCRZCfg.width;
  rinput_info.crop_input.crop_height = rAIInfo.rCRZCfg.height;
  rinput_info.ai3ao_crop.x = rAIInfo.ai3ao_crop.x;
  rinput_info.ai3ao_crop.y = rAIInfo.ai3ao_crop.y;
  rinput_info.ai3ao_crop.width = rAIInfo.ai3ao_crop.width;
  rinput_info.ai3ao_crop.height = rAIInfo.ai3ao_crop.height;
  rinput_info.is_cap = 0;
  rinput_info.model_version =
  rAIInfo.db_param.aisegenable_group.modelname;
  // buf size
  aisa_output.semantic_map.map_bufsize =
    rinput_info.aao_w_size * rinput_info.aao_h_size * 2;
  aisa_output.person_map.map_bufsize =
    rinput_info.aao_w_size * rinput_info.aao_h_size * 2;

  // tuning info
  rinput_info.tuning_info.calc_psfd_enable =
    rAIInfo.db_param.aisegenable_group.calc_psfd_en;
  rinput_info.tuning_info.fd_loop_range =
    rAIInfo.db_param.aisegenable_group.fd_loop_range;
  rinput_info.tuning_info.min_fd_size_thr =
    rAIInfo.db_param.aisegenable_group.fd_size_thr;
  rinput_info.tuning_info.smooth_en =
    rAIInfo.db_param.aisegenable_group.smooth_en;
  rinput_info.tuning_info.smooth_num =
    rAIInfo.db_param.aisegenable_group.smooth_num;
  rinput_info.tuning_info.merge_en =
    rAIInfo.db_param.aisegenable_group.merge_en;
  rinput_info.tuning_info.merge_conf_thr =
    rAIInfo.db_param.aisegenable_group.merge_conf_thr;
  rinput_info.tuning_info.cap_merge_en =
    rAIInfo.db_param.aisegenable_group.cap_merge_en;
  rinput_info.tuning_info.cap_merge_conf_thr =
    rAIInfo.db_param.aisegenable_group.cap_merge_conf_thr;
  // fdwin
  rinput_info.tuning_info.fdwin.left_padding =
    rAIInfo.db_param.aisegenable_group.fdwin[0];
  rinput_info.tuning_info.fdwin.right_padding =
    rAIInfo.db_param.aisegenable_group.fdwin[1];
  rinput_info.tuning_info.fdwin.top_padding =
    rAIInfo.db_param.aisegenable_group.fdwin[2];
  rinput_info.tuning_info.fdwin.bottom_padding =
    rAIInfo.db_param.aisegenable_group.fdwin[3];
  // person detection
  rinput_info.tuning_info.det_score_thr =
    rAIInfo.db_param.aisegenable_group.det_score_thr;
  rinput_info.tuning_info.det_box_min_wh[0] =
    rAIInfo.db_param.aisegenable_group.det_box_min_wh[0];
  rinput_info.tuning_info.det_box_min_wh[1] =
    rAIInfo.db_param.aisegenable_group.det_box_min_wh[1];
  rinput_info.tuning_info.det_nms_thr =
    rAIInfo.db_param.aisegenable_group.det_nms_thr;
  rinput_info.tuning_info.reserve.push_back(
    rAIInfo.db_param.misc_group.reserve1);
  rinput_info.tuning_info.reserve.push_back(
    rAIInfo.db_param.misc_group.reserve2);
  rinput_info.tuning_info.reserve.push_back(
    rAIInfo.db_param.misc_group.reserve3);
  rinput_info.tuning_info.reserve.push_back(
    rAIInfo.db_param.misc_group.reserve4);
  rinput_info.tuning_info.reserve.push_back(
    rAIInfo.db_param.misc_group.reserve5);
  rinput_info.tuning_info.reserve.push_back(
    rAIInfo.db_param.misc_group.reserve6);
  rinput_info.tuning_info.reserve.push_back(
    rAIInfo.db_param.misc_group.reserve7);
  rinput_info.tuning_info.reserve.push_back(
    rAIInfo.db_param.misc_group.reserve8);

  rinput_info.tuning_info.user1_merge_mode =
    rAIInfo.db_param.misc_group.user1_merge_mode;
  memcpy(rinput_info.tuning_info.user1_semantic_mapping_LUT,
    rAIInfo.db_param.misc_group.user1_semantic_mapping_LUT,
    sizeof(int32_t) * 16);
  memcpy(rinput_info.tuning_info.user1_semantic_merge_conf_thr,
    rAIInfo.db_param.misc_group.user1_semantic_merge_conf_thr,
    sizeof(int32_t) * 16);
  memcpy(rinput_info.tuning_info.user1_person_mapping_LUT,
    rAIInfo.db_param.misc_group.user1_person_mapping_LUT,
    sizeof(int32_t) * 16);
  memcpy(rinput_info.tuning_info.user1_person_merge_conf_thr,
    rAIInfo.db_param.misc_group.user1_person_merge_conf_thr,
    sizeof(int32_t) * 16);

  rinput_info.tuning_info.user2_merge_mode =
    rAIInfo.db_param.misc_group.user2_merge_mode;
  memcpy(rinput_info.tuning_info.user2_semantic_mapping_LUT,
    rAIInfo.db_param.misc_group.user2_semantic_mapping_LUT,
    sizeof(int32_t) * 16);
  memcpy(rinput_info.tuning_info.user2_semantic_merge_conf_thr,
    rAIInfo.db_param.misc_group.user2_semantic_merge_conf_thr,
    sizeof(int32_t) * 16);
  memcpy(rinput_info.tuning_info.user2_person_mapping_LUT,
    rAIInfo.db_param.misc_group.user2_person_mapping_LUT,
    sizeof(int32_t) * 16);
  memcpy(rinput_info.tuning_info.user2_person_merge_conf_thr,
    rAIInfo.db_param.misc_group.user2_person_merge_conf_thr,
    sizeof(int32_t) * 16);

  rinput_info.tuning_info.user3_merge_mode =
    rAIInfo.db_param.misc_group.user3_merge_mode;
  memcpy(rinput_info.tuning_info.user3_semantic_mapping_LUT,
    rAIInfo.db_param.misc_group.user3_semantic_mapping_LUT,
    sizeof(int32_t) * 16);
  memcpy(rinput_info.tuning_info.user3_semantic_merge_conf_thr,
    rAIInfo.db_param.misc_group.user3_semantic_merge_conf_thr,
    sizeof(int32_t) * 16);
  memcpy(rinput_info.tuning_info.user3_person_mapping_LUT,
    rAIInfo.db_param.misc_group.user3_person_mapping_LUT,
    sizeof(int32_t) * 16);
  memcpy(rinput_info.tuning_info.user3_person_merge_conf_thr,
    rAIInfo.db_param.misc_group.user3_person_merge_conf_thr,
    sizeof(int32_t) * 16);

  rinput_info.tuning_info.user4_merge_mode =
    rAIInfo.db_param.misc_group.user4_merge_mode;
  memcpy(rinput_info.tuning_info.user4_semantic_mapping_LUT,
    rAIInfo.db_param.misc_group.user4_semantic_mapping_LUT,
    sizeof(int32_t) * 16);
  memcpy(rinput_info.tuning_info.user4_semantic_merge_conf_thr,
    rAIInfo.db_param.misc_group.user4_semantic_merge_conf_thr,
    sizeof(int32_t) * 16);
  memcpy(rinput_info.tuning_info.user4_person_mapping_LUT,
    rAIInfo.db_param.misc_group.user4_person_mapping_LUT,
    sizeof(int32_t) * 16);
  memcpy(rinput_info.tuning_info.user4_person_merge_conf_thr,
    rAIInfo.db_param.misc_group.user4_person_merge_conf_thr,
    sizeof(int32_t) * 16);

  rinput_info.tuning_info.det_mapfilter_en =
    rAIInfo.db_param.aisegenable_group.det_mapfilter_en;
  rinput_info.tuning_info.cap_det_mapfilter_en =
    rAIInfo.db_param.aisegenable_group.cap_det_mapfilter_en;

  // aiseg map num
  rinput_info.p1_num = rAIInfo.p1_map_num;
  rinput_info.p2_num = rAIInfo.p2_map_num;

  rinput_info.status = rAIInfo.lib_status;

  // p2 map
  for (int32_t num = 0; num < rAIInfo.p2_map_num; num++) {
    aisa_map_t p2_map = {};
    aisa_output.vec_p2_map.push_back(p2_map);
  }

  AI3AIMP_LOG(
    "[%s][%d][aisa_init] rinput_info - force_cpu(%d) "
    "tgsize w/h(%d/%d) aao x/y(%d/%d) buf_size(%d)"
    "model_ver(%d) [crop input] x/y(%d/%d) w/h(%d/%d) "
    "[ai3ao crop] x/y(%d/%d) w/h(%d/%d) "
    "[tuning info] calc_psfd_en(%d) fd_loop_range(%d) min_fd_size_thr(%d) "
    "smooth en/num(%d/%d) "
    "det_score_thr(%d) det_box_min(%d/%d) det_nms_thr(%d) "
    "reserve(%d/%d/%d/%d/%d/%d/%d/%d) "
    "[merge] en/conf_thr (%d/%d) cap(%d/%d) "
    "[fdwin] (%d/%d/%d/%d) [map_num] p1(%d) p2(%d) vec_p2_map_size(%lu) "
    "[merge_mode] user1/2/3/4(%d/%d/%d/%d) det_mapfilter_en(%d) "
    "det_mapfilter_en(%d)",
    __FUNCTION__, rAIInfo.i4SensorIdx, rinput_info.force_cpu_pp,
    rinput_info.tg_width, rinput_info.tg_height,
    rinput_info.aao_w_size, rinput_info.aao_h_size,
    aisa_output.semantic_map.map_bufsize, rinput_info.model_version,
    rinput_info.crop_input.crop_int_x, rinput_info.crop_input.crop_int_y,
    rinput_info.crop_input.crop_width, rinput_info.crop_input.crop_height,
    rinput_info.ai3ao_crop.x, rinput_info.ai3ao_crop.y,
    rinput_info.ai3ao_crop.width, rinput_info.ai3ao_crop.height,
    rinput_info.tuning_info.calc_psfd_enable,
    rinput_info.tuning_info.fd_loop_range,
    rinput_info.tuning_info.min_fd_size_thr,
    rinput_info.tuning_info.smooth_en, rinput_info.tuning_info.smooth_num,
    // detection
    rinput_info.tuning_info.det_score_thr,
    rinput_info.tuning_info.det_box_min_wh[0],
    rinput_info.tuning_info.det_box_min_wh[1],
    rinput_info.tuning_info.det_nms_thr,
    *rinput_info.tuning_info.reserve[0],  //  reserve1[0]
    *rinput_info.tuning_info.reserve[1],  //  reserve2[0]
    *rinput_info.tuning_info.reserve[2],  //  reserve3[0]
    *rinput_info.tuning_info.reserve[3],  //  reserve4[0]
    *rinput_info.tuning_info.reserve[4],  //  reserve5[0]
    *rinput_info.tuning_info.reserve[5],  //  reserve6[0]
    *rinput_info.tuning_info.reserve[6],  //  reserve7[0]
    *rinput_info.tuning_info.reserve[7],  //  reserve8[0]
    // merge
    rinput_info.tuning_info.merge_en,
    rinput_info.tuning_info.merge_conf_thr,
    rinput_info.tuning_info.cap_merge_en,
    rinput_info.tuning_info.cap_merge_conf_thr,
    rinput_info.tuning_info.fdwin.left_padding,
    rinput_info.tuning_info.fdwin.right_padding,
    rinput_info.tuning_info.fdwin.top_padding,
    rinput_info.tuning_info.fdwin.bottom_padding,
    rinput_info.p1_num, rinput_info.p2_num, aisa_output.vec_p2_map.size(),
    rinput_info.tuning_info.user1_merge_mode,
    rinput_info.tuning_info.user2_merge_mode,
    rinput_info.tuning_info.user3_merge_mode,
    rinput_info.tuning_info.user4_merge_mode,
    rinput_info.tuning_info.det_mapfilter_en,
    rinput_info.tuning_info.cap_det_mapfilter_en);

  if (m_i4DbgCatEnable) {
    AI3AIMP_LOG("[CAT][AWB] sensor_index:%d tgsize_w:%d tgsize_h:%d "
    "aao_x:%d aao_y:%d "
    "model_ver:%d crop_x:%d crop_y:%d crop_w:%d crop_h:%d "
    "ai3ao_x:%d ai3ao_y:%d ai3ao_w:%d ai3ao_h:%d "
    "p1_num:%d p2_num:%d vec_p2_map_size:%lu",
    rAIInfo.i4SensorIdx,
    rinput_info.tg_width, rinput_info.tg_height,
    rinput_info.aao_w_size, rinput_info.aao_h_size,
    rinput_info.model_version,
    rinput_info.crop_input.crop_int_x, rinput_info.crop_input.crop_int_y,
    rinput_info.crop_input.crop_width, rinput_info.crop_input.crop_height,
    rinput_info.ai3ao_crop.x, rinput_info.ai3ao_crop.y,
    rinput_info.ai3ao_crop.width, rinput_info.ai3ao_crop.height,
    rinput_info.p1_num, rinput_info.p2_num, aisa_output.vec_p2_map.size());
  }

  return MTRUE;
}

bool ThreadAISEG::prepareRun(AIInfo_T& rAIInfo,
  aisa_runtime_info_t& aisa_runtime_info, aisa_output_t& aisa_output) {
  // aisa runtime info
  memset(&aisa_runtime_info, 0, sizeof(aisa_runtime_info));
  aisa_runtime_info.orientation = rAIInfo.i4Orientation;
  aisa_runtime_info.crop_int_x = rAIInfo.rCRZCfg.x;
  aisa_runtime_info.crop_int_y = rAIInfo.rCRZCfg.y;
  aisa_runtime_info.crop_width = rAIInfo.rCRZCfg.width;
  aisa_runtime_info.crop_height = rAIInfo.rCRZCfg.height;
  // for aifs
  aisa_runtime_info.frame_id = rAIInfo.u4MagicNum;
  aisa_runtime_info.crzo_fd = rAIInfo.vpubuff_info.crzo_fd;
  aisa_runtime_info.crzobuff =
    (unsigned char*)rAIInfo.vpubuff_info.crzobuff;
  aisa_runtime_info.cur_fps = rAIInfo.fps;
  aisa_runtime_info.cache_hit = rAIInfo.segcache_hit;
  aisa_runtime_info.motionpixel = rAIInfo.motionpixel;
  aisa_runtime_info.me_valid = rAIInfo.me_valid;

  // FD info
  int32_t fd_count = std::min(AISEG_MAX_FD_METER_AREAS, rAIInfo.fd_area_cnt);
  aisa_runtime_info.fd_num = fd_count;
  for (int32_t fd_idx = 0; fd_idx < fd_count; fd_idx++) {
    setFDinfo(rAIInfo.fd_area[fd_idx],
      aisa_runtime_info.fd_area[fd_idx]);
  }

  // clear aisa_output
  aisa_output = {};
  aisa_output.semantic_map = {};
  aisa_output.person_map = {};

  // p1 map output buffer
  aisa_output.semantic_map.map_ptr =
    (unsigned char*)rAIInfo.p_sa_buf;
  aisa_output.semantic_map.ndd.ndd_ptr =
    (unsigned char*)rAIInfo.semantic_ndd.buf;
  calcCropRation(rAIInfo.p1_crop, aisa_output.semantic_map);
  aisa_output.semantic_map.map_width = rAIInfo.i4windownum_x;
  aisa_output.semantic_map.map_height = rAIInfo.i4windownum_y;

  aisa_output.person_map.map_ptr =
    (unsigned char*)rAIInfo.p_sa_buf2;
  aisa_output.person_map.ndd.ndd_ptr =
    (unsigned char*)rAIInfo.person_ndd.buf;
  calcCropRation(rAIInfo.p1_crop, aisa_output.person_map);
  aisa_output.person_map.map_width = rAIInfo.i4windownum_x;
  aisa_output.person_map.map_height = rAIInfo.i4windownum_y;
  aisa_output.semantic_map.map_bufsize =
    rAIInfo.i4windownum_x * rAIInfo.i4windownum_y * 2;
  aisa_output.person_map.map_bufsize =
    rAIInfo.i4windownum_x * rAIInfo.i4windownum_y * 2;

  // p2 map output buffer
  for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
    if (rAIInfo.map_buf[i].semantic_buf != NULL) {
      aisa_map_t p2_map = {};
      p2_map.map_fd =
        rAIInfo.map_buf[i].semantic_buf->getPlaneFD(0);
      p2_map.map_ptr = reinterpret_cast<unsigned char*>(
        rAIInfo.map_buf[i].semantic_buf->getBufVA(0));

      calcCropRation(rAIInfo.map_buf[i].crop, p2_map);
      p2_map.map_width = rAIInfo.map_buf[i].map_width;
      p2_map.map_height = rAIInfo.map_buf[i].map_height;
      p2_map.map_bufsize =
        aiseg_map_config[AISEG_MAP_P2_R1][AISEG_MAP_CONFIG_WIDTH] *
        aiseg_map_config[AISEG_MAP_P2_R1][AISEG_MAP_CONFIG_HEIGHT] * 2;
      p2_map.ndd.ndd_ptr = rAIInfo.map_ndd[i].buf;
      p2_map.ndd.valid_size =
        rAIInfo.map_ndd[i].buf_size;
      p2_map.ndd.max_size =
        rAIInfo.map_ndd[i].max_size;
      aisa_output.vec_p2_map.push_back(p2_map);
    }
  }

  aisa_map_t aisa_map_1 = {};
  if (aisa_output.vec_p2_map.size() > 0) {
    aisa_map_1 =  aisa_output.vec_p2_map[0];
  }

  aisa_map_t aisa_map_2 = {};
  if (aisa_output.vec_p2_map.size() > 1) {
    aisa_map_2 =  aisa_output.vec_p2_map[1];
  }

  AI3AIMP_LOG(
    "[%s][%d][req %" PRIu64 "] aisa_run - orientation(%d) "
    "cache_hit(%d) cur_fps(%d) "
    "[crop info] x/y(%d/%d) w/h(%d/%d) crzo_fd(%d) crzobuff(%p) "
    "[output] aisa_map(%p) aisa_ndd(%p) aisa_map2(%p) aisa_ndd2(%p) "
    "[aisa_map_p1_semantic] crop(%f/%f/%f/%f) map_size(%d/%d) "
    "buf_size(%d)"
    "[aisa_map_p2_1] fd(%d) prt(%p) crop(%f/%f/%f/%f) "
    "map_size(%d/%d) buf_size(%d) ndd(%p) maxsize(%d)"
    "[aisa_map_p2_2] fd(%d) prt(%p) crop(%f/%f/%f/%f) "
    "map_size(%d/%d) buf_size(%d) ndd(%p) maxsize(%d)"
    "[fd] fd_count(%d) area[0] left/right/top/bottom(%d/%d/%d/%d) "
    "aread[1] left/right/top/bottom(%d/%d/%d/%d) "
    "genderNum(%d) poseNum(%d) landmarkNum(%d) ",
    __FUNCTION__, rAIInfo.i4SensorIdx,
    rAIInfo.u4MagicNum,
    aisa_runtime_info.orientation, aisa_runtime_info.cache_hit,
    aisa_runtime_info.cur_fps,
    aisa_runtime_info.crop_int_x, aisa_runtime_info.crop_int_y,
    aisa_runtime_info.crop_width, aisa_runtime_info.crop_height,
    aisa_runtime_info.crzo_fd, aisa_runtime_info.crzobuff,
    aisa_output.semantic_map.map_ptr, aisa_output.semantic_map.ndd.ndd_ptr,
    aisa_output.person_map.map_ptr, aisa_output.person_map.ndd.ndd_ptr,
    // aisa_map_p1 : semantic map + person map
    aisa_output.semantic_map.crop_area[0],
    aisa_output.semantic_map.crop_area[1],
    aisa_output.semantic_map.crop_area[2],
    aisa_output.semantic_map.crop_area[3],
    aisa_output.semantic_map.map_width,
    aisa_output.semantic_map.map_height,
    aisa_output.semantic_map.map_bufsize,
    // aisa_map_p2
    aisa_map_1.map_fd, aisa_map_1.map_ptr,
    aisa_map_1.crop_area[0], aisa_map_1.crop_area[1],
    aisa_map_1.crop_area[2], aisa_map_1.crop_area[3],
    aisa_map_1.map_width, aisa_map_1.map_height,
    aisa_map_1.map_bufsize,
    aisa_map_1.ndd.ndd_ptr, aisa_map_1.ndd.max_size,
    aisa_map_2.map_fd, aisa_map_2.map_ptr,
    aisa_map_2.crop_area[0], aisa_map_2.crop_area[1],
    aisa_map_2.crop_area[2], aisa_map_2.crop_area[3],
    aisa_map_2.map_width, aisa_map_2.map_height,
    aisa_map_2.map_bufsize,
    aisa_map_2.ndd.ndd_ptr, aisa_map_2.ndd.max_size, fd_count,
    aisa_runtime_info.fd_area[0].left,
    aisa_runtime_info.fd_area[0].right,
    aisa_runtime_info.fd_area[0].top,
    aisa_runtime_info.fd_area[0].bottom,
    aisa_runtime_info.fd_area[1].left,
    aisa_runtime_info.fd_area[1].right,
    aisa_runtime_info.fd_area[1].top,
    aisa_runtime_info.fd_area[1].bottom,
    rAIInfo.genderNum,
    rAIInfo.poseNum,
    rAIInfo.landmarkNum);

  return MTRUE;
}

bool ThreadAISEG::setFDinfo(aiseg_fd_area_t& fd_aiseg,
  aips_fd_meter_area_t& fd_lib) {
  // for (int32_t fd_idx = 0; fd_idx < fd_count; fd_idx++) {
    fd_lib.left = fd_aiseg.left;
    fd_lib.top = fd_aiseg.top;
    fd_lib.right = fd_aiseg.right;
    fd_lib.bottom = fd_aiseg.bottom;
    fd_lib.weight = fd_aiseg.weight;
    fd_lib.score = fd_aiseg.score;
    fd_lib.id = fd_aiseg.id;
    fd_lib.type = fd_aiseg.type;
    fd_lib.motion[0] = fd_aiseg.motion[0];
    fd_lib.motion[1] = fd_aiseg.motion[1];
    for (int32_t i = 0; i< AIPS_LANDMARK_INDEX_NUM; i++) {
      for (int32_t j = 0; j < AIPS_LANDMARK_POINT_NUM; j++) {
        fd_lib.landmark[i][j] = fd_aiseg.landmark[i][j];
      }
    }
    fd_lib.landmark_cv = fd_aiseg.landmark_cv;
    fd_lib.landmark_rip = fd_aiseg.landmark_rip;
    fd_lib.landmark_rop = fd_aiseg.landmark_rop;
    fd_lib.gender_info = fd_aiseg.gender_info;
    fd_lib.race_label = fd_aiseg.race_label;
    for (int32_t i = 0; i < FD_RACE_CV_CNT; i++) {
      fd_lib.race_cv[i] = fd_aiseg.race_cv[i];
    }
  // }

  return MTRUE;
}


