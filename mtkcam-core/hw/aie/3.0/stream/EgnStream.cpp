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
#include <sys/resource.h>

#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/stat.h>
#include <list>
#include <vector>

#include <condition_variable>
#include <mutex>

// #include <utils/ThreadDefs.h> // for SCHED_OTHER
#include "../../../../hw/aie/3.0/stream/EgnStream.h"
#include "./log.h"  // Note: DBG_LOG_TAG/LEVEL will be used in header file, so header must be included after definition.
#include "mtkcam-interfaces/def/PriorityDefs.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/perfCtrl/ICam3PerfCtrl.h"

#define PROPERTY_VALUE_MAX 92  // follow the number in cutils/properties.h

namespace NSCam {
namespace NSIoPipe {
namespace NSEgn {

/*************************************************************************************
 * Log Utility
 *************************************************************************************/
#ifdef LOG_TAG
#undef LOG_TAG
#endif
#define LOG_TAG "AIE_S"

#undef DBG_LOG_TAG /* Decide a Log TAG for current file. */
#define DBG_LOG_TAG LOG_TAG

DECLARE_DBG_LOG_VARIABLE(EgnStream);
// Clear previous define, use our own define.
#undef LOG_VRB
#undef LOG_DBG
#undef LOG_INF
#undef LOG_ERR
#define LOG_VRB(fmt, arg...)        \
  do {                              \
    if (g_isStreamLogEnable >= 3) { \
      BASE_LOG_INF(fmt, ##arg);     \
    }                               \
  } while (0)
#define LOG_DBG(fmt, arg...)        \
  do {                              \
    if (g_isStreamLogEnable >= 2) { \
      BASE_LOG_INF(fmt, ##arg);     \
    }                               \
  } while (0)
#define LOG_INF(fmt, arg...)        \
  do {                              \
    if (g_isStreamLogEnable >= 1) { \
      BASE_LOG_INF(fmt, ##arg);     \
    }                               \
  } while (0)
#define LOG_ERR(fmt, arg...)        \
  do {                              \
    if (g_isStreamLogEnable >= 0) { \
      BASE_LOG_INF(fmt, ##arg);     \
    }                               \
  } while (0)

#define FUNCTION_LOG_START LOG_INF("+");
#define FUNCTION_LOG_END LOG_INF("-");
#define ERROR_LOG LOG_ERR("Error");

template <class T>
EngineDrv<T>* EgnStream<T>::m_pEngineDrv = NULL;

#ifdef DUAL_ENGINE
template <class T2>
EngineDrv<T2>* EgnStream<T2>::m_pEngineDrv2 = NULL;

template <class T2>
std::list<EGNRequest<T2>> EgnStream<T2>::m_QueueEGNReqList2;  // EGN Req List
#endif

template <class T>
std::list<EGNRequest<T>> EgnStream<T>::m_QueueEGNReqList;  // EGN Req List
template <class T>
std::mutex EgnStream<T>::mModuleMtx;
template <class T>
std::mutex EgnStream<T>::mInitMtx;
template <class T>
std::atomic<int> EgnStream<T>::mInitCount;  // Record the user count

#if 1
template <typename T>
pthread_t EgnStream<T>::mThread;

template <typename T>
std::list<ECmd> EgnStream<T>::mCmdList;

template <typename T>
std::list<SUB_ENGINE_ID> EgnStream<T>::mEgnList;

template <typename T>
MINT32 EgnStream<T>::mTotalCmdNum;

template <typename T>
sem_t EgnStream<T>::mSemEgnThread;

template <typename T>
std::mutex EgnStream<T>::mEgnCmdLock;

template <typename T>
std::condition_variable EgnStream<T>::mCmdListCond;
#endif

// Debug Utility
int g_isStreamLogEnable = 3;

class EgnStreamTimer {
 protected:
  char const* const mpszName;
  uint64_t mi4LastUs;

 public:
  explicit EgnStreamTimer(char const* const pszTitle)
      : mpszName(pszTitle), mi4LastUs(getUs()) {}

  inline uint64_t getUs() const {
    struct timeval tv;
    ::gettimeofday(&tv, NULL);
    return tv.tv_sec * 1000000 + tv.tv_usec;
  }

  inline void setTimer() {
    mi4LastUs = getUs();
  }

  inline MBOOL ProfilingPrint(
    char const* const pszInfo = "", int ms = 500) {
    uint64_t i4EndUs;

    if (ms < 0) {
      LOG_INF("[%s] time can not be negative!", mpszName);
      return MFALSE;
    }

    i4EndUs = getUs();

    if (i4EndUs - mi4LastUs > (uint64_t)ms * 1000)
      LOG_INF("[%s] %s: [last-->now: %.06f ms]",
          mpszName, pszInfo, (float)(i4EndUs - mi4LastUs) / 1000);
    mi4LastUs = i4EndUs;

    return MTRUE;
  }
};

EgnStreamTimer timer("getCommand timer");

/******************************************************************************
 *
 ******************************************************************************/
static bool DrvMkdir(char const* const path, uint_t const mode) {
  struct stat st;
  //
  if (0 != ::stat(path, &st)) {
    //  Directory does not exist.
    if (0 != ::mkdir(path, mode) && EEXIST != errno) {
      LOG_ERR("fail to mkdir [%s]: %d[%s]", path, errno, ::strerror(errno));
      return false;
    }
  } else if (!S_ISDIR(st.st_mode)) {
    LOG_ERR("!S_ISDIR");
    return false;
  }
  //
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
static MBOOL DrvMakePath(char const* const path, uint_t const mode) {
  bool ret = true;
  char* copypath = strdup(path);
  char* pp = copypath;
  char* sp;

  if (copypath == NULL)
    return false;
  while (ret && 0 != (sp = strchr(pp, '/'))) {
    if (sp != pp) {
      *sp = '\0';
      ret = DrvMkdir(copypath, mode);
      *sp = '/';
    }
    pp = sp + 1;
  }
  if (ret) {
    ret = DrvMkdir(path, mode);
  }
  free(copypath);
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
#ifdef FACTORY
template <class T>
IEgnStream<T>* NSCam::NSIoPipe::NSEgn::getEgnStreamImp(
    char const* szCallerName) {
  LOG_INF("EgnStream_getEgnStreamImp, userName(%s)", szCallerName);
  static EgnStream<T> singleton(szCallerName);
  return &singleton;
}
#else

template <class T>
IEgnStream<T>* IEgnStream<T>::createInstance(char const* szCallerName) {
  LOG_INF("EgnStream_createInstance, userName(%s)", szCallerName);
  /*
  EgnStream<T>* pstream = new EgnStream<T>(szCallerName);
  return pstream;
  */
  static EgnStream<T> singleton(szCallerName);
  return &singleton;
}

#endif

/******************************************************************************
 *
 ******************************************************************************/
template <class T>
MVOID EgnStream<T>::destroyInstance(char const* szCallerName) {
  LOG_INF("EgnStream_destroyInstance, userName(%s)", szCallerName);
  (void)szCallerName;
  // FUNCTION_LOG_START;

  // FUNCTION_LOG_END;

  // For non-static instance usage, static singleton can't be deleted
  // delete this;
}
/*******************************************************************************
 *
 ********************************************************************************/
template <class T>
EgnStream<T>::EgnStream(char const* szCallerName) {
  int cur_cnt = 0;

  if ((szCallerName != NULL) &&
      (strlen(szCallerName) <=
       (MAX_USER_NAME_SIZE - 8))) {  // -8 will be used by internal
    strncpy(reinterpret_cast<char*>(m_UserName), (char const*)szCallerName,
            strlen(szCallerName));
    m_UserName[strlen(szCallerName)] = '\0';
  } else if (szCallerName != NULL) {
    cur_cnt = mInitCount.load(std::memory_order_acquire);
    LOG_ERR("CallerName(%s), CallerNameLen(%zd), mEgnInitCnt(%d)", szCallerName,
            strlen(szCallerName), cur_cnt);
  }
  m_EgnStreamInit = MFALSE;
  m_iEgnEnqueReq[eENGINE_MAX] = {0};
  m_bSaveReqToFile = MFALSE;
  // LOG_INF("tag/sidx/sdev(%d/0x%x/0x%x),swPipe
  // cID(0x%x)",mStreamTag,openedSensorIndex,mOpenedSensor,(&mDequeuedBufList));
  DBG_LOG_CONFIG(drv, EgnStream);
}

/*******************************************************************************
 *
 ********************************************************************************/
template <class T>
EgnStream<T>::~EgnStream() {}

/******************************************************************************
 *
 ******************************************************************************/
template <class T>
MBOOL EgnStream<T>::init(INITParams<T>& rInitParams) {
  // FUNCTION_LOG_START;
  std::lock_guard<std::mutex> autoLock(mInitMtx);
  bool ret = true;
  static EGNInitInfo szInitInfo;
  char szBuf[MAX_USER_NAME_SIZE] = {'\0'};
  /* char value[PROPERTY_VALUE_MAX] = {'\0'}; */
  int cur_cnt = 0;

  char value[PROPERTY_VALUE_MAX] = {'\0'};
  NSCam::Utils::Properties::property_get("vendor.fdvt.stream.info", value, "0");
  g_isStreamLogEnable = 1;

  cur_cnt = mInitCount.load(std::memory_order_acquire);
  cur_cnt++;
  mInitCount.store(cur_cnt, std::memory_order_release);

  LOG_INF("FDVT EgnStream Init: mEgnInitCnt(%d)", cur_cnt);

  /* To do : m_bSaveReqToFile */

  // first user
  if (cur_cnt == 1) {
    sem_init(&mSemEgnThread, 0, 0);
    m_pEngineDrv = EngineDrv<T>::createInstance();

    // create dequeue thread
    createThread();
    m_QueueEGNReqList.clear();
  }

  if (MFALSE == m_EgnStreamInit) {
    szInitInfo.MAX_SRC_IMG_WIDTH = rInitParams.srcImg_maxWidth;
    szInitInfo.MAX_SRC_IMG_HEIGHT = rInitParams.srcImg_maxHeight;
    szInitInfo.feature_threshold = rInitParams.feature_threshold;
    szInitInfo.pyramid_width = rInitParams.pyramid_width;
    szInitInfo.pyramid_height = rInitParams.pyramid_height;
    szInitInfo.IS_FDVT_SECURE = rInitParams.isFdvtSecure;
    szInitInfo.SEC_MEM_TYPE = rInitParams.sec_mem_type;
    m_iEgnEnqueReq[eENGINE_MAX] = {0};
    m_EgnStreamInit = MTRUE;
  }

  strncpy(m_UserName, "_eng_1", MAX_USERS_NAME_SIZE);
  m_InitInfo = szInitInfo;
  m_pEngineDrv->init(m_InitInfo, m_UserName);
  rInitParams.fd_version = m_InitInfo.fd_version;
  rInitParams.attr_version = m_InitInfo.attr_version;
  rInitParams.fld_version = m_InitInfo.fld_version;
  rInitParams.landmark_count = m_InitInfo.landmark_count;

  // FUNCTION_LOG_END;
  // FUNCTION_LOG_END;
  return ret;
}

// For build pass
template <class T>
MBOOL EgnStream<T>::init() {
  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
template <class T>
MBOOL EgnStream<T>::uninit() {
  // FUNCTION_LOG_START;
  std::lock_guard<std::mutex> autoLock(mInitMtx);
  bool ret = true;
  int cur_cnt = 0;

  cur_cnt = mInitCount.load(std::memory_order_acquire);
  cur_cnt--;
  mInitCount.store(cur_cnt, std::memory_order_release);

  // deq thread related variables are init only once
  if (cur_cnt == 0) {
    // stop dequeue thread
    destroyThread();
    ::sem_wait(&mSemEgnThread);
  }

  m_pEngineDrv->uninit(m_UserName);

  if (MTRUE == m_EgnStreamInit && cur_cnt == 0) {
    //  strncpy(m_UserName, "", MAX_USERS_NAME_SIZE);
    //  LOG_INF("UserName:%s, mInitCount:%d\n", m_UserName, cur_cnt);

    m_EgnStreamInit = MFALSE;
    m_iEgnEnqueReq[eENGINE_MAX] = {0};
  } else {
    LOG_ERR("FDVT EgnStream: mEgnUnitCnt(%d) doesn't come to 0, skip uninit",
            cur_cnt);
  }

  // FUNCTION_LOG_END;
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
template <class T>
MBOOL EgnStream<T>::saveToFile(char const* filepath, EGNBufInfo* buffer) {
  MBOOL ret = MFALSE;
  int fd = -1;

  //
  LOG_DBG("save to %s", filepath);
  fd = ::open(filepath, O_RDWR | O_CREAT | O_TRUNC, S_IRWXU);
  if (fd < 0) {
    LOG_ERR("fail to open %s: %s", filepath, ::strerror(errno));
    goto lbExit;
  }
  //
  {
    MUINT8* pBuf = reinterpret_cast<MUINT8*>(buffer->u4BufVA);
    size_t size = buffer->u4BufSize;
    size_t written = 0;
    int nw = 0, cnt = 0;
    while (written < size) {
      nw = ::write(fd, pBuf + written, size - written);
      if (nw < 0) {
        LOG_ERR("fail to write %s, write-count:%d, written-bytes:%zd : %s",
                filepath, cnt, written, ::strerror(errno));
        goto lbExit;
      }
      written += nw;
      cnt++;
    }
    LOG_DBG("write %zd bytes to %s", size, filepath);
  }
  //
  ret = MTRUE;
lbExit:
  //
  if (fd >= 0) {
    ::close(fd);
  }
  //
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
template <class T>
MBOOL EgnStream<T>::EGNenque(EGNParams<T> const& rEgnParams) {
  DRV_TRACE_CALL();

  int rst;
  int snprintf_ret = 0;

  // FUNCTION_LOG_START;
  std::lock_guard<std::mutex> autoLock(mModuleMtx);

#define DUMP_EGNPREFIX "/sdcard/egndump_egn"

#define DUMP_EGNBuffer(stream, pbuf, type, dir, cnt, fileExt)                \
  do {                                                                       \
    EGNBufInfo* buffer = reinterpret_cast<EGNBufInfo*>(pbuf);                \
    EgnStream* pStream = reinterpret_cast<EgnStream*>(stream);               \
    char filename[256];                                                      \
    snprintf(filename, sizeof(filename), "%s%s%s_%d_%d.%s", dumppath, #type, \
             dir, buffer->u4BufSize, cnt, fileExt);                          \
    pStream->saveToFile(filename, buffer);                                   \
  } while (0)

  char dumppath[256];
  if (MTRUE == m_bSaveReqToFile) {
    snprintf_ret = snprintf(dumppath, sizeof(dumppath), "%s/", DUMP_EGNPREFIX);
    if (snprintf_ret < 0) {
      LOG_ERR("snprintf_ret encode error!!");
      return MFALSE;
    }

    if (!DrvMakePath(dumppath, 0660)) {
      LOG_ERR("EGN makePath [%s] fail", dumppath);
      return MFALSE;
    }
  }

  bool ret = true;
  SUB_ENGINE_ID Engine_ID = static_cast<SUB_ENGINE_ID>(rEgnParams.mpEngineID);

  if (static_cast<SUB_ENGINE_ID>(rEgnParams.mpEngineID) >= eENGINE_MAX) {
    LOG_ERR("Invalid engine ID used:%d, enque failed.", rEgnParams.mpEngineID);
    return false;
  }

  ECmd cmd;
  if (m_pEngineDrv->queryCmd(Engine_ID, cmd) != 0) {
    LOG_ERR("Invalid engine(%d) cmd(%d) ret(%d) NOT found, enque failed.",
            Engine_ID, cmd, m_pEngineDrv->queryCmd(Engine_ID, cmd));
    return false;
  }

  EGNRequest<T> egnreq;
  T egnconfig;
  typename std::vector<T>::const_iterator iter;

  egnreq.m_Num = rEgnParams.mEGNConfigVec.size();  // Request Number.
  egnreq.m_pEgnStream = reinterpret_cast<void*>(this);
  egnreq.m_EGNParams.mpfnCallback = rEgnParams.mpfnCallback;
  egnreq.m_EGNParams.mpCookie = rEgnParams.mpCookie;
  egnreq.m_EGNParams.mpEngineID = Engine_ID;

  iter = rEgnParams.mEGNConfigVec.begin();

  for (; iter < rEgnParams.mEGNConfigVec.end(); iter++) {
    egnconfig = (*iter);
    if (MTRUE == m_bSaveReqToFile) {
#if 0
      if (MTRUE == egnconfig.Egn_Ctrl_0.Egn_Enable) {
          DUMP_EGNBuffer(this, &egnconfig.Egn_Ctrl_0.Egn_Imgi, DMA_EGN_IMGI,
                         "egn0" , m_iEgnEnqueReq , "dat");
          DUMP_EGNBuffer(this, &egnconfig.Egn_Ctrl_0.Egn_Dpi, DMA_EGN_DPI,
                         "egn0" , m_iEgnEnqueReq , "dat");
          DUMP_EGNBuffer(this, &egnconfig.Egn_Ctrl_0.Egn_Tbli, DMA_EGN_TBLI,
                         "egn0" , m_iEgnEnqueReq , "dat");
          DUMP_EGNBuffer(this, &egnconfig.Egn_Ctrl_0.Egn_Dpo, DMA_EGN_DPO,
                         "egn0" , m_iEgnEnqueReq , "dat");
      }
#endif
    }
    m_iEgnEnqueReq[Engine_ID]++;

    egnreq.m_EGNParams.mEGNConfigVec.push_back(egnconfig);
  }

  // Enque EGN Request!!
  rst = m_pEngineDrv->enque(egnreq.m_EGNParams.mEGNConfigVec);
  if (rst != true) {
    LOG_ERR("m_pEngineDrv->enque: fail");
    return false;
  }

  m_QueueEGNReqList.push_back(egnreq);

  timer.setTimer();

  addCommand(cmd, Engine_ID);

  // FUNCTION_LOG_END;
#undef DUMP_EGNBuffer
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
template <class T>
MBOOL EgnStream<T>::EGNdeque(EGNParams<T>& rEgnParams, MINT64 i8TimeoutNs) {
  (void)rEgnParams;
  DRV_TRACE_CALL();

  // FUNCTION_LOG_START;
  std::unique_lock<std::mutex> autoLock(mDequeMtx);
  bool ret = true;

  // temp solution for infinite wait
  if (i8TimeoutNs == -1) {
    LOG_INF("EGN no timeout set, infinite wait");
    i8TimeoutNs = 8000000000;
  }

  /*LOG_DBG("EGN i8TimeoutNs(%ld)", i8TimeoutNs);*/
  mEgnDequeCond[rEgnParams.mpEngineID].wait(autoLock);  // wait for egn thread
  // FUNCTION_LOG_END;
  return ret;
}

#if 1
/******************************************************************************
 *

******************************************************************************/
template <class T>
MVOID EgnStream<T>::createThread() {
  resetDequeVariables();
  pthread_create(&mThread, NULL, onThreadLoop, this);
}

/******************************************************************************
 *

******************************************************************************/
template <class T>
MVOID EgnStream<T>::destroyThread() {
  // post exit means all user call uninit, clear all cmds in cmdlist and
  MUINT32 id;
  clearCommands();
  ECmd cmd = ECmd_UNINIT;

  for (id = 0; id < eENGINE_MAX; id++)
    addCommand(cmd, (SUB_ENGINE_ID)id);
}

template <class T>
MINT32 EgnStream<T>::getUs() {
  struct timeval tv;
  ::gettimeofday(&tv, NULL);
  return tv.tv_sec * 1000000 + tv.tv_usec;
}

/******************************************************************************
 *

******************************************************************************/
template <class T>
MVOID EgnStream<T>::addCommand(ECmd const& cmd, SUB_ENGINE_ID const& eid) {
  std::lock_guard<std::mutex> autoLock(mEgnCmdLock);

  // [1] add specific command to cmd list
  mCmdList.push_back(cmd);
  mEgnList.push_back(eid);
  LOG_DBG("mCmdList, size(%d) + cmd(%d)", mCmdList.size(), cmd);
  mTotalCmdNum++;
  LOG_DBG("mTotalCmdNum_1(%d)", mTotalCmdNum);
  // [2] broadcast signal to user that a command is enqueued in cmd list
  mCmdListCond.notify_all();
}

/******************************************************************************
 *

******************************************************************************/
template <class T>
MBOOL EgnStream<T>::getCommand(ECmd& cmd, SUB_ENGINE_ID& eid) {
  std::unique_lock<std::mutex> autoLock(mEgnCmdLock);
  // [1] check if there is command in cmd list
  LOG_DBG("TEST mTotalCmdNum(%d)", mTotalCmdNum);
  if (mTotalCmdNum <= 0) {  // no more cmd in cq1/cq2/cq3 dequeueCmd list, block
                            // wait for user add cmd
    int wait_ms = 1000;
    LOG_DBG("no more cmd, block wait");

    mCmdListCond.wait(autoLock);  // wait for someone add enqueue cmd to list
    timer.ProfilingPrint("Wait too long!", wait_ms);
  }
  // [2] get out the first command in correponding cmd list (first in first
  // service)
  if (mCmdList.size() > 0) {
    LOG_DBG("mCmdList curSize(%d), todo(%d)", mCmdList.size(),
            *mCmdList.begin());
    cmd = *mCmdList.begin();
    mCmdList.erase(mCmdList.begin());
    mTotalCmdNum--;
    eid = *mEgnList.begin();
    mEgnList.erase(mEgnList.begin());

    // [3] condition that thread loop keep doing dequeue or not
    if (cmd == ECmd_UNINIT) {
      return MFALSE;
    } else {
      return MTRUE;
    }
  } else {
    cmd = ECmd_UNKNOWN;
    return MTRUE;
  }
}

/******************************************************************************
 *

******************************************************************************/
template <class T>
MVOID EgnStream<T>::clearCommands() {
  std::lock_guard<std::mutex> autoLock(mEgnCmdLock);
  // [1] erase all the command in cmd list
  for (std::list<ECmd>::iterator it = mCmdList.begin(); it != mCmdList.end();
       it++) {
    it = mCmdList.erase(it);
  }
  mTotalCmdNum = 0;
}

/******************************************************************************
 *
 ******************************************************************************/
#define PR_SET_NAME 15
// #define EGN_INT_WAIT_TIMEOUT_MS (3000)
#define EGN_INT_WAIT_TIMEOUT_MS (1000)  // Early Poting is slow.
template <class T>
MVOID* EgnStream<T>::onThreadLoop(MVOID* arg) {
  EGNRequest<T> EGNReqVal;
  MUINT32 time1 = 0, time2 = 0;
  // [1] set thread
  // set thread name
  ::prctl(PR_SET_NAME, "EgnThread", 0, 0, 0);
  // set policy/priority
  int const policy = SCHED_OTHER;
  int const priority = NICE_CAMERA_PASS2; /* ANDROID_PRIORITY_FOREGROUND;*/
  //
  struct sched_param sched_p;
  ::sched_getparam(0, &sched_p);
  if (policy == SCHED_OTHER) {  //  Note: "priority" is nice-value priority.
    sched_p.sched_priority = 0;
    ::sched_setscheduler(0, policy, &sched_p);
    ::setpriority(PRIO_PROCESS, 0, priority);
  } else {  //  Note: "priority" is real-time priority.
    sched_p.sched_priority = priority;
    ::sched_setscheduler(0, policy, &sched_p);
  }
  mtkcam_perfctrl_set_affinity();
  //
  LOG_INF(
      "policy:(expect, result)=(%d, %d), priority:(expect, result)=(%d, %d)",
      policy, ::sched_getscheduler(0), priority, sched_p.sched_priority);
  //  detach thread => cannot be join, it means that thread would release
  //  resource after exit
  ::pthread_detach(::pthread_self());

  // [2] do dequeue buf if there is enqueue cmd in cmd list
  EgnStream<T>* _this = reinterpret_cast<EgnStream<T>*>(arg);
  ECmd cmd;
  SUB_ENGINE_ID eid;
  // list<MAP_PORT_INFO>::iterator iterMapPort;
  // for(iterMapPort = mlMapPort[bufQueIdx].begin(); iterMapPort !=
  // mlMapPort[bufQueIdx].end(); iterMapPort++)

  pthread_detach(pthread_self());

  while (_this->getCommand(cmd, eid)) {
    LOG_DBG("cmd(%d)", cmd);
    printf("cmd(%d)", cmd);
    switch (cmd) {
      unsigned int engine_int;

      case ECmd_ENQUE:
        printf("EGN Get ECmd_EGN_ENQUE\n");
#ifdef DUAL_ENGINE
#else
        EGNReqVal = _this->m_QueueEGNReqList.front();
#endif
        LOG_DBG("queryInterrupt start\n");
        engine_int = _this->m_pEngineDrv->queryInterrupt(
            EGNReqVal.m_EGNParams.mpEngineID);
        LOG_DBG("queryInterrupt end\n");
        if (engine_int != 0) {
          LOG_ERR("Interrupt NOT found, ERR(%d)", engine_int);
        }

        if (MTRUE ==
            _this->m_pEngineDrv->waitFrameDone(EGN_INT_WAIT_TIMEOUT_MS)) {
          typename std::list<EGNRequest<T>>::iterator iterEgnReq;

          if (_this->m_QueueEGNReqList.size() > 0) {
            // Protect the Global variable (critical section)
            _this->getLock();
            iterEgnReq = _this->m_QueueEGNReqList.begin();
            EGNReqVal = (*iterEgnReq);
            _this->m_QueueEGNReqList.pop_front();
            _this->releaseLock();

            /* use enque buf to store deque output result */
            std::vector<T> EgnConfigVec;
            _this->m_pEngineDrv->deque(EgnConfigVec,
              EGNReqVal.m_EGNParams.mEGNConfigVec.at(0).pFDOUTPUT,
              EGNReqVal.m_EGNParams.mEGNConfigVec.at(0).pATTRIBUTEOUTPUT,
              EGNReqVal.m_EGNParams.mEGNConfigVec.at(0).pPOSEOUTPUT,
              EGNReqVal.m_EGNParams.mEGNConfigVec.at(0).fld_result,
              EGNReqVal.m_EGNParams.mEGNConfigVec.at(0).fld_raw_out);

            // check enque and dequq size is equal or not ? the size must be
            // equal
            if (EgnConfigVec.size() ==
                EGNReqVal.m_EGNParams.mEGNConfigVec.size()) {
              if (EGNReqVal.m_EGNParams.mpfnCallback == NULL) {
                EgnStream<T>* pEgnStream =
                    (EgnStream<T>*)EGNReqVal.m_pEgnStream;
                pEgnStream->mEgnDequeCond[eid]
                    .notify_all();  // wake the wait thread.
              } else {
                time1 = _this->getUs();
                //  DRV_TRACE_BEGIN("egn callback");
                EGNReqVal.m_EGNParams.mpfnCallback(EGNReqVal.m_EGNParams);
                //  DRV_TRACE_END();
                time2 = _this->getUs();
              }
            } else {
              LOG_ERR(
                  "EGN Error !!, Deque size(%d) is not equal to Enque size(%d)",
                  EgnConfigVec.size(),
                  EGNReqVal.m_EGNParams.mEGNConfigVec.size());
            }
          } else {
            LOG_ERR("EGN Error !!, m_QueueEGNReqList size(%d) is zero!!",
                    _this->m_QueueEGNReqList.size());
          }
        }
        break;
      case ECmd_ENQUE_FEEDBACK:
#ifdef DUAL_ENGINE
#else
        EGNReqVal = _this->m_QueueEGNReqList.front();
#endif
        engine_int = _this->m_pEngineDrv->queryInterrupt(
            EGNReqVal.m_EGNParams.mpEngineID);
        if (MTRUE ==
            _this->m_pEngineDrv->waitFrameDone(EGN_INT_WAIT_TIMEOUT_MS)) {
          typename std::list<EGNRequest<T>>::iterator iterEgnReq;
          if (_this->m_QueueEGNReqList.size() > 0) {
            // Protect the Global variable (critical section)
            _this->getLock();
            iterEgnReq = _this->m_QueueEGNReqList.begin();
            EGNReqVal = (*iterEgnReq);
            _this->m_QueueEGNReqList.pop_front();
            _this->releaseLock();

            /* use enque buf to store deque output result */
            std::vector<T> EgnConfigVec;
            _this->m_pEngineDrv->deque(EgnConfigVec,
              EGNReqVal.m_EGNParams.mEGNConfigVec.at(0).pFDOUTPUT,
              EGNReqVal.m_EGNParams.mEGNConfigVec.at(0).pATTRIBUTEOUTPUT,
              EGNReqVal.m_EGNParams.mEGNConfigVec.at(0).pPOSEOUTPUT,
              EGNReqVal.m_EGNParams.mEGNConfigVec.at(0).fld_result,
              EGNReqVal.m_EGNParams.mEGNConfigVec.at(0).fld_raw_out);

            typename std::vector<T>::iterator enq =
                EGNReqVal.m_EGNParams.mEGNConfigVec.begin();
            typename std::vector<T>::iterator deq = EgnConfigVec.begin();

            // check enque and dequq size is equal or not ? the size must be
            // equal
            if (EgnConfigVec.size() ==
                EGNReqVal.m_EGNParams.mEGNConfigVec.size()) {
              if (EGNReqVal.m_EGNParams.mpfnCallback == NULL) {
                EgnStream<T>* pEgnStream =
                    (EgnStream<T>*)EGNReqVal.m_pEgnStream;
#ifdef USED
                pEgnStream->m_Params.mEGNConfigVec.clear();
                for (; deq != EgnConfigVec.end(); enq++, deq++) {
                  (*enq).feedback = (*deq).feedback;
                  /*Still need to store the statistics for no-callback*/
                  pEgnStream->m_Params.mEGNConfigVec.push_back((*enq));
                }
#endif
                pEgnStream->mEgnDequeCond[eid]
                    .notify_all();  // wake the wait thread.
              } else {
                for (; deq != EgnConfigVec.end(); enq++, deq++) {
                  (*enq).feedback = (*deq).feedback;
                }
                EGNReqVal.m_EGNParams.mEGNConfigVec = EgnConfigVec;
                EGNReqVal.m_EGNParams.mpfnCallback(EGNReqVal.m_EGNParams);
              }
            } else {
              LOG_ERR(
                  "EGN Error !!, Deque size(%d) is not equal to Enque size(%d)",
                  EgnConfigVec.size(),
                  EGNReqVal.m_EGNParams.mEGNConfigVec.size());
            }
          } else {
            LOG_ERR("EGN Error !!, m_QueueEGNReqList size(%d) is zero!!",
                    _this->m_QueueEGNReqList.size());
          }
        } else {
          LOG_ERR("[%s] Polling timeout", __func__);
        }
        std::vector<T>().swap(EGNReqVal.m_EGNParams.mEGNConfigVec);
        break;
      case ECmd_UNINIT:
        goto EXIT;
        break;
      default:
        break;
    }
    cmd = ECmd_UNKNOWN;  // prevent that condition wait in "getfirstCommand" get
                         // fake signal
  }
EXIT:
  _this->clearCommands();
  ::sem_post(&(_this->mSemEgnThread));
  pthread_exit(NULL);
  // LOG_INF("-");
  return NULL;
}

/******************************************************************************
 *
 ******************************************************************************/
template <class T>
MVOID EgnStream<T>::getLock() {
  this->mModuleMtx.lock();
}

/******************************************************************************
 *
 ******************************************************************************/
template <class T>
MVOID EgnStream<T>::releaseLock() {
  this->mModuleMtx.unlock();
}

/******************************************************************************
 *

******************************************************************************/
template <class T>
MBOOL EgnStream<T>::resetDequeVariables() {
  // clear and free mCmdList
  std::list<ECmd>().swap(mCmdList);
  mTotalCmdNum = 0;
  return true;
}

#endif
#ifdef FACTORY
template IEgnStream<FDVTConfig>* NSCam::NSIoPipe::NSEgn::getEgnStreamImp(
    char const* szCallerName);
#else
template IEgnStream<FDVTConfig>* IEgnStream<FDVTConfig>::createInstance(
    char const* szCallerName);
#endif

};  // namespace NSEgn
};  // namespace NSIoPipe
};  // namespace NSCam
