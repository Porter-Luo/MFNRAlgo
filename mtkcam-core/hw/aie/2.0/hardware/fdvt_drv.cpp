/*
 * Copyright (C) 2019 MediaTek Inc.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifdef LOG_TAG
#undef LOG_TAG
#endif
#define LOG_TAG "FdvtDrv"

#include <fcntl.h>
#include <linux/mman-proprietary.h>
#include <linux/mtk_ion.h>
#include <mt_iommu_port.h>
#include <stdio.h>
#include <sys/mman.h>
#include <vector>

#include <condition_variable>
#include <mutex>

#include "v4l2/cam_fdvt_v4l2.h"

#include "../fdvtcommon.h"
#include "../../../../hw/aie/2.0/hardware/camera_fdvt.h"
#include "../../../../hw/aie/2.0/hardware/fdvt_drv.h"

#undef DBG_LOG_TAG  // Decide a Log TAG for current file.
#define DBG_LOG_TAG LOG_TAG
#include "../stream/log.h"  // Note: DBG_LOG_TAG/LEVEL will be used in header file, so header must be included after definition.

using NSCam::NSIoPipe::EGNInitInfo;
using NSCam::NSIoPipe::FDVTConfig;
using NSCam::NSIoPipe::FDVTMODE;
using NSCam::NSIoPipe::FDVTINPUTDEGREE;
using NSCam::NSIoPipe::FDVTFORMAT;

DECLARE_DBG_LOG_VARIABLE(fdvt_drv);

#define MODIFIED
#define ADDR
#define UT
#define FD_POSE_CONFIG_BUFFER
#define NEW_BUFFER
// #define USE_NORMAL_BUFFER
// #define DUMP_ALGO_RESULT

// Clear previous define, use our own define.
#undef LOG_VRB
#undef LOG_DBG
#undef LOG_INF
#undef LOG_WRN
#undef LOG_ERR
#undef LOG_AST
#define LOG_VRB(fmt, arg...) BASE_LOG_VRB(fmt, ##arg);
#define LOG_DBG(fmt, arg...)    \
  do {                          \
    if (g_isFDVTLogEnable) {    \
      BASE_LOG_INF(fmt, ##arg); \
    }                           \
  } while (0)
#define LOG_INF(fmt, arg...) BASE_LOG_INF(fmt, ##arg);
#define LOG_WRN(fmt, arg...) BASE_LOG_WRN(fmt, ##arg);
#define LOG_ERR(fmt, arg...) BASE_LOG_ERR(fmt, ##arg);
#define LOG_AST(cond, fmt, arg...) BASE_LOG_AST(cond, fmt, ##arg);

#define FD_MEMSET(p, v, size)  \
  do {                         \
    if (g_isFDVTSecure == 0) { \
      memset(p, v, size);      \
    }                          \
  } while (0)
MBOOL g_isFDVTSecure = MFALSE;
MUINT32 g_FDVTSecMemType = 1;  // 0: normal, 1: protected, 2: secure

MBOOL g_isFDVTLogEnable = MFALSE;

// HW Output Buffer Size
unsigned int fdvt_rs_pyramid0_out_size, fdvt_rs_pyramid1_out_size,
    fdvt_rs_pyramid2_out_size;
unsigned int fdvt_fd_DMA_MAX_size, fdvt_fd_DMA_Result_MAX_size;

FdDrv_init_struct FdDrv_init;

class FdvtDbgTimer {
 protected:
  char const* const mpszName;
  mutable MINT32 mIdx;
  MINT32 const mi4StartUs;
  mutable MINT32 mi4LastUs;

 public:
  explicit FdvtDbgTimer(char const* const pszTitle)
      : mpszName(pszTitle), mIdx(0), mi4StartUs(getUs()), mi4LastUs(getUs()) {}

  inline MINT32 getUs() const {
    struct timeval tv;
    ::gettimeofday(&tv, NULL);
    return tv.tv_sec * 1000000 + tv.tv_usec;
  }

  inline MBOOL ProfilingPrint(char const* const pszInfo = "") const {
    MINT32 const i4EndUs = getUs();
    if (0 == mIdx) {
      LOG_INF("[%s] %s:(%d-th) ===> [start-->now: %.06f ms]", mpszName, pszInfo,
              mIdx++, (float)(i4EndUs - mi4StartUs) / 1000);
    } else {
      LOG_INF(
          "[%s] %s:(%d-th) ===> [start-->now: %.06f ms] [last-->now: %.06f ms]",
          mpszName, pszInfo, mIdx++, (float)(i4EndUs - mi4StartUs) / 1000,
          (float)(i4EndUs - mi4LastUs) / 1000);
    }
    mi4LastUs = i4EndUs;

    // sleep(4); //wait 1 sec for AE stable

    return MTRUE;
  }
};

MINT32 FdvtDrvImp::m_Fd = -1;
volatile std::atomic<int> FdvtDrvImp::m_UserCnt = 0;
FDVT_DRV_RW_MODE FdvtDrvImp::m_regRWMode = FDVT_DRV_R_ONLY;
MUINT32* FdvtDrvImp::m_pFdvtHwRegAddr = NULL;
std::mutex FdvtDrvImp::m_FdvtInitMutex;

char FdvtDrvImp::m_UserName[MAX_USER_NUMBER][32] = {
    {"\0"}, {"\0"}, {"\0"}, {"\0"}, {"\0"}, {"\0"}, {"\0"}, {"\0"},
    {"\0"}, {"\0"}, {"\0"}, {"\0"}, {"\0"}, {"\0"}, {"\0"}, {"\0"},
    {"\0"}, {"\0"}, {"\0"}, {"\0"}, {"\0"}, {"\0"}, {"\0"}, {"\0"},
    {"\0"}, {"\0"}, {"\0"}, {"\0"}, {"\0"}, {"\0"}, {"\0"}, {"\0"},
};

FdvtDrvImp::FdvtDrvImp() {
  DBG_LOG_CONFIG(drv, fdvt_drv);
  LOG_VRB("getpid[0x%08x],gettid[0x%08x]", getpid(), gettid());
  m_pFdvtHwRegAddr = NULL;
}

template <>
EngineDrv<FDVTConfig>* EngineDrv<FDVTConfig>::createInstance() {
  return FdvtDrvImp::getInstance();
}

static FdvtDrvImp singleton;

EngineDrv<FDVTConfig>* FdvtDrvImp::getInstance() {
  singleton.ctl_tbl = fdvt_ctl;

  // LOG_DBG("singleton[0x%p].",static_cast<void *>(&singleton));

  return &singleton;
}

MBOOL FdvtDrvImp::init(EGNInitInfo& InitInfo, const char* userName) {
  MBOOL Result = MTRUE;
  int32_t old_cnt;

  std::lock_guard<std::mutex> lock(m_FdvtInitMutex);

  /* To do : g_isFDVTLogEnable */

  g_isFDVTSecure = InitInfo.IS_FDVT_SECURE;
  g_FDVTSecMemType = InitInfo.SEC_MEM_TYPE;
  if ((userName == NULL) || (strlen(userName) < 1) ||
      (strlen(userName) >= MAX_USER_NAME_SIZE)) {
    LOG_ERR("Plz add userName if you want to use fdvt driver\n");
    return MFALSE;
  }

  LOG_INF("+,m_UserCnt(%d), curUser(%s).", this->m_UserCnt, userName);

  if (this->m_UserCnt > 0) {
    if (this->m_UserCnt < MAX_USER_NUMBER) {
      strncpy(reinterpret_cast<char*>(this->m_UserName[this->m_UserCnt]),
              userName,
              MAX_USER_NAME_SIZE - 1);
      // old_cnt = android_atomic_inc(&m_UserCnt);
      m_UserCnt++;
      LOG_INF(" - X. m_UserCnt: %d.", this->m_UserCnt);
      return Result;
    } else {
      LOG_ERR("m_userCnt is over upper bound\n");
      return MFALSE;
    }
  }

  int user_cnt = 0;
  FdDrv_init.src_max_width = InitInfo.MAX_SRC_IMG_WIDTH;
  FdDrv_init.src_max_height = InitInfo.MAX_SRC_IMG_HEIGHT;
  FdDrv_init.src_pyramid_width = InitInfo.pyramid_width;
  FdDrv_init.src_pyramid_height = InitInfo.pyramid_height;
  FdDrv_init.feature_threshold = InitInfo.feature_threshold;

  user_cnt = FDVT_OpenDriver(&FdDrv_init);

  strncpy(reinterpret_cast<char*>(this->m_UserName[this->m_UserCnt]), userName,
          MAX_USER_NAME_SIZE - 1);
  // old_cnt = android_atomic_inc(&m_UserCnt);
  m_UserCnt++;

EXIT:

  if (!Result) {  // If some init step goes wrong.
    if (this->m_Fd >= 0) {
      // unmap to avoid memory leakage
      munmap(m_pFdvtHwRegAddr, FDVT_REG_RANGE);

      close(this->m_Fd);
      this->m_Fd = -1;
      LOG_INF("close fdvt device Fd");
    }
  }

  LOG_DBG("-,ret: %d. mInitCount:(%d),m_pFdvtHwRegAddr(0x%p)", Result,
          this->m_UserCnt, (void*)m_pFdvtHwRegAddr);
  return Result;
}

MBOOL FdvtDrvImp::uninit(const char* userName) {
  MBOOL Result = MTRUE;
  MUINT32 bMatch = 0;
  int32_t old_cnt;

  std::lock_guard<std::mutex> lock(m_FdvtInitMutex);

  if ((userName == NULL) || (strlen(userName) < 1) ||
      (strlen(userName) >= MAX_USER_NAME_SIZE)) {
    LOG_ERR("Plz add userName if you want to uninit fdvt driver\n");
    return MFALSE;
  }

  LOG_INF("-,m_UserCnt(%d),curUser(%s)", this->m_UserCnt, userName);

  if (this->m_UserCnt <= 0) {
    LOG_ERR("no more user in FdvtDrv , curUser(%s)", userName);
    goto EXIT;
  }

  for (MUINT32 i = 0; i < MAX_USER_NUMBER; i++) {
    if (strcmp((const char*)this->m_UserName[i], userName) == 0) {
      bMatch = i + 1;  // avoid match at the very 1st
      break;
    }
  }

  if (!bMatch) {
    LOG_ERR("no matching username:%s\n", userName);
    for (MUINT32 i = 0; i < MAX_USER_NUMBER; i += 4)
      LOG_ERR("current user: %s, %s, %s, %s\n", this->m_UserName[i],
              this->m_UserName[i + 1], this->m_UserName[i + 2],
              this->m_UserName[i + 3]);
    return MFALSE;
  } else {
    this->m_UserName[bMatch - 1][0] = '\0';
  }
  // More than one user
  // old_cnt = android_atomic_dec(&m_UserCnt);
  m_UserCnt--;

  if (this->m_UserCnt > 0)  // If there are still users, exit.
    goto EXIT;

  FDVT_CloseDriver();

EXIT:

  LOG_INF(" - X. ret: %d. m_UserCnt: %d.", Result, this->m_UserCnt);

  if (this->m_UserCnt != 0) {
    LOG_INF("current working user:\n");
    for (MUINT32 i = 0; i < MAX_USER_NUMBER; i += 8)
      LOG_INF("current user: %s, %s, %s, %s, %s, %s, %s, %s\n",
              this->m_UserName[i], this->m_UserName[i + 1],
              this->m_UserName[i + 2], this->m_UserName[i + 3],
              this->m_UserName[i + 4], this->m_UserName[i + 5],
              this->m_UserName[i + 6], this->m_UserName[i + 7]);
  }
  return Result;
}

#define FD_CHK()                   \
  ({                               \
    MINT32 Ret = 0;                \
    if (this->m_Fd < 0) {          \
      LOG_ERR("no fdvt device\n"); \
      Ret = -1;                    \
    }                              \
    Ret;                           \
  })

MBOOL FdvtDrvImp::waitIrq(void) {
  MINT32 Ret = 0;
  FdvtDbgTimer dbgTmr("waitIrq");
  MUINT32 Ta = 0, Tb = 0;
  LOG_DBG("waitIrq start\n");

  LOG_INF("!@# waitIrq start\n");

    Ta = dbgTmr.getUs();
    Ret = FDVT_Poll();
    Tb = dbgTmr.getUs();
    LOG_INF("waitIrq time :(%d ms)\n", (Tb - Ta) / 1000);
    if (Ret > 0)
      return MTRUE;
    else
      return MFALSE;
}

MBOOL FdvtDrvImp::waitFrameDone(MINT32 timeoutMs) {
  LOG_DBG("waitFrameDone start\n");

  DRV_TRACE_BEGIN("FDVT waitIrq");

  if (MTRUE == waitIrq()) {
    LOG_DBG("FDVT Wait Interupt Frame Done Success!!\n");
    DRV_TRACE_END();

    return MTRUE;
  } else {
    LOG_INF("FDVT Wait Interupt Frame Done Fail!!\n");
    DRV_TRACE_END();

    return MFALSE;
  }
}

#define BYPASS_REG (0)
MBOOL FdvtDrvImp::enque(
  std::vector<NSCam::NSIoPipe::FDVTConfig>& FdvtConfigVec) {
  NSCam::NSIoPipe::FDVTConfig* pFdvtConfig = NULL;
  int ret;
  FdDrv_input_struct FdDrv_input;

  pFdvtConfig = &(FdvtConfigVec.at(0));

  FdDrv_input.fd_mode = pFdvtConfig->FD_MODE;
  FdDrv_input.src_img_fmt = pFdvtConfig->SRC_IMG_FMT;
  FdDrv_input.src_img_width = pFdvtConfig->SRC_IMG_WIDTH;
  FdDrv_input.src_img_height = pFdvtConfig->SRC_IMG_HEIGHT;
  FdDrv_input.src_img_stride = pFdvtConfig->SRC_IMG_STRIDE;
  FdDrv_input.input_rotate_degree = pFdvtConfig->INPUT_ROTATE_DEGREE;
  FdDrv_input.en_roi = pFdvtConfig->enROI;
  FdDrv_input.src_roi.x1 = pFdvtConfig->src_roi.x1;
  FdDrv_input.src_roi.y1 = pFdvtConfig->src_roi.y1;
  FdDrv_input.src_roi.x2 = pFdvtConfig->src_roi.x2;
  FdDrv_input.src_roi.y2 = pFdvtConfig->src_roi.y2;
  FdDrv_input.en_padding = pFdvtConfig->enPadding;
  FdDrv_input.src_padding.left = pFdvtConfig->src_padding.left;
  FdDrv_input.src_padding.right = pFdvtConfig->src_padding.right;
  FdDrv_input.src_padding.down = pFdvtConfig->src_padding.down;
  FdDrv_input.src_padding.up = pFdvtConfig->src_padding.up;
  // FdDrv_input.plane0Fd = (int)(uintptr_t)pFdvtConfig->source_img_address;
  // FdDrv_input.plane1Fd = (int)(uintptr_t)pFdvtConfig->source_img_address_UV;
  FdDrv_input.plane0Fd = static_cast<int>((uintptr_t)pFdvtConfig->FD_Y);
  FdDrv_input.plane1Fd = static_cast<int>((uintptr_t)pFdvtConfig->FD_UV);

  ret = FDVT_Enque(&FdDrv_input);
  if (ret) {
    LOG_INF("FDVT_Enque: fail ");
    return MFALSE;
  }

  LOG_INF("!@# Leave V4L2 interface to enque ");

  return MTRUE;
}

static uint16_t aie_get_hi16(unsigned int value) {
  return (value & 0xFFFF0000) >> 16;
}

static uint16_t aie_get_lo16(unsigned int value) {
  return value & 0xFFFF;
}

static int16_t aie_refine_s16_value(int16_t value) {
  int16_t result = 0;

  if ((value & 0x200) >> 9)
    result = (value | 0xFE00);
  else
    result = value;

  return result;
}

MBOOL FdvtDrvImp::deque(
  std::vector<NSCam::NSIoPipe::FDVTConfig>& FdvtConfigVec) {
  MUINT64 *fd_pyramid0_result = NULL, *fd_pyramid1_result = NULL,
          *fd_pyramid2_result = NULL;
  MUINT64 *fd_pyramid0_run2_result = NULL, *fd_pyramid1_run2_result = NULL,
          *fd_pyramid2_run2_result = NULL;
  MUINT64 *attr_race_result = NULL, *attr_gender_result = NULL;
  MUINT64 *attr_age_result = NULL, *attr_isIndian_result = NULL;
  MINT32 Ret;
  MUINT32 fd_result_hw = 0x0, fd_result_1_hw = 0x0;
  MUINT32 fd_total_num = 0x0, fd_pyramid0_num = 0x0, fd_pyramid1_num = 0x0,
          fd_pyramid2_num = 0x0;
  MUINT32 j;
  FdDrv_output_struct* pFdDrv_output;

  NSCam::NSIoPipe::FDVTConfig FdvtConfig;
  FDVT_Request fdvt_Request;
  FDVT_Config fdvt_Config[MAX_FDVT_FRAME_REQUEST];
  fdvt_Request.m_pFdvtConfig = fdvt_Config;

  LOG_INF("!@# Enter V4L2 interface to deque ");

  Ret = FDVT_Deque(&pFdDrv_output);
  if (Ret != 0)
    LOG_INF("!@# failed to FDVT_Deque ");

  // copy to FdvtConfig
  FdvtConfig.FD_MODE = (FDVTMODE)pFdDrv_output->FD_MODE;
  FdvtConfig.INPUT_ROTATE_DEGREE =
      (FDVTINPUTDEGREE)pFdDrv_output->INPUT_ROTATE_DEGREE;
  FdvtConfig.source_img_address =
      reinterpret_cast<MUINT64*>(pFdDrv_output->source_img_address);
  FdvtConfig.source_img_address_UV =
      reinterpret_cast<MUINT64*>(pFdDrv_output->source_img_address_UV);
  FdvtConfig.SRC_IMG_WIDTH = pFdDrv_output->SRC_IMG_WIDTH;
  FdvtConfig.SRC_IMG_HEIGHT = pFdDrv_output->SRC_IMG_HEIGHT;
  FdvtConfig.SRC_IMG_FMT = (FDVTFORMAT)pFdDrv_output->SRC_IMG_FMT;

  if (FdvtConfig.FD_MODE == 0)
    memcpy(&FdvtConfig.FDOUTPUT, &(pFdDrv_output->FDOUTPUT),
           sizeof(struct FD_V_RESULT));
  else if (FdvtConfig.FD_MODE == 1)
    memcpy(&FdvtConfig.ATTRIBUTEOUTPUT, &(pFdDrv_output->ATTRIBUTEOUTPUT),
           sizeof(struct ATTRIBUTE_V_RESULT));

  // show the result to check everything
  LOG_INF("!@# mode:%d, format:%d, width:%d, height:%d, stride:%d",
          pFdDrv_output->FD_MODE, pFdDrv_output->SRC_IMG_FMT,
          pFdDrv_output->SRC_IMG_WIDTH, pFdDrv_output->SRC_IMG_HEIGHT,
          pFdDrv_output->SRC_IMG_STRIDE);
  LOG_INF("!@# rotate:%d, enROI:%d, x1:%d, y1:%d, x2:%d, y2:%d",
          pFdDrv_output->INPUT_ROTATE_DEGREE, pFdDrv_output->enROI,
          pFdDrv_output->src_roi.x1, pFdDrv_output->src_roi.y1,
          pFdDrv_output->src_roi.x2, pFdDrv_output->src_roi.y2);
  LOG_INF("!@# enPadding:%d, left:%d, right:%d, down:%d, up:%d",
          pFdDrv_output->enPadding, pFdDrv_output->src_padding.left,
          pFdDrv_output->src_padding.right, pFdDrv_output->src_padding.down,
          pFdDrv_output->src_padding.up);

  // return the result
  FdvtConfigVec.push_back(FdvtConfig);

  LOG_INF("!@# Leave V4L2 interface to deque ");

  return MTRUE;
}

