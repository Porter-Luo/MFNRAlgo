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
#define LOG_TAG "AIE_F"

#ifdef HAVE_AEE_FEATURE
#include <aee.h>
#endif  // HAVE_AEE_FEATURE

#include <fcntl.h>
#include <linux/mman-proprietary.h>
#include <stdio.h>
#include <sys/mman.h>
#include <vector>

#include <condition_variable>
#include <mutex>
#include "v4l2/cam_fdvt_v4l2.h"

#include "../../../../hw/aie/3.0/hardware/camera_fdvt.h"
#include "../../../../hw/aie/3.0/hardware/fdvt_drv.h"
#include "../fdvtcommon.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"

#undef DBG_LOG_TAG  // Decide a Log TAG for current file.
#define DBG_LOG_TAG LOG_TAG
#define FLD_MAX_FACE 15
#include "../stream/log.h"  // Note: DBG_LOG_TAG/LEVEL will be used in header file, so header must be included after definition.

#define PROPERTY_VALUE_MAX 92  // follow the number in cutils/properties.h
#define MAX_PYRAMID_WIDTH 640
#define MAX_PYRAMID_HEIGHT 640

using NSCam::NSIoPipe::EGNInitInfo;
using NSCam::NSIoPipe::FDVTConfig;
using NSCam::NSIoPipe::FDVTFORMAT;
using NSCam::NSIoPipe::FDVTINPUTDEGREE;
using NSCam::NSIoPipe::FDVTMODE;

DECLARE_DBG_LOG_VARIABLE(fdvt_drv);

#define MODIFIED
#define ADDR
#define UT
#define FD_POSE_CONFIG_BUFFER
#define NEW_BUFFER
#define CHECK_SERVICE_0 0
// #define USE_NORMAL_BUFFER
// #define DUMP_ALGO_RESULT

// Clear previous define, use our own define.
#undef LOG_VRB
#undef LOG_DBG
#undef LOG_INF
#undef LOG_ERR

#define DB_DISPATCH_PREFIX "\nCRDISPATCH_KEY:"
#define FDVT_AEE_PREFIX "FDVT"

#define LOG_VRB(fmt, arg...)      \
  do {                            \
    if (g_isFDVTLogEnable >= 3) { \
      BASE_LOG_INF(fmt, ##arg);   \
    }                             \
  } while (0)
#define LOG_DBG(fmt, arg...)      \
  do {                            \
    if (g_isFDVTLogEnable >= 2) { \
      BASE_LOG_INF(fmt, ##arg);   \
    }                             \
  } while (0)
#define LOG_INF(fmt, arg...)      \
  do {                            \
    if (g_isFDVTLogEnable >= 1) { \
      BASE_LOG_INF(fmt, ##arg);   \
    }                             \
  } while (0)
#define LOG_ERR(fmt, arg...)      \
  do {                            \
    if (g_isFDVTLogEnable >= 0) { \
      BASE_LOG_INF(fmt, ##arg);   \
    }                             \
  } while (0)

#ifdef HAVE_AEE_FEATURE
#define LOG_AST(fmt, arg...)      \
  do {                            \
    if (g_isFDVTLogEnable >= 0) {                               \
      BASE_LOG_INF("[AEE] " fmt "%s%s", ##arg, DB_DISPATCH_PREFIX, \
        FDVT_AEE_PREFIX);                                       \
      aee_system_exception("mtkcam-core/hw/aie",                \
        NULL, DB_OPT_DEFAULT | DB_OPT_FTRACE,                   \
        "[AEE] " fmt "%s%s", ##arg, DB_DISPATCH_PREFIX,         \
        FDVT_AEE_PREFIX);                                       \
      if (raise(SIGKILL) != 0) {                                \
        BASE_LOG_INF("Failed to kill the process");             \
      }                                                         \
    }                                                           \
  } while (0)
#else
#define LOG_AST(fmt, arg...)      \
  do {                            \
    if (g_isFDVTLogEnable >= 0) { \
      BASE_LOG_INF("[AEE not used] " fmt, ##arg);   \
    }                             \
  } while (0)
#endif


#define FD_MEMSET(p, v, size)  \
  do {                         \
    if (g_isFDVTSecure == 0) { \
      memset(p, v, size);      \
    }                          \
  } while (0)
MBOOL g_isFDVTSecure = MFALSE;
MUINT32 g_FDVTSecMemType = 1;  // 0: normal, 1: protected, 2: secure
MBOOL bittrue_enable = MFALSE;

int g_isFDVTLogEnable = 0;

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

  inline MUINT64 getUs() const {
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

volatile MINT32 FdvtDrvImp::m_UserCnt = 0;
std::mutex FdvtDrvImp::m_FdvtInitMutex;

char FdvtDrvImp::m_UserName[MAX_USER_NUMBER][48] = {
    {"\0"}, {"\0"}, {"\0"}, {"\0"}, {"\0"}, {"\0"}, {"\0"}, {"\0"},
    {"\0"}, {"\0"}, {"\0"}, {"\0"}, {"\0"}, {"\0"}, {"\0"}, {"\0"},
    {"\0"}, {"\0"}, {"\0"}, {"\0"}, {"\0"}, {"\0"}, {"\0"}, {"\0"},
    {"\0"}, {"\0"}, {"\0"}, {"\0"}, {"\0"}, {"\0"}, {"\0"}, {"\0"},
};

FdvtDrvImp::FdvtDrvImp() {
  DBG_LOG_CONFIG(drv, fdvt_drv);
  LOG_VRB("getpid[0x%08x],gettid[0x%08x]", getpid(), gettid());
}

template <>
EngineDrv<FDVTConfig>* EngineDrv<FDVTConfig>::createInstance() {
  return FdvtDrvImp::getInstance();
}

static FdvtDrvImp singleton;

EngineDrv<FDVTConfig>* FdvtDrvImp::getInstance() {
  //  singleton.ctl_fdvt_tbl = fdvt_ctl;

  LOG_INF("singleton[0x%p].ctl_tbl[0x%p]", static_cast<void *>(&singleton),
            singleton.ctl_fdvt_tbl);

  return &singleton;
}

MBOOL FdvtDrvImp::init(EGNInitInfo& InitInfo, const char* userName) {
  MBOOL Result = MTRUE;
  int32_t old_cnt;
  int user_cnt = 0;

  std::lock_guard<std::mutex> lock(m_FdvtInitMutex);

  char value[PROPERTY_VALUE_MAX] = {'\0'};
  NSCam::Utils::Properties::property_get("vendor.fdvt.drv.info", value, "0");
  bittrue_enable =
    NSCam::Utils::Properties::property_get_int32(
      "vendor.fdvt.drv.bittrue.enable", 0) > 0;

  g_isFDVTLogEnable = 1;

  g_isFDVTSecure = InitInfo.IS_FDVT_SECURE;
  g_FDVTSecMemType = InitInfo.SEC_MEM_TYPE;
  if ((userName == NULL) || (strlen(userName) < 1) ||
      (strlen(userName) >= MAX_USER_NAME_SIZE)) {
    LOG_ERR("Plz add userName if you want to use fdvt driver\n");
    return MFALSE;
  }

  if (this->m_UserCnt > 0) {
    if (this->m_UserCnt >= MAX_USER_NUMBER) {
      LOG_ERR("m_userCnt is over upper bound\n");
      return MFALSE;
    }
  }

  FdDrv_init.src_max_width = InitInfo.MAX_SRC_IMG_WIDTH;
  FdDrv_init.src_max_height = InitInfo.MAX_SRC_IMG_HEIGHT;
  FdDrv_init.src_pyramid_width = InitInfo.pyramid_width;
  FdDrv_init.src_pyramid_height = InitInfo.pyramid_height;
  FdDrv_init.feature_threshold = InitInfo.feature_threshold;
  FdDrv_init.is_secure = InitInfo.IS_FDVT_SECURE;

  user_cnt = FDVT_OpenDriver(&FdDrv_init, &InitInfo.fd_version,
                   &InitInfo.attr_version, &InitInfo.fld_version,
                   &InitInfo.landmark_count);

  if (user_cnt < 0) {
    LOG_ERR("FDVT_OpenDriver fail: %d\n", user_cnt);
    return MFALSE;
  }
/*
  strncpy(reinterpret_cast<char*>(this->m_UserName[this->m_UserCnt]), userName,
          MAX_USERS_NAME_SIZE - 1);
*/
  this->m_UserCnt++;
  LOG_INF("-,m_UserCnt(%d), curUser(%s), len(%d).", this->m_UserCnt,
          userName, strlen(userName));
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

  if (this->m_UserCnt <= 0) {
    LOG_ERR("no more user in FdvtDrv , curUser(%s)", userName);
    goto EXIT;
  }
/*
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
*/
  this->m_UserCnt--;
  LOG_INF("-,m_UserCnt(%d),curUser(%s)", this->m_UserCnt, userName);
  if (this->m_UserCnt > 0)  // If there are still users, exit.
    goto EXIT;

  FDVT_CloseDriver();

  return Result;

EXIT:

  LOG_INF(" - X. ret: %d. m_UserCnt: %d.", Result, this->m_UserCnt);
/*
  if (this->m_UserCnt != 0) {
    LOG_INF("current working user:\n");
    for (MUINT32 i = 0; i < MAX_USER_NUMBER; i += 8)
      LOG_INF("current user: %s, %s, %s, %s, %s, %s, %s, %s\n",
              this->m_UserName[i], this->m_UserName[i + 1],
              this->m_UserName[i + 2], this->m_UserName[i + 3],
              this->m_UserName[i + 4], this->m_UserName[i + 5],
              this->m_UserName[i + 6], this->m_UserName[i + 7]);
  }
*/
  return Result;
}

MBOOL FdvtDrvImp::waitIrq(void) {
  MINT32 Ret = 0;
  FdvtDbgTimer dbgTmr("waitIrq");
  MUINT64 Ta = 0, Tb = 0;

  Ta = dbgTmr.getUs();
  Ret = FDVT_Poll();
  Tb = dbgTmr.getUs();
  //  LOG_INF("waitIrq time :(%d ms)\n", (Tb - Ta) / 1000);
  if (Ret > 0)
    return MTRUE;
  else
    return MFALSE;
}

MBOOL FdvtDrvImp::waitFrameDone(MINT32 timeoutMs) {
  //  DRV_TRACE_BEGIN("FDVT waitIrq");
  if (this->m_UserCnt <= 0) {
    LOG_ERR("waitFrameDone Fail: m_UserCnt %d\n", this->m_UserCnt);
    DRV_TRACE_END();
    return MFALSE;
  }

  if (MTRUE == waitIrq()) {
    LOG_DBG("FDVT Wait Interupt Frame Done Success!!\n");
    //  DRV_TRACE_END();
    return MTRUE;
  } else {
    LOG_INF("FDVT Wait Interupt Frame Done Fail!!\n");
    //  DRV_TRACE_END();
    return MFALSE;
  }
}

#define BYPASS_REG (0)
MBOOL FdvtDrvImp::enque(
    std::vector<NSCam::NSIoPipe::FDVTConfig>& FdvtConfigVec) {
  NSCam::NSIoPipe::FDVTConfig* pFdvtConfig = NULL;
  int ret;
  int crop_width = 0, crop_height = 0;
  int pyramid_width = 0, pyramid_height = 0;

  FdDrv_input_struct FdDrv_input;

  memset(&FdDrv_input, 0, sizeof(FdDrv_input_struct));
  if (this->m_UserCnt <= 0) {
    LOG_ERR("enque Fail: m_UserCnt %d\n", this->m_UserCnt);
    return MFALSE;
  }

  pFdvtConfig = &(FdvtConfigVec.at(0));

  FdDrv_input.fd_mode = pFdvtConfig->FD_MODE;
  FdDrv_input.src_img_fmt = pFdvtConfig->SRC_IMG_FMT;
  FdDrv_input.src_img_width = pFdvtConfig->SRC_IMG_WIDTH;
  FdDrv_input.src_img_height = pFdvtConfig->SRC_IMG_HEIGHT;
  FdDrv_input.src_img_stride = pFdvtConfig->SRC_IMG_STRIDE;
  FdDrv_input.pyramid_base_width = pFdvtConfig->pyramid_base_width;
  FdDrv_input.pyramid_base_height = pFdvtConfig->pyramid_base_height;
  FdDrv_input.number_of_pyramid = pFdvtConfig->number_of_pyramid;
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
  FdDrv_input.freq_level = pFdvtConfig->freq_level;
  FdDrv_input.fld_face_num = 0;  //  init for coverity

  pyramid_width = FdDrv_input.pyramid_base_width;
  if (FdDrv_input.en_roi) {
    crop_width = FdDrv_input.src_roi.x2 - FdDrv_input.src_roi.x1 + 1;
    crop_height = FdDrv_input.src_roi.y2 - FdDrv_input.src_roi.y1 + 1;
    if (crop_width)
      pyramid_height = pyramid_width * crop_height / crop_width;
  } else {
    if (FdDrv_input.src_img_width)
      pyramid_height =
        pyramid_width * FdDrv_input.src_img_height / FdDrv_input.src_img_width;
  }

  if (pyramid_width > MAX_PYRAMID_WIDTH ||
      pyramid_height > MAX_PYRAMID_HEIGHT) {
    LOG_ERR("fd_mode: %d, src_img_fmt: %d, src_img_width: %d\n"
        "src_img_height: %d, src_img_stride: %d, pyramid_base_width: %d\n"
        "pyramid_base_height: %d, number_of_pyramid: %d\n"
        "input_rotate_degree: %d, en_roi: %d, src_roi.x1: %d, src_roi.y1: %d\n"
        "src_roi.x2: %d, src_roi.y2: %d, en_padding: %d, src_padding.left: %d\n"
        "src_padding.right: %d, src_padding.down: %d, src_padding.up: %d\n",
        pFdvtConfig->FD_MODE, pFdvtConfig->SRC_IMG_FMT,
        pFdvtConfig->SRC_IMG_WIDTH, pFdvtConfig->SRC_IMG_HEIGHT,
        pFdvtConfig->SRC_IMG_STRIDE, pFdvtConfig->pyramid_base_width,
        pFdvtConfig->pyramid_base_height, pFdvtConfig->number_of_pyramid,
        pFdvtConfig->INPUT_ROTATE_DEGREE, pFdvtConfig->enROI,
        pFdvtConfig->src_roi.x1, pFdvtConfig->src_roi.y1,
        pFdvtConfig->src_roi.x2, pFdvtConfig->src_roi.y2,
        pFdvtConfig->enPadding, pFdvtConfig->src_padding.left,
        pFdvtConfig->src_padding.right, pFdvtConfig->src_padding.down,
        pFdvtConfig->src_padding.up);
    LOG_AST("pyramid size too large (%d, %d)\n", pyramid_width, pyramid_height);
  }

  if (pFdvtConfig->FD_MODE == NSCam::NSIoPipe::FLDMODE) {
    FdDrv_input.fld_face_num = pFdvtConfig->fld_num_face;
    memcpy(reinterpret_cast<char *>(FdDrv_input.fld_input),
           reinterpret_cast<char *>(pFdvtConfig->fld_input),
           sizeof(struct FLD_V_CROP_RIP_ROP)*FdDrv_input.fld_face_num);
  }

  ret = FDVT_Enque(&FdDrv_input,
                   static_cast<int>((uintptr_t)pFdvtConfig->FD_Y),
                   static_cast<int>((uintptr_t)pFdvtConfig->FD_UV));
  if (ret) {
    LOG_ERR("FDVT_Enque: fail ");
    return MFALSE;
  }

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
    std::vector<NSCam::NSIoPipe::FDVTConfig>& FdvtConfigVec,
    NSCam::NSIoPipe::FD_RESULT *pFDOUTPUT,
    NSCam::NSIoPipe::ATTRIBUTE_RESULT *pATTRIBUTEOUTPUT,
    NSCam::NSIoPipe::POSE_RESULT *pPOSEOUTPUT,
    NSCam::NSIoPipe::FLD_RESULT *pFLDOUTPUT,
    unsigned char *pFLDRAWOUT) {
  MUINT64 *fd_pyramid0_result = NULL, *fd_pyramid1_result = NULL,
          *fd_pyramid2_result = NULL;
  MUINT64 *fd_pyramid0_run2_result = NULL, *fd_pyramid1_run2_result = NULL,
          *fd_pyramid2_run2_result = NULL;
  MINT32 Ret;
  MUINT32 fd_result_hw = 0x0, fd_result_1_hw = 0x0;
  MUINT32 fd_total_num = 0x0, fd_pyramid0_num = 0x0, fd_pyramid1_num = 0x0,
          fd_pyramid2_num = 0x0;
  FdDrv_output_struct* pFdDrv_output = NULL;
  unsigned int fld_out_unit = 0;
  uint16_t *out_parsing = NULL;

  NSCam::NSIoPipe::FDVTConfig FdvtConfig;
  FDVT_Request fdvt_Request;
  FDVT_Config fdvt_Config[MAX_FDVT_FRAME_REQUEST];
  fdvt_Request.m_pFdvtConfig = fdvt_Config;

  unsigned int i, j;
  int16_t landmark;
  NSCam::NSIoPipe::FDRESULT* prst;
  unsigned int* pto12;
  void* fd_pym_result[3];
  unsigned int fd_pyramid_num[3];
  unsigned int *attr_race_result, *attr_gender_result;
  unsigned int *attr_age_result, *attr_isIndian_result;
#if CHECK_SERVICE_0
  NSCam::NSIoPipe::FLD_CROP_RIP_ROP Input_check[FLD_MAX_FACE];
#endif
  if (this->m_UserCnt <= 0) {
    LOG_ERR("deque Fail: m_UserCnt %d\n", this->m_UserCnt);
    return MFALSE;
  }

  Ret = FDVT_Deque(&pFdDrv_output);
  if (Ret != 0)
    LOG_ERR("failed to FDVT_Deque ");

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
  FdvtConfig.pyramid_base_width = pFdDrv_output->pyramid_base_width;
  FdvtConfig.pyramid_base_height = pFdDrv_output->pyramid_base_height;
  FdvtConfig.number_of_pyramid = pFdDrv_output->number_of_pyramid;
  FdvtConfig.Fd_version = pFdDrv_output->Fd_version;
  FdvtConfig.Attr_version = pFdDrv_output->Attr_version;
  if (FdvtConfig.FD_MODE == NSCam::NSIoPipe::FLDMODE) {
    FdvtConfig.fld_num_face = pFdDrv_output->fld_face_num;
#if CHECK_SERVICE_0
    memcpy(&Input_check, &pFdDrv_output->fld_input,
         sizeof(NSCam::NSIoPipe::FLD_CROP_RIP_ROP) * FdvtConfig.fld_num_face);
#endif
  }
#if 0  // For complete pattern bit true check
  if (FdvtConfig.FD_MODE == 0)
    memcpy(&FdvtConfig.FDOUTPUT, &(pFdDrv_output->FDOUTPUT),
           sizeof(struct FD_V_RESULT));
  else if (FdvtConfig.FD_MODE == 1)
    memcpy(&FdvtConfig.ATTRIBUTEOUTPUT, &(pFdDrv_output->ATTRIBUTEOUTPUT),
           sizeof(struct ATTRIBUTE_V_RESULT));
#endif
#if CHECK_SERVICE_0
  // show the result to check everything
  LOG_INF("mode:%d, format:%d, width:%d, height:%d, stride:%d",
          pFdDrv_output->FD_MODE, pFdDrv_output->SRC_IMG_FMT,
          pFdDrv_output->SRC_IMG_WIDTH, pFdDrv_output->SRC_IMG_HEIGHT,
          pFdDrv_output->SRC_IMG_STRIDE);
  LOG_INF("pyramid width:%d, pyramid height:%d, num of pyramid:%d",
          pFdDrv_output->pyramid_base_width, pFdDrv_output->pyramid_base_height,
          pFdDrv_output->number_of_pyramid);
  LOG_INF("rotate:%d, enROI:%d, x1:%d, y1:%d, x2:%d, y2:%d",
          pFdDrv_output->INPUT_ROTATE_DEGREE, pFdDrv_output->enROI,
          pFdDrv_output->src_roi.x1, pFdDrv_output->src_roi.y1,
          pFdDrv_output->src_roi.x2, pFdDrv_output->src_roi.y2);
  LOG_INF("enPadding:%d, left:%d, right:%d, down:%d, up:%d",
          pFdDrv_output->enPadding, pFdDrv_output->src_padding.left,
          pFdDrv_output->src_padding.right, pFdDrv_output->src_padding.down,
          pFdDrv_output->src_padding.up);
  LOG_INF("freq_level:%d", pFdDrv_output->freq_level);
  LOG_INF("Fd_version:%d, Attr_version:%d", pFdDrv_output->Fd_version,
          pFdDrv_output->Attr_version);

  LOG_INF("[FLD]face_num: %x,crop: %x/%x/%x/%x, rip: %x, rop: %x ",
          FdvtConfig.fld_num_face,
          Input_check[0].fld_in_crop.x1, Input_check[0].fld_in_crop.y1,
          Input_check[0].fld_in_crop.x2, Input_check[0].fld_in_crop.y2,
          Input_check[0].fld_in_rip, Input_check[0].fld_in_rop);
#endif
  FdvtConfig.pFDOUTPUT = pFDOUTPUT;
  FdvtConfig.pATTRIBUTEOUTPUT = pATTRIBUTEOUTPUT;
  FdvtConfig.pPOSEOUTPUT = pPOSEOUTPUT;
  FdvtConfig.fld_result = pFLDOUTPUT;
  FdvtConfig.fld_raw_out = pFLDRAWOUT;


  if (FdvtConfig.FD_MODE == 0) {
    if (FdvtConfig.pFDOUTPUT == NULL) {
      LOG_ERR("deque Fail: pFDOUTPUT == NULL\n");
      return MFALSE;
    }
    if (pFdDrv_output->number_of_pyramid == 3) {
    fd_pym_result[0] = pFdDrv_output->FDOUTPUT.RPN95_RLT;  // 86
    fd_pym_result[1] = pFdDrv_output->FDOUTPUT.RPN63_RLT;  // 57
    fd_pym_result[2] = pFdDrv_output->FDOUTPUT.RPN31_RLT;  // 28
    } else if (pFdDrv_output->number_of_pyramid == 2) {
      fd_pym_result[1] = pFdDrv_output->FDOUTPUT.RPN95_RLT;  // 86
      fd_pym_result[2] = pFdDrv_output->FDOUTPUT.RPN63_RLT;  // 57
    } else {
      fd_pym_result[2] = pFdDrv_output->FDOUTPUT.RPN95_RLT;  // 86
    }

    if (bittrue_enable) {
      memcpy(FdvtConfig.pFDOUTPUT->RPN95_RLT,
            pFdDrv_output->FDOUTPUT.RPN95_RLT, 1024*48);  // 86
      memcpy(FdvtConfig.pFDOUTPUT->RPN63_RLT,
            pFdDrv_output->FDOUTPUT.RPN63_RLT, 1024*48);  // 57
      memcpy(FdvtConfig.pFDOUTPUT->RPN31_RLT,
            pFdDrv_output->FDOUTPUT.RPN31_RLT, 1024*48);  // 28
    }

    fd_pyramid_num[0] = pFdDrv_output->FDOUTPUT.FD_PYRAMID0_NUM;
    fd_pyramid_num[1] = pFdDrv_output->FDOUTPUT.FD_PYRAMID1_NUM;
    fd_pyramid_num[2] = pFdDrv_output->FDOUTPUT.FD_PYRAMID2_NUM;

    FdvtConfig.pFDOUTPUT->FD_PYRAMID0_NUM =
        pFdDrv_output->FDOUTPUT.FD_PYRAMID0_NUM;
    FdvtConfig.pFDOUTPUT->FD_PYRAMID1_NUM =
        pFdDrv_output->FDOUTPUT.FD_PYRAMID1_NUM;
    FdvtConfig.pFDOUTPUT->FD_PYRAMID2_NUM =
        pFdDrv_output->FDOUTPUT.FD_PYRAMID2_NUM;
    FdvtConfig.pFDOUTPUT->FD_TOTAL_NUM = pFdDrv_output->FDOUTPUT.FD_TOTAL_NUM;

    for (i = 0; i < 3; i++) {
      for (j = 0; j < fd_pyramid_num[i]; j++) {
        if (i == 0)
          prst = &FdvtConfig.pFDOUTPUT->PYRAMID0_RESULT;
        else if (i == 1)
          prst = &FdvtConfig.pFDOUTPUT->PYRAMID1_RESULT;
        else if (i == 2)
          prst = &FdvtConfig.pFDOUTPUT->PYRAMID2_RESULT;

        pto12 = (unsigned int*)fd_pym_result[i] + 12 * j;

        prst->anchor_x0[j] = aie_get_lo16(*(pto12 + 0));
        prst->anchor_y0[j] = aie_get_hi16(*(pto12 + 0));
        prst->anchor_x1[j] = aie_get_lo16(*(pto12 + 1));
        prst->anchor_y1[j] = aie_get_hi16(*(pto12 + 1));

        /* ROP result at 1st run */
        landmark = (*(pto12 + 2) & 0x3FF);
        prst->rop_landmark_score0[j] = aie_refine_s16_value(landmark);
        landmark = ((*(pto12 + 2) & 0xFFC00) >> 10);
        prst->rop_landmark_score1[j] = aie_refine_s16_value(landmark);
        landmark = ((*(pto12 + 2) & 0x3FF00000) >> 20);
        prst->rop_landmark_score2[j] = aie_refine_s16_value(landmark);
#if 0
        LOG_INF("pym_rst[i] ROP: num%d, score0=%d, score1=%d, score2=%d",
                j,
                prst->rop_landmark_score0[j],
                prst->rop_landmark_score1[j],
                prst->rop_landmark_score2[j]);
#endif
        prst->anchor_score[j] = aie_refine_s16_value(*(pto12 + 9) & 0x3FF);

        /* RIP result at 1st run */
        landmark = ((*(pto12 + 9) & 0xFFC00) >> 10);
        prst->rip_landmark_score0[j] = aie_refine_s16_value(landmark);
        landmark = ((*(pto12 + 9) & 0x3FF00000) >> 20);
        prst->rip_landmark_score1[j] = aie_refine_s16_value(landmark);
        landmark =
            ((*(pto12 + 9) & 0xC0000000) >> 30) | ((*(pto12 + 10) & 0xFF) << 2);
        prst->rip_landmark_score2[j] = aie_refine_s16_value(landmark);
        landmark = ((*(pto12 + 10) & 0x3FF00) >> 8);
        prst->rip_landmark_score3[j] = aie_refine_s16_value(landmark);
        landmark = ((*(pto12 + 10) & 0xFFC0000) >> 18);
        prst->rip_landmark_score4[j] = aie_refine_s16_value(landmark);
        landmark = ((*(pto12 + 10) & 0xF0000000) >> 28) |
                   ((*(pto12 + 11) & 0x3F) << 4);
        prst->rip_landmark_score5[j] = aie_refine_s16_value(landmark);
        landmark = ((*(pto12 + 11) & 0xFFC0) >> 6);
        prst->rip_landmark_score6[j] = aie_refine_s16_value(landmark);
        prst->face_result_index[j] = ((*(pto12 + 11) & 0xFFF0000) >> 16);
        prst->anchor_index[j] = ((*(pto12 + 11) & 0x70000000) >> 28);
#if 0
        LOG_INF("#%d, x0 = %d, y0 = %d, x1 = %d, y1 = %d at pyramid0\n",
                j,
                prst->anchor_x0[j],
                prst->anchor_y0[j],
                prst->anchor_x1[j],
                prst->anchor_y1[j]);
        LOG_INF("pym_rst[i] RIP: num%d, score0=%d, score1=%d, score2=%d",
                j,
                prst->rip_landmark_score0[j],
                prst->rip_landmark_score1[j],
                prst->rip_landmark_score2[j]);

        LOG_INF("score3 = %d, score4 = %d, score5 = %d, score6 = %d",
                prst->rip_landmark_score3[j],
                prst->rip_landmark_score4[j],
                prst->rip_landmark_score5[j],
                prst->rip_landmark_score6[j]);
#endif
        prst->fd_partial_result = fd_pyramid_num[i];
      }
    }
  }

  if (FdvtConfig.FD_MODE == 1) {
    if (FdvtConfig.pATTRIBUTEOUTPUT == NULL) {
      LOG_ERR("deque Fail: pATTRIBUTEOUTPUT == NULL\n");
      return MFALSE;
    }

    if (bittrue_enable) {
      memcpy(FdvtConfig.pATTRIBUTEOUTPUT->RPN17_RLT,
          pFdDrv_output->ATTRIBUTEOUTPUT.RPN17_RLT, 32);  // 86
      memcpy(FdvtConfig.pATTRIBUTEOUTPUT->RPN20_RLT,
          pFdDrv_output->ATTRIBUTEOUTPUT.RPN20_RLT, 32);  // 57
      memcpy(FdvtConfig.pATTRIBUTEOUTPUT->RPN22_RLT,
          pFdDrv_output->ATTRIBUTEOUTPUT.RPN22_RLT, 32);  // 28
      memcpy(FdvtConfig.pATTRIBUTEOUTPUT->RPN25_RLT,
          pFdDrv_output->ATTRIBUTEOUTPUT.RPN25_RLT, 32);  // 28
    }

    attr_age_result = (unsigned int*)pFdDrv_output->ATTRIBUTEOUTPUT.RPN17_RLT;
    attr_gender_result =
        (unsigned int*)pFdDrv_output->ATTRIBUTEOUTPUT.RPN20_RLT;
    attr_isIndian_result =
        (unsigned int*)pFdDrv_output->ATTRIBUTEOUTPUT.RPN22_RLT;
    attr_race_result = (unsigned int*)pFdDrv_output->ATTRIBUTEOUTPUT.RPN25_RLT;

    FdvtConfig.pATTRIBUTEOUTPUT->MERGED_AGE_RESULT.RESULT[0] =
        aie_get_lo16(*attr_age_result);
    FdvtConfig.pATTRIBUTEOUTPUT->MERGED_AGE_RESULT.RESULT[1] =
        aie_get_hi16(*attr_age_result);

    FdvtConfig.pATTRIBUTEOUTPUT->MERGED_GENDER_RESULT.RESULT[0] =
        aie_get_lo16(*attr_gender_result);
    FdvtConfig.pATTRIBUTEOUTPUT->MERGED_GENDER_RESULT.RESULT[1] =
        aie_get_hi16(*attr_gender_result);

    FdvtConfig.pATTRIBUTEOUTPUT->MERGED_IS_INDIAN_RESULT.RESULT[0] =
        aie_get_lo16(*attr_isIndian_result);
    FdvtConfig.pATTRIBUTEOUTPUT->MERGED_IS_INDIAN_RESULT.RESULT[1] =
        aie_get_hi16(*attr_isIndian_result);

    FdvtConfig.pATTRIBUTEOUTPUT->MERGED_RACE_RESULT.RESULT[0] =
        aie_get_lo16(*attr_race_result);
    FdvtConfig.pATTRIBUTEOUTPUT->MERGED_RACE_RESULT.RESULT[1] =
        aie_get_hi16(*attr_race_result);
    FdvtConfig.pATTRIBUTEOUTPUT->MERGED_RACE_RESULT.RESULT[2] =
        aie_get_lo16(*(attr_race_result + 1));
#if 0
    LOG_INF("age[0] = %p, age[1] = %p, gender[0] = %p, gender[1] = %p\n",
        FdvtConfig.ATTRIBUTEOUTPUT.MERGED_AGE_RESULT.RESULT[0],
        FdvtConfig.ATTRIBUTEOUTPUT.MERGED_AGE_RESULT.RESULT[1],
        FdvtConfig.ATTRIBUTEOUTPUT.MERGED_GENDER_RESULT.RESULT[0],
        FdvtConfig.ATTRIBUTEOUTPUT.MERGED_GENDER_RESULT.RESULT[1]);

    LOG_INF("indian[0]=%p, indian[1]=%p\n",
        FdvtConfig.ATTRIBUTEOUTPUT.MERGED_IS_INDIAN_RESULT.RESULT[0],
        FdvtConfig.ATTRIBUTEOUTPUT.MERGED_IS_INDIAN_RESULT.RESULT[1]);

    LOG_INF("race[0]=%p, race[1]=%p, race[2]=%p, \n",
        FdvtConfig.ATTRIBUTEOUTPUT.MERGED_RACE_RESULT.RESULT[0],
        FdvtConfig.ATTRIBUTEOUTPUT.MERGED_RACE_RESULT.RESULT[1],
        FdvtConfig.ATTRIBUTEOUTPUT.MERGED_RACE_RESULT.RESULT[2]);
#endif
  }

  // return the result
  if (FdvtConfig.FD_MODE == 3) {
    if (FdvtConfig.fld_result== NULL) {
      LOG_ERR("deque Fail: pFDOUTPUT == NULL\n");
      return MFALSE;
    }

    if (FLD_CUR_LANDMARK % 2)
      fld_out_unit = (((FLD_CUR_LANDMARK + 1) / 2) + 1) * 8;
    else
      fld_out_unit = ((FLD_CUR_LANDMARK / 2) + 1) * 8;

    for (j = 0; j < FdvtConfig.fld_num_face; j++) {
      out_parsing = reinterpret_cast<uint16_t *>(pFdDrv_output->fld_raw_out) +
                    j * fld_out_unit;
      for (i = 0; i < FLD_CUR_LANDMARK; i++) {
        FdvtConfig.fld_result[j].fld_landmark[i].x = *out_parsing;
        FdvtConfig.fld_result[j].fld_landmark[i].y = *(out_parsing + 1);

        if (i % 2)
           out_parsing = out_parsing + 6;
        else
           out_parsing = out_parsing + 2;
      }
      out_parsing = reinterpret_cast<uint16_t *>(pFdDrv_output->fld_raw_out) +
                    j * fld_out_unit;
      if (FLD_CUR_LANDMARK % 2)
          out_parsing = out_parsing + ((FLD_CUR_LANDMARK + 1) / 2) * 8;
      else
          out_parsing = out_parsing + (FLD_CUR_LANDMARK / 2) * 8;

      FdvtConfig.fld_result[j].fld_out_rop = *out_parsing;
      FdvtConfig.fld_result[j].fld_out_rip = *(out_parsing + 1);
      FdvtConfig.fld_result[j].confidence = *(out_parsing + 2);
      FdvtConfig.fld_result[j].blinkscore = *(out_parsing + 3);
    }

    if (bittrue_enable)
      memcpy(FdvtConfig.fld_raw_out, pFdDrv_output->fld_raw_out, FLD_OUTSIZE);
  }
  FdvtConfigVec.push_back(FdvtConfig);

  return MTRUE;
}
